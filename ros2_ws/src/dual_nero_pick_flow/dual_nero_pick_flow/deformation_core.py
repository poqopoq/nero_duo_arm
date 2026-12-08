"""Lightweight visual deformation tracking for deformable grasp targets.

The detector already has a SAM mask.  This module turns that mask into a small
set of rotation-tolerant geometry features and compares them with a baseline
captured while the object is still unloaded.  It is deliberately a supervisor,
not a replacement for fingertip force sensing.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence

import cv2
import numpy as np


@dataclass(frozen=True)
class ShapeMetrics:
    """Geometry of the largest visible object contour."""

    area_px: float
    bbox: tuple[int, int, int, int]
    center_px: tuple[float, float]
    short_side_px: float
    long_side_px: float
    aspect_ratio: float
    fill_ratio: float
    solidity: float
    perimeter_px: float

    def as_dict(self) -> dict[str, object]:
        return {
            'area_px': self.area_px,
            'bbox': list(self.bbox),
            'center_px': list(self.center_px),
            'short_side_px': self.short_side_px,
            'long_side_px': self.long_side_px,
            'aspect_ratio': self.aspect_ratio,
            'fill_ratio': self.fill_ratio,
            'solidity': self.solidity,
            'perimeter_px': self.perimeter_px,
        }


@dataclass(frozen=True)
class DeformationSnapshot:
    baseline_ready: bool
    deformation_ratio: float
    short_side_ratio: float
    area_ratio: float
    aspect_ratio_ratio: float
    fill_ratio_ratio: float
    deformation_rate_per_sec: float
    confidence: float
    warning: bool
    stop: bool
    state: str
    baseline_age_sec: float = 0.0

    def as_dict(self) -> dict[str, object]:
        return {
            'baseline_ready': self.baseline_ready,
            'deformation_ratio': self.deformation_ratio,
            'short_side_ratio': self.short_side_ratio,
            'area_ratio': self.area_ratio,
            'aspect_ratio_ratio': self.aspect_ratio_ratio,
            'fill_ratio_ratio': self.fill_ratio_ratio,
            'deformation_rate_per_sec': self.deformation_rate_per_sec,
            'confidence': self.confidence,
            'warning': self.warning,
            'stop': self.stop,
            'state': self.state,
            'baseline_age_sec': self.baseline_age_sec,
        }


@dataclass(frozen=True)
class DeformationConfig:
    baseline_samples: int = 5
    warning_ratio: float = 0.03
    stop_ratio: float = 0.06
    confirm_frames: int = 2
    smoothing_alpha: float = 0.35
    minimum_confidence: float = 0.50

    def __post_init__(self) -> None:
        if self.baseline_samples < 1:
            raise ValueError('baseline_samples must be at least 1')
        if not 0.0 < self.warning_ratio < self.stop_ratio:
            raise ValueError('require 0 < warning_ratio < stop_ratio')
        if self.confirm_frames < 1:
            raise ValueError('confirm_frames must be at least 1')
        if not 0.0 < self.smoothing_alpha <= 1.0:
            raise ValueError('smoothing_alpha must be in (0, 1]')
        if not 0.0 <= self.minimum_confidence <= 1.0:
            raise ValueError('minimum_confidence must be in [0, 1]')


def _empty_snapshot(state: str = 'NO_BASELINE') -> DeformationSnapshot:
    return DeformationSnapshot(
        baseline_ready=False,
        deformation_ratio=0.0,
        short_side_ratio=1.0,
        area_ratio=1.0,
        aspect_ratio_ratio=1.0,
        fill_ratio_ratio=1.0,
        deformation_rate_per_sec=0.0,
        confidence=0.0,
        warning=False,
        stop=False,
        state=state,
    )


def measure_mask_shape(
    mask: np.ndarray,
    minimum_area_ratio: float = 0.0,
) -> Optional[ShapeMetrics]:
    """Return robust geometry for the largest external mask contour.

    ``minAreaRect`` makes the short-side measurement almost independent of the
    tube's image-plane rotation, which is important for a cylindrical paper
    tube.  The mask area and fill ratio remain useful supporting indicators for
    local dents or buckling.
    """
    if mask.ndim != 2:
        raise ValueError('mask must be a 2D array')
    if minimum_area_ratio < 0.0:
        raise ValueError('minimum_area_ratio must be non-negative')
    binary = np.asarray(mask > 0, dtype=np.uint8)
    height, width = binary.shape
    if height == 0 or width == 0:
        return None
    area_ratio = float(cv2.countNonZero(binary)) / float(height * width)
    if area_ratio < minimum_area_ratio:
        return None
    contours, _ = cv2.findContours(
        binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(contour))
    if area <= 0.0:
        return None
    (center_x, center_y), (rect_w, rect_h), _angle = cv2.minAreaRect(contour)
    if rect_w <= 0.0 or rect_h <= 0.0:
        return None
    short_side = float(min(rect_w, rect_h))
    long_side = float(max(rect_w, rect_h))
    rect_area = float(rect_w * rect_h)
    fill_ratio = float(np.clip(area / max(rect_area, 1e-9), 0.0, 1.0))
    hull = cv2.convexHull(contour)
    hull_area = float(cv2.contourArea(hull))
    solidity = float(np.clip(area / max(hull_area, 1e-9), 0.0, 1.0))
    perimeter = float(cv2.arcLength(contour, True))
    bbox = tuple(int(value) for value in cv2.boundingRect(contour))
    aspect_ratio = long_side / max(short_side, 1e-9)
    return ShapeMetrics(
        area_px=area,
        bbox=bbox,
        center_px=(float(center_x), float(center_y)),
        short_side_px=short_side,
        long_side_px=long_side,
        aspect_ratio=float(aspect_ratio),
        fill_ratio=fill_ratio,
        solidity=solidity,
        perimeter_px=perimeter,
    )


def _median_shape(samples: Sequence[ShapeMetrics]) -> ShapeMetrics:
    def median(values: Sequence[float]) -> float:
        return float(np.median(np.asarray(values, dtype=np.float64)))

    return ShapeMetrics(
        area_px=median([sample.area_px for sample in samples]),
        bbox=samples[0].bbox,
        center_px=(
            median([sample.center_px[0] for sample in samples]),
            median([sample.center_px[1] for sample in samples]),
        ),
        short_side_px=median([sample.short_side_px for sample in samples]),
        long_side_px=median([sample.long_side_px for sample in samples]),
        aspect_ratio=median([sample.aspect_ratio for sample in samples]),
        fill_ratio=median([sample.fill_ratio for sample in samples]),
        solidity=median([sample.solidity for sample in samples]),
        perimeter_px=median([sample.perimeter_px for sample in samples]),
    )


class DeformationTracker:
    """Capture a no-load baseline and report relative shape changes."""

    def __init__(self, config: DeformationConfig) -> None:
        self.config = config
        self._baseline_samples: list[ShapeMetrics] = []
        self._baseline: Optional[ShapeMetrics] = None
        self._baseline_time = 0.0
        self._smoothed: Optional[ShapeMetrics] = None
        self._warning_count = 0
        self._stop_count = 0
        self._last_ratio: Optional[float] = None
        self._last_update_time: Optional[float] = None
        self._last_rate = 0.0
        self._last_snapshot = _empty_snapshot()

    @property
    def baseline_ready(self) -> bool:
        return self._baseline is not None

    @property
    def snapshot(self) -> DeformationSnapshot:
        return self._last_snapshot

    def reset(self) -> None:
        self._baseline_samples.clear()
        self._baseline = None
        self._baseline_time = 0.0
        self._smoothed = None
        self._warning_count = 0
        self._stop_count = 0
        self._last_ratio = None
        self._last_update_time = None
        self._last_rate = 0.0
        self._last_snapshot = _empty_snapshot()

    def update(
        self,
        metrics: Optional[ShapeMetrics],
        now: float,
        capture_baseline: bool = False,
    ) -> DeformationSnapshot:
        if metrics is None:
            state = 'NO_BASELINE' if self._baseline is None else 'LOW_CONFIDENCE'
            self._warning_count = 0
            self._stop_count = 0
            self._last_snapshot = DeformationSnapshot(
                baseline_ready=self._baseline is not None,
                deformation_ratio=0.0,
                short_side_ratio=1.0,
                area_ratio=1.0,
                aspect_ratio_ratio=1.0,
                fill_ratio_ratio=1.0,
                deformation_rate_per_sec=0.0,
                confidence=0.0,
                warning=False,
                stop=False,
                state=state,
                baseline_age_sec=(
                    max(0.0, now - self._baseline_time)
                    if self._baseline is not None else 0.0),
            )
            return self._last_snapshot

        if self._baseline is None:
            if capture_baseline:
                self._baseline_samples.append(metrics)
                if len(self._baseline_samples) >= self.config.baseline_samples:
                    self._baseline = _median_shape(self._baseline_samples)
                    self._baseline_time = now
                    self._smoothed = self._baseline
            state = (
                'BASELINE_READY' if self._baseline is not None
                else 'CAPTURING_BASELINE' if capture_baseline
                else 'NO_BASELINE'
            )
            self._last_snapshot = _empty_snapshot(state)
            if self._baseline is not None:
                self._last_snapshot = DeformationSnapshot(
                    baseline_ready=True,
                    deformation_ratio=0.0,
                    short_side_ratio=1.0,
                    area_ratio=1.0,
                    aspect_ratio_ratio=1.0,
                    fill_ratio_ratio=1.0,
                    deformation_rate_per_sec=0.0,
                    confidence=1.0,
                    warning=False,
                    stop=False,
                    state='BASELINE_READY',
                )
            return self._last_snapshot

        if self._smoothed is None:
            self._smoothed = metrics
        else:
            alpha = self.config.smoothing_alpha
            self._smoothed = ShapeMetrics(
                area_px=self._smoothed.area_px + alpha * (
                    metrics.area_px - self._smoothed.area_px),
                bbox=metrics.bbox,
                center_px=(
                    self._smoothed.center_px[0] + alpha * (
                        metrics.center_px[0] - self._smoothed.center_px[0]),
                    self._smoothed.center_px[1] + alpha * (
                        metrics.center_px[1] - self._smoothed.center_px[1]),
                ),
                short_side_px=self._smoothed.short_side_px + alpha * (
                    metrics.short_side_px - self._smoothed.short_side_px),
                long_side_px=self._smoothed.long_side_px + alpha * (
                    metrics.long_side_px - self._smoothed.long_side_px),
                aspect_ratio=self._smoothed.aspect_ratio + alpha * (
                    metrics.aspect_ratio - self._smoothed.aspect_ratio),
                fill_ratio=self._smoothed.fill_ratio + alpha * (
                    metrics.fill_ratio - self._smoothed.fill_ratio),
                solidity=self._smoothed.solidity + alpha * (
                    metrics.solidity - self._smoothed.solidity),
                perimeter_px=self._smoothed.perimeter_px + alpha * (
                    metrics.perimeter_px - self._smoothed.perimeter_px),
            )

        assert self._baseline is not None
        current = self._smoothed
        short_ratio = current.short_side_px / max(
            self._baseline.short_side_px, 1e-9)
        area_ratio = current.area_px / max(self._baseline.area_px, 1e-9)
        aspect_ratio_ratio = current.aspect_ratio / max(
            self._baseline.aspect_ratio, 1e-9)
        fill_ratio_ratio = current.fill_ratio / max(
            self._baseline.fill_ratio, 1e-9)

        # Short-side contraction is the primary signal for a squeezed tube.
        # Aspect-ratio growth captures ovalization, while the smaller area term
        # catches local dents without letting ordinary occlusion dominate.
        deformation_ratio = max(
            0.0,
            1.0 - short_ratio,
            aspect_ratio_ratio - 1.0,
            0.25 * (1.0 - area_ratio),
        )

        confidence = 1.0
        if area_ratio < 0.45:
            confidence = max(0.0, area_ratio / 0.45)
        elif area_ratio > 2.5:
            confidence = max(0.0, 2.5 / area_ratio)
        if short_ratio <= 0.0 or short_ratio > 3.0:
            confidence = 0.0

        previous_ratio = self._last_ratio
        if previous_ratio is not None and self._last_update_time is not None:
            dt = max(1e-6, now - self._last_update_time)
            self._last_rate = (deformation_ratio - previous_ratio) / dt
        self._last_ratio = deformation_ratio
        self._last_update_time = now

        valid = confidence >= self.config.minimum_confidence
        if valid and deformation_ratio >= self.config.warning_ratio:
            self._warning_count += 1
        else:
            self._warning_count = 0
        if valid and deformation_ratio >= self.config.stop_ratio:
            self._stop_count += 1
        else:
            self._stop_count = 0

        stop = self._stop_count >= self.config.confirm_frames
        warning = (
            self._warning_count >= self.config.confirm_frames and not stop)
        if stop:
            state = 'STOP'
        elif warning:
            state = 'WARNING'
        elif not valid:
            state = 'LOW_CONFIDENCE'
        else:
            state = 'NORMAL'

        self._last_snapshot = DeformationSnapshot(
            baseline_ready=True,
            deformation_ratio=float(deformation_ratio),
            short_side_ratio=float(short_ratio),
            area_ratio=float(area_ratio),
            aspect_ratio_ratio=float(aspect_ratio_ratio),
            fill_ratio_ratio=float(fill_ratio_ratio),
            deformation_rate_per_sec=float(self._last_rate),
            confidence=float(confidence),
            warning=bool(warning or stop),
            stop=bool(stop),
            state=state,
            baseline_age_sec=max(0.0, now - self._baseline_time),
        )
        return self._last_snapshot
