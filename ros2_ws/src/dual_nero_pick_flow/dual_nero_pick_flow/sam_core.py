"""Pure helpers for depth-prompted SAM segmentation."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence

import cv2
import numpy as np


@dataclass(frozen=True)
class MaskStats:
    detected: bool
    in_grasp_zone: bool
    area_ratio: float
    bbox: Optional[tuple[int, int, int, int]]
    center_px: Optional[tuple[int, int]]


def zone_to_pixels(
    zone: Sequence[float], width: int, height: int
) -> tuple[int, int, int, int]:
    if len(zone) != 4:
        raise ValueError('grasp zone must contain 4 normalized values')
    x0, y0, x1, y1 = (float(value) for value in zone)
    px0 = max(0, min(width - 1, int(round(min(x0, x1) * width))))
    px1 = max(0, min(width - 1, int(round(max(x0, x1) * width))))
    py0 = max(0, min(height - 1, int(round(min(y0, y1) * height))))
    py1 = max(0, min(height - 1, int(round(max(y0, y1) * height))))
    return px0, py0, px1, py1


def select_prompt_from_depth(
    depth_m: np.ndarray,
    grasp_zone: Sequence[float],
    target_depth_m: float,
    depth_tolerance_m: float,
) -> Optional[tuple[int, int]]:
    """Choose a stable point prompt inside the grasp zone.

    Pixels with depth close to the target are preferred, then the candidate
    closest to the zone center is selected.
    """
    if depth_m.ndim != 2:
        raise ValueError('depth must be a 2D array')
    if target_depth_m <= 0.0 or depth_tolerance_m <= 0.0:
        raise ValueError('target depth and tolerance must be positive')
    height, width = depth_m.shape
    x0, y0, x1, y1 = zone_to_pixels(grasp_zone, width, height)
    roi = np.asarray(depth_m[y0:y1 + 1, x0:x1 + 1], dtype=np.float64)
    valid = np.isfinite(roi) & (roi > 0.0)
    valid &= np.abs(roi - target_depth_m) <= depth_tolerance_m
    if not np.any(valid):
        return None
    ys, xs = np.nonzero(valid)
    depths = roi[ys, xs]
    median_depth = float(np.median(depths))
    center_x = 0.5 * (x0 + x1)
    center_y = 0.5 * (y0 + y1)
    scores = np.abs(depths - median_depth) + 1e-4 * (
        (xs + x0 - center_x) ** 2 + (ys + y0 - center_y) ** 2
    ) ** 0.5
    best = int(np.argmin(scores))
    return int(xs[best] + x0), int(ys[best] + y0)


def mask_stats(
    mask: np.ndarray,
    grasp_zone: Sequence[float],
    minimum_area_ratio: float,
) -> MaskStats:
    if mask.ndim != 2:
        raise ValueError('mask must be a 2D array')
    height, width = mask.shape
    binary = np.asarray(mask > 0, dtype=np.uint8)
    area = int(cv2.countNonZero(binary))
    area_ratio = area / float(max(1, height * width))
    if area_ratio < minimum_area_ratio or area == 0:
        return MaskStats(False, False, area_ratio, None, None)
    ys, xs = np.nonzero(binary)
    x0 = int(xs.min())
    y0 = int(ys.min())
    x1 = int(xs.max())
    y1 = int(ys.max())
    bbox = (x0, y0, x1 - x0 + 1, y1 - y0 + 1)
    center = (int(round(float(xs.mean()))), int(round(float(ys.mean()))))
    zx0, zy0, zx1, zy1 = zone_to_pixels(grasp_zone, width, height)
    in_zone = zx0 <= center[0] <= zx1 and zy0 <= center[1] <= zy1
    return MaskStats(True, in_zone, area_ratio, bbox, center)


def median_depth_in_mask(
    depth_m: np.ndarray,
    mask: np.ndarray,
    minimum_valid_ratio: float,
) -> tuple[bool, Optional[float], float]:
    if depth_m.shape != mask.shape:
        raise ValueError('depth and mask shapes must match')
    selected = np.asarray(depth_m[mask > 0], dtype=np.float64)
    if selected.size == 0:
        return False, None, 0.0
    valid = np.isfinite(selected) & (selected > 0.0)
    ratio = float(np.count_nonzero(valid)) / float(selected.size)
    if ratio < minimum_valid_ratio or not np.any(valid):
        return False, None, ratio
    return True, float(np.median(selected[valid])), ratio


def draw_sam_overlay(
    image_bgr: np.ndarray,
    mask: np.ndarray,
    stats: MaskStats,
    grasp_zone: Sequence[float],
    prompt_px: Optional[tuple[int, int]],
    depth_m: Optional[float],
    grasp_ready: bool,
) -> np.ndarray:
    image = image_bgr.copy()
    height, width = image.shape[:2]
    zx0, zy0, zx1, zy1 = zone_to_pixels(grasp_zone, width, height)
    cv2.rectangle(image, (zx0, zy0), (zx1, zy1), (0, 255, 255), 2)
    if mask is not None and np.any(mask):
        colors = np.zeros_like(image)
        colors[:, :] = (0, 180, 0)
        selected = mask > 0
        image[selected] = cv2.addWeighted(
            image[selected], 0.55, colors[selected], 0.45, 0.0)
        contours, _ = cv2.findContours(
            np.asarray(mask > 0, dtype=np.uint8),
            cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(image, contours, -1, (0, 255, 0), 2)
    if stats.bbox is not None:
        x, y, w, h = stats.bbox
        cv2.rectangle(image, (x, y), (x + w, y + h), (0, 255, 0), 2)
    if prompt_px is not None:
        cv2.circle(image, prompt_px, 6, (255, 0, 255), -1)
    depth_text = 'depth=invalid' if depth_m is None else f'depth={depth_m:.3f}m'
    text = f'SAM {depth_text} ready={str(grasp_ready).lower()}'
    cv2.putText(
        image, text, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
        (0, 255, 0) if grasp_ready else (0, 0, 255), 2)
    return image
