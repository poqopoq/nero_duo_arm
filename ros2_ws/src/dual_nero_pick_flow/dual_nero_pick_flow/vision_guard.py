"""Force-plateau detection used to gate the visual deformation guard."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Optional


@dataclass(frozen=True)
class ForceQuietConfig:
    window_sec: float = 0.80
    minimum_samples: int = 10
    normal_span_n: float = 0.20
    normal_slope_n_per_s: float = 0.15
    minimum_normal_force_n: float = 0.30
    minimum_closure_counts: int = 2

    def __post_init__(self) -> None:
        if self.window_sec <= 0.0:
            raise ValueError('window_sec must be positive')
        if self.minimum_samples < 3:
            raise ValueError('minimum_samples must be at least 3')
        if self.normal_span_n <= 0.0:
            raise ValueError('normal_span_n must be positive')
        if self.normal_slope_n_per_s <= 0.0:
            raise ValueError('normal_slope_n_per_s must be positive')
        if self.minimum_normal_force_n < 0.0:
            raise ValueError('minimum_normal_force_n must be non-negative')
        if self.minimum_closure_counts < 0:
            raise ValueError('minimum_closure_counts must be non-negative')


@dataclass(frozen=True)
class ForceQuietSnapshot:
    quiet: bool
    normal_span_n: float
    normal_slope_n_per_s: float
    closure_counts: float
    mean_normal_n: float
    samples: int


class ForceQuietDetector:
    """Detect a force plateau while the gripper command is still advancing.

    Tangential force is intentionally not part of this decision.  The OP3
    unloaded tangential residual is around 0.1 N, while grip progress is encoded
    in the normal force and gripper closure.  Tangential force is handled by the
    adaptive node's calibrated deadband and slip detector.
    """

    def __init__(self, config: ForceQuietConfig) -> None:
        self.config = config
        self._samples: Deque[tuple[float, float, Optional[float]]] = deque()
        self._last_snapshot = ForceQuietSnapshot(
            False, 0.0, 0.0, 0.0, 0.0, 0)

    @property
    def snapshot(self) -> ForceQuietSnapshot:
        return self._last_snapshot

    def reset(self) -> None:
        self._samples.clear()
        self._last_snapshot = ForceQuietSnapshot(
            False, 0.0, 0.0, 0.0, 0.0, 0)

    def observe(
        self,
        now: float,
        normal_force: float,
        command_position: Optional[float],
    ) -> None:
        if not math.isfinite(now) or not math.isfinite(normal_force):
            return
        command = (
            float(command_position)
            if command_position is not None and math.isfinite(command_position)
            else None
        )
        self._samples.append((float(now), float(normal_force), command))
        cutoff = float(now) - self.config.window_sec
        while self._samples and self._samples[0][0] < cutoff:
            self._samples.popleft()

    def assess(self) -> ForceQuietSnapshot:
        samples = list(self._samples)
        if len(samples) < self.config.minimum_samples:
            self._last_snapshot = ForceQuietSnapshot(
                False, 0.0, 0.0, 0.0, 0.0, len(samples))
            return self._last_snapshot

        times = [sample[0] for sample in samples]
        normals = [sample[1] for sample in samples]
        commands = [sample[2] for sample in samples if sample[2] is not None]
        mean_normal = sum(normals) / len(normals)
        normal_span = max(normals) - min(normals)
        closure_counts = (
            max(commands) - min(commands) if commands else 0.0)

        mean_time = sum(times) / len(times)
        denominator = sum((value - mean_time) ** 2 for value in times)
        if denominator <= 1e-12:
            slope = 0.0
        else:
            slope = sum(
                (time_value - mean_time) * (force - mean_normal)
                for time_value, force in zip(times, normals)
            ) / denominator

        quiet = (
            mean_normal >= self.config.minimum_normal_force_n
            and normal_span <= self.config.normal_span_n
            and abs(slope) <= self.config.normal_slope_n_per_s
            and closure_counts >= self.config.minimum_closure_counts
        )
        self._last_snapshot = ForceQuietSnapshot(
            quiet=bool(quiet),
            normal_span_n=float(normal_span),
            normal_slope_n_per_s=float(slope),
            closure_counts=float(closure_counts),
            mean_normal_n=float(mean_normal),
            samples=len(samples),
        )
        return self._last_snapshot
