"""Deterministic joint-reference shaping for the NERO VLA bridge.

The policy produces discrete action targets.  This module turns those targets
into a continuous position/velocity reference subject to velocity,
acceleration, and optional jerk limits.  It intentionally has no ROS imports so
it can be unit tested without a ROS graph.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np


def _vector(values: Sequence[float], size: int, name: str) -> np.ndarray:
    vector = np.asarray(list(values), dtype=np.float64)
    if vector.shape != (size,):
        raise ValueError(f'{name} must contain {size} values, got {vector.shape}')
    if not np.all(np.isfinite(vector)):
        raise ValueError(f'{name} contains a non-finite value')
    return vector


def _smoothstep(value: float) -> float:
    value = min(1.0, max(0.0, value))
    return value * value * (3.0 - 2.0 * value)


@dataclass(frozen=True)
class ShapedReference:
    position: list[float]
    velocity: list[float]
    acceleration: list[float]
    target: list[float]
    tracking_error_rad: float
    filtered_tracking_error_rad: float
    velocity_scale: float


class JointReferenceShaper:
    """Second-order reference shaper with target crossfading.

    The shaper tracks a target using a velocity-limited, acceleration-limited
    controller.  A new target is blended from the previous effective target
    over ``blend_sec``; this avoids a discontinuous target step when a new
    action/chunk arrives.  Measured joint positions can reduce the allowed
    velocity when tracking error grows.
    """

    def __init__(
        self,
        velocity_limits: Sequence[float],
        acceleration_limits: Sequence[float],
        *,
        jerk_limits: Sequence[float] | None = None,
        position_min: Sequence[float] | None = None,
        position_max: Sequence[float] | None = None,
        position_gain: float = 20.0,
        tracking_error_slow_rad: float = 0.10,
        tracking_error_high_rad: float = 0.35,
        tracking_error_min_velocity_scale: float = 0.15,
        tracking_error_filter_tau: float = 0.10,
        target_deadband_rad: float = 0.001,
    ) -> None:
        self._velocity_limits = _vector(
            velocity_limits, len(velocity_limits), 'velocity_limits')
        size = self._velocity_limits.size
        self._acceleration_limits = _vector(
            acceleration_limits, size, 'acceleration_limits')
        self._jerk_limits = (
            None
            if jerk_limits is None
            else _vector(jerk_limits, size, 'jerk_limits')
        )
        if np.any(self._velocity_limits <= 0.0):
            raise ValueError('velocity_limits must be positive')
        if np.any(self._acceleration_limits <= 0.0):
            raise ValueError('acceleration_limits must be positive')
        if self._jerk_limits is not None and np.any(self._jerk_limits <= 0.0):
            raise ValueError('jerk_limits must be positive')

        self._position_min = (
            np.full(size, -np.inf)
            if position_min is None
            else _vector(position_min, size, 'position_min')
        )
        self._position_max = (
            np.full(size, np.inf)
            if position_max is None
            else _vector(position_max, size, 'position_max')
        )
        if np.any(self._position_min >= self._position_max):
            raise ValueError('position_min must be below position_max')

        if not math.isfinite(position_gain) or position_gain <= 0.0:
            raise ValueError('position_gain must be positive')
        if tracking_error_slow_rad < 0.0:
            raise ValueError('tracking_error_slow_rad must be non-negative')
        if tracking_error_high_rad <= tracking_error_slow_rad:
            raise ValueError(
                'tracking_error_high_rad must exceed tracking_error_slow_rad')
        if not 0.0 < tracking_error_min_velocity_scale <= 1.0:
            raise ValueError(
                'tracking_error_min_velocity_scale must be in (0, 1]')
        if tracking_error_filter_tau < 0.0:
            raise ValueError('tracking_error_filter_tau must be non-negative')
        if target_deadband_rad < 0.0:
            raise ValueError('target_deadband_rad must be non-negative')

        self._position_gain = float(position_gain)
        self._tracking_slow = float(tracking_error_slow_rad)
        self._tracking_high = float(tracking_error_high_rad)
        self._tracking_min_scale = float(tracking_error_min_velocity_scale)
        self._tracking_filter_tau = float(tracking_error_filter_tau)
        self._target_deadband = float(target_deadband_rad)

        self._position = np.zeros(size, dtype=np.float64)
        self._velocity = np.zeros(size, dtype=np.float64)
        self._acceleration = np.zeros(size, dtype=np.float64)
        self._target_start = np.zeros(size, dtype=np.float64)
        self._target_end = np.zeros(size, dtype=np.float64)
        self._blend_start = 0.0
        self._blend_duration = 0.0
        self._requested_target = np.zeros(size, dtype=np.float64)
        self._has_requested_target = False
        self._filtered_tracking_error = 0.0
        self._last_time: float | None = None
        self._initialized = False

    @property
    def initialized(self) -> bool:
        return self._initialized

    def reset(self, position: Sequence[float], now: float) -> None:
        values = _vector(position, self._position.size, 'position')
        values = np.clip(values, self._position_min, self._position_max)
        self._position = values
        self._velocity = np.zeros_like(values)
        self._acceleration = np.zeros_like(values)
        self._target_start = values.copy()
        self._target_end = values.copy()
        self._requested_target = values.copy()
        self._has_requested_target = False
        self._blend_start = float(now)
        self._blend_duration = 0.0
        self._filtered_tracking_error = 0.0
        self._last_time = float(now)
        self._initialized = True

    def set_target(
        self,
        target: Sequence[float],
        now: float,
        *,
        blend_sec: float = 0.0,
    ) -> None:
        values = _vector(target, self._position.size, 'target')
        values = np.clip(values, self._position_min, self._position_max)
        if not self._initialized:
            self.reset(values, now)
            return
        if not self._has_requested_target:
            accepted = values
            self._has_requested_target = True
        elif self._target_deadband > 0.0:
            # Suppress alternating sub-threshold target noise while still
            # accumulating slow drift in the requested target.
            changed = np.abs(values - self._requested_target) >= self._target_deadband
            accepted = self._requested_target.copy()
            accepted[changed] = values[changed]
        else:
            accepted = values
        self._requested_target = accepted.copy()
        self._target_start = self._effective_target(float(now))
        self._target_end = accepted
        self._blend_start = float(now)
        self._blend_duration = max(0.0, float(blend_sec))

    def _effective_target(self, now: float) -> np.ndarray:
        if self._blend_duration <= 0.0:
            return self._target_end.copy()
        alpha = (float(now) - self._blend_start) / self._blend_duration
        weight = _smoothstep(alpha)
        return self._target_start + weight * (self._target_end - self._target_start)

    def _tracking_scale(self, tracking_error: float) -> float:
        if tracking_error <= self._tracking_slow:
            return 1.0
        if tracking_error >= self._tracking_high:
            return self._tracking_min_scale
        fraction = (
            (tracking_error - self._tracking_slow)
            / (self._tracking_high - self._tracking_slow)
        )
        return 1.0 - fraction * (1.0 - self._tracking_min_scale)

    def step(
        self,
        now: float,
        measured_position: Sequence[float] | None = None,
    ) -> ShapedReference:
        if not self._initialized or self._last_time is None:
            raise RuntimeError('reference shaper is not initialized')

        now = float(now)
        dt = now - self._last_time
        if dt <= 0.0:
            target = self._effective_target(now)
            return self._snapshot(target, 0.0, 1.0)
        # A large scheduling gap must not produce a huge integration step.
        dt = min(dt, 0.05)

        target = self._effective_target(now)
        tracking_error = 0.0
        if measured_position is not None:
            measured = _vector(
                measured_position, self._position.size, 'measured_position')
            tracking_error = float(np.max(np.abs(measured - self._position)))
            if self._tracking_filter_tau > 0.0:
                alpha = 1.0 - math.exp(-dt / self._tracking_filter_tau)
                self._filtered_tracking_error += alpha * (
                    tracking_error - self._filtered_tracking_error)
            else:
                self._filtered_tracking_error = tracking_error
        scale = self._tracking_scale(self._filtered_tracking_error)

        velocity_limit = self._velocity_limits * scale
        acceleration_limit = self._acceleration_limits * scale
        error = target - self._position

        # Acceleration-limited PD law.  Critical damping avoids the
        # low-frequency overshoot/oscillation that a position-only clamp or a
        # hard target snap would introduce.
        damping_gain = 2.0 * math.sqrt(self._position_gain)
        desired_acceleration = np.clip(
            self._position_gain * error - damping_gain * self._velocity,
            -acceleration_limit,
            acceleration_limit,
        )
        if self._jerk_limits is not None:
            jerk_limit = self._jerk_limits * scale
            desired_acceleration = np.clip(
                desired_acceleration,
                self._acceleration - jerk_limit * dt,
                self._acceleration + jerk_limit * dt,
            )

        previous_velocity = self._velocity.copy()
        self._velocity = np.clip(
            self._velocity + desired_acceleration * dt,
            -velocity_limit,
            velocity_limit,
        )
        self._position = self._position + self._velocity * dt

        bounded = np.clip(self._position, self._position_min, self._position_max)
        hit_limit = bounded != self._position
        self._position = bounded
        self._velocity[hit_limit] = 0.0

        self._acceleration = (self._velocity - previous_velocity) / dt
        self._acceleration[hit_limit] = 0.0
        self._last_time = now
        return self._snapshot(target, tracking_error, scale)

    def _snapshot(
        self,
        target: np.ndarray,
        tracking_error: float,
        velocity_scale: float,
    ) -> ShapedReference:
        return ShapedReference(
            position=self._position.tolist(),
            velocity=self._velocity.tolist(),
            acceleration=self._acceleration.tolist(),
            target=target.tolist(),
            tracking_error_rad=tracking_error,
            filtered_tracking_error_rad=self._filtered_tracking_error,
            velocity_scale=velocity_scale,
        )


class CommandTimingMonitor:
    """Track command-gap jitter for a fixed-rate control loop."""

    def __init__(self, window: int = 300) -> None:
        if window < 2:
            raise ValueError('window must be at least 2')
        self._times: deque[float] = deque(maxlen=window)
        self._last_snapshot: dict[str, float | int] = {
            'samples': 0,
            'last_gap_ms': 0.0,
            'mean_gap_ms': 0.0,
            'jitter_ms': 0.0,
            'max_gap_ms': 0.0,
        }

    def record(self, now: float) -> dict[str, float | int]:
        self._times.append(float(now))
        if len(self._times) < 2:
            self._last_snapshot = {
                'samples': len(self._times),
                'last_gap_ms': 0.0,
                'mean_gap_ms': 0.0,
                'jitter_ms': 0.0,
                'max_gap_ms': 0.0,
            }
            return dict(self._last_snapshot)
        gaps = np.diff(np.asarray(self._times, dtype=np.float64)) * 1000.0
        self._last_snapshot = {
            'samples': len(self._times),
            'last_gap_ms': float(gaps[-1]),
            'mean_gap_ms': float(np.mean(gaps)),
            'jitter_ms': float(np.std(gaps)),
            'max_gap_ms': float(np.max(gaps)),
        }
        return dict(self._last_snapshot)

    def snapshot(self) -> dict[str, float | int]:
        return dict(self._last_snapshot)

    def clear(self) -> None:
        self._times.clear()
        self._last_snapshot = {
            'samples': 0,
            'last_gap_ms': 0.0,
            'mean_gap_ms': 0.0,
            'jitter_ms': 0.0,
            'max_gap_ms': 0.0,
        }
