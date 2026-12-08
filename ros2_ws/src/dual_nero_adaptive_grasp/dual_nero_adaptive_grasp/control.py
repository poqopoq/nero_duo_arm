"""Control primitives for adaptive two-finger grasping.

The module deliberately has no ROS dependency so the force-control and
slip-detection behaviour can be tested without hardware.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Iterable, Optional


EPSILON = 1e-9


@dataclass(frozen=True)
class ForceMapping:
    """Maps one six-axis sample into normal and tangential components."""

    normal_axis: int
    tangent_axis_1: int
    tangent_axis_2: int
    normal_sign: float = 1.0
    scale: float = 1.0
    normal_vector: Optional[tuple[float, float, float]] = None

    def __post_init__(self) -> None:
        axes = (self.normal_axis, self.tangent_axis_1, self.tangent_axis_2)
        if any(axis < 0 or axis > 5 for axis in axes):
            raise ValueError('force axes must be in the range 0..5')
        if len(set(axes)) != 3:
            raise ValueError('normal and tangent axes must be distinct')
        if self.normal_sign == 0.0:
            raise ValueError('normal_sign must be non-zero')
        if self.scale <= 0.0:
            raise ValueError('scale must be positive')
        if self.normal_vector is not None:
            if len(self.normal_vector) != 3:
                raise ValueError('normal_vector must contain 3 values')
            norm = math.sqrt(sum(value * value for value in self.normal_vector))
            if not math.isfinite(norm) or norm <= EPSILON:
                raise ValueError('normal_vector must have non-zero norm')

    def project(
        self,
        sample: Iterable[float],
        zero: Iterable[float],
    ) -> tuple[float, float]:
        """Return ``(normal, tangential_magnitude)`` in calibrated units."""
        values = tuple(float(value) for value in sample)
        offsets = tuple(float(value) for value in zero)
        if len(values) < 6 or len(offsets) < 6:
            raise ValueError('six-axis samples and zero offsets need 6 values')

        if self.normal_vector is not None:
            vector = tuple(
                (values[index] - offsets[index]) * self.scale
                for index in range(3)
            )
            norm = math.sqrt(sum(value * value for value in self.normal_vector))
            unit = tuple(value / norm for value in self.normal_vector)
            projected = sum(
                force * direction for force, direction in zip(vector, unit))
            tangent_vector = tuple(
                force - projected * direction
                for force, direction in zip(vector, unit)
            )
            # normal_vector already defines the inward direction. Do not apply
            # the legacy single-axis sign a second time.
            normal = projected
            tangent = math.sqrt(sum(value * value for value in tangent_vector))
            return max(0.0, normal), tangent

        normal = self.normal_sign * (
            values[self.normal_axis] - offsets[self.normal_axis]
        ) * self.scale
        tangent_1 = (
            values[self.tangent_axis_1] - offsets[self.tangent_axis_1]
        ) * self.scale
        tangent_2 = (
            values[self.tangent_axis_2] - offsets[self.tangent_axis_2]
        ) * self.scale
        return max(0.0, normal), math.hypot(tangent_1, tangent_2)


@dataclass(frozen=True)
class FingerForce:
    normal: float
    tangent: float

    @property
    def ratio(self) -> float:
        if self.normal <= EPSILON:
            return 0.0
        return self.tangent / self.normal


@dataclass(frozen=True)
class ForcePair:
    """Calibrated forces from both fingertips.

    ``normal`` is the conservative minimum of the two fingertips.  This keeps
    the force target tied to the weaker contact and prevents one face from
    hiding a loss of contact on the other.
    """

    face_a: FingerForce
    face_b: FingerForce
    contact_threshold: float

    @property
    def normal(self) -> float:
        return min(self.face_a.normal, self.face_b.normal)

    @property
    def mean_normal(self) -> float:
        return 0.5 * (self.face_a.normal + self.face_b.normal)

    @property
    def tangent(self) -> float:
        return 0.5 * (self.face_a.tangent + self.face_b.tangent)

    @property
    def max_ratio(self) -> float:
        if not self.both_contact:
            return 0.0
        return max(self.face_a.ratio, self.face_b.ratio)

    @property
    def both_contact(self) -> bool:
        return (
            self.face_a.normal >= self.contact_threshold
            and self.face_b.normal >= self.contact_threshold
        )

    @property
    def asymmetry(self) -> float:
        denominator = max(self.face_a.normal, self.face_b.normal, EPSILON)
        return abs(self.face_a.normal - self.face_b.normal) / denominator


def project_pair(
    sample_a: Iterable[float],
    sample_b: Iterable[float],
    zero_a: Iterable[float],
    zero_b: Iterable[float],
    mapping_a: ForceMapping,
    mapping_b: ForceMapping,
    contact_threshold: float,
    tangent_deadband: float = 0.0,
) -> ForcePair:
    """Project a pair of six-axis samples into normal/tangential forces.

    ``tangent_deadband`` removes the repeatable no-load tangential residual
    before contact detection and slip-ratio calculations.  The current OP3
    fingertips show roughly 0.1 N tangential force while unloaded, even after
    the six-axis tare; treating that residual as contact would make the slip
    guard noisy and would hide small real tangential changes.
    """
    if not math.isfinite(tangent_deadband) or tangent_deadband < 0.0:
        raise ValueError('tangent_deadband must be finite and non-negative')
    normal_a, tangent_a = mapping_a.project(sample_a, zero_a)
    normal_b, tangent_b = mapping_b.project(sample_b, zero_b)
    tangent_a = max(0.0, tangent_a - tangent_deadband)
    tangent_b = max(0.0, tangent_b - tangent_deadband)
    return ForcePair(
        face_a=FingerForce(normal_a, tangent_a),
        face_b=FingerForce(normal_b, tangent_b),
        contact_threshold=contact_threshold,
    )


class StiffnessEstimator:
    """Least-squares estimate of local d(normal force) / d(position)."""

    def __init__(
        self,
        window_size: int = 10,
        minimum_span: float = 1.0,
        minimum_slope: float = 1e-8,
    ) -> None:
        if window_size < 2:
            raise ValueError('window_size must be at least 2')
        if minimum_span <= 0.0:
            raise ValueError('minimum_span must be positive')
        if minimum_slope <= 0.0:
            raise ValueError('minimum_slope must be positive')
        self._points: Deque[tuple[float, float]] = deque(maxlen=window_size)
        self._minimum_span = minimum_span
        self._minimum_slope = minimum_slope

    def reset(self) -> None:
        self._points.clear()

    def add_point(self, position: float, force: float) -> None:
        if not math.isfinite(position) or not math.isfinite(force):
            return
        self._points.append((float(position), float(force)))

    def __len__(self) -> int:
        return len(self._points)

    def estimate(self) -> Optional[float]:
        if len(self._points) < 2:
            return None
        xs = [point[0] for point in self._points]
        ys = [point[1] for point in self._points]
        if max(xs) - min(xs) < self._minimum_span:
            return None
        mean_x = sum(xs) / len(xs)
        mean_y = sum(ys) / len(ys)
        denominator = sum((x - mean_x) ** 2 for x in xs)
        if denominator <= EPSILON:
            return None
        slope = sum(
            (x - mean_x) * (y - mean_y)
            for x, y in zip(xs, ys)
        ) / denominator
        if slope < self._minimum_slope:
            return None
        return slope


@dataclass(frozen=True)
class StepDecision:
    delta: int
    reason: str
    predicted_force: Optional[float] = None


@dataclass(frozen=True)
class AdaptiveStepConfig:
    position_min: int = 0
    position_max: int = 950
    dx_min: int = 2
    dx_max: int = 15
    force_deadband: float = 0.15
    max_force: float = 10.0


class AdaptiveStepController:
    """Convert a force error and a local stiffness estimate into a position step."""

    def __init__(self, config: AdaptiveStepConfig) -> None:
        if config.position_max <= config.position_min:
            raise ValueError('position_max must exceed position_min')
        if config.dx_min <= 0 or config.dx_max < config.dx_min:
            raise ValueError('require 0 < dx_min <= dx_max')
        if config.force_deadband < 0.0:
            raise ValueError('force_deadband must be non-negative')
        if config.max_force <= 0.0:
            raise ValueError('max_force must be positive')
        self.config = config

    def decide(
        self,
        position: int,
        force: float,
        target_force: float,
        stiffness: Optional[float],
    ) -> StepDecision:
        config = self.config
        error = target_force - force

        if force > config.max_force:
            return StepDecision(-config.dx_min, 'over_max_force')
        if abs(error) <= config.force_deadband:
            return StepDecision(0, 'within_deadband', force)

        direction = 1 if error > 0.0 else -1
        if direction < 0 and force <= EPSILON:
            return StepDecision(0, 'no_force_to_release', force)

        if stiffness is None or stiffness <= 0.0:
            delta = direction * config.dx_min
            predicted = None
        else:
            requested = abs(error) / stiffness
            magnitude = min(
                float(config.dx_max),
                max(float(config.dx_min), requested),
            )
            delta = direction * int(round(magnitude))
            predicted = force + stiffness * delta

            # A low-resolution gripper can jump across the target.  If the
            # estimate says the requested step would overshoot substantially,
            # probe with one minimum step instead.
            if direction > 0 and predicted > target_force:
                overshoot = predicted - target_force
                allowed_overshoot = max(
                    config.force_deadband,
                    0.5 * max(error, 0.0),
                )
                if overshoot > allowed_overshoot:
                    delta = config.dx_min
                    predicted = force + stiffness * delta

        next_position = position + delta
        if next_position > config.position_max:
            return StepDecision(0, 'position_max', predicted)
        if next_position < config.position_min:
            return StepDecision(0, 'position_min', predicted)
        return StepDecision(delta, 'adaptive_step', predicted)


@dataclass(frozen=True)
class SlipSnapshot:
    risk: bool
    score: float
    ratio: float
    ratio_rise: float
    vibration_ratio: float
    normal_drop: float


@dataclass(frozen=True)
class SlipConfig:
    ratio_threshold: float = 0.60
    ratio_rise_threshold: float = 0.08
    vibration_threshold: float = 0.10
    normal_drop_threshold: float = 0.50
    minimum_normal_force: float = 0.10
    slow_ema_alpha: float = 0.05
    fast_ema_alpha: float = 0.40
    window_size: int = 128


class SlipDetector:
    """Detect slip risk from friction ratio, trend, vibration and force drop."""

    def __init__(self, config: SlipConfig) -> None:
        if config.ratio_threshold <= 0.0:
            raise ValueError('ratio_threshold must be positive')
        if config.ratio_rise_threshold <= 0.0:
            raise ValueError('ratio_rise_threshold must be positive')
        if config.vibration_threshold <= 0.0:
            raise ValueError('vibration_threshold must be positive')
        if config.normal_drop_threshold <= 0.0:
            raise ValueError('normal_drop_threshold must be positive')
        if config.window_size < 8:
            raise ValueError('window_size must be at least 8')
        self.config = config
        self._samples: Deque[tuple[float, float, float]] = deque(
            maxlen=config.window_size
        )
        self._slow_ratio: Optional[float] = None
        self._fast_ratio: Optional[float] = None
        self._slow_normal: Optional[float] = None
        self._last_time: Optional[float] = None

    def reset(self) -> None:
        self._samples.clear()
        self._slow_ratio = None
        self._fast_ratio = None
        self._slow_normal = None
        self._last_time = None

    def observe(
        self,
        now: float,
        normal_force: float,
        tangential_force: float,
        max_contact_ratio: float,
    ) -> None:
        if not all(math.isfinite(value) for value in (
            now, normal_force, tangential_force, max_contact_ratio
        )):
            return
        if self._last_time is not None and now <= self._last_time:
            return
        self._last_time = now
        normal = max(0.0, float(normal_force))
        tangent = max(0.0, float(tangential_force))
        ratio = max(0.0, float(max_contact_ratio))
        self._samples.append((now, normal, tangent))

        if self._slow_ratio is None:
            self._slow_ratio = ratio
            self._fast_ratio = ratio
            self._slow_normal = normal
            return

        self._slow_ratio += self.config.slow_ema_alpha * (
            ratio - self._slow_ratio
        )
        self._fast_ratio += self.config.fast_ema_alpha * (
            ratio - self._fast_ratio
        )
        self._slow_normal += self.config.slow_ema_alpha * (
            normal - self._slow_normal
        )

    def assess(self) -> SlipSnapshot:
        if (
            len(self._samples) < 8
            or self._last_time is None
            or self._slow_ratio is None
            or self._fast_ratio is None
            or self._slow_normal is None
        ):
            return SlipSnapshot(False, 0.0, 0.0, 0.0, 0.0, 0.0)

        _, normal, _ = self._samples[-1]
        if normal < self.config.minimum_normal_force:
            return SlipSnapshot(False, 0.0, 0.0, 0.0, 0.0, 0.0)

        ratio = self._fast_ratio
        ratio_rise = max(0.0, self._fast_ratio - self._slow_ratio)
        normal_drop = max(0.0, self._slow_normal - normal)
        vibration_ratio = self._vibration_ratio()

        ratio_score = ratio / self.config.ratio_threshold
        rise_score = ratio_rise / self.config.ratio_rise_threshold
        vibration_score = (
            vibration_ratio / self.config.vibration_threshold
        )
        drop_score = normal_drop / self.config.normal_drop_threshold
        score = max(ratio_score, rise_score, vibration_score, drop_score)

        ratio_and_change = (
            ratio_score >= 1.0
            and (rise_score >= 1.0 or vibration_score >= 1.0)
        )
        # Vibration alone is not enough: with a 1 kHz tactile stream, normal
        # sensor noise can otherwise be classified as continuous slip.  It
        # must accompany a high friction ratio.  A normal-force drop remains
        # an independent slip indicator.
        risk = (
            ratio_and_change
            or drop_score >= 1.0
            or ratio >= 0.95
        )
        return SlipSnapshot(
            risk=risk,
            score=score,
            ratio=ratio,
            ratio_rise=ratio_rise,
            vibration_ratio=vibration_ratio,
            normal_drop=normal_drop,
        )

    def _vibration_ratio(self) -> float:
        """Return tangential standard deviation relative to mean normal.

        This is deliberately dimensionless and independent of sample rate.
        The previous form differentiated consecutive 1 ms samples, so even
        tiny normal sensor noise produced enormous slip scores.
        """
        if len(self._samples) < 8:
            return 0.0
        samples = list(self._samples)
        normal_mean = sum(sample[1] for sample in samples) / len(samples)
        if normal_mean <= EPSILON:
            return 0.0
        tangent_mean = sum(sample[2] for sample in samples) / len(samples)
        variance = sum(
            (sample[2] - tangent_mean) ** 2 for sample in samples
        ) / len(samples)
        return math.sqrt(variance) / normal_mean


@dataclass(frozen=True)
class TargetConfig:
    minimum_force: float = 0.3
    maximum_force: float = 8.0
    slip_step: float = 0.5
    slip_margin: float = 1.25
    search_enabled: bool = False
    search_step: float = 0.2
    search_interval_sec: float = 1.0
    search_start_delay_sec: float = 2.0
    search_cooldown_sec: float = 0.4
    latch_after_slip: bool = False


class SlipAwareTargetController:
    """Raise the force target on slip; optional downward search is opt-in."""

    def __init__(self, config: TargetConfig, initial_force: float) -> None:
        if config.minimum_force <= 0.0:
            raise ValueError('minimum_force must be positive')
        if config.maximum_force < config.minimum_force:
            raise ValueError('maximum_force must exceed minimum_force')
        if config.slip_step <= 0.0 or config.search_step <= 0.0:
            raise ValueError('force steps must be positive')
        if config.slip_margin < 1.0:
            raise ValueError('slip_margin must be at least 1.0')
        self.config = config
        self._target = self._clamp(initial_force)
        self._last_stable_force = 0.0
        self._stable_since: Optional[float] = None
        self._search_delay_until = 0.0
        self._last_slip_action = -math.inf
        self._search_latched = False

    @property
    def target(self) -> float:
        return self._target

    @property
    def last_stable_force(self) -> float:
        return self._last_stable_force

    @property
    def search_latched(self) -> bool:
        return self._search_latched

    def _clamp(self, value: float) -> float:
        return min(
            self.config.maximum_force,
            max(self.config.minimum_force, float(value)),
        )

    def set_target(self, value: float) -> None:
        self._target = self._clamp(value)
        self._stable_since = None

    def reset(self, initial_force: float) -> None:
        self._target = self._clamp(initial_force)
        self._last_stable_force = 0.0
        self._stable_since = None
        self._search_delay_until = 0.0
        self._last_slip_action = -math.inf
        self._search_latched = False

    def update(
        self,
        now: float,
        force: float,
        at_target: bool,
        slip_risk: bool,
    ) -> float:
        if slip_risk:
            if now - self._last_slip_action >= self.config.search_cooldown_sec:
                measured_floor = force * self.config.slip_margin
                stable_floor = (
                    self._last_stable_force * self.config.slip_margin
                )
                self._target = self._clamp(max(
                    self._target + self.config.slip_step,
                    measured_floor,
                    stable_floor,
                ))
                self._last_slip_action = now
                self._stable_since = None
                self._search_delay_until = (
                    now + self.config.search_start_delay_sec
                )
                if self.config.latch_after_slip:
                    self._search_latched = True
            return self._target

        if not at_target:
            self._stable_since = None
            return self._target

        self._last_stable_force = max(0.0, force)
        if self._stable_since is None:
            self._stable_since = now
            if self._search_delay_until <= 0.0:
                self._search_delay_until = (
                    now + self.config.search_start_delay_sec
                )

        if (
            self.config.search_enabled
            and not self._search_latched
            and now >= self._search_delay_until
            and now - self._stable_since >= self.config.search_interval_sec
            and self._target > self.config.minimum_force
        ):
            self._target = self._clamp(
                self._target - self.config.search_step
            )
            self._stable_since = now
        return self._target
