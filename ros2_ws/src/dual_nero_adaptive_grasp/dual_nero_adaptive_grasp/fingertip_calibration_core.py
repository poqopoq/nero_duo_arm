"""Pure axis-selection logic for fingertip force-sensor calibration."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Sequence

import numpy as np


@dataclass(frozen=True)
class AxisStats:
    mean: tuple[float, ...]
    std: tuple[float, ...]
    span: tuple[float, ...]


@dataclass(frozen=True)
class NormalAxisResult:
    axis: int
    sign: float
    confidence: float
    responses: tuple[float, ...]


@dataclass(frozen=True)
class TangentAxisResult:
    axes: tuple[int, int]
    confidence: float
    responses: tuple[float, ...]


def axis_stats(samples: Iterable[Sequence[float]]) -> AxisStats:
    data = np.asarray(list(samples), dtype=np.float64)
    if data.ndim != 2 or data.shape[1] != 6 or data.shape[0] == 0:
        raise ValueError('samples must be a non-empty N x 6 sequence')
    return AxisStats(
        mean=tuple(float(value) for value in np.mean(data, axis=0)),
        std=tuple(float(value) for value in np.std(data, axis=0)),
        span=tuple(
            float(value)
            for value in (np.max(data, axis=0) - np.min(data, axis=0))
        ),
    )


def mean_vector(samples: Iterable[Sequence[float]]) -> tuple[float, ...]:
    return axis_stats(samples).mean


def select_normal_axis(
    baseline_mean: Sequence[float],
    normal_press_mean: Sequence[float],
    minimum_response: float = 1e-9,
) -> NormalAxisResult:
    if len(baseline_mean) != 6 or len(normal_press_mean) != 6:
        raise ValueError('baseline and press vectors must contain 6 values')
    responses = tuple(
        float(press - baseline)
        for baseline, press in zip(baseline_mean, normal_press_mean)
    )
    ranked = sorted(
        range(6), key=lambda index: abs(responses[index]), reverse=True)
    axis = ranked[0]
    top = abs(responses[axis])
    second = abs(responses[ranked[1]])
    if top < minimum_response:
        raise ValueError('normal press response is too small')
    confidence = top / max(second, 1e-12)
    sign = 1.0 if responses[axis] >= 0.0 else -1.0
    return NormalAxisResult(axis, sign, confidence, responses)


def select_tangent_axes(
    normal_reference_mean: Sequence[float],
    tangent_direction_1_mean: Sequence[float],
    tangent_direction_2_mean: Sequence[float],
    normal_axis: int,
    minimum_response: float = 1e-9,
) -> TangentAxisResult:
    if not (
        len(normal_reference_mean) == 6
        and len(tangent_direction_1_mean) == 6
        and len(tangent_direction_2_mean) == 6
    ):
        raise ValueError('all vectors must contain 6 values')
    if not 0 <= normal_axis < 6:
        raise ValueError('normal_axis must be in 0..5')
    responses = tuple(
        max(
            abs(direction_1 - reference),
            abs(direction_2 - reference),
        )
        for reference, direction_1, direction_2 in zip(
            normal_reference_mean,
            tangent_direction_1_mean,
            tangent_direction_2_mean,
        )
    )
    candidates = [index for index in range(6) if index != normal_axis]
    ranked = sorted(
        candidates, key=lambda index: responses[index], reverse=True)
    first, second = ranked[0], ranked[1]
    third = ranked[2]
    if responses[first] < minimum_response:
        raise ValueError('tangent response is too small')
    confidence = min(responses[first], responses[second]) / max(
        responses[third], 1e-12)
    return TangentAxisResult(
        axes=(first, second),
        confidence=float(confidence),
        responses=responses,
    )


def normal_vector_from_press(
    baseline_mean: Sequence[float],
    normal_press_mean: Sequence[float],
    minimum_norm: float = 1e-9,
) -> tuple[float, float, float]:
    """Return a unit normal vector in the sensor force frame."""
    if len(baseline_mean) < 3 or len(normal_press_mean) < 3:
        raise ValueError('baseline and press vectors need at least 3 values')
    delta = np.asarray([
        float(normal_press_mean[index]) - float(baseline_mean[index])
        for index in range(3)
    ], dtype=np.float64)
    norm = float(np.linalg.norm(delta))
    if not math.isfinite(norm) or norm < minimum_norm:
        raise ValueError('normal press force vector is too small')
    return tuple(float(value / norm) for value in delta)
