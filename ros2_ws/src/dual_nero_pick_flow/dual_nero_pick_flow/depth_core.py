"""Depth statistics used for the grasp-range gate."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence

import numpy as np


@dataclass(frozen=True)
class DepthGateResult:
    valid: bool
    in_range: bool
    depth_m: Optional[float]
    valid_ratio: float


def depth_gate_in_bbox(
    depth_m: np.ndarray,
    bbox: Sequence[int],
    inset_ratio: float,
    minimum_depth_m: float,
    maximum_depth_m: float,
    minimum_valid_ratio: float,
) -> DepthGateResult:
    """Return robust depth statistics from the inset center of a bbox."""
    if depth_m is None or depth_m.ndim != 2:
        raise ValueError('depth image must be a 2D array')
    if len(bbox) != 4:
        raise ValueError('bbox must be [x, y, width, height]')
    if not 0.0 <= inset_ratio < 0.5:
        raise ValueError('inset_ratio must be in [0, 0.5)')
    if minimum_depth_m <= 0.0 or maximum_depth_m <= minimum_depth_m:
        raise ValueError('require 0 < minimum_depth_m < maximum_depth_m')
    if not 0.0 <= minimum_valid_ratio <= 1.0:
        raise ValueError('minimum_valid_ratio must be in [0, 1]')

    height, width = depth_m.shape
    x, y, box_width, box_height = (int(value) for value in bbox)
    x0 = max(0, min(width, x))
    y0 = max(0, min(height, y))
    x1 = max(x0, min(width, x + box_width))
    y1 = max(y0, min(height, y + box_height))
    inset_x = int(round((x1 - x0) * inset_ratio))
    inset_y = int(round((y1 - y0) * inset_ratio))
    x0 += inset_x
    x1 -= inset_x
    y0 += inset_y
    y1 -= inset_y
    if x1 <= x0 or y1 <= y0:
        return DepthGateResult(False, False, None, 0.0)

    roi = np.asarray(depth_m[y0:y1, x0:x1], dtype=np.float64)
    if roi.size == 0:
        return DepthGateResult(False, False, None, 0.0)
    valid_mask = np.isfinite(roi) & (roi > 0.0)
    valid_ratio = float(np.count_nonzero(valid_mask)) / float(roi.size)
    if valid_ratio < minimum_valid_ratio:
        return DepthGateResult(False, False, None, valid_ratio)

    median_depth = float(np.median(roi[valid_mask]))
    if not math.isfinite(median_depth):
        return DepthGateResult(False, False, None, valid_ratio)
    in_range = minimum_depth_m <= median_depth <= maximum_depth_m
    return DepthGateResult(True, in_range, median_depth, valid_ratio)
