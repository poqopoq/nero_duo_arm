import numpy as np
import pytest

from dual_nero_pick_flow.depth_core import depth_gate_in_bbox


def test_depth_gate_accepts_valid_center_depth() -> None:
    depth = np.full((100, 100), 0.20, dtype=np.float32)
    result = depth_gate_in_bbox(
        depth,
        bbox=[20, 20, 60, 60],
        inset_ratio=0.1,
        minimum_depth_m=0.10,
        maximum_depth_m=0.30,
        minimum_valid_ratio=0.8,
    )
    assert result.valid
    assert result.in_range
    assert result.depth_m == pytest.approx(0.20)
    assert result.valid_ratio == 1.0


def test_depth_gate_rejects_object_too_far() -> None:
    depth = np.full((100, 100), 0.50, dtype=np.float32)
    result = depth_gate_in_bbox(
        depth,
        bbox=[20, 20, 60, 60],
        inset_ratio=0.1,
        minimum_depth_m=0.10,
        maximum_depth_m=0.30,
        minimum_valid_ratio=0.8,
    )
    assert result.valid
    assert not result.in_range
    assert result.depth_m == pytest.approx(0.50)


def test_depth_gate_rejects_sparse_depth() -> None:
    depth = np.zeros((100, 100), dtype=np.float32)
    depth[40:50, 40:50] = 0.20
    result = depth_gate_in_bbox(
        depth,
        bbox=[20, 20, 60, 60],
        inset_ratio=0.1,
        minimum_depth_m=0.10,
        maximum_depth_m=0.30,
        minimum_valid_ratio=0.8,
    )
    assert not result.valid
    assert not result.in_range
