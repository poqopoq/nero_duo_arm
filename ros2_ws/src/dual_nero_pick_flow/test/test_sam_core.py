import numpy as np

from dual_nero_pick_flow.sam_core import (
    mask_stats,
    median_depth_in_mask,
    select_prompt_from_depth,
)


def test_select_prompt_prefers_target_depth_inside_zone() -> None:
    depth = np.full((100, 100), 0.30, dtype=np.float32)
    depth[45:55, 45:55] = 0.12
    point = select_prompt_from_depth(
        depth,
        grasp_zone=[0.25, 0.25, 0.75, 0.75],
        target_depth_m=0.12,
        depth_tolerance_m=0.01,
    )
    assert point is not None
    assert 45 <= point[0] < 55
    assert 45 <= point[1] < 55


def test_mask_stats_and_depth() -> None:
    mask = np.zeros((100, 100), dtype=np.uint8)
    mask[40:60, 40:60] = 255
    depth = np.full((100, 100), 0.12, dtype=np.float32)
    stats = mask_stats(
        mask,
        grasp_zone=[0.25, 0.25, 0.75, 0.75],
        minimum_area_ratio=0.01,
    )
    assert stats.detected
    assert stats.in_grasp_zone
    assert stats.center_px == (50, 50)
    valid, median, ratio = median_depth_in_mask(depth, mask, 0.8)
    assert valid
    assert abs(median - 0.12) < 1e-6
    assert ratio == 1.0


def test_mask_outside_zone_is_not_ready() -> None:
    mask = np.zeros((100, 100), dtype=np.uint8)
    mask[5:20, 5:20] = 255
    stats = mask_stats(
        mask,
        grasp_zone=[0.25, 0.25, 0.75, 0.75],
        minimum_area_ratio=0.01,
    )
    assert stats.detected
    assert not stats.in_grasp_zone
