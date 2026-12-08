import cv2
import numpy as np

from dual_nero_pick_flow.deformation_core import (
    DeformationConfig,
    DeformationTracker,
    measure_mask_shape,
)


def _ellipse_mask(width: int, height: int = 100) -> np.ndarray:
    mask = np.zeros((160, 180), dtype=np.uint8)
    cv2.ellipse(
        mask,
        (90, 80),
        (width // 2, height // 2),
        0.0,
        0.0,
        360.0,
        255,
        -1,
    )
    return mask


def test_shape_metrics_are_rotation_tolerant_and_ordered() -> None:
    metrics = measure_mask_shape(_ellipse_mask(60, 100), 0.001)
    assert metrics is not None
    assert metrics.short_side_px < metrics.long_side_px
    assert 1.5 < metrics.aspect_ratio < 2.2
    assert 0.0 < metrics.fill_ratio <= 1.0
    assert 0.0 < metrics.solidity <= 1.0


def test_deformation_tracker_captures_baseline_then_warns() -> None:
    tracker = DeformationTracker(DeformationConfig(
        baseline_samples=5,
        warning_ratio=0.03,
        stop_ratio=0.06,
        confirm_frames=2,
        smoothing_alpha=0.35,
    ))
    baseline = measure_mask_shape(_ellipse_mask(60, 100), 0.001)
    assert baseline is not None
    snapshot = None
    for index in range(5):
        snapshot = tracker.update(baseline, float(index) * 0.5, True)
    assert snapshot is not None
    assert snapshot.baseline_ready
    assert tracker.baseline_ready

    squeezed = measure_mask_shape(_ellipse_mask(54, 102), 0.001)
    assert squeezed is not None
    snapshot = tracker.update(squeezed, 3.0, False)
    snapshot = tracker.update(squeezed, 3.5, False)
    assert snapshot.warning
    assert snapshot.deformation_ratio >= 0.03


def test_deformation_tracker_requires_confirmation_for_stop() -> None:
    tracker = DeformationTracker(DeformationConfig(
        baseline_samples=2,
        warning_ratio=0.03,
        stop_ratio=0.06,
        confirm_frames=2,
        smoothing_alpha=0.5,
    ))
    baseline = measure_mask_shape(_ellipse_mask(60, 100), 0.001)
    squeezed = measure_mask_shape(_ellipse_mask(48, 105), 0.001)
    assert baseline is not None and squeezed is not None
    for index in range(2):
        tracker.update(baseline, float(index), True)

    first = tracker.update(squeezed, 2.0, False)
    second = tracker.update(squeezed, 2.5, False)
    assert not first.stop
    assert second.stop
    assert second.state == 'STOP'


def test_missing_shape_becomes_low_confidence() -> None:
    tracker = DeformationTracker(DeformationConfig(baseline_samples=1))
    baseline = measure_mask_shape(_ellipse_mask(60, 100), 0.001)
    assert baseline is not None
    tracker.update(baseline, 0.0, True)
    snapshot = tracker.update(None, 0.5, False)
    assert snapshot.baseline_ready
    assert snapshot.state == 'LOW_CONFIDENCE'
    assert not snapshot.warning
    assert not snapshot.stop
