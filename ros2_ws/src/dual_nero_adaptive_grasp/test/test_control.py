import math

import pytest

from dual_nero_adaptive_grasp.control import (
    AdaptiveStepConfig,
    AdaptiveStepController,
    ForceMapping,
    SlipAwareTargetController,
    SlipConfig,
    SlipDetector,
    StiffnessEstimator,
    TargetConfig,
    project_pair,
)


def test_force_mapping_projects_normal_and_tangent() -> None:
    mapping = ForceMapping(
        normal_axis=2,
        tangent_axis_1=0,
        tangent_axis_2=1,
        normal_sign=-1.0,
        scale=2.0,
    )
    normal, tangent = mapping.project(
        [3.0, 4.0, -5.0, 0.0, 0.0, 0.0],
        [1.0, 2.0, -1.0, 0.0, 0.0, 0.0],
    )
    assert normal == pytest.approx(8.0)
    assert tangent == pytest.approx(math.hypot(4.0, 4.0))


def test_force_pair_uses_weaker_contact_and_max_ratio() -> None:
    mapping = ForceMapping(2, 0, 1)
    pair = project_pair(
        [3.0, 4.0, 6.0, 0.0, 0.0, 0.0],
        [3.0, 4.0, 4.0, 0.0, 0.0, 0.0],
        [0.0] * 6,
        [0.0] * 6,
        mapping,
        mapping,
        contact_threshold=0.5,
    )
    assert pair.both_contact
    assert pair.normal == pytest.approx(4.0)
    assert pair.face_a.ratio == pytest.approx(5.0 / 6.0)
    assert pair.face_b.ratio == pytest.approx(5.0 / 4.0)
    assert pair.max_ratio == pytest.approx(5.0 / 4.0)


def test_force_pair_rejects_single_finger_contact_for_slip_ratio() -> None:
    mapping = ForceMapping(2, 0, 1)
    pair = project_pair(
        [0.0, 0.0, 3.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.1, 0.0, 0.0, 0.0],
        [0.0] * 6,
        [0.0] * 6,
        mapping,
        mapping,
        contact_threshold=0.5,
    )
    assert not pair.both_contact
    assert pair.max_ratio == 0.0


def test_force_pair_tangent_deadband_removes_no_load_residual() -> None:
    mapping = ForceMapping(2, 0, 1)
    pair = project_pair(
        [3.0, 4.0, 5.0, 0.0, 0.0, 0.0],
        [3.0, 4.0, 5.0, 0.0, 0.0, 0.0],
        [0.0] * 6,
        [0.0] * 6,
        mapping,
        mapping,
        contact_threshold=0.5,
        tangent_deadband=4.5,
    )
    assert pair.face_a.tangent == pytest.approx(0.5)
    assert pair.face_b.tangent == pytest.approx(0.5)
    assert pair.tangent == pytest.approx(0.5)


def test_force_pair_tangent_deadband_clamps_small_residual_to_zero() -> None:
    mapping = ForceMapping(2, 0, 1)
    pair = project_pair(
        [0.06, 0.08, 2.0, 0.0, 0.0, 0.0],
        [0.06, 0.08, 2.0, 0.0, 0.0, 0.0],
        [0.0] * 6,
        [0.0] * 6,
        mapping,
        mapping,
        contact_threshold=0.5,
        tangent_deadband=0.12,
    )
    assert pair.tangent == pytest.approx(0.0)


def test_force_pair_mean_normal_and_asymmetry_for_hold() -> None:
    mapping = ForceMapping(2, 0, 1)
    pair = project_pair(
        [0.0, 0.0, 0.208, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.305, 0.0, 0.0, 0.0],
        [0.0] * 6,
        [0.0] * 6,
        mapping,
        mapping,
        contact_threshold=0.10,
    )
    assert pair.both_contact
    assert pair.mean_normal == pytest.approx(0.2565)
    assert pair.asymmetry < 0.50


def test_force_pair_mean_normal_rejects_strongly_one_sided_contact() -> None:
    mapping = ForceMapping(2, 0, 1)
    pair = project_pair(
        [0.0, 0.0, 0.05, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.35, 0.0, 0.0, 0.0],
        [0.0] * 6,
        [0.0] * 6,
        mapping,
        mapping,
        contact_threshold=0.10,
    )
    assert not pair.both_contact
    assert pair.mean_normal == pytest.approx(0.20)
    assert pair.asymmetry > 0.50


def test_off_center_pair_can_satisfy_mean_hold_thresholds() -> None:
    mapping = ForceMapping(2, 0, 1)
    pair = project_pair(
        [0.0, 0.0, 0.112, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.267, 0.0, 0.0, 0.0],
        [0.0] * 6,
        [0.0] * 6,
        mapping,
        mapping,
        contact_threshold=0.10,
    )
    assert pair.both_contact
    assert pair.mean_normal == pytest.approx(0.1895)
    assert pair.asymmetry == pytest.approx(0.5805, abs=1e-4)
    assert min(pair.face_a.normal, pair.face_b.normal) >= 0.10
    assert pair.asymmetry <= 0.75


def test_weak_side_below_minimum_is_not_a_valid_hold() -> None:
    mapping = ForceMapping(2, 0, 1)
    pair = project_pair(
        [0.0, 0.0, 0.08, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.32, 0.0, 0.0, 0.0],
        [0.0] * 6,
        [0.0] * 6,
        mapping,
        mapping,
        contact_threshold=0.10,
    )
    assert pair.mean_normal == pytest.approx(0.20)
    assert min(pair.face_a.normal, pair.face_b.normal) < 0.10


def test_hard_asymmetry_detects_severe_single_sided_loading() -> None:
    mapping = ForceMapping(2, 0, 1)
    pair = project_pair(
        [0.0, 0.0, 0.03, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.40, 0.0, 0.0, 0.0],
        [0.0] * 6,
        [0.0] * 6,
        mapping,
        mapping,
        contact_threshold=0.10,
    )
    assert pair.asymmetry > 0.90


def test_stiffness_estimator_recovers_known_slope() -> None:
    estimator = StiffnessEstimator(window_size=5, minimum_span=1.0)
    for position, force in [(10, 0.5), (12, 2.5), (14, 4.5), (16, 6.5)]:
        estimator.add_point(position, force)
    assert estimator.estimate() == pytest.approx(1.0)


def test_adaptive_step_uses_more_travel_for_soft_contact() -> None:
    controller = AdaptiveStepController(AdaptiveStepConfig(
        position_max=900,
        dx_min=1,
        dx_max=12,
        force_deadband=0.1,
        max_force=8.0,
    ))
    soft = controller.decide(100, 1.0, 5.0, stiffness=0.01)
    stiff = controller.decide(100, 1.0, 5.0, stiffness=10.0)
    assert soft.delta == 12
    assert stiff.delta == 1


def test_adaptive_step_stops_inside_deadband() -> None:
    controller = AdaptiveStepController(AdaptiveStepConfig(
        dx_min=1,
        dx_max=12,
        force_deadband=0.2,
    ))
    decision = controller.decide(100, 4.9, 5.0, stiffness=1.0)
    assert decision.delta == 0
    assert decision.reason == 'within_deadband'


def test_slip_detector_detects_friction_ratio_ramp() -> None:
    detector = SlipDetector(SlipConfig(
        ratio_threshold=0.6,
        ratio_rise_threshold=0.05,
        vibration_threshold=1.0,
        normal_drop_threshold=10.0,
        minimum_normal_force=0.1,
        slow_ema_alpha=0.05,
        fast_ema_alpha=0.45,
        window_size=64,
    ))
    for index in range(80):
        ratio = 0.2 + 0.7 * index / 79.0
        tangent = 5.0 * ratio
        detector.observe(index * 0.001, 5.0, tangent, ratio)
    snapshot = detector.assess()
    assert snapshot.ratio > 0.6
    assert snapshot.ratio_rise > 0.05
    assert snapshot.risk


def test_slip_detector_detects_force_vibration() -> None:
    detector = SlipDetector(SlipConfig(
        ratio_threshold=0.6,
        ratio_rise_threshold=1.0,
        vibration_threshold=0.01,
        normal_drop_threshold=10.0,
        minimum_normal_force=0.1,
        slow_ema_alpha=0.02,
        fast_ema_alpha=0.2,
        window_size=64,
    ))
    for index in range(80):
        tangent = 0.4 if index % 2 else 0.0
        detector.observe(index * 0.001, 5.0, tangent, 0.75)
    snapshot = detector.assess()
    assert snapshot.vibration_ratio > 0.01
    assert snapshot.risk


def test_slip_target_controller_raises_force_above_measured_force() -> None:
    controller = SlipAwareTargetController(
        TargetConfig(
            minimum_force=0.4,
            maximum_force=8.0,
            slip_step=0.5,
            slip_margin=1.35,
            search_enabled=False,
            search_cooldown_sec=0.0,
        ),
        initial_force=2.0,
    )
    target = controller.update(1.0, 2.0, at_target=True, slip_risk=True)
    assert target == pytest.approx(2.7)


def test_minimum_force_search_decrements_only_after_stable_interval() -> None:
    controller = SlipAwareTargetController(
        TargetConfig(
            minimum_force=0.4,
            maximum_force=8.0,
            slip_step=0.5,
            slip_margin=1.35,
            search_enabled=True,
            search_step=0.2,
            search_interval_sec=0.1,
            search_start_delay_sec=0.0,
        ),
        initial_force=2.0,
    )
    assert controller.update(1.0, 2.0, True, False) == pytest.approx(2.0)
    assert controller.update(1.05, 2.0, True, False) == pytest.approx(2.0)
    assert controller.update(1.11, 2.0, True, False) == pytest.approx(1.8)


def test_minimum_force_search_recovers_to_last_stable_force() -> None:
    controller = SlipAwareTargetController(
        TargetConfig(
            minimum_force=0.4,
            maximum_force=8.0,
            slip_step=0.5,
            slip_margin=1.25,
            search_enabled=True,
            search_step=0.2,
            search_interval_sec=0.1,
            search_start_delay_sec=0.0,
            search_cooldown_sec=0.0,
        ),
        initial_force=2.0,
    )
    controller.update(1.0, 2.0, True, False)
    controller.update(1.11, 2.0, True, False)
    assert controller.target == pytest.approx(1.8)
    assert controller.update(1.2, 1.8, True, True) == pytest.approx(2.5)


def test_adaptive_step_reports_position_limit_at_target_side() -> None:
    controller = AdaptiveStepController(AdaptiveStepConfig(
        position_min=0,
        position_max=20,
        dx_min=1,
        dx_max=12,
        force_deadband=0.1,
        max_force=8.0,
    ))
    decision = controller.decide(20, 1.0, 5.0, stiffness=1.0)
    assert decision.delta == 0
    assert decision.reason == 'position_max'


def test_minimum_force_search_waits_for_initial_delay() -> None:
    controller = SlipAwareTargetController(
        TargetConfig(
            minimum_force=0.4,
            maximum_force=8.0,
            slip_step=0.5,
            slip_margin=1.35,
            search_enabled=True,
            search_step=0.2,
            search_interval_sec=0.1,
            search_start_delay_sec=2.0,
        ),
        initial_force=2.0,
    )
    assert controller.update(1.0, 2.0, True, False) == pytest.approx(2.0)
    assert controller.update(2.2, 2.0, True, False) == pytest.approx(2.0)
    assert controller.update(3.11, 2.0, True, False) == pytest.approx(1.8)


def test_vector_projection_separates_normal_and_tangent() -> None:
    mapping = ForceMapping(
        normal_axis=0,
        tangent_axis_1=1,
        tangent_axis_2=2,
        normal_vector=(1.0, 1.0, 0.0),
    )
    normal, tangent = mapping.project(
        [2.0, 2.0, 0.0, 0.0, 0.0, 0.0],
        [0.0] * 6,
    )
    assert normal == pytest.approx(2.0 * math.sqrt(2.0))
    assert tangent == pytest.approx(0.0)

    normal, tangent = mapping.project(
        [2.0, -2.0, 0.0, 0.0, 0.0, 0.0],
        [0.0] * 6,
    )
    assert normal == pytest.approx(0.0)
    assert tangent == pytest.approx(2.0 * math.sqrt(2.0))


def test_vector_projection_uses_vector_sign_without_legacy_flip() -> None:
    mapping = ForceMapping(
        normal_axis=2,
        tangent_axis_1=0,
        tangent_axis_2=1,
        normal_sign=-1.0,
        normal_vector=(0.0, 0.0, -1.0),
    )
    normal, tangent = mapping.project(
        [0.0, 0.0, -7.5, 0.0, 0.0, 0.0],
        [0.0] * 6,
    )
    assert normal == pytest.approx(7.5)
    assert tangent == pytest.approx(0.0)


def test_static_search_latches_after_first_slip() -> None:
    controller = SlipAwareTargetController(
        TargetConfig(
            minimum_force=0.4,
            maximum_force=8.0,
            slip_step=0.5,
            slip_margin=1.5,
            search_enabled=True,
            search_step=0.2,
            search_interval_sec=0.1,
            search_start_delay_sec=0.0,
            search_cooldown_sec=0.0,
            latch_after_slip=True,
        ),
        initial_force=2.0,
    )
    controller.update(1.0, 2.0, True, False)
    controller.update(1.11, 2.0, True, False)
    learned = controller.update(1.2, 1.8, True, True)
    assert controller.search_latched
    assert learned == pytest.approx(3.0)
    stable = controller.update(1.3, 3.0, True, False)
    assert stable == pytest.approx(3.0)
    later = controller.update(2.0, 3.0, True, False)
    assert later == pytest.approx(3.0)


def test_tangential_vibration_without_friction_ratio_is_not_slip() -> None:
    detector = SlipDetector(SlipConfig(
        ratio_threshold=0.9,
        ratio_rise_threshold=1.0,
        vibration_threshold=0.01,
        normal_drop_threshold=10.0,
        minimum_normal_force=0.1,
        slow_ema_alpha=0.02,
        fast_ema_alpha=0.2,
        window_size=64,
    ))
    for index in range(80):
        tangent = 0.4 if index % 2 else 0.0
        detector.observe(index * 0.01, 5.0, tangent, 0.08)
    snapshot = detector.assess()
    assert snapshot.vibration_ratio > 0.01
    assert not snapshot.risk


def test_slip_target_ratchets_up_and_never_reduces_without_search() -> None:
    controller = SlipAwareTargetController(
        TargetConfig(
            minimum_force=0.4,
            maximum_force=8.0,
            slip_step=1.0,
            slip_margin=1.5,
            search_enabled=False,
            search_cooldown_sec=0.0,
        ),
        initial_force=2.0,
    )
    first = controller.update(1.0, 2.0, True, True)
    second = controller.update(2.0, first, True, True)
    stable = controller.update(3.0, second, True, False)
    assert first > 2.0
    assert second > first
    assert stable == pytest.approx(second)
