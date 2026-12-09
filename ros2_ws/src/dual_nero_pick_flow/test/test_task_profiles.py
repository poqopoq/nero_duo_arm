from __future__ import annotations

from pathlib import Path

import yaml


PROFILE_DIR = Path(__file__).resolve().parents[1] / 'config' / 'profiles'


def _load(profile: str, filename: str) -> dict:
    path = PROFILE_DIR / profile / filename
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def test_task_profiles_are_complete() -> None:
    for profile in ('current', 'paper_tube'):
        for filename in (
            'adaptive_grasp.yaml',
            'pick_flow.yaml',
            'sam_detector.yaml',
        ):
            assert (PROFILE_DIR / profile / filename).is_file()


def test_current_profile_uses_shared_gates_and_keeps_target_force() -> None:
    adaptive = _load(
        'current', 'adaptive_grasp.yaml')['/**']['ros__parameters']
    flow = _load(
        'current', 'pick_flow.yaml')['dual_nero_pick_flow']['ros__parameters']
    detector = _load(
        'current', 'sam_detector.yaml')['sam_object_detector']['ros__parameters']
    paper_adaptive = _load(
        'paper_tube', 'adaptive_grasp.yaml')['/**']['ros__parameters']
    paper_flow = _load(
        'paper_tube',
        'pick_flow.yaml')['dual_nero_pick_flow']['ros__parameters']
    paper_detector = _load(
        'paper_tube',
        'sam_detector.yaml')['sam_object_detector']['ros__parameters']

    assert adaptive['target_force_n'] == 4.0
    assert adaptive['slip_force_boost_enabled'] is True
    for key in (
        'contact_threshold_n',
        'minimum_force_n',
        'hold_force_mode',
        'hold_min_weak_force_n',
        'hold_max_asymmetry',
        'hold_hard_asymmetry',
        'force_deadband_n',
        'hold_stable_time_sec',
        'hold_break_time_sec',
        'tangent_noise_floor_n',
    ):
        assert adaptive[key] == paper_adaptive[key]

    assert flow['visual_deformation_guard_enabled'] is False
    assert flow['pre_grasp_joints'] == paper_flow['pre_grasp_joints']
    assert detector['max_rate_hz'] == paper_detector['max_rate_hz']
    assert detector['target_depth_m'] == paper_detector['target_depth_m']
    assert detector['segmentation_source'] == 'sam2'
    assert detector['deformation_enabled'] is False


def test_paper_tube_profile_keeps_low_force_and_visual_guard_settings() -> None:
    adaptive = _load(
        'paper_tube', 'adaptive_grasp.yaml')['/**']['ros__parameters']
    flow = _load(
        'paper_tube',
        'pick_flow.yaml')['dual_nero_pick_flow']['ros__parameters']
    detector = _load(
        'paper_tube',
        'sam_detector.yaml')['sam_object_detector']['ros__parameters']

    assert adaptive['target_force_n'] == 0.20
    assert adaptive['contact_threshold_n'] == 0.10
    assert adaptive['hold_force_mode'] == 'mean'
    assert adaptive['hold_min_weak_force_n'] == 0.10
    assert adaptive['hold_max_asymmetry'] == 0.75
    assert adaptive['hold_hard_asymmetry'] == 0.90
    assert adaptive['tangent_noise_floor_n'] == 0.12
    assert flow['visual_deformation_guard_enabled'] is True
    assert flow['require_visual_deformation_baseline'] is True
    assert flow['pre_grasp_joints'][0] == -0.059760
    assert detector['target_depth_m'] == 0.070
    assert detector['deformation_enabled'] is True
