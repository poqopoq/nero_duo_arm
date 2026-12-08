from __future__ import annotations

import time
import unittest

from dual_nero_pick_flow.flow_node import PickFlowNode
from dual_nero_pick_flow.vision_guard import ForceQuietConfig, ForceQuietDetector


class _Logger:
    def warn(self, _message: str) -> None:
        pass

    def info(self, _message: str) -> None:
        pass


class _FlowHarness(PickFlowNode):
    def __init__(self) -> None:
        self._dry_run = False
        self._diagnostics = {}
        self._position = None
        self._adaptive_state = 'IDLE'
        self._open_position_tolerance = 12
        self._adaptive_service_timeout = 15.0
        self._flow_state = 'WAIT_OPEN_IDLE'
        self._state_deadline = 0.0
        self._fault_reason = ''
        self._visual_guard_triggered = False
        self._visual_guard_metrics = {}
        self._logger = _Logger()

    def _fail(self, reason: str) -> None:
        self._fault_reason = reason
        self._visual_guard_triggered = True


def _guard_harness() -> _FlowHarness:
    node = _FlowHarness()
    node._visual_deformation_guard_enabled = True
    node._deformation_reset_done = True
    node._visual_deformation_stale = 2.5
    node._visual_baseline_max_age = 120.0
    node._visual_deformation_min_confidence = 0.5
    node._last_detection_time = time.monotonic()
    node._last_detection = {
        'deformation': {
            'baseline_ready': True,
            'deformation_ratio': 0.04,
            'confidence': 0.9,
            'baseline_age_sec': 10.0,
            'warning': True,
            'stop': False,
            'state': 'WARNING',
        },
    }
    node._force_quiet_detector = ForceQuietDetector(ForceQuietConfig(
        window_sec=1.0,
        minimum_samples=8,
        normal_span_n=0.20,
        normal_slope_n_per_s=0.15,
        minimum_normal_force_n=0.30,
        minimum_closure_counts=2,
    ))
    return node


class PickFlowIdlePositionTest(unittest.TestCase):
    def test_dry_run_uses_adaptive_simulated_position(self) -> None:
        node = _FlowHarness()
        node._dry_run = True
        node._position = 980
        node._diagnostics = {'position': '0'}

        self.assertEqual(node._idle_position(), 0)
        node._poll_open_idle(0.0)

        self.assertEqual(node._flow_state, 'TARE')

    def test_real_run_requires_physical_open_position(self) -> None:
        node = _FlowHarness()
        node._position = 980
        node._diagnostics = {'position': '0'}

        self.assertEqual(node._idle_position(), 980)
        node._poll_open_idle(0.0)

        self.assertEqual(node._flow_state, 'WAIT_OPEN_IDLE')


class VisualDeformationGuardTest(unittest.TestCase):
    def test_force_plateau_plus_visual_warning_triggers_guard(self) -> None:
        node = _guard_harness()
        for index in range(10):
            node._force_quiet_detector.observe(
                index * 0.06, 1.0, 100 + index)
        triggered = node._check_visual_deformation_guard(
            node._last_detection_time)
        self.assertTrue(triggered)
        self.assertEqual(
            node._fault_reason, 'visual_deformation_force_plateau')

    def test_rising_force_does_not_trigger_visual_warning_guard(self) -> None:
        node = _guard_harness()
        for index in range(10):
            node._force_quiet_detector.observe(
                index * 0.06, 0.5 + 0.2 * index, 100 + index)
        triggered = node._check_visual_deformation_guard(
            node._last_detection_time)
        self.assertFalse(triggered)
        self.assertEqual(node._fault_reason, '')


class VisualBaselineGateTest(unittest.TestCase):
    def _node(self) -> _FlowHarness:
        node = _FlowHarness()
        node._last_detection_time = 100.0
        node._detection_stale = 10.0
        node._detection_confirm_frames = 2
        node._visual_deformation_guard_enabled = True
        node._require_visual_deformation_baseline = True
        node._deformation_reset_done = True
        node._visual_deformation_stale = 2.5
        node._visual_deformation_min_confidence = 0.5
        node._visual_baseline_max_age = 120.0
        node._flow_state = 'WAIT_DETECTION'
        node._state_deadline = 0.0
        node._last_detection = {
            'detected': True,
            'in_grasp_zone': True,
            'grasp_ready': True,
            'deformation': {
                'baseline_ready': False,
                'confidence': 0.0,
                'baseline_age_sec': 0.0,
            },
        }
        return node

    def test_detection_waits_for_visual_baseline(self) -> None:
        node = self._node()
        node._poll_detection(100.0)
        node._poll_detection(100.1)
        self.assertEqual(node._flow_state, 'WAIT_DETECTION')

        node._last_detection['deformation'].update({
            'baseline_ready': True,
            'confidence': 0.9,
            'baseline_age_sec': 0.2,
        })
        node._poll_detection(100.2)
        node._poll_detection(100.3)
        self.assertEqual(node._flow_state, 'START_GRASP')


if __name__ == '__main__':
    unittest.main()
