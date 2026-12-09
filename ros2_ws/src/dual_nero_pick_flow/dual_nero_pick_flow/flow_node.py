#!/usr/bin/env python3
"""Six-step orchestration for vision-triggered adaptive grasping."""
from __future__ import annotations

import csv
from datetime import datetime
import json
import math
from pathlib import Path
import time
from typing import Any, Optional

from diagnostic_msgs.msg import DiagnosticArray
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger

from .vision_guard import ForceQuietConfig, ForceQuietDetector


ACTIVE_STATES = {
    'WAIT_MOVE_SERVER',
    'MOVE_PREGRASP',
    'WAIT_DETECTION',
    'OPEN_GRIPPER',
    'WAIT_OPEN_IDLE',
    'TARE',
    'WAIT_TARE_IDLE',
    'CALIBRATED',
    'START_GRASP',
    'WAIT_HOLD',
    'HOLD',
    'RELEASE_GRASP',
    'WAIT_RELEASE_IDLE',
}
CSV_HEADER = [
    'timestamp',
    'flow_state',
    'adaptive_state',
    'normal_force',
    'normal_force_a',
    'normal_force_b',
    'tangential_force',
    'friction_ratio',
    'target_force',
    'stiffness',
    'fx_a',
    'fy_a',
    'fz_a',
    'fx_b',
    'fy_b',
    'fz_b',
    'slip_score',
    'slip_risk',
    'position',
    'command_position',
    'visual_deformation_ratio',
    'visual_deformation_state',
    'force_quiet',
    'visual_guard_action',
]


class PickFlowNode(Node):

    def __init__(self) -> None:
        super().__init__('dual_nero_pick_flow')
        self._declare_parameters()
        self._read_parameters()

        self._flow_state = 'IDLE'
        self._fault_reason = ''
        self._flow_started_at = 0.0
        self._state_deadline = 0.0
        self._last_status_time = 0.0
        self._last_record_time = 0.0
        self._last_detection: dict[str, Any] = {}
        self._last_detection_time = 0.0
        self._detection_frames = 0
        self._adaptive_state = 'UNKNOWN'
        self._adaptive_state_time = 0.0
        self._position: Optional[int] = None
        self._position_time = 0.0
        self._diagnostics: dict[str, str] = {}
        self._diagnostics_time = 0.0
        self._service_pending = False
        self._move_send_future = None
        self._move_goal_handle = None
        self._move_result_future = None
        self._move_result = None
        self._saw_tare = False
        self._calibrated = False
        self._hold_started_at = 0.0
        self._grasp_established = False
        self._hold_force_values: list[float] = []
        self._recording_started_at = 0.0
        self._record_file = None
        self._record_writer = None
        self._record_path = ''
        self._result_summary: dict[str, Any] = {}
        self._auto_shutdown_issued = False
        self._force_quiet_detector = ForceQuietDetector(ForceQuietConfig(
            window_sec=self._force_quiet_window,
            minimum_samples=self._force_quiet_min_samples,
            normal_span_n=self._force_quiet_normal_span,
            normal_slope_n_per_s=self._force_quiet_slope,
            minimum_normal_force_n=self._force_quiet_min_normal,
            minimum_closure_counts=self._force_quiet_min_closure,
        ))
        self._visual_guard_metrics: dict[str, Any] = {}
        self._visual_guard_triggered = False
        self._deformation_reset_pending = False
        self._deformation_reset_done = False

        self._move_client = ActionClient(
            self, MoveGroup, self._move_action_name)
        self._open_client = self.create_client(
            Trigger, self._adaptive_open_service)
        self._tare_client = self.create_client(
            Trigger, self._adaptive_tare_service)
        self._start_client = self.create_client(
            Trigger, self._adaptive_start_service)
        self._stop_client = self.create_client(
            Trigger, self._adaptive_stop_service)
        self._deformation_reset_client = self.create_client(
            Trigger, self._deformation_reset_service)

        self.create_subscription(
            String, self._detection_topic, self._on_detection, 10)
        self.create_subscription(
            String, self._adaptive_state_topic, self._on_adaptive_state, 10)
        self.create_subscription(
            DiagnosticArray, self._adaptive_diagnostics_topic,
            self._on_adaptive_diagnostics, 10)
        self.create_subscription(
            Int32, self._gripper_position_topic, self._on_position, 10)

        self._status_pub = self.create_publisher(String, '~/status', 10)
        self._result_pub = self.create_publisher(String, '~/result', 10)
        self._run_srv = self.create_service(Trigger, '~/run', self._on_run)
        self._stop_srv = self.create_service(
            Trigger, '~/stop', self._on_stop)
        self._continue_srv = self.create_service(
            Trigger, '~/continue', self._on_continue)
        self._release_srv = self.create_service(
            Trigger, '~/release', self._on_release)
        self._timer = self.create_timer(
            1.0 / self._control_rate, self._tick)

        self.get_logger().info(
            f'pick flow ready: task_profile={self._task_profile}, '
            f'side={self._side}, dry_run={self._dry_run}, '
            f'enable_motion={self._enable_motion}, '
            f'move_to_pre_grasp={self._move_to_pre_grasp}, '
            f'pause_after_calibration={self._pause_after_calibration}, '
            f'require_detection={self._require_detection}')

    def _declare_parameters(self) -> None:
        for name, value in (
            ('task_profile', 'paper_tube'),
            ('side', 'right'),
            ('dry_run', True),
            ('enable_motion', False),
            ('move_to_pre_grasp', True),
            ('pause_after_calibration', False),
            ('require_detection', True),
            ('control_rate_hz', 20.0),
            ('move_action_name', '/move_action'),
            ('pre_grasp_group', 'right_arm'),
            ('pre_grasp_joints', [
                -0.07127925, -1.36069359, 0.02806489, 1.88160456,
                0.04045673, 0.00094248, 1.57072651,
            ]),
            ('pre_grasp_velocity_scale', 0.05),
            ('pre_grasp_acceleration_scale', 0.05),
            ('pre_grasp_joint_tolerance', 0.01),
            ('move_server_timeout_sec', 10.0),
            ('move_result_timeout_sec', 120.0),
            ('detection_topic', '/pick_flow/object_detection'),
            ('detection_timeout_sec', 60.0),
            ('detection_stale_sec', 10.0),
            ('detection_confirm_frames', 1),
            ('deformation_reset_service',
             '/sam_object_detector/reset_deformation_baseline'),
            ('visual_deformation_guard_enabled', True),
            ('require_visual_deformation_baseline', True),
            ('visual_deformation_stale_sec', 2.5),
            ('visual_baseline_max_age_sec', 120.0),
            ('visual_deformation_min_confidence', 0.50),
            ('force_quiet_window_sec', 0.80),
            ('force_quiet_min_samples', 10),
            ('force_quiet_normal_span_n', 0.20),
            ('force_quiet_slope_n_per_s', 0.15),
            ('force_quiet_min_normal_n', 0.30),
            ('force_quiet_min_closure_counts', 2.0),
            ('adaptive_state_topic', ''),
            ('adaptive_diagnostics_topic', ''),
            ('gripper_position_topic', ''),
            ('adaptive_open_service', ''),
            ('adaptive_tare_service', ''),
            ('adaptive_start_service', ''),
            ('adaptive_stop_service', ''),
            ('adaptive_service_timeout_sec', 30.0),
            ('open_position_tolerance', 12),
            ('grasp_hold_timeout_sec', 20.0),
            ('hold_duration_sec', 0.8),
            ('auto_release_after_hold', False),
            ('release_timeout_sec', 10.0),
            ('record_rate_hz', 20.0),
            ('output_dir', '/home/work/nero_duo_arm/logs/pick_flow'),
            ('auto_shutdown_after_done', False),
        ):
            self.declare_parameter(name, value)

    def _read_parameters(self) -> None:
        gp = self.get_parameter
        self._task_profile = str(gp('task_profile').value).strip()
        self._side = str(gp('side').value).strip().lower()
        self._dry_run = bool(gp('dry_run').value)
        self._enable_motion = bool(gp('enable_motion').value)
        self._move_to_pre_grasp = bool(gp('move_to_pre_grasp').value)
        self._pause_after_calibration = bool(
            gp('pause_after_calibration').value)
        self._require_detection = bool(gp('require_detection').value)
        self._control_rate = float(gp('control_rate_hz').value)
        self._move_action_name = str(gp('move_action_name').value)
        self._pre_grasp_group = str(gp('pre_grasp_group').value)
        self._pre_grasp_joints = [
            float(value) for value in gp('pre_grasp_joints').value]
        self._pre_grasp_velocity = float(
            gp('pre_grasp_velocity_scale').value)
        self._pre_grasp_acceleration = float(
            gp('pre_grasp_acceleration_scale').value)
        self._pre_grasp_tolerance = float(
            gp('pre_grasp_joint_tolerance').value)
        self._move_server_timeout = float(
            gp('move_server_timeout_sec').value)
        self._move_result_timeout = float(
            gp('move_result_timeout_sec').value)
        self._detection_topic = str(gp('detection_topic').value)
        self._detection_timeout = float(gp('detection_timeout_sec').value)
        self._detection_stale = float(gp('detection_stale_sec').value)
        self._detection_confirm_frames = int(
            gp('detection_confirm_frames').value)
        self._deformation_reset_service = str(
            gp('deformation_reset_service').value)
        self._visual_deformation_guard_enabled = bool(
            gp('visual_deformation_guard_enabled').value)
        self._require_visual_deformation_baseline = bool(
            gp('require_visual_deformation_baseline').value)
        self._visual_deformation_stale = float(
            gp('visual_deformation_stale_sec').value)
        self._visual_baseline_max_age = float(
            gp('visual_baseline_max_age_sec').value)
        self._visual_deformation_min_confidence = float(
            gp('visual_deformation_min_confidence').value)
        self._force_quiet_window = float(
            gp('force_quiet_window_sec').value)
        self._force_quiet_min_samples = int(
            gp('force_quiet_min_samples').value)
        self._force_quiet_normal_span = float(
            gp('force_quiet_normal_span_n').value)
        self._force_quiet_slope = float(
            gp('force_quiet_slope_n_per_s').value)
        self._force_quiet_min_normal = float(
            gp('force_quiet_min_normal_n').value)
        self._force_quiet_min_closure = float(
            gp('force_quiet_min_closure_counts').value)
        prefix = f'/{self._side}_adaptive_grasp'
        self._adaptive_state_topic = (
            str(gp('adaptive_state_topic').value) or f'{prefix}/state')
        self._adaptive_diagnostics_topic = (
            str(gp('adaptive_diagnostics_topic').value)
            or f'{prefix}/diagnostics')
        self._gripper_position_topic = (
            str(gp('gripper_position_topic').value)
            or f'/{self._side}_gripper/position')
        self._adaptive_open_service = (
            str(gp('adaptive_open_service').value) or f'{prefix}/open')
        self._adaptive_tare_service = (
            str(gp('adaptive_tare_service').value) or f'{prefix}/tare')
        self._adaptive_start_service = (
            str(gp('adaptive_start_service').value) or f'{prefix}/start')
        self._adaptive_stop_service = (
            str(gp('adaptive_stop_service').value) or f'{prefix}/stop')
        self._adaptive_service_timeout = float(
            gp('adaptive_service_timeout_sec').value)
        self._open_position_tolerance = int(
            gp('open_position_tolerance').value)
        self._grasp_hold_timeout = float(
            gp('grasp_hold_timeout_sec').value)
        self._hold_duration = float(gp('hold_duration_sec').value)
        self._auto_release_after_hold = bool(
            gp('auto_release_after_hold').value)
        self._release_timeout = float(gp('release_timeout_sec').value)
        self._record_rate = float(gp('record_rate_hz').value)
        self._output_dir = Path(str(gp('output_dir').value)).expanduser()
        self._auto_shutdown_after_done = bool(
            gp('auto_shutdown_after_done').value)
        self._validate_parameters()

    def _validate_parameters(self) -> None:
        if self._task_profile not in {'current', 'paper_tube'}:
            raise ValueError(
                "task_profile must be 'current' or 'paper_tube'")
        if self._side not in {'left', 'right'}:
            raise ValueError("side must be 'left' or 'right'")
        if self._control_rate <= 0.0:
            raise ValueError('control_rate_hz must be positive')
        if len(self._pre_grasp_joints) != 7:
            raise ValueError('pre_grasp_joints must contain 7 joint values')
        if self._detection_confirm_frames < 1:
            raise ValueError('detection_confirm_frames must be at least 1')
        if not 0.0 <= self._visual_deformation_min_confidence <= 1.0:
            raise ValueError(
                'visual_deformation_min_confidence must be in [0, 1]')
        for value in (
            self._visual_deformation_stale,
            self._visual_baseline_max_age,
            self._force_quiet_window,
            self._force_quiet_normal_span,
            self._force_quiet_slope,
        ):
            if value <= 0.0:
                raise ValueError(
                    'visual guard and force-quiet thresholds must be positive')
        if self._force_quiet_min_samples < 3:
            raise ValueError('force_quiet_min_samples must be at least 3')
        if self._record_rate <= 0.0:
            raise ValueError('record_rate_hz must be positive')
        for value in (
            self._move_server_timeout,
            self._move_result_timeout,
            self._detection_timeout,
            self._detection_stale,
            self._adaptive_service_timeout,
            self._grasp_hold_timeout,
            self._hold_duration,
            self._release_timeout,
        ):
            if value <= 0.0:
                raise ValueError('timeouts and durations must be positive')

    def _now(self) -> float:
        return time.monotonic()

    def _on_detection(self, message: String) -> None:
        try:
            payload = json.loads(message.data)
        except (TypeError, json.JSONDecodeError):
            return
        if not isinstance(payload, dict):
            return
        self._last_detection = payload
        self._last_detection_time = self._now()

    def _on_adaptive_state(self, message: String) -> None:
        value = str(message.data).strip()
        if value:
            self._adaptive_state = value
            self._adaptive_state_time = self._now()
            if value == 'TARE':
                self._saw_tare = True

    def _on_adaptive_diagnostics(self, message: DiagnosticArray) -> None:
        values: dict[str, str] = {}
        for status in message.status:
            for item in status.values:
                values[item.key] = item.value
        if values:
            self._diagnostics = values
            self._diagnostics_time = self._now()
            self._observe_force_quiet(self._diagnostics_time)
            self._record_sample_if_due()

    def _on_position(self, message: Int32) -> None:
        self._position = int(message.data)
        self._position_time = self._now()

    def _diag_float(self, key: str) -> Optional[float]:
        value = self._diagnostics.get(key)
        if value in (None, '', 'unknown', 'none', 'nan'):
            return None
        try:
            parsed = float(value)
        except (TypeError, ValueError):
            return None
        return parsed if math.isfinite(parsed) else None

    def _observe_force_quiet(self, now: float) -> None:
        normal = self._diag_float('normal_force')
        if normal is None:
            return
        command_position = self._diag_float('command_position')
        self._force_quiet_detector.observe(
            now, normal, command_position)

    def _idle_position(self) -> Optional[int]:
        """Return the position that should gate open/release idle states."""
        if self._dry_run:
            value = self._diagnostics.get('position')
            if value not in (None, ''):
                try:
                    return int(float(value))
                except (TypeError, ValueError):
                    pass
        return self._position

    def _on_run(self, _request, response: Trigger.Response) -> Trigger.Response:
        if self._flow_state in ACTIVE_STATES:
            response.success = False
            response.message = f'flow already active: {self._flow_state}'
            return response
        if not self._dry_run and not self._enable_motion:
            response.success = False
            response.message = 'real motion disabled: set enable_motion=true'
            return response
        self._reset_flow()
        self._reset_deformation_baseline_async()
        self._flow_started_at = self._now()
        if self._move_to_pre_grasp and not self._dry_run:
            self._flow_state = 'WAIT_MOVE_SERVER'
            self._arm_deadline(self._move_server_timeout)
        else:
            self._flow_state = 'OPEN_GRIPPER'
            self._arm_deadline(self._adaptive_service_timeout)
        response.success = True
        response.message = f'pick flow started: {self._flow_state}'
        self.get_logger().info(response.message)
        return response

    def _on_stop(self, _request, response: Trigger.Response) -> Trigger.Response:
        active = self._flow_state in ACTIVE_STATES
        if self._move_goal_handle is not None:
            self._move_goal_handle.cancel_goal_async()
        if active:
            self._call_adaptive_stop_async()
        self._finish_recording({
            'status': 'cancelled',
            'state': self._flow_state,
        })
        self._flow_state = 'IDLE'
        self._fault_reason = ''
        self._calibrated = False
        self._grasp_established = False
        response.success = True
        response.message = 'pick flow stopped; adaptive gripper holds position'
        return response

    def _on_release(
        self, _request, response: Trigger.Response
    ) -> Trigger.Response:
        if (
            self._flow_state != 'HOLD'
            or not self._grasp_established
            or self._service_pending
        ):
            response.success = False
            response.message = (
                f'grasp is not holding: state={self._flow_state}, '
                f'grasp_established={self._grasp_established}')
            return response
        self._flow_state = 'RELEASE_GRASP'
        self._arm_deadline(self._adaptive_service_timeout)
        self._start_release()
        response.success = True
        response.message = 'release command sent'
        self.get_logger().info('manual release requested')
        return response

    def _on_continue(
        self, _request, response: Trigger.Response
    ) -> Trigger.Response:
        if self._flow_state != 'CALIBRATED' or not self._calibrated:
            response.success = False
            response.message = f'flow is not calibrated: {self._flow_state}'
            return response
        self._enter_post_calibration()
        response.success = True
        response.message = f'continuing from calibration: {self._flow_state}'
        return response

    def _reset_flow(self) -> None:
        self._fault_reason = ''
        self._detection_frames = 0
        self._last_detection = {}
        self._last_detection_time = 0.0
        self._saw_tare = False
        self._calibrated = False
        self._service_pending = False
        self._move_send_future = None
        self._move_goal_handle = None
        self._move_result_future = None
        self._move_result = None
        self._hold_started_at = 0.0
        self._grasp_established = False
        self._hold_force_values = []
        self._recording_started_at = 0.0
        self._record_file = None
        self._record_writer = None
        self._record_path = ''
        self._result_summary = {}
        self._auto_shutdown_issued = False
        self._visual_guard_metrics = {}
        self._visual_guard_triggered = False
        self._deformation_reset_pending = False
        self._deformation_reset_done = False
        self._force_quiet_detector.reset()

    def _arm_deadline(self, timeout: float) -> None:
        self._state_deadline = self._now() + timeout

    def _fail(self, reason: str) -> None:
        self._fault_reason = reason
        self._flow_state = 'FAULT'
        self._grasp_established = False
        self._call_adaptive_stop_async()
        self._finish_recording({
            'status': 'fault',
            'reason': reason,
            'state': 'FAULT',
        })
        self._result_pub.publish(String(data=json.dumps(self._result_summary)))
        self.get_logger().error(f'pick flow fault: {reason}')

    def _tick(self) -> None:
        now = self._now()
        if self._flow_state == 'CALIBRATED':
            self._publish_status(now)
            return
        if self._flow_state in {'IDLE', 'FAULT', 'DONE'}:
            if (
                self._flow_state == 'DONE'
                and self._auto_shutdown_after_done
                and not self._auto_shutdown_issued
            ):
                self._auto_shutdown_issued = True
                self.get_logger().info('pick flow complete; shutting down node')
                rclpy.shutdown()
            self._publish_status(now)
            return
        if now > self._state_deadline:
            self._fail(f'{self._flow_state.lower()}_timeout')
            self._publish_status(now)
            return
        if self._service_pending:
            self._publish_status(now)
            return
        if self._deformation_reset_pending:
            self._try_deformation_baseline_reset()
        if (
            self._flow_state in {'WAIT_HOLD', 'HOLD'}
            and self._check_visual_deformation_guard(now)
        ):
            self._publish_status(now)
            return
        if self._flow_state == 'WAIT_MOVE_SERVER':
            self._poll_move_server(now)
        elif self._flow_state == 'MOVE_PREGRASP':
            self._poll_move_result(now)
        elif self._flow_state == 'WAIT_DETECTION':
            self._poll_detection(now)
        elif self._flow_state == 'OPEN_GRIPPER':
            self._start_open()
        elif self._flow_state == 'WAIT_OPEN_IDLE':
            self._poll_open_idle(now)
        elif self._flow_state == 'TARE':
            self._start_tare()
        elif self._flow_state == 'WAIT_TARE_IDLE':
            self._poll_tare_idle(now)
        elif self._flow_state == 'START_GRASP':
            self._start_adaptive_grasp()
        elif self._flow_state == 'WAIT_HOLD':
            self._poll_hold(now)
        elif self._flow_state == 'HOLD':
            self._poll_hold_duration(now)
        elif self._flow_state == 'RELEASE_GRASP':
            self._start_release()
        elif self._flow_state == 'WAIT_RELEASE_IDLE':
            self._poll_release_idle(now)
        self._publish_status(now)

    def _reset_deformation_baseline_async(self) -> None:
        if not self._visual_deformation_guard_enabled:
            return
        self._deformation_reset_pending = True
        self._deformation_reset_done = False
        self._try_deformation_baseline_reset()

    def _try_deformation_baseline_reset(self) -> None:
        if not self._deformation_reset_pending:
            return
        if not self._deformation_reset_client.service_is_ready():
            return
        self._deformation_reset_pending = False
        future = self._deformation_reset_client.call_async(Trigger.Request())
        future.add_done_callback(self._on_deformation_baseline_reset)

    def _on_deformation_baseline_reset(self, future) -> None:
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(
                f'deformation baseline reset failed: {exc}')
            return
        if response is None or not response.success:
            message = response.message if response is not None else 'no response'
            self.get_logger().warn(
                f'deformation baseline reset rejected: {message}')
            return
        self._deformation_reset_done = True
        self.get_logger().info('visual deformation baseline reset acknowledged')

    def _visual_deformation(self) -> dict[str, Any]:
        value = self._last_detection.get('deformation')
        return value if isinstance(value, dict) else {}

    def _visual_baseline_ready(self, now: float) -> bool:
        if not self._deformation_reset_done:
            return False
        if now - self._last_detection_time > self._visual_deformation_stale:
            return False
        deformation = self._visual_deformation()
        if not bool(deformation.get('baseline_ready', False)):
            return False
        try:
            confidence = float(deformation.get('confidence', 0.0))
            age = float(deformation.get('baseline_age_sec', 0.0))
        except (TypeError, ValueError):
            return False
        return (
            math.isfinite(confidence)
            and confidence >= self._visual_deformation_min_confidence
            and math.isfinite(age)
            and age <= self._visual_baseline_max_age
        )

    def _check_visual_deformation_guard(self, now: float) -> bool:
        if (
            not self._visual_deformation_guard_enabled
            or not self._deformation_reset_done
        ):
            return False
        if now - self._last_detection_time > self._visual_deformation_stale:
            return False
        deformation = self._visual_deformation()
        if not bool(deformation.get('baseline_ready', False)):
            return False
        try:
            ratio = float(deformation.get('deformation_ratio', 0.0))
            confidence = float(deformation.get('confidence', 0.0))
            baseline_age = float(deformation.get('baseline_age_sec', 0.0))
        except (TypeError, ValueError):
            return False
        if (
            confidence < self._visual_deformation_min_confidence
            or baseline_age > self._visual_baseline_max_age
        ):
            return False

        quiet = self._force_quiet_detector.assess()
        hard_stop = bool(deformation.get('stop', False))
        force_plateau_warning = (
            quiet.quiet and bool(deformation.get('warning', False)))
        if not hard_stop and not force_plateau_warning:
            return False

        self._visual_guard_triggered = True
        self._visual_guard_metrics = {
            'visual_deformation_ratio': ratio,
            'visual_deformation_state': deformation.get('state'),
            'visual_deformation_confidence': confidence,
            'visual_deformation_hard_stop': hard_stop,
            'force_quiet': quiet.quiet,
            'force_quiet_normal_span_n': quiet.normal_span_n,
            'force_quiet_normal_slope_n_per_s': quiet.normal_slope_n_per_s,
            'force_quiet_closure_counts': quiet.closure_counts,
        }
        reason = (
            'visual_deformation_hard_stop' if hard_stop
            else 'visual_deformation_force_plateau')
        self._visual_guard_metrics['visual_guard_action'] = reason
        self.get_logger().warn(
            f'{reason}: deform={ratio:.4f}, conf={confidence:.2f}, '
            f'force_quiet={quiet.quiet}, normal_span='
            f'{quiet.normal_span_n:.3f}N, closure={quiet.closure_counts:.1f}')
        self._fail(reason)
        return True

    def _poll_move_server(self, _now: float) -> None:
        if not self._move_client.server_is_ready():
            return
        self._send_pre_grasp_goal()
        self._flow_state = 'MOVE_PREGRASP'
        self._arm_deadline(self._move_result_timeout)

    def _send_pre_grasp_goal(self) -> None:
        goal = MoveGroup.Goal()
        goal.request = MotionPlanRequest()
        goal.request.group_name = self._pre_grasp_group
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 10.0
        goal.request.max_velocity_scaling_factor = self._pre_grasp_velocity
        goal.request.max_acceleration_scaling_factor = (
            self._pre_grasp_acceleration)
        goal.request.start_state.is_diff = True
        constraints = Constraints()
        for joint_index, value in enumerate(self._pre_grasp_joints, start=1):
            joint = JointConstraint()
            joint.joint_name = f'{self._side}_joint{joint_index}'
            joint.position = value
            joint.tolerance_above = self._pre_grasp_tolerance
            joint.tolerance_below = self._pre_grasp_tolerance
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)
        goal.request.goal_constraints.append(constraints)
        goal.planning_options.plan_only = False
        goal.planning_options.replan = False
        goal.planning_options.look_around = False
        self._move_send_future = self._move_client.send_goal_async(goal)
        self._move_send_future.add_done_callback(
            self._on_move_goal_response)
        self.get_logger().info('moving to configured pre-grasp joint pose')

    def _on_move_goal_response(self, future) -> None:
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001
            self._fail(f'move goal failed: {exc}')
            return
        if handle is None or not handle.accepted:
            self._fail('pre_grasp_goal_rejected')
            return
        self._move_goal_handle = handle
        self._move_result_future = handle.get_result_async()
        self._move_result_future.add_done_callback(self._on_move_result)

    def _on_move_result(self, future) -> None:
        try:
            self._move_result = future.result()
        except Exception as exc:  # noqa: BLE001
            self._fail(f'move result failed: {exc}')

    def _poll_move_result(self, _now: float) -> None:
        if self._move_result is None:
            return
        error_code = int(self._move_result.result.error_code.val)
        if error_code != 1:
            self._fail(f'pre_grasp_move_error_{error_code}')
            return
        self.get_logger().info('pre-grasp pose reached; starting calibration')
        self._flow_state = 'OPEN_GRIPPER'
        self._arm_deadline(self._adaptive_service_timeout)

    def _poll_detection(self, now: float) -> None:
        fresh = now - self._last_detection_time <= self._detection_stale
        detected = bool(self._last_detection.get('detected', False))
        in_zone = bool(self._last_detection.get('in_grasp_zone', False))
        if 'grasp_ready' in self._last_detection:
            ready = bool(self._last_detection.get('grasp_ready', False))
        else:
            ready = detected and in_zone
        visual_ready = True
        if (
            self._visual_deformation_guard_enabled
            and self._require_visual_deformation_baseline
        ):
            visual_ready = self._visual_baseline_ready(now)
        if fresh and ready and visual_ready:
            self._detection_frames += 1
        else:
            self._detection_frames = 0
        if self._detection_frames >= self._detection_confirm_frames:
            self.get_logger().info(
                'object reached grasp position with visual deformation baseline; '
                'starting adaptive grasp')
            self._flow_state = 'START_GRASP'
            self._arm_deadline(self._adaptive_service_timeout)

    def _start_open(self) -> None:
        self._call_service(
            'open', self._open_client, 'WAIT_OPEN_IDLE',
            self._adaptive_service_timeout)

    def _poll_open_idle(self, _now: float) -> None:
        position = self._idle_position()
        if self._adaptive_state == 'IDLE' and position is not None:
            if position <= self._open_position_tolerance:
                self._flow_state = 'TARE'
                self._arm_deadline(self._adaptive_service_timeout)

    def _start_tare(self) -> None:
        self._saw_tare = False
        self._call_service(
            'tare', self._tare_client, 'WAIT_TARE_IDLE',
            self._adaptive_service_timeout)

    def _poll_tare_idle(self, _now: float) -> None:
        if self._saw_tare and self._adaptive_state == 'IDLE':
            self._calibrated = True
            if self._pause_after_calibration:
                self._flow_state = 'CALIBRATED'
                self.get_logger().info(
                    'calibration complete; call ~/continue for grasp test')
            else:
                self._enter_post_calibration()

    def _enter_post_calibration(self) -> None:
        if self._require_detection:
            # The gripper has now reached its final pre-grasp pose.  Capture
            # the deformation baseline only from this pose, not from frames
            # seen while the arm was still moving.
            self._reset_deformation_baseline_async()
            self._flow_state = 'WAIT_DETECTION'
            self._detection_frames = 0
            self._arm_deadline(self._detection_timeout)
        else:
            self._flow_state = 'START_GRASP'
            self._arm_deadline(self._adaptive_service_timeout)

    def _start_adaptive_grasp(self) -> None:
        if (
            self._visual_deformation_guard_enabled
            and self._require_visual_deformation_baseline
            and not self._visual_baseline_ready(self._now())
        ):
            self._fail('visual_deformation_baseline_unavailable')
            return
        self._begin_recording()
        self._call_service(
            'start', self._start_client, 'WAIT_HOLD',
            self._grasp_hold_timeout)

    def _poll_hold(self, now: float) -> None:
        if self._adaptive_state == 'FAULT':
            self._fail('adaptive_grasp_fault')
            return
        if self._adaptive_state != 'HOLD':
            return
        self._hold_started_at = now
        self._grasp_established = True
        self._flow_state = 'HOLD'
        if self._auto_release_after_hold:
            self._arm_deadline(self._hold_duration + 2.0)
        else:
            self._state_deadline = float('inf')
        self.get_logger().info(
            'adaptive grasp reached HOLD; waiting for manual release')

    def _poll_hold_duration(self, now: float) -> None:
        if self._adaptive_state == 'FAULT':
            self._fail('adaptive_grasp_fault')
            return
        if not self._auto_release_after_hold:
            return
        if now - self._hold_started_at < self._hold_duration:
            return
        self._flow_state = 'RELEASE_GRASP'
        self._arm_deadline(self._adaptive_service_timeout)

    def _start_release(self) -> None:
        self._call_service(
            'open', self._open_client, 'WAIT_RELEASE_IDLE',
            self._release_timeout)

    def _poll_release_idle(self, _now: float) -> None:
        if self._adaptive_state != 'IDLE':
            return
        position = self._idle_position()
        if position is not None and (
            position > self._open_position_tolerance
        ):
            return
        self._finish_success()

    def _call_service(
        self,
        label: str,
        client,
        next_state: str,
        timeout: float,
    ) -> None:
        if not client.service_is_ready():
            self._fail(f'{label}_service_unavailable')
            return
        self._service_pending = True
        future = client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda completed: self._on_service_done(
                label, completed, next_state, timeout))

    def _on_service_done(
        self,
        label: str,
        future,
        next_state: str,
        timeout: float,
    ) -> None:
        self._service_pending = False
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001
            self._fail(f'{label}_service_failed: {exc}')
            return
        if response is None or not response.success:
            message = response.message if response is not None else 'no response'
            self._fail(f'{label}_service_rejected: {message}')
            return
        self.get_logger().info(f'adaptive {label}: {response.message}')
        self._flow_state = next_state
        self._arm_deadline(timeout)

    def _call_adaptive_stop_async(self) -> None:
        if self._stop_client.service_is_ready():
            self._stop_client.call_async(Trigger.Request())

    def _begin_recording(self) -> None:
        if self._record_file is not None:
            return
        self._output_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self._record_path = str(
            self._output_dir / f'pick_{self._side}_{stamp}.csv')
        self._record_file = open(  # noqa: SIM115 - held until flow completes
            self._record_path, 'w', newline='', encoding='utf-8')
        self._record_writer = csv.writer(self._record_file)
        self._record_writer.writerow(CSV_HEADER)
        self._record_file.flush()
        self._recording_started_at = self._now()
        self._last_record_time = 0.0

    def _record_sample_if_due(self) -> None:
        if self._record_writer is None:
            return
        now = self._now()
        if now - self._last_record_time < 1.0 / self._record_rate:
            return
        self._last_record_time = now
        values = self._diagnostics
        deformation = self._visual_deformation()
        quiet = self._force_quiet_detector.assess()
        self._record_writer.writerow([
            f'{now:.6f}',
            self._flow_state,
            self._adaptive_state,
            values.get('normal_force', ''),
            values.get('normal_force_a', ''),
            values.get('normal_force_b', ''),
            values.get('tangential_force', ''),
            values.get('friction_ratio', ''),
            values.get('target_force', ''),
            values.get('stiffness', ''),
            values.get('fx_a', ''),
            values.get('fy_a', ''),
            values.get('fz_a', ''),
            values.get('fx_b', ''),
            values.get('fy_b', ''),
            values.get('fz_b', ''),
            values.get('slip_score', ''),
            values.get('slip_risk', ''),
            values.get('position', ''),
            values.get('command_position', ''),
            deformation.get('deformation_ratio', ''),
            deformation.get('state', ''),
            str(quiet.quiet).lower(),
            self._visual_guard_metrics.get('visual_guard_action', ''),
        ])
        self._record_file.flush()
        if self._flow_state == 'HOLD':
            try:
                force = float(values.get('normal_force', 'nan'))
            except ValueError:
                return
            if math.isfinite(force):
                self._hold_force_values.append(force)

    def _finish_recording(self, summary: dict[str, Any]) -> None:
        if self._record_writer is not None and self._hold_force_values:
            summary['force_used_mean'] = (
                sum(self._hold_force_values) / len(self._hold_force_values))
            summary['force_used_min'] = min(self._hold_force_values)
            summary['force_used_max'] = max(self._hold_force_values)
        else:
            summary['force_used_mean'] = None
            summary['force_used_min'] = None
            summary['force_used_max'] = None
        summary['task_profile'] = self._task_profile
        summary['target_force'] = self._diagnostics.get('target_force')
        summary['visual_deformation'] = self._visual_deformation()
        summary['visual_guard'] = self._visual_guard_metrics
        summary['csv_path'] = self._record_path
        if self._record_file is not None:
            self._record_file.flush()
            self._record_file.close()
            self._record_file = None
            self._record_writer = None
        self._result_summary = summary

    def _finish_success(self) -> None:
        detection = self._last_detection
        self._finish_recording({
            'status': 'success',
            'object_id': detection.get('object_id'),
            'confidence': detection.get('confidence'),
            'grasp_started_at': self._hold_started_at,
            'grasp_released': True,
        })
        self._flow_state = 'DONE'
        self._result_pub.publish(String(data=json.dumps(self._result_summary)))
        self.get_logger().info(
            f'pick flow complete: {json.dumps(self._result_summary)}')

    def _publish_status(self, now: float) -> None:
        if now - self._last_status_time < 0.2:
            return
        self._last_status_time = now
        self._status_pub.publish(String(data=json.dumps({
            'task_profile': self._task_profile,
            'state': self._flow_state,
            'fault_reason': self._fault_reason,
            'detection_frames': self._detection_frames,
            'detection': self._last_detection,
            'adaptive_state': self._adaptive_state,
            'calibrated': self._calibrated,
            'grasp_established': self._grasp_established,
            'waiting_for_release': (
                self._flow_state == 'HOLD'
                and self._grasp_established
                and not self._auto_release_after_hold),
            'move_to_pre_grasp': self._move_to_pre_grasp,
            'require_detection': self._require_detection,
            'normal_force': self._diagnostics.get('normal_force'),
            'target_force': self._diagnostics.get('target_force'),
            'visual_deformation': self._visual_deformation(),
            'force_quiet': self._force_quiet_detector.snapshot.__dict__,
            'visual_guard': self._visual_guard_metrics,
            'force_used_mean': self._result_summary.get('force_used_mean'),
            'csv_path': self._record_path,
            'dry_run': self._dry_run,
            'enable_motion': self._enable_motion,
        }, sort_keys=True)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PickFlowNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
