#!/usr/bin/env python3
"""ROS 2 adaptive force-grasp node for OmniPicker 3 fingertips."""
from __future__ import annotations

import math
import time
from typing import Optional

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from dual_nero_gripper_ft_sensor_msgs.msg import SixAxisForce
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Int32, String
from std_srvs.srv import Trigger

from .control import (
    AdaptiveStepConfig,
    AdaptiveStepController,
    ForceMapping,
    ForcePair,
    SlipAwareTargetController,
    SlipConfig,
    SlipDetector,
    SlipSnapshot,
    StiffnessEstimator,
    TargetConfig,
    project_pair,
)


MOTION_STATES = {
    'APPROACH',
    'CONTACT_SETTLE',
    'FORCE_RAMP',
    'HOLD',
    'SLIP_RECOVER',
}


class AdaptiveGraspNode(Node):

    def __init__(self) -> None:
        super().__init__('dual_nero_adaptive_grasp')
        self._declare_parameters()
        self._read_parameters()
        self._validate_parameters()

        self._mapping_a = ForceMapping(
            self._normal_axis_a,
            self._tangent_axis_a1,
            self._tangent_axis_a2,
            self._normal_sign_a,
            self._force_scale_a,
            self._normal_vector_a if self._use_vector_projection else None,
        )
        self._mapping_b = ForceMapping(
            self._normal_axis_b,
            self._tangent_axis_b1,
            self._tangent_axis_b2,
            self._normal_sign_b,
            self._force_scale_b,
            self._normal_vector_b if self._use_vector_projection else None,
        )
        self._zero_a = [0.0] * 6
        self._zero_b = [0.0] * 6
        self._tared = False

        self._step_controller = AdaptiveStepController(AdaptiveStepConfig(
            position_min=0,
            position_max=self._max_close_position,
            dx_min=self._dx_min,
            dx_max=self._dx_max,
            force_deadband=self._force_deadband,
            max_force=self._maximum_force,
        ))
        self._stiffness = StiffnessEstimator(
            window_size=self._stiffness_window,
            minimum_span=float(self._dx_min),
        )
        self._slip_detector = SlipDetector(SlipConfig(
            ratio_threshold=self._slip_ratio_threshold,
            ratio_rise_threshold=self._slip_ratio_rise_threshold,
            vibration_threshold=self._slip_vibration_threshold,
            normal_drop_threshold=self._slip_normal_drop_threshold,
            minimum_normal_force=max(self._contact_threshold, 0.05),
            window_size=self._slip_window,
        ))
        self._target_controller = SlipAwareTargetController(
            TargetConfig(
                minimum_force=self._minimum_force,
                maximum_force=self._maximum_force,
                slip_step=self._slip_force_step,
                slip_margin=self._slip_force_margin,
                search_enabled=self._min_force_search_enabled,
                search_step=self._min_force_search_step,
                search_interval_sec=self._min_force_search_interval,
                search_start_delay_sec=self._min_force_search_delay,
                search_cooldown_sec=self._slip_action_cooldown,
                latch_after_slip=self._latch_search_after_slip,
            ),
            self._target_force,
        )

        self._state = 'IDLE'
        self._fault_reason = ''
        self._tare_pending_start = False
        self._tare_samples: list[tuple[tuple[float, ...], tuple[float, ...]]] = []
        self._raw_a: Optional[tuple[float, ...]] = None
        self._raw_b: Optional[tuple[float, ...]] = None
        self._raw_a_time = 0.0
        self._raw_b_time = 0.0
        self._last_slip_observe_time = 0.0
        self._position: Optional[int] = None
        self._position_time = 0.0
        self._sim_position: Optional[int] = None
        self._command_position: Optional[int] = None
        self._step_pending = False
        self._step_target: Optional[int] = None
        self._step_sent_at = 0.0
        self._last_control_time = 0.0
        self._filtered_normal: Optional[float] = None
        self._filtered_tangent: Optional[float] = None
        self._last_pair: Optional[ForcePair] = None
        self._last_slip = SlipSnapshot(False, 0.0, 0.0, 0.0, 0.0, 0.0)
        self._slip_increase_armed = False
        self._hold_since = 0.0
        self._force_in_band_since: Optional[float] = None
        self._force_out_band_since: Optional[float] = None
        self._contact_since = 0.0
        self._contact_lost_since: Optional[float] = None
        self._tangential_only_since: Optional[float] = None
        self._single_side_since: Optional[float] = None
        self._slip_risk_since: Optional[float] = None
        self._release_started_at = 0.0
        self._last_stiffness: Optional[float] = None
        self._last_joint_positions: dict[str, float] = {}
        self._last_joint_state_time = 0.0
        self._motion_velocity = 0.0
        self._motion_active = False
        self._last_motion_time = 0.0

        tactile_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._tactile_a_sub = self.create_subscription(
            SixAxisForce, self._tactile_a_topic, self._on_tactile_a,
            tactile_qos)
        self._tactile_b_sub = self.create_subscription(
            SixAxisForce, self._tactile_b_topic, self._on_tactile_b,
            tactile_qos)
        self._position_sub = self.create_subscription(
            Int32, self._position_topic, self._on_position, 10)
        self.create_subscription(
            JointState, self._arm_joint_state_topic,
            self._on_arm_joint_state, 10)
        self.create_subscription(
            Float32, '~/target_force_cmd', self._on_target_force_cmd, 10)

        self._command_pub = self.create_publisher(
            Int32, self._command_topic, 10)
        self._state_pub = self.create_publisher(String, '~/state', 10)
        self._normal_pub = self.create_publisher(
            Float32, '~/normal_force', 10)
        self._normal_a_pub = self.create_publisher(
            Float32, '~/normal_force_a', 10)
        self._normal_b_pub = self.create_publisher(
            Float32, '~/normal_force_b', 10)
        self._tangent_pub = self.create_publisher(
            Float32, '~/tangential_force', 10)
        self._ratio_pub = self.create_publisher(
            Float32, '~/friction_ratio', 10)
        self._target_pub = self.create_publisher(
            Float32, '~/target_force', 10)
        self._stiffness_pub = self.create_publisher(
            Float32, '~/stiffness', 10)
        self._slip_score_pub = self.create_publisher(
            Float32, '~/slip_score', 10)
        self._diagnostics_pub = self.create_publisher(
            DiagnosticArray, '~/diagnostics', 10)

        self._start_srv = self.create_service(
            Trigger, '~/start', self._on_start)
        self._stop_srv = self.create_service(
            Trigger, '~/stop', self._on_stop)
        self._open_srv = self.create_service(
            Trigger, '~/open', self._on_open)
        self._tare_srv = self.create_service(
            Trigger, '~/tare', self._on_tare)
        self.add_on_set_parameters_callback(self._on_parameters)

        self._control_timer = self.create_timer(
            1.0 / self._control_rate, self._control_tick)
        self.get_logger().info(
            'adaptive grasp ready: '
            f'side={self._side}, control={self._control_rate:.1f} Hz, '
            f'dry_run={self._dry_run}, enable_motion={self._enable_motion}, '
            f'target={self._target_force:.3f}, '
            f'max_force={self._maximum_force:.3f}')

    def _declare_parameters(self) -> None:
        for name, value in (
            ('side', 'right'),
            ('control_rate_hz', 100.0),
            ('dry_run', True),
            ('enable_motion', False),
            ('tactile_a_topic', ''),
            ('tactile_b_topic', ''),
            ('position_topic', ''),
            ('command_topic', ''),
            ('sensor_timeout_sec', 0.03),
            ('position_timeout_sec', 0.10),
            ('tare_samples', 1000),
            ('auto_tare_on_start', True),
            ('use_vector_projection', True),
            ('normal_vector_a', [0.0, 0.0, -1.0]),
            ('normal_vector_b', [0.0, 0.0, -1.0]),
            ('normal_axis_a', 2),
            ('tangent_axis_a1', 0),
            ('tangent_axis_a2', 1),
            ('normal_sign_a', -1.0),
            ('force_scale_a', 1.0),
            ('tangent_noise_floor_n', 0.12),
            ('normal_axis_b', 2),
            ('tangent_axis_b1', 0),
            ('tangent_axis_b2', 1),
            ('normal_sign_b', -1.0),
            ('force_scale_b', 1.0),
            ('contact_threshold_n', 0.10),
            ('single_side_abort_force_n', 1.00),
            ('single_side_timeout_sec', 2.00),
            ('tangential_only_force_n', 1.00),
            ('tangential_only_timeout_sec', 0.30),
            ('maximum_force_n', 15.0),
            ('minimum_force_n', 0.12),
            ('target_force_n', 0.20),
            ('arm_joint_state_topic', '/joint_states'),
            ('arm_joint_names', ['__auto__']),
            ('motion_force_boost_enabled', False),
            ('motion_joint_velocity_threshold_rad_s', 0.03),
            ('motion_force_margin', 1.50),
            ('motion_velocity_filter_tau_sec', 0.08),
            ('motion_boost_release_delay_sec', 0.50),
            ('joint_state_timeout_sec', 0.50),
            ('force_deadband_n', 0.03),
            ('hold_stable_time_sec', 0.20),
            ('hold_break_time_sec', 0.30),
            ('hold_force_mode', 'mean'),
            ('hold_min_weak_force_n', 0.10),
            ('hold_max_asymmetry', 0.75),
            ('hold_hard_asymmetry', 0.90),
            ('force_overload_margin_n', 0.50),
            ('dx_min_counts', 1),
            ('dx_max_counts', 2),
            ('approach_step_counts', 8),
            ('approach_settle_time_sec', 0.02),
            ('settle_time_sec', 0.12),
            ('step_timeout_sec', 1.00),
            ('position_tolerance_counts', 6),
            ('max_close_position_counts', 950),
            ('open_position_threshold_counts', 30),
            ('open_tolerance_counts', 8),
            ('release_timeout_sec', 2.0),
            ('force_filter_cutoff_hz', 6.0),
            ('stiffness_window', 15),
            ('slip_ratio_threshold', 0.60),
            ('slip_ratio_rise_threshold', 0.08),
            ('slip_vibration_threshold', 0.10),
            ('slip_normal_drop_threshold_n', 0.50),
            ('slip_window', 128),
            ('slip_observe_min_interval_sec', 0.01),
            ('slip_guard_delay_sec', 0.20),
            ('slip_fault_timeout_sec', 0.60),
            ('contact_loss_timeout_sec', 0.60),
            ('slip_force_boost_enabled', False),
            ('slip_force_step_n', 0.50),
            ('slip_force_margin', 1.25),
            ('slip_action_cooldown_sec', 0.40),
            ('min_force_search_enabled', False),
            ('latch_search_after_slip', False),
            ('min_force_search_step_n', 0.10),
            ('min_force_search_interval_sec', 1.00),
            ('min_force_search_delay_sec', 1.00),
        ):
            self.declare_parameter(name, value)

    def _read_parameters(self) -> None:
        gp = self.get_parameter
        self._side = str(gp('side').value).strip().lower()
        self._control_rate = float(gp('control_rate_hz').value)
        self._dry_run = bool(gp('dry_run').value)
        self._enable_motion = bool(gp('enable_motion').value)
        prefix = f'/{self._side}_gripper'
        self._tactile_a_topic = str(
            gp('tactile_a_topic').value) or f'{prefix}/tactile/a'
        self._tactile_b_topic = str(
            gp('tactile_b_topic').value) or f'{prefix}/tactile/b'
        self._position_topic = str(
            gp('position_topic').value) or f'{prefix}/position'
        self._command_topic = str(
            gp('command_topic').value) or f'{prefix}/position_cmd'
        self._sensor_timeout = float(gp('sensor_timeout_sec').value)
        self._position_timeout = float(gp('position_timeout_sec').value)
        self._tare_sample_count = int(gp('tare_samples').value)
        self._auto_tare_on_start = bool(gp('auto_tare_on_start').value)
        self._use_vector_projection = bool(
            gp('use_vector_projection').value)
        self._normal_vector_a = tuple(
            float(value) for value in gp('normal_vector_a').value)
        self._normal_vector_b = tuple(
            float(value) for value in gp('normal_vector_b').value)
        if len(self._normal_vector_a) != 3 or len(self._normal_vector_b) != 3:
            raise ValueError('normal vectors must contain 3 values')
        self._normal_axis_a = int(gp('normal_axis_a').value)
        self._tangent_axis_a1 = int(gp('tangent_axis_a1').value)
        self._tangent_axis_a2 = int(gp('tangent_axis_a2').value)
        self._normal_sign_a = float(gp('normal_sign_a').value)
        self._force_scale_a = float(gp('force_scale_a').value)
        self._tangent_noise_floor = float(
            gp('tangent_noise_floor_n').value)
        self._normal_axis_b = int(gp('normal_axis_b').value)
        self._tangent_axis_b1 = int(gp('tangent_axis_b1').value)
        self._tangent_axis_b2 = int(gp('tangent_axis_b2').value)
        self._normal_sign_b = float(gp('normal_sign_b').value)
        self._force_scale_b = float(gp('force_scale_b').value)
        self._contact_threshold = float(gp('contact_threshold_n').value)
        self._single_side_abort_force = float(
            gp('single_side_abort_force_n').value)
        self._single_side_timeout = float(
            gp('single_side_timeout_sec').value)
        self._tangential_only_force = float(
            gp('tangential_only_force_n').value)
        self._tangential_only_timeout = float(
            gp('tangential_only_timeout_sec').value)
        self._maximum_force = float(gp('maximum_force_n').value)
        self._minimum_force = float(gp('minimum_force_n').value)
        self._target_force = float(gp('target_force_n').value)
        self._arm_joint_state_topic = str(
            gp('arm_joint_state_topic').value)
        configured_joint_names = [
            str(name) for name in gp('arm_joint_names').value
            if str(name) and str(name) != '__auto__'
        ]
        if configured_joint_names:
            self._arm_joint_names = set(configured_joint_names)
        else:
            self._arm_joint_names = {
                *(f'{self._side}_joint{index}' for index in range(1, 8)),
                *(f'{self._side}_nero_joint_{index}' for index in range(1, 8)),
            }
        self._motion_force_boost_enabled = bool(
            gp('motion_force_boost_enabled').value)
        self._motion_velocity_threshold = float(
            gp('motion_joint_velocity_threshold_rad_s').value)
        self._motion_force_margin = float(
            gp('motion_force_margin').value)
        self._motion_velocity_filter_tau = float(
            gp('motion_velocity_filter_tau_sec').value)
        self._motion_release_delay = float(
            gp('motion_boost_release_delay_sec').value)
        self._joint_state_timeout = float(
            gp('joint_state_timeout_sec').value)
        self._force_deadband = float(gp('force_deadband_n').value)
        self._hold_stable_time = float(gp('hold_stable_time_sec').value)
        self._hold_break_time = float(gp('hold_break_time_sec').value)
        self._hold_force_mode = str(gp('hold_force_mode').value).strip().lower()
        self._hold_min_weak_force = float(gp('hold_min_weak_force_n').value)
        self._hold_max_asymmetry = float(gp('hold_max_asymmetry').value)
        self._hold_hard_asymmetry = float(gp('hold_hard_asymmetry').value)
        self._force_overload_margin = float(
            gp('force_overload_margin_n').value)
        self._dx_min = int(gp('dx_min_counts').value)
        self._dx_max = int(gp('dx_max_counts').value)
        self._approach_step = int(gp('approach_step_counts').value)
        self._approach_settle_time = float(
            gp('approach_settle_time_sec').value)
        self._settle_time = float(gp('settle_time_sec').value)
        self._step_timeout = float(gp('step_timeout_sec').value)
        self._position_tolerance = int(
            gp('position_tolerance_counts').value)
        self._max_close_position = int(
            gp('max_close_position_counts').value)
        self._open_position_threshold = int(
            gp('open_position_threshold_counts').value)
        self._open_tolerance = int(gp('open_tolerance_counts').value)
        self._release_timeout = float(gp('release_timeout_sec').value)
        self._force_filter_cutoff = float(
            gp('force_filter_cutoff_hz').value)
        self._stiffness_window = int(gp('stiffness_window').value)
        self._slip_ratio_threshold = float(
            gp('slip_ratio_threshold').value)
        self._slip_ratio_rise_threshold = float(
            gp('slip_ratio_rise_threshold').value)
        self._slip_vibration_threshold = float(
            gp('slip_vibration_threshold').value)
        self._slip_normal_drop_threshold = float(
            gp('slip_normal_drop_threshold_n').value)
        self._slip_window = int(gp('slip_window').value)
        self._slip_observe_min_interval = float(
            gp('slip_observe_min_interval_sec').value)
        self._slip_guard_delay = float(
            gp('slip_guard_delay_sec').value)
        self._slip_fault_timeout = float(
            gp('slip_fault_timeout_sec').value)
        self._contact_loss_timeout = float(
            gp('contact_loss_timeout_sec').value)
        self._slip_force_boost_enabled = bool(
            gp('slip_force_boost_enabled').value)
        self._slip_force_step = float(gp('slip_force_step_n').value)
        self._slip_force_margin = float(gp('slip_force_margin').value)
        self._slip_action_cooldown = float(
            gp('slip_action_cooldown_sec').value)
        self._min_force_search_enabled = bool(
            gp('min_force_search_enabled').value)
        self._latch_search_after_slip = bool(
            gp('latch_search_after_slip').value)
        self._min_force_search_step = float(
            gp('min_force_search_step_n').value)
        self._min_force_search_interval = float(
            gp('min_force_search_interval_sec').value)
        self._min_force_search_delay = float(
            gp('min_force_search_delay_sec').value)

    def _validate_parameters(self) -> None:
        if self._side not in {'left', 'right'}:
            raise ValueError("side must be 'left' or 'right'")
        if self._control_rate <= 0.0:
            raise ValueError('control_rate_hz must be positive')
        if self._sensor_timeout <= 0.0 or self._position_timeout <= 0.0:
            raise ValueError('sensor and position timeouts must be positive')
        if self._tare_sample_count < 5:
            raise ValueError('tare_samples must be at least 5')
        if self._normal_sign_a == 0.0 or self._normal_sign_b == 0.0:
            raise ValueError('normal signs must be non-zero')
        if self._force_scale_a <= 0.0 or self._force_scale_b <= 0.0:
            raise ValueError('force scales must be positive')
        if not math.isfinite(self._tangent_noise_floor) or self._tangent_noise_floor < 0.0:
            raise ValueError('tangent_noise_floor_n must be finite and non-negative')
        if self._contact_threshold <= 0.0:
            raise ValueError('contact_threshold_n must be positive')
        if self._maximum_force <= self._contact_threshold:
            raise ValueError('maximum_force_n must exceed contact threshold')
        if self._single_side_abort_force <= self._contact_threshold:
            raise ValueError(
                'single_side_abort_force_n must exceed contact threshold')
        if self._tangential_only_force <= 0.0:
            raise ValueError('tangential_only_force_n must be positive')
        if self._tangential_only_timeout <= 0.0:
            raise ValueError('tangential_only_timeout_sec must be positive')
        if self._single_side_timeout <= 0.0:
            raise ValueError('single_side_timeout_sec must be positive')
        if not self._contact_threshold < self._target_force <= self._maximum_force:
            raise ValueError(
                'target_force_n must be above contact threshold and at or '
                'below maximum_force_n')
        if self._minimum_force <= self._contact_threshold:
            raise ValueError('minimum_force_n must exceed contact threshold')
        if self._minimum_force > self._maximum_force:
            raise ValueError('minimum_force_n must not exceed maximum_force_n')
        if self._target_force < self._minimum_force:
            raise ValueError('target_force_n must be at least minimum_force_n')
        if self._force_deadband < 0.0:
            raise ValueError('force_deadband_n must be non-negative')
        if self._hold_stable_time <= 0.0 or self._hold_break_time <= 0.0:
            raise ValueError('hold stability windows must be positive')
        if self._hold_force_mode not in {'min', 'mean'}:
            raise ValueError("hold_force_mode must be 'min' or 'mean'")
        if not 0.0 <= self._hold_max_asymmetry <= 1.0:
            raise ValueError('hold_max_asymmetry must be in [0, 1]')
        if not self._hold_max_asymmetry <= self._hold_hard_asymmetry <= 1.0:
            raise ValueError(
                'hold_hard_asymmetry must be >= hold_max_asymmetry and <= 1')
        if not 0.0 <= self._hold_min_weak_force <= self._target_force:
            raise ValueError(
                'hold_min_weak_force_n must be between 0 and target_force_n')
        if self._dx_min <= 0 or self._dx_max < self._dx_min:
            raise ValueError('require 0 < dx_min_counts <= dx_max_counts')
        if self._approach_step <= 0:
            raise ValueError('approach_step_counts must be positive')
        if self._approach_settle_time <= 0.0:
            raise ValueError('approach_settle_time_sec must be positive')
        if self._settle_time <= 0.0 or self._step_timeout <= self._settle_time:
            raise ValueError(
                'require 0 < settle_time_sec < step_timeout_sec')
        if self._slip_observe_min_interval <= 0.0:
            raise ValueError('slip_observe_min_interval_sec must be positive')
        if self._motion_velocity_threshold <= 0.0:
            raise ValueError('motion_joint_velocity_threshold_rad_s must be positive')
        if self._motion_force_margin < 1.0:
            raise ValueError('motion_force_margin must be at least 1.0')
        if self._motion_velocity_filter_tau <= 0.0:
            raise ValueError('motion_velocity_filter_tau_sec must be positive')
        if self._motion_release_delay < 0.0 or self._joint_state_timeout <= 0.0:
            raise ValueError('motion release delay and joint timeout are invalid')

    def _now(self) -> float:
        return time.monotonic()

    def _on_tactile_a(self, msg: SixAxisForce) -> None:
        self._raw_a = tuple(float(value) for value in msg.data)
        self._raw_a_time = self._now()
        self._observe_slip_if_fresh()

    def _on_tactile_b(self, msg: SixAxisForce) -> None:
        self._raw_b = tuple(float(value) for value in msg.data)
        self._raw_b_time = self._now()
        self._observe_slip_if_fresh()

    def _on_position(self, msg: Int32) -> None:
        self._position = int(msg.data)
        self._position_time = self._now()
        if self._dry_run and self._command_position is None:
            self._sim_position = self._position

    def _on_arm_joint_state(self, message: JointState) -> None:
        now = self._now()
        positions = {
            name: float(position)
            for name, position in zip(message.name, message.position)
            if name in self._arm_joint_names
        }
        if not positions:
            return
        reported_velocities: list[float] = []
        if message.velocity and len(message.velocity) == len(message.name):
            reported_velocities = [
                abs(float(velocity))
                for name, velocity in zip(message.name, message.velocity)
                if name in positions and math.isfinite(float(velocity))
            ]
        position_velocities: list[float] = []
        if self._last_joint_positions:
            dt = now - self._last_joint_state_time
            if 1e-4 < dt < 0.25:
                position_velocities = [
                    abs(value - self._last_joint_positions[name]) / dt
                    for name, value in positions.items()
                    if name in self._last_joint_positions
                ]
        raw_velocity = max(
            reported_velocities + position_velocities,
            default=0.0,
        )
        if self._last_joint_state_time > 0.0:
            dt = max(1e-4, now - self._last_joint_state_time)
            alpha = 1.0 - math.exp(-dt / self._motion_velocity_filter_tau)
            self._motion_velocity += alpha * (raw_velocity - self._motion_velocity)
        else:
            self._motion_velocity = raw_velocity
        self._last_joint_positions = positions
        self._last_joint_state_time = now
        if self._motion_velocity >= self._motion_velocity_threshold:
            self._last_motion_time = now
            self._motion_active = True

    def _update_motion_state(self, now: float) -> None:
        if now - self._last_joint_state_time > self._joint_state_timeout:
            self._motion_active = False
            self._motion_velocity = 0.0
            return
        if (
            self._motion_active
            and now - self._last_motion_time >= self._motion_release_delay
        ):
            self._motion_active = False

    def _effective_target_force(self) -> float:
        base = self._target_controller.target
        if not self._motion_force_boost_enabled or not self._motion_active:
            return base
        boosted = base * self._motion_force_margin
        return min(self._maximum_force - self._force_deadband, boosted)

    def _on_target_force_cmd(self, message: Float32) -> None:
        value = float(message.data)
        if not math.isfinite(value):
            self.get_logger().warn('target_force_cmd must be finite')
            return
        if not self._minimum_force <= value <= self._maximum_force:
            self.get_logger().warn(
                'target_force_cmd outside '
                f'{self._minimum_force:.3f}..{self._maximum_force:.3f}: '
                f'{value:.3f}')
            return
        self._target_force = value
        self._target_controller.set_target(value)
        self.get_logger().info(
            f'target force command set to {value:.3f}; '
            f'state={self._state}')

    def _observe_slip_if_fresh(self) -> None:
        if not self._tared:
            return
        now = self._now()
        if now - self._last_slip_observe_time < self._slip_observe_min_interval:
            return
        pair = self._compute_pair(now)
        if pair is None:
            return
        self._last_slip_observe_time = now
        self._slip_detector.observe(
            now,
            pair.mean_normal,
            pair.tangent,
            pair.max_ratio,
        )

    def _compute_pair(self, now: float) -> Optional[ForcePair]:
        if not self._tared:
            return None
        if self._raw_a is None or self._raw_b is None:
            return None
        if now - self._raw_a_time > self._sensor_timeout:
            return None
        if now - self._raw_b_time > self._sensor_timeout:
            return None
        return project_pair(
            self._raw_a,
            self._raw_b,
            self._zero_a,
            self._zero_b,
            self._mapping_a,
            self._mapping_b,
            self._contact_threshold,
            self._tangent_noise_floor,
        )

    def _current_position(self, now: float) -> Optional[int]:
        if self._dry_run and self._sim_position is not None:
            return self._sim_position
        if self._position is None:
            return None
        if now - self._position_time > self._position_timeout:
            return None
        return self._position

    def _update_filter(self, pair: ForcePair, now: float) -> tuple[float, float]:
        if self._last_control_time <= 0.0:
            dt = 1.0 / self._control_rate
        else:
            dt = max(1e-4, now - self._last_control_time)
        if self._filtered_normal is None:
            self._filtered_normal = pair.normal
            self._filtered_tangent = pair.tangent
        elif self._force_filter_cutoff > 0.0:
            alpha = 1.0 - math.exp(
                -2.0 * math.pi * self._force_filter_cutoff * dt)
            self._filtered_normal += alpha * (pair.normal - self._filtered_normal)
            self._filtered_tangent += alpha * (
                pair.tangent - self._filtered_tangent)
        else:
            self._filtered_normal = pair.normal
            self._filtered_tangent = pair.tangent
        return self._filtered_normal, self._filtered_tangent

    def _control_tick(self) -> None:
        now = self._now()
        self._update_motion_state(now)
        if self._state == 'TARE':
            self._collect_tare_sample(now)
            self._publish_diagnostics(now)
            self._last_control_time = now
            return

        pair = self._compute_pair(now)
        if pair is not None:
            self._last_pair = pair
            force = self._update_filter(pair, now)[0]
        else:
            force = self._filtered_normal or 0.0

        if self._state in MOTION_STATES and pair is None:
            self._fault('tactile_timeout', release=False)
            self._publish_diagnostics(now)
            self._last_control_time = now
            return
        if self._state in MOTION_STATES and now - self._raw_a_time > self._sensor_timeout:
            self._fault('tactile_a_timeout', release=False)
            self._publish_diagnostics(now)
            self._last_control_time = now
            return
        if self._state in MOTION_STATES and now - self._raw_b_time > self._sensor_timeout:
            self._fault('tactile_b_timeout', release=False)
            self._publish_diagnostics(now)
            self._last_control_time = now
            return

        position = self._current_position(now)
        if self._state in MOTION_STATES and position is None:
            self._fault('position_timeout', release=False)
            self._publish_diagnostics(now)
            self._last_control_time = now
            return

        if pair is not None:
            self._last_slip = self._slip_detector.assess()

        if self._step_pending:
            completed = self._check_step_completed(now, position)
            if self._state == 'FAULT':
                self._publish_diagnostics(now)
                self._last_control_time = now
                return
            if not completed:
                self._publish_diagnostics(now)
                self._last_control_time = now
                return
            self._step_pending = False
            if pair is not None and force > self._contact_threshold:
                self._stiffness.add_point(float(position), force)

        if self._state == 'IDLE':
            self._publish_diagnostics(now)
            self._last_control_time = now
            return
        if self._state == 'FAULT':
            self._publish_diagnostics(now)
            self._last_control_time = now
            return
        if self._state == 'RELEASE':
            self._process_release(now, position)
            self._publish_diagnostics(now)
            self._last_control_time = now
            return
        if pair is None or position is None:
            self._publish_diagnostics(now)
            self._last_control_time = now
            return

        if force > self._maximum_force + self._force_overload_margin:
            self._fault('overforce', release=True)
            self._publish_diagnostics(now)
            self._last_control_time = now
            return

        if (
            pair.normal < self._contact_threshold
            and pair.tangent >= self._tangential_only_force
        ):
            if self._tangential_only_since is None:
                self._tangential_only_since = now
            elif now - self._tangential_only_since >= self._tangential_only_timeout:
                self._fault('tangential_without_normal', release=False)
                self._publish_diagnostics(now)
                self._last_control_time = now
                return
        else:
            self._tangential_only_since = None

        face_a = pair.face_a.normal
        face_b = pair.face_b.normal
        one_side_high = (
            (face_a >= self._single_side_abort_force
             and face_b < self._contact_threshold)
            or (face_b >= self._single_side_abort_force
                and face_a < self._contact_threshold)
        )
        if one_side_high:
            if self._single_side_since is None:
                self._single_side_since = now
            elif now - self._single_side_since >= self._single_side_timeout:
                self._fault('single_side_contact', release=False)
                self._publish_diagnostics(now)
                self._last_control_time = now
                return
        else:
            self._single_side_since = None

        if self._state == 'APPROACH':
            self._process_approach(now, position, pair)
        elif self._state == 'CONTACT_SETTLE':
            self._process_contact_settle(now, position, pair)
        elif self._state in {'FORCE_RAMP', 'SLIP_RECOVER'}:
            self._process_force_ramp(
                now, position, force, pair, self._last_slip)
        elif self._state == 'HOLD':
            self._process_hold(
                now, position, force, pair, self._last_slip)

        self._publish_diagnostics(now)
        self._last_control_time = now

    def _process_approach(
        self, now: float, position: int, pair: ForcePair
    ) -> None:
        if pair.both_contact:
            self._state = 'CONTACT_SETTLE'
            self._contact_since = now
            self._contact_lost_since = None
            self._stiffness.reset()
            self._stiffness.add_point(float(position), pair.normal)
            return
        if position >= self._max_close_position - self._position_tolerance:
            self._fault('contact_not_found', release=False)
            return
        if self._command_position is None:
            self._command_position = position
        self._issue_step(self._approach_step)

    def _process_contact_settle(
        self, now: float, position: int, pair: ForcePair
    ) -> None:
        if not pair.both_contact:
            if self._contact_lost_since is None:
                self._contact_lost_since = now
            if now - self._contact_lost_since >= self._contact_loss_timeout:
                self._state = 'APPROACH'
            return
        self._contact_lost_since = None
        if now - self._contact_since >= self._settle_time:
            self._state = 'FORCE_RAMP'
            self._stiffness.add_point(float(position), pair.normal)

    def _confirmed_slip(
        self,
        now: float,
        pair: ForcePair,
        slip: SlipSnapshot,
    ) -> bool:
        """Return true only after slip risk persists on a two-sided grasp."""
        if (
            not pair.both_contact
            or not slip.risk
            or not self._slip_increase_armed
        ):
            self._slip_risk_since = None
            return False
        if self._slip_risk_since is None:
            self._slip_risk_since = now
            return False
        return now - self._slip_risk_since >= self._slip_guard_delay

    def _raise_target_for_slip(
        self,
        now: float,
        force: float,
        slip_confirmed: bool,
    ) -> bool:
        if (
            not self._slip_force_boost_enabled
            or not slip_confirmed
            or not self._slip_increase_armed
        ):
            return False
        previous = self._target_controller.target
        current = self._target_controller.update(
            now,
            force,
            at_target=False,
            slip_risk=True,
        )
        if current > previous + 1e-6:
            self.get_logger().warn(
                f'confirmed slip: target force {previous:.2f} -> '
                f'{current:.2f} N')
            self._force_in_band_since = None
            self._state = 'SLIP_RECOVER'
            self._slip_increase_armed = False
            return True
        return False

    def _hold_force(self, pair: ForcePair) -> float:
        if self._hold_force_mode == 'mean':
            return pair.mean_normal
        return pair.normal

    def _hold_ready(self, pair: ForcePair, force: float, target: float) -> bool:
        if not pair.both_contact:
            return False
        if self._hold_force_mode != 'mean':
            return abs(force - target) <= self._force_deadband
        if min(pair.face_a.normal, pair.face_b.normal) < self._hold_min_weak_force:
            return False
        if pair.asymmetry > self._hold_max_asymmetry:
            if pair.asymmetry <= self._hold_hard_asymmetry:
                self.get_logger().debug(
                    f'holding despite asymmetric contact: {pair.asymmetry:.3f}')
            return False
        return abs(force - target) <= self._force_deadband

    def _process_force_ramp(
        self,
        now: float,
        position: int,
        force: float,
        pair: ForcePair,
        slip: SlipSnapshot,
    ) -> None:
        target = self._effective_target_force()
        hold_force = self._hold_force(pair)
        if self._hold_ready(pair, hold_force, target):
            self._slip_increase_armed = True
        slip_confirmed = self._confirmed_slip(now, pair, slip)
        self._raise_target_for_slip(now, force, slip_confirmed)
        target = self._effective_target_force()
        hold_force = self._hold_force(pair)
        if self._hold_ready(pair, hold_force, target):
            if self._force_in_band_since is None:
                self._force_in_band_since = now
            if now - self._force_in_band_since >= self._hold_stable_time:
                self._state = 'HOLD'
                self._hold_since = now
                self._force_out_band_since = None
            return
        self._force_in_band_since = None
        self._last_stiffness = self._stiffness.estimate()
        decision = self._step_controller.decide(
            position,
            hold_force,
            target,
            self._last_stiffness,
        )
        if decision.reason == 'within_deadband':
            return
        if decision.reason == 'position_max':
            self._fault('position_limit_before_target_force', release=False)
            return
        if decision.reason == 'position_min':
            self._fault('position_limit_before_release', release=False)
            return
        if decision.delta == 0:
            self._state = 'HOLD'
            self._hold_since = now
            self._slip_risk_since = None
            return
        self._issue_step(decision.delta)

    def _process_hold(
        self,
        now: float,
        position: int,
        force: float,
        pair: ForcePair,
        slip: SlipSnapshot,
    ) -> None:
        if not pair.both_contact:
            if self._contact_lost_since is None:
                self._contact_lost_since = now
            if now - self._contact_lost_since >= self._contact_loss_timeout:
                self._fault('contact_lost', release=False)
            return
        self._contact_lost_since = None

        target = self._effective_target_force()
        hold_force = self._hold_force(pair)
        at_target = self._hold_ready(pair, hold_force, target)
        if at_target:
            self._slip_increase_armed = True
        slip_confirmed = self._confirmed_slip(now, pair, slip)
        previous_base = self._target_controller.target
        self._raise_target_for_slip(now, force, slip_confirmed)
        target = self._effective_target_force()
        at_target = self._hold_ready(pair, hold_force, target)

        if slip_confirmed and (
            self._target_controller.target
            >= self._maximum_force - self._force_deadband
            and now - self._slip_risk_since >= self._slip_fault_timeout
        ):
            self._fault('slip_unrecoverable', release=False)
            return

        if not at_target:
            if self._force_out_band_since is None:
                self._force_out_band_since = now
            if now - self._force_out_band_since >= self._hold_break_time:
                self._state = 'FORCE_RAMP'
                self._force_in_band_since = None
                self._force_out_band_since = None
            return
        self._force_out_band_since = None

        search_at_target = at_target and not self._motion_active
        new_target = self._target_controller.update(
            now,
            hold_force,
            search_at_target,
            slip_confirmed,
        )
        if abs(new_target - previous_base) > 1e-6:
            self._state = 'SLIP_RECOVER' if slip_confirmed else 'FORCE_RAMP'
            self._hold_since = now

    def _check_step_completed(
        self, now: float, position: Optional[int]
    ) -> bool:
        if not self._step_pending:
            return True
        if now - self._step_sent_at > self._step_timeout:
            self._fault('step_timeout', release=False)
            return False
        if position is None or self._step_target is None:
            return False
        if abs(position - self._step_target) > self._position_tolerance:
            return False
        settle_time = (
            self._approach_settle_time
            if self._state == 'APPROACH'
            else self._settle_time
        )
        return now - self._step_sent_at >= settle_time

    def _issue_step(self, delta: int) -> None:
        if self._step_pending or delta == 0:
            return
        base = self._position
        if self._dry_run and self._sim_position is not None:
            base = self._sim_position
        if base is None:
            self._fault('position_unavailable', release=False)
            return
        if self._command_position is None:
            self._command_position = base
        target = max(
            0,
            min(self._max_close_position, self._command_position + delta),
        )
        if target == self._command_position:
            return
        self._command_position = target
        self._step_target = target
        self._step_sent_at = self._now()
        self._step_pending = True
        if self._dry_run:
            self._sim_position = target
            self._position = target
            self._position_time = self._step_sent_at
        elif self._enable_motion:
            self._command_pub.publish(Int32(data=target))

    def _publish_open(self) -> None:
        self._command_position = 0
        self._step_target = 0
        self._step_sent_at = self._now()
        self._step_pending = False
        self._release_started_at = self._now()
        if self._dry_run:
            self._sim_position = 0
            self._position = 0
            self._position_time = self._now()
        elif self._enable_motion:
            self._command_pub.publish(Int32(data=0))

    def _process_release(self, now: float, position: Optional[int]) -> None:
        if position is not None and position <= self._open_tolerance:
            self._state = 'IDLE'
            return
        if now - self._release_started_at >= self._release_timeout:
            self._fault('release_timeout', release=False)

    def _fault(self, reason: str, release: bool) -> None:
        self._fault_reason = reason
        self._step_pending = False
        self.get_logger().error(f'adaptive grasp fault: {reason}')
        if release:
            self._state = 'RELEASE'
            self._publish_open()
        else:
            self._state = 'FAULT'

    def _begin_tare(self, pending_start: bool) -> None:
        self._tare_samples.clear()
        self._tare_pending_start = pending_start
        self._tared = False
        self._filtered_normal = None
        self._filtered_tangent = None
        self._slip_detector.reset()
        self._stiffness.reset()
        self._state = 'TARE'

    def _collect_tare_sample(self, now: float) -> None:
        if self._raw_a is None or self._raw_b is None:
            return
        if now - self._raw_a_time > self._sensor_timeout:
            return
        if now - self._raw_b_time > self._sensor_timeout:
            return
        self._tare_samples.append((self._raw_a, self._raw_b))
        if len(self._tare_samples) < self._tare_sample_count:
            return
        self._zero_a = [
            sum(sample[0][axis] for sample in self._tare_samples)
            / len(self._tare_samples)
            for axis in range(6)
        ]
        self._zero_b = [
            sum(sample[1][axis] for sample in self._tare_samples)
            / len(self._tare_samples)
            for axis in range(6)
        ]
        self._tared = True
        self._last_slip_observe_time = 0.0
        self._slip_detector.reset()
        if self._tare_pending_start:
            self._tare_pending_start = False
            self._start_motion(now)
        else:
            self._state = 'IDLE'
        self.get_logger().info(
            f'tare complete from {len(self._tare_samples)} samples')

    def _start_motion(self, now: float) -> None:
        position = self._current_position(now)
        if position is None:
            self._fault('position_unavailable', release=False)
            return
        self._command_position = position
        self._step_pending = False
        self._stiffness.reset()
        self._slip_detector.reset()
        self._target_controller.reset(self._target_force)
        self._hold_since = 0.0
        self._force_in_band_since: Optional[float] = None
        self._force_out_band_since: Optional[float] = None
        self._contact_since = 0.0
        self._contact_lost_since = None
        self._tangential_only_since = None
        self._single_side_since = None
        self._slip_risk_since = None
        self._slip_increase_armed = False
        self._last_slip = SlipSnapshot(False, 0.0, 0.0, 0.0, 0.0, 0.0)
        self._fault_reason = ''
        self._state = 'APPROACH'
        self.get_logger().info(
            f'grasp started at position={position}, '
            f'target={self._target_controller.target:.3f}')

    def _on_start(self, _request, response: Trigger.Response) -> Trigger.Response:
        if self._state not in {'IDLE', 'FAULT'}:
            response.success = False
            response.message = f'cannot start from state {self._state}'
            return response
        now = self._now()
        position = self._current_position(now)
        if position is None:
            response.success = False
            response.message = 'position feedback unavailable'
            return response
        if not self._tared:
            if not self._auto_tare_on_start:
                response.success = False
                response.message = 'sensor is not tared; call ~/tare first'
                return response
            if position > self._open_position_threshold:
                response.success = False
                response.message = (
                    'open gripper before auto-tare or call ~/tare at no load')
                return response
            self._begin_tare(pending_start=True)
            response.success = True
            response.message = 'auto-tare started; grasp will follow'
            return response
        self._start_motion(now)
        response.success = self._state == 'APPROACH'
        response.message = (
            'grasp started' if response.success else self._fault_reason)
        return response

    def _on_stop(self, _request, response: Trigger.Response) -> Trigger.Response:
        self._state = 'IDLE'
        self._step_pending = False
        self._fault_reason = ''
        response.success = True
        response.message = 'adaptive grasp stopped; current position held'
        return response

    def _on_open(self, _request, response: Trigger.Response) -> Trigger.Response:
        self._state = 'RELEASE'
        self._fault_reason = ''
        self._publish_open()
        response.success = True
        response.message = 'opening gripper'
        return response

    def _on_tare(self, _request, response: Trigger.Response) -> Trigger.Response:
        if self._state != 'IDLE':
            response.success = False
            response.message = f'cannot tare from state {self._state}'
            return response
        position = self._current_position(self._now())
        if position is None:
            response.success = False
            response.message = 'position feedback unavailable'
            return response
        if position > self._open_position_threshold:
            response.success = False
            response.message = 'open gripper before taring at no load'
            return response
        self._begin_tare(pending_start=False)
        response.success = True
        response.message = 'tare started'
        return response

    def _on_parameters(self, parameters) -> SetParametersResult:
        maximum = self._maximum_force
        for parameter in parameters:
            name = parameter.name
            value = parameter.value
            if name == 'target_force_n':
                if not isinstance(value, (int, float)):
                    return SetParametersResult(
                        successful=False,
                        reason='target_force_n must be numeric')
                if not self._minimum_force <= float(value) <= maximum:
                    return SetParametersResult(
                        successful=False,
                        reason='target_force_n must be within minimum/maximum force')
                self._target_force = float(value)
                self._target_controller.set_target(self._target_force)
            elif name in {'maximum_force_n', 'minimum_force_n'}:
                return SetParametersResult(
                    successful=False,
                    reason=f'{name} is startup-only; restart the node')
        return SetParametersResult(successful=True)

    def _raw_force_component(self, face: str, axis: int) -> float:
        raw = self._raw_a if face == 'a' else self._raw_b
        zero = self._zero_a if face == 'a' else self._zero_b
        scale = self._force_scale_a if face == 'a' else self._force_scale_b
        if raw is None or axis < 0 or axis > 2:
            return 0.0
        return (float(raw[axis]) - float(zero[axis])) * scale

    def _publish_diagnostics(self, now: float) -> None:
        pair = self._last_pair
        force = self._filtered_normal or 0.0
        tangent = self._filtered_tangent or 0.0
        target = self._effective_target_force()
        base_target = self._target_controller.target
        slip = self._last_slip
        state_msg = String()
        state_msg.data = self._state
        self._state_pub.publish(state_msg)
        self._normal_pub.publish(Float32(data=force))
        self._tangent_pub.publish(Float32(data=tangent))
        self._target_pub.publish(Float32(data=target))
        self._slip_score_pub.publish(Float32(data=slip.score))
        if self._last_stiffness is not None:
            self._stiffness_pub.publish(
                Float32(data=float(self._last_stiffness)))
        if pair is not None:
            self._normal_a_pub.publish(Float32(data=pair.face_a.normal))
            self._normal_b_pub.publish(Float32(data=pair.face_b.normal))
            self._ratio_pub.publish(Float32(data=pair.max_ratio))

        status = DiagnosticStatus()
        status.name = f'dual_nero_adaptive_grasp.{self._side}'
        status.hardware_id = f'{self._side}_omnipicker3'
        if self._state in {'FAULT', 'RELEASE'}:
            status.level = DiagnosticStatus.ERROR
            status.message = self._fault_reason or self._state.lower()
        elif slip.risk:
            status.level = DiagnosticStatus.WARN
            status.message = f'{self._state}: slip risk'
        else:
            status.level = DiagnosticStatus.OK
            status.message = self._state
        position = self._current_position(now)
        status.values = [
            KeyValue(key='state', value=self._state),
            KeyValue(key='fault_reason', value=self._fault_reason),
            KeyValue(key='normal_force', value=f'{force:.4f}'),
            KeyValue(key='normal_force_a',
                     value=f'{pair.face_a.normal:.4f}' if pair else 'nan'),
            KeyValue(key='normal_force_b',
                     value=f'{pair.face_b.normal:.4f}' if pair else 'nan'),
            KeyValue(key='tangential_force', value=f'{tangent:.4f}'),
            KeyValue(key='tangent_noise_floor_n',
                     value=f'{self._tangent_noise_floor:.4f}'),
            KeyValue(key='both_contact',
                     value=str(pair.both_contact).lower() if pair else 'false'),
            KeyValue(key='friction_ratio',
                     value=f'{pair.max_ratio:.4f}' if pair else 'nan'),
            KeyValue(key='force_asymmetry',
                     value=f'{pair.asymmetry:.4f}' if pair else 'nan'),
            KeyValue(key='fx_a', value=f'{self._raw_force_component("a", 0):.4f}'),
            KeyValue(key='fy_a', value=f'{self._raw_force_component("a", 1):.4f}'),
            KeyValue(key='fz_a', value=f'{self._raw_force_component("a", 2):.4f}'),
            KeyValue(key='fx_b', value=f'{self._raw_force_component("b", 0):.4f}'),
            KeyValue(key='fy_b', value=f'{self._raw_force_component("b", 1):.4f}'),
            KeyValue(key='fz_b', value=f'{self._raw_force_component("b", 2):.4f}'),
            KeyValue(key='hold_force', value=f'{self._hold_force(pair):.4f}' if pair else 'nan'),
            KeyValue(key='hold_force_mode', value=self._hold_force_mode),
            KeyValue(key='hold_min_weak_force_n',
                     value=f'{self._hold_min_weak_force:.4f}'),
            KeyValue(key='hold_max_asymmetry', value=f'{self._hold_max_asymmetry:.4f}'),
            KeyValue(key='hold_hard_asymmetry', value=f'{self._hold_hard_asymmetry:.4f}'),
            KeyValue(key='target_force', value=f'{target:.4f}'),
            KeyValue(key='base_target_force', value=f'{base_target:.4f}'),
            KeyValue(key='last_stable_force',
                     value=f'{self._target_controller.last_stable_force:.4f}'),
            KeyValue(key='min_force_search_enabled',
                     value=str(self._min_force_search_enabled).lower()),
            KeyValue(key='search_latched',
                     value=str(self._target_controller.search_latched).lower()),
            KeyValue(key='arm_motion_active', value=str(self._motion_active).lower()),
            KeyValue(key='arm_motion_velocity', value=f'{self._motion_velocity:.6f}'),
            KeyValue(key='stiffness',
                     value=(f'{self._last_stiffness:.6g}'
                            if self._last_stiffness is not None else 'unknown')),
            KeyValue(key='slip_score', value=f'{slip.score:.4f}'),
            KeyValue(key='slip_risk', value=str(slip.risk).lower()),
            KeyValue(key='slip_increase_armed',
                     value=str(self._slip_increase_armed).lower()),
            KeyValue(key='slip_force_boost_enabled',
                     value=str(self._slip_force_boost_enabled).lower()),
            KeyValue(key='position',
                     value=str(position) if position is not None else 'unknown'),
            KeyValue(key='command_position',
                     value=(str(self._command_position)
                            if self._command_position is not None else 'none')),
            KeyValue(key='dry_run', value=str(self._dry_run).lower()),
            KeyValue(key='enable_motion', value=str(self._enable_motion).lower()),
        ]
        diagnostics = DiagnosticArray()
        diagnostics.header.stamp = self.get_clock().now().to_msg()
        diagnostics.status = [status]
        self._diagnostics_pub.publish(diagnostics)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AdaptiveGraspNode()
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
