from __future__ import annotations

import os
import socket
import tempfile
import threading
import time
import unittest

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionIK
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Int32
from std_srvs.srv import SetBool

from dual_nero_vla_bridge.protocol import recv_frame, send_frame
from dual_nero_vla_bridge.vla_bridge import NeroVlaBridge


class FakeIkServer(Node):
    def __init__(self, mode: str = 'success') -> None:
        super().__init__('fake_compute_ik')
        self.mode = mode
        self.requests: list[GetPositionIK.Request] = []
        self.create_service(GetPositionIK, '/compute_ik', self._handle)

    def _handle(self, request, response):
        self.requests.append(request)
        if self.mode == 'failure':
            response.error_code.val = MoveItErrorCodes.NO_IK_SOLUTION
            return response
        seed = list(request.ik_request.robot_state.joint_state.position)
        offset = 0.2 if self.mode == 'large_step' else 0.01
        if self.mode == 'echo_x':
            solution = [
                request.ik_request.pose_stamped.pose.position.x] * 7
        else:
            solution = [value + offset for value in seed]
        response.solution.joint_state.name = list(
            request.ik_request.robot_state.joint_state.name)
        response.solution.joint_state.position = solution
        response.error_code.val = MoveItErrorCodes.SUCCESS
        return response


class FakeTrajectoryServer(Node):
    def __init__(self) -> None:
        super().__init__('fake_trajectory_server')
        self.goals: list[dict] = []
        self.goal_event = threading.Event()
        self._server = ActionServer(
            self,
            FollowJointTrajectory,
            '/dual_arm_controller/follow_joint_trajectory',
            execute_callback=self._execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
        )

    def _execute(self, goal_handle):
        trajectory = goal_handle.request.trajectory
        self.goals.append({
            'joint_names': list(trajectory.joint_names),
            'points': [
                {
                    'positions': list(point.positions),
                    'time_from_start': (
                        point.time_from_start.sec
                        + point.time_from_start.nanosec * 1e-9),
                }
                for point in trajectory.points
            ],
        })
        self.goal_event.set()
        time.sleep(0.02)
        goal_handle.succeed()
        result = FollowJointTrajectory.Result()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        return result


class FakeFeedback(Node):
    def __init__(self) -> None:
        super().__init__('fake_vla_feedback')
        self.tcp_pub = self.create_publisher(PoseStamped, '/left/feedback/tcp_pose', 10)
        self.joint_pub = self.create_publisher(JointState, '/left/feedback/joint_states', 10)
        self.gripper_pub = self.create_publisher(Float32, '/left_gripper/width', 10)
        self.create_timer(0.05, self._publish)

    def _publish(self) -> None:
        pose = PoseStamped()
        pose.header.frame_id = 'left_base_link'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = 0.1
        pose.pose.position.y = 0.2
        pose.pose.position.z = 0.3
        pose.pose.orientation.w = 1.0
        self.tcp_pub.publish(pose)

        joints = JointState()
        joints.header.stamp = pose.header.stamp
        joints.name = [f'joint{index}' for index in range(1, 8)]
        joints.position = [0.0] * 7
        self.joint_pub.publish(joints)

        gripper = Float32()
        gripper.data = 0.09
        self.gripper_pub.publish(gripper)


class FakeGripperCommandSink(Node):
    def __init__(self) -> None:
        super().__init__('fake_gripper_command_sink')
        self.commands: list[int] = []
        self.create_subscription(
            Int32, '/left_gripper/position_cmd', self._handle, 10)

    def _handle(self, msg: Int32) -> None:
        self.commands.append(int(msg.data))


class FakeControlGate(Node):
    def __init__(self) -> None:
        super().__init__('fake_left_control_gate')
        self.enabled = False
        self.requests: list[bool] = []
        self.create_service(
            SetBool, '/left/control_enable', self._handle)

    def _handle(self, request, response):
        self.enabled = bool(request.data)
        self.requests.append(self.enabled)
        response.success = True
        response.message = 'ok'
        return response


class FakeStreamCommandSink(Node):
    def __init__(self) -> None:
        super().__init__('fake_stream_command_sink')
        self.commands: list[dict] = []
        self.command_event = threading.Event()
        self.create_subscription(
            JointState, '/left/control/joint_states', self._handle, 10)

    def _handle(self, msg: JointState) -> None:
        self.commands.append({
            'name': list(msg.name),
            'position': list(msg.position),
            'stamp': (msg.header.stamp.sec, msg.header.stamp.nanosec),
        })
        self.command_event.set()


class BridgeClient:
    def __init__(self, socket_path: str) -> None:
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.socket.settimeout(2.0)
        self.socket.connect(socket_path)

    def close(self) -> None:
        self.socket.close()

    def request(self, command: str, **fields):
        send_frame(self.socket, {'cmd': command, **fields})
        return recv_frame(self.socket)[0]


class MotionPipelineTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        rclpy.shutdown()

    def _start(
        self,
        mode: str,
        ik_mode: str = 'success',
        allow_real_motion: bool = False,
        allow_gripper_motion: bool = False,
        watchdog_timeout: float = 5.0,
        stream_feedback_timeout: float = 5.0,
        stream_rate_hz: float = 100.0,
    ):
        self.tempdir = tempfile.TemporaryDirectory(prefix='nero-vla-motion-test-')
        socket_path = os.path.join(self.tempdir.name, 'bridge.sock')
        self.feedback = FakeFeedback()
        self.ik = FakeIkServer(ik_mode)
        self.trajectory = FakeTrajectoryServer()
        self.gripper_sink = FakeGripperCommandSink()
        self.control_gate = FakeControlGate()
        self.stream_sink = FakeStreamCommandSink()
        self.bridge = NeroVlaBridge(parameter_overrides=[
            Parameter('socket_path', value=socket_path),
            Parameter('execution_mode', value=mode),
            Parameter('allow_real_motion', value=allow_real_motion),
            Parameter('gripper_enabled', value=allow_gripper_motion),
            Parameter('allow_gripper_motion', value=allow_gripper_motion),
            Parameter('observation_timeout_sec', value=2.0),
            Parameter('watchdog_timeout_sec', value=watchdog_timeout),
            Parameter('stop_service_timeout_sec', value=0.01),
            Parameter('stream_command_rate_hz', value=stream_rate_hz),
            Parameter('reference_shaper_enabled', value=False),
            Parameter(
                'stream_feedback_timeout_sec', value=stream_feedback_timeout),
            Parameter('ik_timeout_sec', value=0.05),
            Parameter('ik_service_timeout_sec', value=0.3),
            Parameter('trajectory_server_timeout_sec', value=0.5),
            Parameter('trajectory_result_timeout_sec', value=1.0),
            Parameter('trajectory_duration_sec', value=0.05),
            Parameter('gripper_feedback_timeout_sec', value=2.0),
        ])
        self.executor = MultiThreadedExecutor(num_threads=5)
        for node in (
            self.feedback,
            self.gripper_sink,
            self.control_gate,
            self.stream_sink,
            self.ik,
            self.trajectory,
            self.bridge,
        ):
            self.executor.add_node(node)
        self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.spin_thread.start()
        self.client = BridgeClient(socket_path)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            status = self.client.request('ping')
            if (
                status.get('state_ready')
                and status.get('gripper_feedback_ready')
                and self.bridge._ik_client.service_is_ready()
            ):
                return status
            time.sleep(0.05)
        self.fail('bridge feedback or fake IK service did not become ready')

    def tearDown(self) -> None:
        if hasattr(self, 'client'):
            self.client.close()
        if hasattr(self, 'bridge'):
            self.bridge.shutdown_bridge()
        if hasattr(self, 'executor'):
            self.executor.shutdown()
        for name in (
            'feedback',
            'gripper_sink',
            'control_gate',
            'stream_sink',
            'ik',
            'trajectory',
            'bridge',
        ):
            node = getattr(self, name, None)
            if node is not None:
                node.destroy_node()
        if hasattr(self, 'tempdir'):
            self.tempdir.cleanup()

    def test_dry_run_filters_without_calling_ik(self) -> None:
        self._start('dry_run')
        response = self.client.request(
            'send_action', action=[0.15, 0.2, 0.3, 0.0, 0.0, 0.0, 0.8])
        self.assertTrue(response['ok'])
        self.assertTrue(response['accepted'])
        self.assertFalse(response['executed'])
        self.assertEqual(response['mode'], 'dry_run')
        self.assertAlmostEqual(response['action'][0], 0.11, places=6)
        self.assertEqual(self.ik.requests, [])
        self.assertEqual(self.trajectory.goals, [])
        self.assertFalse(response['gripper_commanded'])
        self.assertEqual(self.gripper_sink.commands, [])

    def test_ik_dry_run_returns_validated_joint_target(self) -> None:
        self._start('ik_dry_run')
        response = self.client.request(
            'send_action', action=[0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.8])
        self.assertTrue(response['ok'])
        self.assertTrue(response['accepted'])
        self.assertFalse(response['executed'])
        self.assertEqual(response['mode'], 'ik_dry_run')
        self.assertEqual(len(self.ik.requests), 1)
        request = self.ik.requests[0].ik_request
        self.assertEqual(request.group_name, 'left_arm')
        self.assertEqual(request.ik_link_name, 'left_tcp_link')
        self.assertEqual(request.pose_stamped.header.frame_id, 'left_base_link')
        self.assertEqual(
            list(request.robot_state.joint_state.name),
            [f'left_joint{index}' for index in range(1, 8)],
        )
        self.assertEqual(response['joint_target'], [0.01] * 7)
        self.assertFalse(self.trajectory.goal_event.is_set())

    def test_trajectory_mode_sends_short_joint_trajectory(self) -> None:
        self._start('trajectory', allow_real_motion=True)
        response = self.client.request(
            'send_action', action=[0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.8])
        self.assertTrue(response['ok'])
        self.assertTrue(response['accepted'])
        self.assertTrue(response['queued'])
        self.assertEqual(response['mode'], 'trajectory')
        self.assertTrue(self.trajectory.goal_event.wait(timeout=2.0))
        self.assertEqual(len(self.trajectory.goals), 1)
        goal = self.trajectory.goals[0]
        self.assertEqual(
            goal['joint_names'], [f'left_joint{index}' for index in range(1, 8)])
        self.assertEqual(len(goal['points']), 1)
        self.assertEqual(goal['points'][0]['positions'], [0.01] * 7)
        self.assertAlmostEqual(goal['points'][0]['time_from_start'], 0.05, places=6)

    def test_stream_mode_publishes_and_holds_latest_joint_target(self) -> None:
        self._start(
            'stream',
            allow_real_motion=True,
            stream_rate_hz=50.0,
        )
        response = self.client.request(
            'send_action', action=[0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.8])
        self.assertTrue(response['ok'])
        self.assertTrue(response['accepted'])
        self.assertEqual(response['mode'], 'stream')
        self.assertEqual(response['stream_sequence'], 1)
        self.assertNotIn('trajectory_sequence', response)

        deadline = time.monotonic() + 2.0
        while len(self.stream_sink.commands) < 3 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertGreaterEqual(len(self.stream_sink.commands), 3)
        self.assertFalse(self.trajectory.goal_event.is_set())
        for command in self.stream_sink.commands:
            self.assertEqual(
                command['name'],
                [f'joint{index}' for index in range(1, 8)],
            )
            self.assertEqual(command['position'], [0.01] * 7)
        status = self.client.request('ping')
        self.assertTrue(status['stream']['stream_gate_open'])
        self.assertEqual(status['stream']['state'], 'streaming')
        self.assertEqual(status['stream']['pending_sequence'], 1)
        self.assertEqual(self.control_gate.requests[0], True)

    def test_stream_stop_stops_command_publishing(self) -> None:
        self._start('stream', allow_real_motion=True, stream_rate_hz=50.0)
        response = self.client.request(
            'send_action', action=[0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.8])
        self.assertTrue(response['accepted'])
        deadline = time.monotonic() + 2.0
        while len(self.stream_sink.commands) < 3 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertGreaterEqual(len(self.stream_sink.commands), 3)

        stopped = self.client.request('stop')
        self.assertTrue(stopped['stopped'])
        time.sleep(0.1)
        count_after_stop = len(self.stream_sink.commands)
        time.sleep(0.15)
        self.assertLessEqual(len(self.stream_sink.commands), count_after_stop)
        self.assertIn('stop command received', self.client.request('ping')['motion_fault'])
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            if False in self.control_gate.requests:
                break
            time.sleep(0.02)
        self.assertIn(False, self.control_gate.requests)

    def test_stream_latest_target_replaces_pending_target(self) -> None:
        self._start(
            'stream',
            ik_mode='echo_x',
            allow_real_motion=True,
            stream_rate_hz=20.0,
        )
        first = self.client.request(
            'send_action', action=[0.10, 0.2, 0.3, 0.0, 0.0, 0.0, 0.8])
        self.assertEqual(first['stream_sequence'], 1)
        second = self.client.request(
            'send_action', action=[0.11, 0.2, 0.3, 0.0, 0.0, 0.0, 0.8])
        self.assertEqual(second['stream_sequence'], 2)
        self.assertEqual(second['joint_target'], [0.11] * 7)

        time.sleep(0.2)
        self.assertGreaterEqual(len(self.stream_sink.commands), 2)
        self.assertEqual(self.stream_sink.commands[-1]['position'], [0.11] * 7)
        status = self.client.request('ping')
        self.assertEqual(status['stream']['pending_sequence'], 2)
        self.assertEqual(len(self.trajectory.goals), 0)

    def test_stream_timeout_latches_fault_and_stops_publishing(self) -> None:
        self._start(
            'stream',
            allow_real_motion=True,
            watchdog_timeout=0.2,
            stream_feedback_timeout=0.2,
            stream_rate_hz=50.0,
        )
        response = self.client.request(
            'send_action', action=[0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.8])
        self.assertTrue(response['accepted'])
        deadline = time.monotonic() + 2.0
        fault = None
        while time.monotonic() < deadline:
            fault = self.client.request('ping')['motion_fault']
            if fault:
                break
            time.sleep(0.02)
        self.assertIsNotNone(fault)
        self.assertIn('timeout', fault)
        time.sleep(0.1)
        count_after_fault = len(self.stream_sink.commands)
        time.sleep(0.15)
        self.assertLessEqual(len(self.stream_sink.commands), count_after_fault)

    def test_ik_failure_latches_motion_fault(self) -> None:
        self._start('trajectory', ik_mode='failure', allow_real_motion=True)
        response = self.client.request(
            'send_action', action=[0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.8])
        self.assertTrue(response['ok'])
        self.assertFalse(response['accepted'])
        self.assertIn('IK failed', response['error'])
        latched = self.client.request(
            'send_action', action=[0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.8])
        self.assertFalse(latched['accepted'])
        self.assertIn('motion fault latched', latched['error'])
        self.assertFalse(self.trajectory.goal_event.is_set())

    def test_large_ik_joint_step_is_rejected(self) -> None:
        self._start('ik_dry_run', ik_mode='large_step')
        response = self.client.request(
            'send_action', action=[0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.8])
        self.assertTrue(response['ok'])
        self.assertFalse(response['accepted'])
        self.assertIn('exceeds', response['error'])

    def test_enabled_gripper_action_publishes_raw_position(self) -> None:
        self._start('ik_dry_run', allow_gripper_motion=True)
        response = self.client.request(
            'send_action', action=[0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.8])
        self.assertTrue(response['accepted'])
        self.assertTrue(response['gripper_commanded'])
        self.assertEqual(response['gripper_position'], 198)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and not self.gripper_sink.commands:
            time.sleep(0.02)
        self.assertEqual(self.gripper_sink.commands, [198])

    def test_closed_normalized_gripper_uses_command_limit_990(self) -> None:
        self._start('ik_dry_run', allow_gripper_motion=True)
        response = self.client.request(
            'send_action', action=[0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.0])
        self.assertTrue(response['accepted'])
        self.assertTrue(response['gripper_commanded'])
        self.assertEqual(response['gripper_position'], 990)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and not self.gripper_sink.commands:
            time.sleep(0.02)
        self.assertEqual(self.gripper_sink.commands, [990])

    def test_ik_failure_does_not_command_gripper(self) -> None:
        self._start(
            'ik_dry_run',
            ik_mode='failure',
            allow_gripper_motion=True,
        )
        response = self.client.request(
            'send_action', action=[0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.8])
        self.assertFalse(response['accepted'])
        self.assertEqual(self.gripper_sink.commands, [])


if __name__ == '__main__':
    unittest.main()
