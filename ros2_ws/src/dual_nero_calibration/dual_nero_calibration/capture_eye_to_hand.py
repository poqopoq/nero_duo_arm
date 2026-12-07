#!/usr/bin/env python3
"""Autonomously move a held chessboard and capture head-camera samples.

The operator first places the robot at a seed pose where the grasped board is
clearly visible in the fixed head camera. The script then plans collision-aware
MoveIt joint goals around that seed pose, captures valid board detections, and
returns to the seed. Solving is done by ``solve_extrinsics --camera scene``.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    MoveItErrorCodes,
    PlanningScene,
)
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from shape_msgs.msg import SolidPrimitive
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

from .board_collision import board_collision_box, load_tool_board
from .board_quality import DetectionError, detect_chessboard
from .common import (
    default_deployment_dir,
    invert_transform,
    load_yaml,
    transform_from_msg,
)
from .eye_to_hand_planner import generate_joint_poses
from .frame_selection import nearest_pose
from .kinematics import load_arm_chain
from .session import make_session_dir, save_sample, write_metadata


class EyeToHandCapture(Node):
    def __init__(self, args) -> None:
        super().__init__('capture_eye_to_hand')
        self.args = args
        self.side = args.side
        share = Path(get_package_share_directory('dual_nero_calibration'))
        targets = load_yaml(
            share / 'config' / 'calibration_targets.yaml')['cameras']
        if args.camera not in targets:
            raise RuntimeError(f'camera must be one of {sorted(targets)}')
        self.camera_cfg = targets[args.camera]
        if self.camera_cfg.get('mode') != 'eye_to_hand':
            raise RuntimeError(
                f'{args.camera} is mode {self.camera_cfg.get("mode")!r}; '
                'set it to eye_to_hand first')
        if args.camera != 'scene':
            raise RuntimeError('held-board autonomous capture is intended for '
                               'the fixed scene/head camera')
        self.board_cfg = load_yaml(
            share / 'config' / 'calibration_board.yaml')['board']
        if self.board_cfg.get('type', 'chessboard') != 'chessboard':
            raise RuntimeError('held-board capture currently supports a '
                               'chessboard only')

        self.chain = load_arm_chain(
            self.side, xacro_args=args.xacro_args)
        self.pattern_size = (
            int(self.board_cfg['pattern_cols']),
            int(self.board_cfg['pattern_rows']),
        )
        square = float(self.board_cfg['square_length_m'])
        grid = np.mgrid[
            0:self.pattern_size[0], 0:self.pattern_size[1]
        ].T.reshape(-1, 2).astype(np.float32)
        self.object_points = np.column_stack(
            [grid * square, np.zeros(len(grid), dtype=np.float32)])

        root = (
            Path(args.output_dir).expanduser()
            if args.output_dir else default_deployment_dir('calibration_data'))
        self.session_dir = make_session_dir(
            root, args.camera, 'eye_to_hand_auto')

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest_image = None
        self.latest_image_time = 0.0
        self.latest_info = None
        self.joints: dict[str, float] = {}
        self.saved: list[dict] = []
        self.seed_joints: np.ndarray | None = None
        self.active_goal = None
        self.lock = threading.Lock()

        self.move_client = ActionClient(
            self, MoveGroup, args.moveit_action)
        self.clear_cancel_client = self.create_client(
            Empty, args.clear_cancel_service)
        self.planning_scene_client = self.create_client(
            ApplyPlanningScene, args.apply_planning_scene_service)
        self.board_attached = False

        self.create_subscription(
            CameraInfo, self.camera_cfg['info_topic'], self._info_cb,
            qos_profile_sensor_data)
        self.create_subscription(
            Image, self.camera_cfg['image_topic'], self._image_cb,
            qos_profile_sensor_data)
        for topic in args.joint_state_topics:
            self.create_subscription(
                JointState, topic, self._joint_cb, qos_profile_sensor_data)

    def _info_cb(self, msg: CameraInfo) -> None:
        self.latest_info = msg

    def _image_cb(self, msg: Image) -> None:
        with self.lock:
            self.latest_image = msg
            self.latest_image_time = time.monotonic()

    def _joint_cb(self, msg: JointState) -> None:
        with self.lock:
            for name, position in zip(msg.name, msg.position):
                self.joints[name] = float(position)

    def current_joints(self) -> np.ndarray | None:
        with self.lock:
            values = [self.joints.get(name) for name in self.chain.joint_names]
        if any(value is None for value in values):
            return None
        return np.asarray(values, dtype=np.float64)

    def wait_ready(self, timeout_sec: float) -> None:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if (self.current_joints() is not None
                    and self.latest_image is not None
                    and self.latest_info is not None
                    and self.move_client.server_is_ready()):
                return
            time.sleep(0.1)
        raise RuntimeError(
            'timed out waiting for joint state, head camera and /move_action')

    def _wait_future(self, future, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if future.done():
                return True
            time.sleep(0.02)
        return False

    def _clear_cancel(self) -> None:
        if not self.clear_cancel_client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(
                f'service {self.args.clear_cancel_service} is unavailable')
        future = self.clear_cancel_client.call_async(Empty.Request())
        if not self._wait_future(future, 2.0):
            raise RuntimeError('trajectory clear-cancel service timed out')
        future.result()

    def _make_goal(self, target: np.ndarray):
        goal = MoveGroup.Goal()
        goal.request = MotionPlanRequest()
        goal.request.group_name = f'{self.side}_arm'
        goal.request.num_planning_attempts = int(self.args.planning_attempts)
        goal.request.allowed_planning_time = float(self.args.planning_time_sec)
        goal.request.max_velocity_scaling_factor = float(
            self.args.velocity_scaling)
        goal.request.max_acceleration_scaling_factor = float(
            self.args.acceleration_scaling)
        goal.request.start_state.is_diff = True
        constraints = Constraints()
        for name, position in zip(self.chain.joint_names, target):
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = float(position)
            constraint.tolerance_above = float(self.args.goal_tolerance_rad)
            constraint.tolerance_below = float(self.args.goal_tolerance_rad)
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)
        goal.request.goal_constraints.append(constraints)
        goal.planning_options.plan_only = not self.args.execute
        goal.planning_options.replan = False
        goal.planning_options.look_around = False
        return goal

    def move_to(self, target: np.ndarray) -> bool:
        if not self.move_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error('/move_action is unavailable')
            return False
        self._clear_cancel()
        send_future = self.move_client.send_goal_async(
            self._make_goal(target))
        if not self._wait_future(send_future, 10.0):
            self.get_logger().error('MoveIt did not acknowledge the goal')
            return False
        handle = send_future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('MoveIt rejected the goal')
            return False
        self.active_goal = handle
        result_future = handle.get_result_async()
        if not self._wait_future(result_future, self.args.result_timeout_sec):
            self.get_logger().error('MoveIt result timed out; cancelling')
            handle.cancel_goal_async()
            self.active_goal = None
            return False
        self.active_goal = None
        response = result_future.result()
        if response is None:
            self.get_logger().error('MoveIt returned no result')
            return False
        code = int(response.result.error_code.val)
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f'MoveIt planning/execution failed, error_code={code}')
            return False
        if self.args.execute:
            if not self.wait_stationary(self.args.stationary_timeout_sec):
                self.get_logger().error('arm did not settle after motion')
                return False
            reached = self.current_joints()
            error = (float(np.max(np.abs(reached - target)))
                     if reached is not None else float('inf'))
            if error > self.args.reach_tolerance_rad:
                self.get_logger().error(
                    f'arm stopped {np.degrees(error):.1f} deg from the target; '
                    'is the trajectory bridge in dry-run mode?')
                return False
        return True

    def wait_stationary(self, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        stable_since = None
        previous = None
        while time.monotonic() < deadline:
            current = self.current_joints()
            if current is not None:
                step = (float(np.max(np.abs(current - previous)))
                        if previous is not None else float('inf'))
                if step < self.args.stationary_tolerance_rad:
                    if stable_since is None:
                        stable_since = time.monotonic()
                    if time.monotonic() - stable_since >= self.args.stable_hold_sec:
                        return True
                else:
                    stable_since = None
                previous = current
            time.sleep(0.05)
        return False

    def _lookup_pose(self, target: str, source: str, stamp_ns: int):
        candidates = [int(stamp_ns), int(stamp_ns - 20_000_000),
                      int(stamp_ns - 50_000_000), 0]
        for candidate in candidates:
            try:
                msg = self.tf_buffer.lookup_transform(
                    target, source, Time(nanoseconds=candidate))
            except Exception:
                continue
            return transform_from_msg(msg.transform)
        return None

    def predictive_model(self):
        if not self.args.predictive_extrinsic or not self.args.predictive_tool_board:
            return {}
        extrinsic_path = Path(self.args.predictive_extrinsic).expanduser()
        with extrinsic_path.open('r', encoding='utf-8') as stream:
            data = yaml.safe_load(stream)['extrinsic']
        T_base_camera_link = np.eye(4)
        T_base_camera_link[:3, :3] = Rotation.from_quat(
            data['quaternion_xyzw']).as_matrix()
        T_base_camera_link[:3, 3] = np.asarray(
            data['translation'], dtype=np.float64)
        sample = np.load(self.session_dir / 'sample_0000.npz')
        T_base_camera_optical = (
            T_base_camera_link @ sample['T_camera_link_optical'])
        tool_board = load_tool_board(
            self.args.predictive_tool_board, self.camera_cfg['tool_frame'])
        T_tool_board = np.eye(4)
        T_tool_board[:3, :3] = Rotation.from_quat(
            tool_board['quaternion_xyzw']).as_matrix()
        T_tool_board[:3, 3] = np.asarray(
            tool_board['translation'], dtype=np.float64)
        self.get_logger().warn(
            f'predictive seed filtering uses {extrinsic_path.name} and '
            f'{Path(self.args.predictive_tool_board).name} '
            f'(status={tool_board.get("status")})')
        return {
            'T_base_camera': T_base_camera_optical,
            'T_tool_board': T_tool_board,
            'camera_matrix': np.asarray(
                sample['camera_matrix'], dtype=np.float64),
            'image_size': sample['image_size'],
            'object_points': self.object_points,
            'pattern_size': self.pattern_size,
            'view_margin_px': self.args.predictive_margin_px,
            'min_gap_px_value': self.args.predictive_min_gap_px,
        }

    def _pose_from_transform(self, transform: np.ndarray) -> Pose:
        pose = Pose()
        pose.position.x = float(transform[0, 3])
        pose.position.y = float(transform[1, 3])
        pose.position.z = float(transform[2, 3])
        quaternion = Rotation.from_matrix(transform[:3, :3]).as_quat()
        pose.orientation.x = float(quaternion[0])
        pose.orientation.y = float(quaternion[1])
        pose.orientation.z = float(quaternion[2])
        pose.orientation.w = float(quaternion[3])
        return pose

    def _send_planning_scene(self, planning_scene: PlanningScene) -> bool:
        if not self.planning_scene_client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(
                f'service {self.args.apply_planning_scene_service} is '
                'unavailable')
        future = self.planning_scene_client.call_async(
            ApplyPlanningScene.Request(scene=planning_scene))
        if not self._wait_future(future, 5.0):
            raise RuntimeError('apply_planning_scene call timed out')
        response = future.result()
        return bool(response is not None and response.success)

    def _apply_planning_scene(self, attached, operation: bytes) -> None:
        planning_scene = PlanningScene()
        planning_scene.is_diff = True
        planning_scene.robot_state.is_diff = True
        attached.object.operation = operation
        planning_scene.robot_state.attached_collision_objects.append(attached)
        if not self._send_planning_scene(planning_scene):
            raise RuntimeError('MoveIt rejected the planning-scene update')

    def _clear_board_collision(self) -> None:
        # Remove attached and world forms separately. Removing a non-existent
        # object is reported as failure by MoveIt, which is harmless here.
        attached_scene = PlanningScene()
        attached_scene.is_diff = True
        attached_scene.robot_state.is_diff = True
        attached = AttachedCollisionObject()
        attached.link_name = self.camera_cfg['tool_frame']
        attached.object.header.frame_id = self.camera_cfg['tool_frame']
        attached.object.id = 'calibration_board'
        attached.object.operation = CollisionObject.REMOVE
        attached_scene.robot_state.attached_collision_objects.append(attached)
        self._send_planning_scene(attached_scene)

        world_scene = PlanningScene()
        world_scene.is_diff = True
        world = CollisionObject()
        world.header.frame_id = self.camera_cfg['base_frame']
        world.id = 'calibration_board'
        world.operation = CollisionObject.REMOVE
        world_scene.world.collision_objects.append(world)
        self._send_planning_scene(world_scene)

    def attach_board_collision(self) -> None:
        # A previous run may have been interrupted between attach and detach.
        self._clear_board_collision()
        path = Path(self.args.board_collision_yaml).expanduser()
        tool_board = load_tool_board(path, self.camera_cfg['tool_frame'])
        collision = board_collision_box(
            tool_board, self.board_cfg,
            padding_m=self.args.board_box_padding_m)
        self.get_logger().warn(
            f'attached board collision box {np.round(collision.size_xyz, 3).tolist()} m; '
            f'tool-board status={collision.status}, '
            f'rms={collision.board_translation_rms_m * 1000:.2f} mm / '
            f'{collision.board_rotation_rms_deg:.3f} deg')
        attached = AttachedCollisionObject()
        attached.link_name = self.camera_cfg['tool_frame']
        attached.object.header.frame_id = self.camera_cfg['tool_frame']
        attached.object.id = 'calibration_board'
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [
            float(collision.size_xyz[0]),
            float(collision.size_xyz[1]),
            float(collision.size_xyz[2]),
        ]
        attached.object.primitives.append(primitive)
        attached.object.primitive_poses.append(
            self._pose_from_transform(collision.T_tool_box_center))
        attached.touch_links = [
            self.camera_cfg['tool_frame'],
            f'{self.side}_tcp_link',
            f'{self.side}_link7',
        ]
        self._apply_planning_scene(attached, CollisionObject.ADD)
        self.board_attached = True

    def detach_board_collision(self) -> None:
        if not self.board_attached:
            return
        # Detaching alone moves the object into the world. Remove both forms;
        # the world REMOVE message must include its frame id.
        self._clear_board_collision()
        self.board_attached = False

    def _stamp_ns(self, msg) -> int:
        return int(msg.header.stamp.sec) * 1_000_000_000 + int(
            msg.header.stamp.nanosec)

    def _wait_new_image(self, previous_stamp_ns: int | None,
                        timeout_sec: float):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            with self.lock:
                image = self.latest_image
                image_time = self.latest_image_time
            if image is not None and time.monotonic() - image_time < 1.0:
                stamp_ns = self._stamp_ns(image)
                if previous_stamp_ns is None or stamp_ns != previous_stamp_ns:
                    return image
            time.sleep(0.02)
        return None

    def capture(self, *, require_new_image: bool = False,
                previous_stamp_ns: int | None = None):
        image_msg = self._wait_new_image(
            previous_stamp_ns if require_new_image else None,
            self.args.image_timeout_sec) if require_new_image else None
        with self.lock:
            if image_msg is None:
                image_msg = self.latest_image
            info = self.latest_info
        if image_msg is None or info is None:
            return False, 'image or CameraInfo unavailable'
        try:
            image = self.bridge.imgmsg_to_cv2(
                image_msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001
            return False, f'image conversion failed: {exc}'
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        camera_matrix = np.asarray(info.k, dtype=np.float64).reshape(3, 3)
        distortion = np.asarray(info.d, dtype=np.float64)
        try:
            detection = detect_chessboard(
                gray, self.pattern_size, self.object_points,
                camera_matrix, distortion,
                min_corner_gap_px=self.args.min_corner_gap_px,
                max_reprojection_rms_px=self.args.max_reprojection_rms_px)
        except DetectionError as exc:
            return False, f'board rejected: {exc}'

        stamp_ns = self._stamp_ns(image_msg)
        base_tool = self._lookup_pose(
            self.camera_cfg['base_frame'], self.camera_cfg['tool_frame'],
            stamp_ns)
        if base_tool is None:
            return False, 'world -> tool TF unavailable at image stamp'
        link_optical = self._lookup_pose(
            self.camera_cfg['camera_link_frame'],
            self.camera_cfg['optical_frame'], 0)
        if link_optical is None:
            return False, 'camera link -> optical TF unavailable'

        existing = [
            np.load(self.session_dir / item['file'])['T_base_tool']
            for item in self.saved
        ]
        duplicate = nearest_pose(
            base_tool, existing,
            min_rotation_deg=self.args.min_pose_rotation_deg,
            min_translation_mm=self.args.min_pose_translation_mm)
        if duplicate is not None:
            return False, (
                'pose too similar to sample '
                f'{duplicate[0] + 1} ({duplicate[2] * 1000:.1f} mm / '
                f'{duplicate[3]:.1f} deg)')

        index = len(self.saved)
        image_name = f'sample_{index:04d}.png'
        detected_name = f'sample_{index:04d}_detected.png'
        if self.args.save_images:
            cv2.imwrite(str(self.session_dir / image_name), image)
            overlay = image.copy()
            points = detection.image_points.reshape(
                -1, 1, 2).astype(np.float32)
            cv2.drawChessboardCorners(
                overlay, self.pattern_size, points, True)
            cv2.imwrite(str(self.session_dir / detected_name), overlay)
        sample_path = save_sample(
            self.session_dir, index,
            camera_matrix=camera_matrix,
            distortion=distortion,
            image_size=np.array(
                [image_msg.width, image_msg.height], dtype=np.int32),
            object_points=detection.object_points,
            image_points=detection.image_points,
            T_cam_board=detection.T_cam_board,
            T_base_tool=base_tool,
            T_camera_link_optical=link_optical,
            reprojection_rms_px=detection.reprojection_rms_px,
            stamp_sec=int(image_msg.header.stamp.sec),
            stamp_nanosec=int(image_msg.header.stamp.nanosec),
        )
        centre = detection.image_points.mean(axis=0)
        self.saved.append({
            'file': sample_path.name,
            'image': image_name if self.args.save_images else None,
            'detected_image': detected_name if self.args.save_images else None,
            'reprojection_rms_px': detection.reprojection_rms_px,
            'min_corner_gap_px': detection.min_corner_gap_px,
            'centre_px': [float(value) for value in centre],
        })
        return True, (
            f'captured {len(self.saved)}/{self.args.samples}: '
            f'{sample_path.name}, reprojection='
            f'{detection.reprojection_rms_px:.3f} px, gap='
            f'{detection.min_corner_gap_px:.1f} px, '
            f'centre=({centre[0]:.1f}, {centre[1]:.1f})')

    def run(self) -> int:
        self.wait_ready(self.args.startup_timeout_sec)
        if not self.wait_stationary(self.args.stationary_timeout_sec):
            raise RuntimeError('arm is not stationary at startup')
        self.seed_joints = self.current_joints()
        with self.lock:
            seed_stamp = (self._stamp_ns(self.latest_image)
                          if self.latest_image is not None else None)
        ok, message = self.capture(require_new_image=True,
                                   previous_stamp_ns=seed_stamp)
        self.get_logger().info(message)
        if not ok:
            raise RuntimeError(f'seed pose rejected: {message}')

        try:
            if self.args.board_collision_yaml:
                self.attach_board_collision()
            predictive = self.predictive_model()
            candidates = generate_joint_poses(
                chain=self.chain,
                q_seed=self.seed_joints,
                count=self.args.samples * self.args.candidate_factor,
                seed=self.args.seed,
                max_step_deg=self.args.max_joint_step_deg,
                limit_margin_deg=self.args.limit_margin_deg,
                max_tool_height_drop_m=self.args.max_tool_height_drop_m,
                max_tool_translation_m=self.args.max_tool_translation_m,
                **predictive)
            self.get_logger().info(
                f'planned {len(candidates)} candidate poses around the seed; '
                f'execute={self.args.execute}, '
                f'board_collision={self.board_attached}')
            planned = 0
            for index, candidate in enumerate(candidates):
                if len(self.saved) >= self.args.samples:
                    break
                if not self.move_to(candidate.joints):
                    self.get_logger().warn(
                        f'pose {index + 1}/{len(candidates)} rejected by MoveIt')
                    continue
                if not self.args.execute:
                    planned += 1
                    self.get_logger().info(
                        f'pose {index + 1}/{len(candidates)} plan OK; dry-run '
                        f'joint delta={np.round(np.degrees(candidate.joints - self.seed_joints), 1).tolist()}')
                    continue
                ok, message = self.capture(require_new_image=True)
                if ok:
                    self.get_logger().info(message)
                else:
                    self.get_logger().warn(
                        f'pose {index + 1}/{len(candidates)}: {message}')
            self._finish()
            if self.args.execute and self.seed_joints is not None:
                self.get_logger().info('returning to the seed pose')
                self.move_to(self.seed_joints)
        finally:
            self.detach_board_collision()
        if not self.args.execute:
            return 0 if planned > 0 else 1
        return 0 if len(self.saved) >= self.args.samples else 1

    def _finish(self) -> None:
        write_metadata(
            self.session_dir,
            camera=self.args.camera,
            camera_cfg=self.camera_cfg,
            board_cfg=self.board_cfg,
            samples=self.saved,
            capture_mode='eye_to_hand_auto')
        self.get_logger().info(
            f'{len(self.saved)} samples in {self.session_dir}')


def _parse_xacro_args(values) -> dict:
    result = {}
    for value in values:
        if ':=' not in value:
            raise SystemExit(f'--xacro-args expects key:=value, got {value!r}')
        key, raw = value.split(':=', 1)
        result[key.strip()] = raw.strip()
    return result


def parse_args():
    parser = argparse.ArgumentParser(
        description='Autonomously move a grasped chessboard and capture '
                    'fixed head-camera calibration samples.')
    parser.add_argument('--camera', default='scene')
    parser.add_argument('--side', choices=('left', 'right'), default='right')
    parser.add_argument('--samples', type=int, default=20)
    parser.add_argument('--execute', action='store_true',
                        help='Actually execute MoveIt motions; without this '
                             'the script only asks MoveIt to plan')
    parser.add_argument('--output-dir', default='')
    parser.add_argument('--moveit-action', default='/move_action')
    parser.add_argument(
        '--clear-cancel-service',
        default='/dual_nero_trajectory_bridge/clear_cancel')
    parser.add_argument(
        '--apply-planning-scene-service',
        default='/apply_planning_scene')
    parser.add_argument(
        '--board-collision-yaml', default='',
        help='Optional scene_tool_board.yaml used to attach the board box '
             'to the MoveIt planning scene')
    parser.add_argument(
        '--board-box-padding-m', type=float, default=0.01,
        help='Safety padding around the measured board collision box')
    parser.add_argument('--xacro-args', nargs='+', default=[])
    parser.add_argument('--joint-state-topics', nargs='+', default=[
        '/joint_states', '/left/feedback/joint_states',
        '/right/feedback/joint_states'])
    parser.add_argument('--planning-time-sec', type=float, default=5.0)
    parser.add_argument('--planning-attempts', type=int, default=3)
    parser.add_argument('--velocity-scaling', type=float, default=0.15)
    parser.add_argument('--acceleration-scaling', type=float, default=0.15)
    parser.add_argument('--goal-tolerance-rad', type=float, default=0.01)
    parser.add_argument('--result-timeout-sec', type=float, default=30.0)
    parser.add_argument('--startup-timeout-sec', type=float, default=20.0)
    parser.add_argument('--stationary-timeout-sec', type=float, default=10.0)
    parser.add_argument('--stable-hold-sec', type=float, default=0.5)
    parser.add_argument('--stationary-tolerance-rad', type=float, default=5e-4)
    parser.add_argument('--reach-tolerance-rad', type=float, default=0.05)
    parser.add_argument('--image-timeout-sec', type=float, default=5.0)
    parser.add_argument('--max-reprojection-rms-px', type=float, default=1.0)
    parser.add_argument('--min-corner-gap-px', type=float, default=8.0)
    parser.add_argument('--min-pose-rotation-deg', type=float, default=3.0)
    parser.add_argument('--min-pose-translation-mm', type=float, default=10.0)
    parser.add_argument('--max-joint-step-deg', type=float, default=12.0)
    parser.add_argument('--limit-margin-deg', type=float, default=4.0)
    parser.add_argument(
        '--predictive-extrinsic', default='',
        help='Coarse scene extrinsic YAML used to reject out-of-view poses')
    parser.add_argument(
        '--predictive-tool-board', default='',
        help='Coarse scene_tool_board.yaml used to predict board projection')
    parser.add_argument('--predictive-margin-px', type=float, default=15.0)
    parser.add_argument('--predictive-min-gap-px', type=float, default=7.5)
    parser.add_argument(
        '--max-tool-height-drop-m', type=float, default=0.03,
        help='Reject candidates whose tool0 drops more than this below the seed')
    parser.add_argument(
        '--max-tool-translation-m', type=float, default=0.18,
        help='Maximum tool0 displacement from the seed pose')
    parser.add_argument('--candidate-factor', type=int, default=3)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--save-images', dest='save_images',
                        action='store_true', default=True)
    parser.add_argument('--no-save-images', dest='save_images',
                        action='store_false')
    args = parser.parse_args()
    args.xacro_args = _parse_xacro_args(args.xacro_args)
    return args


def main() -> int:
    args = parse_args()
    rclpy.init(args=[])
    node = EyeToHandCapture(args)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        return node.run()
    except KeyboardInterrupt:
        if node.active_goal is not None:
            node.active_goal.cancel_goal_async()
        node.get_logger().warn('interrupted; active motion cancelled')
        return 130
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
