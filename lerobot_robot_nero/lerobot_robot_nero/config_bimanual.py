from __future__ import annotations

from dataclasses import dataclass

from lerobot.robots import RobotConfig


ACTION_SCHEMAS = ('rot6d20', 'axis_angle14', 'joint16')


@RobotConfig.register_subclass('nero_bimanual_ros')
@dataclass
class NeroBimanualConfig(RobotConfig):
    """Configuration for the bimanual NERO ROS bridge client.

    ``action_schema`` must match the checkpoint's training data:

    - ``rot6d20``: Xense UMI layout, two 10-D blocks with rotation-matrix
      first two columns.
    - ``axis_angle14``: two 7-D absolute axis-angle blocks.
    - ``joint16``: right 7 joints, left 7 joints, right gripper width in
      metres, left gripper width in metres.  This is the native RoboTwin NERO
      joint contract used by the ``pi05_place_apple_box_staged_joint16``
      checkpoint.

    The camera keys default to the Xense LeRobot dataset names.  Change them
    when the checkpoint uses different ``observation.images.*`` names.
    """

    bridge_socket: str = '/tmp/nero_bimanual_vla_bridge.sock'
    action_schema: str = 'rot6d20'
    policy_robot_type: str = 'bi_rdt_gripper'

    scene_camera_key: str = 'side'
    left_wrist_camera_key: str = 'left_wrist'
    right_wrist_camera_key: str = 'right_wrist'
    scene_image_width: int = 640
    scene_image_height: int = 480
    left_wrist_image_width: int = 640
    left_wrist_image_height: int = 480
    right_wrist_image_width: int = 640
    right_wrist_image_height: int = 480

    # Comma-separated camera keys to replace with a zero image before policy
    # inference. The SIMPLE bottle baseline trains with a masked left wrist.
    zero_camera_keys: str = ''

    request_timeout_s: float = 2.0
    stop_on_disconnect: bool = True
    # Optional YAML file containing the checkpoint's native reset/home pose.
    # When set, the rollout uses these action values for /reset instead of the
    # measured pose captured at connect time.
    home_position_file: str = ''

    def __post_init__(self) -> None:
        super().__post_init__()
        if self.action_schema not in ACTION_SCHEMAS:
            raise ValueError(
                f'action_schema must be one of {ACTION_SCHEMAS}, '
                f'got {self.action_schema!r}')
        camera_keys = (
            self.scene_camera_key,
            self.left_wrist_camera_key,
            self.right_wrist_camera_key,
        )
        if any(not key for key in camera_keys):
            raise ValueError('camera keys must not be empty')
        if len(set(camera_keys)) != len(camera_keys):
            raise ValueError('camera keys must be unique')
        zero_keys = {
            key.strip() for key in self.zero_camera_keys.split(',') if key.strip()
        }
        unknown = zero_keys - set(camera_keys)
        if unknown:
            raise ValueError(f'zero_camera_keys contains unknown cameras: {sorted(unknown)}')
        if min(
            self.scene_image_width,
            self.scene_image_height,
            self.left_wrist_image_width,
            self.left_wrist_image_height,
            self.right_wrist_image_width,
            self.right_wrist_image_height,
        ) <= 0:
            raise ValueError('camera image dimensions must be positive')
        if self.request_timeout_s <= 0:
            raise ValueError('request_timeout_s must be positive')
