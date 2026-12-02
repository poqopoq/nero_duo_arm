"""LeRobot Robot implementation backed by the bimanual NERO ROS bridge."""
from __future__ import annotations

import logging
import math
from pathlib import Path

import cv2
import numpy as np
import yaml
from lerobot.robots import Robot

from .bridge_client import BridgeClient, BridgeError
from .config_bimanual import NeroBimanualConfig

logger = logging.getLogger(__name__)


def _pose_names(side: str, schema: str) -> tuple[str, ...]:
    rotation = (
        ('r1', 'r2', 'r3', 'r4', 'r5', 'r6')
        if schema == 'rot6d20'
        else ('rx', 'ry', 'rz')
    )
    return tuple([
        *(f'{side}_tcp.{axis}.pos' for axis in ('x', 'y', 'z')),
        *(f'{side}_tcp.{axis}.pos' for axis in rotation),
        f'{side}_gripper.pos',
    ])


def state_names(schema: str) -> tuple[str, ...]:
    """Return the action ordering for the selected bridge schema."""
    if schema == 'joint16':
        return (
            *(f'right_nero_joint_{index}' for index in range(1, 8)),
            *(f'left_nero_joint_{index}' for index in range(1, 8)),
            'right_gripper_width',
            'left_gripper_width',
        )
    return (*_pose_names('left', schema), *_pose_names('right', schema))


def load_reset_position(path: str, names: tuple[str, ...]) -> dict[str, float] | None:
    """Load and validate a checkpoint-native reset position from YAML."""
    configured = str(path or '').strip()
    if not configured:
        return None
    source = Path(configured).expanduser()
    try:
        document = yaml.safe_load(source.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f'failed to load reset position {source}: {exc}') from exc
    positions = document.get('positions') if isinstance(document, dict) else None
    if not isinstance(positions, dict):
        raise ValueError(f'{source} must contain a positions mapping')
    expected = set(names)
    actual = set(positions)
    missing = sorted(expected - actual)
    unexpected = sorted(actual - expected)
    if missing or unexpected:
        details = []
        if missing:
            details.append(f'missing: {", ".join(missing)}')
        if unexpected:
            details.append(f'unexpected: {", ".join(unexpected)}')
        raise ValueError(f'{source} does not match the {len(names)}-D action schema: ' + '; '.join(details))
    try:
        reset = {name: float(positions[name]) for name in names}
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{source} contains a non-numeric reset position') from exc
    if not all(math.isfinite(value) for value in reset.values()):
        raise ValueError(f'{source} contains a non-finite reset position')
    return reset


class NeroBimanual(Robot):
    """A bimanual absolute end-effector robot using two NERO arms.

    The plugin talks to ``dual_nero_bimanual_vla_bridge`` over a local Unix
    socket and never imports ``rclpy``.  End-effector action feature names end
    in ``.pos`` so the stock LeRobot 0.6 ``lerobot-rollout`` pipeline routes
    every dimension into the policy action tensor.  The optional ``joint16``
    schema instead uses the checkpoint's native joint/gripper names.
    """

    config_class = NeroBimanualConfig
    name = 'nero_bimanual_ros'
    supports_position_hold = True

    def __init__(self, config: NeroBimanualConfig) -> None:
        super().__init__(config)
        self.config = config
        self.robot_type = config.policy_robot_type
        self._client = BridgeClient(config.bridge_socket, config.request_timeout_s)
        self._connected = False
        self._names = state_names(config.action_schema)
        self._reset_position = load_reset_position(config.home_position_file, self._names)
        self._camera_sizes = {
            config.scene_camera_key: (
                config.scene_image_height, config.scene_image_width),
            config.left_wrist_camera_key: (
                config.left_wrist_image_height, config.left_wrist_image_width),
            config.right_wrist_camera_key: (
                config.right_wrist_image_height, config.right_wrist_image_width),
        }
        self._zero_camera_keys = {
            key.strip() for key in config.zero_camera_keys.split(',') if key.strip()
        }

    @property
    def cameras(self) -> dict[str, tuple[int, int, int]]:
        """Camera metadata used by LeRobot's record image-writer setup."""
        return {key: (*shape, 3) for key, shape in self._camera_sizes.items()}

    @property
    def observation_features(self) -> dict:
        features: dict = {name: float for name in self._names}
        for key, shape in self._camera_sizes.items():
            features[key] = (*shape, 3)
        return features

    @property
    def action_features(self) -> dict:
        return {name: float for name in self._names}

    @property
    def position_hold_action_keys(self) -> tuple[str, ...]:
        """Action fields retained by rollout's local position hold.

        The joint16 schema uses the checkpoint's native names rather than the
        legacy ``.pos`` convention, so it must declare the complete contract.
        """
        return self._names

    @property
    def rollout_reset_position(self) -> dict[str, float] | None:
        """Configured native reset/home target used by the rollout /reset command."""
        return None if self._reset_position is None else dict(self._reset_position)

    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def is_calibrated(self) -> bool:
        return True

    def configure(self) -> None:
        return None

    def calibrate(self) -> None:
        return None

    def connect(self, calibrate: bool = True) -> None:
        if self._connected:
            return
        try:
            status = self._client.ping()
        except BridgeError as exc:
            raise ConnectionError(str(exc)) from exc
        if not status.get('bimanual'):
            self._client.close()
            raise ConnectionError('bridge is not a bimanual NERO bridge')
        if status.get('schema') != self.config.action_schema:
            self._client.close()
            raise ConnectionError(
                f'bridge schema is {status.get("schema")!r}, '
                f'expected {self.config.action_schema!r}')
        bridge_keys = set(status.get('camera_keys') or [])
        expected_keys = set(self._camera_sizes)
        if bridge_keys != expected_keys:
            self._client.close()
            raise ConnectionError(
                f'bridge camera keys are {sorted(bridge_keys)}, '
                f'expected {sorted(expected_keys)}')
        if calibrate:
            self.calibrate()
        self._connected = True
        logger.info(
            'Connected to bimanual NERO bridge at %s (%s)',
            self.config.bridge_socket,
            self.config.action_schema,
        )

    def _require_connected(self) -> None:
        if not self._connected:
            raise RuntimeError('NeroBimanual robot is not connected')

    def _decode_image(self, payload: bytes, size: tuple[int, int]) -> np.ndarray:
        image = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise RuntimeError('bridge returned an image that could not be decoded')
        image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        if image.shape[:2] != size:
            image = cv2.resize(
                image, (size[1], size[0]), interpolation=cv2.INTER_AREA)
        return np.ascontiguousarray(image.astype(np.uint8, copy=False))

    def get_observation(self) -> dict:
        self._require_connected()
        try:
            header, payload = self._client.get_observation()
        except BridgeError as exc:
            raise RuntimeError(
                f'failed to read bimanual NERO observation: {exc}') from exc
        state = header.get('state')
        if not isinstance(state, list) or len(state) != len(self._names):
            raise RuntimeError(f'bridge returned invalid state: {state!r}')
        observation = {
            name: float(value) for name, value in zip(self._names, state)
        }
        image_metadata = header.get('images')
        if not isinstance(image_metadata, list):
            raise RuntimeError('bridge observation has no image metadata')
        decoded: dict[str, np.ndarray] = {}
        for item in image_metadata:
            key = item.get('key')
            if key not in self._camera_sizes:
                raise RuntimeError(f'bridge returned unexpected image key: {key!r}')
            offset = int(item.get('offset', -1))
            size = int(item.get('size', -1))
            if offset < 0 or size < 0 or offset + size > len(payload):
                raise RuntimeError(f'invalid image payload range for {key!r}')
            decoded[key] = self._decode_image(
                payload[offset:offset + size], self._camera_sizes[key])
        missing = set(self._camera_sizes) - set(decoded)
        if missing:
            raise RuntimeError(f'bridge observation is missing images: {sorted(missing)}')
        for key in self._zero_camera_keys:
            decoded[key] = np.zeros_like(decoded[key], dtype=np.uint8)
        observation.update(decoded)
        return observation

    def send_action(self, action: dict) -> dict:
        self._require_connected()
        missing = [name for name in self._names if name not in action]
        if missing:
            raise ValueError(f'action is missing fields: {missing}')
        values = [float(action[name]) for name in self._names]
        if not all(np.isfinite(value) for value in values):
            raise ValueError('action contains a non-finite value')
        try:
            header = self._client.send_action(values)
        except BridgeError as exc:
            raise RuntimeError(f'failed to send bimanual NERO action: {exc}') from exc
        if header.get('accepted') is False:
            error = header.get('error', 'unknown error')
            logger.error('Bimanual NERO bridge rejected action: %s', error)
            raise RuntimeError(f'bimanual NERO bridge rejected action: {error}')
        applied = header.get('action')
        if not isinstance(applied, list) or len(applied) != len(self._names):
            raise RuntimeError(
                f'bridge returned invalid applied action: {applied!r}')
        return {name: float(value) for name, value in zip(self._names, applied)}

    def disconnect(self) -> None:
        if not self._connected:
            self._client.close()
            return
        if self.config.stop_on_disconnect:
            try:
                self._client.stop()
            except BridgeError as exc:
                logger.warning(
                    'Failed to stop bimanual NERO bridge during disconnect: %s', exc)
        self._client.close()
        self._connected = False
        logger.info('Disconnected from bimanual NERO bridge')
