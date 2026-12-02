"""LeRobot teleoperator that mirrors passive NERO freedrive feedback."""

from __future__ import annotations

import math

from lerobot.teleoperators import Teleoperator
from lerobot.utils.decorators import check_if_not_connected

from .bimanual import state_names
from .bridge_client import BridgeClient, BridgeError
from .config_drag_teach import DragTeachConfig


class DragTeach(Teleoperator):
    """Expose the current NERO joint state as a teleoperation action.

    Unlike a leader-arm teleoperator, this class has no independent hardware.
    It snapshots the ``joint16`` observation served by the bimanual ROS bridge
    while the physical arm is in NERO freedrive. The standard LeRobot record
    loop can therefore write a dataset directly without commanding the arm.
    """

    config_class = DragTeachConfig
    name = 'nero_drag_teach'

    def __init__(self, config: DragTeachConfig) -> None:
        super().__init__(config)
        self.config = config
        self._names = state_names(config.action_schema)
        self._client = BridgeClient(config.bridge_socket, config.request_timeout_s)
        self._connected = False

    @property
    def action_features(self) -> dict:
        return {name: float for name in self._names}

    @property
    def feedback_features(self) -> dict:
        return {}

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
            self._client.close()
            raise ConnectionError(str(exc)) from exc
        if not status.get('bimanual'):
            self._client.close()
            raise ConnectionError('bridge is not a bimanual NERO bridge')
        if status.get('schema') != self.config.action_schema:
            self._client.close()
            raise ConnectionError(
                f'bridge schema is {status.get("schema")!r}, '
                f'expected {self.config.action_schema!r}')
        if self.config.require_dry_run and not status.get('dry_run'):
            self._client.close()
            raise ConnectionError(
                'drag teaching requires bridge execution_mode=dry_run so '
                'record-loop actions cannot move the real robot')
        if status.get('state_ready') is False:
            self._client.close()
            detail = status.get('state_error') or 'unknown state error'
            raise ConnectionError(
                'bridge has no fresh joint/gripper state: '
                f'{detail}. Verify drivers, feedback topics, and gripper '
                'width topics before recording')
        self._connected = True

    @check_if_not_connected
    def get_action(self) -> dict[str, float]:
        try:
            header, _ = self._client.get_observation()
        except BridgeError as exc:
            raise RuntimeError(f'failed to read NERO drag-teach state: {exc}') from exc
        state = header.get('state')
        if not isinstance(state, list) or len(state) != len(self._names):
            raise RuntimeError(
                'bridge returned an invalid joint16 state: '
                f'expected {len(self._names)} values, got {state!r}')
        values = [float(value) for value in state]
        if not all(math.isfinite(value) for value in values):
            raise RuntimeError('bridge returned a non-finite joint16 state')
        return {name: value for name, value in zip(self._names, values, strict=True)}

    def send_feedback(self, feedback: dict) -> None:
        return None

    def disconnect(self) -> None:
        self._client.close()
        self._connected = False
