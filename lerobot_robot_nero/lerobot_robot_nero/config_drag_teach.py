"""Configuration for passive NERO drag-teaching data capture."""

from __future__ import annotations

from dataclasses import dataclass

from lerobot.teleoperators import TeleoperatorConfig


@TeleoperatorConfig.register_subclass('nero_drag_teach')
@dataclass
class DragTeachConfig(TeleoperatorConfig):
    """Read the current NERO joint state as the teleoperation action.

    The bridge must be running ``action_schema=joint16`` in ``dry_run`` mode.
    During recording the arm is moved by the human through NERO freedrive; the
    teleoperator only snapshots the resulting joint and gripper feedback.
    """

    bridge_socket: str = '/tmp/nero_bimanual_vla_bridge.sock'
    action_schema: str = 'joint16'
    request_timeout_s: float = 2.0
    require_dry_run: bool = True

    def __post_init__(self) -> None:
        if self.action_schema != 'joint16':
            raise ValueError(
                "nero_drag_teach requires action_schema='joint16'; "
                f'got {self.action_schema!r}')
        if not self.bridge_socket:
            raise ValueError('bridge_socket must not be empty')
        if self.request_timeout_s <= 0:
            raise ValueError('request_timeout_s must be positive')
