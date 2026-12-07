"""Build an attached collision box for a board held by the robot tool."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class BoardCollisionBox:
    """Board box dimensions and its centre pose in the tool frame."""

    size_xyz: np.ndarray
    T_tool_box_center: np.ndarray
    board_translation_rms_m: float
    board_rotation_rms_deg: float
    status: str


def load_tool_board(path: str | Path, expected_tool_frame: str) -> dict:
    with open(path, 'r', encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict) or 'tool_board' not in data:
        raise ValueError(f'{path} does not contain a tool_board section')
    result = data['tool_board']
    tool_frame = str(result.get('tool_frame', ''))
    if tool_frame != expected_tool_frame:
        raise ValueError(
            f'{path} was solved for tool frame {tool_frame!r}, expected '
            f'{expected_tool_frame!r}')
    return result


def board_collision_box(
        tool_board: dict,
        board_cfg: dict,
        *,
        padding_m: float = 0.01,
        thickness_m: float = 0.012,
) -> BoardCollisionBox:
    """Place a padded board box at the centre of the printed chessboard."""
    square = float(board_cfg['square_length_m'])
    pattern_cols = int(board_cfg['pattern_cols'])
    pattern_rows = int(board_cfg['pattern_rows'])
    translation = np.asarray(tool_board['translation'], dtype=np.float64)
    quaternion = np.asarray(tool_board['quaternion_xyzw'], dtype=np.float64)
    if translation.shape != (3,) or quaternion.shape != (4,):
        raise ValueError('tool_board translation/quaternion have wrong shape')

    T_tool_board = np.eye(4)
    T_tool_board[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    T_tool_board[:3, 3] = translation

    # OpenCV board origin is the first inner corner. The board has one more
    # square per side than the inner-corner span.
    centre_board = np.array([
        (pattern_cols - 1) * square / 2.0,
        (pattern_rows - 1) * square / 2.0,
        0.0,
    ])
    T_tool_box_center = T_tool_board.copy()
    T_tool_box_center[:3, 3] += T_tool_board[:3, :3] @ centre_board
    size = np.array([
        (pattern_cols + 1) * square + 2.0 * padding_m,
        (pattern_rows + 1) * square + 2.0 * padding_m,
        thickness_m + 2.0 * padding_m,
    ])
    return BoardCollisionBox(
        size_xyz=size,
        T_tool_box_center=T_tool_box_center,
        board_translation_rms_m=float(
            tool_board.get('translation_rms_m', 0.0)),
        board_rotation_rms_deg=float(
            tool_board.get('rotation_rms_deg', 0.0)),
        status=str(tool_board.get('status', 'UNKNOWN')),
    )
