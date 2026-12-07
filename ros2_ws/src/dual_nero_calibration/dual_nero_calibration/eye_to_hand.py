"""Solve a fixed camera with a calibration board held by the robot."""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .common import average_transforms, invert_transform, transform_residual


@dataclass(frozen=True)
class EyeToHandResult:
    """Fixed-camera eye-to-hand solution.

    ``T_base_camera_optical`` maps camera optical-frame points into the robot
    base frame. ``T_tool_board`` maps board points into the tool frame and is
    reported as a consistency check for the rigidly grasped board.
    """

    T_base_camera_optical: np.ndarray
    T_tool_board: np.ndarray
    T_base_board: np.ndarray
    translation_rms_m: float
    rotation_rms_deg: float
    tool_board_translation_rms_m: float
    tool_board_rotation_rms_deg: float
    residuals_mm_deg: np.ndarray
    method: str


def _pose_from_rt(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    transform = np.eye(4)
    transform[:3, :3] = np.asarray(rotation, dtype=np.float64)
    transform[:3, 3] = np.asarray(translation, dtype=np.float64).reshape(3)
    return transform


def _sample_residual(predicted: np.ndarray,
                     observed: np.ndarray) -> tuple[float, float]:
    delta = invert_transform(predicted) @ observed
    translation_mm = float(np.linalg.norm(delta[:3, 3])) * 1000.0
    rotation_deg = float(np.degrees(np.linalg.norm(
        Rotation.from_matrix(delta[:3, :3]).as_rotvec())))
    return translation_mm, rotation_deg


def solve_eye_to_hand(samples, method: str = 'PARK') -> EyeToHandResult:
    """Solve ``T_base_camera`` for a fixed camera observing a held board.

    For each sample, ``T_base_tool`` is the robot FK and ``T_cam_board`` is the
    board pose from PnP. OpenCV's eye-to-hand formulation expects the inverse
    tool pose (base -> tool becomes tool -> base) together with target -> camera.
    """
    if len(samples) < 3:
        raise RuntimeError('eye-to-hand calibration needs at least 3 samples')

    base_tools = [np.asarray(s['T_base_tool'], dtype=np.float64)
                  for s in samples]
    cam_boards = [np.asarray(s['T_cam_board'], dtype=np.float64)
                  for s in samples]
    tool_bases = [invert_transform(transform) for transform in base_tools]
    method_id = getattr(cv2, f'CALIB_HAND_EYE_{method}')
    rotation, translation = cv2.calibrateHandEye(
        [transform[:3, :3] for transform in tool_bases],
        [transform[:3, 3] for transform in tool_bases],
        [transform[:3, :3] for transform in cam_boards],
        [transform[:3, 3] for transform in cam_boards],
        method=method_id,
    )
    T_base_camera = _pose_from_rt(rotation, translation)

    # The board is rigidly held: recover one tool -> board transform from all
    # poses. Averaging the independent estimates exposes a slipping board.
    tool_boards = [
        invert_transform(base_tool) @ T_base_camera @ cam_board
        for base_tool, cam_board in zip(base_tools, cam_boards)
    ]
    T_tool_board = average_transforms(tool_boards)
    tool_board_translation_rms, tool_board_rotation_rms = transform_residual(
        tool_boards, T_tool_board)

    base_boards = [T_base_camera @ cam_board for cam_board in cam_boards]
    T_base_board = average_transforms(base_boards)
    residuals = []
    for base_tool, cam_board in zip(base_tools, cam_boards):
        predicted = invert_transform(T_base_camera) @ base_tool @ T_tool_board
        residuals.append(_sample_residual(predicted, cam_board))
    residuals_array = np.asarray(residuals, dtype=np.float64)
    translation_rms = float(np.sqrt(
        np.mean(np.square(residuals_array[:, 0])))) / 1000.0
    rotation_rms = float(np.sqrt(
        np.mean(np.square(residuals_array[:, 1]))))
    return EyeToHandResult(
        T_base_camera_optical=T_base_camera,
        T_tool_board=T_tool_board,
        T_base_board=T_base_board,
        translation_rms_m=translation_rms,
        rotation_rms_deg=rotation_rms,
        tool_board_translation_rms_m=tool_board_translation_rms,
        tool_board_rotation_rms_deg=tool_board_rotation_rms,
        residuals_mm_deg=residuals_array,
        method=method,
    )
