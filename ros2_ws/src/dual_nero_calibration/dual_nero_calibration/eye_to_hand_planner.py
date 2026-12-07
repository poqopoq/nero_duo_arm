"""Joint-space pose generation for a held calibration board."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .frame_selection import select_diverse_indices
from .pose_planner import min_gap_px, project


@dataclass(frozen=True)
class JointPoseCandidate:
    joints: np.ndarray
    T_base_tool: np.ndarray
    view_score: float = 0.0


def generate_joint_poses(
        *,
        chain,
        q_seed,
        count: int,
        seed: int = 0,
        max_step_deg: float = 12.0,
        limit_margin_deg: float = 4.0,
        max_tool_height_drop_m: float = 0.03,
        max_tool_translation_m: float = 0.18,
        attempts: int = 3000,
        T_base_camera: np.ndarray | None = None,
        T_tool_board: np.ndarray | None = None,
        camera_matrix: np.ndarray | None = None,
        image_size=None,
        object_points: np.ndarray | None = None,
        pattern_size=None,
        view_margin_px: float = 15.0,
        min_gap_px_value: float = 7.5,
        min_range_m: float = 0.65,
        max_range_m: float = 1.5,
) -> list[JointPoseCandidate]:
    """Generate diverse poses in a bounded joint-space ball around the seed.

    Poses stay close enough that a board held in the gripper remains in a
    wide-angle head-camera view. The returned list is greedily ordered to
    minimise consecutive joint travel.
    """
    q_seed = np.asarray(q_seed, dtype=np.float64).reshape(-1)
    lower, upper = chain.limits()
    if q_seed.shape != lower.shape:
        raise ValueError('seed joint count does not match the robot chain')
    rng = np.random.default_rng(seed)
    max_step = np.radians(max_step_deg)
    margin = np.radians(limit_margin_deg)
    predictive = all(value is not None for value in (
        T_base_camera, T_tool_board, camera_matrix, image_size,
        object_points, pattern_size))
    seed_pose = chain.forward(q_seed)
    seed_translation = seed_pose[:3, 3]
    candidates: list[JointPoseCandidate] = []
    seen: set[tuple[int, ...]] = set()
    for _ in range(int(attempts)):
        delta = rng.uniform(-1.0, 1.0, size=q_seed.size)
        delta *= max_step
        target = q_seed + delta
        if np.any(target < lower + margin) or np.any(target > upper - margin):
            continue
        key = tuple(np.round(target, 5).tolist())
        if key in seen:
            continue
        pose = chain.forward(target)
        if pose[2, 3] < seed_translation[2] - max_tool_height_drop_m:
            continue
        if (np.linalg.norm(pose[:3, 3] - seed_translation)
                > max_tool_translation_m):
            continue
        view_score = 0.0
        if predictive:
            board = pose @ T_tool_board
            points = (object_points @ board[:3, :3].T + board[:3, 3])
            pixels = project(points, T_base_camera, camera_matrix)
            depth = pixels[:, 2]
            if depth.min() < min_range_m or depth.max() > max_range_m:
                continue
            width, height = float(image_size[0]), float(image_size[1])
            u = pixels[:, 0]
            v = pixels[:, 1]
            if (u.min() < view_margin_px or u.max() > width - view_margin_px
                    or v.min() < view_margin_px
                    or v.max() > height - view_margin_px):
                continue
            gap = min_gap_px(pixels, pattern_size)
            if gap < min_gap_px_value:
                continue
            centre = pixels[:, :2].mean(axis=0)
            view_score = float(np.linalg.norm(
                centre - np.array([width / 2.0, height / 2.0])))
        seen.add(key)
        candidates.append(JointPoseCandidate(
            joints=target,
            T_base_tool=pose,
            view_score=view_score))
        if len(candidates) >= max(count * 20, 200):
            break
    if not candidates:
        return []

    rotations = np.asarray([item.T_base_tool[:3, :3]
                            for item in candidates])
    translations = np.asarray([item.T_base_tool[:3, 3]
                               for item in candidates])
    qualities = np.asarray([item.view_score for item in candidates],
                          dtype=np.float64)
    selected = select_diverse_indices(
        rotations, translations, qualities,
        count=min(count, len(candidates)))
    ordered = [candidates[index] for index in selected]
    ordered.sort(key=lambda item: float(
        np.linalg.norm(item.joints - q_seed)))
    return ordered
