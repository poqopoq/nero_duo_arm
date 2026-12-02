#!/usr/bin/env python3
"""Validate a LeRobot drag-teaching dataset without decoding videos."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow.dataset as pa_dataset


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            'Validate joint16 state/action alignment and metadata in a '
            'LeRobot v3 drag-teaching dataset.'))
    parser.add_argument('dataset_root', help='LeRobot dataset root')
    parser.add_argument(
        '--action-lag-p95',
        type=float,
        default=0.10,
        help='Maximum p95 |action[t] - state[t+1]| when --strict is used, '
             'in joint radians or metres. Default: 0.10',
    )
    parser.add_argument(
        '--action-lag-max',
        type=float,
        default=0.50,
        help='Maximum single-sample |action[t] - state[t+1]| when '
             '--strict is used. Default: 0.50',
    )
    parser.add_argument(
        '--strict',
        action='store_true',
        help='Fail when either the p95 or max action/state lag threshold is exceeded',
    )
    return parser


def _load_info(root: Path) -> dict[str, Any]:
    path = root / 'meta' / 'info.json'
    if not path.is_file():
        raise ValueError(f'missing LeRobot metadata: {path}')
    try:
        info = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f'cannot read {path}: {exc}') from exc
    if not isinstance(info, dict):
        raise ValueError(f'{path} must contain a JSON object')
    return info


def _vector_column(table: Any, name: str) -> np.ndarray:
    if name not in table.column_names:
        raise ValueError(f'data is missing column {name!r}')
    values = np.asarray(table[name].to_pylist(), dtype=np.float64)
    if values.ndim != 2:
        raise ValueError(f'{name} must be a fixed-width vector column')
    return values


def _summarize_error(error: np.ndarray) -> dict[str, float]:
    if error.size == 0:
        return {'median': 0.0, 'p95': 0.0, 'max': 0.0}
    magnitude = np.abs(error)
    return {
        'median': float(np.median(magnitude)),
        'p95': float(np.percentile(magnitude, 95)),
        'max': float(np.max(magnitude)),
    }


def validate_dataset(
    root: Path,
    *,
    action_lag_p95: float,
    action_lag_max: float,
    strict: bool,
) -> int:
    root = root.expanduser().resolve()
    info = _load_info(root)
    features = info.get('features')
    if not isinstance(features, dict):
        raise ValueError('meta/info.json has no features object')

    fps = float(info.get('fps', 0.0))
    if fps <= 0.0:
        raise ValueError(f'info.json has invalid fps: {info.get("fps")!r}')
    for key in ('observation.state', 'action'):
        feature = features.get(key)
        if not isinstance(feature, dict):
            raise ValueError(f'missing feature {key!r}')
        if list(feature.get('shape') or []) != [16]:
            raise ValueError(
                f'{key} shape is {feature.get("shape")}; expected [16]')
    camera_keys = sorted(
        key for key, feature in features.items()
        if isinstance(feature, dict)
        and feature.get('dtype') in ('video', 'image')
        and key.startswith('observation.images.'))
    if not camera_keys:
        raise ValueError('dataset has no observation.images.* camera features')

    data_root = root / 'data'
    if not data_root.is_dir():
        raise ValueError(f'missing data directory: {data_root}')
    table = pa_dataset.dataset(data_root, format='parquet').to_table()
    states = _vector_column(table, 'observation.state')
    actions = _vector_column(table, 'action')
    if states.shape != actions.shape:
        raise ValueError(
            f'state/action shape mismatch: {states.shape} vs {actions.shape}')
    if len(states) == 0:
        raise ValueError('dataset contains no frames')
    if not np.isfinite(states).all():
        raise ValueError('observation.state contains non-finite values')
    if not np.isfinite(actions).all():
        raise ValueError('action contains non-finite values')

    episode_indices = np.asarray(table['episode_index'].to_pylist(), dtype=np.int64)
    frame_indices = np.asarray(table['frame_index'].to_pylist(), dtype=np.int64)
    timestamps = np.asarray(table['timestamp'].to_pylist(), dtype=np.float64)
    if not (
        len(episode_indices) == len(frame_indices) == len(timestamps) == len(states)
    ):
        raise ValueError('episode/frame/timestamp/state row counts differ')

    all_errors: list[np.ndarray] = []
    max_timestamp_error = 0.0
    episodes = sorted(int(value) for value in np.unique(episode_indices))
    for episode in episodes:
        mask = episode_indices == episode
        order = np.argsort(frame_indices[mask])
        ep_state = states[mask][order]
        ep_action = actions[mask][order]
        ep_time = timestamps[mask][order]
        if len(ep_state) < 2:
            raise ValueError(f'episode {episode} has fewer than two frames')
        expected_frames = np.arange(len(ep_state), dtype=np.int64)
        if not np.array_equal(frame_indices[mask][order], expected_frames):
            raise ValueError(f'episode {episode} frame_index is not contiguous from zero')
        if np.any(np.diff(ep_time) <= 0.0):
            raise ValueError(f'episode {episode} timestamps are not strictly increasing')
        max_timestamp_error = max(
            max_timestamp_error,
            float(np.max(np.abs(np.diff(ep_time) - 1.0 / fps))),
        )
        all_errors.append(ep_action[:-1] - ep_state[1:])

    error = np.concatenate(all_errors, axis=0)
    summary = _summarize_error(error)
    print(f'dataset: {root}')
    print(
        f'episodes={len(episodes)} frames={len(states)} fps={fps:g} '
        f'robot_type={info.get("robot_type")!r}')
    print(f'cameras={camera_keys}')
    print(
        'action[t] - state[t+1]: '
        f'median={summary["median"]:.6f} '
        f'p95={summary["p95"]:.6f} max={summary["max"]:.6f}')
    print(f'max |dt - 1/fps|: {max_timestamp_error:.6f} s')

    if strict and (
        summary['p95'] > action_lag_p95
        or summary['max'] > action_lag_max
    ):
        print(
            '[ERROR] action/state lag exceeds strict limits: '
            f'p95={summary["p95"]:.6f} (limit {action_lag_p95:.6f}), '
            f'max={summary["max"]:.6f} (limit {action_lag_max:.6f})',
            file=sys.stderr,
        )
        return 2
    print('[OK] drag-teaching dataset structure and alignment validated')
    return 0


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return validate_dataset(
            Path(args.dataset_root),
            action_lag_p95=args.action_lag_p95,
            action_lag_max=args.action_lag_max,
            strict=args.strict,
        )
    except (OSError, ValueError) as exc:
        print(f'[ERROR] {exc}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
