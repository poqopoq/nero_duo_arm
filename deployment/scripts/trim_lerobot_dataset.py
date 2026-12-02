#!/usr/bin/env python3
"""Suggest or apply frame-range trims to a LeRobot v3 dataset."""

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
            'Split long LeRobot episodes into active ranges and optionally '
            'write a trimmed dataset.'))
    parser.add_argument('source_root', help='Source LeRobot dataset root')
    parser.add_argument(
        '--repo-id',
        default='local/nero_drag_pick_gripper_smoke',
        help='Source LeRobot repo id')
    parser.add_argument(
        '--suggest-json',
        default=None,
        help='Write suggested editable ranges to this JSON path')
    parser.add_argument(
        '--ranges-file',
        default=None,
        help='Editable JSON produced by --suggest-json; enables trimming')
    parser.add_argument('-o', '--output-root', default=None)
    parser.add_argument('--new-repo-id', default='local/nero_drag_trimmed')
    parser.add_argument('--joint-velocity-threshold', type=float, default=0.05)
    parser.add_argument('--gripper-velocity-threshold', type=float, default=0.005)
    parser.add_argument('--smooth-sec', type=float, default=0.20)
    parser.add_argument('--margin-sec', type=float, default=0.40)
    parser.add_argument(
        '--outer-margin-sec',
        type=float,
        default=0.0,
        help='Padding only before the first and after the last active range per group',
    )
    parser.add_argument('--merge-gap-sec', type=float, default=1.00)
    parser.add_argument('--min-segment-sec', type=float, default=2.00)
    parser.add_argument('--max-segments', type=int, default=None)
    parser.add_argument(
        '--parallel-encoding',
        action='store_true',
        help='Encode the three output videos in parallel per episode')
    return parser


def _load_info(root: Path) -> dict[str, Any]:
    path = root / 'meta' / 'info.json'
    if not path.is_file():
        raise ValueError(f'missing LeRobot metadata: {path}')
    info = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(info, dict):
        raise ValueError(f'{path} must contain a JSON object')
    return info


def _load_episode_ranges(root: Path) -> dict[int, tuple[int, int]]:
    info_path = root / 'meta' / 'episodes'
    table = pa_dataset.dataset(info_path, format='parquet').to_table()
    episodes = np.asarray(table['episode_index'].to_pylist(), dtype=np.int64)
    starts = np.asarray(table['dataset_from_index'].to_pylist(), dtype=np.int64)
    stops = np.asarray(table['dataset_to_index'].to_pylist(), dtype=np.int64)
    return {
        int(ep): (int(start), int(stop))
        for ep, start, stop in zip(episodes, starts, stops, strict=True)
    }


def _smooth(values: np.ndarray, window: int) -> np.ndarray:
    if window <= 1:
        return values
    kernel = np.ones(window, dtype=np.float64) / window
    return np.convolve(values, kernel, mode='same')


def _intervals(active: np.ndarray) -> list[tuple[int, int]]:
    edges = np.flatnonzero(np.diff(np.r_[False, active, False]))
    return list(zip(edges[0::2], edges[1::2], strict=True))


def suggest_segments(
    root: Path,
    *,
    fps: int,
    episode_ranges: dict[int, tuple[int, int]],
    joint_threshold: float,
    gripper_threshold: float,
    smooth_sec: float,
    margin_sec: float,
    outer_margin_sec: float,
    merge_gap_sec: float,
    min_segment_sec: float,
) -> list[dict[str, Any]]:
    table = pa_dataset.dataset(root / 'data', format='parquet').to_table()
    states = np.asarray(table['observation.state'].to_pylist(), dtype=np.float64)
    episode_indices = np.asarray(table['episode_index'].to_pylist(), dtype=np.int64)
    frame_indices = np.asarray(table['frame_index'].to_pylist(), dtype=np.int64)
    smooth_window = max(1, round(smooth_sec * fps))
    margin = max(0, round(margin_sec * fps))
    outer_margin = max(0, round(outer_margin_sec * fps))
    merge_gap = max(0, round(merge_gap_sec * fps))
    min_length = max(1, round(min_segment_sec * fps))
    segments: list[dict[str, Any]] = []

    for episode in sorted(episode_ranges):
        mask = episode_indices == episode
        order = np.argsort(frame_indices[mask])
        state = states[mask][order]
        if len(state) < 2:
            continue
        joint_speed = np.zeros(len(state), dtype=np.float64)
        gripper_speed = np.zeros(len(state), dtype=np.float64)
        joint_speed[1:] = np.max(
            np.abs(np.diff(state[:, :14], axis=0)), axis=1) * fps
        gripper_speed[1:] = np.abs(np.diff(state[:, 14])) * fps
        joint_speed = _smooth(joint_speed, smooth_window)
        gripper_speed = _smooth(gripper_speed, smooth_window)
        active = (
            (joint_speed > joint_threshold)
            | (gripper_speed > gripper_threshold)
        )

        merged: list[tuple[int, int]] = []
        for start, stop in _intervals(active):
            start = max(0, start - margin)
            stop = min(len(state), stop + margin)
            if merged and start - merged[-1][1] <= merge_gap:
                merged[-1] = (merged[-1][0], stop)
            else:
                merged.append((start, stop))

        episode_segments: list[dict[str, Any]] = []
        for start, stop in merged:
            if stop - start < min_length:
                continue
            episode_segments.append({
                'source_episode': int(episode),
                'start_frame': int(start),
                'end_frame': int(stop),
                'group': f'ep{episode}',
                'keep': True,
            })
        if not episode_segments:
            continue
        if outer_margin > 0:
            episode_segments[0]['start_frame'] = max(
                0, int(episode_segments[0]['start_frame']) - outer_margin)
            episode_segments[-1]['end_frame'] = min(
                len(state), int(episode_segments[-1]['end_frame']) + outer_margin)
        base, _ = episode_ranges[episode]
        for item in episode_segments:
            start = int(item['start_frame'])
            stop = int(item['end_frame'])
            width = state[start:stop, 14]
            item.update({
                'start_sec': round(start / fps, 3),
                'end_sec': round(stop / fps, 3),
                'duration_sec': round((stop - start) / fps, 3),
                'global_start_index': int(base + start),
                'global_end_index': int(base + stop),
                'gripper_width_min_m': round(float(width.min()), 6),
                'gripper_width_max_m': round(float(width.max()), 6),
            })
            segments.append(item)
    return segments


def _tensor_to_uint8_hwc(value) -> np.ndarray:
    array = value.cpu().numpy() if hasattr(value, 'cpu') else np.asarray(value)
    if array.ndim != 3:
        raise ValueError(f'image must be HWC or CHW, got {array.shape}')
    if array.shape[0] == 3 and array.shape[-1] != 3:
        array = np.transpose(array, (1, 2, 0))
    if array.dtype != np.uint8:
        if np.issubdtype(array.dtype, np.floating):
            array = array * 255.0
        array = np.clip(np.rint(array), 0, 255).astype(np.uint8)
    return np.ascontiguousarray(array)


def trim_dataset(
    source_root: Path,
    ranges_file: Path,
    output_root: Path,
    *,
    repo_id: str,
    new_repo_id: str,
    max_segments: int | None,
    parallel_encoding: bool,
) -> int:
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    document = json.loads(ranges_file.read_text(encoding='utf-8'))
    all_segments = document.get('segments')
    if not isinstance(all_segments, list):
        raise ValueError('ranges file must contain a segments list')
    segments = [
        segment for segment in all_segments
        if isinstance(segment, dict) and segment.get('keep', True)
    ]
    segments.sort(key=lambda item: (
        int(item['source_episode']), int(item['global_start_index'])))
    if max_segments is not None:
        segments = segments[:max_segments]
    if not segments:
        raise ValueError('no segments with keep=true')

    groups: dict[str, list[dict[str, Any]]] = {}
    for segment in segments:
        group = str(segment.get('group', f"segment_{len(groups)}"))
        groups.setdefault(group, []).append(segment)
    for group, group_segments in groups.items():
        source_episodes = {int(item['source_episode']) for item in group_segments}
        if len(source_episodes) != 1:
            raise ValueError(
                f'group {group!r} mixes source episodes: {sorted(source_episodes)}')
        previous_stop = None
        for item in group_segments:
            start = int(item['global_start_index'])
            stop = int(item['global_end_index'])
            if previous_stop is not None and start < previous_stop:
                raise ValueError(
                    f'group {group!r} has overlapping or out-of-order ranges')
            previous_stop = stop

    source = LeRobotDataset(
        repo_id=repo_id, root=source_root, video_backend='pyav')
    camera_keys = sorted(source.meta.camera_keys)
    features = {
        key: source.meta.features[key]
        for key in ('action', 'observation.state', *camera_keys)
    }
    output_root = output_root.expanduser().resolve()
    if output_root.exists():
        raise ValueError(f'output already exists: {output_root}')
    output = LeRobotDataset.create(
        repo_id=new_repo_id,
        fps=source.meta.fps,
        features=features,
        root=output_root,
        robot_type=source.meta.robot_type,
        use_videos=True,
        image_writer_threads=4,
    )

    total_frames = 0
    try:
        for output_episode, (group, group_segments) in enumerate(groups.items()):
            episode_frames = 0
            last_state = None
            for segment in group_segments:
                start = int(segment['global_start_index'])
                stop = int(segment['global_end_index'])
                if not 0 <= start < stop <= len(source):
                    raise ValueError(
                        f'group {group!r} has invalid global range '
                        f'[{start}, {stop}) for {len(source)} frames')
                for global_index in range(start, stop):
                    item = source[global_index]
                    last_state = item['observation.state'].cpu().numpy().astype(np.float32)
                    frame = {
                        'task': item['task'],
                        'observation.state': last_state,
                        'action': item['action'].cpu().numpy().astype(np.float32),
                    }
                    for key in camera_keys:
                        frame[key] = _tensor_to_uint8_hwc(item[key])
                    output.add_frame(frame)
                    episode_frames += 1
                # The original next-frame action may point outside the trim.
                # End each source range with a measured hold target.
                output.writer.episode_buffer['action'][-1] = last_state.copy()
            output.save_episode(parallel_encoding=parallel_encoding)
            total_frames += episode_frames
            ranges = ', '.join(
                f'{item["start_sec"]:.2f}-{item["end_sec"]:.2f}s'
                for item in group_segments)
            print(
                f'[trim] output episode {output_episode + 1}/{len(groups)} '
                f'group={group} ranges=[{ranges}] frames={episode_frames}',
                flush=True,
            )
    finally:
        output.finalize()

    check = LeRobotDataset(
        repo_id=new_repo_id, root=output_root, video_backend='pyav')
    if check.meta.total_frames != total_frames:
        raise RuntimeError(
            f'output frame mismatch: {check.meta.total_frames} != {total_frames}')
    print(
        f'[done] {output_root} episodes={check.meta.total_episodes} '
        f'frames={check.meta.total_frames}')
    return 0


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    source_root = Path(args.source_root).expanduser().resolve()
    try:
        if args.max_segments is not None and args.max_segments <= 0:
            raise ValueError('--max-segments must be positive')
        if args.ranges_file:
            if args.output_root is None:
                raise ValueError('--output-root is required with --ranges-file')
            return trim_dataset(
                source_root,
                Path(args.ranges_file).expanduser().resolve(),
                Path(args.output_root),
                repo_id=args.repo_id,
                new_repo_id=args.new_repo_id,
                max_segments=args.max_segments,
                parallel_encoding=args.parallel_encoding,
            )

        info = _load_info(source_root)
        fps = int(info['fps'])
        episode_ranges = _load_episode_ranges(source_root)
        segments = suggest_segments(
            source_root,
            fps=fps,
            episode_ranges=episode_ranges,
            joint_threshold=args.joint_velocity_threshold,
            gripper_threshold=args.gripper_velocity_threshold,
            smooth_sec=args.smooth_sec,
            margin_sec=args.margin_sec,
            outer_margin_sec=args.outer_margin_sec,
            merge_gap_sec=args.merge_gap_sec,
            min_segment_sec=args.min_segment_sec,
        )
        if args.max_segments is not None:
            segments = segments[:args.max_segments]
        document = {
            'source_root': str(source_root),
            'repo_id': args.repo_id,
            'fps': fps,
            'thresholds': {
                'joint_velocity_rad_s': args.joint_velocity_threshold,
                'gripper_velocity_m_s': args.gripper_velocity_threshold,
            },
            'segments': segments,
        }
        text = json.dumps(document, indent=2) + '\n'
        if args.suggest_json:
            path = Path(args.suggest_json).expanduser().resolve()
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text, encoding='utf-8')
            print(f'[suggest] wrote {path} ({len(segments)} segments)')
        else:
            print(text, end='')
        for index, segment in enumerate(segments):
            print(
                f'{index:02d} ep{segment["source_episode"]} '
                f'{segment["start_sec"]:6.2f}-{segment["end_sec"]:6.2f}s '
                f'dur={segment["duration_sec"]:5.1f}s '
                f'width={segment["gripper_width_min_m"]:.4f}-'
                f'{segment["gripper_width_max_m"]:.4f}',
                file=sys.stderr,
            )
        return 0
    except (OSError, ValueError, RuntimeError) as exc:
        print(f'[ERROR] {exc}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
