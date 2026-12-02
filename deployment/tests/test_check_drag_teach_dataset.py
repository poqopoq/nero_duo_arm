from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

DEPLOYMENT_DIR = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = DEPLOYMENT_DIR / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from check_drag_teach_dataset import main  # noqa: E402


def _write_dataset(
    root: Path,
    *,
    state: np.ndarray,
    action: np.ndarray,
    dimensions: int = 16,
) -> None:
    (root / "meta").mkdir()
    (root / "data" / "chunk-000").mkdir(parents=True)
    frames = len(state)
    table = pa.table({
        "observation.state": pa.array(state.tolist(), type=pa.list_(pa.float32())),
        "action": pa.array(action.tolist(), type=pa.list_(pa.float32())),
        "episode_index": np.zeros(frames, dtype=np.int64),
        "frame_index": np.arange(frames, dtype=np.int64),
        "timestamp": np.arange(frames, dtype=np.float64) / 30.0,
    })
    pq.write_table(table, root / "data" / "chunk-000" / "file-000.parquet")
    info = {
        "fps": 30,
        "robot_type": "nero_bimanual_ros",
        "features": {
            "observation.state": {"dtype": "float32", "shape": [dimensions]},
            "action": {"dtype": "float32", "shape": [dimensions]},
            "observation.images.side": {
                "dtype": "video", "shape": [480, 640, 3]},
        },
    }
    (root / "meta" / "info.json").write_text(json.dumps(info))


def test_valid_dataset_passes_strict_alignment(tmp_path: Path) -> None:
    state = np.arange(4 * 16, dtype=np.float32).reshape(4, 16)
    action = np.concatenate([state[1:], state[-1:]], axis=0)
    _write_dataset(tmp_path, state=state, action=action)
    assert main([str(tmp_path), "--strict"]) == 0


def test_wrong_feature_dimension_fails(tmp_path: Path) -> None:
    state = np.zeros((4, 16), dtype=np.float32)
    action = state.copy()
    _write_dataset(tmp_path, state=state, action=action, dimensions=15)
    assert main([str(tmp_path)]) == 2


def test_strict_alignment_fails_on_large_lag(tmp_path: Path) -> None:
    state = np.zeros((4, 16), dtype=np.float32)
    action = state.copy()
    action[0, 0] = 1.0
    _write_dataset(tmp_path, state=state, action=action)
    assert main([
        str(tmp_path),
        "--strict",
        "--action-lag-p95=0.01",
    ]) == 2
