#!/usr/bin/env python3
"""Return a deployable PI0.5 checkpoint view without mutating the source.

Some NERO training runs save the internally padded state width (for example
32) in config.json even though the dataset, normalizer statistics, robot state
and remote-inference contract use the original width (for example 16). This
helper creates a symlinked deployment view with only config.json corrected.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from safetensors import safe_open


def _state_width_from_stats(checkpoint: Path) -> int | None:
    preprocessor = json.loads((checkpoint / "policy_preprocessor.json").read_text())
    state_file = None
    for step in preprocessor.get("steps", []):
        if step.get("registry_name") == "normalizer_processor":
            state_file = step.get("state_file")
            break
    if not state_file:
        return None
    stats_path = checkpoint / state_file
    if not stats_path.is_file():
        return None
    with safe_open(stats_path, framework="pt", device="cpu") as f:
        for key in ("observation.state.mean", "observation.state.q01", "observation.state.min"):
            if key in f.keys():
                return int(f.get_tensor(key).shape[0])
    return None


def prepare(checkpoint: Path, output: Path | None) -> Path:
    checkpoint = checkpoint.resolve()
    config_path = checkpoint / "config.json"
    if not config_path.is_file():
        raise SystemExit(f"checkpoint config.json not found: {config_path}")

    config = json.loads(config_path.read_text())
    state = config.get("input_features", {}).get("observation.state")
    if state is None:
        raise SystemExit("checkpoint has no observation.state input feature")

    declared_width = tuple(state.get("shape", ()))
    actual_width = _state_width_from_stats(checkpoint)
    if actual_width is None or declared_width == (actual_width,):
        print(checkpoint)
        return checkpoint

    if output is None:
        output = checkpoint.parent / f"remote_deploy_state{actual_width}" / "pretrained_model"
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=True)

    for source in checkpoint.iterdir():
        target = output / source.name
        if source.name == "config.json":
            continue
        if not target.exists():
            target.symlink_to(source)

    state["shape"] = [actual_width]
    if state.get("names") and len(state["names"]) != actual_width:
        state["names"] = state["names"][:actual_width]
    (output / "config.json").write_text(json.dumps(config, indent=4) + "\n")

    print(f"WARNING: checkpoint declares state {declared_width}, normalizer uses {actual_width}D; "
          f"created deployment view {output}", file=__import__("sys").stderr)
    print(output)
    return output


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", required=True, type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    prepare(args.checkpoint, args.output)


if __name__ == "__main__":
    main()
