#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PROFILE_DIR="$ROOT/ros2_ws/src/dual_nero_pick_flow/config/profiles"
VALID_PROFILES=(current paper_tube)

usage() {
  cat <<EOF
Usage: $(basename "$0") <current|paper_tube> [--target-force N] [ros2 launch arguments...]

Launch the pick-flow stack with a task-specific parameter set.
Switch profiles only after the previous pick flow is stopped and the
arm/gripper are stationary.

Examples:
  $0 paper_tube --target-force 0.20 dry_run:=true enable_motion:=false
  $0 current --target-force 4.0 dry_run:=false enable_motion:=true

The target force can also be passed directly as a ROS launch argument:
  $0 paper_tube target_force_n:=0.25 dry_run:=true enable_motion:=false
EOF
}

if [[ $# -lt 1 || "$1" == "-h" || "$1" == "--help" ]]; then
  usage
  exit 0
fi

profile="$1"
shift

target_force=""
target_force_explicit=false
launch_args=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --target-force)
      if [[ $# -lt 2 ]]; then
        echo "--target-force requires a numeric value" >&2
        exit 2
      fi
      target_force="$2"
      shift 2
      ;;
    --target-force=*)
      target_force="${1#--target-force=}"
      shift
      ;;
    target_force_n:=*)
      value="${1#target_force_n:=}"
      if [[ -n "$target_force" && "$target_force" != "$value" ]]; then
        echo "Conflicting target force values: $target_force and $value" >&2
        exit 2
      fi
      target_force="$value"
      target_force_explicit=true
      launch_args+=("$1")
      shift
      ;;
    *)
      launch_args+=("$1")
      shift
      ;;
  esac
done

valid=false
for candidate in "${VALID_PROFILES[@]}"; do
  if [[ "$profile" == "$candidate" ]]; then
    valid=true
    break
  fi
done
if [[ "$valid" != true ]]; then
  echo "Unknown task profile: $profile" >&2
  echo "Available profiles: ${VALID_PROFILES[*]}" >&2
  exit 2
fi

if [[ ! -f "$PROFILE_DIR/$profile/pick_flow.yaml" ]]; then
  echo "Task profile files are missing under: $PROFILE_DIR/$profile" >&2
  exit 2
fi

if [[ -n "$target_force" ]]; then
  if ! [[ "$target_force" =~ ^([0-9]+([.][0-9]*)?|[.][0-9]+)$ ]]; then
    echo "Target force must be a positive decimal number: $target_force" >&2
    exit 2
  fi
  if ! awk -v value="$target_force" 'BEGIN { exit !(value > 0.0) }'; then
    echo "Target force must be greater than zero: $target_force" >&2
    exit 2
  fi
  if [[ "$target_force_explicit" != true ]]; then
    launch_args+=("target_force_n:=$target_force")
  fi
fi

if ! command -v ros2 >/dev/null 2>&1; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  set -u
fi
if [[ -f "$ROOT/ros2_ws/install/setup.bash" ]]; then
  set +u
  # shellcheck disable=SC1091
  source "$ROOT/ros2_ws/install/setup.bash"
  set -u
fi

exec ros2 launch dual_nero_pick_flow pick_flow.launch.py \
  task_profile:="$profile" "${launch_args[@]}"
