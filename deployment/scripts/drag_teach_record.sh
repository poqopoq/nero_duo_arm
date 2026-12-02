#!/usr/bin/env bash
# Record a joint16 drag-teaching dataset through the stock LeRobot record loop.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
LEROBOT_PYTHON="${LEROBOT_PYTHON:-${HOME}/miniforge3/envs/lerobot/bin/python}"
BRIDGE_SOCKET="${BRIDGE_SOCKET:-/tmp/nero_bimanual_vla_bridge.sock}"
DATASET_REPO_ID="${DATASET_REPO_ID:-local/nero_drag_dataset}"
FPS="${FPS:-30}"
EPISODES="${EPISODES:-50}"
EPISODE_TIME_S="${EPISODE_TIME_S:-15}"
RESET_TIME_S="${RESET_TIME_S:-8}"
DISPLAY_DATA="${DISPLAY_DATA:-false}"
RESUME="${RESUME:-false}"
VALIDATE="${VALIDATE:-true}"
VALIDATE_STRICT="${VALIDATE_STRICT:-false}"

usage() {
  cat >&2 <<'EOF'
Usage:
  drag_teach_record.sh <dataset_root> <task> [extra lerobot-record args...]

Required environment:
  The NERO drivers, cameras, read-only grippers, and bimanual VLA bridge must
  already be running. The bridge must use:
    action_schema=joint16 execution_mode=dry_run

Common overrides:
  DATASET_REPO_ID, FPS, EPISODES, EPISODE_TIME_S, RESET_TIME_S,
  DISPLAY_DATA, RESUME, VALIDATE, VALIDATE_STRICT, BRIDGE_SOCKET,
  STREAMING_ENCODING, ENCODER_THREADS, LEROBOT_PYTHON
EOF
}

if (( $# < 2 )); then
  usage
  exit 2
fi

DATASET_ROOT="$1"
TASK="$2"
shift 2

if [[ ! -x "${LEROBOT_PYTHON}" ]]; then
  echo "LeRobot Python not found: ${LEROBOT_PYTHON}" >&2
  exit 1
fi
if [[ ! -S "${BRIDGE_SOCKET}" ]]; then
  echo "Bridge socket not found: ${BRIDGE_SOCKET}" >&2
  echo "Start bimanual_vla_bridge with execution_mode:=dry_run first." >&2
  exit 1
fi
if [[ -e "${DATASET_ROOT}" && "${RESUME}" != "true" ]]; then
  echo "Dataset root already exists: ${DATASET_ROOT}" >&2
  echo "Set RESUME=true to resume, or choose a new dataset root." >&2
  exit 1
fi

echo "[preflight] checking bridge schema, dry-run state, and feedback"
"${LEROBOT_PYTHON}" - "${BRIDGE_SOCKET}" <<'PY'
import sys
from lerobot_robot_nero.bridge_client import BridgeClient

socket_path = sys.argv[1]
try:
    status = BridgeClient(socket_path).ping()
except Exception as exc:
    raise SystemExit(f'bridge preflight failed: {exc}') from exc
if not status.get('bimanual'):
    raise SystemExit('bridge is not bimanual')
if status.get('schema') != 'joint16':
    raise SystemExit(
        f"bridge schema is {status.get('schema')!r}; expected 'joint16'")
if not status.get('dry_run'):
    raise SystemExit('bridge must run with execution_mode=dry_run for drag teaching')
if status.get('state_ready') is False:
    detail = status.get('state_error') or 'unknown state error'
    raise SystemExit(
        f'bridge state is not ready: {detail}\n'
        'If only the right gripper is installed, restart the bridge with '
        'left_gripper_present:=false and verify /right_gripper/width. '
        'CAN-FD hardware must use transport=zqwl or socketcan with '
        'can_fd:=true and brs:=true.')
print(
    "bridge ok: schema=joint16 dry_run=true "
    f"state_ready={status.get('state_ready')}"
)
PY

ARGS=(
  -m lerobot.scripts.lerobot_record
  --robot.type=nero_bimanual_ros
  --robot.action_schema=joint16
  --robot.bridge_socket="${BRIDGE_SOCKET}"
  --robot.id=nero_bimanual_drag
  --teleop.type=nero_drag_teach
  --teleop.action_schema=joint16
  --teleop.bridge_socket="${BRIDGE_SOCKET}"
  --teleop.id=nero_drag_teach
  --dataset.repo_id="${DATASET_REPO_ID}"
  --dataset.root="${DATASET_ROOT}"
  --dataset.fps="${FPS}"
  --dataset.num_episodes="${EPISODES}"
  --dataset.episode_time_s="${EPISODE_TIME_S}"
  --dataset.reset_time_s="${RESET_TIME_S}"
  --dataset.single_task="${TASK}"
  --dataset.video=true
  --dataset.push_to_hub=false
  --dataset.num_image_writer_threads_per_camera=4
  --display_data="${DISPLAY_DATA}"
  --play_sounds=false
)

if [[ "${RESUME}" == "true" ]]; then
  ARGS+=(--resume=true)
fi
if [[ -n "${STREAMING_ENCODING:-}" ]]; then
  ARGS+=(--dataset.streaming_encoding="${STREAMING_ENCODING}")
fi
if [[ -n "${ENCODER_THREADS:-}" ]]; then
  ARGS+=(--dataset.encoder_threads="${ENCODER_THREADS}")
fi

echo "[record] root=${DATASET_ROOT}"
echo "[record] repo=${DATASET_REPO_ID} fps=${FPS} episodes=${EPISODES}"
echo "[record] task=${TASK}"

"${LEROBOT_PYTHON}" "${ARGS[@]}" "$@"

if [[ "${VALIDATE}" == "true" ]]; then
  VALIDATE_ARGS=("${REPO_ROOT}/deployment/scripts/check_drag_teach_dataset.py"
                 "${DATASET_ROOT}")
  if [[ "${VALIDATE_STRICT}" == "true" ]]; then
    VALIDATE_ARGS+=(--strict)
  fi
  "${LEROBOT_PYTHON}" "${VALIDATE_ARGS[@]}"
fi
