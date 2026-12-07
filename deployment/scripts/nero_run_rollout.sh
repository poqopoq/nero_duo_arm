#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
lerobot_python="${LEROBOT_PYTHON:-/home/work/miniforge3/envs/lerobot/bin/python}"
runtime_config="${NERO_RUNTIME_CONFIG:-${repo_root}/deployment/config/runtime/deploy.json}"
socket="${NERO_BRIDGE_SOCKET:-/tmp/nero_bimanual_vla_bridge.sock}"

[[ -f "${runtime_config}" ]] || {
  echo "runtime deployment config not found: ${runtime_config}" >&2
  echo "Run: ./deployment/scripts/robot_deploy.sh start" >&2
  exit 1
}

eval "$(/usr/bin/python3 - "${runtime_config}" <<'PY'
import json
import shlex
import sys

with open(sys.argv[1], encoding='utf-8') as handle:
    cfg = json.load(handle)

values = {
    'NERO_DEPLOYMENT': cfg['deployment'],
    'NERO_INFERENCE_MODE': cfg['inference_mode'],
    'NERO_SEMANTICS': cfg['semantics'],
    'NERO_TASK': cfg['task'],
    'NERO_FPS': cfg['fps'],
    'NERO_REFILL_SECONDS': cfg['refill_seconds'],
    'NERO_RESET_DURATION_SEC': cfg['reset_duration_s'],
    'NERO_RESET_SETTLE_TIMEOUT_SEC': cfg['reset_settle_timeout_s'],
    'NERO_ACTION_SCHEMA': cfg['action_schema'],
    'NERO_POLICY_ROBOT_TYPE': cfg['policy_robot_type'],
    'NERO_SCENE_CAMERA_KEY': cfg['scene_camera_key'],
    'NERO_LEFT_WRIST_CAMERA_KEY': cfg['left_wrist_camera_key'],
    'NERO_RIGHT_WRIST_CAMERA_KEY': cfg['right_wrist_camera_key'],
    'NERO_HOME_POSITION_FILE': cfg.get('home_position_file', ''),
    'NERO_RENAME_MAP': json.dumps(cfg.get('rename_map') or {}, separators=(',', ':')),
    'NERO_SCENE_IMAGE_WIDTH': cfg['scene_image_width'],
    'NERO_SCENE_IMAGE_HEIGHT': cfg['scene_image_height'],
    'NERO_LEFT_WRIST_IMAGE_WIDTH': cfg['left_wrist_image_width'],
    'NERO_LEFT_WRIST_IMAGE_HEIGHT': cfg['left_wrist_image_height'],
    'NERO_RIGHT_WRIST_IMAGE_WIDTH': cfg['right_wrist_image_width'],
    'NERO_RIGHT_WRIST_IMAGE_HEIGHT': cfg['right_wrist_image_height'],
}
for key, value in values.items():
    print(f'{key}={shlex.quote(str(value))}')
PY
)"

case "${NERO_INFERENCE_MODE}" in
  rtc_trained|rtc_guided) chunk_merge="append" ;;
  chunk) chunk_merge="aligned" ;;
  *)
    echo "unsupported inference mode: ${NERO_INFERENCE_MODE}" >&2
    exit 2
    ;;
esac

[[ -t 0 ]] || {
  echo "rollout must run in an interactive PTY terminal" >&2
  exit 1
}
[[ -S "${socket}" ]] || {
  echo "bridge socket not found: ${socket}" >&2
  exit 1
}
if ! ss -ltn | grep -q "127.0.0.1:${JOINT16_SERVER_PORT:-7447}"; then
  echo "local policy port is not listening: ${JOINT16_SERVER_PORT:-7447}" >&2
  exit 1
fi

args=(
  --inference.type=remote
  "--inference.endpoint=tcp/127.0.0.1:${JOINT16_SERVER_PORT:-7447}"
  "--inference.deployment=${NERO_DEPLOYMENT}"
  "--inference.mode=${NERO_INFERENCE_MODE}"
  "--inference.chunk_merge=${chunk_merge}"
  "--inference.refill_seconds=${NERO_REFILL_SECONDS}"
  "--inference.semantics=${NERO_SEMANTICS}"
  --robot.type=nero_bimanual_ros
  "--robot.bridge_socket=${socket}"
  "--robot.action_schema=${NERO_ACTION_SCHEMA}"
  "--robot.policy_robot_type=${NERO_POLICY_ROBOT_TYPE}"
  "--robot.scene_camera_key=${NERO_SCENE_CAMERA_KEY}"
  "--robot.left_wrist_camera_key=${NERO_LEFT_WRIST_CAMERA_KEY}"
  "--robot.right_wrist_camera_key=${NERO_RIGHT_WRIST_CAMERA_KEY}"
  "--robot.scene_image_width=${NERO_SCENE_IMAGE_WIDTH}" "--robot.scene_image_height=${NERO_SCENE_IMAGE_HEIGHT}"
  "--robot.left_wrist_image_width=${NERO_LEFT_WRIST_IMAGE_WIDTH}" "--robot.left_wrist_image_height=${NERO_LEFT_WRIST_IMAGE_HEIGHT}"
  "--robot.right_wrist_image_width=${NERO_RIGHT_WRIST_IMAGE_WIDTH}" "--robot.right_wrist_image_height=${NERO_RIGHT_WRIST_IMAGE_HEIGHT}"
  "--fps=${NERO_FPS}"
  "--reset_duration_s=${NERO_RESET_DURATION_SEC}"
  "--reset_settle_timeout_s=${NERO_RESET_SETTLE_TIMEOUT_SEC}"
  --return_to_initial_position=false
  "--task=${NERO_TASK}"
  --interactive=true
)

if [[ -n "${NERO_HOME_POSITION_FILE}" ]]; then
  args+=("--robot.home_position_file=${NERO_HOME_POSITION_FILE}")
fi
if [[ "${NERO_RENAME_MAP}" != "{}" ]]; then
  args+=("--rename_map=${NERO_RENAME_MAP}")
fi

cd "${repo_root}"
exec env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH \
  -u LD_LIBRARY_PATH -u ROS_DISTRO -u ROS_VERSION -u ROS_PYTHON_VERSION \
  "${lerobot_python}" -m lerobot.scripts.lerobot_rollout "${args[@]}"
