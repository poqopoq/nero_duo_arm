#!/usr/bin/env bash
set -euo pipefail

# SIMPLE NERO/OP3 bottle ACT rollout client for the right-only RS485 gripper.
# Run this on the NERO control host in a visible interactive terminal after the
# bridge is in stream mode.
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
lerobot_python="${LEROBOT_PYTHON:-/home/work/miniforge3/envs/lerobot/bin/python}"
endpoint="${ENDPOINT:-tcp/127.0.0.1:7447}"
bridge_socket="${BRIDGE_SOCKET:-/tmp/nero_bimanual_vla_bridge.sock}"
home_file="${HOME_FILE:-${repo_root}/deployment/config/joint16_home.yaml}"
task="${TASK:-Pick up the blue bottle and lift it from the table.}"
gripper_sides="${GRIPPER_SIDES:-right}"

[[ -x "${lerobot_python}" ]] || {
  echo "LeRobot Python 不存在或不可执行: ${lerobot_python}" >&2
  exit 1
}
[[ -S "${bridge_socket}" ]] || {
  echo "bridge socket 不存在: ${bridge_socket}" >&2
  exit 1
}
[[ -f "${home_file}" ]] || {
  echo "home position 文件不存在: ${home_file}" >&2
  exit 1
}

set +u
source /opt/ros/humble/setup.bash
source "${repo_root}/ros2_ws/install/setup.bash"
set -u
/usr/bin/python3 "${repo_root}/deployment/scripts/check_gripper_feedback.py" \
  --timeout 5 --sides "${gripper_sides}"
/usr/bin/python3 "${repo_root}/deployment/scripts/check_camera_frames.py" \
  --timeout 6 --min-hz 8

env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH \
  -u LD_LIBRARY_PATH -u ROS_DISTRO -u ROS_VERSION -u ROS_PYTHON_VERSION \
  "${lerobot_python}" - "${bridge_socket}" <<'PY'
import sys

from lerobot_robot_nero.bridge_client import BridgeClient

client = BridgeClient(sys.argv[1], timeout_s=5.0)
try:
    status, _ = client.request('ping')
finally:
    client.close()

if status.get('schema') != 'joint16':
    raise SystemExit(f"bridge schema mismatch: {status.get('schema')!r}")
if status.get('left_gripper_present') is not False:
    raise SystemExit(
        'bridge is not in right-only mode; restart it with '
        'left_gripper_present:=false')
if not status.get('state_ready'):
    raise SystemExit(f"bridge state unavailable: {status.get('state_error')}")
if not status.get('gripper_feedback_ready'):
    raise SystemExit('right gripper feedback is not ready in the bridge')
if not status.get('gripper_ready'):
    raise SystemExit(f"right gripper driver is not ready: {status.get('gripper_health')}")
print(
    'OK bridge: joint16, right-only, left_width='
    f"{status.get('left_gripper_hold_width_m')}"
)
PY

if ! ss -ltn | grep -q '127.0.0.1:7447'; then
  echo "本地 127.0.0.1:7447 未监听，请先启动 policy server 和 SSH 隧道" >&2
  exit 1
fi
if [[ ! -t 0 ]]; then
  echo "rollout 必须在可见的交互终端运行" >&2
  exit 1
fi

cd "${repo_root}"
exec env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH \
  -u LD_LIBRARY_PATH -u ROS_DISTRO -u ROS_VERSION -u ROS_PYTHON_VERSION \
  "${lerobot_python}" -m lerobot.scripts.lerobot_rollout \
  --inference.type=remote \
  --inference.endpoint="${endpoint}" \
  --inference.deployment=nero-bimanual-joint16-act-bottle \
  --inference.mode=chunk \
  --inference.chunk_merge=aligned \
  --inference.semantics=nero-bimanual-joint16-rad-metres-v1 \
  --robot.type=nero_bimanual_ros \
  --robot.bridge_socket="${bridge_socket}" \
  --robot.action_schema=joint16 \
  --robot.policy_robot_type=nero_dual_joint16 \
  --robot.home_position_file="${home_file}" \
  --robot.scene_camera_key=base_0_rgb \
  --robot.left_wrist_camera_key=left_wrist_0_rgb \
  --robot.right_wrist_camera_key=right_wrist_0_rgb \
  --robot.zero_camera_keys=left_wrist_0_rgb \
  --robot.scene_image_width=224 --robot.scene_image_height=224 \
  --robot.left_wrist_image_width=224 --robot.left_wrist_image_height=224 \
  --robot.right_wrist_image_width=224 --robot.right_wrist_image_height=224 \
  --fps=30 \
  --return_to_initial_position=false \
  --task="${task}" \
  --interactive=true
