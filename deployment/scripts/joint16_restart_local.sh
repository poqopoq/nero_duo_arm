#!/usr/bin/env bash
set -euo pipefail

# Cleanly restart the local joint16 robot stack.
#
# Required before use:
#   - both arms supported and the workspace clear;
#   - the right ZQWL CAN FD adapter enumerated;
#   - can_left/can_right available on the workstation.
#
# Usage:
#   ./deployment/scripts/joint16_restart_local.sh
#   JOINT16_ASSUME_YES=true ./deployment/scripts/joint16_restart_local.sh
#   JOINT16_GRIPPER_MOTION=false ./deployment/scripts/joint16_restart_local.sh
#   ./deployment/scripts/joint16_restart_local.sh --check

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
runtime_env="${NERO_RUNTIME_ENV:-${repo_root}/deployment/config/runtime/deploy.env}"
if [[ -f "${runtime_env}" ]]; then
  # shellcheck disable=SC1090
  source "${runtime_env}"
fi
session="${JOINT16_TMUX_SESSION:-joint16}"
gripper_motion="${JOINT16_GRIPPER_MOTION:-true}"
gripper_backend="${JOINT16_GRIPPER_BACKEND:-canfd}"
left_gripper_present="${JOINT16_LEFT_GRIPPER_PRESENT:-false}"
right_gripper_present="${JOINT16_RIGHT_GRIPPER_PRESENT:-true}"
driver_speed_percent="${JOINT16_DRIVER_SPEED_PERCENT:-40}"
reset_duration_s="${JOINT16_RESET_DURATION_SEC:-8.0}"
reset_settle_timeout_s="${JOINT16_RESET_SETTLE_TIMEOUT_SEC:-60.0}"
right_zqwl_port="${JOINT16_RIGHT_ZQWL_PORT:-/dev/serial/by-id/usb-ZQWL-CANFD_ZQWL-CANFD_6A649697220A-if00}"
assume_yes="${JOINT16_ASSUME_YES:-false}"
start_webapp="${JOINT16_START_WEBAPP:-true}"
keep_server_tunnel="${JOINT16_KEEP_SERVER_TUNNEL:-false}"
webapp_port="${JOINT16_WEBAPP_PORT:-8080}"
check_only=false

if [[ "${1:-}" == "--check" ]]; then
  check_only=true
elif [[ $# -gt 0 ]]; then
  echo "unknown argument: $1" >&2
  exit 2
fi

for setting in \
  "JOINT16_GRIPPER_MOTION=${gripper_motion}" \
  "JOINT16_LEFT_GRIPPER_PRESENT=${left_gripper_present}" \
  "JOINT16_RIGHT_GRIPPER_PRESENT=${right_gripper_present}" \
  "JOINT16_ASSUME_YES=${assume_yes}" \
  "JOINT16_START_WEBAPP=${start_webapp}" \
  "JOINT16_KEEP_SERVER_TUNNEL=${keep_server_tunnel}"; do
  case "${setting#*=}" in
    true|false) ;;
    *)
      echo "${setting%%=*} must be true or false, got: ${setting#*=}" >&2
      exit 2
      ;;
  esac
done

if [[ ! "${driver_speed_percent}" =~ ^[0-9]+$ ]] || \
   (( driver_speed_percent < 1 || driver_speed_percent > 100 )); then
  echo "JOINT16_DRIVER_SPEED_PERCENT must be 1..100, got: ${driver_speed_percent}" >&2
  exit 2
fi
if ! awk -v value="${reset_duration_s}" 'BEGIN { exit !(value + 0 > 0) }'; then
  echo "JOINT16_RESET_DURATION_SEC must be positive, got: ${reset_duration_s}" >&2
  exit 2
fi
if ! awk -v value="${reset_settle_timeout_s}" 'BEGIN { exit !(value + 0 > 0) }'; then
  echo "JOINT16_RESET_SETTLE_TIMEOUT_SEC must be positive, got: ${reset_settle_timeout_s}" >&2
  exit 2
fi

case "${gripper_backend}" in
  canfd|socketcan|rs485) ;;
  *)
    echo "JOINT16_GRIPPER_BACKEND must be canfd, socketcan or rs485, got: ${gripper_backend}" >&2
    exit 2
    ;;
esac

fail() {
  echo "ERROR: $*" >&2
  exit 1
}

command -v tmux >/dev/null || fail "tmux is not installed"
[[ -f "${repo_root}/deployment/scripts/joint16_start_local.sh" ]] || \
  fail "joint16_start_local.sh not found"

set +u
source /opt/ros/humble/setup.bash
source "${repo_root}/ros2_ws/install/setup.bash"
set -u

for package in \
  dual_nero_control dual_nero_cameras dual_nero_moveit_config \
  dual_nero_vla_bridge dual_nero_webapp; do
  if ! ros2 pkg prefix "${package}" >/dev/null 2>&1; then
    cat >&2 <<MSG
ERROR: ROS package not installed: ${package}

Build the missing workspace packages first:
  cd ${repo_root}/ros2_ws
  export PATH=/usr/bin:/bin:/opt/ros/humble/bin:\$PATH
  source /opt/ros/humble/setup.bash
  colcon build --symlink-install --packages-up-to \
    dual_nero_cameras dual_nero_moveit_config dual_nero_webapp dual_nero_vla_bridge
MSG
    exit 1
  fi
done

if [[ "${gripper_backend}" == socketcan ]]; then
  gripper_can_interfaces=()
  [[ "${left_gripper_present}" == true ]] && \
    gripper_can_interfaces+=("${JOINT16_LEFT_GRIPPER_CAN_INTERFACE:-can0}")
  [[ "${right_gripper_present}" == true ]] && \
    gripper_can_interfaces+=("${JOINT16_RIGHT_GRIPPER_CAN_INTERFACE:-can1}")
  for iface in "${gripper_can_interfaces[@]}"; do
    ip link show "${iface}" >/dev/null 2>&1 || \
      fail "SocketCAN gripper interface not found: ${iface}"
  done
fi

if [[ "${gripper_backend}" == canfd && "${right_gripper_present}" == true ]]; then
  if [[ ! -e "${right_zqwl_port}" ]]; then
    cat >&2 <<MSG
ERROR: right ZQWL CAN FD adapter is not enumerated.

Expected:
  ${right_zqwl_port}

USB check:
$(lsusb 2>/dev/null | grep -i '3562\|zqwl\|ucan' || echo '  <no 3562:0101 / ZQWL device found>')

Serial-by-id:
$(find /dev/serial/by-id -maxdepth 1 -type l -printf '  %f -> %l\n' 2>/dev/null | sort || true)

Replug the right ZQWL adapter into a direct USB port and retry.
DO NOT substitute a CH340 /dev/ttyUSB* device for the CAN FD adapter.
MSG
    exit 1
  fi
fi

for iface in can_left can_right; do
  if ! ip link show "${iface}" >/dev/null 2>&1; then
    fail "CAN interface ${iface} is missing"
  fi
  if ! ip -details link show "${iface}" | grep -q 'state UP'; then
    echo "Bringing up ${iface} ..."
    sudo "${repo_root}/deployment/scripts/enable_can.sh" "${iface}" 1000000
  fi
done

if [[ "${check_only}" == true ]]; then
  echo "CHECK OK: CAN interfaces and gripper adapter are ready."
  exit 0
fi

cat <<MSG
This will stop the current joint16 stack and restart it with:
  gripper_motion=${gripper_motion}
  gripper_backend=${gripper_backend}
  left_gripper_present=${left_gripper_present}
  right_gripper_present=${right_gripper_present}
  driver_speed_percent=${driver_speed_percent}
  reset_duration_s=${reset_duration_s}
  reset_settle_timeout_s=${reset_settle_timeout_s}
  start_webapp=${start_webapp}

Stopping the drivers may release arm torque.
Confirm both arms are supported and the workspace is clear.
Type START to continue:
MSG

if [[ "${assume_yes}" != true ]]; then
  read -r answer
  [[ "${answer}" == "START" ]] || {
    echo "Cancelled."
    exit 1
  }
fi

# Stop any active tmux stack first. This also closes the old ROS launch parents.
tmux kill-session -t "${session}" 2>/dev/null || true

patterns=(
  '[b]imanual_vla_bridge.launch.py'
  '[d]ual_nero_bimanual_vla_bridge'
  '[l]erobot.scripts.lerobot_rollout'
  '[w]ebapp.launch.py'
  '[d]ual_nero_webapp'
  '[m]oveit_execution.launch.py'
  '[m]ove_group'
  '[d]ual_nero_trajectory_bridge'
  '[d]ual_grippers.launch.py'
  '[r]ight_gripper_node'
  '[l]eft_gripper_node'
  '[a]ll_cameras.launch.py'
  '[r]ealsense2_camera'
  '[d]ual_nero_drivers.launch.py'
  '[a]gx_arm_ctrl_single'
)
for pattern in "${patterns[@]}"; do
  pkill -TERM -f "${pattern}" 2>/dev/null || true
done

# Give ROS launch parents and children time to release sockets and serial devices.
for _ in $(seq 1 20); do
  alive=false
  for pattern in "${patterns[@]}"; do
    if pgrep -f "${pattern}" >/dev/null 2>&1; then
      alive=true
      break
    fi
  done
  [[ "${alive}" == false ]] && break
  sleep 0.5
done

if [[ "${keep_server_tunnel}" != true ]]; then
  pkill -TERM -f '[s]sh .*7447:127.0.0.1:7447' 2>/dev/null || true
fi
rm -f /tmp/nero_bimanual_vla_bridge.sock

set +u
ros2 daemon stop >/dev/null 2>&1 || true
source /opt/ros/humble/setup.bash
source "${repo_root}/ros2_ws/install/setup.bash"
set -u

env \
  JOINT16_DRIVER_SPEED_PERCENT="${driver_speed_percent}" \
  JOINT16_GRIPPER_MOTION="${gripper_motion}" \
  JOINT16_GRIPPER_BACKEND="${gripper_backend}" \
  JOINT16_LEFT_GRIPPER_PRESENT="${left_gripper_present}" \
  JOINT16_RIGHT_GRIPPER_PRESENT="${right_gripper_present}" \
  "${repo_root}/deployment/scripts/joint16_start_local.sh"

/usr/bin/python3 "${repo_root}/deployment/scripts/check_gripper_feedback.py" \
  --timeout 5 --sides right

/usr/bin/python3 "${repo_root}/deployment/scripts/check_camera_frames.py" \
  --timeout 6 --min-hz 8

if [[ "${start_webapp}" == true ]]; then
  webapp_script="${repo_root}/deployment/scripts/webapp.sh"
  if [[ -f "${repo_root}/deployment/config/runtime/deploy.env" ]]; then
    webapp_script="${repo_root}/deployment/scripts/runtime_webapp.sh"
  fi
  tmux new-window -d -t "${session}:5" -n webapp \
    "cd ${repo_root} && exec env JOINT16_RESET_DURATION_SEC=${reset_duration_s} JOINT16_RESET_SETTLE_TIMEOUT_SEC=${reset_settle_timeout_s} ${webapp_script}"

  webapp_ready=0
  for _ in $(seq 1 45); do
    if curl -fsS "http://127.0.0.1:${webapp_port}/api/health" >/dev/null 2>&1; then
      webapp_ready=1
      break
    fi
    sleep 1
  done

  if [[ "${webapp_ready}" -ne 1 ]]; then
    echo "ERROR: WebApp did not become healthy on port ${webapp_port}." >&2
    echo "Check: tmux attach -t ${session}" >&2
    exit 1
  fi
fi

control_ip="$(hostname -I 2>/dev/null | awk '{print $1}')"
[[ -n "${control_ip}" ]] || control_ip="127.0.0.1"

cat <<MSG

joint16 local stack is running.
  tmux attach -t ${session}
  ${repo_root}/deployment/scripts/joint16_move_home.sh

WebApp:
  http://${control_ip}:${webapp_port}

Use the WebApp Inference panel:
  Launch -> wait for idle -> Run
MSG
