#!/usr/bin/env bash
# Cleanly start the local stack required for NERO drag-teaching capture.
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
ros_ws="${repo_root}/ros2_ws"
session="${DRAG_TEACH_TMUX_SESSION:-drag_teach}"
gripper_backend="${DRAG_TEACH_GRIPPER_BACKEND:-canfd}"
right_zqwl_port="${DRAG_TEACH_RIGHT_ZQWL_PORT:-/dev/serial/by-id/usb-ZQWL-CANFD_ZQWL-CANFD_6A649697220A-if00}"
rs485_port="${DRAG_TEACH_RS485_PORT:-/dev/ttyUSB6}"
auto_enable="${DRAG_TEACH_AUTO_ENABLE:-false}"
recover_limits="${DRAG_TEACH_RECOVER_LIMITS:-false}"
recover_teaching="${DRAG_TEACH_RECOVER_TEACHING:-true}"
gripper_motion="${DRAG_TEACH_GRIPPER_MOTION:-false}"
gripper_allow_motion="${DRAG_TEACH_GRIPPER_ALLOW_MOTION:-${gripper_motion}}"
gripper_enable_motor="${DRAG_TEACH_GRIPPER_ENABLE_MOTOR:-${gripper_motion}}"
gripper_speed_percent="${DRAG_TEACH_GRIPPER_SPEED_PERCENT:-20}"
gripper_force_percent="${DRAG_TEACH_GRIPPER_FORCE_PERCENT:-30}"
gripper_accel_percent="${DRAG_TEACH_GRIPPER_ACCELERATION_PERCENT:-50}"
gripper_decel_percent="${DRAG_TEACH_GRIPPER_DECELERATION_PERCENT:-50}"

case "${auto_enable}" in true|false) ;; *) echo "DRAG_TEACH_AUTO_ENABLE must be true or false" >&2; exit 2 ;; esac
case "${recover_limits}" in true|false) ;; *) echo "DRAG_TEACH_RECOVER_LIMITS must be true or false" >&2; exit 2 ;; esac
case "${recover_teaching}" in true|false) ;; *) echo "DRAG_TEACH_RECOVER_TEACHING must be true or false" >&2; exit 2 ;; esac
case "${gripper_motion}" in true|false) ;; *) echo "DRAG_TEACH_GRIPPER_MOTION must be true or false" >&2; exit 2 ;; esac
case "${gripper_allow_motion}" in true|false) ;; *) echo "DRAG_TEACH_GRIPPER_ALLOW_MOTION must be true or false" >&2; exit 2 ;; esac
case "${gripper_enable_motor}" in true|false) ;; *) echo "DRAG_TEACH_GRIPPER_ENABLE_MOTOR must be true or false" >&2; exit 2 ;; esac
case "${gripper_backend}" in
  canfd)
    gripper_transport="zqwl"
    gripper_port="${right_zqwl_port}"
    serial_baudrate="921600"
    can_fd="true"
    brs="true"
    ;;
  rs485)
    gripper_transport="rs485"
    gripper_port="${rs485_port}"
    serial_baudrate="460800"
    can_fd="false"
    brs="false"
    ;;
  *)
    echo "DRAG_TEACH_GRIPPER_BACKEND must be canfd or rs485, got: ${gripper_backend}" >&2
    exit 2
    ;;
esac
if [[ "${gripper_enable_motor}" == true && "${gripper_allow_motion}" != true ]]; then
  echo "DRAG_TEACH_GRIPPER_ENABLE_MOTOR=true requires DRAG_TEACH_GRIPPER_ALLOW_MOTION=true" >&2
  exit 2
fi
for setting in \
  "DRAG_TEACH_GRIPPER_SPEED_PERCENT=${gripper_speed_percent}" \
  "DRAG_TEACH_GRIPPER_FORCE_PERCENT=${gripper_force_percent}" \
  "DRAG_TEACH_GRIPPER_ACCELERATION_PERCENT=${gripper_accel_percent}" \
  "DRAG_TEACH_GRIPPER_DECELERATION_PERCENT=${gripper_decel_percent}"; do
  value="${setting#*=}"
  if ! [[ "${value}" =~ ^[0-9]+$ ]] || (( value < 1 || value > 100 )); then
    echo "${setting%%=*} must be an integer in 1..100, got: ${value}" >&2
    exit 2
  fi
done

command -v tmux >/dev/null || { echo "missing tmux" >&2; exit 1; }
[[ -e "${gripper_port}" ]] || {
  echo "${gripper_backend} gripper adapter not found: ${gripper_port}" >&2
  exit 1
}

set +u
source /opt/ros/humble/setup.bash
source "${ros_ws}/install/setup.bash"
set -u

echo "[clean] stopping previous local capture/control processes"
patterns=(
  '[d]ual_nero_drivers.launch.py'
  '[a]gx_arm_ctrl_single'
  '[d]ual_grippers.launch.py'
  '[l]eft_gripper_node'
  '[r]ight_gripper_node'
  '[b]imanual_vla_bridge.launch.py'
  '[d]ual_nero_bimanual_vla_bridge'
  '[a]ll_cameras.launch.py'
  '[r]ealsense2_camera_node'
  '[c]olor_jpeg_relay'
  '[m]oveit_execution.launch.py'
  '[m]ove_group'
  '[d]ual_nero_trajectory_bridge'
  '[n]ero_joint_limit_recover'
  '[l]erobot.scripts.lerobot_record'
  '[l]erobot-record'
)
for pattern in "${patterns[@]}"; do
  pkill -TERM -f "${pattern}" 2>/dev/null || true
done
tmux kill-session -t "${session}" 2>/dev/null || true
sleep 2
for pattern in "${patterns[@]}"; do
  pkill -KILL -f "${pattern}" 2>/dev/null || true
done
sleep 1

for iface in can_left can_right; do
  if ! ip link show "${iface}" >/dev/null 2>&1; then
    echo "CAN interface not found: ${iface}" >&2
    exit 1
  fi
  if ! ip -details link show "${iface}" | grep -q 'state UP'; then
    echo "bringing up ${iface}"
    sudo "${repo_root}/deployment/scripts/enable_can.sh" "${iface}" 1000000
  fi
done

if [[ "${recover_teaching}" == true ]]; then
  for iface in can_left can_right; do
    echo "[recover] checking ${iface} for teaching/leader mode"
    /usr/bin/python3 "${repo_root}/deployment/scripts/recover_nero_teaching.py" \
      --interface "${iface}" --fw-version v121
  done
fi

echo "[start] creating tmux session: ${session}"
tmux new-session -d -s "${session}" -n drivers \
  "cd '${repo_root}'; source /opt/ros/humble/setup.bash; source '${ros_ws}/install/setup.bash'; exec ros2 launch dual_nero_control dual_nero_drivers.launch.py can_left:=can_left can_right:=can_right speed_percent:=5 auto_enable:=${auto_enable} recover_joint_limits:=${recover_limits} tcp_offset:='[0.276, 0.0, -0.0235, -1.5708, 0.0, -1.5708]'"
tmux set-option -t "${session}" remain-on-exit on
tmux new-window -d -t "${session}" -n cameras \
  "cd '${repo_root}'; source /opt/ros/humble/setup.bash; source '${ros_ws}/install/setup.bash'; export LD_LIBRARY_PATH=/home/work/.local/opt/realsense-2.59/opt/ros/humble/lib/x86_64-linux-gnu:\${LD_LIBRARY_PATH:-}; exec ros2 launch dual_nero_cameras all_cameras.launch.py"
tmux new-window -d -t "${session}" -n gripper \
  "cd '${repo_root}'; source /opt/ros/humble/setup.bash; source '${ros_ws}/install/setup.bash'; exec ros2 launch dual_nero_control dual_grippers.launch.py left_enabled:=false right_enabled:=true right_transport:=${gripper_transport} right_port:=${gripper_port} serial_baudrate:=${serial_baudrate} allow_motion:=${gripper_allow_motion} enable_motor:=${gripper_enable_motor} can_fd:=${can_fd} brs:=${brs} publish_tactile:=true parallel_gripper_width_mm:=90.0 motion_speed_percent:=${gripper_speed_percent} motion_force_percent:=${gripper_force_percent} motion_acceleration_percent:=${gripper_accel_percent} motion_deceleration_percent:=${gripper_decel_percent}"
tmux new-window -d -t "${session}" -n bridge \
  "cd '${repo_root}'; source /opt/ros/humble/setup.bash; source '${ros_ws}/install/setup.bash'; exec ros2 launch dual_nero_vla_bridge bimanual_vla_bridge.launch.py action_schema:=joint16 execution_mode:=dry_run allow_real_motion:=false gripper_enabled:=false allow_gripper_motion:=false left_gripper_present:=false left_gripper_hold_width_m:=0.09"

socket='/tmp/nero_bimanual_vla_bridge.sock'
ready=0
for _ in $(seq 1 60); do
  if tmux list-panes -s -t "${session}" -F '#{pane_dead}' 2>/dev/null | grep -q '^1$'; then
    echo "[error] a tmux window exited" >&2
    tmux list-windows -t "${session}" -F '#{window_index} #{window_name} dead=#{pane_dead}' >&2
    echo "tmux attach -t ${session}" >&2
    exit 1
  fi
  if [[ -S "${socket}" ]]; then
    if env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH \
        -u LD_LIBRARY_PATH -u ROS_DISTRO -u ROS_VERSION \
        -u ROS_PYTHON_VERSION "${HOME}/miniforge3/envs/lerobot/bin/python" - <<'PY'
from lerobot_robot_nero.bridge_client import BridgeClient
try:
    status = BridgeClient('/tmp/nero_bimanual_vla_bridge.sock').ping()
except Exception:
    raise SystemExit(1)
raise SystemExit(0 if status.get('state_ready') else 1)
PY
    then
      ready=1
      break
    fi
  fi
  sleep 1
done

if [[ "${ready}" -ne 1 ]]; then
  echo "[error] bridge did not become state_ready within 60s" >&2
  env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH \
      -u LD_LIBRARY_PATH -u ROS_DISTRO -u ROS_VERSION \
      -u ROS_PYTHON_VERSION "${HOME}/miniforge3/envs/lerobot/bin/python" - <<'PY' || true
from lerobot_robot_nero.bridge_client import BridgeClient
try:
    status = BridgeClient('/tmp/nero_bimanual_vla_bridge.sock').ping()
except Exception as exc:
    print(f'bridge ping failed: {exc}')
else:
    print(f"state_error: {status.get('state_error')}")
PY
  echo "Check right-arm 24 V, CAN cable, and run:" >&2
  echo "  ./deployment/scripts/check_nero_feedback.sh can_right" >&2
  echo "tmux attach -t ${session}" >&2
  exit 1
fi

echo "[check] right gripper feedback"
/usr/bin/python3 "${repo_root}/deployment/scripts/check_gripper_feedback.py" \
  --timeout 10 --sides right
echo "[check] camera frames"
/usr/bin/python3 "${repo_root}/deployment/scripts/check_camera_frames.py" \
  --timeout 10 --min-hz 8

env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH \
    -u LD_LIBRARY_PATH -u ROS_DISTRO -u ROS_VERSION \
    -u ROS_PYTHON_VERSION "${HOME}/miniforge3/envs/lerobot/bin/python" - <<'PY'
from lerobot_robot_nero.bridge_client import BridgeClient
status = BridgeClient('/tmp/nero_bimanual_vla_bridge.sock').ping()
print(
    'bridge ready: '
    f"state_ready={status.get('state_ready')} "
    f"schema={status.get('schema')} dry_run={status.get('dry_run')} "
    f"left_gripper_present={status.get('left_gripper_present')}"
)
PY

cat <<EOF
本地拖动示教环境已启动。
查看日志: tmux attach -t ${session}
窗口: 0=drivers 1=cameras 2=gripper 3=bridge
自动使能: ${auto_enable}
恢复限位: ${recover_limits}
教学模式恢复: ${recover_teaching}
夹爪允许命令: ${gripper_allow_motion}
夹爪启动使能: ${gripper_enable_motor}
夹爪速度/力度/加速/减速(%): ${gripper_speed_percent}/${gripper_force_percent}/${gripper_accel_percent}/${gripper_decel_percent}

下一步先使能并进入 freedrive，右侧示例：
  ros2 service call /right/control_enable std_srvs/srv/SetBool "{data: false}"
  ros2 service call /right/enable_agx_arm std_srvs/srv/SetBool "{data: true}"
  ros2 service call /right/set_freedrive std_srvs/srv/SetBool "{data: true}"

如果左臂也参与拖动，对 /left 执行同样三条命令。
然后运行 deployment/scripts/drag_teach_record.sh。
EOF
