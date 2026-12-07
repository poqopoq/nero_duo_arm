#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
runtime_env="${NERO_RUNTIME_ENV:-${repo_root}/deployment/config/runtime/deploy.env}"
if [[ -f "${runtime_env}" ]]; then
  # shellcheck disable=SC1090
  source "${runtime_env}"
fi
session="${JOINT16_TMUX_SESSION:-joint16}"
component="${repo_root}/deployment/scripts/joint16_component.sh"
gripper_motion="${JOINT16_GRIPPER_MOTION:-false}"
gripper_allow_motion="${JOINT16_GRIPPER_ALLOW_MOTION:-${gripper_motion}}"
gripper_enable_motor="${JOINT16_GRIPPER_ENABLE_MOTOR:-${gripper_motion}}"
gripper_backend="${JOINT16_GRIPPER_BACKEND:-canfd}"
left_gripper_present="${JOINT16_LEFT_GRIPPER_PRESENT:-true}"
right_gripper_present="${JOINT16_RIGHT_GRIPPER_PRESENT:-true}"
left_gripper_hold_width_m="${JOINT16_LEFT_GRIPPER_HOLD_WIDTH_M:-0.09}"
joint_velocity_limits="${JOINT16_JOINT_VELOCITY_LIMITS:-0.6,0.6,0.6,0.6,0.6,0.6,0.6}"
joint_acceleration_limits="${JOINT16_JOINT_ACCELERATION_LIMITS:-1.0,1.0,1.0,1.0,1.0,1.0,1.0}"
reference_velocity_limits="${JOINT16_REFERENCE_VELOCITY_LIMITS:-0.6,0.6,0.6,0.6,0.6,0.6,0.6}"
reference_acceleration_limits="${JOINT16_REFERENCE_ACCELERATION_LIMITS:-1.0,1.0,1.0,1.0,1.0,1.0,1.0}"
reference_jerk_limits="${JOINT16_REFERENCE_JERK_LIMITS:-40.0,40.0,40.0,40.0,40.0,40.0,40.0}"
reference_target_deadband_rad="${JOINT16_REFERENCE_DEADBAND_RAD:-0.001}"
tracking_error_filter_tau_sec="${JOINT16_TRACKING_ERROR_FILTER_TAU_SEC:-0.10}"
driver_speed_percent="${JOINT16_DRIVER_SPEED_PERCENT:-40}"
gripper_max_m="${JOINT16_GRIPPER_MAX_M:-0.12}"
gripper_tactile_enabled="${JOINT16_GRIPPER_TACTILE_ENABLED:-false}"
gripper_tactile_rate="${JOINT16_GRIPPER_TACTILE_RATE:-1000.0}"
action_schema="${JOINT16_ACTION_SCHEMA:-joint16}"
scene_camera_key="${JOINT16_SCENE_CAMERA_KEY:-base_0_rgb}"
left_wrist_camera_key="${JOINT16_LEFT_WRIST_CAMERA_KEY:-left_wrist_0_rgb}"
right_wrist_camera_key="${JOINT16_RIGHT_WRIST_CAMERA_KEY:-right_wrist_0_rgb}"
rs485_port="${JOINT16_RS485_PORT:-/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BH00URZP-if00-port0}"
socket="/tmp/nero_bimanual_vla_bridge.sock"
active_pattern='[d]ual_nero_drivers.launch.py|[a]ll_cameras.launch.py|[d]ual_grippers.launch.py|[m]oveit_execution.launch.py|[b]imanual_vla_bridge.launch.py|[a]gx_arm_ctrl_single_node|[l]eft_gripper_node|[r]ight_gripper_node|[m]ove_group|[d]ual_nero_trajectory_bridge|[b]imanual_vla_bridge|[l]erobot.scripts.lerobot_rollout'

for setting in \
  "JOINT16_GRIPPER_MOTION=${gripper_motion}" \
  "JOINT16_GRIPPER_ALLOW_MOTION=${gripper_allow_motion}" \
  "JOINT16_GRIPPER_ENABLE_MOTOR=${gripper_enable_motor}" \
  "JOINT16_LEFT_GRIPPER_PRESENT=${left_gripper_present}" \
  "JOINT16_RIGHT_GRIPPER_PRESENT=${right_gripper_present}"; do
  case "${setting#*=}" in
    true|false) ;;
    *)
      echo "${setting%%=*} must be true or false, got: ${setting#*=}" >&2
      exit 2
      ;;
  esac
done
case "${gripper_backend}" in
  canfd|socketcan|rs485) ;;
  *)
    echo "JOINT16_GRIPPER_BACKEND must be canfd, socketcan or rs485, got: ${gripper_backend}" >&2
    exit 2
    ;;
esac
if [[ "${gripper_enable_motor}" == true && "${gripper_allow_motion}" != true ]]; then
  echo "JOINT16_GRIPPER_ENABLE_MOTOR=true requires JOINT16_GRIPPER_ALLOW_MOTION=true" >&2
  exit 2
fi

command -v tmux >/dev/null || {
  echo "缺少 tmux" >&2
  exit 1
}

set +u
source /opt/ros/humble/setup.bash
source "${repo_root}/ros2_ws/install/setup.bash"
set -u

if tmux has-session -t "${session}" 2>/dev/null; then
  if tmux list-panes -s -t "${session}" -F '#{pane_dead}' | grep -q '^0$'; then
    echo "tmux 会话已存在且仍有活动进程: ${session}" >&2
    echo "tmux attach -t ${session}" >&2
    exit 1
  fi
  echo "tmux 会话 ${session} 只剩已退出窗口，清理后重新启动"
  tmux kill-session -t "${session}"
fi

if pgrep -f "${active_pattern}" >/dev/null; then
  echo "已有本地节点在运行，禁止重复启动。当前进程:" >&2
  pgrep -af "${active_pattern}" >&2
  exit 1
fi

if [[ "${gripper_backend}" == socketcan ]]; then
  gripper_can_interfaces=()
  [[ "${left_gripper_present}" == true ]] && \
    gripper_can_interfaces+=("${JOINT16_LEFT_GRIPPER_CAN_INTERFACE:-can0}")
  [[ "${right_gripper_present}" == true ]] && \
    gripper_can_interfaces+=("${JOINT16_RIGHT_GRIPPER_CAN_INTERFACE:-can1}")
  for iface in "${gripper_can_interfaces[@]}"; do
    if ! ip link show "${iface}" >/dev/null 2>&1; then
      echo "SocketCAN gripper interface not found: ${iface}" >&2
      exit 1
    fi
    sudo "${repo_root}/deployment/scripts/enable_canfd.sh" \
      "${iface}" 1000000 5000000
  done
fi

for iface in can_left can_right; do
  if ! ip link show "${iface}" >/dev/null 2>&1; then
    echo "CAN 接口不存在: ${iface}" >&2
    exit 1
  fi
  if ! ip -details link show "${iface}" | grep -q 'state UP'; then
    echo "启用 ${iface} ..."
    sudo "${repo_root}/deployment/scripts/enable_can.sh" "${iface}" 1000000
  fi
done

tmux new-session -d -s "${session}" -n drivers \
  "env JOINT16_DRIVER_SPEED_PERCENT=${driver_speed_percent} JOINT16_JOINT_VELOCITY_LIMITS=${joint_velocity_limits} JOINT16_JOINT_ACCELERATION_LIMITS=${joint_acceleration_limits} ${component} drivers"
tmux set-option -t "${session}" remain-on-exit on
tmux new-window -d -t "${session}" -n cameras "${component} cameras"
tmux new-window -d -t "${session}" -n grippers \
  "env JOINT16_GRIPPER_ALLOW_MOTION=${gripper_allow_motion} JOINT16_GRIPPER_ENABLE_MOTOR=${gripper_enable_motor} JOINT16_GRIPPER_BACKEND=${gripper_backend} JOINT16_LEFT_GRIPPER_PRESENT=${left_gripper_present} JOINT16_RIGHT_GRIPPER_PRESENT=${right_gripper_present} JOINT16_GRIPPER_TACTILE_ENABLED=${gripper_tactile_enabled} JOINT16_GRIPPER_TACTILE_RATE=${gripper_tactile_rate} JOINT16_RS485_PORT=${rs485_port} ${component} grippers"
tmux new-window -d -t "${session}" -n moveit "${component} moveit"
tmux new-window -d -t "${session}" -n bridge \
  "env JOINT16_ACTION_SCHEMA=${action_schema} JOINT16_SCENE_CAMERA_KEY=${scene_camera_key} JOINT16_LEFT_WRIST_CAMERA_KEY=${left_wrist_camera_key} JOINT16_RIGHT_WRIST_CAMERA_KEY=${right_wrist_camera_key} JOINT16_GRIPPER_MOTION=${gripper_motion} JOINT16_LEFT_GRIPPER_PRESENT=${left_gripper_present} JOINT16_LEFT_GRIPPER_HOLD_WIDTH_M=${left_gripper_hold_width_m} JOINT16_GRIPPER_MAX_M=${gripper_max_m} JOINT16_REFERENCE_VELOCITY_LIMITS=${reference_velocity_limits} JOINT16_REFERENCE_ACCELERATION_LIMITS=${reference_acceleration_limits} JOINT16_REFERENCE_JERK_LIMITS=${reference_jerk_limits} JOINT16_REFERENCE_DEADBAND_RAD=${reference_target_deadband_rad} JOINT16_MAX_JOINT_STEP_RAD=${JOINT16_MAX_JOINT_STEP_RAD:-0.02} JOINT16_TRACKING_ERROR_FILTER_TAU_SEC=${tracking_error_filter_tau_sec} ${component} bridge"

socket_ready=0
moveit_ready=0
for _ in $(seq 1 60); do
  [[ -S "${socket}" ]] && socket_ready=1
  if ros2 action list 2>/dev/null | grep -qx '/move_action'; then
    moveit_ready=1
  fi
  [[ "${socket_ready}" -eq 1 && "${moveit_ready}" -eq 1 ]] && break
  if tmux list-panes -s -t "${session}" -F '#{pane_dead}' | grep -q '^1$'; then
    break
  fi
  sleep 1
done

if tmux list-panes -s -t "${session}" -F '#{pane_dead}' | grep -q '^1$'; then
  echo "tmux 有窗口异常退出，未继续等待。当前窗口:" >&2
  tmux list-windows -t "${session}" -F '#{window_index} #{window_name} dead=#{pane_dead}' >&2
  echo "tmux attach -t ${session}" >&2
  exit 1
fi

if [[ "${socket_ready}" -ne 1 ]]; then
  echo "bridge socket 未创建，请检查:" >&2
  echo "tmux attach -t ${session}" >&2
  exit 1
fi

if [[ "${moveit_ready}" -ne 1 ]]; then
  echo "MoveIt /move_action 在 60 秒内未就绪，检查窗口 3=moveit:" >&2
  echo "tmux attach -t ${session}" >&2
  exit 1
fi

if [[ "${right_gripper_present}" == true ]]; then
  feedback_sides="right"
  if [[ "${left_gripper_present}" == true ]]; then
    feedback_sides="left,right"
  fi
  /usr/bin/python3 "${repo_root}/deployment/scripts/check_gripper_feedback.py" \
    --timeout 10 --sides "${feedback_sides}" || {
    echo "夹爪反馈预检失败，本地节点继续运行，修复硬件后重试。" >&2
    echo "tmux attach -t ${session}" >&2
    exit 1
  }
fi
/usr/bin/python3 "${repo_root}/deployment/scripts/check_camera_frames.py" \
  --timeout 10 --min-hz 8 || {
  echo "相机反馈预检失败，本地节点继续运行，修复相机后重试。" >&2
  echo "tmux attach -t ${session}" >&2
  exit 1
}

echo "本地节点已启动"
echo "查看日志: tmux attach -t ${session}"
echo "窗口: 0=drivers 1=cameras 2=grippers 3=moveit 4=bridge"
echo "夹爪: backend=${gripper_backend} left_present=${left_gripper_present} right_present=${right_gripper_present} tactile=${gripper_tactile_enabled}@${gripper_tactile_rate}Hz"
if [[ "${gripper_backend}" == socketcan ]]; then
  echo "夹爪 SocketCAN: left=${JOINT16_LEFT_GRIPPER_CAN_INTERFACE:-can0} right=${JOINT16_RIGHT_GRIPPER_CAN_INTERFACE:-can1}"
fi
if [[ "${gripper_backend}" == rs485 ]]; then
  echo "RS485: ${rs485_port}"
fi
echo "夹爪: allow_motion=${gripper_allow_motion} enable_motor=${gripper_enable_motor}, bridge_gripper=${gripper_motion}"
echo "接口: action_schema=${action_schema}; cameras=${scene_camera_key}/${left_wrist_camera_key}/${right_wrist_camera_key}"
echo "驱动速度: speed_percent=${driver_speed_percent}; gripper_max_m=${gripper_max_m}"
echo "执行层: driver v/a=${joint_velocity_limits}/${joint_acceleration_limits}; reference v/a/j=${reference_velocity_limits}/${reference_acceleration_limits}/${reference_jerk_limits}; deadband=${reference_target_deadband_rad}"
echo "下一步: ./deployment/scripts/joint16_move_home.sh"
