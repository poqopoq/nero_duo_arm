#!/usr/bin/env bash
set -euo pipefail

component="${1:-}"
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
ros_ws="${repo_root}/ros2_ws"
joint_velocity_limits="${JOINT16_JOINT_VELOCITY_LIMITS:-0.6,0.6,0.6,0.6,0.6,0.6,0.6}"
joint_acceleration_limits="${JOINT16_JOINT_ACCELERATION_LIMITS:-1.0,1.0,1.0,1.0,1.0,1.0,1.0}"
reference_velocity_limits="${JOINT16_REFERENCE_VELOCITY_LIMITS:-0.6,0.6,0.6,0.6,0.6,0.6,0.6}"
reference_acceleration_limits="${JOINT16_REFERENCE_ACCELERATION_LIMITS:-1.0,1.0,1.0,1.0,1.0,1.0,1.0}"
reference_jerk_limits="${JOINT16_REFERENCE_JERK_LIMITS:-40.0,40.0,40.0,40.0,40.0,40.0,40.0}"
reference_target_deadband_rad="${JOINT16_REFERENCE_DEADBAND_RAD:-0.001}"
max_joint_step_rad="${JOINT16_MAX_JOINT_STEP_RAD:-0.02}"
driver_speed_percent="${JOINT16_DRIVER_SPEED_PERCENT:-40}"
gripper_max_m="${JOINT16_GRIPPER_MAX_M:-0.12}"
gripper_feedback_timeout_sec="${JOINT16_GRIPPER_FEEDBACK_TIMEOUT_SEC:-1.5}"
tracking_error_filter_tau_sec="${JOINT16_TRACKING_ERROR_FILTER_TAU_SEC:-0.10}"
gripper_tactile_enabled="${JOINT16_GRIPPER_TACTILE_ENABLED:-false}"
gripper_tactile_rate="${JOINT16_GRIPPER_TACTILE_RATE:-1000.0}"
camera_wrist_depth_enabled="${JOINT16_CAMERA_WRIST_DEPTH_ENABLED:-true}"
action_schema="${JOINT16_ACTION_SCHEMA:-joint16}"
scene_camera_key="${JOINT16_SCENE_CAMERA_KEY:-base_0_rgb}"
left_wrist_camera_key="${JOINT16_LEFT_WRIST_CAMERA_KEY:-left_wrist_0_rgb}"
right_wrist_camera_key="${JOINT16_RIGHT_WRIST_CAMERA_KEY:-right_wrist_0_rgb}"

if [[ -z "${component}" ]]; then
  echo "usage: $0 {drivers|cameras|grippers|moveit|bridge}" >&2
  exit 2
fi

set +u
source /opt/ros/humble/setup.bash
source "${ros_ws}/install/setup.bash"
set -u

cd "${repo_root}"

if [[ ! "${driver_speed_percent}" =~ ^[0-9]+$ ]] || \
   (( driver_speed_percent < 1 || driver_speed_percent > 100 )); then
  echo "JOINT16_DRIVER_SPEED_PERCENT must be 1..100, got: ${driver_speed_percent}" >&2
  exit 2
fi
if ! awk -v value="${gripper_max_m}" 'BEGIN { exit !(value + 0 > 0) }'; then
  echo "JOINT16_GRIPPER_MAX_M must be positive, got: ${gripper_max_m}" >&2
  exit 2
fi
if ! awk -v value="${max_joint_step_rad}" 'BEGIN { exit !(value + 0 > 0) }'; then
  echo "JOINT16_MAX_JOINT_STEP_RAD must be positive, got: ${max_joint_step_rad}" >&2
  exit 2
fi
case "${action_schema}" in
  joint16|rot6d20|axis_angle14) ;;
  *)
    echo "JOINT16_ACTION_SCHEMA must be joint16, rot6d20 or axis_angle14, got: ${action_schema}" >&2
    exit 2
    ;;
esac
case "${gripper_tactile_enabled}" in
  true|false) ;;
  *)
    echo "JOINT16_GRIPPER_TACTILE_ENABLED must be true or false, got: ${gripper_tactile_enabled}" >&2
    exit 2
    ;;
esac
if ! awk -v value="${gripper_tactile_rate}" 'BEGIN { exit !(value + 0 > 0) }'; then
  echo "JOINT16_GRIPPER_TACTILE_RATE must be positive, got: ${gripper_tactile_rate}" >&2
  exit 2
fi
case "${camera_wrist_depth_enabled}" in
  true|false) ;;
  *)
    echo "JOINT16_CAMERA_WRIST_DEPTH_ENABLED must be true or false, got: ${camera_wrist_depth_enabled}" >&2
    exit 2
    ;;
esac

case "${component}" in
  drivers)
    exec ros2 launch dual_nero_control dual_nero_drivers.launch.py \
      can_left:=can_left can_right:=can_right \
      speed_percent:=${driver_speed_percent} auto_enable:=true \
      joint_velocity_limits:="${joint_velocity_limits}" \
      joint_acceleration_limits:="${joint_acceleration_limits}" \
      tcp_offset:='[0.276, 0.0, -0.0235, -1.5708, 0.0, -1.5708]'
    ;;
  cameras)
    export LD_LIBRARY_PATH="/home/work/.local/opt/realsense-2.59/opt/ros/humble/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
    exec ros2 launch dual_nero_cameras all_cameras.launch.py \
      enable_wrist_depth:=${camera_wrist_depth_enabled}
    ;;
  grippers)
    gripper_allow_motion="${JOINT16_GRIPPER_ALLOW_MOTION:-false}"
    gripper_enable_motor="${JOINT16_GRIPPER_ENABLE_MOTOR:-false}"
    gripper_backend="${JOINT16_GRIPPER_BACKEND:-canfd}"
    left_gripper_present="${JOINT16_LEFT_GRIPPER_PRESENT:-true}"
    right_gripper_present="${JOINT16_RIGHT_GRIPPER_PRESENT:-true}"
    rs485_port="${JOINT16_RS485_PORT:-/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BH00URZP-if00-port0}"
    case "${gripper_allow_motion}" in
      true|false) ;;
      *)
        echo "JOINT16_GRIPPER_ALLOW_MOTION must be true or false, got: ${gripper_allow_motion}" >&2
        exit 2
        ;;
    esac
    case "${gripper_enable_motor}" in
      true|false) ;;
      *)
        echo "JOINT16_GRIPPER_ENABLE_MOTOR must be true or false, got: ${gripper_enable_motor}" >&2
        exit 2
        ;;
    esac
    for setting in \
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
      canfd)
        left_enabled="${left_gripper_present}"
        right_enabled="${right_gripper_present}"
        left_transport="zqwl"
        right_transport="zqwl"
        left_port="/dev/serial/by-id/usb-ZQWL-CANFD_ZQWL-CANFD_6A646D9E210A-if00"
        right_port="/dev/serial/by-id/usb-ZQWL-CANFD_ZQWL-CANFD_6A649697220A-if00"
        serial_baudrate="921600"
        can_fd="true"
        brs="true"
        parallel_gripper_width_mm="120.0"
        left_can_interface="${JOINT16_LEFT_GRIPPER_CAN_INTERFACE:-can0}"
        right_can_interface="${JOINT16_RIGHT_GRIPPER_CAN_INTERFACE:-can1}"
        ;;
      socketcan)
        left_enabled="${left_gripper_present}"
        right_enabled="${right_gripper_present}"
        left_transport="socketcan"
        right_transport="socketcan"
        left_can_interface="${JOINT16_LEFT_GRIPPER_CAN_INTERFACE:-can0}"
        right_can_interface="${JOINT16_RIGHT_GRIPPER_CAN_INTERFACE:-can1}"
        left_port=""
        right_port=""
        serial_baudrate="921600"
        can_fd="true"
        brs="true"
        parallel_gripper_width_mm="120.0"
        ;;
      rs485)
        left_enabled="false"
        right_enabled="${right_gripper_present}"
        left_transport="rs485"
        right_transport="rs485"
        left_port="${rs485_port}"
        right_port="${rs485_port}"
        serial_baudrate="460800"
        can_fd="false"
        brs="false"
        parallel_gripper_width_mm="90.0"
        left_can_interface="${JOINT16_LEFT_GRIPPER_CAN_INTERFACE:-can0}"
        right_can_interface="${JOINT16_RIGHT_GRIPPER_CAN_INTERFACE:-can1}"
        ;;
      *)
        echo "JOINT16_GRIPPER_BACKEND must be canfd, socketcan or rs485, got: ${gripper_backend}" >&2
        exit 2
        ;;
    esac
    exec ros2 launch dual_nero_control dual_grippers.launch.py \
      allow_motion:="${gripper_allow_motion}" \
      enable_motor:="${gripper_enable_motor}" \
      left_enabled:="${left_enabled}" \
      right_enabled:="${right_enabled}" \
      left_transport:="${left_transport}" \
      right_transport:="${right_transport}" \
      left_port:="${left_port}" \
      right_port:="${right_port}" \
      left_can_interface:="${left_can_interface}" \
      right_can_interface:="${right_can_interface}" \
      serial_baudrate:="${serial_baudrate}" \
      can_fd:="${can_fd}" \
      brs:="${brs}" \
      parallel_gripper_width_mm:="${parallel_gripper_width_mm}" \
      publish_tactile:="${gripper_tactile_enabled}" \
      tactile_rate:="${gripper_tactile_rate}"
    ;;
  moveit)
    exec ros2 launch dual_nero_moveit_config moveit_execution.launch.py \
      dry_run:=false rviz:=false
    ;;
  bridge)
    gripper_motion="${JOINT16_GRIPPER_MOTION:-false}"
    left_gripper_present="${JOINT16_LEFT_GRIPPER_PRESENT:-true}"
    left_gripper_hold_width_m="${JOINT16_LEFT_GRIPPER_HOLD_WIDTH_M:-0.09}"
    case "${gripper_motion}" in
      true|false) ;;
      *)
        echo "JOINT16_GRIPPER_MOTION must be true or false, got: ${gripper_motion}" >&2
        exit 2
        ;;
    esac
    case "${left_gripper_present}" in
      true|false) ;;
      *)
        echo "JOINT16_LEFT_GRIPPER_PRESENT must be true or false, got: ${left_gripper_present}" >&2
        exit 2
        ;;
    esac
    exec ros2 launch dual_nero_vla_bridge bimanual_vla_bridge.launch.py \
      action_schema:="${action_schema}" \
      execution_mode:=stream \
      allow_real_motion:=true \
      gripper_enabled:="${gripper_motion}" \
      allow_gripper_motion:="${gripper_motion}" \
      camera_scene_key:="${scene_camera_key}" \
      camera_left_wrist_key:="${left_wrist_camera_key}" \
      camera_right_wrist_key:="${right_wrist_camera_key}" \
      left_gripper_present:="${left_gripper_present}" \
      left_gripper_hold_width_m:="${left_gripper_hold_width_m}" \
      gripper_max_m:="${gripper_max_m}" \
      gripper_feedback_timeout_sec:="${gripper_feedback_timeout_sec}" \
      max_joint_step_rad:="${max_joint_step_rad}" \
      max_gripper_step_m:=0.02 \
      stream_command_rate_hz:=150.0 \
      stream_feedback_timeout_sec:=0.75 \
      reference_shaper_enabled:=true \
      reference_velocity_limits:="${reference_velocity_limits}" \
      reference_acceleration_limits:="${reference_acceleration_limits}" \
      reference_jerk_limits:="${reference_jerk_limits}" \
      reference_blend_sec:=0.02 \
      tracking_error_slow_rad:=0.10 \
      tracking_error_high_rad:=0.35 \
      tracking_error_min_velocity_scale:=0.15 \
      tracking_error_filter_tau_sec:="${tracking_error_filter_tau_sec}" \
      reference_target_deadband_rad:="${reference_target_deadband_rad}" \
      action_stale_timeout_sec:=0.25
    ;;
  *)
    echo "unknown component: ${component}" >&2
    exit 2
    ;;
esac
