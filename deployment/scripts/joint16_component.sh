#!/usr/bin/env bash
set -euo pipefail

component="${1:-}"
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
ros_ws="${repo_root}/ros2_ws"

if [[ -z "${component}" ]]; then
  echo "usage: $0 {drivers|cameras|grippers|moveit|bridge}" >&2
  exit 2
fi

set +u
source /opt/ros/humble/setup.bash
source "${ros_ws}/install/setup.bash"
set -u

cd "${repo_root}"

case "${component}" in
  drivers)
    exec ros2 launch dual_nero_control dual_nero_drivers.launch.py \
      can_left:=can_left can_right:=can_right \
      speed_percent:=5 auto_enable:=true \
      tcp_offset:='[0.276, 0.0, -0.0235, -1.5708, 0.0, -1.5708]'
    ;;
  cameras)
    export LD_LIBRARY_PATH="/home/work/.local/opt/realsense-2.59/opt/ros/humble/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
    exec ros2 launch dual_nero_cameras all_cameras.launch.py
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
        ;;
      *)
        echo "JOINT16_GRIPPER_BACKEND must be canfd or rs485, got: ${gripper_backend}" >&2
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
      serial_baudrate:="${serial_baudrate}" \
      can_fd:="${can_fd}" \
      brs:="${brs}" \
      parallel_gripper_width_mm:="${parallel_gripper_width_mm}"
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
      action_schema:=joint16 \
      execution_mode:=stream \
      allow_real_motion:=true \
      gripper_enabled:="${gripper_motion}" \
      allow_gripper_motion:="${gripper_motion}" \
      camera_scene_key:=base_0_rgb \
      camera_left_wrist_key:=left_wrist_0_rgb \
      camera_right_wrist_key:=right_wrist_0_rgb \
      left_gripper_present:="${left_gripper_present}" \
      left_gripper_hold_width_m:="${left_gripper_hold_width_m}" \
      max_joint_step_rad:=0.02 \
      max_gripper_step_m:=0.02 \
      stream_command_rate_hz:=50.0 \
      stream_feedback_timeout_sec:=0.75
    ;;
  *)
    echo "unknown component: ${component}" >&2
    exit 2
    ;;
esac
