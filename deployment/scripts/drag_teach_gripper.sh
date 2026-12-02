#!/usr/bin/env bash
# Manually command the right OP3 gripper while a drag-teaching dataset is recorded.
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
side="${DRAG_TEACH_GRIPPER_SIDE:-right}"
command="${1:-}"

set +u
source /opt/ros/humble/setup.bash
source "${repo_root}/ros2_ws/install/setup.bash"
set -u

case "${command}" in
  open) value=0 ;;
  close) value=1000 ;;
  position)
    value="${2:-}"
    [[ "${value}" =~ ^[0-9]+$ ]] || { echo "position requires an integer 0..1000" >&2; exit 2; }
    ;;
  *)
    echo "usage: $0 {open|close|position <0..1000>}" >&2
    exit 2
    ;;
esac
if (( value < 0 || value > 1000 )); then
  echo "position must be in 0..1000 (0=open, 1000=closed)" >&2
  exit 2
fi

ros2 topic pub --once "/${side}_gripper/position_cmd" std_msgs/msg/Int32 "{data: ${value}}"
