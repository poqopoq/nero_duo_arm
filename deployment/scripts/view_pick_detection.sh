#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"

set +u
source /opt/ros/humble/setup.bash
source "${repo_root}/ros2_ws/install/setup.bash"
set -u

topic=/pick_flow/object_detection/debug
info="$(ros2 topic info "${topic}" 2>/dev/null || true)"
publishers="$(printf '%s\n' "${info}" | awk '/Publisher count:/ {print $3; exit}')"
if [[ -z "${publishers}" || "${publishers}" == "0" ]]; then
  cat >&2 <<MSG
No publisher for ${topic}.

Start the pick-flow stack first:
  ros2 launch dual_nero_pick_flow pick_flow.launch.py \\
    side:=right dry_run:=true enable_motion:=false target_force_n:=1.5

Then run this viewer again.
MSG
  exit 2
fi

# ROS 2 Humble on this machine is built for /usr/bin/python3 (3.10).
# The active Conda environment provides Python 3.14 and cannot load rclpy.
exec /usr/bin/python3 \
  /opt/ros/humble/lib/rqt_image_view/rqt_image_view \
  "${topic}"
