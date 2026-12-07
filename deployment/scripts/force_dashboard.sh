#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
side="${1:-right}"
port="${2:-8090}"
face_a_label="${3:-右指 A}"
face_b_label="${4:-左指 B}"

set +u
source /opt/ros/humble/setup.bash
source "${repo_root}/ros2_ws/install/setup.bash"
set -u

install_prefix="$(ros2 pkg prefix dual_nero_adaptive_grasp)"
exec /usr/bin/python3 \
  "${install_prefix}/lib/dual_nero_adaptive_grasp/force_dashboard" \
  --ros-args \
  -p "side:=${side}" \
  -p "port:=${port}" \
  -p "face_a_label:=${face_a_label}" \
  -p "face_b_label:=${face_b_label}"
