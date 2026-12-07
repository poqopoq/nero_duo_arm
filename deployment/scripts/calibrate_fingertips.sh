#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"

set +u
source /opt/ros/humble/setup.bash
source "${repo_root}/ros2_ws/install/setup.bash"
set -u

install_prefix="$(ros2 pkg prefix dual_nero_adaptive_grasp)"
exec /usr/bin/python3 \
  "${install_prefix}/lib/dual_nero_adaptive_grasp/calibrate_fingertips" \
  "$@"
