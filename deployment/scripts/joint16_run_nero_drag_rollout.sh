#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
server_config="${JOINT16_SERVER_CONFIG:-${repo_root}/deployment/config/server_nero_drag_joint16_rtc.yaml}"
lerobot_python="${LEROBOT_PYTHON:-/home/work/miniforge3/envs/lerobot/bin/python}"

[[ -f "${server_config}" ]] || {
  echo "deployment config not found: ${server_config}" >&2
  exit 1
}

read -r configured_deployment configured_rtc_mode < <("${lerobot_python}" -c '
import sys, yaml
cfg = yaml.safe_load(open(sys.argv[1]))
print(cfg["deployment"], cfg["execution"].get("rtc", {}).get("mode", "guided"))
' "${server_config}")

case "${configured_rtc_mode}" in
  trained) default_mode="rtc_trained" ;;
  guided) default_mode="rtc_guided" ;;
  *)
    echo "unsupported RTC mode in ${server_config}: ${configured_rtc_mode}" >&2
    exit 2
    ;;
esac

export JOINT16_SERVER_CONFIG="${server_config}"
export JOINT16_DEPLOYMENT="${JOINT16_DEPLOYMENT:-${configured_deployment}}"
export JOINT16_INFERENCE_MODE="${JOINT16_INFERENCE_MODE:-${default_mode}}"
export JOINT16_TASK="${JOINT16_TASK:-pick up the bottle and place it in the white box}"

exec "${repo_root}/deployment/scripts/joint16_run_rollout.sh"
