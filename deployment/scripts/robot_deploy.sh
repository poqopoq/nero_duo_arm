#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
config_path="${NERO_DEPLOY_CONFIG:-${repo_root}/deployment/config/robot_deploy.yaml}"
runtime_dir="${NERO_DEPLOY_RUNTIME_DIR:-${repo_root}/deployment/config/runtime}"
runtime_env="${runtime_dir}/deploy.env"
assume_yes=false
command="${1:-start}"
if [[ "${command}" == "--yes" ]]; then
  assume_yes=true
  command="${2:-start}"
elif [[ "${2:-}" == "--yes" ]]; then
  assume_yes=true
fi

fail() {
  echo "ERROR: $*" >&2
  exit 1
}

prepare() {
  /usr/bin/python3 "${repo_root}/deployment/scripts/prepare_robot_deploy.py" \
    --config "${config_path}" \
    --output-dir "${runtime_dir}"
  [[ -f "${runtime_env}" ]] || fail "runtime env was not generated: ${runtime_env}"
  # shellcheck disable=SC1090
  source "${runtime_env}"
  export JOINT16_KEEP_SERVER_TUNNEL=true
  export JOINT16_START_WEBAPP=true
  export JOINT16_ASSUME_YES="${JOINT16_ASSUME_YES:-${assume_yes}}"
}

ssh_target() {
  printf '%s@%s' "${JOINT16_SERVER_USER}" "${JOINT16_SERVER_HOST}"
}

ssh_control_check() {
  ssh -S "${NERO_SSH_CONTROL_PATH:-${NERO_CONTROL_SOCKET:-/tmp/nero_deploy_ssh}}" \
    -O check "$(ssh_target)" >/dev/null 2>&1
}

ensure_ssh_control() {
  local control="${NERO_SSH_CONTROL_PATH:-${NERO_CONTROL_SOCKET:-/tmp/nero_deploy_ssh}}"
  local target
  target="$(ssh_target)"
  if ssh -S "${control}" -O check "${target}" >/dev/null 2>&1; then
    return 0
  fi
  if ss -ltn | grep -q ":${JOINT16_SERVER_PORT} "; then
    fail "local port ${JOINT16_SERVER_PORT} is occupied; run './deployment/scripts/robot_deploy.sh stop' first"
  fi
  echo "Establishing SSH tunnel; enter the server password if prompted..."
  ssh -M -S "${control}" -fN \
    -o ExitOnForwardFailure=yes \
    -o ServerAliveInterval=30 \
    -o ServerAliveCountMax=3 \
    -L "${JOINT16_SERVER_PORT}:127.0.0.1:${JOINT16_SERVER_PORT}" \
    "${target}"
}

sync_server_config() {
  local control="${NERO_SSH_CONTROL_PATH:-/tmp/nero_deploy_ssh}"
  local target
  target="$(ssh_target)"
  scp -q -o ControlPath="${control}" \
    "${NERO_RUNTIME_SERVER_CONFIG}" \
    "${target}:${JOINT16_SERVER_REPO}/deployment/config/runtime_server.yaml"
  # The server-side wrapper and compatibility helpers are small; keep them in
  # lockstep with the control machine so a clean config does not depend on a
  # manually updated remote checkout.
  scp -q -o ControlPath="${control}" \
    "${repo_root}/deployment/scripts/joint16_start_server.sh" \
    "${repo_root}/deployment/scripts/patch_lerobot_pi05_checkpoint_compat.py" \
    "${repo_root}/deployment/scripts/prepare_pi05_remote_checkpoint.py" \
    "${target}:${JOINT16_SERVER_REPO}/deployment/scripts/"
}

start_remote_server() {
  local control="${NERO_SSH_CONTROL_PATH:-/tmp/nero_deploy_ssh}"
  local target
  target="$(ssh_target)"
  local config_hash
  config_hash="$(sha256sum "${NERO_RUNTIME_SERVER_CONFIG}" | awk '{print $1}')"
  if ssh -S "${control}" "${target}" "
    test -f /tmp/nero_policy_server.config.sha256 &&
    grep -qx '${config_hash}' /tmp/nero_policy_server.config.sha256 &&
    pgrep -f '[l]erobot_policy_server' >/dev/null 2>&1 &&
    grep -q 'Policy server ready' /tmp/nero_policy_server.log 2>/dev/null
  "; then
    echo "Remote policy server is already ready for this config; reusing it."
    return 0
  fi
  # The GPU host may not have tmux. Use a detached nohup process with a PID
  # and log file so startup remains fully controlled from the robot PC.
  ssh -S "${control}" "${target}" "
    set -e
    cd '${JOINT16_SERVER_REPO}'
    chmod +x deployment/scripts/joint16_start_server.sh
    if [ -f /tmp/nero_policy_server.pid ]; then
      kill \$(cat /tmp/nero_policy_server.pid) 2>/dev/null || true
    fi
    pkill -f '[l]erobot_policy_server' 2>/dev/null || true
    sleep 1
    nohup env JOINT16_SERVER_CONFIG=deployment/config/runtime_server.yaml \
      ./deployment/scripts/joint16_start_server.sh \
      > /tmp/nero_policy_server.log 2>&1 < /dev/null &
    echo \$! > /tmp/nero_policy_server.pid
    echo '${config_hash}' > /tmp/nero_policy_server.config.sha256
  "
  local ready=0
  for _ in $(seq 1 120); do
    if ssh -S "${control}" "${target}" \
      "grep -q 'Policy server ready' /tmp/nero_policy_server.log 2>/dev/null"; then
      ready=1
      break
    fi
    sleep 1
  done
  if [[ "${ready}" -ne 1 ]]; then
    echo "Remote server log:" >&2
    ssh -S "${control}" "${target}" \
      "tail -n 120 /tmp/nero_policy_server.log 2>/dev/null" >&2 || true
    fail "policy server did not become ready; read log with: ssh -S ${control} $(ssh_target) 'tail -f /tmp/nero_policy_server.log'"
  fi
}

start_local_stack() {
  "${repo_root}/deployment/scripts/joint16_restart_local.sh"
}

stop_remote() {
  local control="${NERO_SSH_CONTROL_PATH:-/tmp/nero_deploy_ssh}"
  local target
  target="$(ssh_target)"
  if ssh -S "${control}" -O check "${target}" >/dev/null 2>&1; then
    ssh -S "${control}" "${target}" "
      if [ -f /tmp/nero_policy_server.pid ]; then
        kill \$(cat /tmp/nero_policy_server.pid) 2>/dev/null || true
        rm -f /tmp/nero_policy_server.pid /tmp/nero_policy_server.config.sha256
      fi
      pkill -f '[l]erobot_policy_server' 2>/dev/null || true
    " || true
    ssh -S "${control}" -O exit "${target}" >/dev/null 2>&1 || true
  fi
}

stop_local() {
  local port="${JOINT16_WEBAPP_PORT:-8080}"
  curl -fsS -X POST "http://127.0.0.1:${port}/api/inference/stop" \
    -H 'Content-Type: application/json' -d '{}' >/dev/null 2>&1 || true
  tmux kill-session -t "${JOINT16_TMUX_SESSION:-joint16}" 2>/dev/null || true
  pkill -TERM -f '[w]ebapp.launch.py' 2>/dev/null || true
  pkill -TERM -f '[d]ual_nero_webapp' 2>/dev/null || true
  pkill -TERM -f '[b]imanual_vla_bridge.launch.py' 2>/dev/null || true
  pkill -TERM -f '[d]ual_nero_bimanual_vla_bridge' 2>/dev/null || true
  pkill -TERM -f '[m]oveit_execution.launch.py' 2>/dev/null || true
  pkill -TERM -f '[m]ove_group' 2>/dev/null || true
  pkill -TERM -f '[d]ual_nero_trajectory_bridge' 2>/dev/null || true
  pkill -TERM -f '[d]ual_grippers.launch.py' 2>/dev/null || true
  pkill -TERM -f '[r]ight_gripper_node' 2>/dev/null || true
  pkill -TERM -f '[l]eft_gripper_node' 2>/dev/null || true
  pkill -TERM -f '[a]ll_cameras.launch.py' 2>/dev/null || true
  pkill -TERM -f '[r]ealsense2_camera' 2>/dev/null || true
  pkill -TERM -f '[d]ual_nero_drivers.launch.py' 2>/dev/null || true
  pkill -TERM -f '[a]gx_arm_ctrl_single' 2>/dev/null || true
  pkill -TERM -f '[s]sh .*7447:127.0.0.1:7447' 2>/dev/null || true
  rm -f /tmp/nero_bimanual_vla_bridge.sock
}

status() {
  if [[ -f "${runtime_env}" ]]; then
    # shellcheck disable=SC1090
    source "${runtime_env}"
  fi
  echo "Config: ${config_path}"
  echo "Interface: ${NERO_INTERFACE:-unknown}"
  echo "Deployment: ${NERO_DEPLOYMENT:-unknown}"
  echo "Policy: ${JOINT16_SERVER_USER:-?}@${JOINT16_SERVER_HOST:-?}:${JOINT16_SERVER_PORT:-?}"
  echo "Local tmux:"
  tmux ls 2>/dev/null || true
  echo "Local policy port:"
  ss -ltn 2>/dev/null | grep ":${JOINT16_SERVER_PORT:-7447} " || true
  echo "Remote policy process:"
  if ssh_control_check; then
    ssh -S "${NERO_SSH_CONTROL_PATH:-/tmp/nero_deploy_ssh}" "$(ssh_target)" \
      "pgrep -af '[l]erobot_policy_server' || true; tail -n 5 /tmp/nero_policy_server.log 2>/dev/null || true" || true
  else
    echo "  SSH control socket is not connected"
  fi
  if command -v curl >/dev/null; then
    echo "WebApp:"
    curl -fsS "http://127.0.0.1:${JOINT16_WEBAPP_PORT:-8080}/api/health" 2>/dev/null || echo "  not healthy"
    echo
  fi
}

case "${command}" in
  start)
    prepare
    ensure_ssh_control
    sync_server_config
    start_remote_server
    start_local_stack
    cat <<MSG

Robot deployment is running.
  WebApp: http://$(hostname -I | awk '{print $1}'):${JOINT16_WEBAPP_PORT:-8080}
  Local:  tmux attach -t ${JOINT16_TMUX_SESSION:-joint16}
  Server log: ssh -S ${NERO_SSH_CONTROL_PATH:-/tmp/nero_deploy_ssh} $(ssh_target) 'tail -f /tmp/nero_policy_server.log'

In WebApp: Inference -> Launch -> wait for idle -> Run
Stop: ./deployment/scripts/robot_deploy.sh stop
MSG
    ;;
  server)
    prepare
    ensure_ssh_control
    sync_server_config
    start_remote_server
    echo "Policy server is ready; local stack was not restarted."
    ;;
  local)
    prepare
    start_local_stack
    ;;
  stop)
    if [[ ! -f "${runtime_env}" ]]; then
      /usr/bin/python3 "${repo_root}/deployment/scripts/prepare_robot_deploy.py" \
        --config "${config_path}" --output-dir "${runtime_dir}" >/dev/null
    fi
    source "${runtime_env}"
    if [[ "${assume_yes}" != true ]]; then
      echo "Stopping drivers may release arm torque. Confirm the arms are supported."
      echo "Type STOP to continue:"
      read -r answer
      [[ "${answer}" == "STOP" ]] || {
        echo "Cancelled."
        exit 1
      }
    fi
    # Close the remote side first: stop_local also removes the SSH control
    # master that owns the 7447 tunnel.
    stop_remote
    stop_local
    echo "Robot deployment stopped."
    ;;
  status)
    status
    ;;
  check)
    /usr/bin/python3 "${repo_root}/deployment/scripts/prepare_robot_deploy.py" \
      --config "${config_path}" --output-dir "${runtime_dir}" --check
    ;;
  *)
    echo "usage: $0 {start|server|local|stop|status|check} [--yes]" >&2
    exit 2
    ;;
esac
