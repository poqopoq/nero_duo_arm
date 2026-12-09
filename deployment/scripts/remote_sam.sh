#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
service_src="${repo_root}/ros2_ws/src/dual_nero_pick_flow/dual_nero_pick_flow/sam_service.py"

remote_host="${REMOTE_SAM_HOST:-zhiyuan@10.10.6.11}"
remote_dir="${REMOTE_SAM_DIR:-/home/zhiyuan/remote_sam}"
remote_python="${REMOTE_SAM_PYTHON:-/home/zhiyuan/miniforge3/envs/lerobot/bin/python}"
remote_port="${REMOTE_SAM_PORT:-8765}"
local_port="${REMOTE_SAM_LOCAL_PORT:-8765}"
remote_threads="${REMOTE_SAM_THREADS:-8}"
remote_device="${REMOTE_SAM_DEVICE:-cuda}"
backend="${REMOTE_SAM_BACKEND:-sam2}"
mask_selection="${REMOTE_SAM_MASK_SELECTION:-auto}"
model_id="${REMOTE_SAM_MODEL:-facebook/sam2.1-hiera-tiny}"

tunnel_pid_file="/tmp/nero_remote_sam_tunnel_${local_port}.pid"
tunnel_log="/tmp/nero_remote_sam_tunnel_${local_port}.log"
health_url="http://127.0.0.1:${local_port}/health"

usage() {
  cat <<MSG
Usage: $0 {start|stop|status|restart}

Starts the SAM HTTP service on ${remote_host}, then opens an SSH tunnel:
  127.0.0.1:${local_port} -> ${remote_host}:127.0.0.1:${remote_port}

Environment overrides:
  REMOTE_SAM_HOST, REMOTE_SAM_DIR, REMOTE_SAM_PYTHON, REMOTE_SAM_MODEL,
  REMOTE_SAM_BACKEND, REMOTE_SAM_MASK_SELECTION, REMOTE_SAM_PORT,
  REMOTE_SAM_LOCAL_PORT, REMOTE_SAM_THREADS, REMOTE_SAM_DEVICE
MSG
}

start_remote_service() {
  echo "[remote-sam] syncing service to ${remote_host}:${remote_dir}"
  ssh -o ConnectTimeout=10 "${remote_host}" \
    "mkdir -p '${remote_dir}/logs'"
  scp -q "${service_src}" \
    "${remote_host}:${remote_dir}/sam_service.py"

  ssh -o ConnectTimeout=10 "${remote_host}" bash -s -- \
    "${remote_dir}" "${remote_python}" "${remote_port}" \
    "${remote_threads}" "${remote_device}" "${model_id}" \
    "${backend}" "${mask_selection}" <<'REMOTE'
set -euo pipefail
remote_dir="$1"
python="$2"
port="$3"
threads="$4"
device="$5"
model_id="$6"
backend="$7"
mask_selection="$8"
pid_file="${remote_dir}/sam.pid"
log_file="${remote_dir}/logs/sam.log"
health_url="http://127.0.0.1:${port}/health"

if curl -fsS --max-time 2 "${health_url}" >/dev/null 2>&1; then
  echo "[remote-sam] remote service already healthy on port ${port}"
  exit 0
fi

if [[ -f "${pid_file}" ]]; then
  old_pid="$(cat "${pid_file}")"
  if kill -0 "${old_pid}" 2>/dev/null; then
    echo "[remote-sam] replacing stale remote service pid=${old_pid}"
    kill "${old_pid}" 2>/dev/null || true
    sleep 1
  fi
fi

mkdir -p "${remote_dir}/logs"
echo "[remote-sam] starting remote SAM (${backend}/${model_id}) on ${device} with ${threads} threads"
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 nohup "${python}" "${remote_dir}/sam_service.py" \
  --host 127.0.0.1 \
  --port "${port}" \
  --backend "${backend}" \
  --model-id "${model_id}" \
  --mask-selection "${mask_selection}" \
  --device "${device}" \
  --threads "${threads}" \
  >"${log_file}" 2>&1 &
echo $! >"${pid_file}"

for _ in $(seq 1 120); do
  if curl -fsS --max-time 2 "${health_url}" >/dev/null 2>&1; then
    echo "[remote-sam] remote service ready pid=$(cat "${pid_file}")"
    exit 0
  fi
  if ! kill -0 "$(cat "${pid_file}")" 2>/dev/null; then
    echo "[remote-sam] remote service exited; log follows:" >&2
    tail -80 "${log_file}" >&2 || true
    exit 1
  fi
  sleep 1
done

echo "[remote-sam] remote service did not become healthy; log follows:" >&2
tail -80 "${log_file}" >&2 || true
exit 1
REMOTE
}

start_tunnel() {
  if [[ -f "${tunnel_pid_file}" ]]; then
    old_pid="$(cat "${tunnel_pid_file}")"
    if kill -0 "${old_pid}" 2>/dev/null; then
      if curl -fsS --max-time 2 "${health_url}" >/dev/null 2>&1; then
        echo "[remote-sam] tunnel already healthy pid=${old_pid}"
        return
      fi
      echo "[remote-sam] replacing unhealthy tunnel pid=${old_pid}"
      kill "${old_pid}" 2>/dev/null || true
      rm -f "${tunnel_pid_file}"
    fi
  fi

  if curl -fsS --max-time 2 "${health_url}" >/dev/null 2>&1; then
    echo "[remote-sam] local port ${local_port} already serves /health"
    return
  fi

  if ss -ltn 2>/dev/null | awk '{print $4}' | grep -Eq "(^|:)${local_port}$"; then
    echo "[remote-sam] local port ${local_port} is occupied by another service" >&2
    echo "[remote-sam] stop the local SAM or choose REMOTE_SAM_LOCAL_PORT" >&2
    exit 1
  fi

  echo "[remote-sam] opening tunnel 127.0.0.1:${local_port} -> ${remote_host}:${remote_port}"
  setsid ssh -N \
    -o ExitOnForwardFailure=yes \
    -o ServerAliveInterval=30 \
    -o ServerAliveCountMax=3 \
    -L "127.0.0.1:${local_port}:127.0.0.1:${remote_port}" \
    "${remote_host}" </dev/null >"${tunnel_log}" 2>&1 &
  echo $! >"${tunnel_pid_file}"

  for _ in $(seq 1 20); do
    if curl -fsS --max-time 2 "${health_url}" >/dev/null 2>&1; then
      echo "[remote-sam] tunnel ready pid=$(cat "${tunnel_pid_file}")"
      return
    fi
    sleep 0.5
  done

  echo "[remote-sam] tunnel failed; log follows:" >&2
  cat "${tunnel_log}" >&2 || true
  kill "$(cat "${tunnel_pid_file}")" 2>/dev/null || true
  rm -f "${tunnel_pid_file}"
  exit 1
}

stop_all() {
  if [[ -f "${tunnel_pid_file}" ]]; then
    pid="$(cat "${tunnel_pid_file}")"
    if kill -0 "${pid}" 2>/dev/null; then
      kill "${pid}" 2>/dev/null || true
      echo "[remote-sam] stopped local tunnel pid=${pid}"
    fi
    rm -f "${tunnel_pid_file}"
  fi

  ssh -o ConnectTimeout=10 "${remote_host}" bash -s -- "${remote_dir}" <<'REMOTE'
set -euo pipefail
remote_dir="$1"
pid_file="${remote_dir}/sam.pid"
if [[ -f "${pid_file}" ]]; then
  pid="$(cat "${pid_file}")"
  if kill -0 "${pid}" 2>/dev/null; then
    kill "${pid}" 2>/dev/null || true
    echo "[remote-sam] stopped remote service pid=${pid}"
  fi
  rm -f "${pid_file}"
fi
REMOTE
}

show_status() {
  if curl -fsS --max-time 3 "${health_url}"; then
    echo
  else
    echo "[remote-sam] local tunnel is not healthy" >&2
    exit 1
  fi
}

case "${1:-}" in
  start) start_remote_service; start_tunnel; show_status ;;
  stop) stop_all ;;
  restart) stop_all; start_remote_service; start_tunnel; show_status ;;
  status) show_status ;;
  *) usage; exit 2 ;;
esac
