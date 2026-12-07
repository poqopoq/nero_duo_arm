#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
runtime_env="${NERO_RUNTIME_ENV:-${repo_root}/deployment/config/runtime/deploy.env}"

if [[ -f "${runtime_env}" ]]; then
  # Generated from robot_deploy.yaml. Keep this process environment so the
  # WebApp-launched rollout inherits the same deployment contract.
  # shellcheck disable=SC1090
  source "${runtime_env}"
fi

exec "${repo_root}/deployment/scripts/webapp.sh" "$@"
