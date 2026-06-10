#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT}"

if ! command -v uv >/dev/null 2>&1; then
  echo "uv not found; run scripts/setup_python.sh first" >&2
  exit 1
fi

USE_VIEWER=0
for arg in "$@"; do
  if [[ "${arg}" == "--viewer" ]]; then
    USE_VIEWER=1
    break
  fi
done

if [[ "$(uname -s)" == "Darwin" && "${USE_VIEWER}" == "1" ]]; then
  exec uv run mjpython -m hpom.sim.mujoco_sim "$@"
fi

exec uv run hpom-mujoco-sim "$@"
