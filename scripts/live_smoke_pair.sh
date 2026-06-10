#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG_FILE="${HPOM_LIVE_LOG:-/tmp/hpom-live-smoke.log}"

"${ROOT}/build/hpom-live" "$@" >"${LOG_FILE}" 2>&1 &
LIVE_PID=$!

cleanup() {
  kill -INT "${LIVE_PID}" >/dev/null 2>&1 || true
  wait "${LIVE_PID}" >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

sleep 1
"${ROOT}/build/hpom-bench-loop" --seconds "${HPOM_SECONDS:-10}"
cleanup
sed -n '1,120p' "${LOG_FILE}"
