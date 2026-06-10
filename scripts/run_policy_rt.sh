#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BIN="${HPOM_LIVE_BIN:-${ROOT}/build/hpom-live}"

if [[ ! -x "${BIN}" ]]; then
  echo "missing ${BIN}; run scripts/build_mac.sh first" >&2
  exit 1
fi

"${BIN}" "$@" &
PID=$!
CAFFEINATE_PID=""

cleanup() {
  if [[ -n "${CAFFEINATE_PID}" ]]; then
    kill "${CAFFEINATE_PID}" >/dev/null 2>&1 || true
    wait "${CAFFEINATE_PID}" >/dev/null 2>&1 || true
  fi
  kill "${PID}" >/dev/null 2>&1 || true
  wait "${PID}" >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

if command -v caffeinate >/dev/null 2>&1; then
  caffeinate -dimsu -w "${PID}" &
  CAFFEINATE_PID=$!
fi

if command -v renice >/dev/null 2>&1; then
  if sudo -n true >/dev/null 2>&1; then
    sudo -n renice -20 -p "${PID}" >/dev/null || true
  fi
fi

if command -v taskpolicy >/dev/null 2>&1; then
  if sudo -n true >/dev/null 2>&1; then
    sudo -n taskpolicy -B -p "${PID}" >/dev/null 2>&1 || true
  fi
fi

wait "${PID}"
STATUS=$?
trap - EXIT INT TERM
if [[ -n "${CAFFEINATE_PID}" ]]; then
  kill "${CAFFEINATE_PID}" >/dev/null 2>&1 || true
  wait "${CAFFEINATE_PID}" >/dev/null 2>&1 || true
fi
exit "${STATUS}"
