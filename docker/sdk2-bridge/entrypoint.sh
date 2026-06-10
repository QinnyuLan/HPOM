#!/usr/bin/env bash
set -euo pipefail

BIN="/workspace/build-sdk2/hpom-sdk2-bridge"
RT_PRIORITY="${HPOM_RT_PRIORITY:-80}"

if [[ "${HPOM_USE_CHRT:-1}" == "1" ]] && command -v chrt >/dev/null 2>&1; then
  exec chrt -f "${RT_PRIORITY}" "${BIN}" "$@"
fi

if command -v nice >/dev/null 2>&1; then
  exec nice -n -20 "${BIN}" "$@"
fi

exec "${BIN}" "$@"
