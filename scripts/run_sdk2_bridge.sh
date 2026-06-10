#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ENV_FILE="${HPOM_ENV_FILE:-${ROOT}/config/hpom.env}"
COMPOSE=(docker compose -f "${ROOT}/docker/sdk2-bridge/compose.yml")

if [[ -f "${ENV_FILE}" ]]; then
  set -a
  # shellcheck disable=SC1090
  source "${ENV_FILE}"
  set +a
fi

if [[ "${HPOM_ENABLE_MOTORS:-0}" == "1" ]]; then
  COMPOSE+=(-f "${ROOT}/docker/sdk2-bridge/compose.motors.yml")
fi

exec "${COMPOSE[@]}" up --build sdk2-bridge
