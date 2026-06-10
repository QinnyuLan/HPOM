#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT}"

if ! command -v uv >/dev/null 2>&1; then
  if command -v brew >/dev/null 2>&1; then
    echo "uv not found; installing uv with Homebrew" >&2
    brew install uv
  else
    echo "uv not found and Homebrew is unavailable. Install uv first: https://docs.astral.sh/uv/" >&2
    exit 1
  fi
fi

SYNC_ARGS=()
if [[ -n "${HPOM_UV_EXTRAS:-}" ]]; then
  for extra in ${HPOM_UV_EXTRAS}; do
    SYNC_ARGS+=(--extra "${extra}")
  done
fi

if [[ ${#SYNC_ARGS[@]} -gt 0 ]]; then
  uv sync "${SYNC_ARGS[@]}" "$@"
else
  uv sync "$@"
fi
