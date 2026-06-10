#!/usr/bin/env bash

if [[ -n "${BASH_VERSION:-}" ]]; then
  HPOM_ENV_SOURCE="${BASH_SOURCE[0]}"
elif [[ -n "${ZSH_VERSION:-}" ]]; then
  HPOM_ENV_SOURCE="${(%):-%x}"
else
  HPOM_ENV_SOURCE="${0}"
fi

if ! (return 0 2>/dev/null); then
  echo "source this file instead:" >&2
  echo "  source ${HPOM_ENV_SOURCE}" >&2
  exit 1
fi

ROOT="$(cd "$(dirname "${HPOM_ENV_SOURCE}")/.." && pwd)"

if [[ -d /opt/homebrew/bin ]]; then
  export PATH="/opt/homebrew/bin:${PATH}"
elif [[ -d /usr/local/bin ]]; then
  export PATH="/usr/local/bin:${PATH}"
fi

if [[ -z "${ONNXRUNTIME_ROOT:-}" ]]; then
  if [[ -d /opt/homebrew/opt/onnxruntime ]]; then
    export ONNXRUNTIME_ROOT="/opt/homebrew/opt/onnxruntime"
  elif [[ -d /usr/local/opt/onnxruntime ]]; then
    export ONNXRUNTIME_ROOT="/usr/local/opt/onnxruntime"
  fi
fi

if [[ -n "${ONNXRUNTIME_ROOT:-}" ]]; then
  export CMAKE_PREFIX_PATH="${ONNXRUNTIME_ROOT}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
  export DYLD_LIBRARY_PATH="${ONNXRUNTIME_ROOT}/lib${DYLD_LIBRARY_PATH:+:${DYLD_LIBRARY_PATH}}"
fi

export HPOM_ROOT="${ROOT}"
export HPOM_BUILD_DIR="${HPOM_BUILD_DIR:-${ROOT}/build}"

echo "HPOM_ROOT=${HPOM_ROOT}"
echo "HPOM_BUILD_DIR=${HPOM_BUILD_DIR}"
if [[ -n "${ONNXRUNTIME_ROOT:-}" ]]; then
  echo "ONNXRUNTIME_ROOT=${ONNXRUNTIME_ROOT}"
else
  echo "ONNXRUNTIME_ROOT=unset"
fi

unset HPOM_ENV_SOURCE
