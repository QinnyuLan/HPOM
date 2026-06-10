#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-${ROOT}/build}"
ENV_SCRIPT="${ROOT}/scripts/source_macos_env.sh"

if [[ -f "${ENV_SCRIPT}" ]]; then
  # shellcheck disable=SC1091
  source "${ENV_SCRIPT}" >/dev/null
fi

if command -v cmake >/dev/null 2>&1; then
  cmake -S "${ROOT}" -B "${BUILD_DIR}" \
    -DCMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}" \
    -DHPOM_BUILD_SDK2_BRIDGE=OFF \
    -DHPOM_ENABLE_ONNXRUNTIME="${HPOM_ENABLE_ONNXRUNTIME:-ON}"

  cmake --build "${BUILD_DIR}" -j"$(sysctl -n hw.ncpu 2>/dev/null || echo 4)"
  exit 0
fi

echo "cmake not found; building Mac tools directly with clang++ without ONNX Runtime" >&2
mkdir -p "${BUILD_DIR}"
CXX="${CXX:-clang++}"
CXXFLAGS=(-std=c++17 -O2 -I"${ROOT}/include")
COMMON=("${ROOT}/src/common/deploy_profile.cpp" "${ROOT}/src/common/realtime.cpp" "${ROOT}/src/common/udp_socket.cpp")
POLICY=("${ROOT}/src/policy/policy_engine.cpp")
RUNTIME=("${ROOT}/src/policy/policy_runtime.cpp")

"${CXX}" "${CXXFLAGS[@]}" "${COMMON[@]}" "${POLICY[@]}" "${RUNTIME[@]}" "${ROOT}/src/apps/hpom_live.cpp" -o "${BUILD_DIR}/hpom-live"
"${CXX}" "${CXXFLAGS[@]}" "${COMMON[@]}" "${POLICY[@]}" "${ROOT}/src/tools/bench_model.cpp" -o "${BUILD_DIR}/hpom-bench-model"
"${CXX}" "${CXXFLAGS[@]}" "${COMMON[@]}" "${ROOT}/src/tools/bench_loop.cpp" -o "${BUILD_DIR}/hpom-bench-loop"
"${CXX}" "${CXXFLAGS[@]}" "${COMMON[@]}" "${ROOT}/src/tools/smoke_live.cpp" -o "${BUILD_DIR}/hpom-smoke-live"
