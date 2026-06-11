#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ASSET_DIR="${HPOM_SONIC_ASSET_DIR:-${ROOT}/assets/policies/nvidia/gear_sonic/release}"
DECODER_ONNX="${HPOM_SONIC_DECODER_ONNX:-${ASSET_DIR}/model_decoder.onnx}"
ENCODER_ONNX="${HPOM_SONIC_ENCODER_ONNX:-${ASSET_DIR}/model_encoder.onnx}"
LOG_DIR="${HPOM_VALIDATE_LOG_DIR:-$(mktemp -d "${TMPDIR:-/tmp}/hpom-sonic-g1-sim2sim.XXXXXX")}"

DURATION_S="${HPOM_VALIDATE_DURATION_S:-5}"
RATE_HZ="${HPOM_VALIDATE_RATE_HZ:-500}"
REFERENCE_MODE="${HPOM_SONIC_REFERENCE_MODE:-g1}"
MIN_COMMAND_FRAMES="${HPOM_MIN_COMMAND_FRAMES:-1000}"
MIN_BASE_HEIGHT="${HPOM_MIN_BASE_HEIGHT:-0.35}"
MAX_BASE_HEIGHT="${HPOM_MAX_BASE_HEIGHT:-1.30}"
MAX_ABS_ROLL_PITCH="${HPOM_MAX_ABS_ROLL_PITCH:-1.50}"
MAX_WATCHDOG_BLOCKS="${HPOM_MAX_WATCHDOG_BLOCKS:-0}"

cd "${ROOT}"

if [[ -f "${ROOT}/scripts/source_macos_env.sh" ]]; then
  # shellcheck disable=SC1091
  source "${ROOT}/scripts/source_macos_env.sh" >/dev/null
fi

if [[ ! -x "${ROOT}/build/hpom-live" || ! -x "${ROOT}/build/hpom-bench-model" ]]; then
  echo "building Mac tools first..."
  "${ROOT}/scripts/build_mac.sh"
fi

if [[ ! -f "${DECODER_ONNX}" || ! -f "${ENCODER_ONNX}" ]]; then
  echo "missing SONIC ONNX assets:" >&2
  echo "  decoder: ${DECODER_ONNX}" >&2
  echo "  encoder: ${ENCODER_ONNX}" >&2
  echo "" >&2
  echo "download with:" >&2
  echo "  ./scripts/download_sonic_assets.sh" >&2
  echo "" >&2
  echo "or manually place files under:" >&2
  echo "  ${ASSET_DIR}" >&2
  exit 3
fi

DECODER_BENCH_LOG="${LOG_DIR}/decoder_bench.log"
ENCODER_BENCH_LOG="${LOG_DIR}/encoder_bench.log"
SIM_LOG="${LOG_DIR}/sonic_g1_sim2sim.log"

echo "checking SONIC decoder ONNX Runtime backend..."
"${ROOT}/build/hpom-bench-model" \
  --model "${DECODER_ONNX}" \
  --robot g1 \
  --iterations 10 \
  >"${DECODER_BENCH_LOG}" 2>&1

echo "checking SONIC encoder ONNX Runtime backend..."
"${ROOT}/build/hpom-bench-model" \
  --model "${ENCODER_ONNX}" \
  --robot g1 \
  --iterations 10 \
  >"${ENCODER_BENCH_LOG}" 2>&1

if ! grep -q 'backend=onnxruntime' "${DECODER_BENCH_LOG}"; then
  cat "${DECODER_BENCH_LOG}" >&2
  echo "SONIC decoder ONNX Runtime backend check failed" >&2
  exit 1
fi
if ! grep -q 'backend=onnxruntime' "${ENCODER_BENCH_LOG}"; then
  cat "${ENCODER_BENCH_LOG}" >&2
  echo "SONIC encoder ONNX Runtime backend check failed" >&2
  exit 1
fi

echo "running SONIC G1 sim2sim validation for ${DURATION_S}s..."
SIM_VALIDATE_ARGS=(
  --require-finite
  --fail-on-invalid-command
  --min-command-frames "${MIN_COMMAND_FRAMES}"
  --max-watchdog-blocks "${MAX_WATCHDOG_BLOCKS}"
  --min-base-height "${MIN_BASE_HEIGHT}"
  --max-base-height "${MAX_BASE_HEIGHT}"
  --max-abs-roll-pitch "${MAX_ABS_ROLL_PITCH}"
)

SIM_ARG_FLAGS=()
for arg in "${SIM_VALIDATE_ARGS[@]}"; do
  SIM_ARG_FLAGS+=(--sim-arg "${arg}")
done

"${ROOT}/scripts/run_sonic_g1_sim2sim.sh" \
  --duration-s "${DURATION_S}" \
  --rate-hz "${RATE_HZ}" \
  --reference-mode "${REFERENCE_MODE}" \
  "${SIM_ARG_FLAGS[@]}" \
  2>&1 | tee "${SIM_LOG}"

if ! grep -q 'sim_summary status=PASS' "${SIM_LOG}"; then
  echo "SONIC G1 sim2sim validation did not report PASS" >&2
  echo "logs: ${LOG_DIR}" >&2
  exit 1
fi

echo "validation PASS"
echo "logs: ${LOG_DIR}"
