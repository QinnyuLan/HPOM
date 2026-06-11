#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
POLICY_ONNX="${ROOT}/assets/policies/unitree/g1/mjlab_velocity_v0/policy.onnx"
LOG_DIR="${HPOM_VALIDATE_LOG_DIR:-$(mktemp -d "${TMPDIR:-/tmp}/hpom-g1-sim2sim.XXXXXX")}"

DURATION_S="${HPOM_VALIDATE_DURATION_S:-5}"
RATE_HZ="${HPOM_VALIDATE_RATE_HZ:-500}"
PHYSICS_RATE_HZ="${HPOM_VALIDATE_PHYSICS_RATE_HZ:-500}"
MIN_COMMAND_FRAMES="${HPOM_MIN_COMMAND_FRAMES:-1000}"
CMD_VX="${HPOM_CMD_VX:-0.0}"
CMD_VY="${HPOM_CMD_VY:-0.0}"
CMD_WZ="${HPOM_CMD_WZ:-0.0}"
MIN_BASE_HEIGHT="${HPOM_MIN_BASE_HEIGHT:-0.45}"
MAX_BASE_HEIGHT="${HPOM_MAX_BASE_HEIGHT:-1.20}"
MAX_ABS_ROLL_PITCH="${HPOM_MAX_ABS_ROLL_PITCH:-1.20}"
MIN_BASE_X_DISPLACEMENT="${HPOM_MIN_BASE_X_DISPLACEMENT:-}"

cd "${ROOT}"

if [[ -f "${ROOT}/scripts/source_macos_env.sh" ]]; then
  # shellcheck disable=SC1091
  source "${ROOT}/scripts/source_macos_env.sh" >/dev/null
fi

if [[ ! -x "${ROOT}/build/hpom-live" || ! -x "${ROOT}/build/hpom-bench-model" ]]; then
  echo "building Mac tools first..."
  "${ROOT}/scripts/build_mac.sh"
fi

BENCH_LOG="${LOG_DIR}/bench_model.log"
SIM_LOG="${LOG_DIR}/g1_sim2sim.log"

echo "checking ONNX Runtime backend..."
"${ROOT}/build/hpom-bench-model" \
  --model "${POLICY_ONNX}" \
  --robot g1 \
  --iterations 10 \
  >"${BENCH_LOG}" 2>&1

if ! grep -q 'backend=onnxruntime' "${BENCH_LOG}"; then
  cat "${BENCH_LOG}" >&2
  echo "ONNX Runtime backend check failed" >&2
  exit 1
fi

echo "running G1 sim2sim validation for ${DURATION_S}s..."
SIM_VALIDATE_ARGS=(
  --require-finite
  --fail-on-invalid-command
  --min-command-frames "${MIN_COMMAND_FRAMES}"
  --max-watchdog-blocks 0
  --min-base-height "${MIN_BASE_HEIGHT}"
  --max-base-height "${MAX_BASE_HEIGHT}"
  --max-abs-roll-pitch "${MAX_ABS_ROLL_PITCH}"
)
if [[ -n "${MIN_BASE_X_DISPLACEMENT}" ]]; then
  SIM_VALIDATE_ARGS+=(--min-base-x-displacement "${MIN_BASE_X_DISPLACEMENT}")
fi

SIM_ARG_FLAGS=()
for arg in "${SIM_VALIDATE_ARGS[@]}"; do
  SIM_ARG_FLAGS+=(--sim-arg "${arg}")
done

"${ROOT}/scripts/run_g1_sim2sim.sh" \
  --duration-s "${DURATION_S}" \
  --rate-hz "${RATE_HZ}" \
  --physics-rate-hz "${PHYSICS_RATE_HZ}" \
  --cmd-vx "${CMD_VX}" \
  --cmd-vy "${CMD_VY}" \
  --cmd-wz "${CMD_WZ}" \
  "${SIM_ARG_FLAGS[@]}" \
  "$@" \
  2>&1 | tee "${SIM_LOG}"

if ! grep -q 'sim_summary status=PASS' "${SIM_LOG}"; then
  echo "G1 sim2sim validation did not report PASS" >&2
  echo "logs: ${LOG_DIR}" >&2
  exit 1
fi

echo "validation PASS"
echo "logs: ${LOG_DIR}"
