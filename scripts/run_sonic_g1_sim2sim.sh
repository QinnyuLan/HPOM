#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
POLICY_BIN="${HPOM_LIVE_BIN:-${ROOT}/build/hpom-live}"
RUN_POLICY_RT="${ROOT}/scripts/run_policy_rt.sh"
RUN_MUJOCO_SIM="${ROOT}/scripts/run_mujoco_sim.sh"
DEFAULT_ASSET_DIR="${ROOT}/assets/policies/nvidia/gear_sonic/release"
DEFAULT_DECODER="${DEFAULT_ASSET_DIR}/model_decoder.onnx"
DEFAULT_ENCODER="${DEFAULT_ASSET_DIR}/model_encoder.onnx"
DEFAULT_PROFILE="sonic_g1_release_v0"

usage() {
  cat <<'EOF'
Usage: ./scripts/run_sonic_g1_sim2sim.sh [options]
  --xml PATH                         Local G1 MJCF/XML path
  --decoder PATH                     SONIC decoder ONNX [assets/policies/nvidia/gear_sonic/release/model_decoder.onnx]
  --encoder PATH                     SONIC encoder ONNX [assets/policies/nvidia/gear_sonic/release/model_encoder.onnx]
  --reference PATH                   Reference motion path, reserved for external loaders
  --reference-mode g1|teleop|smpl    SONIC reference interface [g1]
  --allow-zero-token                 Run without encoder, feeding a zero latent token
  --reference-amplitude VALUE        Synthetic reference amplitude [0.0]
  --reference-frequency-hz VALUE     Synthetic reference frequency [0.5]
  --motion-rate-hz VALUE             Reference motion sampling rate [50]
  --profile NAME                     Deploy profile [sonic_g1_release_v0]
  --rate-hz HZ                       State / command rate [500]
  --physics-rate-hz HZ               MuJoCo physics step rate [500]
  --policy-rate-hz HZ                Policy inference rate [profile default]
  --policy-startup-delay-s VALUE     Wait before starting MuJoCo [3]
  --cpu                              Force ONNX Runtime CPU EP for decoder and encoder
  --no-coreml                        Do not request CoreML EP
  --sonic-encoder-cpu                Run encoder on CPU while decoder uses requested EP
  --coreml-compute-units VALUE       CoreML units: default|cpu|cpu-gpu|ane [default]
  --coreml-cache-dir PATH            Persist converted CoreML subgraphs [disabled by default]
  --coreml-no-cache                  Disable CoreML model cache
  --coreml-no-static-shapes          Allow dynamic-shape CoreML subgraphs
  --coreml-enable-subgraphs          Allow CoreML on nested subgraphs
  --coreml-mlprogram                 Create MLProgram instead of NeuralNetwork
  --duration-s VALUE                 Sim duration; 0 means forever [0]
  --viewer                           Enable MuJoCo viewer
  --model-order native|policy
  --root-z VALUE                     Initial free-base root height [0.76]
  --max-position-step-rad VALUE      Policy-side q_des slew limit [6.28]
  --imu-source auto|sensor|freejoint
  --joint-state-source auto|sensor|qpos
  --no-free-base                     Do not pass --free-base to MuJoCo
  --sim-arg VALUE                    Append one raw argument to hpom-mujoco-sim
  --help                             Show this message

Environment overrides:
  HPOM_G1_XML
  HPOM_SONIC_DECODER_ONNX
  HPOM_SONIC_ENCODER_ONNX
  HPOM_SONIC_PROFILE
  HPOM_COREML_COMPUTE_UNITS
  HPOM_COREML_CACHE_DIR
  HPOM_SONIC_ENCODER_CPU
EOF
}

find_default_xml() {
  local candidate
  for candidate in \
    "${ROOT}/assets/models/unitree/g1/29dof_mjlab/scene.xml" \
    "${ROOT}/assets/models/unitree/g1/scene_29dof.xml" \
    "${ROOT}/assets/models/unitree/g1/scene.xml" \
    "${ROOT}/assets/models/unitree/g1/g1.xml"
  do
    if [[ -f "${candidate}" ]]; then
      printf '%s\n' "${candidate}"
      return 0
    fi
  done
  return 1
}

XML_PATH="${HPOM_G1_XML:-}"
DECODER_PATH="${HPOM_SONIC_DECODER_ONNX:-${DEFAULT_DECODER}}"
ENCODER_PATH="${HPOM_SONIC_ENCODER_ONNX:-${DEFAULT_ENCODER}}"
REFERENCE_PATH="${HPOM_SONIC_REFERENCE:-}"
REFERENCE_MODE="${HPOM_SONIC_REFERENCE_MODE:-g1}"
ALLOW_ZERO_TOKEN=0
REFERENCE_AMPLITUDE="${HPOM_SONIC_REFERENCE_AMPLITUDE:-0.0}"
REFERENCE_FREQUENCY_HZ="${HPOM_SONIC_REFERENCE_FREQUENCY_HZ:-0.5}"
MOTION_RATE_HZ="${HPOM_SONIC_MOTION_RATE_HZ:-50}"
PROFILE_NAME="${HPOM_SONIC_PROFILE:-${DEFAULT_PROFILE}}"
RATE_HZ="${HPOM_RATE_HZ:-500}"
PHYSICS_RATE_HZ="${HPOM_PHYSICS_RATE_HZ:-500}"
POLICY_RATE_HZ="${HPOM_POLICY_RATE_HZ:-}"
POLICY_STARTUP_DELAY_S="${HPOM_POLICY_STARTUP_DELAY_S:-3}"
DURATION_S="${HPOM_DURATION_S:-0}"
MODEL_ORDER="${HPOM_MODEL_ORDER:-native}"
ROOT_Z="${HPOM_ROOT_Z:-0.76}"
MAX_POSITION_STEP_RAD="${HPOM_MAX_POSITION_STEP_RAD:-6.28}"
IMU_SOURCE="${HPOM_IMU_SOURCE:-sensor}"
JOINT_STATE_SOURCE="${HPOM_JOINT_STATE_SOURCE:-qpos}"
FREE_BASE=1
VIEWER=0
CPU=0
NO_COREML=0
SONIC_ENCODER_CPU="${HPOM_SONIC_ENCODER_CPU:-0}"
COREML_COMPUTE_UNITS="${HPOM_COREML_COMPUTE_UNITS:-}"
COREML_CACHE_DIR="${HPOM_COREML_CACHE_DIR:-}"
COREML_USE_CACHE=0
COREML_STATIC_SHAPES=1
COREML_ENABLE_SUBGRAPHS=0
COREML_MLPROGRAM=0
EXTRA_SIM_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --xml)
      XML_PATH="$2"
      shift 2
      ;;
    --decoder|--model)
      DECODER_PATH="$2"
      shift 2
      ;;
    --encoder|--sonic-encoder)
      ENCODER_PATH="$2"
      shift 2
      ;;
    --reference|--sonic-reference)
      REFERENCE_PATH="$2"
      shift 2
      ;;
    --reference-mode|--sonic-reference-mode)
      REFERENCE_MODE="$2"
      shift 2
      ;;
    --allow-zero-token|--sonic-allow-zero-token)
      ALLOW_ZERO_TOKEN=1
      shift
      ;;
    --reference-amplitude|--sonic-reference-amplitude)
      REFERENCE_AMPLITUDE="$2"
      shift 2
      ;;
    --reference-frequency-hz|--sonic-reference-frequency-hz)
      REFERENCE_FREQUENCY_HZ="$2"
      shift 2
      ;;
    --motion-rate-hz|--sonic-motion-rate-hz)
      MOTION_RATE_HZ="$2"
      shift 2
      ;;
    --profile)
      PROFILE_NAME="$2"
      shift 2
      ;;
    --rate-hz)
      RATE_HZ="$2"
      shift 2
      ;;
    --physics-rate-hz)
      PHYSICS_RATE_HZ="$2"
      shift 2
      ;;
    --policy-rate-hz)
      POLICY_RATE_HZ="$2"
      shift 2
      ;;
    --policy-startup-delay-s)
      POLICY_STARTUP_DELAY_S="$2"
      shift 2
      ;;
    --cpu)
      CPU=1
      shift
      ;;
    --no-coreml)
      NO_COREML=1
      shift
      ;;
    --sonic-encoder-cpu)
      SONIC_ENCODER_CPU=1
      shift
      ;;
    --coreml-compute-units)
      COREML_COMPUTE_UNITS="$2"
      shift 2
      ;;
    --coreml-cache-dir)
      COREML_CACHE_DIR="$2"
      COREML_USE_CACHE=1
      shift 2
      ;;
    --coreml-no-cache)
      COREML_USE_CACHE=0
      shift
      ;;
    --coreml-no-static-shapes)
      COREML_STATIC_SHAPES=0
      shift
      ;;
    --coreml-enable-subgraphs)
      COREML_ENABLE_SUBGRAPHS=1
      shift
      ;;
    --coreml-mlprogram)
      COREML_MLPROGRAM=1
      shift
      ;;
    --duration-s)
      DURATION_S="$2"
      shift 2
      ;;
    --viewer)
      VIEWER=1
      shift
      ;;
    --model-order)
      MODEL_ORDER="$2"
      shift 2
      ;;
    --root-z)
      ROOT_Z="$2"
      shift 2
      ;;
    --max-position-step-rad)
      MAX_POSITION_STEP_RAD="$2"
      shift 2
      ;;
    --imu-source)
      IMU_SOURCE="$2"
      shift 2
      ;;
    --joint-state-source)
      JOINT_STATE_SOURCE="$2"
      shift 2
      ;;
    --no-free-base)
      FREE_BASE=0
      shift
      ;;
    --sim-arg)
      EXTRA_SIM_ARGS+=("$2")
      shift 2
      ;;
    --help|-h)
      usage
      exit 0
      ;;
    *)
      echo "unknown option: $1" >&2
      usage >&2
      exit 1
      ;;
  esac
done

if [[ -z "${XML_PATH}" ]]; then
  if ! XML_PATH="$(find_default_xml)"; then
    echo "missing G1 MJCF/XML. Place it under ${ROOT}/assets/models/unitree/g1/ or pass --xml." >&2
    exit 1
  fi
fi

if [[ ! -x "${POLICY_BIN}" ]]; then
  echo "missing ${POLICY_BIN}; run ./scripts/build_mac.sh first" >&2
  exit 1
fi

if [[ ! -f "${DECODER_PATH}" ]]; then
  echo "missing SONIC decoder ONNX: ${DECODER_PATH}" >&2
  echo "download with: ./scripts/download_sonic_assets.sh" >&2
  echo "or place model_decoder.onnx under: ${DEFAULT_ASSET_DIR}" >&2
  exit 1
fi

if [[ "${ALLOW_ZERO_TOKEN}" != "1" && ! -f "${ENCODER_PATH}" ]]; then
  echo "missing SONIC encoder ONNX: ${ENCODER_PATH}" >&2
  echo "download with: ./scripts/download_sonic_assets.sh" >&2
  echo "or place model_encoder.onnx under: ${DEFAULT_ASSET_DIR}" >&2
  exit 1
fi

if [[ ! -f "${XML_PATH}" ]]; then
  echo "missing MuJoCo XML: ${XML_PATH}" >&2
  exit 1
fi

POLICY_ARGS=(
  --model "${DECODER_PATH}"
  --robot g1
  --profile "${PROFILE_NAME}"
  --rate-hz "${RATE_HZ}"
  --observation-mode sonic
  --sonic-reference-mode "${REFERENCE_MODE}"
  --sonic-reference-amplitude "${REFERENCE_AMPLITUDE}"
  --sonic-reference-frequency-hz "${REFERENCE_FREQUENCY_HZ}"
  --sonic-motion-rate-hz "${MOTION_RATE_HZ}"
  --max-position-step-rad "${MAX_POSITION_STEP_RAD}"
  --enable-motors
)
if [[ -n "${POLICY_RATE_HZ}" ]]; then
  POLICY_ARGS+=(--policy-rate-hz "${POLICY_RATE_HZ}")
fi
if [[ "${CPU}" == "1" ]]; then
  POLICY_ARGS+=(--cpu)
elif [[ "${NO_COREML}" == "1" ]]; then
  POLICY_ARGS+=(--no-coreml)
else
  if [[ -n "${COREML_COMPUTE_UNITS}" ]]; then
    POLICY_ARGS+=(--coreml-compute-units "${COREML_COMPUTE_UNITS}")
  fi
  if [[ "${COREML_USE_CACHE}" == "1" && -n "${COREML_CACHE_DIR}" ]]; then
    POLICY_ARGS+=(--coreml-cache-dir "${COREML_CACHE_DIR}")
  else
    POLICY_ARGS+=(--coreml-no-cache)
  fi
  if [[ "${COREML_STATIC_SHAPES}" != "1" ]]; then
    POLICY_ARGS+=(--coreml-no-static-shapes)
  fi
  if [[ "${COREML_ENABLE_SUBGRAPHS}" == "1" ]]; then
    POLICY_ARGS+=(--coreml-enable-subgraphs)
  fi
  if [[ "${COREML_MLPROGRAM}" == "1" ]]; then
    POLICY_ARGS+=(--coreml-mlprogram)
  fi
fi
if [[ -n "${REFERENCE_PATH}" ]]; then
  POLICY_ARGS+=(--sonic-reference "${REFERENCE_PATH}")
fi
if [[ "${ALLOW_ZERO_TOKEN}" == "1" ]]; then
  POLICY_ARGS+=(--sonic-allow-zero-token)
else
  POLICY_ARGS+=(--sonic-encoder "${ENCODER_PATH}")
  if [[ "${SONIC_ENCODER_CPU}" == "1" ]]; then
    POLICY_ARGS+=(--sonic-encoder-cpu)
  fi
fi

SIM_ARGS=(
  --xml "${XML_PATH}"
  --robot g1
  --profile "${PROFILE_NAME}"
  --rate-hz "${RATE_HZ}"
  --physics-rate-hz "${PHYSICS_RATE_HZ}"
  --duration-s "${DURATION_S}"
  --model-order "${MODEL_ORDER}"
  --imu-source "${IMU_SOURCE}"
  --joint-state-source "${JOINT_STATE_SOURCE}"
)
if [[ "${FREE_BASE}" == "1" ]]; then
  SIM_ARGS+=(--free-base)
  if [[ -n "${ROOT_Z}" ]]; then
    SIM_ARGS+=(--root-z "${ROOT_Z}")
  fi
fi
if [[ "${VIEWER}" == "1" ]]; then
  SIM_ARGS+=(--viewer)
fi
if [[ ${#EXTRA_SIM_ARGS[@]} -gt 0 ]]; then
  SIM_ARGS+=("${EXTRA_SIM_ARGS[@]}")
fi

cleanup() {
  if [[ -n "${POLICY_PID:-}" ]]; then
    kill "${POLICY_PID}" >/dev/null 2>&1 || true
    wait "${POLICY_PID}" >/dev/null 2>&1 || true
  fi
}
trap cleanup EXIT INT TERM

echo "Starting hpom-live with SONIC decoder:"
printf '  %q' "${RUN_POLICY_RT}" "${POLICY_ARGS[@]}"
printf '\n'
"${RUN_POLICY_RT}" "${POLICY_ARGS[@]}" &
POLICY_PID=$!

sleep "${POLICY_STARTUP_DELAY_S}"

echo "Starting MuJoCo sim with local G1 XML:"
printf '  %q' "${RUN_MUJOCO_SIM}" "${SIM_ARGS[@]}"
printf '\n'
"${RUN_MUJOCO_SIM}" "${SIM_ARGS[@]}"
