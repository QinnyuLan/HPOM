#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
POLICY_BIN="${HPOM_LIVE_BIN:-${ROOT}/build/hpom-live}"
RUN_POLICY_RT="${ROOT}/scripts/run_policy_rt.sh"
RUN_MUJOCO_SIM="${ROOT}/scripts/run_mujoco_sim.sh"
DEFAULT_POLICY_ONNX="${ROOT}/assets/policies/unitree/g1/mjlab_velocity_v0/policy.onnx"
DEFAULT_PROFILE="unitree_mjlab_g1_velocity_v0"

usage() {
  cat <<'EOF'
Usage: ./scripts/run_g1_sim2sim.sh [options]
  --xml PATH               Local G1 MJCF/XML path
  --model PATH             Local ONNX policy path
  --profile NAME           Deploy profile [unitree_mjlab_g1_velocity_v0]
  --rate-hz HZ             State / command bridge rate [500]
  --physics-rate-hz HZ     MuJoCo physics step rate [500]
  --policy-rate-hz HZ      Policy inference rate [profile default]
  --cmd-vx VALUE           Base velocity command x [0.0]
  --cmd-vy VALUE           Base velocity command y [0.0]
  --cmd-wz VALUE           Base yaw command z [0.0]
  --duration-s VALUE       Sim duration; 0 means forever [0]
  --viewer                 Enable MuJoCo viewer
  --model-order native|policy
  --imu-source auto|sensor|freejoint
  --joint-state-source auto|sensor|qpos
  --no-free-base           Do not pass --free-base to MuJoCo
  --sim-arg VALUE          Append one raw argument to hpom-mujoco-sim
  --help                   Show this message

Environment overrides:
  HPOM_G1_XML
  HPOM_G1_POLICY_ONNX
  HPOM_G1_PROFILE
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
MODEL_PATH="${HPOM_G1_POLICY_ONNX:-${DEFAULT_POLICY_ONNX}}"
PROFILE_NAME="${HPOM_G1_PROFILE:-${DEFAULT_PROFILE}}"
RATE_HZ="${HPOM_RATE_HZ:-500}"
PHYSICS_RATE_HZ="${HPOM_PHYSICS_RATE_HZ:-500}"
POLICY_RATE_HZ="${HPOM_POLICY_RATE_HZ:-}"
CMD_VX="${HPOM_CMD_VX:-0.0}"
CMD_VY="${HPOM_CMD_VY:-0.0}"
CMD_WZ="${HPOM_CMD_WZ:-0.0}"
DURATION_S="${HPOM_DURATION_S:-0}"
MODEL_ORDER="${HPOM_MODEL_ORDER:-native}"
IMU_SOURCE="${HPOM_IMU_SOURCE:-sensor}"
JOINT_STATE_SOURCE="${HPOM_JOINT_STATE_SOURCE:-qpos}"
FREE_BASE=1
VIEWER=0
EXTRA_SIM_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --xml)
      XML_PATH="$2"
      shift 2
      ;;
    --model)
      MODEL_PATH="$2"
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
    --cmd-vx)
      CMD_VX="$2"
      shift 2
      ;;
    --cmd-vy)
      CMD_VY="$2"
      shift 2
      ;;
    --cmd-wz)
      CMD_WZ="$2"
      shift 2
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
    echo "See ${ROOT}/assets/models/unitree/g1/README.md for the expected local layout." >&2
    exit 1
  fi
fi

if [[ ! -x "${POLICY_BIN}" ]]; then
  echo "missing ${POLICY_BIN}; run ./scripts/build_mac.sh first" >&2
  exit 1
fi

if [[ ! -x "${RUN_POLICY_RT}" || ! -x "${RUN_MUJOCO_SIM}" ]]; then
  echo "missing helper scripts under ${ROOT}/scripts" >&2
  exit 1
fi

if [[ ! -f "${MODEL_PATH}" ]]; then
  echo "missing ONNX policy: ${MODEL_PATH}" >&2
  exit 1
fi

if [[ ! -f "${XML_PATH}" ]]; then
  echo "missing MuJoCo XML: ${XML_PATH}" >&2
  exit 1
fi

POLICY_ARGS=(
  --model "${MODEL_PATH}"
  --robot g1
  --profile "${PROFILE_NAME}"
  --rate-hz "${RATE_HZ}"
  --cmd-vx "${CMD_VX}"
  --cmd-vy "${CMD_VY}"
  --cmd-wz "${CMD_WZ}"
  --enable-motors
)
if [[ -n "${POLICY_RATE_HZ}" ]]; then
  POLICY_ARGS+=(--policy-rate-hz "${POLICY_RATE_HZ}")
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

echo "Starting hpom-live with local vendored G1 policy:"
printf '  %q' "${RUN_POLICY_RT}" "${POLICY_ARGS[@]}"
printf '\n'
"${RUN_POLICY_RT}" "${POLICY_ARGS[@]}" &
POLICY_PID=$!

sleep 1

echo "Starting MuJoCo sim with local XML:"
printf '  %q' "${RUN_MUJOCO_SIM}" "${SIM_ARGS[@]}"
printf '\n'
"${RUN_MUJOCO_SIM}" "${SIM_ARGS[@]}"
