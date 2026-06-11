#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ASSET_ROOT="${HPOM_SONIC_REFERENCE_ROOT:-${ROOT}/assets/references/sonic/g1}"
DEFAULT_REFERENCE_DIR="${ASSET_ROOT}/walking_quip_360_R_002__A428"
REFERENCE_DIR="${HPOM_SONIC_REFERENCE_DIR:-${DEFAULT_REFERENCE_DIR}}"
MOTION_RATE_HZ="${HPOM_SONIC_MOTION_RATE_HZ:-}"

usage() {
  cat <<'EOF'
Usage: ./scripts/run_sonic_g1_reference.sh [options]
  --reference-dir PATH   G1 reference motion directory [assets/references/sonic/g1/walking_quip_360_R_002__A428]
  --viewer               Open MuJoCo viewer
  --duration-s VALUE     Run duration [0]
  --motion-rate-hz VALUE Reference playback fps; defaults to metadata.txt fps or 50
  --reference-mode MODE  g1|teleop|smpl [g1]
  --help                 Show this message
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --reference-dir)
      REFERENCE_DIR="$2"
      shift 2
      ;;
    --viewer)
      VIEWER=1
      shift
      ;;
    --duration-s)
      DURATION_S="$2"
      shift 2
      ;;
    --motion-rate-hz|--sonic-motion-rate-hz)
      MOTION_RATE_HZ="$2"
      shift 2
      ;;
    --reference-mode)
      REFERENCE_MODE="$2"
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

if [[ ! -d "${REFERENCE_DIR}" ]]; then
  echo "missing G1 reference dir: ${REFERENCE_DIR}" >&2
  echo "expected a directory with joint_pos.csv, joint_vel.csv, body_pos.csv, body_quat.csv" >&2
  exit 1
fi

if [[ ! -f "${REFERENCE_DIR}/joint_pos.csv" ]]; then
  echo "missing ${REFERENCE_DIR}/joint_pos.csv" >&2
  exit 1
fi

source "${ROOT}/scripts/source_macos_env.sh" >/dev/null 2>&1 || true

if [[ -z "${MOTION_RATE_HZ}" && -f "${REFERENCE_DIR}/metadata.txt" ]]; then
  MOTION_RATE_HZ="$(awk -F': *' '/^fps:/ {print $2; exit}' "${REFERENCE_DIR}/metadata.txt")"
fi

ARGS=(
  --duration-s "${DURATION_S:-0}"
  --rate-hz 500
  --physics-rate-hz 500
  --motion-rate-hz "${MOTION_RATE_HZ:-50}"
  --reference-mode "${REFERENCE_MODE:-g1}"
  --reference "${REFERENCE_DIR}"
)
if [[ "${VIEWER:-0}" == "1" ]]; then
  ARGS+=(--viewer)
fi

exec "${ROOT}/scripts/run_sonic_g1_sim2sim.sh" "${ARGS[@]}"
