#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SMPL_DIR="${HPOM_SONIC_SMPL_DIR:-${ROOT}/assets/references/sonic/smpl}"
DEFAULT_REFERENCE_DIR="${SMPL_DIR}/walk_forward_amateur_001__A001"
REFERENCE_DIR="${HPOM_SONIC_REFERENCE_DIR:-${DEFAULT_REFERENCE_DIR}}"
SMPL_HINT="${ROOT}/assets/references/sonic/smpl"
VIEWER=0
DURATION_S=0
MOTION_RATE_HZ="${HPOM_SONIC_MOTION_RATE_HZ:-}"

usage() {
  cat <<'EOF'
Usage: ./scripts/run_sonic_smpl_reference.sh [options]
  --reference-dir PATH   SMPL reference directory [assets/references/sonic/smpl/walk_forward_amateur_001__A001]
  --viewer               Open MuJoCo viewer
  --duration-s VALUE     Run duration [0]
  --motion-rate-hz VALUE Reference playback fps; defaults to metadata.txt fps or 50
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
  echo "missing SMPL reference dir: ${REFERENCE_DIR}" >&2
  echo "place one of these files there:" >&2
  echo "  smpl_joints.csv" >&2
  echo "  smpl_anchor.csv (optional)" >&2
  echo "  joint_pos.csv / joint_vel.csv / body_quat.csv (optional fallbacks)" >&2
  echo "current runtime supports SMPL mode by reading these CSVs directly." >&2
  echo "recommended path: ${SMPL_HINT}" >&2
  exit 1
fi

if [[ ! -f "${REFERENCE_DIR}/smpl_joints.csv" && ! -f "${REFERENCE_DIR}/smpl_joint.csv" ]]; then
  echo "missing SMPL joint data under: ${REFERENCE_DIR}" >&2
  echo "need smpl_joints.csv or smpl_joint.csv" >&2
  exit 1
fi

if [[ -z "${MOTION_RATE_HZ}" && -f "${REFERENCE_DIR}/metadata.txt" ]]; then
  MOTION_RATE_HZ="$(awk -F': *' '/^fps:/ {print $2; exit}' "${REFERENCE_DIR}/metadata.txt")"
fi

ARGS=(
  --duration-s "${DURATION_S:-0}"
  --rate-hz 500
  --physics-rate-hz 500
  --motion-rate-hz "${MOTION_RATE_HZ:-50}"
  --reference-mode smpl
  --reference "${REFERENCE_DIR}"
)
if [[ "${VIEWER}" == "1" ]]; then
  ARGS+=(--viewer)
fi

exec "${ROOT}/scripts/run_sonic_g1_sim2sim.sh" "${ARGS[@]}"
