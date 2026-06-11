#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BASE_URL="${HPOM_SONIC_HF_BASE_URL:-https://huggingface.co/nvidia/GEAR-SONIC/resolve/main}"
DEST_ROOT="${HPOM_SONIC_REFERENCE_ROOT:-${ROOT}/assets/references/sonic}"
DOWNLOAD_DIR="${HPOM_SONIC_SAMPLE_DOWNLOAD_DIR:-${DEST_ROOT}/_downloads}"
ROBOT_SAMPLE="${HPOM_SONIC_ROBOT_SAMPLE:-sample_data/robot_filtered/210531/walk_forward_amateur_001__A001.pkl}"
SMPL_SAMPLE="${HPOM_SONIC_SMPL_SAMPLE:-sample_data/smpl_filtered/walk_forward_amateur_001__A001.pkl}"
ROBOT_NAME="${HPOM_SONIC_ROBOT_NAME:-}"
SMPL_NAME="${HPOM_SONIC_SMPL_NAME:-walk_forward_amateur_001__A001}"

usage() {
  cat <<'EOF'
Usage: ./scripts/download_sonic_sample_data.sh [options]
  --robot-sample PATH   HF robot_filtered sample path
  --smpl-sample PATH    HF smpl_filtered sample path
  --dest PATH           Output reference root [assets/references/sonic]
  --help                Show this message

Environment overrides:
  HPOM_SONIC_HF_BASE_URL
  HPOM_SONIC_REFERENCE_ROOT
  HPOM_SONIC_ROBOT_SAMPLE
  HPOM_SONIC_SMPL_SAMPLE
  HPOM_SONIC_ROBOT_NAME
  HPOM_SONIC_SMPL_NAME
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --robot-sample)
      ROBOT_SAMPLE="$2"
      shift 2
      ;;
    --smpl-sample)
      SMPL_SAMPLE="$2"
      shift 2
      ;;
    --dest)
      DEST_ROOT="$2"
      DOWNLOAD_DIR="${DEST_ROOT}/_downloads"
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

download_one() {
  local remote_path="$1"
  local target="$2"
  local url="${BASE_URL}/${remote_path}?download=true"
  local tmp="${target}.tmp"

  if [[ -s "${target}" ]]; then
    echo "exists: ${target}"
    return 0
  fi
  mkdir -p "$(dirname "${target}")"
  echo "downloading: ${url}"
  curl \
    -L \
    --fail \
    --progress-bar \
    --continue-at - \
    --retry 8 \
    --retry-all-errors \
    --retry-delay 2 \
    --connect-timeout 20 \
    "${url}" \
    -o "${tmp}"
  mv "${tmp}" "${target}"
  echo "wrote: ${target}"
}

cd "${ROOT}"
if [[ -f "${ROOT}/scripts/source_macos_env.sh" ]]; then
  # shellcheck disable=SC1091
  source "${ROOT}/scripts/source_macos_env.sh" >/dev/null 2>&1 || true
fi

ROBOT_PKL="${DOWNLOAD_DIR}/$(basename "${ROBOT_SAMPLE}")"
SMPL_PKL="${DOWNLOAD_DIR}/smpl_$(basename "${SMPL_SAMPLE}")"

download_one "${ROBOT_SAMPLE}" "${ROBOT_PKL}"
download_one "${SMPL_SAMPLE}" "${SMPL_PKL}"

CONVERTER="${ROOT}/.venv/bin/hpom-convert-sonic-sample"
if [[ ! -x "${CONVERTER}" ]]; then
  echo "missing converter; run: uv sync" >&2
  exit 1
fi

ROBOT_ARGS=(--input "${ROBOT_PKL}" --output-dir "${DEST_ROOT}" --kind robot --target-fps 50)
if [[ -n "${ROBOT_NAME}" ]]; then
  ROBOT_ARGS+=(--name "${ROBOT_NAME}")
fi
"${CONVERTER}" "${ROBOT_ARGS[@]}"

"${CONVERTER}" \
  --input "${SMPL_PKL}" \
  --output-dir "${DEST_ROOT}" \
  --kind smpl \
  --name "${SMPL_NAME}"

cat <<EOF

SONIC sample references ready:
  G1:   ${DEST_ROOT}/g1
  SMPL: ${DEST_ROOT}/smpl/${SMPL_NAME}
EOF
