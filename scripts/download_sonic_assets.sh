#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="${HPOM_SONIC_ASSET_DIR:-${ROOT}/assets/policies/nvidia/gear_sonic/release}"
BASE_URL="${HPOM_SONIC_HF_BASE_URL:-https://huggingface.co/nvidia/GEAR-SONIC/resolve/main}"
WITH_PLANNER=0

usage() {
  cat <<'EOF'
Usage: ./scripts/download_sonic_assets.sh [options]
  --planner       Also download planner_sonic.onnx, a large optional file
  --dest PATH     Destination directory
  --help          Show this message

Environment overrides:
  HPOM_SONIC_ASSET_DIR
  HPOM_SONIC_HF_BASE_URL
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --planner)
      WITH_PLANNER=1
      shift
      ;;
    --dest)
      DEST="$2"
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

mkdir -p "${DEST}"

download_one() {
  local name="$1"
  local url="${BASE_URL}/${name}?download=true"
  local target="${DEST}/${name}"
  local tmp="${target}.tmp"

  if [[ -s "${target}" ]]; then
    echo "exists: ${target}"
    return 0
  fi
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

download_one "model_decoder.onnx"
download_one "model_encoder.onnx"

if [[ "${WITH_PLANNER}" == "1" ]]; then
  download_one "planner_sonic.onnx"
fi

cat <<EOF

SONIC assets ready:
  ${DEST}/model_decoder.onnx
  ${DEST}/model_encoder.onnx
EOF
