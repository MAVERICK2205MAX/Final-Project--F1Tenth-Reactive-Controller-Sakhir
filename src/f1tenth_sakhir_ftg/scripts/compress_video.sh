#!/usr/bin/env bash
set -euo pipefail

if ! command -v ffmpeg >/dev/null 2>&1; then
  echo "[Error] ffmpeg is not installed. Install it with:"
  echo "  sudo apt update && sudo apt install -y ffmpeg"
  exit 1
fi

if [[ $# -lt 1 ]]; then
  echo "Usage: $(basename "$0") <input_video.mp4> [--fast]"
  exit 1
fi

INPUT="$1"
FAST_FLAG="${2:-}"

if [[ ! -f "${INPUT}" ]]; then
  echo "[Error] File not found: ${INPUT}"
  exit 1
fi

DIR="$(dirname "${INPUT}")"
BASE="$(basename "${INPUT}" .mp4)"

if [[ "${FAST_FLAG}" == "--fast" ]]; then
  OUTPUT="${DIR}/${BASE}_2x_web.mp4"
  echo "Encoding 2x speed 1080p web-friendly MP4 -> ${OUTPUT}"
  ffmpeg -y -i "${INPUT}" \
    -vf "setpts=0.5*PTS,scale=1920:1080:flags=lanczos" \
    -c:v libx264 -preset medium -crf 20 -pix_fmt yuv420p \
    -an -movflags +faststart "${OUTPUT}"
else
  OUTPUT="${DIR}/${BASE}_web.mp4"
  echo "Encoding 1080p web-friendly MP4 -> ${OUTPUT}"
  ffmpeg -y -i "${INPUT}" \
    -vf "scale=1920:1080:flags=lanczos" \
    -c:v libx264 -preset medium -crf 20 -pix_fmt yuv420p \
    -an -movflags +faststart "${OUTPUT}"
fi

echo "Done: ${OUTPUT}"
