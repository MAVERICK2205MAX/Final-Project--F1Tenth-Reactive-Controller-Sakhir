#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${WS_DIR}"

set +u
source /opt/ros/humble/setup.bash
if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
  source "${WS_DIR}/install/setup.bash"
fi
set -u

mkdir -p "${WS_DIR}/rosbags"
OUT_DIR="${WS_DIR}/rosbags/f1tenth_run_01"
if [[ -e "${OUT_DIR}" ]]; then
  echo "[Info] Removing previous ${OUT_DIR}..."
  rm -rf "${OUT_DIR}"
fi

echo "Recording ALL ROS 2 topics to ${OUT_DIR} (Press Ctrl+C to stop & save)..."
exec ros2 bag record -a -o "${OUT_DIR}"
