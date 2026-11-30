#!/usr/bin/env bash
set -euo pipefail

RUN_NAME="${1:-f1tenth_run_01}"
RATE_FLAG="${2:-}"
BAG_DIR="/home/admin1/f1tenth_final/rosbags/${RUN_NAME}"

if [[ ! -d "${BAG_DIR}" ]]; then
  echo "[Error] Bag folder not found: ${BAG_DIR}"
  exit 1
fi

set +u
source /opt/ros/humble/setup.bash
set -u

if [[ "${RATE_FLAG}" == "--half" ]]; then
  echo "Replaying ${BAG_DIR} at 0.5x (half speed)..."
  exec ros2 bag play "${BAG_DIR}" --rate 0.5
else
  echo "Replaying ${BAG_DIR} at 1.0x (normal speed)..."
  exec ros2 bag play "${BAG_DIR}"
fi
