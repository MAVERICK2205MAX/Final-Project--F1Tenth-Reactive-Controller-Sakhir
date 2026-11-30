#!/usr/bin/env bash
set -euo pipefail

RUN_NAME="${1:-f1tenth_run_01}"
BAG_ROOT="/home/admin1/f1tenth_final/rosbags"
mkdir -p "${BAG_ROOT}"

set +u
source /opt/ros/humble/setup.bash
if [[ -f "/home/admin1/f1tenth_final/install/setup.bash" ]]; then
  source /home/admin1/f1tenth_final/install/setup.bash
fi
set -u

if [[ -e "${BAG_ROOT}/${RUN_NAME}" ]]; then
  TS="$(date +%Y%m%d_%H%M%S)"
  echo "[Warning] ${BAG_ROOT}/${RUN_NAME} already exists! Saving to ${RUN_NAME}_${TS} instead."
  RUN_NAME="${RUN_NAME}_${TS}"
fi

echo "================================================================="
echo "  Recording ALL ROS 2 Topics -> ${BAG_ROOT}/${RUN_NAME}"
echo "  Press Ctrl + C to stop and save recording."
echo "================================================================="

cd "${BAG_ROOT}"
exec ros2 bag record -a -o "${RUN_NAME}"
