#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 1 ]]; then
  echo "Usage: $0 <bag_folder>"
  echo "Example: $0 rosbags/f1tenth_run_01"
  exit 1
fi

BAG_DIR="$1"
if [[ ! -d "${BAG_DIR}" ]]; then
  echo "Error: Bag folder not found: ${BAG_DIR}"
  exit 1
fi

set +u
source /opt/ros/humble/setup.bash
set -u

echo "=== ROS 2 Bag Info: ${BAG_DIR} ==="
ros2 bag info "${BAG_DIR}"

echo ""
echo "=== Replay Commands ==="
echo "Normal speed : ros2 bag play ${BAG_DIR}"
echo "Half speed   : ros2 bag play ${BAG_DIR} --rate 0.5"
