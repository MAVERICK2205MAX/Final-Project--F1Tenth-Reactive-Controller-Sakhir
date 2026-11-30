#!/usr/bin/env bash
set -uo pipefail

WS_DIR="/home/admin1/f1tenth_final"
BAG_ROOT="${WS_DIR}/rosbags"
BAG_NAME="${1:-f1tenth_run_01}"

set +u
source /opt/ros/humble/setup.bash
if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
  source "${WS_DIR}/install/setup.bash"
fi
set -u

mkdir -p "${BAG_ROOT}"
cd "${BAG_ROOT}"

if [[ -e "${BAG_ROOT}/${BAG_NAME}" ]]; then
  echo "[Prep] Removing old ${BAG_ROOT}/${BAG_NAME}..."
  rm -rf "${BAG_ROOT}/${BAG_NAME}"
fi

echo ""
echo "================================================================="
echo "  === STEP 1: RECORDING ROS 2 BAG (${BAG_NAME}) ==="
echo "================================================================="
echo "Recording all topics into: ${BAG_ROOT}/${BAG_NAME}"
echo "Press Ctrl + C when 10 laps are complete to stop recording and continue to Step 2."
echo ""

# Trap SIGINT so Ctrl+C stops ros2 bag record cleanly and proceeds to Step 2
STOP_RECORD=0
trap 'STOP_RECORD=1' INT

ros2 bag record -a -o "${BAG_NAME}" &
REC_PID=$!

while kill -0 "${REC_PID}" 2>/dev/null; do
  if [[ "${STOP_RECORD}" -eq 1 ]]; then
    kill -INT "${REC_PID}" 2>/dev/null || true
    wait "${REC_PID}" 2>/dev/null || true
    break
  fi
  sleep 0.2
done

trap - INT
sleep 1.5

echo ""
echo "================================================================="
echo "  === STEP 2: VERIFYING SAVED ROS 2 BAG ==="
echo "================================================================="
ls -lh "${BAG_NAME}"
echo ""
ros2 bag info "${BAG_NAME}"
echo ""
read -r -p "Press ENTER when ready to replay at 0.5x speed (after stopping live sim)... " _

echo ""
echo "================================================================="
echo "  === STEP 3: REPLAYING ROS 2 BAG AT 0.5x SPEED ==="
echo "================================================================="
while pgrep -f "multi_agent_gym_bridge|ftg_controller" >/dev/null 2>&1; do
  echo "[WARNING] Live simulation is STILL running! Press Ctrl+C in Terminal 1 first."
  read -r -p "Press ENTER after Terminal 1 is stopped... " _
done

echo "Running: ros2 bag play ${BAG_NAME} --rate 1.5"
echo "Press Ctrl + C to stop replay."
echo ""
ros2 bag play "${BAG_NAME}" --rate 1.5
