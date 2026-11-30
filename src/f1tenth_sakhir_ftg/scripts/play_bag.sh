#!/usr/bin/env bash
set -uo pipefail

RUN_NAME="${1:-f1tenth_run_01}"
RATE_FLAG="${2:-}"
WS_DIR="/home/admin1/f1tenth_final"
BAG_DIR="${WS_DIR}/rosbags/${RUN_NAME}"

if [[ ! -d "${BAG_DIR}" ]]; then
  echo "[Error] Bag folder not found: ${BAG_DIR}"
  exit 1
fi

pkill -f "rviz2|lap_timer_hud|robot_state_publisher|ros2 bag play" || true
sleep 0.5

set +u
source /opt/ros/humble/setup.bash
if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
  source "${WS_DIR}/install/setup.bash"
fi
set -u

export DISPLAY="${DISPLAY:-:0}"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"

PKG_SHARE="$(ros2 pkg prefix f1tenth_sakhir_ftg)/share/f1tenth_sakhir_ftg"
RVIZ_CFG="${PKG_SHARE}/rviz/sakhir.rviz"
XACRO_PATH="${PKG_SHARE}/urdf/racecar.xacro"
CSV_PATH="${PKG_SHARE}/maps/sakhir_centerline.csv"

if [[ ! -f "${XACRO_PATH}" ]]; then
  echo "[Error] racecar.xacro not found at: ${XACRO_PATH}"
  exit 1
fi

PIDS=()
cleanup() {
  for p in "${PIDS[@]:-}"; do
    kill "$p" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

# Start all 4 robot_state_publishers so 3D car models always appear in RViz2 during replay
for SPEC in \
  "ego_racecar|0.92 0.12 0.10 1.0|/ego_robot_description" \
  "opp1|0.15 0.55 1.0 1.0|/opp1_robot_description" \
  "opp2|1.0 0.55 0.10 1.0|/opp2_robot_description" \
  "opp3|0.15 0.85 0.40 1.0|/opp3_robot_description"
do
  IFS='|' read -r NS RGBA DESC_TOPIC <<< "${SPEC}"
  URDF_XML="$(xacro "${XACRO_PATH}" "car_name:=${NS}" "body_rgba:=${RGBA}" 2>/dev/null)" || {
    echo "[Warning] xacro failed for ${NS}, skipping robot_state_publisher"
    continue
  }
  ros2 run robot_state_publisher robot_state_publisher --ros-args \
    -r "__node:=${NS}_state_publisher" \
    -r "/robot_description:=${DESC_TOPIC}" \
    -p "robot_description:=${URDF_XML}" >/dev/null 2>&1 &
  PIDS+=($!)
done

sleep 0.5

# Start Telemetry HUD
ros2 run f1tenth_sakhir_ftg lap_timer_hud --ros-args \
  -p "num_agent:=4" \
  -p "agent_namespaces:=['ego_racecar','opp1','opp2','opp3']" \
  -p "centerline_csv:=${CSV_PATH}" \
  -p "challenge_title:=Bag Replay (${RUN_NAME})" &
PIDS+=($!)

# Start RViz2
rviz2 -d "${RVIZ_CFG}" >/dev/null 2>&1 &
PIDS+=($!)

echo "Waiting 3s for RViz2 + HUD to load..."
sleep 3.0

if [[ "${RATE_FLAG}" == "--half" ]]; then
  echo "Replaying ${BAG_DIR} at 0.5x speed (RViz2 + 4 Cars + Telemetry HUD)..."
  ros2 bag play "${BAG_DIR}" --rate 0.5
else
  echo "Replaying ${BAG_DIR} at 1.5x speed (RViz2 + 4 Cars + Telemetry HUD)..."
  ros2 bag play "${BAG_DIR}" --rate 1.5
fi
