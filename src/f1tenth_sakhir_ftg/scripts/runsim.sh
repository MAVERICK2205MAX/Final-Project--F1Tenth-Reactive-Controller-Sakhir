#!/usr/bin/env bash
set -euo pipefail

WS_DIR="/home/admin1/f1tenth_final"
BAG_ROOT="${WS_DIR}/rosbags"

MODE="full"
RECORD_BAG="false"
BAG_NAME="f1tenth_full_competition"
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --phase1|--static)
      MODE="phase1"
      shift
      ;;
    --phase2|--dynamic)
      MODE="phase2"
      shift
      ;;
    --record)
      RECORD_BAG="true"
      if [[ $# -ge 2 && ! "$2" =~ ^-- ]]; then
        BAG_NAME="$2"
        shift 2
      else
        shift
      fi
      ;;
    --headless)
      EXTRA_ARGS+=("use_rviz:=false" "enable_gui_hud:=false")
      shift
      ;;
    -h|--help)
      echo "Usage: $(basename "$0") [--phase1 | --phase2] [--record [bag_name]] [--headless] [ros2 launch args...]"
      exit 0
      ;;
    *)
      EXTRA_ARGS+=("$1")
      shift
      ;;
  esac
done

# Kill stale ROS/simulation processes from previous runs safely
pkill -f "multi_agent_gym_bridge|ftg_controller|lap_timer_hud|sakhir_visualizer|competition_manager|map_server" || true
sleep 0.4

set +u
source /opt/ros/humble/setup.bash
if [[ ! -f "${WS_DIR}/install/setup.bash" ]]; then
  echo "Building f1tenth_sakhir_ftg..."
  cd "${WS_DIR}"
  colcon build --base-paths src --symlink-install --packages-select f1tenth_sakhir_ftg
fi
source "${WS_DIR}/install/setup.bash"
set -u

export DISPLAY="${DISPLAY:-:0}"

if [[ "${RECORD_BAG}" == "true" ]]; then
  mkdir -p "${BAG_ROOT}"
  if [[ -e "${BAG_ROOT}/${BAG_NAME}" ]]; then
    TS="$(date +%Y%m%d_%H%M%S)"
    echo "[Warning] ${BAG_ROOT}/${BAG_NAME} already exists! Recording to ${BAG_NAME}_${TS} instead."
    BAG_NAME="${BAG_NAME}_${TS}"
  fi
  EXTRA_ARGS+=("record_bag:=true" "bag_name:=${BAG_NAME}")
fi

case "${MODE}" in
  full)
    LAUNCH_FILE="full_competition.launch.py"
    ;;
  phase1)
    LAUNCH_FILE="challenge1_static_launch.py"
    ;;
  phase2)
    LAUNCH_FILE="challenge2_dynamic_launch.py"
    ;;
esac

echo "================================================================="
echo "  F1TENTH Sakhir Reactive Controller Competition (${MODE})"
echo "  Launching: ros2 launch f1tenth_sakhir_ftg ${LAUNCH_FILE}"
echo "================================================================="

exec ros2 launch f1tenth_sakhir_ftg "${LAUNCH_FILE}" "${EXTRA_ARGS[@]}"
