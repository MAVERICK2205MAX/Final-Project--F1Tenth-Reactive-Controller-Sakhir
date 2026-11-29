#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${WS_DIR}"

# Ensure no previous simulation instance overlaps on ROS 2 topics
# Note: use [x] regex with pkill -f because Linux /proc/<pid>/comm truncates names at 15 chars
pkill -9 -f "[r]os2 launch f1tenth_sakhir_ftg" 2>/dev/null || true
pkill -9 -f "[m]ulti_agent_gym_bridge" 2>/dev/null || true
pkill -9 -f "[f]tg_controller" 2>/dev/null || true
pkill -9 -f "[l]ap_timer_hud" 2>/dev/null || true
pkill -9 -f "[s]akhir_visualizer" 2>/dev/null || true
pkill -9 -f "[r]viz2.*sakhir\.rviz" 2>/dev/null || true
pkill -9 -f "[m]ap_server" 2>/dev/null || true
pkill -9 -f "[l]ifecycle_manager" 2>/dev/null || true
pkill -9 -f "[r]obot_state_publisher" 2>/dev/null || true
sleep 0.5

set +u
source /opt/ros/humble/setup.bash
if [[ ! -f "${WS_DIR}/install/setup.bash" ]]; then
  echo "[Build] Compiling f1tenth_sakhir_ftg workspace..."
  colcon build --base-paths src --symlink-install --packages-select f1tenth_sakhir_ftg
fi
source "${WS_DIR}/install/setup.bash"
set -u

echo "================================================================="
echo "  F1TENTH Sakhir — Challenge 2: Dynamic Overtaking (4 Robots)"
echo "  Student: ISLAM KAZI MD MAJHARUL (ID: 20251588)"
echo "  Formation: ego (0m) -> opp_1 (+5m) -> opp_2 (+10m) -> opp_3 (+15m)"
echo "  Target : Overtake opponents & complete 10 consecutive laps, 0 collisions"
echo "================================================================="
exec ros2 launch f1tenth_sakhir_ftg challenge2_dynamic_launch.py "$@"
