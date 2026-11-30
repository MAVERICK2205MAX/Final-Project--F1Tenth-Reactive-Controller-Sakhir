#!/usr/bin/env bash
set -euo pipefail

if ! command -v wmctrl >/dev/null 2>&1; then
  echo "[Error] wmctrl is not installed. Install it with:"
  echo "  sudo apt update && sudo apt install -y wmctrl"
  exit 1
fi

export DISPLAY="${DISPLAY:-:0}"

# 1920x1080 layout:
# - RViz2: Left ~75% (x=0, y=0, w=1440, h=1040)
# - F1TENTH Sakhir Telemetry HUD: Top-right (x=1445, y=0, w=475, h=460), Always on Top
# - Rosbag Demo Terminal: Bottom-right (x=1445, y=470, w=475, h=570)

if wmctrl -l | grep -qi "RViz"; then
  wmctrl -r "RViz" -b remove,maximized_vert,maximized_horz || true
  wmctrl -r "RViz" -e 0,0,0,1440,1040 || true
  echo "[OK] Positioned RViz2 (left 75%: 1440x1040)"
else
  echo "[Skip] RViz2 window not found"
fi

if wmctrl -l | grep -qi "F1TENTH Sakhir Telemetry HUD"; then
  wmctrl -r "F1TENTH Sakhir Telemetry HUD" -b add,above || true
  wmctrl -r "F1TENTH Sakhir Telemetry HUD" -e 0,1445,0,475,460 || true
  echo "[OK] Positioned Telemetry HUD (top-right, Always on Top)"
else
  echo "[Skip] Telemetry HUD window not found"
fi

# Position the active/demo terminal in bottom-right if titled or current
TERM_WIN=$(wmctrl -l | grep -iE "rosbag|video_demo|Terminal|admin1@" | tail -n 1 | awk '{print $1}' || true)
if [[ -n "${TERM_WIN}" ]]; then
  wmctrl -i -r "${TERM_WIN}" -b remove,maximized_vert,maximized_horz || true
  wmctrl -i -r "${TERM_WIN}" -e 0,1445,470,475,570 || true
  echo "[OK] Positioned Terminal (${TERM_WIN}) in bottom-right"
else
  echo "[Skip] Terminal window not found"
fi
