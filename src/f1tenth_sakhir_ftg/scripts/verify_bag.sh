#!/usr/bin/env bash
set -euo pipefail

RUN_NAME="${1:-f1tenth_run_01}"
BAG_DIR="/home/admin1/f1tenth_final/rosbags/${RUN_NAME}"

if [[ ! -d "${BAG_DIR}" ]]; then
  echo "[FAIL] Bag folder not found: ${BAG_DIR}"
  exit 1
fi

set +u
source /opt/ros/humble/setup.bash
set -u

echo "================================================================="
echo "  ROS 2 Bag Info: ${BAG_DIR}"
echo "================================================================="
INFO_OUT="$(ros2 bag info "${BAG_DIR}")"
echo "${INFO_OUT}"
echo ""
echo "=== Key Topic Check (> 0 messages) ==="

ALL_OK=1
for TOPIC in "/scan" "/odom" "/drive" "/tf"; do
  LINE="$(echo "${INFO_OUT}" | grep -E "Topic: ${TOPIC}[[:space:]]" || true)"
  if [[ -z "${LINE}" ]]; then
    echo "  [FAIL] ${TOPIC} : MISSING"
    ALL_OK=0
  else
    CNT="$(echo "${LINE}" | sed -n 's/.*Count: \([0-9]*\).*/\1/p')"
    if [[ -n "${CNT}" && "${CNT}" -gt 0 ]]; then
      echo "  [PASS] ${TOPIC} : ${CNT} messages"
    else
      echo "  [FAIL] ${TOPIC} : 0 messages"
      ALL_OK=0
    fi
  fi
done

echo ""
if [[ "${ALL_OK}" -eq 1 ]]; then
  echo "RESULT: PASS — All required topics recorded."
else
  echo "RESULT: FAIL — One or more required topics missing or empty."
  exit 1
fi
