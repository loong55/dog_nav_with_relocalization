#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

set +u
source /opt/ros/humble/setup.bash
source install/setup.bash

if [[ -f "src/pb2025_sentry_nav/point_lio/rslidar_ws/install/setup.bash" ]]; then
  source src/pb2025_sentry_nav/point_lio/rslidar_ws/install/setup.bash
fi
set -u

START_RSLIDAR_MODE="${START_RSLIDAR_MODE:-auto}" # auto|true|false
case "${START_RSLIDAR_MODE}" in
  auto)
    if ros2 topic list 2>/dev/null | grep -qx "/rslidar_points"; then
      START_RSLIDAR="False"
    else
      START_RSLIDAR="True"
    fi
    ;;
  true|TRUE|True|1|yes|YES|Yes)
    START_RSLIDAR="True"
    ;;
  false|FALSE|False|0|no|NO|No)
    START_RSLIDAR="False"
    ;;
  *)
    echo "[start_point_lio] ERROR: invalid START_RSLIDAR_MODE='${START_RSLIDAR_MODE}', expected auto|true|false" >&2
    exit 2
    ;;
esac

if [[ "${START_RSLIDAR}" == "True" ]] && ! ros2 pkg prefix rslidar_sdk >/dev/null 2>&1; then
  echo "[start_point_lio] ERROR: rslidar_sdk package not found. Build/source rslidar_ws first." >&2
  exit 1
fi

echo "[start_point_lio] start_rslidar:=${START_RSLIDAR}"
ros2 launch point_lio point_lio_sequential.launch.py \
  start_rslidar:="${START_RSLIDAR}" \
  "$@"
