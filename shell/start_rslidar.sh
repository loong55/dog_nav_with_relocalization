#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

set +u
source /opt/ros/humble/setup.bash
source install/setup.bash

if [[ -f "src/pb2025_sentry_nav/point_lio/rslidar_ws/install/setup.bash" ]]; then
  source src/pb2025_sentry_nav/point_lio/rslidar_ws/install/setup.bash
else
  echo "[start_rslidar] ERROR: missing rslidar_ws install/setup.bash" >&2
  exit 1
fi
set -u

ros2 launch rslidar_sdk start.py "$@"
