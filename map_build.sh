#!/usr/bin/env bash
export QT_QPA_PLATFORM=xcb
set -eo pipefail

# Mapping on the external Orin: navigation stack topics are isolated under
# /gydog, while Point-LIO consumes the robot dog's /rslidar_points and
# /rslidar_imu_data directly (no LiDAR driver is started locally).

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

set +u
source /opt/ros/humble/setup.bash
if [[ ! -f "${SCRIPT_DIR}/install/setup.bash" ]]; then
  echo "[gydog_slam] ERROR: install/setup.bash not found. Build the workspace first." >&2
  exit 1
fi
source "${SCRIPT_DIR}/install/setup.bash"
set -u

NAMESPACE="${NAMESPACE:-gydog}"
WORLD="${1:-${WORLD:-none}}"
if [[ -n "${DISPLAY:-}" || -n "${WAYLAND_DISPLAY:-}" ]]; then
  DEFAULT_USE_RVIZ="True"
else
  DEFAULT_USE_RVIZ="False"
fi
USE_RVIZ="${USE_RVIZ:-${DEFAULT_USE_RVIZ}}"
USE_ROBOT_STATE_PUB="${USE_ROBOT_STATE_PUB:-True}"

if command -v ros2 >/dev/null 2>&1; then
  TOPICS="$(ros2 topic list 2>/dev/null || true)"
  if ! grep -qx "/rslidar_points" <<<"${TOPICS}"; then
    echo "[gydog_slam] WARN: /rslidar_points not found. Check the connection to the robot dog and ROS_DOMAIN_ID." >&2
  fi
  if ! grep -qx "/rslidar_imu_data" <<<"${TOPICS}"; then
    echo "[gydog_slam] WARN: /rslidar_imu_data not found. Check the connection to the robot dog and ROS_DOMAIN_ID." >&2
  fi
fi

echo "[gydog_slam] namespace=${NAMESPACE}, world=${WORLD}, use_rviz=${USE_RVIZ}"
ros2 launch pb2025_nav_bringup rm_navigation_reality_no_lidar_launch.py \
  namespace:="${NAMESPACE}" \
  world:="${WORLD}" \
  slam:=True \
  use_robot_state_pub:="${USE_ROBOT_STATE_PUB}" \
  use_rviz:="${USE_RVIZ}"
