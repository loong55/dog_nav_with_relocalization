#!/bin/bash

# 可选值示例：nav2_params.yaml / nav2_params_mppi.yaml
NAV2_PARAMS_NAME="nav2_params.yaml"
USE_RELOCALIZATION="True"

source /opt/ros/humble/setup.bash
source install/setup.bash
if [ -f "/home/jetson/dog_nav/src/pb2025_sentry_nav/point_lio/rslidar_ws/install/setup.bash" ]; then
	source /home/jetson/dog_nav/src/pb2025_sentry_nav/point_lio/rslidar_ws/install/setup.bash
else
	echo "[start_all] WARN: rslidar_ws install/setup.bash not found, rslidar_sdk may be unavailable."
fi
export ROS_DOMAIN_ID=5  # 宿主机在 5 号网段

# Remove known conflicting SDK libusb paths from LD_LIBRARY_PATH for ROS runtime.
if [ -n "${LD_LIBRARY_PATH}" ]; then
	CLEANED_LD_LIBRARY_PATH="$(echo "${LD_LIBRARY_PATH}" | tr ':' '\n' | grep -vE '^/opt/MVS/lib/(32|64)$' | awk 'NF && !seen[$0]++' | paste -sd ':' -)"
	export LD_LIBRARY_PATH="${CLEANED_LD_LIBRARY_PATH}"
fi

# Force system libusb to avoid symbol mismatch with libpcl_io.
export LD_PRELOAD="/lib/x86_64-linux-gnu/libusb-1.0.so.0${LD_PRELOAD:+:${LD_PRELOAD}}"

gnome-terminal -- ros2 launch initial_joint_state_publisher_ros2 initial_joint_state_publisher_ros2.launch.py &
sleep 5


echo "[start_all] Using nav2 params: ${NAV2_PARAMS_NAME}"
echo "[start_all] use_relocalization: ${USE_RELOCALIZATION}"
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py world:=2 slam:=False use_robot_state_pub:=False use_rslidar:=True params_name:=${NAV2_PARAMS_NAME} use_relocalization:=${USE_RELOCALIZATION} &
sleep 5
# ros2 launch pb2025_sentry_behavior pb2025_sentry_behavior_launch.py &    