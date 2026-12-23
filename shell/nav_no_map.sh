#!/bin/bash

# 可选值示例：nav2_params.yaml / nav2_params_mppi.yaml
# NAV2_PARAMS_NAME="nav2_params.yaml"
NAV2_PARAMS_NAME="nav2_params_mppi.yaml"
source /opt/ros/humble/setup.bash
source install/setup.bash
if [ -f "/home/jetson/dog_nav/src/pb2025_sentry_nav/point_lio/rslidar_ws/install/setup.bash" ]; then
	source /home/jetson/dog_nav/src/pb2025_sentry_nav/point_lio/rslidar_ws/install/setup.bash
else
	echo "[nav_no_map] WARN: rslidar_ws install/setup.bash not found, rslidar_sdk may be unavailable."
fi
export ROS_DOMAIN_ID=5  # 宿主机在 5 号网段

USE_ROBOT_STATE_PUB=True

echo "[nav_no_map] Using nav2 params: ${NAV2_PARAMS_NAME}"
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py slam:=True use_robot_state_pub:=${USE_ROBOT_STATE_PUB} use_rslidar:=True params_name:=${NAV2_PARAMS_NAME} &
sleep 5

## 守家行为树
# ros2 launch pb2025_sentry_behavior pb2025_sentry_behavior_launch.py \
#     pose:=pose_in.yaml \
#     target_tree:=2026rmuc_in \
#     use_sim_time:=False \

## 出家行为树
ros2 launch pb2025_sentry_behavior pb2025_sentry_behavior_launch.py \
    pose:=pose_out.yaml \
    target_tree:=2026rmuc_out \
    use_sim_time:=False \