#!/bin/zsh

# Start navigation in simulation
source install/setup.zsh

ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
world:=rmuc_2025 \
namespace:=red_standard_robot1 \
slam:=False