#!/bin/zsh

# Start mapping in real world
source install/setup.zsh
if [ -f "src/pb2025_sentry_nav/point_lio/rslidar_ws/install/setup.zsh" ]; then
  source src/pb2025_sentry_nav/point_lio/rslidar_ws/install/setup.zsh
elif [ -f "src/pb2025_sentry_nav/point_lio/rslidar_ws/install/setup.bash" ]; then
  source src/pb2025_sentry_nav/point_lio/rslidar_ws/install/setup.bash
fi

ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
world:=none \
slam:=True \
use_robot_state_pub:=True \
use_point_lio_sequential:=True

# world:=none
# 地图/场景名。会影响默认加载的地图与先验点云路径（通常是 .../map/reality/<world>.yaml、.../pcd/reality/<world>.pcd）。
# 你这里 none 一般表示不使用预置地图名（建图场景常这样设）。

# slam:=True
# 开启 SLAM（实时建图）模式，而不是纯定位导航模式。

# use_robot_state_pub:=True
# 启动 robot_state_publisher，发布机器人连杆 TF（由 URDF+关节状态生成）。

# use_point_lio_sequential:=True
# 启用你刚接入的“顺序启动”链路：通过 point_lio_sequential.launch.py 先起雷达驱动，再起 Point-LIO。
# 同时会避免在 rm_navigation_reality_launch.py 里重复再起 rslidar_sdk/livox_ros_driver2 以及内置的 point_lio 节点。