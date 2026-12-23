# gydog_nav

## 1. 项目介绍

四足机器人 ROS 2 导航框架（由 `pb2025_sentry_ws` 改造），运行在外部 Orin（Ubuntu 22.04 + ROS 2 Humble），
包含导航、重定位、地形分析、决策与速度桥接模块。

当前部署形态：
- 机器狗提供雷达与 IMU 话题，外部 Orin 不启动雷达驱动；
- 雷达与机器人固连（无云台运动），不依赖机器狗自身的 `/tf`；
- 通过 `gy_velocity_bridge` 将 `/gydog/cmd_vel` 发送给机器狗运控 SDK；
- 无视觉，`auto_aim_interfaces` 仅作为决策包编译依赖保留。

注：`src/pb2025_sentry_nav/point_lio/rslidar_ws/src/rslidar_sdk/config/config.yaml`
`host_address: 0.0.0.0`（绑定 eno1 实际 IP；Orin IP `192.168.1.102`）。

## 2. Quick Start

### 2.0 外部 Orin 部署约定

- 导航栈话题统一加 `/gydog/` 前缀（`/gydog/tf`、`/gydog/tf_static`、`/gydog/map`、
  `/gydog/odometry`、`/gydog/cmd_vel`、`/gydog/terrain_map` 等），不影响机器狗自身的
  `/tf`、`/map`、`/joy`；入口 launch 为
  [rm_navigation_reality_no_lidar_launch.py](./src/pb2025_sentry_nav/pb2025_nav_bringup/launch/rm_navigation_reality_no_lidar_launch.py)
  （默认 `namespace:=gydog`、`use_robot_state_pub:=True`）。
- 雷达数据直接使用机器狗发布的全局话题 `/rslidar_points`、`/rslidar_imu_data`，
  外部 Orin 不启动 `rslidar_sdk` / `livox_ros_driver2` 驱动。
- TF 与机器人模型由 `pb2025_robot_description`（URDF）+ `robot_state_publisher` +
  `joint_state_publisher`（默认零位关节角）发布在 `/gydog/tf`、`/gydog/tf_static`，
  `/gydog/robot_description` 供 RViz RobotModel 显示。
- 启动前需自行设置与机器狗一致的 `ROS_DOMAIN_ID`（现场常用 `5`）；根目录脚本**不会**修改它。
  可用 `ros2 topic list` 确认能看到 `/rslidar_points` 和 `/rslidar_imu_data`。

建图（默认 `world:=none`、`slam:=True`）：

```bash
./map_build.sh                 # 使用默认 world
WORLD:=scene_name ./map_build.sh
```

导航（默认 `world:=sys3`、`slam:=False`）：

```bash
./nav.sh                       # 使用默认 world 与地图
./nav.sh scene_name
MAP_FILE:=/path/to/map.yaml PRIOR_PCD_FILE=/path/to/map.pcd ./nav.sh
```

> [!NOTE]
> 脚本检测到 `DISPLAY`/`WAYLAND_DISPLAY` 时默认开启 RViz，无显示环境自动关闭，也可用
> `USE_RVIZ=True/False` 强制指定。默认地图/先验点云位于
> `src/pb2025_sentry_nav/pb2025_nav_bringup/{map,pcd}/reality/<world>.{yaml,pcd}`。

常用辅助脚本（均在根目录）：

```bash
./save_map.sh                  # 保存 /gydog 当前地图（输出 2.pgm / 2.yaml 到当前目录）
./calibrate_gravity.sh         # 采集 /rslidar_imu_data 并回写 nav2_params.yaml 初始重力
./kill_node.sh                 # 关闭本工作空间拉起的 ROS 2 节点（可加 --dry-run 预览）
```

### 2.1 Setup Environment

- Ubuntu 22.04 + ROS 2 Humble
- 安装 [small_gicp](https://github.com/koide3/small_gicp)（重定位依赖）：

    ```bash
    sudo apt install -y libeigen3-dev libomp-dev
    git clone https://github.com/koide3/small_gicp.git
    cd small_gicp && mkdir build && cd build
    cmake .. -DCMAKE_BUILD_TYPE=Release && make -j
    sudo make install
    ```

- 仿真/可视化的其余依赖（Gazebo Fortress、OpenVINO 等）仅在使用 `rmu_gazebo_simulator` 时需要，实车导航可不装。

### 2.2 Create Workspace

```bash
sudo apt install git-lfs
git clone https://github.com/loong55/dog_nav_with_relocalization.git
cd dog_nav_with_relocalization
```

### 2.3 Build

```bash
rosdep install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 2
```

> [!NOTE]
> 使用 `--symlink-install` 后，修改 launch/yaml 参数无需重复构建，重启节点即可生效。

### 2.4 控制桥接与测试

```bash
bash src/gy_velocity_bridge/start.sh --dry-run   # 仅打印，不动车
./bridge_start.sh                                # sdk 实车模式，会驱动实车
./shell/test_cmd_vel_pub.sh                      # 向 /gydog/cmd_vel 发 0.1 m/s 三段测试速度
```

接管实车时需确认上游无非零速度、控制权与急停正常；桥接细节、诊断话题与故障复位见
[src/gy_velocity_bridge/README.md](./src/gy_velocity_bridge/README.md)。

## 3. 常用调试

### 3.1 录制调试 bag

```bash
./record_nav_debug.sh [bag_name]                  # 控制链、桥接诊断、/gydog/odometry、TF 等
RECORD_RELOCALIZATION=1 ./record_nav_debug.sh     # 加录重定位全链路与原始雷达/IMU
RECORD_PERCEPTION=1 ./record_nav_debug.sh         # 加录地形分析与代价地图
RECORD_POINTCLOUD=1 ./record_nav_debug.sh         # 加录点云等大体积话题
RECORD_RAW_ODOM=1 ./record_nav_debug.sh           # 加录 Point-LIO 原始高频里程计
```

录制默认 `ROS_DOMAIN_ID=5`（可用环境变量覆盖），bag 保存到 `bags/`。

### 3.2 其它调试入口

- 行为树决策：`ros2 launch pb2025_sentry_behavior pb2025_sentry_behavior_launch.py`
  （示例见 `shell/nav_no_map.sh`）。
- 地图转换：`ros2 launch pcd2pgm pcd2pgm_launch.py`。
- Point-LIO / 雷达驱动单独启动：`shell/start_point_lio.sh`、`shell/start_rslidar.sh`。
- `shell/` 下其余脚本为旧版/仿真启动脚本（未加 `/gydog/` 命名空间、可能引用旧路径或旧参数），仅作参考；
  实车入口使用根目录 `nav.sh` / `map_build.sh`。

### 3.3 Rosbag

```bash
ros2 bag record -o nav_$(date +%Y%m%d_%H%M%S) \
  /gydog/cmd_vel /gy_bridge/cmd_raw /gy_bridge/cmd_limited \
  /gy_bridge/sdk_command /gy_bridge/status /odom_leg
```

回放时如需按 bag 时间运行其他节点，加 `--clock` 并设置 `use_sim_time:=True`。

## 4. 主要包与目录

- `gy_velocity_bridge/` — 速度桥接与运控 SDK，订阅 `/gydog/cmd_vel`
- `pb2025_sentry_nav/` — 导航栈子包：`pb2025_nav_bringup`、`point_lio`、`loam_interface`、
  `sensor_scan_generation`、`small_gicp_relocalization`、`Quatro`、`terrain_analysis`、
  `terrain_analysis_ext`、`pb_nav2_plugins`、`pointcloud_to_laserscan`、`livox_ros_driver2` 等
- `pb2025_sentry_behavior_group/` — 平级子包：`pb2025_sentry_behavior`（决策行为树）、
  `pb_rm_interfaces`、`auto_aim_interfaces`
- `pb2025_robot_description/` — 机器人 xmacro/URDF 与 `robot_state_publisher` 启动，提供导航 TF 与 RViz 模型
- `interfaces` 相关包已并入 `pb2025_sentry_behavior_group/`
- `tools/` — `pcd2pgm`、`rosbag2_composable_recorder`
- `dependencies/` — 第三方依赖（`BehaviorTree.ROS2`、`joint_state_publisher`、`sdformat_tools`、`rmoss_*` 等）
- `shell/` — 旧版/仿真启动脚本
