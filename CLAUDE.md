# dog_nav_with_relocalization

四足机器人 ROS 2 导航工作区（由 pb2025_sentry_ws 改造），部署在外部 Orin，Ubuntu 22.04 + ROS 2 Humble。详细部署说明见 [README.md](README.md)。

## 关键约定

- **命名空间**：导航栈话题统一加 `/gydog/` 前缀（`/gydog/tf`、`/gydog/tf_static`、`/gydog/map`、`/gydog/odometry`、`/gydog/cmd_vel`、`/gydog/terrain_map`、`/gydog/terrain_map_ext` 等）；不要影响机器狗自身的 `/tf`、`/map`、`/joy`。无雷达启动文件 `rm_navigation_reality_no_lidar_launch.py` 的 `namespace` 默认 `gydog`。
- **雷达数据**：直接使用机器狗发布的全局话题 `/rslidar_points`、`/rslidar_imu_data`，外部 Orin 不启动 `rslidar_sdk` / `livox_ros_driver2`（Point-LIO 配置中是绝对话题名，不加前缀）。`nav.sh`、`map_build.sh` 等根目录脚本不修改 `ROS_DOMAIN_ID`，启动前需自行与该机狗一致（现场常用 `5`）；`record_nav_debug.sh` 默认 `ROS_DOMAIN_ID=5`。
- **TF 坐标系**：`map -> odom -> base_footprint -> gimbal_yaw`，雷达系 `front_mid360`；地图/里程计由 `small_gicp_relocalization`（`map->odom`）与 Point-LIO/loam_interface 提供，导航栈 TF 与机器人模型（`robot_description`、URDF + `robot_state_publisher` + 零位 `joint_state_publisher`，由 `pb2025_robot_description` 提供）发布在 `/gydog/tf`、`/gydog/tf_static`。
- **重定位**：`small_gicp_relocalization` 使用先验 PCD + 当前 `registered_scan`，已启用 Quatro 粗配准（`use_quatro: True`，包位于 `src/pb2025_sentry_nav/Quatro`）。
- **控制链**：`controller_server`（RPP 控制器，`allow_reversing: true`）→ `velocity_smoother`（限幅前后 `0.6/-0.5`、横移 `±0.4`、偏航 `±0.85`）→ `/gydog/cmd_vel`；Nav2 输出直接为 `/gydog/cmd_vel`。
- **速度桥接**：`gy_velocity_bridge` 默认订阅绝对话题 `/gydog/cmd_vel`（reliable/volatile/深度 1，50 ms 周期，450 ms 超时，`yaw_mode=off`），换轴后调用运控 SDK；ROS 系 `linear.x` 前进、`linear.y` 横移、`angular.z` 偏航。现场限幅：前进 `+1.5`、后退 `-0.5` m/s、横移 `±0.4` m/s、偏航 `±0.85` rad/s。诊断话题 `/gy_bridge/{cmd_raw,cmd_limited,sdk_command,status}`，故障复位服务 `/gy_velocity_bridge/reset_fault`；详见 [src/gy_velocity_bridge/README.md](src/gy_velocity_bridge/README.md)。
- **无显示环境**：脚本检测到无 `DISPLAY`/`WAYLAND_DISPLAY` 时自动关闭 RViz，可用 `USE_RVIZ=True/False` 覆盖。
- **当前范围**：雷达与机器人固连、无云台运动、无视觉；云台/串口/手柄/旧控制器相关包（`initial_joint_state_publisher_ros2`、`standard_robot_pp_ros2`、`fake_vel_transform`、`pb_teleop_twist_joy`、`pb_omni_pid_pursuit_controller`、`teleop_gimbal_keyboard`）已移除。

## 常用命令

```bash
# 构建（改 yaml/launch 无需重建，--symlink-install 已生效）
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 2
colcon build --packages-select gy_velocity_bridge --cmake-args -DBUILD_TESTING=OFF

# 建图 / 导航（map_build.sh 默认 world: none；nav.sh 默认 world: sys3）
./map_build.sh [world]           # 可加 NAMESPACE= / WORLD= / USE_RVIZ= / USE_ROBOT_STATE_PUB=
./nav.sh [world]                 # 可加 MAP_FILE= / PRIOR_PCD_FILE= / USE_RVIZ= / USE_ROBOT_STATE_PUB=

# 桥接：dry-run 只打印不动车；sdk 模式会驱动实车
bash src/gy_velocity_bridge/start.sh --dry-run
./bridge_start.sh                # 等价于 start.sh（sdk 实车模式，会动实车）

# 保存地图 / 发布测试速度（0.1 m/s 三段 + 归零，目标 /gydog/cmd_vel）
./save_map.sh                    # 输出 2.pgm / 2.yaml 到当前目录
./shell/test_cmd_vel_pub.sh

# 关闭本工作空间拉起的 ROS 2 节点（可加 --dry-run 预览）
./kill_node.sh

# 录制调试 bag（默认录控制链、/gy_bridge/*、/gydog/odometry、TF、/odom_leg 等）
./record_nav_debug.sh [bag_name]
RECORD_RELOCALIZATION=1 ./record_nav_debug.sh    # 加录 GICP/Point-LIO/原始雷达（重定位调试）
RECORD_PERCEPTION=1 ./record_nav_debug.sh        # 加录地形分析输入输出与代价地图
RECORD_POINTCLOUD=1 / RECORD_RAW_ODOM=1 / RECORD_ROBOT_TF=1 ./record_nav_debug.sh

# 标定 Point-LIO 初始重力（采集 /rslidar_imu_data 并回写 nav2_params.yaml）
./calibrate_gravity.sh
```

地图与先验点云默认路径：`src/pb2025_sentry_nav/pb2025_nav_bringup/{map,pcd}/reality/<world>.{yaml,pcd}`（现有 `sys`、`sys2`、`sys3`、`2`）。当前 `nav2_params.yaml` 为 RPP 控制器配置。

## 主要话题（导航栈，均在 `/gydog/` 下）

- 控制：`/gydog/cmd_vel_controller`、`/gydog/cmd_vel`、`/gydog/cmd_spin`
- 定位/里程计：`/gydog/odometry`、`/gydog/lidar_odometry`、`/gydog/aft_mapped_to_init`、`/gydog/registered_scan`、`/gydog/sensor_scan`、`/gydog/cloud_registered`、`/gydog/cloud_registered_body`
- 地图/感知：`/gydog/map`、`/gydog/terrain_map`、`/gydog/terrain_map_ext`、`/gydog/local_costmap/costmap`、`/gydog/global_costmap/costmap`
- 规划/交互：`/gydog/plan`、`/gydog/local_plan`、`/gydog/lookahead_point`、`/gydog/initialpose`、`/gydog/tf`、`/gydog/tf_static`
- 机器狗全局话题（共享，非 `/gydog/`）：`/rslidar_points`、`/rslidar_imu_data`、`/odom_leg`、`/tf`、`/tf_static`

## 主要目录

- `src/gy_velocity_bridge/` — 速度与运控 SDK 桥接（C++，带 SDK 客户端目录与 start.sh）
- `src/pb2025_sentry_nav/` — 导航栈子包：`pb2025_nav_bringup`（launch/params/map/pcd）、`point_lio`、`loam_interface`、`sensor_scan_generation`、`small_gicp_relocalization`、`Quatro`、`terrain_analysis`、`terrain_analysis_ext`、`pb_nav2_plugins`、`pointcloud_to_laserscan`、`livox_ros_driver2` 等
- `src/pb2025_sentry_behavior_group/`（平级子包：`pb2025_sentry_behavior` 决策包、`pb_rm_interfaces`、`auto_aim_interfaces` 接口包）、`src/pb2025_robot_description/`（导航 URDF/TF 与 RViz 模型）、`src/rmu_gazebo_simulator/`
- `src/tools/`（`pcd2pgm`、`rosbag2_composable_recorder`）、`src/dependencies/`、`src/pb2025_sentry_bringup/`（旧版完整 sentry 启动，实车导航未使用）
- `shell/` — 旧版/仿真启动脚本（未加 `/gydog/` 命名空间、部分引用旧路径 `rslidar_ws`，仅作参考；实车入口用根目录 `nav.sh` / `map_build.sh`）
- 根目录脚本：`nav.sh`、`map_build.sh`、`save_map.sh`、`bridge_start.sh`、`calibrate_gravity.sh`、`record_nav_debug.sh`、`kill_node.sh`

## 工作规则

1. **先定位根因再改**：先看日志/bag/话题状态复现问题，不要试错式乱改。
2. **最小改动**：只改与任务直接相关的代码，不顺手重构或格式化；发现的既有问题只说明不删除；自己改动产生的孤儿引用要清理。
3. **完成前验证**：声称完成或修复前必须运行实际验证命令并给出输出（C++ 改动 `colcon build`；脚本/节点改动实际启动或 `ros2 topic echo` 等）。
4. **省上下文**：大范围代码检索用 Explore 子代理；多步任务先给简短计划，每步带验证方式。
5. **ROS2 状态查询**优先使用已配置的 ros2 MCP（`.mcp.json` / `.vscode/mcp.json`）；MCP 不可用时再用 `ros2` CLI。
