# dog_nav_with_relocalization

四足机器人 ROS 2 导航工作区（由 pb2025_sentry_ws 改造），部署在外部 Orin，Ubuntu 22.04 + ROS 2 Humble。详细部署说明见 [README.md](README.md)。

## 关键约定

- **命名空间**：导航栈话题统一加 `/gydog/` 前缀（`/gydog/tf`、`/gydog/tf_static`、`/gydog/map`、`/gydog/odometry`、`/gydog/cmd_vel`、`/gydog/terrain_map`）；不要影响机器狗自身的 `/tf`、`/map`、`/joy`。
- **雷达数据**：直接使用机器狗发布的 `/rslidar_points`、`/rslidar_imu_data`，外部 Orin 不启动 `rslidar_sdk`。需要与机器狗 `ROS_DOMAIN_ID` 一致（`start_all.sh` 默认 `5`）。
- **速度桥接**：`gy_velocity_bridge` 默认订阅 `/gydog/cmd_vel`（reliable/volatile/深度 1，50 ms 周期，450 ms 超时），换轴后调用运控 SDK；ROS 系 `linear.x` 前进、`linear.y` 横移、`angular.z` 偏航。现场限幅与诊断话题（`/gy_bridge/*`）见 [src/gy_velocity_bridge/README.md](src/gy_velocity_bridge/README.md)。
- **无显示环境**：脚本检测到无 `DISPLAY`/`WAYLAND_DISPLAY` 时自动关闭 RViz，可用 `USE_RVIZ=True/False` 覆盖。

## 常用命令

```bash
# 构建（改 yaml/launch 无需重建，--symlink-install 已生效）
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 2
colcon build --packages-select gy_velocity_bridge --cmake-args -DBUILD_TESTING=OFF

# 建图 / 导航（默认 world: slam=none，nav=sys2；可用 MAP_FILE / PRIOR_PCD_FILE 指定）
./gydog_slam.sh [world]
./gydog_nav.sh [world]

# 桥接：dry-run 只打印不动车；sdk 模式会驱动实车
bash src/gy_velocity_bridge/start.sh --dry-run
./gydog_bridge_start.sh          # 等价于 start.sh（sdk 实车模式）

# 保存地图 / 发布测试速度
./gydog_save_map.sh
./test_cmd_vel_pub.sh
```

地图与先验点云默认路径：`src/pb2025_sentry_nav/pb2025_nav_bringup/{map,pcd}/reality/<world>.{yaml,pcd}`。

## 主要目录

- `src/gy_velocity_bridge/` — 速度与运控 SDK 桥接（C++，带 SDK 客户端目录与 start.sh）
- `src/pb2025_sentry_nav/` — nav2、Point-LIO、terrain_analysis、small_gicp_relocalization、pb2025_nav_bringup（launch/params/map/pcd）
- `src/pb2025_sentry_behavior/`、`src/standard_robot_pp_ros2/`、`src/pb2025_robot_description/`、`src/rmu_gazebo_simulator/`

## 工作规则

1. **先定位根因再改**：先看日志/bag/话题状态复现问题，不要试错式乱改。
2. **最小改动**：只改与任务直接相关的代码，不顺手重构或格式化；发现的既有问题只说明不删除；自己改动产生的孤儿引用要清理。
3. **完成前验证**：声称完成或修复前必须运行实际验证命令并给出输出（C++ 改动 `colcon build`；脚本/节点改动实际启动或 `ros2 topic echo` 等）。
4. **省上下文**：大范围代码检索用 Explore 子代理；多步任务先给简短计划，每步带验证方式。
5. **ROS2 状态查询**优先使用已配置的 ros2 MCP（`.vscode/mcp.json`）；MCP 不可用时再用 `ros2` CLI。
