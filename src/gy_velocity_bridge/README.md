# gy_velocity_bridge 0.8.0 · Orin / ROS 2 Humble

解压至工作空间 src/gy_velocity_bridge，避免同时保留同名包。保留包内 SDK 5.0.7 客户端目录。不要与旧节点或总启动文件重复启动。

**start.sh 沿用现场 MODE="sdk"，可直接驱动实车。** 离线查看请先修改为 MODE="dry_run"。原生 ros2 launch 不指定 mode 默认 dry_run。首次启动前确保上游无非零速度，确认独立急停、控制权和本体失联保护。脚本不会发送测试指令。

在工作空间根目录运行 `bash src/gy_velocity_bridge/start.sh`。首次编译并安装，以后复用。切换模式、移动路径或缺少构建标记、可执行文件或所需插件会重新编译。改源码、替换 SDK、更新同版包或外部重建后运行 `bash src/gy_velocity_bridge/start.sh --rebuild`。脚本直接读取源码中的 launch/bridge.launch.xml，编辑后重启生效。外部总 launch 若使用安装目录，请重新安装以同步 XML。

默认 /gydog/cmd_vel，Twist，reliable，volatile，深度 1。yaw_mode=off 采用 Nav2 angular.z，不从 xy 推算。旧 velocity 和 odom 仅显式启用。SDK 顺序 Move(vy,vx,wz)。项目 vx 范围 [-0.49,1.49] m/s，非零绝对值小于 0.2 置零。横移绝对值小于 0.4 m/s，偏航绝对值小于 0.5 rad/s。一般超限按三轴同比缩放，异常大输入按 gross_factor 拒绝。上游需去除旧自旋偏置。一般超限时 vx、vy、wz 乘同一个系数。保留 0.7 的异常输入检查和低速前后分量置零规则。

## Move 故障复位

Move 返回非零或抛异常后结束本次发送会话，重新确认授权后尝试停车，保留节点并打印 FAULT_LOCKED。停止未确认时禁用在线复位，立即人工确认本体状态。控制权丢失等独立故障仍保留原有处理。SDK 返回成功不代表实际静止。

先停止导航、确认机器人已静止，确保上游停止发送非零速度。如果锁定期间收到非零速度，需由上游发送全零速度清除。加载工作空间后在另一终端手动执行（默认命名空间）：

```bash
ros2 service call /gy_velocity_bridge/reset_fault std_srvs/srv/Trigger "{}"
```

服务 success 仅代表复位请求已排队。发送线程确认控制权且无非零指令后打印 RESET OK，丢弃缓存并重新建立会话，等待新速度。故障不会自动恢复。新增 ROS 依赖 std_srvs。首次升级 0.8 将重新编译一次。

周期 50 ms，超时 450 ms，依据历史最大间隔约 369 ms 选取。按单调接收时间在发送周期检查，断流后的第一轮超时检查请求停车。超时后需新指令。并非实际制停时间。若 SDK 调用阻塞、网线断开或上游持续重发旧速度，不能保证本体停车。稳定 20 Hz 后建议按实测间隔缩短超时。

开发测试可在已加载 Humble 的工作空间中手动运行，启动脚本不会执行测试。

```bash
colcon build --packages-select gy_velocity_bridge --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select gy_velocity_bridge
colcon test-result --verbose
```
