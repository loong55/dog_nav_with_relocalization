# gy_velocity_bridge 0.9.0 · Orin / ROS 2 Humble / SDK 5.0.7

## 升级和启动

只替换工作空间里的 `src/gy_velocity_bridge`。备份旧包请移出工作空间，保留压缩包内的 SDK 客户端目录。不要与旧桥接或总 launch 重复启动。无需修改 Nav2、厂家服务端或同事的代码。

**原 start.sh 保留 MODE="sdk"，无参数启动会允许实车运动。** 在工作空间根目录可先用以下命令仅打印，核对轴向与 SDK 参数。脚本不发送测试速度。

```bash
bash src/gy_velocity_bridge/start.sh --dry-run
```

退出打印模式、确认上游无非零速度并检查控制权、独立急停和本体失联保护后，实车一键启动用以下命令。

```bash
bash src/gy_velocity_bridge/start.sh
```

首次升级使用新标记 `.gy09_ready`，只编译本包，后续复用。切换模式、移动目录、丢失标记或插件会重新编译。同版本改源码或 SDK 后追加 `--rebuild`。脚本使用源码内的 `launch/bridge.launch.xml`，改 XML 后重启即可。集成方从安装目录启动时要重新安装 XML。直接执行 `ros2 launch gy_velocity_bridge bridge.launch.xml` 默认 dry_run，手动指定 `mode:=sdk` 需已编译 SDK 插件。

## 轴向和速度

默认订阅 `/gydog/cmd_vel`，Twist，reliable、volatile、深度 1。默认 `yaw_mode=off` 直接采用 Nav2 的 angular.z，不从平移推算偏航。保留旧版可选控制器，现场请保持 off。

| 四足轴 | SDK Move 参数 | 默认 input_axes=ros | input_axes=sdk | 现场上限 |
| --- | --- | --- | --- | --- |
| X 横移 | 第 1 个 lm | linear.y | linear.x | ±0.4 m/s |
| Y 前进 | 第 2 个 vm | linear.x | linear.y | −0.5 至 +1.5 m/s |
| W 逆时针为正 | 第 3 个 lrm | angular.z | angular.z | ±0.85 rad/s |

只有在上游已把前进写入 linear.y 时才把 XML 的 `input_axes` 改成 `sdk`。不反转符号。默认收到纯前进 0.3 时，打印应为 `Move(lm=0, vm=0.3, lrm=0)`。

- 有旋转指令且缩放前两个平移分量的绝对值都 ≤ `spin_xy_epsilon=0.01` m/s 时，两轴归零。设 0 可只识别精确零。旧数据里接近 0.1 m/s 的横移仍会保留，要求严格原地旋转时请由 Nav2 同时给出两个零平移分量。
- 其余普通超限取所有超限轴的最小上限比，同时乘三个分量。平移硬端点向内留 0.000001 m/s，避免舍入到旧版 SDK 开区间边界。角速度按现场值 ±0.85。没有额外加减速平滑。
- 默认按本次现场连续区间处理，`min_forward_abs=0.0`。如旧固件在 0 到 0.2 m/s 间返回 -1，可设 0.2 恢复 0.8 的低速前后分量清零。不会抬高小速度。0.85 的上限以本次现场说明为准，其他固件需要按实际能力收紧。
- 极端数据仍拒绝。默认 `gross_factor=2` 时，前进 >5、后退幅度 >2、横移幅度 >5 m/s 或角速度幅度 >10 rad/s 会触发 gross_overspeed。NaN/Inf、全零、禁用轴收到非零指令、超时等保留停车逻辑。无控制权时不越权下发。
- 周期 50 ms，超时 450 ms，按单调时钟的本机接收时间检查。断流后第一轮超时检查请求停车。SDK 调用阻塞、连接中断或上游持续重发旧速度时，本节点无法保证本体停下。此版本不调整 Nav2 制动策略或补偿过冲。

## 四个诊断话题

| 话题 | 消息类型 | 含义 |
| --- | --- | --- |
| /gy_bridge/cmd_raw | geometry_msgs/msg/TwistStamped | 每次回调收到的原始 Twist，未换轴 |
| /gy_bridge/cmd_limited | geometry_msgs/msg/TwistStamped | 决策结果，固定 x 前进、y 横移、angular.z 偏航，无运动决策为零 |
| /gy_bridge/sdk_command | geometry_msgs/msg/Vector3Stamped | 每次尝试 Move 的 SDK 顺序 x=lm、y=vm、z=lrm，尝试 StopMove 时全零 |
| /gy_bridge/status | std_msgs/msg/String | JSON 事件，包含 mode、input_axes、action、state、control、rc、scale、spin、low_forward、tick_age_ms、rpc_ms |

原始话题的 header.stamp 使用本机接收时间。status.input_ns 对应该时间，status.stamp_ns 对应同一事件的输出时间戳。均用本机系统时钟，超时判断独立使用单调时钟。控制周期可能多次使用同一输入，也可能跳过中间输入。

Move 和 StopMove 表示调用尝试，查看 Move_result 和 StopMove_result 的 rc 判断回执。非返回事件 rc 为 null，control 未查询或无相关值时为 -1，时间间隔不可用时为 -1。dry_run 为模拟返回。SDK 成功回执无法证明实际速度或已经停稳，需结合 /odom_leg。诊断采用 best_effort、volatile，SDK 线程使用有界队列，观察 queue_dropped 与 publish_errors。DDS 丢包及关闭节点时的末尾事件可能无法记录。

只录相关话题，在另一个已加载工作空间的终端运行。Ctrl+C 结束录制。切勿向实车控制话题回放历史 bag。

```bash
ros2 bag record -o "gy09_$(date +%Y%m%d_%H%M%S)" /gydog/cmd_vel /gy_bridge/cmd_raw /gy_bridge/cmd_limited /gy_bridge/sdk_command /gy_bridge/status /odom_leg
```

## 故障复位

Move 失败后重新确认授权并尝试停车，保持 FAULT_LOCKED，不自动恢复。停车未确认时禁止在线复位，需人工检查。先停止导航，确认实车静止、上游不再发非零速度。若锁定期间收到非零指令，需要新的全零输入。再手动请求复位。

```bash
ros2 service call /gy_velocity_bridge/reset_fault std_srvs/srv/Trigger "{}"
```

服务成功表示已排队。等待 RESET OK，旧命令被丢弃。控制权丢失等独立故障仍需排查后重启。

## 离线复核

使用历史 /gydog/cmd_vel 的 2988 条输入，按默认 ros 轴向模拟，假设一直有控制权且 SDK 返回成功。逐条独立检查异常拒绝数从 2087 降到 0。以首条为起点、50 ms 周期重建，超速触发的运动转停车从 31 次降到 0 次，0.9 另有 24 次零指令和 3 次超时停车。计数受周期相位影响，不能作为实际 SDK 运行记录。

启动脚本不跑测试。ROS 环境下可用 BUILD_TESTING=ON 手动编译后运行 colcon test。diagnostics_dry_run 测试仅使用独立测试话题与 dry_run 模式。
