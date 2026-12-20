# ROS2 操作：优先使用 ros2 MCP

当任务涉及查询或操作 ROS2 系统（节点、话题、服务、动作、参数、launch 文件、bag、生命周期、包/接口、进程等）时：

1. 必须先通过 tool search 搜索并加载 ros2 MCP 工具（例如 `ros2-get_nodes`、`ros2-list_topics`、`ros2-get_node_info`、`ros2-list_services`、`ros2-get_parameter`、`ros2-launch_file` 等），然后调用这些工具。
2. 不要直接用 bash 执行 `ros2` CLI、`ps`/`pgrep` 等方式来查询 ROS2 状态，除非 ros2 MCP 调用失败、不可用或正在排查 MCP 本身的问题。
3. 只有在需要修改文件、构建、运行脚本或 MCP 无法覆盖的场景下才使用 shell 命令。
