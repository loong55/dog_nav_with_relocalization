# 机器狗 SDK（轮足）客户端 — 二进制交付包

本包**不含** SDK 实现源码，仅提供头文件、动态库与示例。

## 目录

```text
include/high_level_base.h   # 对外 API
lib/                        # libCrobotcontroller.so + FastDDS 运行库
bin/robot_sdk_demo          # 预编译联调程序
example/                    # 示例源码（如何调用 SDK）
config/fastdds_no_shm.xml   # 局域网跨设备推荐 Fast DDS 配置（仅 UDP）
```

## 系统依赖（客户机）

地图相关接口运行时需要：

```bash
sudo apt-get install -y libarchive13 libssl3
# Ubuntu 20.04 可能是 libssl1.1
```

## 局域网跨设备联调（客户 PC ↔ 狗上 SRobotNode）

狗上服务端已由 autoboot 使用同款「仅 UDP」profile。客户机调用本 SDK 时请同样指定：

```bash
cd <本包根目录>
export LD_LIBRARY_PATH="$PWD/lib:$LD_LIBRARY_PATH"
export ROS_DOMAIN_ID=0
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/config/fastdds_no_shm.xml"
./bin/robot_sdk_demo
```

二次开发程序启动前同样 export 上述三个变量（或在 systemd/脚本里写死）。

注意：
1. 客户机与狗需同一网段，防火墙放行 DDS UDP（约 7400 段）。
2. client 包版本须与狗上 SRobotNode 版本一致，否则可能出现反序列化失败/超时。
3. 同机调试也建议使用该 xml，避免 SHM 异常。

## 快速验证

```bash
cd <本包根目录>
export LD_LIBRARY_PATH="$PWD/lib:$LD_LIBRARY_PATH"
export ROS_DOMAIN_ID=0
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/config/fastdds_no_shm.xml"
./bin/robot_sdk_demo
```

## 二次开发

```cpp
#include "high_level_base.h"

auto robot = createQuadruped();
robot->init();
robot->Standup();
```

链接：

```bash
g++ -std=c++17 your_app.cpp -I./include -L./lib -lCrobotcontroller -Wl,-rpath,'$ORIGIN/lib' -o your_app
export LD_LIBRARY_PATH=./lib:$LD_LIBRARY_PATH
export FASTRTPS_DEFAULT_PROFILES_FILE=./config/fastdds_no_shm.xml
./your_app
```

或参考 `example/CMakeLists.txt`。
