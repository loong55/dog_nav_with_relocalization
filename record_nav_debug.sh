#!/usr/bin/env bash
set -eo pipefail

# 录制导航规划控制调试用的 rosbag（重点：边自旋边走的控制链、里程计与 TF）。
# 用法：
#   ./record_nav_debug.sh                 # 规控调试：录制核心话题到 bags/nav_debug_<时间戳>
#   RECORD_PERCEPTION=1 ./record_nav_debug.sh   # 感知调试：terrain_analysis/ext 输入输出 + 上游点云/里程计 + 代价地图
#   RECORD_RELOCALIZATION=1 ./record_nav_debug.sh  # 定位/重定位调试：Point-LIO/loam_interface/GICP 输入输出 + 原始雷达点云（排查抖动与重定位丢失）
#   ./record_nav_debug.sh my_bag          # 指定 bag 名称
#   ./record_nav_debug.sh my_bag /topic1  # 额外追加话题
#   RECORD_POINTCLOUD=1 ./record_nav_debug.sh   # 追加点云/代价地图等大体积话题
#   RECORD_RAW_ODOM=1 ./record_nav_debug.sh     # 追加 Point-LIO 原始高频里程计（约 1GB/分钟）
# Ctrl+C 结束录制。

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

set +u
source /opt/ros/humble/setup.bash
if [[ ! -f "${SCRIPT_DIR}/install/setup.bash" ]]; then
  echo "[record_nav_debug] ERROR: install/setup.bash not found. Build the workspace first." >&2
  exit 1
fi
source "${SCRIPT_DIR}/install/setup.bash"
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-5}"
BAGS_DIR="${BAGS_DIR:-${SCRIPT_DIR}/bags}"
STAMP="$(date +%Y%m%d_%H%M%S)"

BAG_NAME=""
if [[ $# -gt 0 && "${1}" != /* ]]; then
  BAG_NAME="$1"
  shift
fi
BAG_NAME="${BAG_NAME:-nav_debug_${STAMP}}"
BAG_PATH="${BAGS_DIR}/${BAG_NAME}"

if [[ -e "${BAG_PATH}" ]]; then
  echo "[record_nav_debug] ERROR: bag path already exists: ${BAG_PATH}" >&2
  exit 1
fi
mkdir -p "${BAGS_DIR}"

# 核心话题：控制指令链 + 定位/里程计 + 路径 + TF + 桥接诊断（体积小，默认全录）
TOPICS=(
  # 控制指令链：controller -> smoother -> fake_vel_transform -> bridge
  /gydog/cmd_vel_controller
  /gydog/cmd_vel_nav2_result
  /gydog/cmd_vel
  /gydog/cmd_spin
  # 速度桥接与机器狗实际运动（/odom_leg 为机器狗腿部里程计）
  /gy_bridge/cmd_raw
  /gy_bridge/cmd_limited
  /gy_bridge/sdk_command
  /gy_bridge/status
  /odom_leg
  # 控制器使用的里程计（sensor_scan_generation 发布）
  /gydog/odometry
  # 规划与控制器参考轨迹
  /gydog/plan
  /gydog/local_plan
  /gydog/lookahead_point
  # TF（本导航栈独立命名空间）与静态地图
  /gydog/tf
  /gydog/tf_static
  /gydog/map
  # 雷达 IMU（可用于对比真实姿态角速度，体积小）
  /rslidar_imu_data
  # 节点日志
  /rosout
)

# Point-LIO 原始高频里程计（约 1GB/分钟）：按需开启 RECORD_RAW_ODOM=1 追加
if [[ "${RECORD_RAW_ODOM:-0}" == "1" ]]; then
  TOPICS+=(
    /gydog/aft_mapped_to_init
    /gydog/lidar_odometry
  )
fi

# 定位/重定位链路调试：按需开启 RECORD_RELOCALIZATION=1
# 注意：small_gicp_relocalization 的配准结果 map->odom 只通过 /gydog/tf 发布（默认已录制），
# 配准失败日志（"GICP did not converge" 等）在 /rosout（默认已录制）。
# 本开关覆盖 Point-LIO -> loam_interface -> small_gicp_relocalization 全链路以及原始雷达/IMU，
# 其中 /rslidar_points 体积较大，建议在复现问题的短时间内录制。
if [[ "${RECORD_RELOCALIZATION:-0}" == "1" ]]; then
  TOPICS+=(
    # Point-LIO 输出：camera_init 系里程计与配准点云（loam_interface 输入）
    /gydog/aft_mapped_to_init
    /gydog/cloud_registered
    /gydog/cloud_registered_body
    # loam_interface 输出：odom 系里程计与点云（small_gicp_relocalization 与 terrain_analysis 的共同输入）
    /gydog/lidar_odometry
    /gydog/registered_scan
    # sensor_scan_generation 输出：激光系点云（观察 Frame 变换与配准前点云状态）
    /gydog/sensor_scan
    # 重定位初值（RViz 2D Pose Estimate 或脚本重设位姿）
    /gydog/initialpose
    # 原始传感器：判断抖动/丢帧来自雷达点云还是 IMU
    /rslidar_points
    /rslidar_imu_data
    # 地形地图：观察抖动期间地面/障碍判断是否异常
    /gydog/terrain_map
    /gydog/terrain_map_ext
  )
fi

# 大体积话题：按需开启 RECORD_POINTCLOUD=1 追加
if [[ "${RECORD_POINTCLOUD:-0}" == "1" ]]; then
  TOPICS+=(
    /rslidar_points
    /gydog/cloud_registered
    /gydog/registered_scan
    /gydog/sensor_scan
    /gydog/terrain_map
    /gydog/terrain_map_ext
    /gydog/local_costmap/costmap
    /gydog/global_costmap/costmap
  )
fi

# 机器狗原始 /tf、/tf_static：与 /gydog/tf 同名不同树，按需开启 RECORD_ROBOT_TF=1
if [[ "${RECORD_ROBOT_TF:-0}" == "1" ]]; then
  TOPICS+=(/tf /tf_static)
fi

# 感知模块（terrain_analysis / terrain_analysis_ext）参数调试：按需开启 RECORD_PERCEPTION=1
if [[ "${RECORD_PERCEPTION:-0}" == "1" ]]; then
  TOPICS+=(
    # 地形分析输入：loam_interface 输出的里程计与配准点云
    /gydog/lidar_odometry
    /gydog/registered_scan
    # 上游 Point-LIO 输出与原始雷达点云
    /gydog/aft_mapped_to_init
    /gydog/cloud_registered
    /rslidar_points
    # 地形分析输出（local_costmap 用 terrain_map，global_costmap 用 terrain_map_ext）
    /gydog/terrain_map
    /gydog/terrain_map_ext
    /gydog/sensor_scan
    # 代价地图（含 intensity_voxel_layer 观测结果）
    /gydog/local_costmap/costmap
    /gydog/local_costmap/costmap_raw
    /gydog/global_costmap/costmap
    /gydog/global_costmap/costmap_raw
  )
fi

# 命令行追加话题
if [[ $# -gt 0 ]]; then
  TOPICS+=("$@")
fi

# 多个开关可能覆盖同一话题，去重并保持顺序
declare -A SEEN_TOPICS=()
DEDUP_TOPICS=()
for t in "${TOPICS[@]}"; do
  if [[ -z "${SEEN_TOPICS[${t}]+x}" ]]; then
    DEDUP_TOPICS+=("${t}")
    SEEN_TOPICS["${t}"]=1
  fi
done
TOPICS=("${DEDUP_TOPICS[@]}")

# 检查当前话题在线情况，仅提示，不阻塞录制（缺失话题可能在启动后出现）
CURRENT_TOPICS="$(ros2 topic list 2>/dev/null || true)"
MISSING=()
for t in "${TOPICS[@]}"; do
  if ! grep -qx "${t}" <<<"${CURRENT_TOPICS}"; then
    MISSING+=("${t}")
  fi
done

echo "[record_nav_debug] ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo "[record_nav_debug] bag path: ${BAG_PATH}"
echo "[record_nav_debug] recording ${#TOPICS[@]} topics (Ctrl+C to stop):"
printf '  %s\n' "${TOPICS[@]}"
if [[ ${#MISSING[@]} -gt 0 ]]; then
  echo "[record_nav_debug] WARN: 当前未检测到以下话题（若尚未启动对应节点可忽略）:" >&2
  printf '  %s\n' "${MISSING[@]}" >&2
fi

set +e
ros2 bag record -o "${BAG_PATH}" "${TOPICS[@]}"
RECORD_RC=$?
set -e

echo "[record_nav_debug] 录制结束 (rc=${RECORD_RC})，bag 路径: ${BAG_PATH}"
if [[ -f "${BAG_PATH}/metadata.yaml" ]]; then
  ros2 bag info "${BAG_PATH}" || true
fi
exit "${RECORD_RC}"
