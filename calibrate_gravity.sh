#!/usr/bin/env bash
set -euo pipefail

# --- 配置参数 ---
TOPIC="/rslidar_imu_data"
DURATION=10
YAML_FILE="src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml"
TEMP_DATA="$(mktemp -t gravity_imu_XXXX.log)"

cleanup() {
  rm -f "$TEMP_DATA"
}
trap cleanup EXIT

echo ">>> 采集 $TOPIC 的 linear_acceleration，持续 ${DURATION}s ..."

# 只回显 linear_acceleration 字段（适配 sensor_msgs/Imu）
# timeout 返回 124 也属于正常（到时停止）
timeout "${DURATION}s" ros2 topic echo "$TOPIC" --field linear_acceleration >"$TEMP_DATA" 2>/dev/null || true

if [ ! -s "$TEMP_DATA" ]; then
  echo "错误：未采集到 IMU 数据，请确认话题 $TOPIC 正在发布。"
  exit 1
fi

if [ ! -f "$YAML_FILE" ]; then
  echo "错误：找不到 YAML 文件: $YAML_FILE"
  exit 1
fi

# 计算 IMU 静止时测得的比力 -> 重力方向（IMU 坐标系），仅用于诊断打印。
# 注意：Point-LIO 的 mapping.gravity / gravity_init 是世界坐标系下的重力矢量，
# 对 ROS Z-up 导航固定为 [0, 0, -9.80665]。IMU 安装姿态由 mapping.extrinsic_R 处理。
RESULT="$(
awk '
  /^[[:space:]]*x:[[:space:]]*/ {x=$2; has_x=1; next}
  /^[[:space:]]*y:[[:space:]]*/ {y=$2; has_y=1; next}
  /^[[:space:]]*z:[[:space:]]*/ {
    z=$2
    if (has_x && has_y) {
      sx += x; sy += y; sz += z; n++
    }
    has_x=0; has_y=0
  }
  END {
    if (n == 0) exit 1
    mx = sx / n; my = sy / n; mz = sz / n
    norm = sqrt(mx*mx + my*my + mz*mz)
    if (norm < 1e-9) exit 2
    printf "%.6f %.6f %.6f %.6f %d", mx, my, mz, norm, n
  }
' "$TEMP_DATA"
)"

if [ -z "$RESULT" ]; then
  echo "错误：重力计算失败。"
  exit 1
fi

read -r ACC_X ACC_Y ACC_Z ACC_NORM SAMPLE_CNT <<<"$RESULT"

echo ">>> 样本数: $SAMPLE_CNT"
echo ">>> IMU 平均比力 (g): [$ACC_X, $ACC_Y, $ACC_Z], 模长: $ACC_NORM"
if awk -v n="$ACC_NORM" 'BEGIN { exit !(n < 0.8 || n > 1.2) }'; then
  echo "警告：IMU 比力模长不在 0.8~1.2 g 范围内，请检查驱动单位或传感器是否静止。"
fi

GRAVITY="[0.0, 0.0, -9.80665]"
sed -i -E "s|^([[:space:]]*gravity:[[:space:]]*)\[[^]]*\](.*)$|\1${GRAVITY}\2|" "$YAML_FILE"
sed -i -E "s|^([[:space:]]*gravity_init:[[:space:]]*)\[[^]]*\](.*)$|\1${GRAVITY}\2|" "$YAML_FILE"

echo ">>> 已写入世界坐标系重力: ${GRAVITY}"
echo ">>> 已更新: $YAML_FILE"
