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

# 从 yaml 读取 acc_norm，决定重力向量目标模长
ACC_NORM="$(awk '/^[[:space:]]*acc_norm:[[:space:]]*/ {print $2; exit}' "$YAML_FILE")"
ACC_NORM="${ACC_NORM:-1.0}"

echo ">>> acc_norm = $ACC_NORM"

# 计算平均加速度 -> 取反 -> 归一化 -> 按 acc_norm 缩放
# 输出: gx gy gz count
RESULT="$(
awk -v target_norm="$ACC_NORM" '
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
    gx = -mx / norm * target_norm
    gy = -my / norm * target_norm
    gz = -mz / norm * target_norm
    printf "%.16f %.16f %.16f %d", gx, gy, gz, n
  }
' "$TEMP_DATA"
)"

if [ -z "$RESULT" ]; then
  echo "错误：重力计算失败。"
  exit 1
fi

read -r VAL_X VAL_Y VAL_Z SAMPLE_CNT <<<"$RESULT"

echo ">>> 样本数: $SAMPLE_CNT"
echo ">>> gravity = [$VAL_X, $VAL_Y, $VAL_Z]"

# 仅替换 gravity / gravity_init，保留行尾注释
sed -i -E "s|^([[:space:]]*gravity:[[:space:]]*)\[[^]]*\](.*)$|\1[$VAL_X, $VAL_Y, $VAL_Z]\2|" "$YAML_FILE"
sed -i -E "s|^([[:space:]]*gravity_init:[[:space:]]*)\[[^]]*\](.*)$|\1[$VAL_X, $VAL_Y, $VAL_Z]\2|" "$YAML_FILE"

echo ">>> 已更新: $YAML_FILE"