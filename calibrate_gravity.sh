#!/usr/bin/env bash
set -euo pipefail

# --- 配置参数 ---
TOPIC="/rslidar_imu_data"
DURATION=10
GRAVITY_NORM=9.80665
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
YAML_FILE="${SCRIPT_DIR}/src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml"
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

# 计算初始 LiDAR 坐标系下的重力矢量。
# loam_interface 按 URDF 的 base_footprint -> front_mid360 外参把 Point-LIO 输出
# 转换到 base_footprint，因此 Point-LIO 的 camera_init 必须与初始 LiDAR 系一致；
# mapping.gravity / gravity_init 需要写 LiDAR 系下的重力，而不是世界系 [0, 0, -9.80665]。
RESULT="$(
python3 - "$TEMP_DATA" "$YAML_FILE" "$GRAVITY_NORM" <<'PY'
import math
import sys

import yaml

log_path, yaml_path, gravity_norm = sys.argv[1], sys.argv[2], float(sys.argv[3])

values = []
current = {}
with open(log_path, encoding="utf-8") as f:
    for line in f:
        stripped = line.strip()
        if stripped.startswith("x:"):
            current["x"] = float(stripped.split(":", 1)[1])
        elif stripped.startswith("y:"):
            current["y"] = float(stripped.split(":", 1)[1])
        elif stripped.startswith("z:"):
            current["z"] = float(stripped.split(":", 1)[1])
            if len(current) == 3:
                values.append((current["x"], current["y"], current["z"]))
                current = {}

if not values:
    raise SystemExit(1)

count = len(values)
mx = sum(v[0] for v in values) / count
my = sum(v[1] for v in values) / count
mz = sum(v[2] for v in values) / count
norm = math.sqrt(mx * mx + my * my + mz * mz)
if norm < 1e-9:
    raise SystemExit(2)

with open(yaml_path, encoding="utf-8") as f:
    params = yaml.safe_load(f)
r = [float(v) for v in params["point_lio"]["ros__parameters"]["mapping"]["extrinsic_R"]]
if len(r) != 9:
    raise SystemExit(3)

# IMU 静止时测得的是比力方向（向上），取反得到 IMU 系重力方向。
gx_imu = -mx / norm * gravity_norm
gy_imu = -my / norm * gravity_norm
gz_imu = -mz / norm * gravity_norm

# Point-LIO 的 extrinsic_R 为 R_IMU_LiDAR（LiDAR 系 -> IMU 系），
# 因此 LiDAR 系重力 = R_IMU_LiDAR^T * gravity_imu。
gx = r[0] * gx_imu + r[3] * gy_imu + r[6] * gz_imu
gy = r[1] * gx_imu + r[4] * gy_imu + r[7] * gz_imu
gz = r[2] * gx_imu + r[5] * gy_imu + r[8] * gz_imu

print(
    f"{mx:.6f} {my:.6f} {mz:.6f} {norm:.6f} {count} "
    f"{gx:.9f} {gy:.9f} {gz:.9f}"
)
PY
)"

if [ -z "$RESULT" ]; then
  echo "错误：重力计算失败。"
  exit 1
fi

read -r ACC_X ACC_Y ACC_Z ACC_NORM SAMPLE_CNT VAL_X VAL_Y VAL_Z <<<"$RESULT"

echo ">>> 样本数: $SAMPLE_CNT"
echo ">>> IMU 平均比力 (g): [$ACC_X, $ACC_Y, $ACC_Z], 模长: $ACC_NORM"
if awk -v n="$ACC_NORM" 'BEGIN { exit !(n < 0.8 || n > 1.2) }'; then
  echo "警告：IMU 比力模长不在 0.8~1.2 g 范围内，请检查驱动单位或传感器是否静止。"
fi

GRAVITY="[${VAL_X}, ${VAL_Y}, ${VAL_Z}]"
sed -i -E "s|^([[:space:]]*gravity:[[:space:]]*)\[[^]]*\](.*)$|\1${GRAVITY}\2|" "$YAML_FILE"
sed -i -E "s|^([[:space:]]*gravity_init:[[:space:]]*)\[[^]]*\](.*)$|\1${GRAVITY}\2|" "$YAML_FILE"

echo ">>> 初始 LiDAR 系重力: ${GRAVITY}"
echo ">>> 已更新: $YAML_FILE"
