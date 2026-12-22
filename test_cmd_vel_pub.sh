#!/usr/bin/env bash
set -euo pipefail

# Publish three 0.1 velocity commands to /gydog/cmd_vel for bridge testing:
#   linear.x = 0.1  -> dog vy (forward)
#   linear.y = 0.1  -> dog vx (left)
#   angular.z = 0.1 -> dog vz (counter-clockwise / left turn)
# Each speed is held for 5 s; 3 s of zero commands separate the phases, then a final zero.
# 20 Hz matches the bridge's 50 ms control period and is well within its 450 ms timeout.

set +u
source /opt/ros/humble/setup.bash
set -u

TOPIC="${TOPIC:-/gydog/cmd_vel}"
RATE="${RATE:-20}"
HOLD="${HOLD:-5}"
GAP="${GAP:-3}"
SPEED="${SPEED:-0.1}"

MSG_TYPE="geometry_msgs/msg/Twist"
ZERO='{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'

publish_velocity() {
  local duration="$1"
  local linear_x="$2"
  local linear_y="$3"
  local angular_z="$4"
  local times=$((duration * RATE))

  printf '[test_cmd_vel] %ss linear.x=%s linear.y=%s angular.z=%s @ %sHz (%s msgs)\n' \
    "$duration" "$linear_x" "$linear_y" "$angular_z" "$RATE" "$times"
  ros2 topic pub --times "$times" --rate "$RATE" --print 0 \
    --qos-reliability reliable --qos-durability volatile \
    "$TOPIC" "$MSG_TYPE" \
    "{linear: {x: ${linear_x}, y: ${linear_y}, z: 0.0}, angular: {x: 0.0, y: 0.0, z: ${angular_z}}}"
}

publish_zero() {
  local duration="$1"
  local times=$((duration * RATE))

  printf '[test_cmd_vel] %ss zero @ %sHz (%s msgs)\n' "$duration" "$RATE" "$times"
  ros2 topic pub --times "$times" --rate "$RATE" --print 0 \
    --qos-reliability reliable --qos-durability volatile \
    "$TOPIC" "$MSG_TYPE" "$ZERO"
}

stop_now() {
  timeout 2 ros2 topic pub --once --print 0 \
    --qos-reliability reliable --qos-durability volatile \
    "$TOPIC" "$MSG_TYPE" "$ZERO" >/dev/null 2>&1 || true
}

cleanup() {
  trap - INT TERM
  printf '\n[test_cmd_vel] interrupted, sending zero\n'
  timeout 2 ros2 topic pub --once --print 0 \
    --qos-reliability reliable --qos-durability volatile \
    "$TOPIC" "$MSG_TYPE" "$ZERO" >/dev/null 2>&1 || true
  exit 130
}
trap cleanup INT TERM

echo "[test_cmd_vel] topic=${TOPIC} rate=${RATE}Hz hold=${HOLD}s gap=${GAP}s speed=${SPEED}"
echo "[test_cmd_vel] waiting for a matching subscription on ${TOPIC}; start the bridge first"

publish_velocity "$HOLD" "$SPEED" 0 0
publish_zero "$GAP"
publish_velocity "$HOLD" 0 "$SPEED" 0
publish_zero "$GAP"
publish_velocity "$HOLD" 0 0 "$SPEED"
stop_now

echo "[test_cmd_vel] done"
