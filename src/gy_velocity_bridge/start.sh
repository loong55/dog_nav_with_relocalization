#!/usr/bin/env bash
set -eo pipefail

# 首次配置。dry_run 仅打印，sdk 允许真实运动。
MODE="sdk"
SDK_ROOT="$(dirname "$(readlink -f "$0")")/robot_sdk_client_wheel_v5.0.7_aarch64_20261030"

if [[ ${1:-} == --dry-run ]]; then MODE="dry_run"; shift; fi
arg="${1:-}"
fail() { echo "[GY] $*" >&2; exit 1; }
[[ "$#" -le 1 ]] || fail "用法 bash start.sh [--dry-run] [--rebuild]"
case "$MODE" in
  dry_run) SDK_ROOT="" ;;
  sdk) [[ -f "$SDK_ROOT/VERSION.txt" ]] || fail "请检查 SDK_ROOT 路径 $SDK_ROOT" ;;
  *) fail "MODE 只能为 dry_run 或 sdk" ;;
esac

cd "$(dirname "$(readlink -f "$0")")"
[[ -f package.xml && "$PWD" == */src/gy_velocity_bridge ]] ||
  fail "请把整个包放到工作空间的 src/gy_velocity_bridge 下"
cd ../..
exec 9>"$HOME/.gy06.lock"
flock -n 9 || fail "无法取得启动锁，请检查是否已运行 GY 0.9"
echo "[GY] 工作空间 $PWD | 模式 $MODE"
source /opt/ros/humble/setup.bash
built=no
case "$arg" in
  ""|--rebuild) ;;
  *) fail "用法 bash start.sh [--dry-run] [--rebuild]" ;;
esac
pkg=gy_velocity_bridge
layout=()
prefix="$PWD/install/$pkg"
if [[ -f install/.colcon_install_layout && $(cat install/.colcon_install_layout) == merged ]]; then
  layout+=(--merge-install)
  prefix="$PWD/install"
fi
marker="$PWD/build/$pkg/.gy09_ready"
bin="$prefix/lib/$pkg"
key="$prefix|$SDK_ROOT"
ready() {
  [[ -f "$marker" && $(cat "$marker") == "$key" &&
     -x "$bin/velocity_bridge" && -f install/local_setup.bash ]] &&
  [[ "$MODE" != sdk || -f "$bin/gy_wheel_507.so" ]]
}
if [[ $arg == --rebuild ]] || ! ready; then
  echo "[GY] 编译 $pkg"
  mkdir -p "build/$pkg"
  : > "$marker"
  colcon build "${layout[@]}" --packages-select "$pkg" --cmake-args \
    -DBUILD_TESTING=OFF "-DGY_SDK_ROOT:PATH=$SDK_ROOT"
  built=yes
else
  echo "[GY] 复用已编译程序"
fi
source install/local_setup.bash
[[ "$(ros2 pkg prefix "$pkg")" == "$prefix" ]] || fail "工作空间不匹配"
[[ -x "$bin/velocity_bridge" ]] || fail "缺少桥接程序"
[[ "$MODE" != sdk || -f "$bin/gy_wheel_507.so" ]] || fail "缺少 SDK 插件"
if [[ ${built:-} == yes ]]; then printf '%s\n' "$key" > "$marker"; fi
exec ros2 launch "$PWD/src/$pkg/launch/bridge.launch.xml" "mode:=$MODE"
