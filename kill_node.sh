#!/bin/bash

# 关闭本工作空间 src 中功能包拉起的 ROS 2 节点，以及这些 launch 带起来的子进程
# （Nav2、RViz、Gazebo、ros_gz_bridge 等）。
# 只匹配本仓库的可执行文件、命令行、加载的 .so，以及 source 了本仓库 install 的 ROS/仿真进程。
# 不会按 ROS_DOMAIN_ID 把同域里的其他程序一起关掉。

WS_ROOT="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
SELF_PID=$$
DRY_RUN=0
[[ "${1:-}" == "--dry-run" ]] && DRY_RUN=1

declare -A PKG_SET=()
declare -A SYSTEM_PKG=()
declare -A SEED=()
declare -A TARGET=()
declare -A SELF_ANCESTOR=()
declare -A CHILDREN=()
declare -A DOMAINS=()

ppid_of() {
  local stat rest state ppid
  [[ -r "/proc/$1/stat" ]] || return 1
  stat=$(<"/proc/$1/stat")
  rest="${stat##*)}"
  read -r state ppid _ <<<"$rest"
  [[ -n "$ppid" ]] || return 1
  printf '%s\n' "$ppid"
}

cmdline_of() {
  [[ -r "/proc/$1/cmdline" ]] || return 0
  tr '\0' ' ' < "/proc/$1/cmdline" 2>/dev/null || true
}

exe_of() {
  readlink -f "/proc/$1/exe" 2>/dev/null || true
}

comm_of() {
  [[ -r "/proc/$1/comm" ]] || return 0
  tr -d '\n' < "/proc/$1/comm" 2>/dev/null || true
}

load_packages() {
  local xml name
  while IFS= read -r xml; do
    name=$(sed -n 's:.*<name>[[:space:]]*\([^<]*[^[:space:]]\)[[:space:]]*</name>.*:\1:p' "$xml" | head -n 1)
    [[ -z "$name" ]] && continue
    PKG_SET["$name"]=1
    # 系统里也有同名包时，不能只凭名字认定是本仓库的 launch。
    if compgen -G "/opt/ros/*/share/${name}" >/dev/null; then
      SYSTEM_PKG["$name"]=1
    fi
  done < <(find "$WS_ROOT/src" -name package.xml -type f)
}

mark_self_ancestors() {
  local pid=$SELF_PID
  while [[ -n "$pid" && "$pid" != "0" && "$pid" != "1" ]]; do
    SELF_ANCESTOR["$pid"]=1
    pid=$(ppid_of "$pid") || break
  done
}

is_editor() {
  local exe=$1 cmd=$2
  case "$exe" in
    */cursor|*/cursor-*|*/code|*/code-*|*/electron|*/chrome|*/chromium|*/firefox|*/clangd|*/git|*/rg|*/node)
      return 0
      ;;
  esac
  case "$cmd" in
    *cursor-server*|*/.cursor/*|*".cursor/extensions/"*)
      return 0
      ;;
  esac
  return 1
}

is_under_self() {
  local pid=$1
  while [[ -n "$pid" && "$pid" != "0" && "$pid" != "1" ]]; do
    [[ "$pid" == "$SELF_PID" ]] && return 0
    pid=$(ppid_of "$pid") || return 1
  done
  return 1
}

is_daemon() {
  local cmd=$1
  [[ "$cmd" == *ros2cli/daemon* || "$cmd" == *_ros2_daemon* || "$cmd" == *"ros2 daemon"* ]]
}

environ_has_workspace() {
  local pid=$1 line
  [[ -r "/proc/$pid/environ" ]] || return 1
  while IFS= read -r -d '' line || [[ -n "$line" ]]; do
    case "$line" in
      AMENT_PREFIX_PATH=*|CMAKE_PREFIX_PATH=*|COLCON_PREFIX_PATH=*)
        case "$line" in
          *"$WS_ROOT/install"*|*"$WS_ROOT/build"*) return 0 ;;
        esac
        ;;
    esac
  done 2>/dev/null < "/proc/$pid/environ" || return 1
  return 1
}

maps_have_workspace_lib() {
  local pid=$1 root
  [[ -r "/proc/$pid/maps" ]] || return 1
  for root in "$WS_ROOT/install/" "$WS_ROOT/build/"; do
    if grep -F -q -- "$root" "/proc/$pid/maps" 2>/dev/null \
      && grep -F -- "$root" "/proc/$pid/maps" 2>/dev/null \
        | grep -E -q '\.so(\.[0-9]+)*( \(deleted\))?$'; then
      return 0
    fi
  done
  return 1
}

is_ros_or_sim() {
  local exe=$1 cmd=$2
  case "$exe" in
    /opt/ros/*|"$WS_ROOT"/install/*|"$WS_ROOT"/build/*)
      return 0
      ;;
  esac
  [[ "$cmd" =~ (^|[[:space:]/])ros2[[:space:]]+(launch|run|bag|topic|service|action|node|param|lifecycle) ]] && return 0
  [[ "$cmd" =~ (^|[[:space:]])(ign[[:space:]]+gazebo|gz[[:space:]]+sim) ]] && return 0
  [[ "$cmd" =~ ign-gazebo|gz-sim ]] && return 0
  return 1
}

is_project_shell() {
  local pid=$1 exe cmd cwd
  exe=$(exe_of "$pid")
  cmd=$(cmdline_of "$pid")
  case "$exe" in
    */bash|*/zsh|*/sh) ;;
    *) return 1 ;;
  esac
  [[ "$cmd" == *kill_node.sh* ]] && return 1
  if [[ "$cmd" == *"$WS_ROOT/"* && "$cmd" == *.sh* ]]; then
    return 0
  fi
  cwd=$(readlink -f "/proc/$pid/cwd" 2>/dev/null || true)
  [[ "$cwd" == "$WS_ROOT" || "$cwd" == "$WS_ROOT"/* ]] || return 1
  [[ "$cmd" =~ (^|[[:space:]/])(sim|real)[A-Za-z0-9_]*\.sh([[:space:]]|$) ]] && return 0
  [[ "$cmd" =~ (^|[[:space:]/])follow\.sh([[:space:]]|$) ]] && return 0
  return 1
}

launch_package_token() {
  local cmd=$1
  [[ "$cmd" =~ (^|[[:space:]/])ros2[[:space:]]+(launch|run)[[:space:]]+([^[:space:]]+) ]] || return 1
  printf '%s\n' "${BASH_REMATCH[3]}"
}

is_our_launch() {
  local pid=$1 cmd token
  cmd=$(cmdline_of "$pid")
  token=$(launch_package_token "$cmd") || return 1
  [[ "$token" == "$WS_ROOT"/* ]] && return 0
  [[ -n "${PKG_SET[$token]:-}" ]] || return 1
  # 只有本仓库才有的包名可以直接认定；与 /opt/ros 重名的包还要看环境。
  [[ -z "${SYSTEM_PKG[$token]:-}" ]] && return 0
  environ_has_workspace "$pid"
}

is_seed() {
  local pid=$1 exe cmd
  [[ -n "${SELF_ANCESTOR[$pid]:-}" ]] && return 1
  is_under_self "$pid" && return 1
  exe=$(exe_of "$pid")
  cmd=$(cmdline_of "$pid")
  [[ -z "$cmd" && -z "$exe" ]] && return 1
  is_editor "$exe" "$cmd" && return 1
  is_daemon "$cmd" && return 1

  case "$exe" in
    "$WS_ROOT"/install/*|"$WS_ROOT"/build/*) return 0 ;;
  esac
  case "$cmd" in
    *"$WS_ROOT"/install/*|*"$WS_ROOT"/build/*) return 0 ;;
  esac
  if is_our_launch "$pid"; then
    return 0
  fi
  if is_project_shell "$pid"; then
    return 0
  fi
  if is_ros_or_sim "$exe" "$cmd" && environ_has_workspace "$pid"; then
    return 0
  fi
  if ! is_editor "$exe" "$cmd" && maps_have_workspace_lib "$pid"; then
    return 0
  fi
  return 1
}

is_launcher_ancestor() {
  local pid=$1 cmd exe token
  [[ -n "${SELF_ANCESTOR[$pid]:-}" ]] && return 1
  is_project_shell "$pid" && return 0
  cmd=$(cmdline_of "$pid")
  exe=$(exe_of "$pid")
  case "$exe" in
    */bash|*/zsh|*/sh)
      [[ "$cmd" == *kill_node.sh* ]] && return 1
      # 已经从本仓库节点往上找到的启动脚本，命令行里通常只有 ./sim.sh。
      [[ "$cmd" =~ (^|[[:space:]/])((sim|real)[A-Za-z0-9_]*|follow)\.sh([[:space:]]|$) ]] && return 0
      ;;
  esac
  token=$(launch_package_token "$cmd") || return 1
  [[ "$token" == "$WS_ROOT"/* || -n "${PKG_SET[$token]:-}" ]]
}

build_children() {
  local pid_dir pid ppid
  CHILDREN=()
  for pid_dir in /proc/[0-9]*; do
    pid="${pid_dir##*/}"
    ppid=$(ppid_of "$pid") || continue
    CHILDREN["$ppid"]+="$pid "
  done
}

collect_descendants() {
  local -a queue=()
  local pid child i=0
  queue=("$@")
  for pid in "$@"; do
    TARGET["$pid"]=1
  done
  while (( i < ${#queue[@]} )); do
    pid=${queue[i]}
    i=$((i + 1))
    for child in ${CHILDREN[$pid]:-}; do
      [[ -n "${SELF_ANCESTOR[$child]:-}" ]] && continue
      [[ -n "${TARGET[$child]:-}" ]] && continue
      if is_editor "$(exe_of "$child")" "$(cmdline_of "$child")"; then
        continue
      fi
      if is_daemon "$(cmdline_of "$child")"; then
        continue
      fi
      TARGET["$child"]=1
      queue+=("$child")
    done
  done
}

record_domain() {
  local pid=$1 line domain="" saw=0
  [[ -r "/proc/$pid/environ" ]] || return 0
  while IFS= read -r -d '' line || [[ -n "$line" ]]; do
    saw=1
    case "$line" in
      ROS_DOMAIN_ID=*) domain=${line#ROS_DOMAIN_ID=} ;;
    esac
  done 2>/dev/null < "/proc/$pid/environ" || return 0
  [[ "$saw" == 1 ]] || return 0
  [[ -z "$domain" ]] && domain=0
  DOMAINS["$domain"]=1
}

collect_targets() {
  local pid_dir pid parent root
  SEED=()
  TARGET=()
  build_children
  for pid_dir in /proc/[0-9]*; do
    pid="${pid_dir##*/}"
    if is_seed "$pid"; then
      SEED["$pid"]=1
    fi
  done

  for pid in "${!SEED[@]}"; do
    root=$pid
    parent=$(ppid_of "$pid") || parent=""
    while [[ -n "$parent" && "$parent" != "0" && "$parent" != "1" ]]; do
      if is_launcher_ancestor "$parent"; then
        root=$parent
        parent=$(ppid_of "$parent") || break
        continue
      fi
      break
    done
    collect_descendants "$root"
  done

  for pid in "${!TARGET[@]}"; do
    record_domain "$pid"
  done
}

short_desc() {
  local pid=$1 comm cmd
  comm=$(comm_of "$pid")
  cmd=$(cmdline_of "$pid")
  cmd=${cmd:0:140}
  if [[ -n "$comm" ]]; then
    printf '%s  %s' "$comm" "$cmd"
  else
    printf '%s' "$cmd"
  fi
}

signal_targets() {
  local signal=$1
  shift
  local pid
  for pid in "$@"; do
    [[ -d "/proc/$pid" ]] || continue
    if [[ "$DRY_RUN" == 1 ]]; then
      echo "[DRY] $signal -> PID $pid  $(short_desc "$pid")"
      continue
    fi
    if kill "$signal" "$pid" 2>/dev/null; then
      echo "[INFO] 已发送 $signal -> PID $pid  $(short_desc "$pid")"
    fi
  done
}

reset_daemons() {
  local domain
  if [[ ${#DOMAINS[@]} -eq 0 ]]; then
    return 0
  fi
  echo "[3/3] 重置这些节点使用的 ROS 2 daemon..."
  for domain in "${!DOMAINS[@]}"; do
    if [[ "$DRY_RUN" == 1 ]]; then
      echo "[DRY] 将重置 ROS_DOMAIN_ID=$domain 的 daemon"
      continue
    fi
    echo "[INFO] ROS_DOMAIN_ID=$domain"
    ROS_DOMAIN_ID="$domain" ros2 daemon stop >/dev/null 2>&1 || true
    sleep 1
    ROS_DOMAIN_ID="$domain" ros2 daemon start >/dev/null 2>&1 || true
  done
}

main() {
  local -a pids=()
  load_packages
  mark_self_ancestors

  echo "--- 关闭本项目节点 ---"
  echo "[INFO] 工作空间: $WS_ROOT"
  echo "[INFO] 已索引 src 功能包: ${#PKG_SET[@]}"

  collect_targets
  if [[ ${#TARGET[@]} -eq 0 ]]; then
    echo "[INFO] 未发现本项目节点"
    echo "--- 完成 ---"
    return 0
  fi

  mapfile -t pids < <(printf '%s\n' "${!TARGET[@]}" | sort -n)
  echo "[1/2] 优雅关闭 ${#pids[@]} 个进程..."
  signal_targets -TERM "${pids[@]}"

  if [[ "$DRY_RUN" == 1 ]]; then
    echo "[2/2] 若仍残留，将发送 SIGKILL"
    reset_daemons
    echo "--- 完成（仅预览，未发送信号）---"
    return 0
  fi

  sleep 2
  collect_targets
  if [[ ${#TARGET[@]} -eq 0 ]]; then
    echo "[2/2] 进程已全部退出"
  else
    mapfile -t pids < <(printf '%s\n' "${!TARGET[@]}" | sort -n)
    echo "[2/2] 强制关闭 ${#pids[@]} 个残留进程..."
    signal_targets -KILL "${pids[@]}"
  fi

  reset_daemons
  echo "--- 完成 ---"
}

main "$@"
