#!/usr/bin/env bash
# trash-patrol 一键启停骨骼（M1 骨架）
# 用法: ./scripts/trash-patrol-ctl.sh {start|stop|restart|status|logs} [角色]
# 角色: sim | nav | arm（默认 all）
# 约定: PID 与锁在 run/，分角色日志在 logs/ctl/，进程匹配带项目绝对路径
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
RUN_DIR="$ROOT/run"
LOG_DIR="$ROOT/logs/ctl"
LOCK_FILE="$RUN_DIR/trash-patrol-ctl.lock"

ROLES="sim nav arm adapter"
ROLE_ORDER_START="sim nav arm adapter"
ROLE_ORDER_STOP="adapter arm nav sim"

mkdir -p "$RUN_DIR" "$LOG_DIR"

usage() {
  cat <<EOF
用法: $(basename "$0") {start|stop|restart|status|logs} [角色]

角色:
  sim   仿真 + Nav2（trash_patrol_sim/nav2.launch.py）
  nav   导航管理（trash_patrol_nav/nav_manager.launch.py）
  arm   机械臂 mock（trash_patrol_arm_mock/arm_mock.launch.py）
  adapter  集成适配层（trash_patrol_adapter/adapter.launch.py，真机 REST，默认只读；不并入 all）
  all   全部（start 顺序 sim→nav→arm，stop 反序；不含 adapter）

示例:
  $(basename "$0") start
  $(basename "$0") status
  $(basename "$0") logs nav
EOF
}

log_path() { echo "$LOG_DIR/$1.log"; }
pid_path() { echo "$RUN_DIR/$1.pid"; }

launch_cmd() {
  case "$1" in
    sim) echo "ros2 launch trash_patrol_sim nav2.launch.py gui:=false" ;;
    nav) echo "ros2 launch trash_patrol_nav nav_manager.launch.py" ;;
    arm) echo "ros2 launch trash_patrol_arm_mock arm_mock.launch.py" ;;
    adapter) echo "ros2 launch trash_patrol_adapter adapter.launch.py" ;;
    *) return 1 ;;
  esac
}

# 校验 PID 对应当前项目的 ros2 launch 进程，防止 PID 复用误判
# 注：ros2 launch 父进程命令行不含 install 绝对路径，按项目包名匹配；
#     子节点由 cleanup_stragglers 用 install 绝对路径兜底。
pid_is_mine() {
  local role="$1" pid="$2" cmd
  [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null || return 1
  cmd="$(tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null || true)"
  case "$role" in
    sim) [[ "$cmd" == *"trash_patrol_sim"* ]] ;;
    nav) [[ "$cmd" == *"trash_patrol_nav"* ]] ;;
    arm) [[ "$cmd" == *"trash_patrol_arm_mock"* ]] ;;
    adapter) [[ "$cmd" == *"trash_patrol_adapter"* ]] ;;
    *) return 1 ;;
  esac
}

role_pid() {
  local role="$1" file pid
  file="$(pid_path "$role")"
  [ -f "$file" ] || return 1
  pid="$(cat "$file" 2>/dev/null || true)"
  pid_is_mine "$role" "$pid" || return 1
  echo "$pid"
}

role_running() { role_pid "$1" >/dev/null 2>&1; }

wait_ready() {
  local role="$1" i
  case "$role" in
    sim)
      for i in $(seq 1 60); do
        # 必须精确匹配 active，避免把 inactive 误判为就绪
        timeout 3 ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q '^active' && return 0
        sleep 1
      done
      ;;
    nav)
      for i in $(seq 1 30); do
        timeout 3 ros2 service list 2>/dev/null | grep -q '/trash_patrol/nav/goto' && return 0
        sleep 1
      done
      ;;
    arm)
      sleep 2
      return 0
      ;;
    adapter)
      for i in $(seq 1 20); do
        timeout 3 ros2 service list 2>/dev/null | grep -q '/trash_patrol/nav/status' && return 0
        sleep 1
      done
      ;;
  esac
  return 1
}

start_role() {
  local role="$1" log pid
  if role_running "$role"; then
    echo "[$role] 已在运行 (pid $(role_pid "$role"))，跳过"
    return 0
  fi
  log="$(log_path "$role")"
  echo "[$role] 启动，日志 $log"
  nohup setsid bash -c "set -e; source /opt/ros/humble/setup.bash; \
source '$ROOT/install/setup.bash'; exec $(launch_cmd "$role")" \
    > "$log" 2>&1 9>&- &
  pid=$!
  echo "$pid" > "$(pid_path "$role")"
  if ! wait_ready "$role"; then
    echo "[$role] 就绪检查失败，日志尾部："
    tail -n 20 "$log" || true
    return 1
  fi
  echo "[$role] 就绪 (pid $pid)"
}

stop_role() {
  local role="$1" pid i
  if ! role_running "$role"; then
    echo "[$role] 未运行"
    rm -f "$(pid_path "$role")"
    return 0
  fi
  pid="$(role_pid "$role")"
  echo "[$role] 停止 (进程组 $pid)"
  # setsid 启动使每个角色自成一个进程组，按组停止才能带走 Nav2/Gazebo 子节点
  kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true
  for i in $(seq 1 20); do
    kill -0 -- "-$pid" 2>/dev/null || break
    sleep 0.5
  done
  if kill -0 -- "-$pid" 2>/dev/null; then
    kill -TERM -- "-$pid" 2>/dev/null || true
    sleep 2
    kill -KILL -- "-$pid" 2>/dev/null || true
  fi
  rm -f "$(pid_path "$role")"
}

# 绝对路径兜底清理：只杀本项目 install 下的进程
cleanup_stragglers() {
  local pids
  pids="$(
    { pgrep -f "$ROOT/install/trash_patrol" || true
      pgrep -f "ros2 launch trash_patrol_" || true
    } 2>/dev/null | sort -u | tr '\n' ' '
  )"
  [ -z "${pids// /}" ] && return 0
  echo "清理残留进程: $pids"
  # shellcheck disable=SC2086
  kill -TERM $pids 2>/dev/null || true
  sleep 2
  pids="$(pgrep -f "$ROOT/install/trash_patrol" 2>/dev/null || true)"
  [ -z "$pids" ] && return 0
  # shellcheck disable=SC2086
  kill -KILL $pids 2>/dev/null || true
}

cmd_status() {
  local role pid state
  printf "%-4s %-8s %-10s %s\n" "角色" "PID" "状态" "日志"
  for role in $ROLES; do
    if pid="$(role_pid "$role")"; then
      state="运行中"
    else
      pid="-"
      state="已停止"
    fi
    printf "%-4s %-8s %-10s %s\n" "$role" "$pid" "$state" "$(log_path "$role")"
  done
}

cmd_logs() {
  local role="${1:-nav}" file
  case " $ROLES " in
    *" $role "*) ;;
    *) echo "未知角色: $role（可选: $ROLES）"; exit 2 ;;
  esac
  file="$(log_path "$role")"
  [ -f "$file" ] || { echo "日志不存在: $file"; exit 1; }
  tail -n 50 "$file"
}

main() {
  local cmd="${1:-}" role="${2:-all}"

  case "$cmd" in
    ""|-h|--help) usage; exit 0 ;;
    start|stop|restart|status|logs) ;;
    *) echo "未知命令: $cmd"; usage; exit 2 ;;
  esac

  if [ "$role" != "all" ]; then
    case " $ROLES " in
      *" $role "*) ;;
      *) echo "未知角色: $role"; usage; exit 2 ;;
    esac
  fi

  if [ "$cmd" = "status" ] || [ "$cmd" = "logs" ]; then
    [ "$cmd" = "status" ] && cmd_status || cmd_logs "$role"
    return 0
  fi

  # 启停命令加锁，避免并发操作
  exec 9>"$LOCK_FILE"
  if ! flock -n 9; then
    echo "另一个 ctl 操作正在进行（锁 $LOCK_FILE）"
    exit 1
  fi

  set +u
  source /opt/ros/humble/setup.bash
  source "$ROOT/install/setup.bash"
  set -u

  local targets
  if [ "$role" = "all" ]; then
    # all 只含仿真/导航/机械臂；adapter 仅真机单独启停，避免与 nav 抢服务
    targets="sim nav arm"
  else
    targets="$role"
  fi

  case "$cmd" in
    start)
      for r in $ROLE_ORDER_START; do
        case " $targets " in *" $r "*) start_role "$r" ;; esac
      done
      cmd_status
      ;;
    stop)
      for r in $ROLE_ORDER_STOP; do
        case " $targets " in *" $r "*) stop_role "$r" ;; esac
      done
      [ "$role" = "all" ] && cleanup_stragglers
      cmd_status
      ;;
    restart)
      for r in $ROLE_ORDER_STOP; do
        case " $targets " in *" $r "*) stop_role "$r" ;; esac
      done
      for r in $ROLE_ORDER_START; do
        case " $targets " in *" $r "*) start_role "$r" ;; esac
      done
      cmd_status
      ;;
  esac
}

main "$@"
