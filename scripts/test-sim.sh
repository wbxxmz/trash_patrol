#!/usr/bin/env bash
# T1.5 四场景回归：L0 / L1 / 静态避障 / 受阻恢复
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
ITERATIONS="${ITERATIONS:-10}"
BAG="${BAG:-0}"   # BAG=1 时额外录制 rosbag 作为 T1.6 证据
LOG_DIR="$ROOT/logs/t1.5/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$LOG_DIR" "$ROOT/run"

set +u
source /opt/ros/humble/setup.bash
if [ ! -f "$ROOT/install/setup.bash" ]; then
  echo "未找到 $ROOT/install/setup.bash，请先 colcon build"
  exit 1
fi
source "$ROOT/install/setup.bash"
set -u

NAV2_PID=""
NAV_PID=""
ARM_PID=""
BAG_PID=""

cleanup() {
  kill -INT "$BAG_PID" "$ARM_PID" "$NAV_PID" "$NAV2_PID" 2>/dev/null || true
  sleep 2
  kill -TERM "$BAG_PID" "$ARM_PID" "$NAV_PID" "$NAV2_PID" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT

if pgrep -af "$ROOT/install/trash_patrol" 2>/dev/null \
  | grep -v pgrep >/dev/null; then
  echo "已有导航节点在运行，先停止后再执行回归"
  exit 1
fi

echo "日志目录: $LOG_DIR"
ros2 launch trash_patrol_sim nav2.launch.py gui:=false \
  > "$LOG_DIR/nav2.log" 2>&1 &
NAV2_PID=$!

BT_ACTIVE=0
for _ in $(seq 1 60); do
  if timeout 3 ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q '^active'; then
    BT_ACTIVE=1
    break
  fi
  sleep 1
done
if [ "$BT_ACTIVE" -ne 1 ]; then
  echo "Nav2 未在 60 s 内就绪，日志尾部："
  tail -n 40 "$LOG_DIR/nav2.log"
  exit 1
fi

LOCALIZED=0
for _ in $(seq 1 60); do
  if timeout 3 ros2 lifecycle get /amcl 2>/dev/null | grep -q '^active' \
    && timeout 3 ros2 lifecycle get /map_server 2>/dev/null | grep -q '^active'; then
    LOCALIZED=1
    break
  fi
  sleep 1
done
if [ "$LOCALIZED" -ne 1 ]; then
  echo "定位未在 60 s 内就绪，日志尾部："
  tail -n 40 "$LOG_DIR/nav2.log"
  exit 1
fi

ros2 launch trash_patrol_nav nav_manager.launch.py \
  > "$LOG_DIR/nav_manager.log" 2>&1 &
NAV_PID=$!

ros2 launch trash_patrol_arm_mock arm_mock.launch.py \
  > "$LOG_DIR/arm_mock.log" 2>&1 &
ARM_PID=$!

READY=0
for _ in $(seq 1 30); do
  if timeout 3 ros2 service list 2>/dev/null | grep -q '/trash_patrol/nav/goto' \
    && timeout 3 ros2 service list 2>/dev/null | grep -q '/trash_patrol/nav/status'; then
    READY=1
    break
  fi
  sleep 1
done
if [ "$READY" -ne 1 ]; then
  echo "nav_manager 未就绪，日志尾部："
  tail -n 40 "$LOG_DIR/nav_manager.log"
  exit 1
fi

if [ "$BAG" = "1" ]; then
  ros2 bag record -o "$LOG_DIR/bag" \
    /trash_patrol/nav/state \
    /trash_patrol/nav/arrived \
    /trash_patrol/arm/ready \
    /trash_patrol/arm/grasp_result \
    /cmd_vel /odom /scan /amcl_pose \
    > "$LOG_DIR/rosbag.log" 2>&1 &
  BAG_PID=$!
  sleep 2
fi

sleep 2
python3 "$ROOT/scripts/sim_regression.py" \
  --iterations "$ITERATIONS" \
  --places "$ROOT/src/trash_patrol_nav/config/places.yaml" \
  --output "$LOG_DIR/result.json"
