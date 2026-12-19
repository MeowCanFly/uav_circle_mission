#!/usr/bin/env bash
# 绕圈任务入口（实机 / 仿真统一）。参照 template2026_ws/shell/square.sh：
# 本脚本只做参数解析 + 分发，逻辑在 shell/lib/ 各模块。
#
# 用法：
#   ./shell/circle.sh            实机任务
#   ./shell/circle.sh sim        仿真任务（飞行栈换成 SITL）
#   ./shell/circle.sh calibrate  标定起飞点方位角
#   ./shell/circle.sh stop       全停（关会话 + 显式杀所有飞行进程）
set -u

SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null 2>&1 && pwd)"
SELF="$SELF_DIR/$(basename "${BASH_SOURCE[0]}")"
PKG_DIR="$(cd "$SELF_DIR/.." >/dev/null 2>&1 && pwd)"
LIB_DIR="$SELF_DIR/lib"
DEFAULT_CONFIG="$PKG_DIR/config/real_flight.env"

MODE="start"
SESSION="${AIRHUST_SESSION:-${AIRHUST_TMUX_SESSION:-ros_session}}"
WINDOW="${AIRHUST_WINDOW:-main_nodes}"
CONFIG_FILE="${AIRHUST_FLIGHT_CONF:-$DEFAULT_CONFIG}"
CONFIG_SET=0
DRY_RUN=0

usage() {
  cat <<'EOF'
用法：./shell/circle.sh [sim|calibrate|stop] [--config FILE] [--session NAME] [--dry-run]
  窗格：0=roscore 1=飞行栈（实机 utils.launch / sim SITL） 2=任务
  任务在地面【上锁】等待，在 Pane 2 输入 1 后才解锁+OFFBOARD+起飞。
  WAIT_CONFIRM=0 则预流结束后自动起飞。
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    start|flight) MODE=start; shift ;;
    sim|sim-gui|sitl) MODE=sim; shift ;;
    calibrate|calib) MODE=calibrate; shift ;;
    stop) MODE=stop; shift ;;
    --pane-mission|--pane-calib) MODE="${1#--}"; shift ;;
    --session)
      [ $# -ge 2 ] || { echo "[circle] --session 需要一个名称" >&2; exit 2; }
      SESSION="$2"; shift 2 ;;
    --config)
      [ $# -ge 2 ] || { echo "[circle] --config 需要一个路径" >&2; exit 2; }
      CONFIG_FILE="$2"; CONFIG_SET=1; shift 2 ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "[circle] 未知参数: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [ "$MODE" = "sim" ] && [ "$CONFIG_SET" = 0 ]; then
  CONFIG_FILE="$PKG_DIR/config/sim_gui.env"
fi

export AIRHUST_FLIGHT_CONF="$CONFIG_FILE"
export AIRHUST_SESSION="$SESSION"
export AIRHUST_WINDOW="$WINDOW"

# shellcheck disable=SC1091
source "$LIB_DIR/common.sh"

if [ "$MODE" = "stop" ]; then
  # shellcheck disable=SC1091
  source "$LIB_DIR/session.sh"
  stop_session
  exit 0
fi

if [ ! -f "$CONFIG_FILE" ]; then
  echo "[circle] 配置文件不存在：$CONFIG_FILE" >&2
  exit 1
fi

case "$MODE" in
  pane-mission)
    # shellcheck disable=SC1091
    source "$LIB_DIR/preflight.sh"; setup_ros_env || exit 1; pane_mission; exit $? ;;
  pane-calib)
    # shellcheck disable=SC1091
    source "$LIB_DIR/calibrate.sh"; setup_ros_env || exit 1; pane_calib; exit $? ;;
  start|calibrate|sim)
    # shellcheck disable=SC1091
    source "$LIB_DIR/session.sh"; start_session ;;
  *)
    echo "[circle] 未知模式：$MODE" >&2; exit 2 ;;
esac
