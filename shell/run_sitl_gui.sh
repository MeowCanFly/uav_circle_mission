#!/usr/bin/env bash
# 可视化 SITL：PX4 + Gazebo Classic GUI + MAVROS，使用已经存在的 ROS master。
# 在终端 1 单独运行；启动后终端 2 用 `./shell/circle.sh sim` 复用该仿真。
set -u

SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null 2>&1 && pwd)"
PKG_DIR="$(cd "$SELF_DIR/.." >/dev/null 2>&1 && pwd)"
SELF="$SELF_DIR/$(basename "${BASH_SOURCE[0]}")"
# --fg：在 tmux 窗格内前台运行 roslaunch（由默认模式自动调用，保证窗格内 source 好环境）。
FG=0
if [ "${1:-}" = "--fg" ]; then FG=1; shift; fi

setup_ros() {
  local f
  for f in /opt/ros/noetic/setup.bash /opt/ros/melodic/setup.bash; do
    if [ -f "$f" ]; then
      set +u
      # shellcheck disable=SC1090
      source "$f"
      set -u
      break
    fi
  done
  if [ -f "$PKG_DIR/../../devel/setup.bash" ]; then
    set +u
    # shellcheck disable=SC1090
    source "$PKG_DIR/../../devel/setup.bash"
    set -u
  elif [ -f "$PKG_DIR/../../install/setup.bash" ]; then
    set +u
    # shellcheck disable=SC1090
    source "$PKG_DIR/../../install/setup.bash"
    set -u
  fi
}
setup_ros

CONFIG_FILE="${AIRHUST_FLIGHT_CONF:-$PKG_DIR/config/sim_gui.env}"
if [ -z "${PX4_DIR:-}" ] && [ -f "$CONFIG_FILE" ]; then
  PX4_DIR="$(grep -E '^[[:space:]]*PX4_DIR=' "$CONFIG_FILE" 2>/dev/null | tail -n 1 || true)"
  PX4_DIR="${PX4_DIR#*=}"
  PX4_DIR="${PX4_DIR%$'\r'}"
  PX4_DIR="$(printf '%s' "$PX4_DIR" | sed -E 's/[[:space:]]+#.*$//; s/^[[:space:]]+//; s/[[:space:]]+$//')"
fi
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
case "$PX4_DIR" in
  "~") PX4_DIR="$HOME" ;;
  "~/"*) PX4_DIR="$HOME/${PX4_DIR#\~/}" ;;
esac

WORLD="$PKG_DIR/worlds/circle_pillar.world"
if [ ! -d "$PX4_DIR" ]; then
  echo "[sim] 找不到 PX4-Autopilot 目录：$PX4_DIR" >&2
  echo "[sim] 请设置环境变量 PX4_DIR 或在 config/sim_gui.env 中修改 PX4_DIR。" >&2
  exit 1
fi
if [ ! -f "$WORLD" ]; then
  echo "[sim] 找不到仿真世界：$WORLD" >&2
  exit 1
fi
if [ ! -f "$PX4_DIR/Tools/setup_gazebo.bash" ]; then
  echo "[sim] 找不到 $PX4_DIR/Tools/setup_gazebo.bash；请确认 PX4 版本和目录。" >&2
  exit 1
fi

cd "$PX4_DIR" || exit 1
set +u
# shellcheck disable=SC1091
source Tools/setup_gazebo.bash "$(pwd)" "$(pwd)/build/px4_sitl_default"
set -u
export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$(pwd):$(pwd)/Tools/sitl_gazebo"
export GAZEBO_MODEL_DATABASE_URI=""
# 默认显示到 VM 已登录的桌面会话；在桌面终端里运行时会沿用当前 DISPLAY/XAUTHORITY。
export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-/run/user/1000/gdm/Xauthority}"

echo "[sim] PX4_DIR=$PX4_DIR"
echo "[sim] WORLD=$WORLD"
echo "[sim] DISPLAY=$DISPLAY"
if [ "$FG" = 1 ] || ! command -v tmux >/dev/null 2>&1 || [ ! -t 1 ]; then
  # --fg（tmux 窗格内）、无 tmux、或非交互终端（后台/脚本调用）：前台直接跑 roslaunch，
  # 与原有行为一致，保证任何调用方式都只起仿真、不缺步骤。
  exec roslaunch px4 mavros_posix_sitl.launch \
    vehicle:=iris gui:=true interactive:=false \
    world:="$WORLD"
fi
# 默认：把 SITL 起在 tmux 会话里（与 circle.sh 的任务会话同一个 tmux server），
# 这样 `tmux kill-server` 能连同 SITL 一起关闭（与 task-5 的行为一致）。
# 窗格内用 --fg 重新 source 环境并前台跑 roslaunch；本终端 attach 到该会话。
SIM_SESSION="${AIRHUST_SIM_SESSION:-sitl}"
echo "[sim] SITL 在 tmux 会话 '$SIM_SESSION' 中运行；分离 Ctrl-b d，全停 tmux kill-server。"
exec tmux new-session -A -s "$SIM_SESSION" "bash '$SELF' --fg"
