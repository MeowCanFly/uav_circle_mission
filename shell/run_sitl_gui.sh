#!/usr/bin/env bash
# 可视化 SITL：PX4 + Gazebo Classic GUI + MAVROS，使用已经存在的 ROS master。
# 由 `shell/circle.sh sim` 的 Pane 1 调用；也可单独运行（需已有 roscore）。
set -u

SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null 2>&1 && pwd)"
PKG_DIR="$(cd "$SELF_DIR/.." >/dev/null 2>&1 && pwd)"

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
exec roslaunch px4 mavros_posix_sitl.launch \
  vehicle:=iris gui:=true interactive:=false \
  world:="$WORLD"
