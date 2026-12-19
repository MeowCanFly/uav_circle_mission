#!/usr/bin/env bash
# 共享库：配置解析、ROS 环境、进程清理、MAVROS 读取/等待。
# 由 circle.sh 在解析参数、设好 CONFIG_FILE/PKG_DIR 后 source。
# 拆自原 circle.sh，行为保持不变；参照 template2026_ws 的模块化思路。

# 读取 KEY=value；找不到 KEY 时用默认值。允许空值（如 GCS_URL=）。
cfg_value() {
  local key="$1" default="${2:-}" line value
  line="$(grep -E "^[[:space:]]*${key}=" "$CONFIG_FILE" 2>/dev/null | tail -n 1 || true)"
  if [ -n "$line" ]; then
    value="${line#*=}"
    value="${value%$'\r'}"
    value="$(printf '%s' "$value" | sed -E 's/[[:space:]]+#.*$//; s/^[[:space:]]+//; s/[[:space:]]+$//')"
    printf '%s' "$value"
  else
    printf '%s' "$default"
  fi
}

# 读取简单 YAML 标量键（用于窗格预检显示；实际参数由 rosparam load 导入）。
yaml_value() {
  local yaml_file="$1" key="$2" default="${3:-}" line value
  if [ ! -f "$yaml_file" ]; then
    printf '%s' "$default"
    return 0
  fi
  line="$(grep -E "^[[:space:]]*${key}:" "$yaml_file" 2>/dev/null | tail -n 1 || true)"
  if [ -n "$line" ]; then
    value="${line#*:}"
    value="${value%$'\r'}"
    value="$(printf '%s' "$value" | sed -E 's/[[:space:]]+#.*$//; s/^[[:space:]]+//; s/[[:space:]]+$//')"
    printf '%s' "$value"
  else
    printf '%s' "$default"
  fi
}

is_true() {
  case "$(printf '%s' "${1:-}" | tr '[:upper:]' '[:lower:]')" in
    1|true|yes|on) return 0 ;;
    *) return 1 ;;
  esac
}

setup_ros_env() {
  # 如果窗格已经 source 过环境，就直接复用。
  if command -v rospack >/dev/null 2>&1 && rospack find uav_circle_mission >/dev/null 2>&1; then
    return 0
  fi
  local setup_file ws_setup=""
  for setup_file in /opt/ros/noetic/setup.bash /opt/ros/melodic/setup.bash; do
    if [ -f "$setup_file" ]; then
      set +u; source "$setup_file"; set -u
      break
    fi
  done
  if ! command -v rospack >/dev/null 2>&1; then
    echo "[circle] 找不到 ROS 1 环境（/opt/ros/noetic/setup.bash）。" >&2
    return 1
  fi
  if [ -n "${AIRHUST_WS_SETUP:-}" ] && [ -f "${AIRHUST_WS_SETUP}" ]; then
    ws_setup="$AIRHUST_WS_SETUP"
  elif [ -f "$PKG_DIR/../../devel/setup.bash" ]; then
    ws_setup="$PKG_DIR/../../devel/setup.bash"
  elif [ -f "$PKG_DIR/../../install/setup.bash" ]; then
    ws_setup="$PKG_DIR/../../install/setup.bash"
  fi
  if [ -n "$ws_setup" ]; then
    set +u; source "$ws_setup"; set -u
  fi
  if ! rospack find uav_circle_mission >/dev/null 2>&1; then
    echo "[circle] 找不到 uav_circle_mission；请先在工作空间 catkin_make 并 source devel/setup.bash。" >&2
    return 1
  fi
  return 0
}

# 探测窗格用的 ROS/工作空间 setup 文件（按窗格 shell 选 setup.zsh/bash）。
resolve_source_files() {
  local shell_name="$1" setup_file ws_dir
  ROS_SETUP=""
  PANE_WS_SETUP=""
  for setup_file in "/opt/ros/noetic/setup.${shell_name}" /opt/ros/noetic/setup.bash "/opt/ros/melodic/setup.${shell_name}" /opt/ros/melodic/setup.bash; do
    if [ -f "$setup_file" ]; then ROS_SETUP="$setup_file"; break; fi
  done
  if [ -n "${AIRHUST_WS_SETUP:-}" ] && [ -f "${AIRHUST_WS_SETUP}" ]; then
    PANE_WS_SETUP="$AIRHUST_WS_SETUP"; return 0
  fi
  ws_dir="$(cd "$PKG_DIR/../.." >/dev/null 2>&1 && pwd || true)"
  if [ -n "$ws_dir" ]; then
    for setup_file in "$ws_dir/devel/setup.${shell_name}" "$ws_dir/devel/setup.bash" "$ws_dir/install/setup.${shell_name}" "$ws_dir/install/setup.bash"; do
      if [ -f "$setup_file" ]; then PANE_WS_SETUP="$setup_file"; break; fi
    done
  fi
}

# 显式杀死所有飞行/仿真进程。tmux kill-server/kill-session 只杀窗格里的 shell，
# roslaunch、rosmaster、gzclient 等孤儿进程可能继续存活（实测如此），必须按进程名
# 显式清理才安全。用 -x 精确匹配进程名，避免 pkill -f 误杀含该字符串的其它进程。
kill_flight_procs() {
  local n
  for n in circle_mission roslaunch mavros_node px4 gzserver gzclient rosmaster roscore; do
    pkill -x "$n" 2>/dev/null || true
  done
}

fetch_state() {
  timeout 2 rostopic echo -n1 /mavros/state 2>/dev/null | tr -d '\r' | grep -E 'connected:|armed:|mode:' || true
}

fetch_pose() {
  timeout 3 rostopic echo -n1 /mavros/local_position/pose 2>/dev/null | tr -d '\r' | grep -A3 'position:' | head -4 || true
}

wait_for_connected() {
  local start=$SECONDS state
  printf '[circle] 等待 /mavros/state connected: True '
  while [ $((SECONDS - start)) -lt 90 ]; do
    state="$(fetch_state)"
    if printf '%s\n' "$state" | grep -q 'connected: *True'; then echo " 已连接"; return 0; fi
    printf '.'; sleep 1
  done
  echo; return 1
}

wait_for_pose() {
  local start=$SECONDS
  printf '[circle] 等待 /mavros/local_position/pose '
  while [ $((SECONDS - start)) -lt 30 ]; do
    if fetch_pose | grep -q 'position:'; then echo " 已收到"; return 0; fi
    printf '.'; sleep 1
  done
  echo; return 1
}

# ---- 加载配置（CONFIG_FILE / PKG_DIR 由 circle.sh 设好）----
FCU_URL="$(cfg_value FCU_URL '/dev/ttyUSB0:921600')"
GCS_URL="$(cfg_value GCS_URL '')"
UTILS_LAUNCH="$(cfg_value UTILS_LAUNCH 'roslaunch fly_demo utils.launch')"
DIR_DEG="$(cfg_value DIR_DEG '0.0')"
TAKEOFF_DIST="$(cfg_value TAKEOFF_DIST '1.2')"
CIRCLE_RADIUS="$(cfg_value CIRCLE_RADIUS '1.30')"
CIRCLE_HEIGHT="$(cfg_value CIRCLE_HEIGHT '0.80')"
START_RAMP_S="$(cfg_value START_RAMP_S '1.2')"
CLOCKWISE="$(cfg_value CLOCKWISE 'false')"
AUTO_ARM_OFFBOARD="$(cfg_value AUTO_ARM_OFFBOARD 'true')"
SET_PX4_PARAMS="$(cfg_value SET_PX4_PARAMS '1')"
WAIT_CONFIRM="$(cfg_value WAIT_CONFIRM '1')"
START_DELAY_S="$(cfg_value START_DELAY_S '0')"
CSV_DIR="$(cfg_value CSV_DIR '~/circle_flight_data')"
CSV_DIR="${CSV_DIR/#\~/$HOME}"

# 柱心来源：manual=手填 DIR_DEG/TAKEOFF_DIST（默认）；radar=起飞前用雷达自动测。
PILLAR_SOURCE="$(cfg_value PILLAR_SOURCE 'manual')"
PILLAR_SHAPE="$(cfg_value PILLAR_SHAPE 'auto')"   # auto/square/cylinder
PILLAR_SIZE="$(cfg_value PILLAR_SIZE '0.6')"      # 方柱横截面边长（m）
RADAR_TIMEOUT_S="$(cfg_value RADAR_TIMEOUT_S '30')"
RADAR_MIN_FRAMES="$(cfg_value RADAR_MIN_FRAMES '5')"
RADAR_MIN_DIST="$(cfg_value RADAR_MIN_DIST '0.8')"
RADAR_MAX_DIST="$(cfg_value RADAR_MAX_DIST '5.0')"
EXTRA_WS_SETUP="$(cfg_value EXTRA_WS_SETUP '')"
EXTRA_WS_SETUP="${EXTRA_WS_SETUP/#\~/$HOME}"

MISSION_CONFIG="$(cfg_value MISSION_CONFIG 'config/circle_mission.yaml')"
case "$MISSION_CONFIG" in
  "~") MISSION_CONFIG="$HOME" ;;
  "~/"*) MISSION_CONFIG="$HOME/${MISSION_CONFIG#\~/}" ;;
  /*) ;;
  *) MISSION_CONFIG="$PKG_DIR/$MISSION_CONFIG" ;;
esac
LAPS="$(yaml_value "$MISSION_CONFIG" laps '10')"
LAP_PERIOD="$(yaml_value "$MISSION_CONFIG" lap_period '4.0')"
