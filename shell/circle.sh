#!/usr/bin/env bash
# 绕圈任务一键启动（实机 / 仿真）。
# 窗格布局参照 template2026_ws/shell/square.sh：
#   会话 ros_session，窗口 main_nodes，tiled 排列。
#
# 用法：
#   ./shell/circle.sh                 启动实机任务（Pane 0/1/2 = roscore / 飞控、雷达和定位 / 任务）
#   ./shell/circle.sh sim             仿真任务：先在另一个终端启动仿真，再运行本命令
#                                     （Pane 0/1/2 = 状态监控 / 位置监控 / 任务）
#   ./shell/circle.sh calibrate       只启动 roscore + 飞控、雷达和定位 + 起飞点方位标定
#   ./shell/circle.sh stop            关闭 tmux 会话
#   ./shell/circle.sh --config FILE   使用其它配置文件
#   ./shell/circle.sh --session NAME  使用其它 tmux 会话名
#   ./shell/circle.sh --dry-run       只打印配置和将要执行的窗格命令
#
# 需要：tmux、ROS 1、已编译并 source 过的 catkin 工作空间；实机还需要 fly_demo utils.launch。
# 仿真分终端流程：
#   终端 1：bash shell/run_sitl_gui.sh       （roscore + Gazebo GUI + PX4 + MAVROS）
#   终端 2：./shell/circle.sh sim            （复用终端 1 的仿真，不重复启动 roscore/MAVROS）
set -u

SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null 2>&1 && pwd)"
SELF="$SELF_DIR/$(basename "${BASH_SOURCE[0]}")"
PKG_DIR="$(cd "$SELF_DIR/.." >/dev/null 2>&1 && pwd)"
DEFAULT_CONFIG="$PKG_DIR/config/real_flight.env"

MODE="start"
SESSION="${AIRHUST_SESSION:-${AIRHUST_TMUX_SESSION:-ros_session}}"
WINDOW="${AIRHUST_WINDOW:-main_nodes}"
CONFIG_FILE="${AIRHUST_FLIGHT_CONF:-$DEFAULT_CONFIG}"
CONFIG_SET=0
DRY_RUN=0

usage() {
  cat <<'EOF'
绕圈任务一键启动（tmux）

用法：
  ./shell/circle.sh [start]                 启动实机飞行任务
  ./shell/circle.sh sim                     仿真任务：复用另一个终端已启动的仿真
  ./shell/circle.sh calibrate               标定起飞点方位角（DIR_DEG）
  ./shell/circle.sh stop                    关闭 tmux 会话
  ./shell/circle.sh --dry-run               只打印配置和窗格命令，不启动
  ./shell/circle.sh --config FILE           使用指定配置文件
  ./shell/circle.sh --session NAME          指定 tmux 会话名（默认 ros_session）
  ./shell/circle.sh -h | --help             显示本帮助

实机窗格（单窗口 main_nodes，tiled）：
  Pane 0  roscore
  Pane 1  sleep 3 后启动飞控、雷达和定位（默认 roslaunch fly_demo utils.launch）
  Pane 2  sleep 8 后自动做任务预检并启动 circle_mission；
          进入 OFFBOARD 后在 Pane 2 输入 1 再按 Enter 起飞（WAIT_CONFIRM=1）

仿真窗格（另一个终端先运行 shell/run_sitl_gui.sh）：
  Pane 0  /mavros/state 状态监控
  Pane 1  /mavros/local_position/pose 位置监控
  Pane 2  任务预检并启动 circle_mission；
          进入 OFFBOARD 后在 Pane 2 输入 1 再按 Enter 起飞（WAIT_CONFIRM=1）
  配置默认使用 config/sim_gui.env，tmux 会话/窗口/布局与实机相同。

任务参数：
  圈数 laps、每圈周期 lap_period 等写在 MISSION_CONFIG 指向的 YAML 中（默认 10、4.0 s），
  启动时由 rosparam load 导入；实机飞完后改 YAML 再 rosparam load，下次启动生效。
  WAIT_CONFIRM=1：自动解锁并进入 OFFBOARD 后，按 1 起飞；=0：进入 OFFBOARD 后直接起飞。
  PILLAR_SOURCE=manual（默认）：手填 DIR_DEG/TAKEOFF_DIST；
  PILLAR_SOURCE=radar：起飞前读原始 Livox 点云自动测柱心（方柱/圆柱，PILLAR_SHAPE），覆盖这两项。

操作：
  Ctrl-b 方向键  切换窗格
  Ctrl-b d       分离 tmux（程序继续运行）
  tmux attach -t ros_session    重新进入
  ./shell/circle.sh stop        停止整个会话
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    start|flight)
      MODE=start
      shift
      ;;
    sim|sim-gui|sitl)
      MODE=sim
      shift
      ;;
    calibrate|calib)
      MODE=calibrate
      shift
      ;;
    stop)
      MODE=stop
      shift
      ;;
    --pane-mission|--pane-calib|--pane-state|--pane-pose)
      MODE="${1#--}"
      shift
      ;;
    --session)
      if [ $# -lt 2 ]; then echo "[circle] --session 需要一个名称" >&2; exit 2; fi
      SESSION="$2"
      shift 2
      ;;
    --config)
      if [ $# -lt 2 ]; then echo "[circle] --config 需要一个路径" >&2; exit 2; fi
      CONFIG_FILE="$2"
      CONFIG_SET=1
      shift 2
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "[circle] 未知参数: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [ "$MODE" = "sim" ] && [ "$CONFIG_SET" = 0 ]; then
  CONFIG_FILE="$PKG_DIR/config/sim_gui.env"
fi

export AIRHUST_FLIGHT_CONF="$CONFIG_FILE"
export AIRHUST_SESSION="$SESSION"
export AIRHUST_WINDOW="$WINDOW"

if [ "$MODE" = "stop" ]; then
  if ! command -v tmux >/dev/null 2>&1; then
    echo "[circle] 找不到 tmux" >&2
    exit 1
  fi
  if tmux has-session -t "$SESSION" 2>/dev/null; then
    tmux kill-session -t "$SESSION"
    echo "[circle] 已关闭 tmux 会话：$SESSION"
  else
    echo "[circle] 没有名为 $SESSION 的 tmux 会话"
  fi
  exit 0
fi

if [ ! -f "$CONFIG_FILE" ]; then
  echo "[circle] 配置文件不存在：$CONFIG_FILE" >&2
  echo "[circle] 可复制 config/real_flight.env，或检查脚本是否在 uav_circle_mission 包内运行。" >&2
  exit 1
fi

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
# radar 模式：柱体形状 auto=自动区分方柱/圆柱（默认）/square=方柱/cylinder=圆柱。
PILLAR_SHAPE="$(cfg_value PILLAR_SHAPE 'auto')"
# radar 模式：方柱横截面边长（m），用于按可见面重建柱心。
PILLAR_SIZE="$(cfg_value PILLAR_SIZE '0.6')"
RADAR_TIMEOUT_S="$(cfg_value RADAR_TIMEOUT_S '30')"
RADAR_MIN_FRAMES="$(cfg_value RADAR_MIN_FRAMES '5')"
RADAR_MIN_DIST="$(cfg_value RADAR_MIN_DIST '0.8')"
RADAR_MAX_DIST="$(cfg_value RADAR_MAX_DIST '5.0')"
# 额外工作空间 setup（radar 模式需要 livox_ros_driver2 消息所在工作空间，
# 如 ~/airhust_ws/devel/setup.bash）；留空则只 source 本包工作空间。
EXTRA_WS_SETUP="$(cfg_value EXTRA_WS_SETUP '')"
EXTRA_WS_SETUP="${EXTRA_WS_SETUP/#\~/$HOME}"

MISSION_CONFIG="$(cfg_value MISSION_CONFIG 'config/circle_mission.yaml')"
case "$MISSION_CONFIG" in
  "~") MISSION_CONFIG="$HOME" ;;
  "~/"*) MISSION_CONFIG="$HOME/${MISSION_CONFIG#\~/}" ;;
  /*) ;;
  *) MISSION_CONFIG="$PKG_DIR/$MISSION_CONFIG" ;;
esac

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

LAPS="$(yaml_value "$MISSION_CONFIG" laps '10')"
LAP_PERIOD="$(yaml_value "$MISSION_CONFIG" lap_period '4.0')"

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
      set +u
      # shellcheck disable=SC1090
      source "$setup_file"
      set -u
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
    set +u
    # shellcheck disable=SC1090
    source "$ws_setup"
    set -u
  fi
  if ! rospack find uav_circle_mission >/dev/null 2>&1; then
    echo "[circle] 找不到 uav_circle_mission；请先在工作空间 catkin_make 并 source devel/setup.bash。" >&2
    return 1
  fi
  return 0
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
    if printf '%s\n' "$state" | grep -q 'connected: *True'; then
      echo " 已连接"
      return 0
    fi
    printf '.'
    sleep 1
  done
  echo
  return 1
}

wait_for_pose() {
  local start=$SECONDS
  printf '[circle] 等待 /mavros/local_position/pose '
  while [ $((SECONDS - start)) -lt 30 ]; do
    if fetch_pose | grep -q 'position:'; then
      echo " 已收到"
      return 0
    fi
    printf '.'
    sleep 1
  done
  echo
  return 1
}

pane_state_monitor() {
  local state line
  echo "[circle] 状态监控窗格（复用已有 ROS master/MAVROS）..."
  # 原地刷新：不清屏、不重绘整屏，避免每秒闪一下；只覆盖固定区域的各行。
  printf '\033[?25l'
  trap 'printf "\033[?25h"' EXIT
  trap 'exit 0' INT TERM HUP
  while true; do
    state="$(fetch_state)"
    printf '\033[H'
    printf '========== 仿真状态 /mavros/state  %s ==========\033[K\n' "$(date '+%H:%M:%S')"
    if [ -n "$state" ]; then
      while IFS= read -r line; do
        printf '  %s\033[K\n' "$line"
      done <<< "$state"
    else
      printf '  等待 /mavros/state ...（roscore/MAVROS 由终端 1 的仿真提供）\033[K\n'
    fi
    printf '\033[K\n'
    printf '\033[J'
    sleep 1
  done
}

pane_pose_monitor() {
  local pose line
  echo "[circle] 位置监控窗格（复用已有 ROS master/MAVROS）..."
  # 原地刷新：不清屏、不重绘整屏，避免每秒闪一下；只覆盖固定区域的各行。
  printf '\033[?25l'
  trap 'printf "\033[?25h"' EXIT
  trap 'exit 0' INT TERM HUP
  while true; do
    pose="$(fetch_pose)"
    printf '\033[H'
    printf '========== 本地位置 /mavros/local_position/pose  %s ==========\033[K\n' "$(date '+%H:%M:%S')"
    if [ -n "$pose" ]; then
      while IFS= read -r line; do
        printf '  %s\033[K\n' "$line"
      done <<< "$pose"
    else
      printf '  等待 /mavros/local_position/pose ...\033[K\n'
    fi
    printf '\033[K\n'
    printf '\033[J'
    sleep 1
  done
}

# ---- 雷达自动测柱心（PILLAR_SOURCE=radar）----
# 直接读原始 Livox 点云 /livox/lidar + 位姿，自动区分方柱/圆柱并重建柱心
# （scripts/radar_pillar.py），不依赖 task-5 的 perception_pointcloud。需 livox 消息与 numpy。
radar_measure() {
  [ "$PILLAR_SOURCE" = "radar" ] || return 0
  echo "[circle] 雷达自动测柱心（读 /livox/lidar，形状=$PILLAR_SHAPE，将覆盖 DIR_DEG / TAKEOFF_DIST）..."
  local out rc line shape
  out="$(python3 "$PKG_DIR/scripts/radar_pillar.py" \
      --shape "$PILLAR_SHAPE" --pillar-size "$PILLAR_SIZE" \
      --timeout "$RADAR_TIMEOUT_S" --min-frames "$RADAR_MIN_FRAMES" \
      --min-dist "$RADAR_MIN_DIST" --max-dist "$RADAR_MAX_DIST" 2>&1)"
  rc=$?
  printf '%s\n' "$out" | sed 's/^/  /'
  if [ $rc -ne 0 ]; then
    echo "[circle] 雷达测柱心失败；任务未启动。" >&2
    return 1
  fi
  line="$(printf '%s\n' "$out" | grep 'RADAR_PILLAR OK' | tail -n1)"
  DIR_DEG="$(printf '%s\n' "$line" | sed -E 's/.*dir_deg=([0-9.]+).*/\1/')"
  TAKEOFF_DIST="$(printf '%s\n' "$line" | sed -E 's/.*takeoff_dist=([0-9.]+).*/\1/')"
  shape="$(printf '%s\n' "$line" | sed -E 's/.*shape=([a-z]+).*/\1/')"
  echo "[circle] 雷达结果：dir_deg=$DIR_DEG  takeoff_dist=$TAKEOFF_DIST  形状=$shape"
}

pane_mission() {
  local state rc csv_file dev wait_confirm_arg
  local -a launch_args
  echo
  echo "================ circle_mission 启动前检查 ================"
  echo "[circle] 配置文件 : $CONFIG_FILE"
  echo "[circle] 任务 YAML : $MISSION_CONFIG（rosparam load）"
  if [ -n "$UTILS_LAUNCH" ]; then
    echo "[circle] 飞控连接 : 由 Pane 1 的 UTILS_LAUNCH 负责（FCU_URL 不参与）"
  else
    echo "[circle] fcu_url   : $FCU_URL"
  fi
  echo "[circle] 轨迹      : radius=$CIRCLE_RADIUS m height=$CIRCLE_HEIGHT m lap_period=$LAP_PERIOD s laps=$LAPS dir_deg=$DIR_DEG ramp=$START_RAMP_S s"
  echo "[circle] 选项      : auto_arm_offboard=$AUTO_ARM_OFFBOARD clockwise=$CLOCKWISE pillar_source=$PILLAR_SOURCE"
  if [ "$PILLAR_SOURCE" = "radar" ]; then
    echo "[circle] 柱心来源 : radar（起飞前自动测柱心，形状=$PILLAR_SHAPE，覆盖 DIR_DEG/TAKEOFF_DIST）"
  fi

  case "$FCU_URL" in
    /dev/*)
      dev="${FCU_URL%%:*}"
      if [ ! -e "$dev" ]; then
        echo "[circle] 警告：设备 $dev 当前不存在；请检查飞控串口和 FCU_URL。" >&2
      fi
      ;;
  esac

  echo "[circle] 等待 MAVROS 连接飞控（最多 90 s；实机看 Pane 1，仿真看终端 1）..."
  if ! wait_for_connected; then
    echo "[circle] 等待 MAVROS 连接超时；请检查 MAVROS 和 FCU_URL，任务未启动。" >&2
    return 1
  fi

  state="$(fetch_state)"
  echo "[circle] 当前飞控状态："
  printf '%s\n' "$state" | sed 's/^/  /'
  if printf '%s\n' "$state" | grep -q 'armed: *True'; then
    echo "[circle] 飞控当前已经解锁；请先上锁再启动任务。" >&2
    return 1
  fi

  if ! wait_for_pose; then
    echo "[circle] 未收到本地位置，拒绝启动任务；请检查飞控定位/EKF。" >&2
    return 1
  fi
  echo "[circle] 当前位置："
  fetch_pose | sed 's/^/  /'

  if [ ! -f "$MISSION_CONFIG" ]; then
    echo "[circle] 找不到任务参数 YAML：$MISSION_CONFIG；任务未启动。" >&2
    return 1
  fi
  echo "[circle] 用 rosparam 导入任务参数：$MISSION_CONFIG -> /circle_mission"
  if ! rosparam load "$MISSION_CONFIG" /circle_mission; then
    echo "[circle] rosparam load 失败；检查 YAML 格式后重试，任务未启动。" >&2
    return 1
  fi
  echo "[circle] 导入后 laps=$(rosparam get /circle_mission/laps 2>/dev/null || echo '?') lap_period=$(rosparam get /circle_mission/lap_period 2>/dev/null || echo '?')"

  if is_true "$SET_PX4_PARAMS"; then
    echo "[circle] 设置 PX4 建议参数（scripts/set_px4_params.sh）..."
    if ! bash "$PKG_DIR/scripts/set_px4_params.sh"; then
      echo "[circle] PX4 参数设置失败；为安全起见不启动任务。检查后可设 SET_PX4_PARAMS=0 重试。" >&2
      return 1
    fi
  else
    echo "[circle] SET_PX4_PARAMS=0：跳过 PX4 参数设置。"
  fi

  csv_file=""
  if [ -n "$CSV_DIR" ]; then
    if mkdir -p "$CSV_DIR" 2>/dev/null; then
      csv_file="$CSV_DIR/circle_$(date +%Y%m%d_%H%M%S)_$$.csv"
      echo "[circle] CSV 将写入：$csv_file"
    else
      echo "[circle] 无法创建 CSV 目录 $CSV_DIR；本次不记录 CSV。" >&2
    fi
  fi

  # radar 模式：起飞前用雷达自动测柱心，覆盖 DIR_DEG / TAKEOFF_DIST
  if ! radar_measure; then
    return 1
  fi

  if is_true "$WAIT_CONFIRM"; then
    wait_confirm_arg=true
    echo
    echo "[circle] 启动后节点会自动请求解锁并切 OFFBOARD；进入 OFFBOARD 后在本窗格输入 1 再按 Enter 起飞。"
  else
    wait_confirm_arg=false
    echo
    echo "[circle] WAIT_CONFIRM=0：节点将自动请求解锁、切 OFFBOARD 并直接起飞。"
  fi
  if ! is_true "$AUTO_ARM_OFFBOARD"; then
    echo "[circle] AUTO_ARM_OFFBOARD=false：节点只持续发 setpoint；请手动切 OFFBOARD 并解锁。"
  fi

  if [ "${START_DELAY_S:-0}" -gt 0 ] 2>/dev/null; then
    local i
    for i in $(seq "$START_DELAY_S" -1 1); do
      printf '\r[circle] %2d 秒后启动任务节点... ' "$i"
      sleep 1
    done
    printf '\r[circle] 启动任务节点...                         \n'
  fi

  launch_args=(
    "config:=$MISSION_CONFIG"
    "dir_deg:=$DIR_DEG"
    "circle_radius:=$CIRCLE_RADIUS"
    "circle_height:=$CIRCLE_HEIGHT"
    "start_ramp_s:=$START_RAMP_S"
    "takeoff_dist:=$TAKEOFF_DIST"
    "clockwise:=$CLOCKWISE"
    "auto_arm_offboard:=$AUTO_ARM_OFFBOARD"
    "wait_confirm:=$wait_confirm_arg"
  )
  if [ -n "$csv_file" ]; then
    launch_args+=("csv_path:=$csv_file")
  fi

  echo "[circle] 启动：roslaunch uav_circle_mission circle_mission.launch ${launch_args[*]}"
  roslaunch uav_circle_mission circle_mission.launch "${launch_args[@]}"
  rc=$?
  echo
  echo "[circle] 任务节点已退出（退出码 $rc）。"
  if [ -n "$csv_file" ]; then
    echo "[circle] CSV：$csv_file"
  fi
  echo "[circle] 任务结束；如需关闭 tmux 会话：tmux kill-session -t $SESSION"
  echo "[circle] 可继续在当前窗格修改 YAML 并用 rosparam load 导入参数（下次启动生效）。"
  return "$rc"
}

pane_calib() {
  echo
  echo "================ 起飞点方位角标定 ================"
  echo "[calib] 等待 MAVROS 连接（最多 90 s）..."
  if ! wait_for_connected; then
    echo "[calib] 等待 MAVROS 连接超时；请检查 Pane 1 和 FCU_URL。" >&2
    return 1
  fi
  if ! wait_for_pose; then
    echo "[calib] 未收到 /mavros/local_position/pose；请检查定位/EKF。" >&2
    return 1
  fi

  echo "[calib] 请把飞机放在起飞点，机头正对柱心。"
  rosrun uav_circle_mission calibrate_yaw.py
  echo
  echo "[calib] 把上面的 suggested dir_deg 写入 $CONFIG_FILE 的 DIR_DEG。"
  echo "[calib] 标定完成后可关闭会话：tmux kill-session -t $SESSION"
  printf "[calib] 按 Enter 关闭 tmux 会话 %s..." "$SESSION"
  read -r _ || true
  echo
  tmux kill-session -t "$SESSION" 2>/dev/null || true
}

resolve_source_files() {
  local shell_name="$1" setup_file ws_dir
  ROS_SETUP=""
  PANE_WS_SETUP=""

  for setup_file in "/opt/ros/noetic/setup.${shell_name}" /opt/ros/noetic/setup.bash /opt/ros/melodic/setup.${shell_name} /opt/ros/melodic/setup.bash; do
    if [ -f "$setup_file" ]; then
      ROS_SETUP="$setup_file"
      break
    fi
  done

  if [ -n "${AIRHUST_WS_SETUP:-}" ] && [ -f "${AIRHUST_WS_SETUP}" ]; then
    PANE_WS_SETUP="$AIRHUST_WS_SETUP"
    return 0
  fi

  ws_dir="$(cd "$PKG_DIR/../.." >/dev/null 2>&1 && pwd || true)"
  if [ -n "$ws_dir" ]; then
    for setup_file in "$ws_dir/devel/setup.${shell_name}" "$ws_dir/devel/setup.bash" "$ws_dir/install/setup.${shell_name}" "$ws_dir/install/setup.bash"; do
      if [ -f "$setup_file" ]; then
        PANE_WS_SETUP="$setup_file"
        break
      fi
    done
  fi
}

start_session() {
  local pane_shell env_prefix source_cmd cmd_pane0 cmd_pane1 cmd_pane2
  local q_self q_config q_session q_window q_fcu q_gcs sim_helper

  if command -v zsh >/dev/null 2>&1; then
    pane_shell="${AIRHUST_PANE_SHELL:-zsh}"
  else
    pane_shell="${AIRHUST_PANE_SHELL:-bash}"
  fi
  if ! command -v "$pane_shell" >/dev/null 2>&1; then
    echo "[circle] 找不到窗格 shell：$pane_shell" >&2
    exit 1
  fi

  resolve_source_files "$pane_shell"
  if [ -z "$ROS_SETUP" ]; then
    echo "[circle] 找不到 /opt/ros/noetic 或 /opt/ros/melodic 的 setup 文件。" >&2
    exit 1
  fi
  if [ -z "$PANE_WS_SETUP" ]; then
    echo "[circle] 找不到工作空间的 devel/setup.* 或 install/setup.*；请确认包在 catkin 工作空间中。" >&2
    exit 1
  fi

  # 额外工作空间 setup 需匹配窗格 shell（zsh 下 source setup.bash 不会正确设置 PYTHONPATH）
  if [ -n "$EXTRA_WS_SETUP" ]; then
    case "$EXTRA_WS_SETUP" in
      */setup.bash)
        if [ "$pane_shell" = "zsh" ] && [ -f "${EXTRA_WS_SETUP%.bash}.zsh" ]; then
          EXTRA_WS_SETUP="${EXTRA_WS_SETUP%.bash}.zsh"
        fi ;;
      */setup.zsh)
        if [ "$pane_shell" = "bash" ] && [ -f "${EXTRA_WS_SETUP%.zsh}.bash" ]; then
          EXTRA_WS_SETUP="${EXTRA_WS_SETUP%.zsh}.bash"
        fi ;;
    esac
  fi
  source_cmd="source $(printf '%q' "$ROS_SETUP") && source $(printf '%q' "$PANE_WS_SETUP") --extend"
  if [ -n "$EXTRA_WS_SETUP" ] && [ -f "$EXTRA_WS_SETUP" ]; then
    source_cmd="$source_cmd && source $(printf '%q' "$EXTRA_WS_SETUP") --extend"
  fi
  q_self="$(printf '%q' "$SELF")"
  q_config="$(printf '%q' "$CONFIG_FILE")"
  q_session="$(printf '%q' "$SESSION")"
  q_window="$(printf '%q' "$WINDOW")"
  q_fcu="$(printf '%q' "fcu_url:=$FCU_URL")"
  q_gcs="$(printf '%q' "gcs_url:=$GCS_URL")"
  env_prefix="env AIRHUST_FLIGHT_CONF=$q_config AIRHUST_SESSION=$q_session AIRHUST_WINDOW=$q_window"

  sim_helper="$SELF_DIR/run_sitl_gui.sh"
  if [ "$MODE" = "sim" ]; then
    # 仿真分终端：roscore/MAVROS 已在终端 1 运行，这里只做监控和任务启动。
    cmd_pane0="$source_cmd; $env_prefix bash $q_self --pane-state"
    cmd_pane1="$source_cmd; $env_prefix bash $q_self --pane-pose"
    cmd_pane2="$source_cmd; $env_prefix bash $q_self --pane-mission"
  else
    cmd_pane0="$source_cmd; roscore"
    if [ -n "$UTILS_LAUNCH" ]; then
      # 与 square.sh 相同：Pane 1 启动飞控、雷达和定位。
      cmd_pane1="sleep 3; $source_cmd; $UTILS_LAUNCH"
    else
      cmd_pane1="sleep 3; $source_cmd; roslaunch mavros px4.launch $q_fcu $q_gcs"
    fi
    if [ "$MODE" = "calibrate" ]; then
      cmd_pane2="sleep 8; $source_cmd; $env_prefix bash $q_self --pane-calib"
    else
      cmd_pane2="sleep 8; $source_cmd; $env_prefix bash $q_self --pane-mission"
    fi
  fi

  if [ "$DRY_RUN" = 1 ]; then
    echo "[dry-run] 模式      : $MODE"
    echo "[dry-run] 配置      : $CONFIG_FILE"
    echo "[dry-run] 任务 YAML : $MISSION_CONFIG（laps=$LAPS lap_period=$LAP_PERIOD）"
    echo "[dry-run] 柱心来源 : $PILLAR_SOURCE"
    if [ "$PILLAR_SOURCE" = "radar" ]; then
      echo "[dry-run] 雷达预检 : scripts/radar_pillar.py 读 /livox/lidar（形状=${PILLAR_SHAPE} 柱边长=${PILLAR_SIZE}m timeout=${RADAR_TIMEOUT_S}s min_frames=${RADAR_MIN_FRAMES}）"
    fi
    echo "[dry-run] 会话/窗口 : $SESSION / $WINDOW（pane-base-index 0，tiled）"
    echo "[dry-run] 窗格 shell: $pane_shell"
    echo "[dry-run] ROS setup : $ROS_SETUP"
    echo "[dry-run] WS setup  : $PANE_WS_SETUP"
    if [ "$MODE" = "sim" ]; then
      echo "[dry-run] 前提      : 另一个终端先运行 bash $(printf '%q' "$sim_helper")"
      echo "[dry-run] 说明      : 复用已有 roscore/MAVROS，不重复启动仿真"
    else
      if [ -n "$UTILS_LAUNCH" ]; then
        echo "[dry-run] Pane 1 命令: $UTILS_LAUNCH"
      else
        echo "[dry-run] fcu_url   : $FCU_URL"
        echo "[dry-run] gcs_url   : ${GCS_URL:-<empty>}"
      fi
    fi
    echo "[dry-run] Pane 0    : $cmd_pane0"
    echo "[dry-run] Pane 1    : $cmd_pane1"
    echo "[dry-run] Pane 2    : $cmd_pane2"
    exit 0
  fi

  if ! command -v tmux >/dev/null 2>&1; then
    echo "[circle] 找不到 tmux；请先安装 tmux。" >&2
    exit 1
  fi
  if tmux has-session -t "$SESSION" 2>/dev/null; then
    echo "[circle] tmux 会话 $SESSION 已存在；先关闭：tmux kill-session -t $SESSION（或 ./shell/circle.sh stop）" >&2
    exit 1
  fi

  setup_ros_env || exit 1
  if [ "$MODE" = "sim" ]; then
    # 仿真分终端：必须已有终端 1 启动的 ROS master / MAVROS。
    if ! timeout 2 rosnode list >/dev/null 2>&1; then
      echo "[circle] 未检测到 ROS master；请先在另一个终端启动可视化仿真：" >&2
      echo "  bash $(printf '%q' "$sim_helper")" >&2
      echo "[circle] 等 Gazebo 窗口和 MAVROS 启动后，再运行 ./shell/circle.sh sim。" >&2
      exit 1
    fi
  else
    # 实机模式：确认没有其它 ROS master，避免 Pane 0 的 roscore 立刻退出。
    if timeout 2 rosnode list >/dev/null 2>&1; then
      echo "[circle] 检测到已有 ROS master；请先关闭现有 ROS，再运行本脚本。" >&2
      exit 1
    fi
  fi

  tmux_run() {
    if ! tmux "$@"; then
      echo "[circle] tmux 命令失败：tmux $*" >&2
      tmux kill-session -t "$SESSION" 2>/dev/null || true
      exit 1
    fi
  }

  # 创建会话和第一个窗口。
  tmux_run new-session -d -s "$SESSION" -n "$WINDOW" "$pane_shell"
  tmux_run set-window-option -t "$SESSION:$WINDOW" pane-base-index 0

  # Pane 0：实机是 roscore；仿真分终端时是状态监控（复用终端 1 的仿真）。
  tmux_run send-keys -t "$SESSION:$WINDOW.0" "$cmd_pane0" C-m

  # Pane 1：实机是飞控连接（MAVROS）；仿真分终端时是位置监控。
  tmux_run split-window -h -t "$SESSION:$WINDOW.0" "$pane_shell"
  tmux_run send-keys -t "$SESSION:$WINDOW.1" "$cmd_pane1" C-m

  # Pane 2：任务（或方位标定），程序提示后由操作者输入 1。
  tmux_run split-window -h -t "$SESSION:$WINDOW.1" "$pane_shell"
  tmux_run send-keys -t "$SESSION:$WINDOW.2" "$cmd_pane2" C-m

  # 整理分屏并打开会话。
  tmux_run select-layout -t "$SESSION:$WINDOW" tiled

  echo "[circle] tmux 会话已启动：$SESSION / $WINDOW"
  if [ "$MODE" = "sim" ]; then
    echo "[circle] 窗格：0=状态监控 1=位置监控 2=任务（tiled，复用终端 1 的仿真）"
  else
    echo "[circle] 窗格：0=roscore 1=飞控/雷达/定位 2=任务或标定（tiled）"
  fi
  echo "[circle] 切窗格：Ctrl-b 方向键；分离：Ctrl-b d；关闭会话：tmux kill-session -t $SESSION"

  if [ -n "${TMUX:-}" ]; then
    tmux switch-client -t "$SESSION" || true
  elif [ -t 1 ]; then
    tmux attach-session -t "$SESSION"
  else
    echo "[circle] 当前不是交互终端，未自动 attach；请执行：tmux attach -t $SESSION"
  fi
}

case "$MODE" in
  pane-mission)
    setup_ros_env || exit 1
    pane_mission
    exit $?
    ;;
  pane-calib)
    setup_ros_env || exit 1
    pane_calib
    exit $?
    ;;
  pane-state)
    setup_ros_env || exit 1
    pane_state_monitor
    ;;
  pane-pose)
    setup_ros_env || exit 1
    pane_pose_monitor
    ;;
  start|calibrate|sim)
    start_session
    ;;
  *)
    echo "[circle] 未知模式：$MODE" >&2
    usage >&2
    exit 2
    ;;
esac
