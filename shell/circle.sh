#!/usr/bin/env bash
# 实机绕圈任务一键启动。
# 窗格布局参照 template2026_ws/shell/square.sh：
#   会话 ros_session，窗口 main_nodes，Pane 0/1/2 为 roscore / MAVROS / 任务，tiled 排列。
#
# 用法：
#   ./shell/circle.sh                 启动实机任务
#   ./shell/circle.sh calibrate       只启动 roscore + MAVROS + 起飞点方位标定
#   ./shell/circle.sh stop            关闭 tmux 会话
#   ./shell/circle.sh --config FILE   使用其它配置文件
#   ./shell/circle.sh --session NAME  使用其它 tmux 会话名
#   ./shell/circle.sh --dry-run       只打印配置和将要执行的窗格命令
#
# 需要：tmux、ROS 1、已编译并 source 过的 catkin 工作空间、MAVROS。
set -u

SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null 2>&1 && pwd)"
SELF="$SELF_DIR/$(basename "${BASH_SOURCE[0]}")"
PKG_DIR="$(cd "$SELF_DIR/.." >/dev/null 2>&1 && pwd)"
DEFAULT_CONFIG="$PKG_DIR/config/real_flight.env"

MODE="start"
SESSION="${AIRHUST_SESSION:-${AIRHUST_TMUX_SESSION:-ros_session}}"
WINDOW="${AIRHUST_WINDOW:-main_nodes}"
CONFIG_FILE="${AIRHUST_FLIGHT_CONF:-$DEFAULT_CONFIG}"
DRY_RUN=0

usage() {
  cat <<'EOF'
实机绕圈任务一键启动（tmux）

用法：
  ./shell/circle.sh [start]                 启动实机飞行任务
  ./shell/circle.sh calibrate               标定起飞点方位角（DIR_DEG）
  ./shell/circle.sh stop                    关闭 tmux 会话
  ./shell/circle.sh --dry-run               只打印配置和窗格命令，不启动
  ./shell/circle.sh --config FILE           使用指定配置文件
  ./shell/circle.sh --session NAME          指定 tmux 会话名（默认 ros_session）
  ./shell/circle.sh -h | --help             显示本帮助

窗格（单窗口 main_nodes，tiled）：
  Pane 0  roscore
  Pane 1  sleep 3 后启动 MAVROS（飞控连接）
  Pane 2  sleep 8 后进入任务预检；确认输入 1 后启动 circle_mission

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
    calibrate|calib)
      MODE=calibrate
      shift
      ;;
    stop)
      MODE=stop
      shift
      ;;
    --pane-mission|--pane-calib)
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
DIR_DEG="$(cfg_value DIR_DEG '0.0')"
TAKEOFF_DIST="$(cfg_value TAKEOFF_DIST '1.2')"
CIRCLE_RADIUS="$(cfg_value CIRCLE_RADIUS '1.30')"
CIRCLE_HEIGHT="$(cfg_value CIRCLE_HEIGHT '0.80')"
LAP_PERIOD="$(cfg_value LAP_PERIOD '4.0')"
START_RAMP_S="$(cfg_value START_RAMP_S '1.2')"
LAPS="$(cfg_value LAPS '10')"
CLOCKWISE="$(cfg_value CLOCKWISE 'false')"
AUTO_ARM_OFFBOARD="$(cfg_value AUTO_ARM_OFFBOARD 'true')"
SET_PX4_PARAMS="$(cfg_value SET_PX4_PARAMS '1')"
WAIT_CONFIRM="$(cfg_value WAIT_CONFIRM '1')"
START_DELAY_S="$(cfg_value START_DELAY_S '5')"
CSV_DIR="$(cfg_value CSV_DIR '~/circle_flight_data')"
CSV_DIR="${CSV_DIR/#\~/$HOME}"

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

pane_mission() {
  local state rc answer csv_file dev
  local -a launch_args
  echo
  echo "================ circle_mission 实机启动前检查 ================"
  echo "[circle] 配置文件 : $CONFIG_FILE"
  echo "[circle] fcu_url   : $FCU_URL"
  echo "[circle] 轨迹      : radius=$CIRCLE_RADIUS m height=$CIRCLE_HEIGHT m lap_period=$LAP_PERIOD s laps=$LAPS dir_deg=$DIR_DEG ramp=$START_RAMP_S s"
  echo "[circle] 选项      : auto_arm_offboard=$AUTO_ARM_OFFBOARD clockwise=$CLOCKWISE"

  case "$FCU_URL" in
    /dev/*)
      dev="${FCU_URL%%:*}"
      if [ ! -e "$dev" ]; then
        echo "[circle] 警告：设备 $dev 当前不存在；请检查飞控串口和 FCU_URL。" >&2
      fi
      ;;
  esac

  echo "[circle] 等待 MAVROS 连接飞控（最多 90 s，可看 Pane 1 的 mavros 输出）..."
  if ! wait_for_connected; then
    echo "[circle] 等待 MAVROS 连接超时；请检查 Pane 1 和 FCU_URL，任务未启动。" >&2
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

  if is_true "$WAIT_CONFIRM"; then
    echo
    echo "[circle] 飞前确认：螺旋桨附近无人、飞行区清空、遥控器就绪、飞控已上锁。"
    if is_true "$AUTO_ARM_OFFBOARD"; then
      echo "[circle] 任务节点预流后将自动请求解锁并切 OFFBOARD。"
    else
      echo "[circle] 节点只持续发 setpoint；启动后请手动切 OFFBOARD 并解锁。"
    fi
    printf "[circle] 确认后输入 1 再按 Enter 开始（直接回车/其他输入取消）: "
    if ! read -r answer; then
      echo
      echo "[circle] 未读到确认输入，任务未启动。"
      return 1
    fi
    if [ "$answer" != "1" ]; then
      echo "[circle] 已取消，任务节点未启动。"
      return 1
    fi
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
    "dir_deg:=$DIR_DEG"
    "circle_radius:=$CIRCLE_RADIUS"
    "circle_height:=$CIRCLE_HEIGHT"
    "lap_period:=$LAP_PERIOD"
    "start_ramp_s:=$START_RAMP_S"
    "laps:=$LAPS"
    "takeoff_dist:=$TAKEOFF_DIST"
    "clockwise:=$CLOCKWISE"
    "auto_arm_offboard:=$AUTO_ARM_OFFBOARD"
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
  echo "[circle] 关闭 tmux 会话：tmux kill-session -t $SESSION"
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
  local pane_shell env_prefix source_cmd cmd_roscore cmd_mavros cmd_pane2
  local q_self q_config q_session q_window q_fcu q_gcs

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

  source_cmd="source $(printf '%q' "$ROS_SETUP") && source $(printf '%q' "$PANE_WS_SETUP") --extend"
  q_self="$(printf '%q' "$SELF")"
  q_config="$(printf '%q' "$CONFIG_FILE")"
  q_session="$(printf '%q' "$SESSION")"
  q_window="$(printf '%q' "$WINDOW")"
  q_fcu="$(printf '%q' "fcu_url:=$FCU_URL")"
  q_gcs="$(printf '%q' "gcs_url:=$GCS_URL")"
  env_prefix="env AIRHUST_FLIGHT_CONF=$q_config AIRHUST_SESSION=$q_session AIRHUST_WINDOW=$q_window"

  cmd_roscore="$source_cmd; roscore"
  cmd_mavros="sleep 3; $source_cmd; roslaunch mavros px4.launch $q_fcu $q_gcs"
  if [ "$MODE" = "calibrate" ]; then
    cmd_pane2="sleep 8; $source_cmd; $env_prefix bash $q_self --pane-calib"
  else
    cmd_pane2="sleep 8; $source_cmd; $env_prefix bash $q_self --pane-mission"
  fi

  if [ "$DRY_RUN" = 1 ]; then
    echo "[dry-run] 配置      : $CONFIG_FILE"
    echo "[dry-run] 会话/窗口 : $SESSION / $WINDOW（pane-base-index 0，tiled）"
    echo "[dry-run] 窗格 shell: $pane_shell"
    echo "[dry-run] ROS setup : $ROS_SETUP"
    echo "[dry-run] WS setup  : $PANE_WS_SETUP"
    echo "[dry-run] fcu_url   : $FCU_URL"
    echo "[dry-run] gcs_url   : ${GCS_URL:-<empty>}"
    echo "[dry-run] Pane 0    : $cmd_roscore"
    echo "[dry-run] Pane 1    : $cmd_mavros"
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

  # 启动前确认没有其它 ROS master，避免 Pane 0 的 roscore 立刻退出。
  setup_ros_env || exit 1
  if timeout 2 rosnode list >/dev/null 2>&1; then
    echo "[circle] 检测到已有 ROS master；请先关闭现有 ROS，再运行本脚本。" >&2
    exit 1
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

  # Pane 0：ROS 主服务。
  tmux_run send-keys -t "$SESSION:$WINDOW.0" "$cmd_roscore" C-m

  # Pane 1：飞控连接、定位（MAVROS）。
  tmux_run split-window -h -t "$SESSION:$WINDOW.0" "$pane_shell"
  tmux_run send-keys -t "$SESSION:$WINDOW.1" "$cmd_mavros" C-m

  # Pane 2：任务（或方位标定），程序提示后由操作者输入 1。
  tmux_run split-window -h -t "$SESSION:$WINDOW.1" "$pane_shell"
  tmux_run send-keys -t "$SESSION:$WINDOW.2" "$cmd_pane2" C-m

  # 整理分屏并打开会话。
  tmux_run select-layout -t "$SESSION:$WINDOW" tiled

  echo "[circle] tmux 会话已启动：$SESSION / $WINDOW"
  echo "[circle] 窗格：0=roscore 1=mavros 2=任务或标定（tiled）"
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
  start|calibrate)
    start_session
    ;;
  *)
    echo "[circle] 未知模式：$MODE" >&2
    usage >&2
    exit 2
    ;;
esac
