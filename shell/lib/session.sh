#!/usr/bin/env bash
# tmux 会话编排与全停。参照 template2026_ws/shell/square.sh 的统一 3 窗格：
#   Pane 0  roscore
#   Pane 1  飞行栈（实机: UTILS_LAUNCH / 仿真: SITL，复用 Pane 0 的 roscore）
#   Pane 2  任务（预检 + 启动）；实机/仿真结构完全相同，任务永远在 Pane 2。

stop_session() {
  if command -v tmux >/dev/null 2>&1; then
    tmux kill-session -t "$SESSION" 2>/dev/null || true
    local sim_session="${AIRHUST_SIM_SESSION:-sitl}"
    if [ "$sim_session" != "$SESSION" ]; then
      tmux kill-session -t "$sim_session" 2>/dev/null || true
    fi
    tmux kill-server 2>/dev/null || true
  fi
  kill_flight_procs
  sleep 2
  kill_flight_procs
  sleep 1
  if ps -eo args | grep -iE 'gzserver|gzclient|px4|rosmaster|mavros_node|circle_mission|roslaunch' | grep -v grep >/dev/null 2>&1; then
    echo "[circle] 警告：仍有飞行进程残留：" >&2
    ps -eo pid,args | grep -iE 'gzserver|gzclient|px4|rosmaster|mavros_node|circle_mission|roslaunch' | grep -v grep >&2
  else
    echo "[circle] 已彻底停止：所有飞行/仿真进程均已退出。"
  fi
}

start_session() {
  local pane_shell source_cmd cmd_pane0 cmd_pane1 cmd_pane2
  local q_self q_config q_session q_window q_fcu q_gcs sim_helper

  if command -v zsh >/dev/null 2>&1; then
    pane_shell="${AIRHUST_PANE_SHELL:-zsh}"
  else
    pane_shell="${AIRHUST_PANE_SHELL:-bash}"
  fi

  resolve_source_files "$pane_shell"
  if [ -z "$ROS_SETUP" ] || [ -z "$PANE_WS_SETUP" ]; then
    echo "[circle] 找不到 ROS/工作空间 setup 文件。" >&2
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

  setup_ros_env || exit 1
  sim_helper="$SELF_DIR/run_sitl_gui.sh"

  # 统一 3 窗格：Pane0 roscore；Pane1 飞行栈；Pane2 任务。sim 只替换 Pane1 的命令。
  cmd_pane0="$source_cmd; roscore"
  if [ "$MODE" = "sim" ]; then
    cmd_pane1="sleep 3; $source_cmd; bash $(printf '%q' "$sim_helper") --fg"
  elif [ -n "$UTILS_LAUNCH" ]; then
    cmd_pane1="sleep 3; $source_cmd; $UTILS_LAUNCH"
  else
    cmd_pane1="sleep 3; $source_cmd; roslaunch mavros px4.launch $q_fcu $q_gcs"
  fi
  if [ "$MODE" = "calibrate" ]; then
    cmd_pane2="sleep 8; $source_cmd; $env_prefix bash $q_self --pane-calib"
  else
    cmd_pane2="sleep 8; $source_cmd; $env_prefix bash $q_self --pane-mission"
  fi

  if [ "$DRY_RUN" = 1 ]; then
    echo "[dry-run] 模式       : $MODE"
    echo "[dry-run] 配置       : $CONFIG_FILE"
    echo "[dry-run] 任务 YAML  : $MISSION_CONFIG（laps=$LAPS lap_period=$LAP_PERIOD）"
    echo "[dry-run] 柱心来源   : $PILLAR_SOURCE"
    echo "[dry-run] 会话/窗口  : $SESSION / $WINDOW（pane-base-index 0，tiled）"
    echo "[dry-run] Pane 0     : $cmd_pane0"
    echo "[dry-run] Pane 1     : $cmd_pane1"
    echo "[dry-run] Pane 2     : $cmd_pane2"
    exit 0
  fi

  command -v tmux >/dev/null 2>&1 || { echo "[circle] 找不到 tmux" >&2; exit 1; }

  # 清旧会话/残留进程再起（均不做 master 检查，不报错）。
  tmux kill-session -t "$SESSION" 2>/dev/null || true
  if [ "$MODE" = "sim" ]; then
    local sim_session="${AIRHUST_SIM_SESSION:-sitl}"
    if [ "$sim_session" != "$SESSION" ]; then
      tmux kill-session -t "$sim_session" 2>/dev/null || true
    fi
    kill_flight_procs; sleep 5; kill_flight_procs; sleep 1
  fi

  tmux_run() {
    if ! tmux "$@"; then
      echo "[circle] tmux 命令失败：tmux $*" >&2
      tmux kill-session -t "$SESSION" 2>/dev/null || true
      exit 1
    fi
  }

  tmux_run new-session -d -s "$SESSION" -n "$WINDOW" "$pane_shell"
  tmux_run set-window-option -t "$SESSION:$WINDOW" pane-base-index 0
  tmux_run send-keys -t "$SESSION:$WINDOW.0" "$cmd_pane0" C-m
  tmux_run split-window -h -t "$SESSION:$WINDOW.0" "$pane_shell"
  tmux_run send-keys -t "$SESSION:$WINDOW.1" "$cmd_pane1" C-m
  tmux_run split-window -h -t "$SESSION:$WINDOW.1" "$pane_shell"
  tmux_run send-keys -t "$SESSION:$WINDOW.2" "$cmd_pane2" C-m
  tmux_run select-layout -t "$SESSION:$WINDOW" tiled

  echo "[circle] tmux 会话已启动：$SESSION / $WINDOW"
  echo "[circle] 窗格：0=roscore 1=飞行栈($([ "$MODE" = sim ] && echo SITL || echo utils)) 2=任务"
  echo "[circle] 全停：./shell/circle.sh stop（tmux kill-server 可能漏杀进程）"

  if [ -n "${TMUX:-}" ]; then
    tmux switch-client -t "$SESSION" || true
  elif [ -t 1 ]; then
    tmux attach-session -t "$SESSION"
  else
    echo "[circle] 请执行：tmux attach -t $SESSION"
  fi
}
