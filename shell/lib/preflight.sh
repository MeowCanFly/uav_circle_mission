#!/usr/bin/env bash
# 任务预检 + 启动（pane-mission）。参照 template2026_ws/scripts/hardware_preflight.py
# 的独立预检思路：等连接/定位、校验上锁、rosparam 导入、设 PX4 参数、雷达测柱心，再 roslaunch。
# 依赖 common.sh（配置、wait_for_*、is_true）。由 circle.sh --pane-mission 调用。

# 雷达自动测柱心（PILLAR_SOURCE=radar）：读原始 Livox 点云 + 位姿，自动区分方柱/圆柱。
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

  echo "[circle] 等待 MAVROS 连接飞控（最多 90 s；实机看 Pane 1，仿真看 Pane 0）..."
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
    echo "[circle] 启动后节点在地面【上锁】保持并发设定值（电机不转）；在本窗格输入 1 后才解锁+切 OFFBOARD+起飞。"
  else
    wait_confirm_arg=false
    echo
    echo "[circle] WAIT_CONFIRM=0：预流结束后节点自动解锁、切 OFFBOARD 并直接起飞。"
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
  echo "[circle] 任务结束；全停请用：./shell/circle.sh stop"
  echo "[circle] 可继续在当前窗格修改 YAML 并用 rosparam load 导入参数（下次启动生效）。"
  return "$rc"
}
