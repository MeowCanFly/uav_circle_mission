#!/usr/bin/env bash
# 起飞点方位角标定（pane-calib）。依赖 common.sh 的 wait_for_*。
# 由 circle.sh --pane-calib 调用。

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
