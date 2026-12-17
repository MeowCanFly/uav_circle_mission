#!/usr/bin/env bash
# 通过 MAVROS 设置本任务需要的 PX4 参数（仿真 SITL 与实机通用）。
# 用法：先启动 MAVROS（或 roslaunch px4 mavros_posix_sitl.launch），再运行本脚本。
#       ./scripts/set_px4_params.sh [ROS 主版本号，默认 1]
set -u

echo "[params] 等待 MAVROS 与飞控连接 (最多 60 s)..."
ok=0
for _ in $(seq 1 60); do
  if timeout 2 rosrun mavros mavparam get SYS_AUTOSTART >/dev/null 2>&1; then
    ok=1
    break
  fi
  sleep 1
done
if [ "$ok" != "1" ]; then
  echo "[params] 没连上 MAVROS。先确认 /mavros/state 的 connected=true，再重试。"
  exit 1
fi

# 参数名以 PX4 v1.14~v1.16 为准；若某个参数在当前固件不存在会打印 set failed，可忽略该项。
PARAMS="
MPC_ACC_HOR=5.0
MPC_ACC_HOR_MAX=5.0
MPC_XY_VEL_MAX=5.0
MPC_TILTMAX_AIR=35
MPC_Z_VEL_MAX_UP=2.5
MPC_Z_VEL_MAX_DN=1.5
MPC_LAND_SPEED=1.5
"

for kv in $PARAMS; do
  k=${kv%%=*}
  v=${kv#*=}
  timeout 3 rosrun mavros mavparam set "$k" "$v" >/dev/null 2>&1
  got=$(timeout 3 rosrun mavros mavparam get "$k" 2>/dev/null | tr -d '\r' | tail -1)
  echo "[params] $k -> $v   | 回读: ${got:-读取失败}"
done
echo "[params] 完成。PX4 参数在地面设置即可生效；若个别参数在当前固件不存在，该行回读会保留原值，可忽略。"
