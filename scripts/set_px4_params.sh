#!/usr/bin/env bash
# 通过 MAVROS 设置本任务需要的 PX4 参数（仿真 SITL 与实机通用）。
# 用法：先启动 MAVROS，等 /mavros/state 的 connected 为 True 后运行本脚本。
set -u

echo "[params] 等待 MAVROS 与飞控连接 (最多 90 s)..."
ok=0
for _ in $(seq 1 90); do
  st=$(timeout 2 rostopic echo -n1 /mavros/state 2>/dev/null | tr -d '\r')
  if echo "$st" | grep -q "connected: True"; then
    ok=1
    break
  fi
  sleep 1
done
if [ "$ok" != "1" ]; then
  echo "[params] 没等到 connected: True。先确认 MAVROS 已启动、/mavros/state 有数据，再重试。"
  exit 1
fi

# 等参数服务出现，避免 mavparam 在服务未就绪时异常退出
for _ in $(seq 1 20); do
  if timeout 2 rosservice list 2>/dev/null | grep -q '^/mavros/param/set$'; then
    break
  fi
  sleep 1
done

# 先让 MAVROS 拉取飞控全部参数到缓存（否则 mavparam get 会报 Unknown parameter to get）
echo "[params] 拉取飞控参数列表到 MAVROS 缓存..."
timeout 20 rosservice call /mavros/param/pull "{force_pull: true}" >/dev/null 2>&1 || true
sleep 1

# 注意：PX4 参数分整型/浮点。浮点参数必须带小数点（如 35.0），
# 写成 35 会报 "param types mismatch ..." 并重试到 timeout。
# 降落要稳（无人机贵）：参考 task-5/template2026_ws 的缓降理念，把降落速度调低。
# MPC_LAND_SPEED 是 AUTO.LAND 的下降速度；MPC_Z_VEL_MAX_DN 是 OFFBOARD 最大下降速度
# （precision_land 受控缓降按此速度下降）。两者都调低，降落更稳。
PARAMS="
MPC_ACC_HOR=5.0
MPC_ACC_HOR_MAX=5.0
MPC_XY_VEL_MAX=5.0
MPC_TILTMAX_AIR=35.0
MPC_Z_VEL_MAX_UP=2.5
MPC_Z_VEL_MAX_DN=0.5
MPC_LAND_SPEED=0.5
"

for kv in $PARAMS; do
  k=${kv%%=*}
  v=${kv#*=}
  out=$(timeout 8 rosrun mavros mavparam set "$k" "$v" 2>&1 | tr '\n' ' ' | tr -s ' ')
  echo "[params] set $k = $v -> ${out:0:180}"
done
echo "[params] 完成。若某行出现 'param types mismatch'，检查数值是否带了小数点。"
