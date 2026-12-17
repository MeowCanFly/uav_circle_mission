# uav_circle_mission

ROS 1 + MAVROS + PX4 Offboard 的**绕方柱十圈**任务节点（适配 UAV-330 等多旋翼实机）。开箱即用：自动解锁、起飞爬升、连续绕飞 10 圈、自动降落，并输出每圈实际用时与"离地→触地"总时间。

对应讲义中「第 5.2 节 连续参考轨迹」的方法：圆周轨迹有解析的位置、速度、向心加速度，每轮把三者一起填进 `PositionTarget` 下发，PX4 按位置+速度+加速度前馈跟踪，比纯位置控制更平稳、更准、更快。

> 默认 `lap_period = 3.0` s/圈，远低于要求的上限 **6 s/圈**；可根据实测跟踪情况在 2.6～5.0 s 间调整。

---

## 1. 特点

| 能力 | 说明 |
|---|---|
| 解析圆轨迹 + 三合一前馈 | 同一消息里带 `position(XYZ)`、`velocity(XY)`、`acceleration_or_force(XY)`，`type_mask = 3360` |
| 自动流程 | 连续发设定值 → 解锁 + OFFBOARD → 斜飞到 0.8 m 圆周起点 → 绕圈 → `AUTO.LAND` |
| 按反馈计圈 | 以实测位置绕柱心的累计角度计"完整圈"，满 10 整圈才降落 |
| 计时 | 离地（z > 0.05 m）开始，触地（disarmed 或 z < 0.05 m）结束；逐圈打印用时 |
| 安全保护 | 定位超时 / 跟踪误差持续超限 / 实际半径过小（贴柱）/ 参考进度远超实际 → 原地位置保持等飞手接管 |
| CSV 记录 | `csv_path` 非空时以 20 Hz 记录参考 vs 实测，便于调参 |
| 现场标定脚本 | `calibrate_yaw.py` 自动给出 `dir_deg` |

## 2. 目录结构

```
uav_circle_mission/
├── CMakeLists.txt
├── package.xml
├── src/
│   └── circle_mission.cpp        # 主节点
├── launch/
│   ├── circle_mission.launch     # 只启动节点（MAVROS 已另行启动时用）
│   └── circle_mission_full.launch# 一键：mavros px4.launch + 节点
├── config/
│   └── circle_mission.yaml       # 全部参数的默认值与注释
├── scripts/
│   └── calibrate_yaw.py          # 现场标定 dir_deg
├── LICENSE
└── README.md
```

## 3. 依赖与编译

依赖：ROS 1（Melodic / Noetic）、`mavros`、`mavros_msgs`、`geometry_msgs`、`std_msgs`、`roscpp`。

```bash
cd ~/catkin_ws/src
git clone https://github.com/HZ7-cat/uav_circle_mission.git
cd ~/catkin_ws
catkin_make
source devel/setup.bash
chmod +x src/uav_circle_mission/scripts/calibrate_yaw.py
```

## 4. 现场标定（`dir_deg`）

几何约定（俯视，ENU）：

- 起飞点在地面标记，距方柱**中心**水平 `1.2 m`。
- 程序以「起飞瞬间实测位置」为 `home`，按方位角 `dir_deg` 反推柱心：`柱心 = home − 1.2 · (cos dir, sin dir)`。
- 圆周起点取柱心朝起飞点方向、半径 `R` 的点，离起飞点只有 `1.2 − R = 0.35 m`。

标定步骤：

1. 把飞机放在起飞点，**机头正对柱心**。
2. 启动 MAVROS，确认 `/mavros/local_position/pose` 有数据。
3. 运行：

   ```bash
   rosrun uav_circle_mission calibrate_yaw.py
   ```

   终端会打印当前位置、偏航角和 **suggested dir_deg**。
4. 把该值填入启动命令 `dir_deg:=...`。

> 若场地允许把起飞点摆在柱心**正东**，可直接 `dir_deg:=0`（ENU 的 X 正向即东）。

## 5. 运行

### 方式 A：一键启动（MAVROS + 节点）

```bash
roslaunch uav_circle_mission circle_mission_full.launch \
    fcu_url:=/dev/ttyUSB0:921600 \
    dir_deg:=<标定值> \
    lap_period:=3.0
```

SITL 时 `fcu_url:=udp://:14540@localhost:14557`。

### 方式 B：分步（已有自己的 MAVROS 启动方式）

```bash
# 终端 1：你已有的 mavros px4.launch
# 终端 2：
roslaunch uav_circle_mission circle_mission.launch dir_deg:=<标定值> lap_period:=3.0
```

启动后看 `[circle]` 前缀日志：

```
[circle] waiting: fcu_connected=1 pose_ok=1
[circle] home=(1.20, 0.00) pillar_center=(0.00, 0.00) circle_start=(0.85, 0.00)
[circle] R=0.85 m  H=0.80 m  T=3.00 s/lap (CCW)  laps=10  v=1.78 m/s  a_n=3.72 m/s^2
[circle] arming requested
[circle] OFFBOARD requested
[circle] OFFBOARD + armed, takeoff to (0.85, 0.00, 0.80)
[circle] liftoff detected (timer start)
[circle] circle start, timer t0 recorded
[circle] LAP 1 done  lap_time=3.02 s  elapsed=3.02 s  err=0.06 m
...
[circle] LAP 10 done  lap_time=3.02 s  elapsed=30.18 s  err=0.05 m
[circle] 10 full laps completed -> AUTO.LAND
[circle] touchdown. TOTAL mission time (liftoff->touchdown) = 32.40 s
```

计时口径：`liftoff → touchdown`，与比赛计分一致；绕圈只是其中 10×`lap_time`。

## 6. 参数表

`config/circle_mission.yaml` 里都有注释；常用参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `circle_radius` | 0.85 m | 绕飞半径（柱心→飞机中心）。方柱角点距柱心 0.424 m，0.85 m 留约 0.43 m 余量 |
| `circle_height` | 0.80 m | 绕飞高度 |
| `lap_period` | 3.0 s | 每圈参考时长；要求 < 6 s |
| `laps` | 10 | 圈数 |
| `dir_deg` | 0.0 | 起飞点相对柱心方位角，现场标定 |
| `takeoff_dist` | 1.2 m | 起飞点到柱心水平距离 |
| `clockwise` | false | false 逆时针 / true 顺时针 |
| `control_rate` | 50 Hz | 控制循环频率 |
| `prestream_s` | 2.0 s | 进入 Offboard 前连续发设定值时长（需 > 1 s） |
| `auto_arm_offboard` | true | false = 飞手手动解锁并切 OFFBOARD，节点只等状态 |
| `pose_timeout` | 0.5 s | 定位超时保护 |
| `max_track_err` / `max_err_persist` | 0.45 m / 1.0 s | 跟踪误差保护 |
| `min_safe_radius` | 0.60 m | 实际半径小于该值立即保护（太贴柱） |
| `max_ref_extra_laps` | 0.75 | 参考进度领先实际超过该圈数 → 保护 |
| `abort_land` | false | 保护动作：false 原地保持等飞手；true 直接降落 |
| `land_mode` | `AUTO.LAND` | PX4 降落模式 |
| `csv_path` | `""` | 例 `/tmp/circle.csv`，20 Hz 记录参考/实测/误差/圈数 |

默认值下的运动量（`R=0.85, T=3.0`）：`v = ωR ≈ 1.78 m/s`，`a_n = ω²R ≈ 3.72 m/s²`，倾角约 21°。

## 7. 为什么不受"6 秒"限制（设计依据）

圆轨迹 `T = 2π / ω`，约束是向心加速度 `a_n = ω²R ≤ a_max`（以及速度上限），所以

```
T_min = 2π · sqrt(R / a_max)
```

取 `R = 0.85 m`、讲义里 PX4 水平加速度限幅 `a_max = 5 m/s²`：`T_min ≈ 2.59 s/圈`；`T = 3.0 s` 时只用到约 3.72 m/s²，留出跟踪误差与安全余量。**放宽 `lap_period` 到 2.6 s 前，先确认飞控参数允许并低速验证。**

## 8. PX4 参数建议（提速前核对）

先用 QGC 或 `rosrun mavros mavparam get/set <名> <值>` 核对（不同固件版本参数名略有差异）：

| 参数 | 建议 | 作用 |
|---|---|---|
| `MPC_ACC_HOR` | 4.5～5.0 | 水平加速度限幅；`T=3.0` 需 ~3.72 m/s²，默认 3.0 可能不够 |
| `MPC_XY_VEL_MAX` | ≥ 3.0 | 水平速度上限（默认足够，确认即可） |
| `MPC_TILTMAX_AIR` | ≥ 30° | 最大倾角（`a_n=3.72` 需约 21°） |
| `MPC_Z_VEL_MAX_UP` / `MPC_Z_VEL_MAX_DN` | 2.5 / 1.5 左右 | 提高爬升/下降速度，压缩起飞降落耗时 |

> 加速度前馈以 `m/s²` 填入 `acceleration_or_force`，**不含重力**；`FORCE` 位保持 0（掩码 3360 即忽略 `AFZ`/`VZ`/`YAW`/`YAW_RATE`，启用位置 XYZ + 速度 XY + 加速度 XY）。

## 9. 测试与提速流程

1. **拆桨地面测试**：启动 launch，看日志 `home / pillar_center / circle_start` 是否符合现场几何；检查服务调用是否正常。
2. **低速 2 圈**：`lap_period:=6.0 laps:=2`，观察跟踪误差 `err` 与 `lap_time`。
3. **逐步提速**：`lap_period:=4.0` → `3.5` → `3.0`，每次确认连续多圈 `err < 0.15 m`、`lap_time < 目标`。
4. 想要极限可再试 `2.6`，但先确认 `MPC_ACC_HOR` 等限幅已放开，并且现场安全距离足够。
5. 正式：`laps:=10`，飞手遥控器随时可切回 Position/Altitude 接管。

## 10. 安全说明

- **半径**：不要为了缩短圈时而把 `R` 降到 0.7 m 以下；方柱角点 0.424 m + 机体/桨叶半径，`0.85 m` 是安全与速度的折中。`min_safe_radius` 默认 0.60 m，实际半径低于此立即 ABORT 保持。
- **进入 Offboard**：节点会先连续发设定值 ≥ `prestream_s`（2 s，>2 Hz），再请求解锁与 OFFBOARD。
- **ABORT 行为**：默认原地位置保持并打印 `ABORT ... Take over with RC!`，不会自动乱飞；确认环境安全后可设 `abort_land:=true` 直接降落。
- **定位**：依赖 `/mavros/local_position/pose` 有效（EKF/光流/GPS 任一定位源）。超时 0.5 s 触发 ABORT。
- **偏航**：掩码 3360 忽略偏航/偏航角速度，机头保持进入时的朝向；多旋翼全向机动不受影响，也避免快速绕圈时偏航饱和。

## 11. 故障排查

| 现象 | 排查 |
|---|---|
| 一直 `waiting: pose_ok=0` | 检查 MAVROS 是否收到定位、话题 `/mavros/local_position/pose` 是否有数据、`fcu_url` 是否正确 |
| 不切 OFFBOARD / 不解锁 | 检查遥控器、飞行前检查项、是否在地面且无故障；可改用 `auto_arm_offboard:=false` 手动解锁后切 OFFBOARD |
| `ABORT: holding` | 看错误日志：`tracking error ... persists` 或 `pose timeout` 或 `too close to pillar`。降低速度/检查定位后重试 |
| 绕圈时圈时偏大 | 飞控限幅（`MPC_ACC_HOR` 等）或电池电压不足；看 CSV 中 `err` 与 `laps` 曲线 |
| 位置整体偏一个方向 | `dir_deg` 标定不准；重跑 `calibrate_yaw.py`，或检查起飞点是否真的距柱心 1.2 m |

## License

MIT
