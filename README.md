# uav_circle_mission

UAV-330 课堂练习，使用 ROS 1、MAVROS 和 PX4 Offboard。起飞点距 60 cm × 60 cm 方柱中心 1.2 m，这个距离仅用于反推柱心。相对起飞地面爬升 0.8 m，连续绕柱十圈后就地降落。由同学现场数完整圈，离地到触地的总秒数为成绩，包括起降，没有单圈时限。

默认半径 1.30 m、匀速段 4 s/圈，参考绕飞段约 41.40 s，另计起降及跟踪延迟。该数值为规划值。实机前先完成第 5 节的低速双圈仿真、现场标定及低速试飞。**默认会自动切 OFFBOARD 并解锁**，检查时用 `auto_arm_offboard:=false`，飞机保持锁定。

> 团队协作（邀请成员、分支与 PR 流程、改动约定）见 [CONTRIBUTING.md](CONTRIBUTING.md)。

---

## 1. 特点

| 能力 | 说明 |
|---|---|
| 解析圆轨迹 + 三合一前馈 | 同一消息里带 `position(XYZ)`、`velocity(XY)`、`acceleration_or_force(XY)`，`type_mask = 3360` |
| 自动流程 | 连续发设定值 → OFFBOARD + 解锁 → 斜飞到 0.8 m 圆周起点 → 绕圈 → `AUTO.LAND` |
| 按反馈计圈 | 以实测位置绕柱心的累计角度计"完整圈"，满 10 整圈才降落 |
| 计时 | 相对地面超过 5 cm 开始估时，飞控报告落地或上锁时结束；逐圈打印用时 |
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
│   ├── calibrate_yaw.py          # 现场标定 dir_deg
│   └── set_px4_params.sh         # 通过 MAVROS 设置 PX4 参数（仿真/实机）
├── worlds/
│   └── circle_pillar.world       # Gazebo Classic 世界：ground + 60 cm 方柱（中心 -1.2, 0）
├── LICENSE
└── README.md
```

## 3. 依赖与编译

依赖：ROS 1（Melodic / Noetic）、`mavros`、`mavros_msgs`、`geometry_msgs`、`std_msgs`、`roscpp`。

```bash
cd ~/catkin_ws/src
git clone https://github.com/MeowCanFly/uav_circle_mission.git
cd ~/catkin_ws
catkin_make
source devel/setup.bash
chmod +x src/uav_circle_mission/scripts/calibrate_yaw.py
```

## 4. 现场标定（`dir_deg`）

几何约定（俯视，ENU）：

- 起飞点在地面标记，距方柱**中心**水平 `1.2 m`。
- 程序以「预发送前静止位置」为 `home`，按方位角 `dir_deg` 反推柱心：`柱心 = home − 1.2 · (cos dir, sin dir)`。
- 圆周起点取柱心朝起飞点方向、半径 `R` 的点，默认沿远离柱心方向平移 `1.30 − 1.20 = 0.10 m`。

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

先将标定结果赋给当前终端的 `DIR_DEG` 变量，例如读入脚本打印的角度：

```bash
read -rp "标定角度 (deg): " DIR_DEG
```

起飞前保持飞机静止且未解锁，核实柱心、整圆及降落区净空，确保飞手能立即遥控接管。已有 MAVROS 时使用方式 B。

### 方式 A：一键启动（MAVROS + 节点）

```bash
roslaunch uav_circle_mission circle_mission_full.launch \
    fcu_url:=/dev/ttyUSB0:921600 \
    dir_deg:="$DIR_DEG" \
    lap_period:=4.0
```

SITL 时 `fcu_url:=udp://:14540@localhost:14557`。

### 方式 B：分步（已有自己的 MAVROS 启动方式）

```bash
# 终端 1：你已有的 mavros px4.launch
# 终端 2：
roslaunch uav_circle_mission circle_mission.launch dir_deg:="$DIR_DEG" lap_period:=4.0
```

日志以 `[circle]` 开头。核对 `home`、`pillar_center` 和 `circle_start`，观察每圈 `LAP` 及最后的 `TOTAL`。日志计时受定位误差和采样延迟影响。

### 方式 C：先在虚拟机仿真（PX4 SITL + Gazebo Classic + MAVROS）

推荐环境：**Ubuntu 20.04 + ROS Noetic + PX4-Autopilot v1.15.2（或 v1.14.4）Gazebo Classic**。
PX4 v1.16 只支持 Ubuntu 22.04+ 且默认仿真器已换成 Gazebo Harmonic；本节点只用 `/mavros/setpoint_raw/local` 与 `/mavros/state` 等接口，在 v1.14～v1.16 上行为一致。已有能跑的 SITL 环境可直接用，无需重装。

**准备（以前编译过 SITL 可跳过）**

```bash
cd ~/PX4-Autopilot
git checkout v1.15.2          # 已有其他可用版本可不动
git submodule update --init --recursive
DONT_RUN=1 make px4_sitl gazebo-classic    # 很旧的 PX4（< v1.14）用：make px4_sitl gazebo
```

**终端 1：启动 Gazebo + PX4 SITL + MAVROS（带方柱世界）**

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash         # 需已包含 uav_circle_mission 包
cd ~/PX4-Autopilot
source Tools/simulation/gazebo-classic/setup_gazebo.bash $(pwd) $(pwd)/build/px4_sitl_default
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$(pwd):$(pwd)/Tools/simulation/gazebo-classic/sitl_gazebo-classic
roslaunch px4 mavros_posix_sitl.launch vehicle:=iris \
    world:=$(rospack find uav_circle_mission)/worlds/circle_pillar.world
```

- 若 PX4 目录里没有 `Tools/simulation/gazebo-classic/`（较旧版本）：改用 `source Tools/setup_gazebo.bash $(pwd) $(pwd)/build/px4_sitl_default`，并把 `ROS_PACKAGE_PATH` 中的 `Tools/simulation/gazebo-classic/sitl_gazebo-classic` 换成 `Tools/sitl_gazebo`。
- 不加 `world:=...` 就用 PX4 默认空世界，控制逻辑完全一样（程序由起飞点按 `dir_deg` 自行推算柱心）。
- 本世界方柱中心在 `(-1.2, 0)`、iris 出生在 `(0, 0)`，所以**仿真固定 `dir_deg:=0`**；`dir_deg` 只对真实场地标定有意义。

**看不到方柱时先确认世界有没有真正加载**

```bash
rosservice call /gazebo/get_world_properties | grep -A8 model_names
```

- 输出里有 `pillar_60cm`：世界已加载，只是视图问题（灰色柱在 iris 左侧 1.2 m；左侧 World 面板点开 Models，双击 `pillar_60cm` 聚焦，或鼠标滚轮拉远）。
- 没有 `pillar_60cm`：启动时没带 `world:=` 参数、旧 Gazebo 进程没关干净，或 `world` 路径写错（要用绝对路径）。先彻底关掉旧仿真（`pkill -f gzserver; pkill -f gzclient`），再按上面的终端 1 命令重启并带上 `world:=`。
- 不想重启 SITL 的临时办法：往当前世界动态生成方柱：

```bash
rosrun gazebo_ros spawn_model -sdf -file $(rospack find uav_circle_mission)/worlds/pillar_60cm.sdf \
  -model pillar_60cm -x -1.2 -y 0 -z 0.9
```

**终端 2：核对连接和定位**

```bash
source /opt/ros/noetic/setup.bash
rostopic echo -n1 /mavros/state
rostopic echo -n1 /mavros/local_position/pose
```

确认 `connected: True` 且位置稳定。无需为低速测试批量修改飞控参数。

**终端 3：启动任务节点（先低速验证，再正式）**

```bash
source /opt/ros/noetic/setup.bash
# 第 1 步：6 s/圈、2 圈，验证起飞、绕圈、降落与计时
roslaunch uav_circle_mission circle_mission.launch \
    dir_deg:=0.0 lap_period:=6.0 laps:=2 csv_path:=/tmp/circle_sim_1.csv

# 第 2 步（第 1 步通过后）：默认参数 4.0 s/圈、10 圈
roslaunch uav_circle_mission circle_mission.launch \
    dir_deg:=0.0 lap_period:=4.0 laps:=10 csv_path:=/tmp/circle_sim_2.csv
```

> 仿真里**不要**用 `circle_mission_full.launch`：它会另起一个 `mavros px4.launch`（默认开串口设备），与终端 1 里 `mavros_posix_sitl.launch` 自带的 MAVROS 重复。仿真只用 `circle_mission.launch`。

**看什么、算通过**

- 日志依次出现：`OFFBOARD requested` → `arming requested` → `OFFBOARD + armed, takeoff to ...` → `liftoff detected` → `circle start`。刚启动 SITL 的几秒内解锁可能被拒，节点会每秒重试，属正常。
- 每圈：`LAP k done  lap_time=...  elapsed=...  err=...`。首末圈包含加减速，匀速圈应接近设定周期。`err` 为瞬时三维跟踪误差，需同时检查持续时间、半径和真实高度。
- 结束：`10 full laps completed -> AUTO.LAND` → `touchdown. TOTAL mission time ...`。
- 回放数据：`/tmp/circle_sim_2.csv`（20 Hz）列 `t_s,ref_x,ref_y,ref_z,act_x,act_y,act_z,err_m,laps`，把 `ref`/`act` 画在一起对比圆、画 `err_m` 曲线即可。
- 若 `ABORT: holding`：看前一行原因。`tracking error ... persists` → 参数未生效或速度过快；`radial ... too close to pillar` → 实际半径过小；`pose timeout` → 仿真卡顿或 MAVROS 断连。仿真时可在 YAML 里设置 `abort_land: true` 让它直接降落。

### 本次虚拟机复测（2026-12-18）

ROS Noetic、Gazebo Classic、PX4 `v1.13.0-beta1-1259-g79c55614d8`。该版本在 PX4 根目录加载 `Tools/setup_gazebo.bash`，将 PX4 根目录和 `Tools/simulation/gazebo/sitl_gazebo` 加入 `ROS_PACKAGE_PATH`。用上面的方柱世界，启动参数换成 `vehicle:=iris_vision gui:=false interactive:=false`。仅在独立 SITL 中设置 `EKF2_HGT_REF=3`（视觉高度）和 `MPC_LAND_SPEED=0.4`，重启仿真后测试。每轮从初始位置开始，勿将这些参数直接写入实机。

| 周期与目标 | Gazebo 实际圈数 | 相对高度均值（范围） | 最小半径 | 真值估时 | 节点 TOTAL |
|---|---:|---:|---:|---:|---:|
| 6 s × 2 | 2.043 | 0.793 m（0.729–0.848） | 1.187 m | 21.68 s | 24.56 s |
| 4 s × 10 | 10.023 | 0.824 m（0.725–0.872） | 1.114 m | 49.46 s | 52.44 s |

独立记录 `/gazebo/model_states`，按实际柱心 `(-1.2, 0)` 展开极角。圈数和高度范围统计自开始绕飞到最后一条轨迹记录，真值估时取相对静止高度超过 1 cm 的首末样本。节点等待飞控确认着陆，有延迟。十圈最大三维跟踪误差 0.411 m，接近保护阈值 0.45 m，仿真中 MAVROS 出现过时间同步重置提示。实机需独立验证定位漂移、净空和跟踪误差，现场人工数圈和计时为准。

### 提速复测（仅 SITL）

沿用上述真值口径，保持 `min_safe_radius=0.85`、`max_track_err=0.45`、`max_err_persist=1.0`。半径选 1.20 m 以减少起飞时的水平移动，仍可独立调整。

| 周期 | 真值圈数 | 真值估时 | 节点 TOTAL | 最小半径 | 平均高度 | CSV 最大跟踪误差 |
|---|---:|---:|---:|---:|---:|---:|
| 3.5 s | 10.027 | 44.41 s | 47.44 s | 1.005 m | 0.831 m | 0.399 m |
| 3.2 s | 10.027 | 41.12 s | 44.16 s | 0.984 m | 0.839 m | 0.425 m |
| 3.2 s 复测 | 10.026 | 41.32 s | 44.44 s | 0.991 m | 0.846 m | 0.441 m |

3.2 s 两轮均已自动降落，但误差峰值接近保护阈值。保持默认配置。仅在上述独立仿真中，用以下命令复现提速测试，每轮重置仿真并确认起点、定位与模型。

```bash
roslaunch uav_circle_mission circle_mission.launch dir_deg:=0.0 circle_radius:=1.20 lap_period:=3.2 laps:=10 csv_path:=/tmp/speed.csv
```

已加载 catkin 工作区且 ROS master 正常运行时，在仓库根目录运行 `python3 test/preflight_test.py`。测试将 MAVROS 话题和服务重映射到隔离命名空间，检查已解锁启动、预发送时退出 OFFBOARD、定位中断和状态心跳中断。飞控状态消息超过 3 秒未更新时节点退出，空中失联时依赖 PX4 自身失联保护，实机前需核实该配置。

## 6. 参数表

`config/circle_mission.yaml` 里都有注释；常用参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `circle_radius` | 1.30 m | 绕飞半径（柱心→飞机中心）。方柱角点距柱心 0.424 m，还要加上机体碰撞半宽（iris≈0.235 m）与起步内切余量；0.85 m 在仿真中会擦柱，最小推荐 1.10 m |
| `circle_height` | 0.80 m | 绕飞高度 |
| `lap_period` | 4.0 s | 匀速段参考周期 |
| `laps` | 10 | 圈数 |
| `dir_deg` | 0.0 | 起飞点相对柱心方位角，现场标定 |
| `takeoff_dist` | 1.2 m | 起飞点到柱心水平距离 |
| `clockwise` | false | false 逆时针 / true 顺时针 |
| `control_rate` | 50 Hz | 控制循环频率 |
| `prestream_s` | 2.0 s | 进入 Offboard 前连续发设定值时长（需 > 1 s） |
| `auto_arm_offboard` | true | false = 飞手手动解锁并切 OFFBOARD，节点只等状态 |
| `pose_timeout` | 0.5 s | 定位超时保护 |
| `max_track_err` / `max_err_persist` | 0.45 m / 1.0 s | 跟踪误差保护 |
| `min_safe_radius` | 0.85 m | 实际半径小于该值立即保护（太贴柱）。必须大于 0.424 m + 机体半宽，否则擦柱前来不及触发 |
| `max_ref_extra_laps` | 0.75 | 参考进度领先实际超过该圈数 → 保护 |
| `abort_land` | false | 保护动作：false 原地保持等飞手；true 直接降落 |
| `land_mode` | `AUTO.LAND` | PX4 降落模式 |
| `csv_path` | `""` | 例 `/tmp/circle.csv`，20 Hz 记录参考/实测/误差/圈数 |

## 7. 轨迹与计圈

按讲义 5.2 节，位置、速度、加速度取自同一时刻。角速度用半余弦曲线从零升到 `ω = 2π/T`，最后对称减至零，默认各用 1.2 s。变速段同时提供切向加速度 `Rα` 与向心加速度 `Rω²`。中间各圈连续通过，无逐圈停顿。

到达高度并稳定后，以实测起始角为基准，累加相邻位置极角的有向差，跨 ±π 时展开，反向移动扣回进度。参考终点多留 0.05 圈（18°）以便越过起始射线。参考停稳且反馈超过目标圈数 0.025 圈（9°）才请求 `AUTO.LAND`。若进度落后超限或终点等待超过 `T × max_ref_extra_laps` 仍未满圈，进入保护。

无需 ROS 的离线测试，在仓库根目录执行：

```bash
g++ -std=c++14 test/orbit_test.cpp -o /tmp/orbit_test && /tmp/orbit_test
```

## 8. 提速前核对

半径 1.30 m 时，4 s/圈的匀速段约 2.04 m/s、3.21 m/s²。3 s/圈需要 5.70 m/s²，超过仓库参数脚本中 5.0 m/s² 的设置。核对实际机型的速度、加速度、倾角限制和变速段余量。`scripts/set_px4_params.sh` 会改写包括降落速度在内的多个飞控参数，实机不要直接套用。

## 9. 测试与提速流程

1. **拆桨地面测试**：启动 launch，看日志 `home / pillar_center / circle_start` 是否符合现场几何；检查服务调用是否正常。
2. **低速 2 圈**：`lap_period:=6.0 laps:=2`，观察跟踪误差 `err` 与 `lap_time`。
3. 先在仿真逐步缩短到 `lap_period:=4.0`，检查实际最小半径、高度和跟踪误差，验证十圈后降落。实机从低速双圈重新验证。
4. 正式使用 `laps:=10` 和已验证的周期。飞手随时准备接管，另安排同学数圈和计时。

## 10. 安全说明

- **半径**：`R` 不能只按“角点到柱心 0.424 m”算净空，必须再加机体/桨叶碰撞半宽，以及起步从静止加速时轨迹向圆内切的余量。建议 `R ≥ 1.10 m`，默认 `1.30 m`；`min_safe_radius` 默认 `0.85 m`，实际半径低于此立即 ABORT 保持。若机体更大，按 `R ≥ 0.424 + 机体半宽 + 0.45 m` 取。
- **进入 Offboard**：节点会先连续发设定值 ≥ `prestream_s`（2 s，>2 Hz），再请求 OFFBOARD 与解锁。
- **ABORT 行为**：默认原地位置保持并打印 `ABORT ... Take over with RC!`，定位失效时无法保证悬停，立即遥控接管；确认环境安全后可设 YAML 中 `abort_land: true` 直接降落。
- **定位**：依赖 `/mavros/local_position/pose` 有效（EKF/光流/GPS 任一定位源）。超时 0.5 s 触发 ABORT。
- **偏航**：掩码 3360 忽略偏航/偏航角速度，机头保持进入时的朝向；多旋翼全向机动不受影响，也避免快速绕圈时偏航饱和。

## 11. 故障排查

| 现象 | 排查 |
|---|---|
| 一直 `waiting: pose_ok=0` | 检查 MAVROS 是否收到定位、话题 `/mavros/local_position/pose` 是否有数据、`fcu_url` 是否正确 |
| 不切 OFFBOARD / 不解锁 | 检查遥控器、飞行前检查项、是否在地面且无故障；可改用 `auto_arm_offboard:=false` 手动切 OFFBOARD 并解锁 |
| `ABORT: holding` | 看错误日志：`tracking error ... persists` 或 `pose timeout` 或 `too close to pillar`。降低速度/检查定位后重试 |
| 起飞后几秒内 `err` 冲到 0.6 m 以上、保持点贴在某条直线（如 y≈0.56 或 x≈-0.56 附近） | 典型"擦柱"：半径太小（0.85 m 时机身碰撞盒距柱角只剩约 0.09 m），飞机内切撞上方柱后被卡住。把 `circle_radius` 加到 1.10～1.30 m，`min_safe_radius` 设 0.85，并重启 SITL 再飞 |
| 每次重跑前 | 保护后飞机停在半路，节点下次启动会把当前位置当 `home`；必须先重启 SITL 让飞机回到 (0,0)，并核对日志 `home=(0.00, 0.00)` |
| 绕圈时圈时偏大 | 飞控限幅（`MPC_ACC_HOR` 等）或电池电压不足；看 CSV 中 `err` 与 `laps` 曲线 |
| 位置整体偏一个方向 | `dir_deg` 标定不准；重跑 `calibrate_yaw.py`，或检查起飞点是否真的距柱心 1.2 m |

## License

MIT
