# uav_circle_mission

ROS 1 + MAVROS + PX4 Offboard 的**绕方柱十圈**任务节点（适配 UAV-330 等多旋翼实机）。开箱即用：自动解锁、起飞爬升、连续绕飞 10 圈、自动降落，并输出每圈实际用时与"离地→触地"总时间。

对应讲义中「第 5.2 节 连续参考轨迹」的方法：圆周轨迹有解析的位置、速度、向心加速度，每轮把三者一起填进 `PositionTarget` 下发，PX4 按位置+速度+加速度前馈跟踪，比纯位置控制更平稳、更准、更快。

> 默认 `lap_period = 4.0` s/圈，远低于要求的上限 **6 s/圈**；可根据实测跟踪情况在 3.5～5.0 s 间调整。绕圈起步带 `start_ramp_s`（默认 1.2 s）平滑，首圈实际用时约多 0.6 s。

> 团队协作（邀请成员、分支与 PR 流程、改动约定）见 [CONTRIBUTING.md](CONTRIBUTING.md)。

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
│   ├── circle_mission.yaml       # 全部参数的默认值与注释
│   ├── real_flight.env           # 实机 tmux 一键启动的现场配置
│   └── sim_gui.env               # 可视化仿真分终端配置（终端 2 的 circle.sh sim 使用）
├── shell/
│   ├── circle.sh                 # 薄入口：参数解析+分发（参照 square.sh，重逻辑在 lib/）
│   ├── run_sitl_gui.sh           # 纯起仿真：Gazebo GUI + PX4 SITL + MAVROS
│   └── lib/                      # 模块化子脚本（按职责拆分）
│       ├── common.sh             # 配置解析 / ROS 环境 / 进程清理 / MAVROS 读取等待
│       ├── session.sh            # tmux 会话编排 + 全停（显式杀进程）
│       ├── preflight.sh          # 任务预检 + 雷达测柱心 + roslaunch
│       └── calibrate.sh          # 起飞点方位角标定
├── scripts/
│   ├── calibrate_yaw.py          # 现场标定 dir_deg
│   ├── set_px4_params.sh         # 通过 MAVROS 设置 PX4 参数（仿真/实机）
│   ├── radar_pillar.py           # 雷达自动测柱心（方柱/圆柱，读原始 Livox 点云）
│   └── mock_radar_pillar.py      # 仿真合成柱体点云（测试 radar 链路）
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
4. 把该值填入启动命令 `dir_deg:=...`。也可直接用 `./shell/circle.sh calibrate` 一次启动 roscore + MAVROS + 标定，在 Pane 2 看结果。

> 若场地允许把起飞点摆在柱心**正东**，可直接 `dir_deg:=0`（ENU 的 X 正向即东）。

## 5. 运行

### 方式 A：tmux 一键启动（实机推荐）

`shell/circle.sh` 按 `template2026_ws/shell/square.sh` 的窗格方式管理节点：会话 `ros_session`、窗口 `main_nodes`，三个窗格 `tiled` 排列：

| Pane | 内容 |
|---|---|
| 0 | `roscore` |
| 1 | `sleep 3` 后 `roslaunch fly_demo utils.launch`（飞控连接、雷达和定位，与 `square.sh` 相同） |
| 2 | `sleep 8` 后自动做启动前检查并启动 `circle_mission.launch`；节点在地面【上锁】保持（电机不转），在此窗格输入 `1` 后才解锁+OFFBOARD+起飞 |

使用：

```bash
cd ~/circle_ws/src/uav_circle_mission
# 先按现场修改（至少确认 FCU_URL 和 DIR_DEG）
nano config/real_flight.env

# 启动
./shell/circle.sh
```

`config/real_flight.env` 默认值：

- `UTILS_LAUNCH=roslaunch fly_demo utils.launch`：Pane 1 的组合启动命令，照抄 `square.sh`；如果只需要 MAVROS，可改为 `UTILS_LAUNCH=roslaunch mavros px4.launch`；
- `FCU_URL=/dev/ttyUSB0:921600`，按实机串口改（例如 `/dev/ttyACM0:921600`）；当 `UTILS_LAUNCH` 留空时才用 `FCU_URL`/`GCS_URL` 直接启动 MAVROS；
- `DIR_DEG=0.0`，用 `./shell/circle.sh calibrate` 或 `scripts/calibrate_yaw.py` 标定；
- `MISSION_CONFIG=config/circle_mission.yaml`：圈数 `laps`、每圈周期 `lap_period` 以该 YAML 为准（默认 10、4.0 s），启动时由 `rosparam load` 导入；编辑 YAML 后下次脚本启动自动生效，实机也可手动 `rosparam load`/`rosparam set`（节点启动前）；
- `CIRCLE_RADIUS=1.30`、`CIRCLE_HEIGHT=0.80`；
- `AUTO_ARM_OFFBOARD=true`：节点自动请求解锁并切 OFFBOARD；若想手动切 OFFBOARD/解锁，改为 `false`（节点只持续发 setpoint 等待飞手操作）；
- `WAIT_CONFIRM=1`：节点在地面【上锁】保持（电机不转）并在 Pane 2 提示；输入 `1` 后才解锁+切 OFFBOARD+起飞；`WAIT_CONFIRM=0` 时预流结束后自动解锁起飞；
- `START_DELAY_S=0`：可选，启动任务节点前的倒计时秒数，默认 0。

实机正常流程：编译后直接 `./shell/circle.sh` → Pane 0 起 roscore，Pane 1 起飞控/雷达/定位，Pane 2 自动预检并启动任务节点 → 节点自动解锁并切 OFFBOARD（地面保持）→ Pane 2 出现两行提示 `OFFBOARD ready; holding on ground.` 和 `Type 1 to take off` → 输入 `1` 并回车 → 起飞、绕圈、降落。无需先手动切模式；如果 `AUTO_ARM_OFFBOARD=false`，则在节点预流后手动切 OFFBOARD 并解锁，再按 `1`。在确认提示处输入其它内容会取消：节点切 `AUTO.LAND` 并请求上锁，等飞控确认 `disarmed` 后才退出。

启动前检查（Pane 2）会依次：等待 `/mavros/state connected: True` → 检查飞控已上锁 → 等待 `/mavros/local_position/pose` → 用 `rosparam load` 导入 `MISSION_CONFIG` 指向的 YAML（并打印 `laps`/`lap_period`） → 按 `SET_PX4_PARAMS` 决定是否运行 `scripts/set_px4_params.sh` → 打印 CSV 路径 →（若 `PILLAR_SOURCE=radar`）运行 `scripts/radar_pillar.py` 读原始 Livox 点云自动测柱心、覆盖 `DIR_DEG`/`TAKEOFF_DIST` → 启动任务节点。任何一步不满足都不会启动任务节点；`SET_PX4_PARAMS=0` 可跳过改飞控参数。

任务启动后，Pane 2 每秒额外打印一次 `[circle] mission time = xx.xx s`：计时从检测到起飞（`liftoff`）开始，到触地（`touchdown`）停止。触地后打印 `MISSION SUMMARY`，先列出每一圈的 `LAP k: xx.xx s`（含累计时间），再打印 `AVERAGE lap time`（全部圈的平均单圈耗时）与去掉起步首圈后的平均单圈耗时，最后打印 `touchdown. TOTAL mission time (liftoff->touchdown, includes flight + landing) = xx.xx s` 总时长。

**实机调整圈数/每圈周期（rosparam）**：编辑 `config/circle_mission.yaml` 里的 `laps` 和 `lap_period`，下次运行 `./shell/circle.sh` 时 Pane 2 会用 `rosparam load` 导入；也可以手动导入/查看：

```bash
rosparam load $(rospack find uav_circle_mission)/config/circle_mission.yaml /circle_mission
rosparam get /circle_mission/laps
rosparam get /circle_mission/lap_period
```

节点只在启动时读取参数，改完 YAML/rosparam 后需重新启动任务节点（不需要重新编译）；`lap_period` 和 `laps` 已不再由 launch arg 覆盖，以 YAML/参数服务器为准。

tmux 操作：

- `Ctrl-b` + 方向键：切换窗格；
- `Ctrl-b d`：分离，节点继续运行；
- `tmux attach -t ros_session`：重新进入任务会话；`tmux attach -t sitl`：重新进入仿真会话；
- `./shell/circle.sh stop`：**全停（推荐）**——关 tmux 会话，并**显式按进程名杀掉**所有飞行/仿真进程（任务、roslaunch、gazebo、px4、mavros、roscore），杀两遍并校验无残留；
- `tmux kill-server`：只杀 tmux 窗格里的 shell，**实测会漏杀** roslaunch/rosmaster/gzclient 等孤儿进程，**不要单独用它来停飞机**；务必用 `./shell/circle.sh stop`。

只标定 `dir_deg`：把飞机放在起飞点、机头正对柱心，执行 `./shell/circle.sh calibrate`。Pane 2 等待 MAVROS/pose 后运行 `calibrate_yaw.py`，把打印的 `suggested dir_deg` 填入 `config/real_flight.env` 的 `DIR_DEG`，再按 Enter 关闭会话。

只查看配置和将要执行的窗格命令（不启动任何节点）：`./shell/circle.sh --dry-run`。

> Pane 1 默认命令与 `template2026_ws/shell/square.sh` 一致：`sleep 3; roslaunch fly_demo utils.launch`（启动飞控、雷达和定位）。如果实机只需要 MAVROS，可在 `config/real_flight.env` 里改 `UTILS_LAUNCH=roslaunch mavros px4.launch`（或留空，回退到按 `FCU_URL`/`GCS_URL` 启动 MAVROS）。脚本会自动探测包所在工作空间的 `devel/setup.zsh`/`setup.bash`，窗格默认用 `zsh`（没有则 `bash`）。照抄 `square.sh`：开头先清掉旧会话/残留进程再起，**不做 master 检查、不报错**。

#### 雷达自动测柱心（PILLAR_SOURCE=radar）

现场柱心的**方向角 `DIR_DEG` 和距离 `TAKEOFF_DIST` 不固定**时，可让雷达在起飞前自动测出，不必手填/标定。预检脚本 `scripts/radar_pillar.py` **直接读 Livox 原始点云** `/livox/lidar`（`livox_ros_driver2/CustomMsg`，`laser_livox` 系）与 `/mavros/local_position/pose`（map 系），把点变换到 map 系、滤除地面/杂波、聚类出竖直柱体，再**自动区分方柱/圆柱**并重建柱心（不依赖 task-5 感知节点）。形状由 `PILLAR_SHAPE` 控制：`auto`（默认，自动区分）/`square`/`cylinder`。

- **圆柱**：侧面回波在 XY 共圆，用 Kasa 圆拟合，圆心即轴线中心（圆拟合对圆柱天然适用）。
- **方柱**：横截面是边长 `S`（`PILLAR_SIZE`，默认 0.6 m）的正方形，从外部最多看到 3 个面，XY 凸包分别为线段（1 面）/三角形（2 面，含一条 `S√2` 封口对角边）/完整正方形（3 面）；脚本按凸包最长边是否为对角边区分情形，重建出柱心。**方柱不能用圆拟合**——正对视图退化成线段（拟合秩亏），转角/三面拟合圆心偏向可见面（偏约 0.3 m，有撞柱风险），故必须用几何法。
- **auto 判据**：圆拟合成功且 median 径向误差 ≤ `--circle-err-thresh`（默认 0.025 m）、半径在 `[--min-radius, --max-radius]`（默认 0.05～1.0 m）→ 判为圆柱用圆心；否则按方柱几何法。离线验证（合成光线投射、多方位角）：圆柱圆拟合误差≈0、方柱几何法误差 < 0.001 m，两类区分清晰。

得到柱心 `(cx, cy)` 后，用飞机当前位姿计算（与节点 `cx = hx - takeoff_dist*cos(dir)` 一致），覆盖 `DIR_DEG`/`TAKEOFF_DIST` 再启动任务：

```text
takeoff_dist = hypot(pose.x - cx, pose.y - cy)
dir_deg      = atan2(pose.y - cy, pose.x - cx)   # 柱心 → 起飞点
```

启用条件与步骤：

1. 实机 Livox 驱动发布 `/livox/lidar`，MAVROS 发布 `/mavros/local_position/pose`（map 系）；运行环境有 `numpy` 与 `livox_ros_driver2` 消息。若 livox 消息包与本包不在同一工作空间，在 `config/real_flight.env` 设 `EXTRA_WS_SETUP=<livox工作空间>/devel/setup.bash`（脚本会在窗格里额外 source 它，并按窗格 shell 自动选 setup.zsh/bash）。**无需 task-5 的 perception_pointcloud/mission_msgs。**
2. 在 `config/real_flight.env` 设 `PILLAR_SOURCE=radar`；`PILLAR_SHAPE` 默认 `auto` 即可（已知形状可显式设 `square`/`cylinder`）；方柱按实际确认 `PILLAR_SIZE`（横截面边长）。
3. 正常 `./shell/circle.sh`。预检运行 `radar_pillar.py`，等待连续 `RADAR_MIN_FRAMES` 帧有效检测（超时 `RADAR_TIMEOUT_S`）→ 打印测得的柱心、形状、`dir_deg`、`takeoff_dist` → 之后仍是输入 `1` + Enter 起飞。

安全约束：雷达无有效检测、距离超出 `[RADAR_MIN_DIST, RADAR_MAX_DIST]`、位姿过期或坐标系非 map 时，预检失败、**不启动任务**；检测到多个柱体候选时取最近一个并告警（脚本 `--require-single` 可改为直接失败）；方柱凸包尺寸与 `PILLAR_SIZE` 不符、圆柱半径越界的杂波会被剔除。假设目标柱体完整在视野内（1～3 m 距离、360° 雷达满足）。**实机首次仍建议核对打印的柱心与形状是否合理。** `manual` 模式（默认）行为完全不变。

仿真里验证 radar 链路（无需真实雷达）：

```bash
# 终端 1：正常起 SITL（bash shell/run_sitl_gui.sh）
# 终端 2：source 含 livox_ros_driver2 的工作空间后，合成柱体点云
source ~/airhust_ws/devel/setup.bash --extend
python3 scripts/mock_radar_pillar.py --pillar-x -1.2 --pillar-y 0.0                 # 方柱
# 或圆柱：python3 scripts/mock_radar_pillar.py --shape cyl --radius 0.3 --pillar-x -1.2
# 终端 3：sim_gui.env 设 PILLAR_SOURCE=radar、EXTRA_WS_SETUP=~/airhust_ws/devel/setup.bash 后
./shell/circle.sh sim
```

### 实机飞行流程与每一步飞机状态（规范以参考项目 template2026_ws 为准）

实机用方式 A（`./shell/circle.sh`）。流程与参考 `square.sh`/`square.cpp` 一致：一个 tmux 会话起 roscore + 飞控/雷达/定位（utils.launch）+ 任务，**按 1 后才解锁**，降落用 precision_land 式缓降。每一步完成后飞机的状态：

| 步骤 | 操作 / 自动动作 | 完成后飞机状态 |
|---|---|---|
| 1 起脚本 | `./shell/circle.sh`：tmux 起 roscore(Pane0)、utils.launch 飞控+雷达+定位(Pane1)、任务预检(Pane2) | **上锁静止**在地面，电机不转；MAVROS 连飞控、定位/雷达就绪 |
| 2 预检 | 等 MAVROS connected + pose；设 PX4 参数；radar 模式自动测柱心并打印 | 仍**上锁静止**；柱心/形状/dir_deg/takeoff_dist 已确定（radar）或用手填值（manual） |
| 3 初始化 | 节点记录 home、算柱心与圆周起点；STREAM 持续发地面设定值 | **上锁静止**，设定值流已建立（Offboard 就绪），电机不转 |
| 4 等待确认 | Pane2 提示 `Type 1 to take off`，地面保持 | **上锁静止**等待飞手，电机仍不转（与参考一致：按 1 前不解锁） |
| 5 按 1 解锁 | 飞手在 Pane2 输入 `1`+Enter → 节点请求解锁 + 切 OFFBOARD | **解锁、电机转动**、进入 OFFBOARD，仍在地面（尚未起飞） |
| 6 起飞 | 斜飞到圆周起点（高度 H=0.8 m） | **悬停**在圆周起点 0.8 m，对准绕飞入口 |
| 7 绕圈 | 解析参考 + 径向纠偏绕柱 `laps` 圈（默认 10） | 持续绕柱飞行，每圈打印用时；护栏实时监控（贴柱/误差/定位） |
| 8 降落 | 先原地悬停稳定（`land_hover_s`，默认 2 s），再按住当前 XY 竖直缓降（≤0.5 m/s），触地后显式上锁 | **先悬停 → 触地、上锁、电机停**；3 s 未上锁自动退回 AUTO.LAND 兜底 |
| 9 统计 | 打印每圈/总/平均用时，节点结束 | **上锁静止**在地面 |
| 10 全停 | `./shell/circle.sh stop`：关会话 + 显式杀所有飞行进程 | 飞机上锁静止；地面站/雷达/仿真等**所有进程退出** |

要点（与参考项目一致）：
- **按 1 前电机不转**：参考 `square.cpp` 先读 `1 to go on` 再解锁；本任务同样在地面【上锁】等待，按 1 才解锁+OFFBOARD+起飞。
- **降落更稳**：进入降落后先原地悬停稳定（`land_hover_s`），再按住 XY 竖直缓降（参考 `precision_land`）；本任务在此基础上加触地显式上锁 + 兜底，避免上锁前节点退出。
- **全停必须用 `./shell/circle.sh stop`**：`tmux kill-server` 会漏杀 roslaunch/gazebo 等孤儿进程（实测），stop 显式按进程名杀两遍并校验无残留。
- 任何阶段触发护栏（定位超时/跟踪误差/贴柱/参考进度）→ ABORT 原地位置保持等飞手接管（`abort_land=true` 则直接降落）。
- 首飞建议：`laps=2`、`lap_period=6.0` 低速验证，核对打印的柱心/形状后再恢复正常参数。

### 方式 B：一键启动（MAVROS + 节点）

```bash
roslaunch uav_circle_mission circle_mission_full.launch \
    fcu_url:=/dev/ttyUSB0:921600 \
    dir_deg:=<标定值>
# 圈数/每圈周期在 config/circle_mission.yaml 中调整（默认 laps=10、lap_period=4.0）
# 可选：进入 OFFBOARD 后按 1 起飞，加 wait_confirm:=true
```

SITL 时 `fcu_url:=udp://:14540@localhost:14557`。

### 方式 C：分步（已有自己的 MAVROS 启动方式）

```bash
# 终端 1：你已有的 mavros px4.launch
# 终端 2：
roslaunch uav_circle_mission circle_mission.launch dir_deg:=<标定值>
```

启动后看 `[circle]` 前缀日志：

```
[circle] waiting: fcu_connected=1 pose_ok=1
[circle] home=(0.00, 0.00) pillar_center=(-1.20, 0.00) circle_start=(0.10, 0.00)
[circle] R=1.30 m  H=0.80 m  T=4.00 s/lap (CCW)  laps=10  v=2.04 m/s  a_n=3.21 m/s^2  ramp=1.20 s
[circle] arming requested
[circle] OFFBOARD requested
[circle] OFFBOARD + armed, takeoff to (0.10, 0.00, 0.80)
[circle] liftoff detected (timer start)
[circle] circle start, timer t0 recorded
[circle] LAP 1 done  lap_time=4.76 s  elapsed=4.76 s  err=0.36 m
...
[circle] LAP 10 done  lap_time=4.00 s  elapsed=40.80 s  err=0.36 m
[circle] 10 full laps completed -> AUTO.LAND
[circle] ==================== MISSION SUMMARY ====================
[circle] LAP 1: 4.76 s   (cumulative 4.76 s)
...
[circle] LAP 10: 4.00 s   (cumulative 40.80 s)
[circle] 10 laps recorded; sum of lap times = 40.80 s
[circle] AVERAGE lap time = 4.08 s  (10 laps)
[circle] AVERAGE lap time excluding first ramp lap = 4.00 s  (9 laps)
[circle] touchdown. TOTAL mission time (liftoff->touchdown, includes flight + landing) = 46.22 s
[circle] ========================================================
```

计时口径：`liftoff → touchdown`，与比赛计分一致；绕圈只是其中 10×`lap_time`，总时长已包含起飞爬升、绕圈和降落过程。

### 方式 D：先在虚拟机仿真（PX4 SITL + Gazebo Classic + MAVROS）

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

**终端 2：等 MAVROS 连接后设置 PX4 参数**

```bash
source /opt/ros/noetic/setup.bash
rostopic echo -n1 /mavros/state        # 等 connected: True 再继续
bash ~/catkin_ws/src/uav_circle_mission/scripts/set_px4_params.sh
```

`lap_period=4.0` 所需向心加速度约 3.21 m/s²，`lap_period=3.0` 需约 5.70 m/s²（倾角约 30°）。脚本把 `MPC_ACC_HOR` / `MPC_ACC_HOR_MAX` 设到 5.0、倾角上限设到 35°，并放开水平速度、升降速度与降落速度；实际跟踪能力还取决于机体的倾角/推力余量，提速前请先低速验证。

注意：`MPC_TILTMAX_AIR` 是浮点参数，必须写 `35.0`（写 `35` 时终端会报 `param types mismatch param: MPC_TILTMAX_AIR` 并重试到超时）。启动 Gazebo 时若出现 `Could not resolve host: fuel.gazebosim.org` 之类的联网告警，是虚拟机离线导致的无害重试；若卡住，可在启动 SITL 的终端先执行 `export GAZEBO_MODEL_DATABASE_URI=""`。

**终端 3：启动任务节点（先低速验证，再正式）**

```bash
source /opt/ros/noetic/setup.bash
# 第 1 步：低速 2 圈——复制一份 YAML 并改 laps/lap_period
cp $(rospack find uav_circle_mission)/config/circle_mission.yaml /tmp/circle_sim_slow.yaml
sed -i 's/^lap_period: 4.0/lap_period: 6.0/; s/^laps: 10/laps: 2/' /tmp/circle_sim_slow.yaml
roslaunch uav_circle_mission circle_mission.launch \
    config:=/tmp/circle_sim_slow.yaml dir_deg:=0.0 csv_path:=/tmp/circle_sim_1.csv

# 第 2 步（第 1 步通过后）：正式参数 4.0 s/圈、10 圈（默认 YAML）
roslaunch uav_circle_mission circle_mission.launch \
    dir_deg:=0.0 csv_path:=/tmp/circle_sim_2.csv
```

> 仿真里**不要**用 `circle_mission_full.launch`：它会另起一个 `mavros px4.launch`（默认开串口设备），与终端 1 里 `mavros_posix_sitl.launch` 自带的 MAVROS 重复。仿真只用 `circle_mission.launch`。

**看什么、算通过**

- 日志依次出现：`arming requested` → `OFFBOARD requested` → `OFFBOARD + armed, takeoff to ...` → `liftoff detected` → `circle start`。刚启动 SITL 的几秒内解锁可能被拒，节点会每秒重试，属正常。
- 每圈：`LAP k done  lap_time=...  elapsed=...  err=...`。`lap_period=4.0` 时首圈因起步平滑约 4.6～4.8 s，后续应在 3.9～4.1 s；SITL 实测最大跟踪误差 0.54 m，低于 0.75 m 保护阈值（3.0～5.0 s/圈 10 圈测试最大 0.62 m）。
- 结束：`10 full laps completed -> AUTO.LAND` → 触地后 `MISSION SUMMARY` 列出各圈用时、`AVERAGE lap time`（平均单圈耗时，另附去掉起步首圈的平均值）→ `touchdown. TOTAL mission time ...`，10 圈总时长约 45～48 s（`liftoff→touchdown`，包含飞行和降落）。
- 回放数据：`/tmp/circle_sim_2.csv`（20 Hz）列 `t_s,ref_x,ref_y,ref_z,act_x,act_y,act_z,err_m,laps`，把 `ref`/`act` 画在一起对比圆、画 `err_m` 曲线即可。
- 若 `ABORT: holding`：看前一行原因。`tracking error ... persists` → 参数未生效或速度过快；`radial ... too close to pillar` → 实际半径过小；`pose timeout` → 仿真卡顿或 MAVROS 断连。仿真时可加 `abort_land:=true` 让它直接降落。

### 方式 E：可视化仿真一键启动（照抄 square.sh 结构，推荐）

日常可视化调试用本方式，**一个命令**把仿真和任务都起在同一个 tmux 会话里，`./shell/circle.sh stop` 全停。照抄 `square.sh`：开头先清掉旧会话/残留仿真再起，**不做 master 检查、不报错**，所以无论之前有没有起过仿真都能直接跑。

```bash
cd ~/circle_ws/src/uav_circle_mission
./shell/circle.sh sim
```

- 脚本读取 `config/sim_gui.env`，在 tmux 会话 `ros_session` / 窗口 `main_nodes` 里 `tiled` 三窗格（**与实机结构完全相同，只是 Pane 1 的飞行栈换成 SITL**，任务永远在 Pane 2）：
  - **Pane 0**：roscore；
  - **Pane 1**：SITL 仿真（`run_sitl_gui.sh --fg`：Gazebo GUI + PX4 + MAVROS，复用 Pane 0 的 roscore，加载 `worlds/circle_pillar.world`）；
  - **Pane 2**：自动预检并启动任务；节点在地面【上锁】保持（电机不转），在 **Pane 2** 输入 `1` 后才解锁+OFFBOARD+起飞（`WAIT_CONFIRM=0` 则自动解锁起飞）。
- 圈数和周期在 `config/circle_mission.yaml`（默认 `laps=10`、`lap_period=4.0`），启动时 `rosparam load` 导入。低速验证可改 YAML 或把 `MISSION_CONFIG` 指向副本，再 `./shell/circle.sh stop` 后重跑。
- **全停（推荐）**：`./shell/circle.sh stop`（显式杀所有飞行/仿真进程并校验无残留）；`tmux kill-server` 会漏杀 roslaunch/gazebo 等孤儿进程，**不要单用**。`Ctrl-b d` 分离后仿真仍在后台运行。
- 仿真中不要再手动运行 `circle_mission_full.launch`（会重复起 MAVROS），也不要用实机模式 `./shell/circle.sh`。
- 只检查配置和窗格命令：`./shell/circle.sh sim --dry-run`。
- `run_sitl_gui.sh` 是可选的"纯起仿真"脚本（只起 SITL、上锁静止，不含任务）；`circle.sh sim` 已自带起仿真，会先清掉它起的 `sitl` 会话再统一重起，无需先手动跑它。

> **降落与绕圈已照抄参考项目 `template2026_ws` 的 `template.h`**：降落先原地悬停稳定（`land_hover_s`）再 `precision_land` 式按住当前 XY 竖直缓降、触地后显式上锁（`MPC_Z_VEL_MAX_DN=0.5`，比 AUTO.LAND 更稳且不漂）；绕圈在解析连续参考（位置+速度+向心加速度前馈）上叠加 `circle_advanced` 的**径向速度闭环纠偏**，抑制半径漂移、提高绕柱精度。安全护栏（定位超时/跟踪误差/贴柱/参考进度）保留。

## 6. 参数表

`config/circle_mission.yaml` 里都有注释；常用参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `circle_radius` | 1.30 m | 绕飞半径（柱心→飞机中心）。方柱角点距柱心 0.424 m，还要加上机体碰撞半宽（iris≈0.235 m）与起步内切余量；0.85 m 在仿真中会擦柱，最小推荐 1.10 m |
| `circle_height` | 0.80 m | 绕飞高度 |
| `lap_period` | 4.0 s | 每圈参考时长；要求 < 6 s |
| `start_ramp_s` | 1.2 s | 绕圈起步平滑时间：角速度在此时长内从 0 按半余弦（S 曲线）升到 ω，角加速度从 0 开始并回到 0，参考加加速度有界；避免悬停中瞬间进入满速参考造成落后/内切，也避免加速度阶跃；0 关闭（旧行为）。首圈实际用时约多 `start_ramp_s/2` |
| `laps` | 10 | 圈数 |
| `dir_deg` | 0.0 | 起飞点相对柱心方位角，现场标定 |
| `takeoff_dist` | 1.2 m | 起飞点到柱心水平距离 |
| `clockwise` | false | false 逆时针 / true 顺时针 |
| `control_rate` | 50 Hz | 控制循环频率 |
| `prestream_s` | 2.0 s | 进入 Offboard 前连续发设定值时长（需 > 1 s） |
| `auto_arm_offboard` | true | false = 飞手手动解锁并切 OFFBOARD，节点只等状态 |
| `pose_timeout` | 0.5 s | 定位超时保护 |
| `max_track_err` / `max_err_persist` | 0.75 m / 1.0 s | 跟踪误差保护；SITL 4.0 s/圈正常跟踪峰值约 0.52～0.54 m，3.0 s/圈约 0.62 m |
| `min_safe_radius` | 0.85 m | 实际半径小于该值立即保护（太贴柱）。必须大于 0.424 m + 机体半宽，否则擦柱前来不及触发 |
| `max_ref_extra_laps` | 0.75 | 参考进度领先实际超过该圈数 → 保护 |
| `abort_land` | false | 保护动作：false 原地保持等飞手；true 直接降落 |
| `precision_land` | true | true：先悬停(`land_hover_s`)再按住当前 XY 竖直缓降、触地显式上锁（更稳不漂）；false 直接切 `land_mode` |
| `land_hover_s` | 2.0 s | 进入降落后先原地悬停稳定的时长，之后再竖直缓降 |
| `land_target_z` | -0.15 m | 缓降目标高度（略低于地面）；下降速度由 PX4 `MPC_Z_VEL_MAX_DN` 决定（建议 0.5） |
| `land_mode` | `AUTO.LAND` | 兜底降落模式（掉出 OFFBOARD 或触地仍不上锁时用） |
| `circle_rad_k` / `circle_vrad_max` | 1.2 / 0.55 m/s | 照抄参考 `circle_advanced` 径向纠偏：`v_rad=k*(R-实际半径)` 限幅后叠加到速度前馈，抑制半径漂移 |
| `csv_path` | `""` | 例 `/tmp/circle.csv`，20 Hz 记录参考/实测/误差/圈数 |

默认值下的运动量（`R=1.30, T=4.0`）：`v = ωR ≈ 2.04 m/s`，`a_n = ω²R ≈ 3.21 m/s²`，倾角约 18°；更快可在 YAML 中设 `lap_period=3.0`（`v≈2.72 m/s`，`a_n≈5.70 m/s²`，倾角约 30°），但对跟踪能力要求高得多。

## 7. 为什么不受"6 秒"限制（设计依据）

圆轨迹 `T = 2π / ω`，约束是向心加速度 `a_n = ω²R ≤ a_max`（以及速度上限），所以

```
T_min = 2π · sqrt(R / a_max)
```

取 `R = 1.30 m`、讲义里 PX4 水平加速度限幅 `a_max = 5 m/s²`：`T_min ≈ 3.20 s/圈`；`T = 4.0 s` 时只用约 3.21 m/s²（`T = 3.5 s` 约 4.19 m/s²）。实践上从 `lap_period=6.0` 或 `4.0` 开始，确认跟踪误差再缩短；**2026-12-18 VM 实测 3.0/3.5/4.0/4.5/5.0 s/圈各跑 10 圈全部完成，均无保护触发。** `3.0 s/圈`需约 5.70 m/s²、倾角约 30°，已接近 iris 的跟踪能力边界（最大误差约 0.62 m、最小实际半径约 1.11 m），**2.6 s/圈**实测最小半径会降到约 0.88 m 且误差峰值约 1.01 m，不建议使用。

## 8. PX4 参数建议（提速前核对）

先用 QGC 或 `rosrun mavros mavparam get/set <名> <值>` 核对（不同固件版本参数名略有差异）；也可直接运行 `bash scripts/set_px4_params.sh` 一次设置下表建议值（仿真与实机均可用，需 MAVROS 已连接）：

| 参数 | 建议 | 作用 |
|---|---|---|
| `MPC_ACC_HOR` | 4.5～5.0 | 水平加速度限幅；`T=4.0` 需 ~3.21 m/s²，`T=3.0` 需 ~5.70 m/s²，默认 3.0 可能不够 |
| `MPC_XY_VEL_MAX` | ≥ 3.0 | 水平速度上限（默认足够，确认即可） |
| `MPC_TILTMAX_AIR` | ≥ 35° | 最大倾角（`a_n=3.21` 需约 18°；`a_n=5.70` 需约 30°） |
| `MPC_Z_VEL_MAX_UP` / `MPC_Z_VEL_MAX_DN` | 2.5 / 1.5 左右 | 提高爬升/下降速度，压缩起飞降落耗时 |

> 加速度前馈以 `m/s²` 填入 `acceleration_or_force`，**不含重力**；`FORCE` 位保持 0（掩码 3360 即忽略 `AFZ`/`VZ`/`YAW`/`YAW_RATE`，启用位置 XYZ + 速度 XY + 加速度 XY）。

## 9. 测试与提速流程

1. **拆桨地面测试**：启动 launch，看日志 `home / pillar_center / circle_start` 是否符合现场几何；检查服务调用是否正常。
2. **低速 2 圈**：在 YAML 中设 `lap_period=6.0`、`laps=2`，观察跟踪误差 `err` 与 `lap_time`。
3. **逐步提速**：在 YAML 中把 `lap_period` 依次设为 `5.0`/`4.5`/`4.0`/`3.5`/`3.0`，每次确认连续 10 圈全部完成、无 ABORT，且 CSV 最大 `err < 0.75 m`、实际最小半径明显大于 0.85 m。2026-12-18 VM 实测这 5 个速度各 10 圈全部完成，最大误差 0.47～0.62 m，最小实际半径 1.11～1.20 m。
4. **不要低于 3.0 s/圈**：2.6 s/圈实测最小半径约 0.88 m（接近 0.85 m 保护线）、最大误差约 1.01 m，会触发保护；3.0 s/圈余量也偏小（参数已设 `MPC_ACC_HOR=5`、倾角上限 35°），实机必须先低速验证。
5. 正式：YAML 中 `laps=10`，飞手遥控器随时可切回 Position/Altitude 接管。

## 10. 安全说明

- **半径**：`R` 不能只按“角点到柱心 0.424 m”算净空，必须再加机体/桨叶碰撞半宽，以及起步从静止加速时轨迹向圆内切的余量。建议 `R ≥ 1.10 m`，默认 `1.30 m`；`min_safe_radius` 默认 `0.85 m`，实际半径低于此立即 ABORT 保持。若机体更大，按 `R ≥ 0.424 + 机体半宽 + 0.45 m` 取。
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
| 起飞后几秒内 `err` 冲到 0.6 m 以上、保持点贴在某条直线（如 y≈0.56 或 x≈-0.56 附近） | 典型"擦柱"：半径太小（0.85 m 时机身碰撞盒距柱角只剩约 0.09 m），飞机内切撞上方柱后被卡住。把 `circle_radius` 加到 1.10～1.30 m，`min_safe_radius` 设 0.85，并重启 SITL 再飞 |
| 每次重跑前 | 保护后飞机停在半路，节点下次启动会把当前位置当 `home`；必须先重启 SITL 让飞机回到 (0,0)，并核对日志 `home=(0.00, 0.00)` |
| 绕圈时圈时偏大 | 飞控限幅（`MPC_ACC_HOR` 等）或电池电压不足；看 CSV 中 `err` 与 `laps` 曲线 |
| 位置整体偏一个方向 | `dir_deg` 标定不准；重跑 `calibrate_yaw.py`，或检查起飞点是否真的距柱心 1.2 m |

## 12. 本地 Fork 改动与仿真记录

相对上游（MeowCanFly/uav_circle_mission）的改动：

- **绕圈起步平滑**：新增 `start_ramp_s`（默认 1.2 s），角速度按半余弦（S 曲线）从 0 平滑升到 ω，位置/速度/加速度前馈同步按解析的 φ(t) 计算，参考加加速度有界（T=4 s 时最大约 12 m/s³，T=3 s 时约 21 m/s³，均低于真机 32 m/s³ 的限制）。修复原版从悬停直接进入满速圆周参考、起步落后并向圆内切的问题（原版默认阈值下 6 s/圈在约 1.4 s 触发跟踪误差保护，3 s/圈在约 0.6 s 触发半径保护）。
- **CSV 落盘**：保护触发时统一 flush/close CSV，避免 ABORT 时丢失已记录的轨迹数据。
- **launch 默认值**：`circle_mission_full.launch` 默认 `circle_radius` 从 0.85 修正为 1.30，与配置文件一致。
- **默认节拍**：`lap_period` 从 3.0 调整为 4.0（仍满足 < 6 s/圈）；修正 README 中 3.0 s/圈向心加速度的错误数值（3.72 → 5.70 m/s²）。
- **实机/仿真统一 tmux 一键脚本**：新增 `shell/circle.sh` 与 `config/real_flight.env`、`config/sim_gui.env`。照抄 `hus-king/template2026_ws/shell/square.sh` 的结构：会话 `ros_session`、窗口 `main_nodes`、`tiled` **三窗格**——Pane 0 roscore、Pane 1 飞行栈、Pane 2 任务；**实机与 `sim` 结构完全相同**，只是 Pane 1 的飞行栈不同（实机 `fly_demo utils.launch`，sim 为 `run_sitl_gui.sh --fg` 起 SITL 并复用 Pane 0 的 roscore），任务永远在 Pane 2。节点在地面【上锁】等待，按 `1` 后才解锁+OFFBOARD+起飞（`WAIT_CONFIRM=0` 自动起飞）；支持可选 PX4 参数设置、自动 CSV、`calibrate` 标定与 `stop` 全停（显式按进程名杀两遍并校验无残留，`tmux kill-server` 会漏杀孤儿进程）。脚本按职责拆到 `shell/lib/`（common/session/preflight/calibrate），`circle.sh` 只做参数解析与分发。已在 VM 用 SITL + pillar world 跑通手动/雷达 10 圈（4.0 s/圈）。
- **任务计时显示**：Pane 2（任务窗格）在检测到 liftoff 后每秒打印 `[circle] mission time = xx.xx s`，触地后停止累计；结束时打印 `MISSION SUMMARY`，逐一列出每圈用时，打印 `AVERAGE lap time`（平均单圈耗时，另附去掉起步首圈的平均值），并打印包含飞行和降落的 `touchdown. TOTAL mission time ...` 总时长。
- **参数通过 YAML/rosparam 调整**：圈数 `laps` 和每圈周期 `lap_period` 写入 `config/circle_mission.yaml`（默认 10 圈、4.0 s/圈），C++ 默认周期同步为 4.0 s；`circle.sh` 预检用 `rosparam load` 导入 YAML，`circle_mission.launch` 不再用 launch arg 覆盖这两项，`real_flight.env`/`sim_gui.env` 也不再保存这两个值。实机飞完一次后编辑 YAML 或手动 `rosparam load`/`rosparam set` 即可，无需重新编译。
- **跟踪误差阈值**：`max_track_err` 默认值由 0.45 m 调整为 0.75 m（`config/circle_mission.yaml` 与 C++ 默认值同步）。原因是原阈值低于 SITL 正常跟踪误差（4.0 s/圈峰值约 0.52～0.54 m），会在正常飞行中误触发 ABORT 保持；调高后已用 3.0/3.5/4.0/4.5/5.0 s/圈各 10 圈回归通过，2.6 s/圈仍会触发保护（详见测试记录）。

仿真记录（VM：Ubuntu 20.04 + ROS Noetic + MAVROS 1.20.1 + PX4 v1.13.0-beta1-1259 + Gazebo Classic，iris）：

真机约束为最大加速度 8 m/s²、最大加加速度 32 m/s³。当前默认 4.0 s/圈（S 曲线起步）的参考最大加速度约 3.21 m/s²、最大 jerk 约 12.0 m/s³，实测 IMU 最大加速度约 3.32 m/s²、最大 jerk 约 13.8 m/s³，均有充足余量；3.0 s/圈参考最大加速度约 5.70 m/s²、最大 jerk 约 21.3 m/s³，数值上也在真机限制内，但 3.0 s/圈闭环误差和半径余量都明显小于 4.0 s/圈。

> 之前 0.45 m 的跟踪误差阈值低于 SITL 正常绕圈误差（4.0 s/圈实测峰值约 0.52～0.54 m），会在起步/首圈误触发 `tracking error ... persists` 后进入 ABORT 保持（表现为“报 error 后定住”）。2026-12-18 已将默认阈值调整为 **0.75 m**，并用多个速度做了 10 圈回归；安全保护逻辑本身保留（`pose_timeout`、`min_safe_radius`、`max_ref_extra_laps` 不变）。

| 配置（`laps=10`，默认安全参数） | 结果 |
|---|---|
| 5.0 s/圈 | 完成；最大误差 0.47 m；最小实际半径 1.20 m；无保护 |
| 4.5 s/圈 | 完成；最大误差 0.47 m；最小实际半径 1.19 m；无保护 |
| 4.0 s/圈 | 完成；最大误差 0.54 m；最小实际半径 1.15 m；无保护 |
| 3.5 s/圈 | 完成；最大误差 0.59 m；最小实际半径 1.14 m；无保护 |
| 3.0 s/圈 | 完成；最大误差 0.62 m；最小实际半径 1.11 m；无保护 |
| 2.6 s/圈（仅做压力测试，关闭安全阈值采集数据） | 不建议使用：最大误差 1.01 m；最小实际半径 0.88 m（接近 0.85 m 保护线）；误差超过 0.75 m 持续约 1.56 s，按当前保护参数会触发 ABORT |
| （历史）线性起步，6.0 s/圈、2 圈、默认安全参数 | 完成；单圈 6.80（首圈）/ 6.00 s；`liftoff→touchdown` 17.76 s；CSV 最大误差 0.379 m；最小半径 1.201 m |

## License

MIT
