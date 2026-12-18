# 团队协作说明（uav_circle_mission）

本仓库是一个 ROS 1 catkin 功能包（`uav_circle_mission`），用于 PX4 + MAVROS 绕方柱十圈的 Offboard 任务节点。

## 1. 成员首次接入

```bash
# 1) 把仓库放在 catkin 工作区的 src 下（第一次）
cd ~/catkin_ws/src
git clone https://github.com/MeowCanFly/uav_circle_mission.git

# 2) 编译并 source
cd ~/catkin_ws
catkin_make
source devel/setup.bash
rospack find uav_circle_mission     # 应输出 .../src/uav_circle_mission
```

> 每个新开的终端都要先 `source /opt/ros/noetic/setup.bash` 和 `source ~/catkin_ws/devel/setup.bash`。
> 没有 ROS 环境的成员可以只读代码、改文档，或直接读 README 的仿真章节。

## 2. 日常拉取与提交（不要直接在 main 上改）

```bash
# 开工前先同步主干
git checkout main
git pull --rebase

# 开自己的功能分支
git checkout -b feat/<简短说明>      # 例：feat/pid-fallback、fix/abort-hold

# 改完先编译，再提交
cd ~/catkin_ws && catkin_make
cd ~/catkin_ws/src/uav_circle_mission
git add -A
git commit -m "feat: 一句话说明改了什么"
git push -u origin feat/<简短说明>
```

然后在 GitHub 上点 **Compare & pull request** 向 `main` 提 PR，至少 1 位队友看过再合并。

## 3. 改动前必须知道的约定

- **先仿真，后实机**：任何涉及控制/参数/时序的改动，先在 Gazebo SITL 里用 YAML 中的 `lap_period=6.0`、`laps=2` 跑通，再考虑提速到 `3.0` 或上实机（步骤见 README「方式 C：虚拟机仿真」）。
- **安全逻辑不要随手删**：`min_safe_radius`、`max_track_err`、`pose_timeout`、`max_ref_extra_laps` 是防撞柱/防失联的底线，调参需在 PR 里说明理由。
- **参数默认值保持保守**：`circle_radius` 不要低于 0.80 m（方柱角点距柱心约 0.42 m），`lap_period` 默认 4.0 s（规则要求 < 6 s/圈）。
- **不要提交**：`build/`、`devel/`、`.ros/`、个人日志/CSV/录包（已写进 `.gitignore`，`.bag`/大文件别硬加 `-f`），以及任何账号、令牌、密码。
- **世界与模型文件**：`worlds/circle_pillar.world`（带方柱静态世界）、`worlds/pillar_60cm.sdf`（动态生成用单模型），改动坐标时同步改 README 和启动命令。
- **注释与日志**：新增日志用 `[circle]` 前缀，便于 `grep "\[circle\]"` 回看。

## 4. 推荐的协作分工

| 角色 | 关注文件 | 职责 |
|---|---|---|
| 控制/轨迹 | `src/circle_mission.cpp` | 状态机、轨迹公式、保护逻辑 |
| 仿真/测试 | `launch/`、`scripts/`、`worlds/` | 拉起环境、跑通低速→提速用例、留存 CSV 证据 |
| 实机/参数 | `scripts/set_px4_params.sh`、`config/` | 标定 `dir_deg`、核对 PX4 参数、实机试飞 |
| 文档 | `README.md` | 同步用法、参数表和排障记录 |

改完代码在 PR 描述里附：改了什么、为什么、仿真日志关键几行（`LAP` / `TOTAL` / `err`）或 CSV 结论、是否影响实机安全。
