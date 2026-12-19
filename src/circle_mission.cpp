// circle_mission.cpp
//
// 绕方柱十圈任务节点（ROS 1 + MAVROS + PX4 Offboard，UAV-330 等小型多旋翼）
//
// 原理（对应讲义第 5.2 节"连续参考"）：
//   圆周轨迹有解析的位置 p(t)、速度 v(t)、向心加速度 a(t)。
//   每个控制周期把三者装进同一条 PositionTarget 发到 /mavros/setpoint_raw/local，
//   PX4 用位置+速度+加速度前馈跟踪，匀速平稳绕圈，不靠上位机 PID 硬追。
//
// 流程（照抄参考 square.cpp：按 1 后才解锁，地面等待时电机上锁不转）：
//   INIT -> STREAM(连续发设定值>prestream_s，上锁静止)
//        -> WAIT_CONFIRM(wait_confirm=true 时在地面保持【上锁】，等待任务窗格输入 1；其他输入取消)
//        -> ARM(按 1 后才解锁+切 OFFBOARD；wait_confirm=false 则预流结束直接到此)
//        -> TAKEOFF(斜飞到圆周起点0.8m)
//        -> CIRCLE(解析参考绕圈+径向纠偏，按反馈累计实际整圈数，满 laps 圈)
//        -> LAND(precision_land 式按住 XY 受控缓降，触地显式上锁；precision_land=false 退回 AUTO.LAND)
//        -> DONE(统计离地->触地总时间)
//   WAIT_CONFIRM 取消时进入 CANCEL：尚未解锁则直接结束；已解锁则切 AUTO.LAND 并请求上锁后再退出。
//
// 计时口径：离地(z>0.05)开始，触地(disarmed 或 z<0.05)结束。
// 安全保护：定位超时 / 跟踪误差持续超限 / 实际半径过小(贴柱) / 参考进度远超实际
//           -> ABORT：原地位置保持，等待飞手遥控接管（abort_land:=true 则直接降落）。

#include <ros/ros.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandBool.h>
#include <geometry_msgs/PoseStamped.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <string>
#include <vector>

#include <poll.h>
#include <termios.h>
#include <unistd.h>

using Target = mavros_msgs::PositionTarget;

namespace {

const uint16_t kMaskPosOnly = 3576;       // 仅 XYZ 位置（忽略速度/加速度/偏航）
const uint16_t kMaskPosVelAccXY = 3360;   // XYZ 位置 + XY 速度 + XY 加速度
const uint16_t kMaskPosVelXY = 2016;      // XYZ 位置 + XY 速度（忽略 vz/加速度/偏航/偏航率）

ros::Publisher g_pub;
geometry_msgs::Point g_pos;
ros::Time g_pose_rx;
bool g_pose_valid = false;
mavros_msgs::State g_fcu;

double wrapPi(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a <= -M_PI) a += 2.0 * M_PI;
  return a;
}

}  // namespace

static void poseCb(const geometry_msgs::PoseStamped::ConstPtr& msg) {
  g_pos = msg->pose.position;
  g_pose_rx = ros::Time::now();
  g_pose_valid = true;
}

static void stateCb(const mavros_msgs::State::ConstPtr& msg) { g_fcu = *msg; }

int main(int argc, char** argv) {
  ros::init(argc, argv, "circle_mission");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  // ---------------- 参数 ----------------
  double R = 1.30;              // 绕飞圆半径（柱心到飞机中心的水平距离），留出机身/桨叶与内切余量
  double H = 0.80;              // 绕飞高度
  double T = 4.0;               // 每圈参考时长（秒），要求 < 6 s，默认 4.0（可在 YAML 中用 rosparam 调整）
  double start_ramp_s = 1.2;    // 绕圈起步平滑时间（s）：角速度从 0 平滑升到 ω，消除起步阶跃
  int laps = 10;                // 圈数
  double dir_deg = 0.0;         // 起飞点相对柱心的方位角（度），用 calibrate_yaw.py 标定
  double takeoff_dist = 1.2;    // 起飞点距柱心水平距离
  bool clockwise = false;       // false=逆时针，true=顺时针
  double rate_hz = 50.0;        // 控制频率
  double prestream_s = 2.0;     // 进入 Offboard 前连续发送设定值的时长（需 >1 s）
  bool auto_arm_offboard = true;
  bool wait_confirm = false;    // 是否在地面【上锁】等待操作者输入 1 后才解锁+OFFBOARD+起飞
  double pose_timeout = 0.5;    // 定位反馈超时
  double max_track_err = 0.75;  // 跟踪误差阈值（m）
  double max_err_persist = 1.0; // 误差持续超限时间（s）
  double max_ref_extra_laps = 0.75;  // 参考进度领先实际超过该圈数 -> 保护
  double min_safe_radius = 0.85;     // 实际半径小于该值（太贴柱）-> 保护（需大于角点+机体半宽）
  bool abort_land = false;      // 保护动作：false=原地保持等飞手，true=切降落
  std::string land_mode = "AUTO.LAND";
  // 照抄参考 template.h 的 precision_land：按住当前 XY、命令 z 略低于地面受控缓降，
  // 触地后显式上锁（比参考原版"5 秒即退出、不上锁"更稳更安全）。false 则退回 AUTO.LAND。
  bool precision_land = true;
  double land_target_z = -0.15; // 缓降目标高度（略低于地面，PX4 按 MPC_Z_VEL_MAX_DN 下降）
  double land_hover_s = 2.0;    // 进入降落后先在原地悬停稳定这么久（s），再竖直缓降
  // 照抄参考 template.h circle_advanced 的径向纠偏（叠加在解析参考的速度前馈上）：
  double circle_rad_k = 1.2;      // 径向纠偏增益 param_rad_k
  double circle_vrad_max = 0.55;  // 径向纠偏速度限幅 param_vrad_max
  std::string csv_path;         // 非空则记录 CSV

  pnh.param("circle_radius", R, R);
  pnh.param("circle_height", H, H);
  pnh.param("lap_period", T, T);
  pnh.param("start_ramp_s", start_ramp_s, start_ramp_s);
  pnh.param("laps", laps, laps);
  pnh.param("dir_deg", dir_deg, dir_deg);
  pnh.param("takeoff_dist", takeoff_dist, takeoff_dist);
  pnh.param("clockwise", clockwise, clockwise);
  pnh.param("control_rate", rate_hz, rate_hz);
  pnh.param("prestream_s", prestream_s, prestream_s);
  pnh.param("auto_arm_offboard", auto_arm_offboard, auto_arm_offboard);
  pnh.param("wait_confirm", wait_confirm, wait_confirm);
  pnh.param("pose_timeout", pose_timeout, pose_timeout);
  pnh.param("max_track_err", max_track_err, max_track_err);
  pnh.param("max_err_persist", max_err_persist, max_err_persist);
  pnh.param("max_ref_extra_laps", max_ref_extra_laps, max_ref_extra_laps);
  pnh.param("min_safe_radius", min_safe_radius, min_safe_radius);
  pnh.param("abort_land", abort_land, abort_land);
  pnh.param("land_mode", land_mode, land_mode);
  pnh.param("precision_land", precision_land, precision_land);
  pnh.param("land_target_z", land_target_z, land_target_z);
  pnh.param("land_hover_s", land_hover_s, land_hover_s);
  pnh.param("circle_rad_k", circle_rad_k, circle_rad_k);
  pnh.param("circle_vrad_max", circle_vrad_max, circle_vrad_max);
  pnh.param("csv_path", csv_path, csv_path);

  if (T <= 0.0) {
    ROS_FATAL("[circle] lap_period must be > 0");
    return 1;
  }
  if (start_ramp_s < 0.0) start_ramp_s = 0.0;
  if (R < 1.0) {
    ROS_WARN("[circle] circle_radius=%.2f m 偏小：柱角距柱心 0.424 m + 机体碰撞半宽，R<1.0 m 很可能擦柱，建议 >= 1.10 m", R);
  }

  auto sub_pose = nh.subscribe("/mavros/local_position/pose", 10, poseCb);
  auto sub_state = nh.subscribe("/mavros/state", 10, stateCb);
  g_pub = nh.advertise<Target>("/mavros/setpoint_raw/local", 10);
  auto mode_srv = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
  auto arm_srv = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");

  const double dir = dir_deg * M_PI / 180.0;
  const double omega = 2.0 * M_PI / T;        // rad/s
  const double sgn = clockwise ? -1.0 : 1.0;  // 逆时针 +1，顺时针 -1

  // 下发一条 PositionTarget。坐标为 ENU（MAVROS 侧），coordinate_frame 填 FRAME_LOCAL_NED，
  // MAVROS 会自动换算成 PX4 的 NED。acceleration_or_force 填运动加速度（m/s^2，不含重力）。
  auto publish = [&](double px, double py, double pz,
                     double vx, double vy, double ax, double ay,
                     uint16_t mask) {
    Target cmd;
    cmd.header.stamp = ros::Time::now();
    cmd.coordinate_frame = Target::FRAME_LOCAL_NED;
    cmd.type_mask = mask;
    cmd.position.x = px; cmd.position.y = py; cmd.position.z = pz;
    cmd.velocity.x = vx; cmd.velocity.y = vy; cmd.velocity.z = 0.0;
    cmd.acceleration_or_force.x = ax;
    cmd.acceleration_or_force.y = ay;
    cmd.acceleration_or_force.z = 0.0;
    g_pub.publish(cmd);
  };

  enum Phase { INIT, STREAM, WAIT_CONFIRM, ARM, CANCEL, TAKEOFF, CIRCLE, LAND, ABORT, DONE };
  Phase phase = INIT;

  double hx = 0, hy = 0;        // 起飞点（home）
  double cx = 0, cy = 0;        // 柱心（由起飞点按 dir_deg、takeoff_dist 反推）
  double x0 = 0, y0 = 0;        // 圆周起点（最靠近起飞点的圆周点）
  double abx = 0, aby = 0, abz = 0;  // 保护时保持的位置
  double land_x = 0, land_y = 0;     // precision_land 缓降时按住的 XY 锚点
  bool land_anchor_set = false;
  bool land_hover_done = false;      // 降落阶段 1（悬停）是否已完成
  double land_hover_z = 0.0;         // 悬停阶段保持的高度
  bool land_disarm_req = false;

  ros::Time t_stream_start, t0, t_liftoff, t_touchdown, t_land_start;
  int last_req_sec = -1, last_land_req_sec = -1;
  double prev_ang = 0.0, accum_ang = 0.0;
  double takeoff_dwell = 0.0;
  double err_persist = 0.0;
  double prev_lap_elapsed = 0.0;
  int last_lap_print = 0;
  double last_time_print = -1.0;  // 任务计时（liftoff -> touchdown）在窗格中的秒级显示
  std::ofstream csv;
  bool csv_open = false;
  double last_csv_t = -1.0;
  std::vector<double> lap_times;  // 每圈实测用时（相邻完成整圈时刻之差）

  // OFFBOARD 后的起飞确认：非阻塞读取任务窗格 stdin，输入 1+Enter 才起飞。
  std::string confirm_buf;
  int confirm_choice = 0;  // 0=等待，1=确认起飞，-1=取消
  auto pollConfirm = [&]() {
    if (confirm_choice != 0) return;
    struct pollfd pfd;
    pfd.fd = STDIN_FILENO;
    pfd.events = POLLIN;
    pfd.revents = 0;
    if (::poll(&pfd, 1, 0) <= 0) return;
    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      confirm_choice = -1;
      return;
    }
    if (!(pfd.revents & POLLIN)) return;
    char buf[128];
    const ssize_t n = ::read(STDIN_FILENO, buf, sizeof(buf));
    if (n <= 0) { confirm_choice = -1; return; }
    confirm_buf.append(buf, static_cast<size_t>(n));
    std::size_t pos;
    while ((pos = confirm_buf.find_first_of("\r\n")) != std::string::npos) {
      std::string line = confirm_buf.substr(0, pos);
      confirm_buf.erase(0, pos + 1);
      const std::size_t a = line.find_first_not_of(" \t");
      if (a == std::string::npos) continue;  // 忽略空行
      const std::size_t b = line.find_last_not_of(" \t");
      line = line.substr(a, b - a + 1);
      confirm_choice = (line == "1") ? 1 : -1;
      return;
    }
  };

  auto goAbort = [&]() {
    // 保护触发时先把已采集的数据落盘，否则缓冲区里的 CSV 记录会丢失
    if (csv_open) { csv.flush(); csv.close(); csv_open = false; }
    abx = g_pos.x;
    aby = g_pos.y;
    abz = std::max(0.05, (double)g_pos.z);
    phase = ABORT;
  };

  auto printMissionSummary = [&]() {
    ROS_INFO("[circle] ==================== MISSION SUMMARY ====================");
    double lap_sum = 0.0;
    for (std::size_t i = 0; i < lap_times.size(); ++i) {
      lap_sum += lap_times[i];
      ROS_INFO("[circle] LAP %zu: %.2f s   (cumulative %.2f s)",
               i + 1, lap_times[i], lap_sum);
    }
    if (lap_times.empty()) {
      ROS_INFO("[circle] LAP times: (none completed)");
    } else {
      ROS_INFO("[circle] %zu laps recorded; sum of lap times = %.2f s",
               lap_times.size(), lap_sum);
      ROS_INFO("[circle] AVERAGE lap time = %.2f s  (%zu laps)",
               lap_sum / static_cast<double>(lap_times.size()), lap_times.size());
      if (lap_times.size() > 1) {
        ROS_INFO("[circle] AVERAGE lap time excluding first ramp lap = %.2f s  (%zu laps)",
                 (lap_sum - lap_times[0]) / static_cast<double>(lap_times.size() - 1),
                 lap_times.size() - 1);
      }
    }
    if (!t_liftoff.isZero() && !t_touchdown.isZero()) {
      ROS_INFO("[circle] touchdown. TOTAL mission time (liftoff->touchdown, includes flight + landing) = %.2f s",
               (t_touchdown - t_liftoff).toSec());
    }
    ROS_INFO("[circle] ========================================================");
  };

  ros::Rate rate(rate_hz);
  ros::Time last_loop = ros::Time::now();

  while (ros::ok()) {
    ros::spinOnce();
    const ros::Time now = ros::Time::now();
    const double dt = std::max(0.0, (now - last_loop).toSec());
    last_loop = now;
    const bool pose_ok = g_pose_valid && ((now - g_pose_rx).toSec() <= pose_timeout);

    switch (phase) {
      case INIT: {
        if (!g_fcu.connected || !pose_ok) {
          // 定位未就绪前不发布设定值：g_pos 默认是 (0,0,0)，若节点重连到仍处于
          // Offboard 的飞机，会把飞机往原点拉。这里只等待，不发送。
          ROS_INFO_THROTTLE(1.0, "[circle] waiting: fcu_connected=%d pose_ok=%d",
                            (int)g_fcu.connected, (int)pose_ok);
          break;
        }
        // 记录起飞点，并由起飞点反推柱心：起飞点在柱心的 dir 方向、距离 takeoff_dist
        hx = g_pos.x;
        hy = g_pos.y;
        cx = hx - takeoff_dist * std::cos(dir);
        cy = hy - takeoff_dist * std::sin(dir);
        x0 = cx + R * std::cos(dir);
        y0 = cy + R * std::sin(dir);
        ROS_INFO("[circle] home=(%.2f, %.2f) pillar_center=(%.2f, %.2f) circle_start=(%.2f, %.2f)",
                 hx, hy, cx, cy, x0, y0);
        ROS_INFO("[circle] R=%.2f m  H=%.2f m  T=%.2f s/lap (%s)  laps=%d  v=%.2f m/s  a_n=%.2f m/s^2  ramp=%.2f s",
                 R, H, T, clockwise ? "CW" : "CCW", laps, omega * R, omega * omega * R, start_ramp_s);
        t_stream_start = now;
        phase = STREAM;
        break;
      }

      case STREAM: {
        // 持续发送地面悬停设定值；满足 Offboard 进入前 >2 Hz、>1 s 的要求。
        // 照抄参考 square.cpp：此阶段【不解锁】，电机保持上锁静止，等操作者确认后才解锁。
        publish(hx, hy, g_pos.z, 0, 0, 0, 0, kMaskPosOnly);
        if ((now - t_stream_start).toSec() >= prestream_s) {
          if (wait_confirm) {
            // 丢弃提示前误触/预输入的内容，必须看到提示后再输入 1，避免意外解锁起飞。
            ::tcflush(STDIN_FILENO, TCIFLUSH);
            ROS_INFO("[circle] >>> ready; holding on ground, DISARMED (motors off). <<<");
            ROS_INFO("[circle] >>> Type 1 to take off (arms + OFFBOARD only after you press 1) <<<");
            confirm_choice = 0;
            confirm_buf.clear();
            phase = WAIT_CONFIRM;
          } else {
            phase = ARM;
          }
        }
        break;
      }

      case WAIT_CONFIRM: {
        if (!pose_ok) {
          ROS_ERROR("[circle] pose timeout while waiting for takeoff confirmation");
          goAbort();
          break;
        }
        // 仍在上锁状态保持地面位置，持续发设定值（Offboard 就绪），电机不转。
        publish(hx, hy, g_pos.z, 0, 0, 0, 0, kMaskPosOnly);
        pollConfirm();
        if (confirm_choice > 0) {
          ROS_INFO("[circle] takeoff confirmed by operator (1); requesting arm + OFFBOARD");
          last_req_sec = -1;
          phase = ARM;
        } else if (confirm_choice < 0) {
          ROS_WARN("[circle] takeoff cancelled before arming; vehicle stays disarmed");
          last_req_sec = -1;
          phase = CANCEL;
        }
        break;
      }

      case ARM: {
        // 操作者按 1 后（或 wait_confirm=false 预流结束后）才解锁 + 切 OFFBOARD。
        if (!pose_ok) {
          ROS_ERROR("[circle] pose timeout during arm");
          goAbort();
          break;
        }
        publish(hx, hy, g_pos.z, 0, 0, 0, 0, kMaskPosOnly);
        if (auto_arm_offboard) {
          const int sec = (int)now.toSec();
          if (sec != last_req_sec) {
            last_req_sec = sec;
            if (!g_fcu.armed) {
              mavros_msgs::CommandBool arm;
              arm.request.value = true;
              if (arm_srv.call(arm)) ROS_INFO("[circle] arming requested");
            }
            mavros_msgs::SetMode md;
            md.request.custom_mode = "OFFBOARD";
            if (mode_srv.call(md) && md.response.mode_sent)
              ROS_INFO("[circle] OFFBOARD requested");
          }
        }
        if (g_fcu.mode == "OFFBOARD" && g_fcu.armed) {
          ROS_INFO("[circle] OFFBOARD + armed, targeting takeoff point (%.2f, %.2f, %.2f)", x0, y0, H);
          takeoff_dwell = 0.0;
          phase = TAKEOFF;
        }
        break;
      }

      case CANCEL: {
        // 取消起飞时绝不直接退出：保持地面位置，切换 AUTO.LAND 并请求上锁，
        // 直到飞控确认 disarmed 才结束，避免节点退出后剩飞机仍解锁。
        if (!g_fcu.armed) {
          ROS_INFO("[circle] takeoff cancelled; vehicle disarmed");
          phase = DONE;
          break;
        }
        if (pose_ok) {
          publish(hx, hy, std::max(0.0, (double)g_pos.z), 0, 0, 0, 0, kMaskPosOnly);
        }
        const int sec = (int)now.toSec();
        if (sec != last_req_sec) {
          last_req_sec = sec;
          mavros_msgs::SetMode md;
          md.request.custom_mode = land_mode;
          mode_srv.call(md);
          mavros_msgs::CommandBool disarm;
          disarm.request.value = false;
          arm_srv.call(disarm);
        }
        ROS_WARN_THROTTLE(1.0,
            "[circle] takeoff cancelled; waiting for %s/disarm ...", land_mode.c_str());
        break;
      }

      case TAKEOFF: {
        if (!g_fcu.armed) { ROS_ERROR("[circle] disarmed during takeoff"); goAbort(); break; }
        if (!pose_ok)    { ROS_ERROR("[circle] pose timeout during takeoff"); goAbort(); break; }

        // 纯位置目标：PX4 同时爬升 + 平移（斜线）；路径距柱心始终 >= R，安全
        publish(x0, y0, H, 0, 0, 0, 0, kMaskPosOnly);

        if (t_liftoff.isZero() && g_pos.z > 0.05) {
          t_liftoff = now;
          ROS_INFO("[circle] liftoff detected (timer start)");
        }
        const double flat_err = std::hypot(g_pos.x - x0, g_pos.y - y0);
        const double z_err = std::fabs(g_pos.z - H);
        if (flat_err < 0.10 && z_err < 0.08) {
          takeoff_dwell += dt;
          if (takeoff_dwell >= 0.15) {
            t0 = now;
            prev_ang = std::atan2(g_pos.y - cy, g_pos.x - cx);
            accum_ang = 0.0;
            takeoff_dwell = 0.0;
            err_persist = 0.0;
            prev_lap_elapsed = 0.0;
            last_lap_print = 0;
            if (!csv_path.empty()) {
              csv.open(csv_path.c_str());
              csv_open = csv.is_open();
              if (csv_open) {
                csv << "t_s,ref_x,ref_y,ref_z,act_x,act_y,act_z,err_m,laps\n";
                csv.flush();
              }
            }
            ROS_INFO("[circle] circle start, timer t0 recorded");
            phase = CIRCLE;
          }
        } else {
          takeoff_dwell = 0.0;
        }
        break;
      }

      case CIRCLE: {
        if (!g_fcu.armed) { ROS_ERROR("[circle] disarmed during circle"); goAbort(); break; }
        if (!pose_ok)    { ROS_ERROR("[circle] pose timeout during circle"); goAbort(); break; }

        // 绕圈参考：解析连续参考（位置+速度+向心加速度前馈，平滑稳定）
        // + 照抄参考 template.h circle_advanced 的径向速度闭环纠偏（治半径漂移、提高绕柱精度）。
        // 起步平滑（半余弦 ramp）：角速度 dphi 在 start_ramp_s 内从 0 平滑升到 omega，
        // 角加速度从 0 起并回到 0，参考加加速度有界，避免起步阶跃导致落后/内切。
        const double tc = std::max(0.0, (now - t0).toSec());
        double phi = 0.0, dphi = 0.0, ddphi = 0.0;
        if (start_ramp_s > 1e-6 && tc < start_ramp_s) {
          const double tau = start_ramp_s;
          const double x = M_PI * tc / tau;
          phi = omega * (0.5 * tc - tau / (2.0 * M_PI) * std::sin(x));
          dphi = omega * 0.5 * (1.0 - std::cos(x));
          ddphi = omega * 0.5 * (M_PI / tau) * std::sin(x);
        } else {
          phi = omega * (tc - (start_ramp_s > 1e-6 ? 0.5 * start_ramp_s : 0.0));
          dphi = omega;
          ddphi = 0.0;
        }
        const double a = dir + sgn * phi;
        const double c = std::cos(a), s = std::sin(a);
        const double px_ref = cx + R * c;
        const double py_ref = cy + R * s;
        double vx = -R * sgn * dphi * s;
        double vy =  R * sgn * dphi * c;
        // 向心加速度 + 起步段切向加速度
        const double ax = -R * dphi * dphi * c - R * sgn * ddphi * s;
        const double ay = -R * dphi * dphi * s + R * sgn * ddphi * c;

        // 照抄 circle_advanced 径向纠偏：v_rad = k*(R - r_real)，限幅后沿径向叠加到速度前馈。
        // 实际半径偏大则向内修、偏小则向外修，闭合半径误差（解析参考本身无半径反馈）。
        const double ang = std::atan2(g_pos.y - cy, g_pos.x - cx);
        const double radial = std::hypot(g_pos.x - cx, g_pos.y - cy);
        double v_rad = circle_rad_k * (R - radial);
        if (v_rad >  circle_vrad_max) v_rad =  circle_vrad_max;
        if (v_rad < -circle_vrad_max) v_rad = -circle_vrad_max;
        vx += v_rad * std::cos(ang);
        vy += v_rad * std::sin(ang);

        publish(px_ref, py_ref, H, vx, vy, ax, ay, kMaskPosVelAccXY);

        // 实测角度累计（按反馈，绕柱心；wrap 归一化每步差值）
        accum_ang += wrapPi(ang - prev_ang);
        prev_ang = ang;
        const double actual_laps = (sgn * accum_ang) / (2.0 * M_PI);
        const double ref_laps = phi / (2.0 * M_PI);

        const double err = std::hypot(std::hypot(g_pos.x - px_ref, g_pos.y - py_ref),
                                      g_pos.z - H);

        // 安全：太贴柱
        if (radial < min_safe_radius) {
          ROS_ERROR("[circle] radial %.2f m < safe %.2f m (too close to pillar)",
                    radial, min_safe_radius);
          goAbort();
          break;
        }
        // 安全：跟踪误差持续超限
        if (err > max_track_err) {
          err_persist += dt;
          if (err_persist >= max_err_persist) {
            ROS_ERROR("[circle] tracking error %.2f m persists %.2fs", err, err_persist);
            goAbort();
            break;
          }
        } else {
          err_persist = 0.0;
        }

        // 实际完成一整圈时打印该圈用时
        const int lap_int = (int)std::floor(actual_laps);
        if (lap_int > last_lap_print) {
          last_lap_print = lap_int;
          const double elapsed = (now - t0).toSec();
          const double lap_time = elapsed - prev_lap_elapsed;
          lap_times.push_back(lap_time);
          ROS_INFO("[circle] LAP %d done  lap_time=%.2f s  elapsed=%.2f s  err=%.2f m",
                   lap_int, lap_time, elapsed, err);
          prev_lap_elapsed = elapsed;
        }

        // CSV（20 Hz）
        if (csv_open) {
          const double ct = (now - t0).toSec();
          if (ct - last_csv_t >= 0.05) {
            last_csv_t = ct;
            csv << ct << "," << px_ref << "," << py_ref << "," << H << ","
                << g_pos.x << "," << g_pos.y << "," << g_pos.z << ","
                << err << "," << actual_laps << "\n";
          }
        }

        if (actual_laps >= (double)laps) {
          if (csv_open) { csv.flush(); csv.close(); csv_open = false; }
          ROS_INFO("[circle] %d full laps completed -> %s", laps, land_mode.c_str());
          last_land_req_sec = -1;
          t_land_start = now;
          land_hover_done = false;
          land_anchor_set = false;
          land_hover_z = g_pos.z;
          phase = LAND;
        } else if (ref_laps > (double)laps + max_ref_extra_laps) {
          ROS_ERROR("[circle] reference %.2f laps but actual only %.2f -> abort",
                    ref_laps, actual_laps);
          if (csv_open) { csv.flush(); csv.close(); csv_open = false; }
          goAbort();
        }
        break;
      }

      case LAND: {
        if (!pose_ok) { ROS_ERROR("[circle] pose timeout during landing"); goAbort(); break; }
        // 触地（z<0.05）或已上锁：记录触地时刻，显式请求上锁，确认 disarmed 后结束。
        if (g_pos.z < 0.05 || !g_fcu.armed) {
          if (t_touchdown.isZero()) {
            t_touchdown = now;
            if (t_liftoff.isZero()) t_liftoff = t_touchdown;
            ROS_INFO("[circle] touchdown detected (z=%.2f m).", g_pos.z);
          }
          if (!g_fcu.armed) {
            printMissionSummary();
            phase = DONE;
            break;
          }
          const double hx_land = land_anchor_set ? land_x : g_pos.x;
          const double hy_land = land_anchor_set ? land_y : g_pos.y;
          publish(hx_land, hy_land, land_target_z, 0, 0, 0, 0, kMaskPosOnly);
          const int sec = (int)now.toSec();
          if (sec != last_land_req_sec) {
            last_land_req_sec = sec;
            mavros_msgs::CommandBool dis;
            dis.request.value = false;
            arm_srv.call(dis);
            // 触地 3 s 仍未上锁：切 AUTO.LAND 兜底，让 PX4 完成降落并自动上锁。
            if ((now - t_touchdown).toSec() > 3.0) {
              mavros_msgs::SetMode md;
              md.request.custom_mode = land_mode;
              mode_srv.call(md);
            }
          }
          break;
        }
        if (precision_land) {
          // 先悬停稳定（保持当前 XY + 高度 land_hover_s 秒），再竖直缓降至 land_target_z。
          // 全程 OFFBOARD：悬停阶段 XY/Z 都不动，下降阶段 XY 锚定、只降 Z（按 MPC_Z_VEL_MAX_DN）。
          if (!land_anchor_set) {
            land_x = g_pos.x;
            land_y = g_pos.y;
            land_anchor_set = true;
            ROS_INFO("[circle] landing: hover at (%.2f, %.2f, %.2f) for %.1f s, then descend vertically.",
                     land_x, land_y, land_hover_z, land_hover_s);
          }
          // 若意外掉出 OFFBOARD，退回 AUTO.LAND 兜底，保证仍会降落。
          if (g_fcu.mode != "OFFBOARD") {
            const int sec = (int)now.toSec();
            if (sec != last_land_req_sec) {
              last_land_req_sec = sec;
              mavros_msgs::SetMode md;
              md.request.custom_mode = land_mode;
              mode_srv.call(md);
            }
          }
          if (!land_hover_done) {
            if ((now - t_land_start).toSec() < land_hover_s) {
              publish(land_x, land_y, land_hover_z, 0, 0, 0, 0, kMaskPosOnly);
            } else {
              land_hover_done = true;
              ROS_INFO("[circle] precision landing: hover done; descend vertically to %.2f m.", land_target_z);
              publish(land_x, land_y, land_target_z, 0, 0, 0, 0, kMaskPosOnly);
            }
          } else {
            publish(land_x, land_y, land_target_z, 0, 0, 0, 0, kMaskPosOnly);
          }
        } else {
          const int sec = (int)now.toSec();
          if (sec != last_land_req_sec) {
            last_land_req_sec = sec;
            mavros_msgs::SetMode md;
            md.request.custom_mode = land_mode;
            mode_srv.call(md);
          }
          // 尚未进入降落模式时继续发保持设定值，避免掉出 Offboard
          if (!(g_fcu.mode == land_mode || g_fcu.mode == "AUTO.LAND" || g_fcu.mode == "AUTO.RTL")) {
            publish(g_pos.x, g_pos.y, g_pos.z, 0, 0, 0, 0, kMaskPosOnly);
          }
        }
        break;
      }

      case ABORT: {
        if (abort_land) {
          const int sec = (int)now.toSec();
          if (sec != last_land_req_sec) {
            last_land_req_sec = sec;
            mavros_msgs::SetMode md;
            md.request.custom_mode = land_mode;
            mode_srv.call(md);
          }
          if (!g_fcu.armed || g_pos.z < 0.05) {
            t_touchdown = now;
            if (t_liftoff.isZero()) t_liftoff = t_touchdown;
            ROS_INFO("[circle] landed after abort.");
            printMissionSummary();
            phase = DONE;
          }
        } else {
          publish(abx, aby, abz, 0, 0, 0, 0, kMaskPosOnly);
          ROS_ERROR_THROTTLE(1.0,
              "[circle] ABORT: holding at (%.2f,%.2f,%.2f). Take over with RC!",
              abx, aby, abz);
          if (!g_fcu.armed) phase = DONE;
        }
        break;
      }

      case DONE: {
        if (csv_open) { csv.flush(); csv.close(); csv_open = false; }
        return 0;
      }
    }
    // 在任务窗格中额外显示任务计时：从检测到起飞（liftoff）开始，到降落（touchdown）结束。
    // 1 Hz 打印；触地后 phase 变为 DONE，此处不再累计/输出，最终总时长由 touchdown 日志给出。
    if (!t_liftoff.isZero() && phase != DONE) {
      const double mission_t = (now - t_liftoff).toSec();
      if (last_time_print < 0.0 || mission_t - last_time_print >= 1.0) {
        last_time_print = mission_t;
        ROS_INFO("[circle] mission time = %.2f s", mission_t);
      }
    }
    rate.sleep();
  }
  return 0;
}
