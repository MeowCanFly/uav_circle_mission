// circle_mission.cpp
//
// 绕方柱十圈任务节点（ROS 1 + MAVROS + PX4 Offboard，UAV-330 等小型多旋翼）
//
// 原理（对应讲义第 5.2 节"连续参考"）：
//   圆周轨迹有解析的位置 p(t)、速度 v(t)、向心加速度 a(t)。
//   每个控制周期把三者装进同一条 PositionTarget 发到 /mavros/setpoint_raw/local，
//   PX4 用位置+速度+加速度前馈跟踪，首尾平滑变速，不靠上位机 PID 硬追。
//
// 流程：
//   INIT -> STREAM(连续发设定值>prestream_s) -> 解锁+OFFBOARD -> TAKEOFF(斜飞到圆周起点0.8m)
//        -> CIRCLE(按参考角速度绕圈，按反馈累计实际整圈数，满 laps 圈) -> LAND(AUTO.LAND)
//        -> DONE(统计离地->触地总时间)
//
// 计时口径：按相对高度 5 cm 估计离地，飞控确认落地或上锁时结束，现场计时为准。
// 安全保护：定位超时 / 跟踪误差持续超限 / 实际半径过小(贴柱) / 参考进度远超实际
//           -> ABORT：原地位置保持，等待飞手遥控接管（abort_land:=true 则直接降落）。

#include "orbit.hpp"
#include <ros/ros.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/ExtendedState.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandBool.h>
#include <geometry_msgs/PoseStamped.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <string>

using Target = mavros_msgs::PositionTarget;

namespace {

const uint16_t kMaskPosOnly = 3576;       // 仅 XYZ 位置（忽略速度/加速度/偏航）
const uint16_t kMaskPosVelAccXY = 3360;   // XYZ 位置 + XY 速度 + XY 加速度

ros::Publisher g_pub;
geometry_msgs::Point g_pos;
ros::Time g_pose_rx;
bool g_pose_valid = false;
mavros_msgs::State g_fcu;
ros::Time g_state_rx;
bool g_offboard_seen = false;
bool g_offboard_lost = false;
using Extended = mavros_msgs::ExtendedState;
bool g_airborne_seen = false;
bool g_landed = false;

void landedCb(const Extended::ConstPtr& msg) {
  if (msg->landed_state == Extended::LANDED_STATE_IN_AIR) g_airborne_seen = true;
  g_landed = g_airborne_seen && msg->landed_state == Extended::LANDED_STATE_ON_GROUND;
}

}  // namespace

static void poseCb(const geometry_msgs::PoseStamped::ConstPtr& msg) {
  const auto& p = msg->pose.position;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
    g_pose_valid = false;
    return;
  }
  g_pos = p;
  g_pose_rx = ros::Time::now();
  g_pose_valid = true;
}

static void stateCb(const mavros_msgs::State::ConstPtr& msg) {
  g_fcu = *msg;
  g_state_rx = ros::Time::now();
  if (msg->mode == "OFFBOARD") g_offboard_seen = true;
  else if (g_offboard_seen) g_offboard_lost = true;
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "circle_mission");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  // ---------------- 参数 ----------------
  double R = 1.30;              // 绕飞圆半径（柱心到飞机中心的水平距离），留出机身/桨叶与内切余量
  double H = 0.80;              // 绕飞高度
  double T = 4.0;               // 匀速段每圈参考时长（秒）
  int laps = 10;                // 圈数
  double dir_deg = 0.0;         // 起飞点相对柱心的方位角（度），用 calibrate_yaw.py 标定
  double takeoff_dist = 1.2;    // 起飞点距柱心水平距离
  bool clockwise = false;       // false=逆时针，true=顺时针
  double rate_hz = 50.0;        // 控制频率
  double prestream_s = 2.0;     // 进入 Offboard 前连续发送设定值的时长（需 >1 s）
  bool auto_arm_offboard = true;
  double pose_timeout = 0.5;    // 定位反馈超时
  double max_track_err = 0.45;  // 跟踪误差阈值（m）
  double max_err_persist = 1.0; // 误差持续超限时间（s）
  double max_ref_extra_laps = 0.75;  // 参考进度领先实际超过该圈数 -> 保护
  double min_safe_radius = 0.85;     // 实际半径小于该值（太贴柱）-> 保护（需大于角点+机体半宽）
  bool abort_land = false;      // 保护动作：false=原地保持等飞手，true=切降落
  std::string land_mode = "AUTO.LAND";
  std::string csv_path;         // 非空则记录 CSV

  pnh.param("circle_radius", R, R);
  pnh.param("circle_height", H, H);
  pnh.param("lap_period", T, T);
  pnh.param("laps", laps, laps);
  pnh.param("dir_deg", dir_deg, dir_deg);
  pnh.param("takeoff_dist", takeoff_dist, takeoff_dist);
  pnh.param("clockwise", clockwise, clockwise);
  pnh.param("control_rate", rate_hz, rate_hz);
  pnh.param("prestream_s", prestream_s, prestream_s);
  pnh.param("auto_arm_offboard", auto_arm_offboard, auto_arm_offboard);
  pnh.param("pose_timeout", pose_timeout, pose_timeout);
  pnh.param("max_track_err", max_track_err, max_track_err);
  pnh.param("max_err_persist", max_err_persist, max_err_persist);
  pnh.param("max_ref_extra_laps", max_ref_extra_laps, max_ref_extra_laps);
  pnh.param("min_safe_radius", min_safe_radius, min_safe_radius);
  pnh.param("abort_land", abort_land, abort_land);
  pnh.param("land_mode", land_mode, land_mode);
  pnh.param("csv_path", csv_path, csv_path);

  for (double value : {R, H, T, dir_deg, takeoff_dist, rate_hz, prestream_s,
                       pose_timeout, max_track_err, max_err_persist,
                       max_ref_extra_laps, min_safe_radius}) {
    if (!std::isfinite(value)) {
      ROS_FATAL("[circle] non-finite parameter");
      return 1;
    }
  }
  if (T <= 0 || laps < 1 || H <= 0.13 || rate_hz <= 2 || prestream_s <= 1 ||
      pose_timeout <= 0 || max_track_err <= 0 || max_err_persist <= 0 ||
      max_ref_extra_laps <= 0 || min_safe_radius <= std::hypot(0.3, 0.3) ||
      R <= min_safe_radius || takeoff_dist <= min_safe_radius || land_mode.empty() || land_mode == "OFFBOARD") {
    ROS_FATAL("[circle] invalid mission parameters, check geometry, timing and safety limits");
    return 1;
  }
  if (R < 1.0) {
    ROS_WARN("[circle] circle_radius=%.2f m 偏小：柱角距柱心 0.424 m + 机体碰撞半宽，R<1.0 m 很可能擦柱，建议 >= 1.10 m", R);
  }

  auto sub_pose = nh.subscribe("/mavros/local_position/pose", 10, poseCb);
  auto sub_landed = nh.subscribe("/mavros/extended_state", 1, landedCb);
  auto sub_state = nh.subscribe("/mavros/state", 10, stateCb);
  g_pub = nh.advertise<Target>("/mavros/setpoint_raw/local", 10);
  auto mode_srv = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
  auto arm_srv = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");

  const double dir = std::remainder(dir_deg, 360.0) * M_PI / 180.0;
  const orbit::Profile profile(T, laps);
  const double omega = profile.omega;        // rad/s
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

  enum Phase { INIT, STREAM, TAKEOFF, CIRCLE, LAND, ABORT, DONE };
  Phase phase = INIT;

  double hx = 0, hy = 0, ground_z = 0;        // 起飞点（home）
  double cx = 0, cy = 0;        // 柱心（由起飞点按 dir_deg、takeoff_dist 反推）
  double x0 = 0, y0 = 0;        // 圆周起点（最靠近起飞点的圆周点）
  double abx = 0, aby = 0, abz = 0;  // 保护时保持的位置

  auto goAbort = [&]() {
    abx = g_pos.x;
    aby = g_pos.y;
    abz = g_pos.z;
    phase = ABORT;
  };

  ros::Time t_stream_start, t0, t_liftoff, t_touchdown;
  int last_req_sec = -1, last_land_req_sec = -1;
  double start_angle = 0;
  orbit::Counter counter{};
  double takeoff_dwell = 0.0;
  double err_persist = 0.0;
  double prev_lap_elapsed = 0.0;
  int last_lap_print = 0;
  std::ofstream csv;
  bool csv_open = false;
  double last_csv_t = -1.0;

  ros::Rate rate(rate_hz);
  ros::Time last_loop = ros::Time::now();

  while (ros::ok()) {
    ros::spinOnce();
    const ros::Time now = ros::Time::now();
    const double dt = std::max(0.0, (now - last_loop).toSec());
    last_loop = now;
    const bool pose_ok = g_pose_valid && ((now - g_pose_rx).toSec() <= pose_timeout);

    // MAVROS state is heartbeat-driven. Never arm using a stale connected flag.
    if (phase != INIT && phase != DONE && (now - g_state_rx).toSec() > 3.0) {
      ROS_ERROR("[circle] stale FCU heartbeat, yielding control");
      return 1;
    }
    const bool landing = (phase == LAND || (phase == ABORT && abort_land)) &&
                         g_fcu.mode == land_mode;
    if ((phase == TAKEOFF || phase == CIRCLE || phase == ABORT || phase == LAND) &&
        (!g_fcu.connected || (!landing && (g_offboard_lost || g_fcu.mode != "OFFBOARD")))) {
      ROS_ERROR("[circle] connection or mission mode lost, yielding control");
      return 1;
    }

    switch (phase) {
      case INIT: {
        if (g_fcu.armed) {
          ROS_ERROR("[circle] already armed, refusing mission restart");
          return 1;
        }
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
        ground_z = g_pos.z;
        cx = hx - takeoff_dist * std::cos(dir);
        cy = hy - takeoff_dist * std::sin(dir);
        x0 = cx + R * std::cos(dir);
        y0 = cy + R * std::sin(dir);
        ROS_INFO("[circle] home=(%.2f, %.2f) pillar_center=(%.2f, %.2f) circle_start=(%.2f, %.2f)",
                 hx, hy, cx, cy, x0, y0);
        ROS_INFO("[circle] R=%.2f m  H=%.2f m  T=%.2f s/lap (%s)  laps=%d  v=%.2f m/s  a_n=%.2f m/s^2",
                 R, H, T, clockwise ? "CW" : "CCW", laps, omega * R, omega * omega * R);
        t_stream_start = now;
        phase = STREAM;
        break;
      }

      case STREAM: {
        // 持续发送地面悬停设定值；满足 Offboard 进入前 >2 Hz、>1 s 的要求
        if (g_offboard_lost || (auto_arm_offboard && g_fcu.armed && !g_offboard_seen)) {
          ROS_ERROR("[circle] preflight mode changed, cancelling automatic control");
          return 1;
        }
        if (!g_fcu.connected || !pose_ok ||
            std::hypot(g_pos.x - hx, g_pos.y - hy) > 0.10 ||
            std::fabs(g_pos.z - ground_z) > 0.10) {
          ROS_ERROR("[circle] lost feedback or home shifted before takeoff, cancelling");
          return 1;
        }
        publish(hx, hy, ground_z, 0, 0, 0, 0, kMaskPosOnly);
        if (auto_arm_offboard && (now - t_stream_start).toSec() >= prestream_s) {
          const int sec = (int)now.toSec();
          if (sec != last_req_sec) {
            last_req_sec = sec;
            if (g_fcu.mode != "OFFBOARD") {
              mavros_msgs::SetMode md;
              md.request.custom_mode = "OFFBOARD";
              if (mode_srv.call(md) && md.response.mode_sent)
                ROS_INFO("[circle] OFFBOARD requested");
            } else if (!g_fcu.armed) {
              mavros_msgs::CommandBool arm;
              arm.request.value = true;
              if (arm_srv.call(arm) && arm.response.success)
                ROS_INFO("[circle] arming requested");
            }
          }
        }
        if ((now - t_stream_start).toSec() >= prestream_s &&
            g_fcu.mode == "OFFBOARD" && g_fcu.armed) {
          g_airborne_seen = g_landed = false;
          H += ground_z;  // convert height above takeoff to local ENU z once
          ROS_INFO("[circle] OFFBOARD + armed, takeoff to (%.2f, %.2f, %.2f)", x0, y0, H);
          takeoff_dwell = 0.0;
          t0 = now;
          phase = TAKEOFF;
        }
        break;
      }

      case TAKEOFF: {
        if (!g_fcu.armed) { ROS_ERROR("[circle] disarmed during takeoff"); goAbort(); break; }
        if (!pose_ok)    { ROS_ERROR("[circle] pose timeout during takeoff"); goAbort(); break; }

        if ((now - t0).toSec() > 15.0) {
          ROS_ERROR("[circle] takeoff timeout");
          goAbort();
          break;
        }
        // 纯位置目标：PX4 同时爬升 + 平移（斜线）；参考半径介于 takeoff_dist 和 R 之间
        if (std::hypot(g_pos.x - cx, g_pos.y - cy) < min_safe_radius) {
          ROS_ERROR("[circle] too close to pillar during takeoff");
          goAbort();
          break;
        }
        publish(x0, y0, H, 0, 0, 0, 0, kMaskPosOnly);

        if (t_liftoff.isZero() && g_pos.z - ground_z > 0.05) {
          t_liftoff = now;
          ROS_INFO("[circle] liftoff detected (timer start)");
        }
        const double flat_err = std::hypot(g_pos.x - x0, g_pos.y - y0);
        const double z_err = std::fabs(g_pos.z - H);
        if (flat_err < 0.10 && z_err < 0.08) {
          takeoff_dwell += dt;
          if (takeoff_dwell >= 0.15) {
            t0 = now;
            start_angle = std::atan2(g_pos.y - cy, g_pos.x - cx);
            counter = {start_angle, 0.0};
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

        const double elapsed = (now - t0).toSec();
        const auto motion = profile.sample(elapsed);
        const double a = start_angle + sgn * motion.angle;
        const double c = std::cos(a), s = std::sin(a);
        const double px_ref = cx + R * c;
        const double py_ref = cy + R * s;
        const double speed = R * sgn * motion.speed;
        const double tangent = R * sgn * motion.accel;
        const double normal = R * motion.speed * motion.speed;
        const double ax = -normal * c - tangent * s;
        const double ay = -normal * s + tangent * c;

        const double ang = std::atan2(g_pos.y - cy, g_pos.x - cx);
        const double actual_laps = counter.update(ang, sgn);
        const double ref_laps = motion.angle / orbit::tau;

        const double radial = std::hypot(g_pos.x - cx, g_pos.y - cy);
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

        if (ref_laps - actual_laps > max_ref_extra_laps ||
            (elapsed > profile.duration + T * max_ref_extra_laps && actual_laps < laps + 0.025)) {
          ROS_ERROR("[circle] reference %.2f laps but actual only %.2f -> abort",
                    ref_laps, actual_laps);
          goAbort();
          break;
        }
        publish(px_ref, py_ref, H, -speed * s, speed * c, ax, ay, kMaskPosVelAccXY);

        // 实际完成一整圈时打印该圈用时
        const int lap_int = (int)std::floor(actual_laps);
        if (lap_int > last_lap_print) {
          last_lap_print = lap_int;
          ROS_INFO("[circle] LAP %d done  lap_time=%.2f s  elapsed=%.2f s  err=%.2f m",
                   lap_int, elapsed - prev_lap_elapsed, elapsed, err);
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

        if (elapsed >= profile.duration && actual_laps >= laps + 0.025) {
          if (csv_open) { csv.flush(); csv.close(); csv_open = false; }
          ROS_INFO("[circle] %d full laps completed -> %s", laps, land_mode.c_str());
          last_land_req_sec = -1;
          abx = px_ref;
          aby = py_ref;
          abz = H;
          phase = LAND;
        }
        break;
      }

      case LAND: {
        if (!g_fcu.armed && !g_landed &&
            (!pose_ok || std::fabs(g_pos.z - ground_z) > 0.10)) {
          ROS_ERROR("[circle] disarmed without touchdown confirmation");
          return 1;
        }
        if (!g_fcu.armed || (g_fcu.mode == land_mode && g_landed)) {
          t_touchdown = now;
          ROS_INFO("[circle] estimated touchdown. TOTAL mission time (liftoff->touchdown) = %.2f s",
                   (t_touchdown - t_liftoff).toSec());
          phase = DONE;
          break;
        }
        if (g_fcu.mode == land_mode) break;
        publish(abx, aby, abz, 0, 0, 0, 0, kMaskPosOnly);
        const int sec = (int)now.toSec();
        if (sec != last_land_req_sec) {
          last_land_req_sec = sec;
          mavros_msgs::SetMode md;
          md.request.custom_mode = land_mode;
          mode_srv.call(md);
        }
        break;
      }

      case ABORT: {
        if (!g_fcu.armed) return 1;
        if (g_fcu.mode == land_mode) break;
        publish(abx, aby, abz, 0, 0, 0, 0, kMaskPosOnly);
        if (abort_land) {
          const int sec = (int)now.toSec();
          if (sec != last_land_req_sec) {
            last_land_req_sec = sec;
            mavros_msgs::SetMode md;
            md.request.custom_mode = land_mode;
            mode_srv.call(md);
          }
        } else {
          ROS_ERROR_THROTTLE(1.0,
              "[circle] ABORT: holding at (%.2f,%.2f,%.2f). Take over with RC!",
              abx, aby, abz);
        }
        break;
      }

      case DONE: {
        if (csv_open) { csv.flush(); csv.close(); csv_open = false; }
        return 0;
      }
    }
    rate.sleep();
  }
  return phase == DONE ? 0 : 1;
}
