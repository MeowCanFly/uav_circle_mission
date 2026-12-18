#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
mock_radar_pillar.py — 仿真测试用：合成 Livox 点云，模拟雷达看到一根方柱。

在没有真实 Livox 的 SITL 里，按 Livox MID360 的视场（水平 360°、垂直 -7°~+52°）
从传感器位置发射光线，与方柱（默认中心 (-1.2, 0)、0.6×0.6×1.8 m）和地面求交，
把命中点变换回 laser_livox 传感器系，发布 livox_ros_driver2/CustomMsg 到 /livox/lidar。
配合 scripts/radar_pillar.py（PILLAR_SOURCE=radar）即可在仿真里验证“雷达自动测柱心”
整条链路，无需真实雷达，也不依赖 task-5 感知节点。

依赖：livox_ros_driver2 消息（VM 的 airhust_ws 已含）、numpy、MAVROS 位姿。
用法：
  source ~/airhust_ws/devel/setup.bash --extend   # 提供 livox_ros_driver2 消息
  python3 scripts/mock_radar_pillar.py --pillar-x -1.2 --pillar-y 0.0
"""
import argparse
import math
import sys

import numpy as np
import rospy


def quat_to_rot(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rpy_to_rot(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def ray_box(o, d, bmin, bmax):
    """向量化 slab 法光线-盒求交，返回每根光线的命中距离（无命中为 inf）。"""
    inv = np.where(np.abs(d) < 1e-12, np.inf, 1.0 / d)
    t1 = (bmin - o) * inv
    t2 = (bmax - o) * inv
    tlo = np.minimum(t1, t2)
    thi = np.maximum(t1, t2)
    tmin = np.max(tlo, axis=1)
    tmax = np.min(thi, axis=1)
    ok = (tmax >= np.maximum(tmin, 0.0)) & np.isfinite(tmin) & np.isfinite(tmax)
    t = np.where(tmin > 0.0, tmin, tmax)
    return np.where(ok & (t > 0.0), t, np.inf)


def main():
    ap = argparse.ArgumentParser(description="合成方柱 Livox 点云（仿真测试）")
    ap.add_argument("--pillar-x", type=float, default=-1.2)
    ap.add_argument("--pillar-y", type=float, default=0.0)
    ap.add_argument("--pillar-size", type=float, default=0.6)
    ap.add_argument("--pillar-height", type=float, default=1.8)
    ap.add_argument("--points", type=int, default=20000)
    ap.add_argument("--rate", type=float, default=10.0)
    ap.add_argument("--cloud-topic", default="/livox/lidar")
    ap.add_argument("--pose-topic", default="/mavros/local_position/pose")
    args = ap.parse_args(rospy.myargv(argv=sys.argv)[1:])

    try:
        from livox_ros_driver2.msg import CustomMsg, CustomPoint
    except ImportError:
        rospy.logerr("无法导入 livox_ros_driver2；请先 source 含该消息的工作空间"
                     "（如 ~/airhust_ws/devel/setup.bash）。")
        return 1
    from geometry_msgs.msg import PoseStamped

    rospy.init_node("mock_radar_pillar", anonymous=True)
    pub = rospy.Publisher(args.cloud_topic, CustomMsg, queue_size=2)
    pose_holder = {"p": None}

    def pose_cb(msg):
        pose_holder["p"] = msg

    rospy.Subscriber(args.pose_topic, PoseStamped, pose_cb, queue_size=5)

    # Livox 相对 base_link 外参（与 radar_pillar.py 默认 --sensor-xyz 一致）
    t_bs = np.array([-0.025, 0.0, 0.13])
    R_bs = np.eye(3)
    bmin = np.array([args.pillar_x - args.pillar_size / 2,
                     args.pillar_y - args.pillar_size / 2, 0.0])
    bmax = np.array([args.pillar_x + args.pillar_size / 2,
                     args.pillar_y + args.pillar_size / 2, args.pillar_height])
    el_lo, el_hi = math.radians(-7.0), math.radians(52.0)
    n = args.points
    rate = rospy.Rate(args.rate)
    rospy.loginfo("[circle] 方柱中心=(%.2f, %.2f) 尺寸=%.2f 高=%.2f -> %s",
                  args.pillar_x, args.pillar_y, args.pillar_size,
                  args.pillar_height, args.cloud_topic)

    while not rospy.is_shutdown():
        pose = pose_holder["p"]
        if pose is None:
            rate.sleep()
            continue
        p = pose.pose.position
        q = pose.pose.orientation
        R_pb = quat_to_rot((q.w, q.x, q.y, q.z))
        R = R_pb @ R_bs
        t = np.array([p.x, p.y, p.z]) + R_pb @ t_bs  # 传感器在 map 系的位置

        az = np.random.uniform(0.0, 2 * math.pi, n)
        el = np.random.uniform(el_lo, el_hi, n)
        ce = np.cos(el)
        d_sensor = np.stack([ce * np.cos(az), ce * np.sin(az), np.sin(el)], axis=1)
        d = d_sensor @ R.T  # map 系方向
        o = np.broadcast_to(t, (n, 3))

        t_box = ray_box(o, d, bmin, bmax)
        with np.errstate(divide="ignore", invalid="ignore"):
            t_gnd = np.where(d[:, 2] < -1e-9, (0.0 - t[2]) / d[:, 2], np.inf)
        t_hit = np.minimum(t_box, t_gnd)
        valid = np.isfinite(t_hit)
        if not np.any(valid):
            rate.sleep()
            continue
        pts_map = t + d[valid] * t_hit[valid, None]
        pts_sensor = (pts_map - t) @ R  # R^T 作用于行向量

        msg = CustomMsg()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "laser_livox"
        msg.timebase = 0
        msg.point_num = int(pts_sensor.shape[0])
        msg.lidar_id = 0
        msg.points = []
        for x, y, z in pts_sensor:
            cp = CustomPoint()
            cp.offset_time = 0
            cp.x = float(x)
            cp.y = float(y)
            cp.z = float(z)
            cp.reflectivity = 100
            cp.tag = 0
            cp.line = 0
            msg.points.append(cp)
        pub.publish(msg)
        rate.sleep()
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except rospy.ROSInterruptException:
        sys.exit(0)
