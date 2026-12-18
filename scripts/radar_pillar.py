#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
radar_pillar.py — 起飞前用雷达自动测柱心，替代手填 DIR_DEG / TAKEOFF_DIST。
支持方柱与圆柱，默认 auto 自动区分形状。

直接订阅 Livox 原始点云 /livox/lidar（livox_ros_driver2/CustomMsg，laser_livox 系）
与 /mavros/local_position/pose（map 系），把点变换到 map 系、滤除地面/杂波、聚类出
竖直柱体，再按形状重建柱心（不依赖 task-5 的感知节点）：

  圆柱：侧面回波在 XY 共圆，Kasa 圆拟合的 median 径向误差极小 -> 圆心即轴线中心。
  方柱：横截面是边长 S 的正方形，从外部最多看到 3 个面，XY 凸包分别为
    1 面 -> 线段（长 S）：柱心 = 线段中点 + (S/2)·背向传感器的法向
    2 面 -> 三角形（含一条长 S√2 的“封口”对角边）：柱心 = 近角 + (S/2)·(两实边单位向量和)
    3 面 -> 完整正方形：柱心 = 四角均值
  按凸包最长边是否为对角边（> 1.25·S）区分 2 面与 3 面，避免杂散角点误判。
  方柱正对视图退化为线段（圆拟合秩亏），转角/三面圆拟合径向误差较大且圆心偏，
  故不能用圆拟合，必须用上述几何法。

  auto 判据：圆拟合成功且 median 径向误差 <= --circle-err-thresh（默认 0.025 m）
  且半径在 [--min-radius, --max-radius] -> 圆柱；否则按方柱几何法。
  离线验证（合成光线投射，多方位角）：圆柱圆拟合误差≈0、方柱几何法误差 < 0.001 m。

随后用飞机当前位姿与柱心计算（与 circle_mission 的 cx = hx - takeoff_dist*cos(dir) 一致）：
    takeoff_dist = hypot(pose.x - cx, pose.y - cy)
    dir_deg      = atan2(pose.y - cy, pose.x - cx)   # 柱心 -> 起飞点

运行一次即退出：成功 exit 0，失败/超时 exit 1。供 shell/circle.sh 预检调用。
stdout 末尾输出机器可读结果：
    RADAR_PILLAR OK dir_deg=... takeoff_dist=... cx=... cy=... shape=cyl|sq measure=... height=... ncl=...
    RADAR_PILLAR FAIL <原因>

依赖：numpy、livox_ros_driver2 消息（运行时 source 含该消息的工作空间，如 ~/airhust_ws）。
本脚本不参与 catkin 编译；manual 模式下不会被调用，本包仍可独立编译。
"""
import argparse
import math
import sys

import numpy as np


# ---------------- 纯几何函数（仅依赖 numpy，可离线测试） ----------------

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


def convex_hull(points):
    pts = sorted(set(map(tuple, np.round(points, 6))))
    if len(pts) <= 2:
        return np.array(pts, dtype=float)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1], dtype=float)


def simplify_corners(h, deg_tol=25.0):
    if len(h) <= 3:
        return h
    keep = []
    n = len(h)
    for i in range(n):
        p0, p1, p2 = h[(i - 1) % n], h[i], h[(i + 1) % n]
        v1, v2 = p1 - p0, p2 - p1
        a1 = math.atan2(v1[1], v1[0])
        a2 = math.atan2(v2[1], v2[0])
        turn = abs((a2 - a1 + math.pi) % (2 * math.pi) - math.pi)
        if math.degrees(turn) > deg_tol:
            keep.append(p1)
    return np.array(keep) if keep else h


def estimate_center(corners, sensor_xy, half_size, size):
    """由凸包角点重建方柱中心，返回 (center_xy, kind)。"""
    n = len(corners)
    if n < 2:
        return None, "fail"
    if n == 2:
        a_, b_ = corners
        mid = (a_ + b_) / 2
        e = b_ - a_
        length = np.linalg.norm(e)
        if length < 1e-6:
            return None, "fail"
        e = e / length
        nrm = np.array([-e[1], e[0]])
        if np.linalg.norm(mid + nrm - sensor_xy) < np.linalg.norm(mid - nrm - sensor_xy):
            nrm = -nrm
        return mid + half_size * nrm, "seg"
    edges = np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)
    li = int(np.argmax(edges))
    if edges[li] > size * 1.25:  # 存在封口对角边 -> 2 面角视图
        f1, f2 = corners[li], corners[(li + 1) % n]
        d = np.linalg.norm(corners - sensor_xy, axis=1)
        near = corners[int(np.argmin(d))]
        u1 = f1 - near
        u2 = f2 - near
        n1, n2 = np.linalg.norm(u1), np.linalg.norm(u2)
        if n1 < 1e-6 or n2 < 1e-6:
            return None, "fail"
        return near + half_size * (u1 / n1 + u2 / n2), "tri"
    return corners.mean(axis=0), "quad"


def fit_circle(pts):
    """Kasa 圆拟合，返回 (center_xy, radius, median_radial_error)；退化时返回 (None, None, None)。"""
    if len(pts) < 3:
        return None, None, None
    origin = pts.mean(axis=0)
    x = pts[:, 0] - origin[0]
    y = pts[:, 1] - origin[1]
    design = np.stack([2 * x, 2 * y, np.ones_like(x)], axis=1)
    target = x * x + y * y
    sol, _, rank, _ = np.linalg.lstsq(design, target, rcond=None)
    if rank < 3:
        return None, None, None
    center = origin + sol[:2]
    r2 = sol[2] + sol[0] ** 2 + sol[1] ** 2
    if not np.isfinite(r2) or r2 <= 0:
        return None, None, None
    radius = math.sqrt(r2)
    err = np.abs(np.linalg.norm(pts - center, axis=1) - radius)
    return center, float(radius), float(np.median(err))


def detect_center(pts_xy, sensor_xy, half_size, size, shape,
                  circle_err_thresh, min_radius, max_radius):
    """自动区分圆柱/方柱并重建中心，返回 (center_xy, shape, radius_or_span)。

    圆柱：侧面回波共圆，圆拟合径向误差极小 -> 用圆拟合中心（即轴线）。
    方柱：正对退化为线段（圆拟合秩亏）、转角/三面径向误差较大且圆心偏 -> 用凸包几何法。
    判据：圆拟合成功且 median 径向误差 <= circle_err_thresh 且半径合理 -> 圆柱；否则方柱。
    """
    if shape in ("auto", "cylinder"):
        center, radius, med = fit_circle(pts_xy)
        if (center is not None and med is not None
                and med <= circle_err_thresh
                and min_radius <= radius <= max_radius):
            return center, "cyl", radius
        if shape == "cylinder":
            return None, "fail", 0.0
    # 方柱（auto 回退或显式 square）
    hull = convex_hull(pts_xy)
    corners = simplify_corners(hull)
    center, kind = estimate_center(corners, sensor_xy, half_size, size)
    if center is None:
        return None, "fail", 0.0
    edges = np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)
    if len(edges) and edges.max() > size * 1.5:
        return None, "fail", 0.0
    if kind == "seg" and len(edges) and edges[0] < size * 0.6:
        return None, "fail", 0.0
    span = float(max(np.ptp(pts_xy[:, 0]), np.ptp(pts_xy[:, 1])))
    return center, "sq", span


def cluster_xy(points, cell):
    """XY 网格连通域聚类，返回每个聚类的点索引列表。"""
    if len(points) == 0:
        return []
    keys = np.floor(points[:, :2] / cell).astype(np.int64)
    cells = {}
    for i, (cx, cy) in enumerate(map(tuple, keys)):
        cells.setdefault((cx, cy), []).append(i)
    seen = set()
    clusters = []
    for start in cells:
        if start in seen:
            continue
        stack = [start]
        seen.add(start)
        comp = []
        while stack:
            cur = stack.pop()
            comp.extend(cells[cur])
            cx, cy = cur
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nb = (cx + dx, cy + dy)
                    if nb in cells and nb not in seen:
                        seen.add(nb)
                        stack.append(nb)
        clusters.append(np.array(comp, dtype=int))
    return clusters


def median(values):
    s = sorted(values)
    n = len(s)
    if n == 0:
        return float("nan")
    mid = n // 2
    return s[mid] if n % 2 else 0.5 * (s[mid - 1] + s[mid])


# ---------------- ROS 预检主流程 ----------------

def main():
    ap = argparse.ArgumentParser(description="自动雷达测柱心（起飞前预检，支持方柱/圆柱）")
    ap.add_argument("--cloud-topic", default="/livox/lidar")
    ap.add_argument("--pose-topic", default="/mavros/local_position/pose")
    ap.add_argument("--shape", choices=["auto", "square", "cylinder"], default="auto",
                    help="柱体形状：auto 自动区分（默认）/square 方柱/cylinder 圆柱")
    ap.add_argument("--pillar-size", type=float, default=0.6, help="方柱横截面边长 S（m）")
    ap.add_argument("--circle-err-thresh", type=float, default=0.025,
                    help="auto 判圆柱的圆拟合 median 径向误差上限（m）")
    ap.add_argument("--min-radius", type=float, default=0.05, help="圆柱半径下限（m）")
    ap.add_argument("--max-radius", type=float, default=1.0, help="圆柱半径上限（m）")
    ap.add_argument("--min-frames", type=int, default=5, help="连续有效检测帧数")
    ap.add_argument("--timeout", type=float, default=30.0, help="总超时秒数")
    ap.add_argument("--min-dist", type=float, default=0.8)
    ap.add_argument("--max-dist", type=float, default=5.0)
    ap.add_argument("--roi", type=float, default=4.0, help="以 map 原点为中心的 ROI 半宽（m）")
    ap.add_argument("--min-point-height", type=float, default=0.05)
    ap.add_argument("--max-point-height", type=float, default=2.0)
    ap.add_argument("--min-range", type=float, default=0.05)
    ap.add_argument("--max-range", type=float, default=25.0)
    ap.add_argument("--cluster-cell", type=float, default=0.15)
    ap.add_argument("--min-cluster-points", type=int, default=30)
    ap.add_argument("--min-vertical-span", type=float, default=0.4)
    ap.add_argument("--sensor-xyz", type=float, nargs=3, default=[-0.025, 0.0, 0.13])
    ap.add_argument("--sensor-rpy", type=float, nargs=3, default=[0.0, 0.0, 0.0])
    ap.add_argument("--require-single", action="store_true",
                    help="检测到多个柱体候选时直接失败（默认取最近并告警）")
    args = ap.parse_args(rospy.myargv(argv=sys.argv)[1:])

    try:
        from livox_ros_driver2.msg import CustomMsg
    except ImportError:
        print("RADAR_PILLAR FAIL 无法导入 livox_ros_driver2；请先 source 含该消息的工作空间"
              "（如 ~/airhust_ws/devel/setup.bash）。")
        return 1
    from geometry_msgs.msg import PoseStamped

    rospy.init_node("radar_pillar", anonymous=True, disable_signals=True)
    half = args.pillar_size / 2.0
    t_bs = np.array(args.sensor_xyz)
    R_bs = rpy_to_rot(*args.sensor_rpy)

    state = {"pose": None, "pose_t": None, "centers": [], "consec": 0,
             "last_span": 0.0, "last_height": 0.0, "last_ncl": 0,
             "last_shape": "?", "multi_warned": False}

    def pose_cb(msg):
        state["pose"] = msg
        state["pose_t"] = rospy.Time.now()

    def cloud_cb(msg):
        pose = state["pose"]
        if pose is None or len(msg.points) == 0:
            state["consec"] = 0
            state["centers"] = []
            return
        p = pose.pose.position
        q = pose.pose.orientation
        R_pb = quat_to_rot((q.w, q.x, q.y, q.z))
        R = R_pb @ R_bs
        t = np.array([p.x, p.y, p.z]) + R_pb @ t_bs  # 传感器在 map 系位置
        pts_sensor = np.array([[pt.x, pt.y, pt.z] for pt in msg.points], dtype=float)
        pts_map = pts_sensor @ R.T + t

        # 滤波：有限值 / 距离 / 高度（去地面）/ ROI
        rng = np.linalg.norm(pts_map - t, axis=1)
        keep = (np.isfinite(pts_map).all(axis=1)
                & (rng >= args.min_range) & (rng <= args.max_range)
                & (pts_map[:, 2] >= args.min_point_height)
                & (pts_map[:, 2] <= args.max_point_height)
                & (np.abs(pts_map[:, 0]) <= args.roi)
                & (np.abs(pts_map[:, 1]) <= args.roi))
        pts = pts_map[keep]
        if len(pts) < args.min_cluster_points:
            state["consec"] = 0
            state["centers"] = []
            return

        candidates = []
        for idx in cluster_xy(pts, args.cluster_cell):
            cp = pts[idx]
            if len(cp) < args.min_cluster_points:
                continue
            vspan = cp[:, 2].max() - cp[:, 2].min()
            if vspan < args.min_vertical_span:
                continue
            center, shape, measure = detect_center(
                cp[:, :2], t[:2], half, args.pillar_size, args.shape,
                args.circle_err_thresh, args.min_radius, args.max_radius)
            if center is None:
                continue
            candidates.append((center, measure, vspan, shape))

        if not candidates:
            state["consec"] = 0
            state["centers"] = []
            return
        # 取离飞机最近的柱体候选
        candidates.sort(key=lambda c: np.linalg.norm(c[0] - np.array([p.x, p.y])))
        if len(candidates) > 1 and not state["multi_warned"]:
            rospy.logwarn("[circle] 检测到 %d 个柱体候选，取离飞机最近的一个；"
                          "如非目标柱请人工核对。", len(candidates))
            state["multi_warned"] = True
        center, measure, vspan, shape = candidates[0]
        state["centers"].append((float(center[0]), float(center[1])))
        state["consec"] += 1
        state["last_span"] = measure
        state["last_height"] = vspan
        state["last_ncl"] = len(candidates)
        state["last_shape"] = shape

    rospy.Subscriber(args.pose_topic, PoseStamped, pose_cb, queue_size=5)
    rospy.Subscriber(args.cloud_topic, CustomMsg, cloud_cb, queue_size=2)

    rospy.loginfo("[circle] 等待 %s 连续 %d 帧有效柱体检测（超时 %.0f s，形状=%s，方柱边长 %.2f m）...",
                  args.cloud_topic, args.min_frames, args.timeout, args.shape, args.pillar_size)
    deadline = rospy.Time.now() + rospy.Duration(args.timeout)
    rate = rospy.Rate(20)
    while not rospy.is_shutdown():
        if state["consec"] >= args.min_frames:
            break
        if rospy.Time.now() > deadline:
            print("RADAR_PILLAR FAIL 超时：%.0f s 内未获得连续 %d 帧有效柱体检测"
                  "（检查 Livox 点云/位姿是否正常、柱体是否在视野与 ROI 内）。"
                  % (args.timeout, args.min_frames))
            return 1
        rate.sleep()

    pose = state["pose"]
    if pose is None or state["pose_t"] is None:
        print("RADAR_PILLAR FAIL 未收到飞机位置 %s。" % args.pose_topic)
        return 1
    if (rospy.Time.now() - state["pose_t"]).to_sec() > 1.0:
        print("RADAR_PILLAR FAIL 飞机位置过期（>1 s），定位可能异常。")
        return 1
    if pose.header.frame_id and pose.header.frame_id != "map":
        print("RADAR_PILLAR FAIL 飞机位置坐标系为 %s（需 map）。" % pose.header.frame_id)
        return 1

    cx = median([c[0] for c in state["centers"]])
    cy = median([c[1] for c in state["centers"]])
    px, py = pose.pose.position.x, pose.pose.position.y
    if not (math.isfinite(cx) and math.isfinite(cy)):
        print("RADAR_PILLAR FAIL 柱心坐标非有限值。")
        return 1
    dx, dy = px - cx, py - cy
    dist = math.hypot(dx, dy)
    dir_deg = math.degrees(math.atan2(dy, dx)) % 360.0

    if args.require_single and state["last_ncl"] > 1:
        print("RADAR_PILLAR FAIL 检测到 %d 个柱体候选（--require-single）。" % state["last_ncl"])
        return 1
    if dist < args.min_dist or dist > args.max_dist:
        print("RADAR_PILLAR FAIL 起飞点-柱心距离 %.2f m 超出允许范围 [%.2f, %.2f] m。"
              % (dist, args.min_dist, args.max_dist))
        return 1

    shape_cn = {"cyl": "圆柱", "sq": "方柱"}.get(state["last_shape"], state["last_shape"])
    rospy.loginfo("[circle] 柱心=(%.3f, %.3f)  飞机=(%.3f, %.3f)  形状=%s", cx, cy, px, py, shape_cn)
    rospy.loginfo("[circle] takeoff_dist=%.3f m  dir_deg=%.2f deg  "
                  "(半径/跨度≈%.2f m 竖直跨度≈%.2f m, 候选数=%d)",
                  dist, dir_deg, state["last_span"], state["last_height"], state["last_ncl"])
    print("RADAR_PILLAR OK dir_deg=%.3f takeoff_dist=%.3f cx=%.3f cy=%.3f "
          "shape=%s measure=%.3f height=%.3f ncl=%d"
          % (dir_deg, dist, cx, cy, state["last_shape"],
             state["last_span"], state["last_height"], state["last_ncl"]))
    return 0


if __name__ == "__main__":
    import rospy  # noqa: E402  (仅在作为 ROS 节点运行时导入)
    try:
        sys.exit(main())
    except rospy.ROSInterruptException:
        sys.exit(1)
