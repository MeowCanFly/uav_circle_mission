#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
calibrate_yaw.py
把飞机放在起飞点、机头正对柱心，先启动 MAVROS，再运行本脚本。
它会读取 /mavros/local_position/pose，打印当前位置、偏航角和推荐的 dir_deg。

原理：机头指向柱心时，机头朝向角 yaw = "起飞点 -> 柱心"的方位角；
      因此"柱心 -> 起飞点"的方位角 dir_deg = yaw + 180°。
"""
import math
import rospy
from geometry_msgs.msg import PoseStamped


def main():
    rospy.init_node("calibrate_yaw", anonymous=True)
    rospy.loginfo("waiting for /mavros/local_position/pose ...")
    try:
        msg = rospy.wait_for_message("/mavros/local_position/pose",
                                     PoseStamped, timeout=10.0)
    except Exception as e:
        rospy.logerr("no pose received within 10 s: %s", e)
        return

    p = msg.pose.position
    q = msg.pose.orientation
    # 四元数 -> yaw（ENU，零偏航指向 +X）
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    yaw_deg = math.degrees(yaw)
    dir_deg = (yaw_deg + 180.0) % 360.0

    print("position (ENU): x=%.3f  y=%.3f  z=%.3f" % (p.x, p.y, p.z))
    print("yaw (机头朝向, ENU)            = %.1f deg" % yaw_deg)
    print("suggested dir_deg (起飞点方位) = %.1f" % dir_deg)
    print("")
    print("用法示例:")
    print("  roslaunch uav_circle_mission circle_mission.launch dir_deg:=%.1f" % dir_deg)
    print("  roslaunch uav_circle_mission circle_mission_full.launch dir_deg:=%.1f" % dir_deg)


if __name__ == "__main__":
    main()
