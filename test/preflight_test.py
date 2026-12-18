"""Run with a ROS master and sourced catkin workspace. All MAVROS I/O is remapped."""
import subprocess
import time

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, PositionTarget

rospy.init_node("preflight_test", anonymous=True)
prefix = rospy.get_name()
topics = ["state", "local_position/pose", "extended_state", "setpoint_raw/local",
          "set_mode", "cmd/arming"]
args = ["/mavros/" + key + ":=" + prefix + "/" + key for key in topics]
state = rospy.Publisher(prefix + "/state", State, queue_size=1)
pose = rospy.Publisher(prefix + "/local_position/pose", PoseStamped, queue_size=1)
targets = []
sub = rospy.Subscriber(prefix + "/setpoint_raw/local", PositionTarget, targets.append)


def check(case, reason):
    targets.clear()
    flight = case in ("takeover", "pillar", "disarm", "lost_pose", "tracking")
    options = ["_prestream_s:=5.0"]
    if flight:
        options = ["_auto_arm_offboard:=false", "_prestream_s:=1.1", "_laps:=1",
                   "_lap_period:=3.5", "_max_err_persist:=0.20"]
    cmd = ["rosrun", "uav_circle_mission", "circle_mission",
           "__name:=" + prefix[1:] + "_node"] + args + options
    with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as proc:
        start = time.monotonic()
        try:
            while proc.poll() is None and time.monotonic() - start < 12:
                msg = PoseStamped()
                msg.pose.position.z = 1.5  # Non-zero local ground elevation.
                mode = "POSCTL"
                armed = case == "armed"
                send_pose = True
                if case == "exit" and len(targets) < 8:
                    mode = "OFFBOARD"
                if case == "pose" and len(targets) >= 8:
                    send_pose = False
                if flight and len(targets) >= 10:
                    mode, armed = "OFFBOARD", True
                    target = targets[-1]
                    msg.pose.position.x = target.position.x
                    msg.pose.position.y = target.position.y
                    msg.pose.position.z = target.position.z
                    if target.type_mask == 3360:
                        if abs(target.position.z - 2.3) > 1e-6:
                            raise RuntimeError("incorrect ground-relative height")
                        if case == "takeover":
                            mode = "POSCTL"
                        if case == "lost_pose":
                            send_pose = False
                        if case == "pillar":
                            msg.pose.position.x = -1.2
                            msg.pose.position.y = 0.0
                        if case == "tracking":
                            msg.pose.position.z += 0.6
                    elif any(t.type_mask == 3360 for t in targets):
                        # Stop the mock FCU after observing the hold or landing command.
                        armed = False
                if case != "heartbeat" or len(targets) < 8:
                    state.publish(State(connected=True, mode=mode, armed=armed))
                if send_pose:
                    pose.publish(msg)
                time.sleep(0.02)
            output = proc.communicate(timeout=1)[0].decode()
            if proc.returncode != 1 or reason not in output:
                raise RuntimeError(case + ": " + output)
            print(case, "passed")
        finally:
            if proc.poll() is None:
                proc.terminate()


check("armed", "already armed")
check("exit", "preflight mode changed")
check("pose", "lost feedback")
check("heartbeat", "stale FCU heartbeat")

check("takeover", "mission mode lost")
check("pillar", "too close to pillar")
check("lost_pose", "pose timeout during circle")
check("tracking", "tracking error")
check("disarm", "disarmed without touchdown confirmation")
