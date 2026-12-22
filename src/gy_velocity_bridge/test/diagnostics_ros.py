"""ROS integration test. Only a private input, unique topics and dry_run."""
import json
import os
import subprocess
import sys
import time
import uuid

os.environ["ROS_LOCALHOST_ONLY"] = "1"
import rclpy
from geometry_msgs.msg import Twist, TwistStamped, Vector3Stamped
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String


def main():
    prefix = "/gy_test_" + uuid.uuid4().hex
    types = {"cmd_raw": TwistStamped, "cmd_limited": TwistStamped,
             "sdk_command": Vector3Stamped, "status": String}
    args = [sys.argv[1], "--ros-args", "-p", "mode:=dry_run",
            "-p", "input_topic:=" + prefix + "/input", "-r", "__ns:=" + prefix]
    for name in types:
        args += ["-r", "/gy_bridge/" + name + ":=" + prefix + "/" + name]
    rclpy.init(args=[])
    node = rclpy.create_node("probe", namespace=prefix)
    seen = {name: [] for name in types}
    for name, kind in types.items():
        node.create_subscription(kind, prefix + "/" + name, seen[name].append,
                                 qos_profile_sensor_data)
    pub = node.create_publisher(Twist, prefix + "/input", 1)
    proc = subprocess.Popen(args)
    try:
        def wait(check, command=None):
            deadline = time.monotonic() + 8
            next_send = 0
            while not check():
                assert proc.poll() is None, "bridge exited"
                assert time.monotonic() < deadline, {k: len(v) for k, v in seen.items()}
                if command is not None and time.monotonic() >= next_send:
                    pub.publish(command)
                    next_send = time.monotonic() + .05
                rclpy.spin_once(node, timeout_sec=.02)

        def status(action, state):
            return any(d["mode"] == "dry_run" and d["action"] == action and
                       d["state"] == state and d["rc"] == 0
                       for d in (json.loads(m.data) for m in seen["status"]))

        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = 1., .3, -1.7
        wait(lambda: any(m.twist.angular.z == -1.7 for m in seen["cmd_raw"])
             and any(m.twist.linear.x == .5 and m.twist.linear.y == .15
                     for m in seen["cmd_limited"])
             and any(m.vector.x == .15 and m.vector.y == .5 and m.vector.z == -.85
                     for m in seen["sdk_command"])
             and status("Move_result", "active"), cmd)
        cmd.linear.x, cmd.linear.y, cmd.angular.z = .001, -.005, 3.14
        wait(lambda: any(m.vector.x == 0 and m.vector.y == 0
                         and abs(m.vector.z - .85) < 1e-9 for m in seen["sdk_command"]), cmd)
        seen["status"].clear()
        wait(lambda: status("StopMove_result", "cmd_timeout"))
    finally:
        if proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=3)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
