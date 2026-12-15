#!/usr/bin/env python3
"""Dead-reckon a TwistWithCovarianceStamped topic into an odom -> base TF.

A replay helper: a bag with a twist but no odometry (the Autoware Istanbul localization
bag) gets the odom -> base_link an EasyNav robot would have from its wheels. The twist is
taken in the base frame (planar: linear x/y and angular z) and integrated between header
stamps; each message publishes the TF at its own stamp.

usage: twist_to_odom.py [twist_topic] [odom_frame] [base_frame]
"""

from __future__ import annotations

import contextlib
import math
import sys

import rclpy
from geometry_msgs.msg import TransformStamped, TwistWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


def main() -> int:
    topic = (
        sys.argv[1]
        if len(sys.argv) > 1
        else "/localization/twist_estimator/twist_with_covariance"
    )
    odom_frame = sys.argv[2] if len(sys.argv) > 2 else "odom"
    base_frame = sys.argv[3] if len(sys.argv) > 3 else "base_link"
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    node = rclpy.create_node("twist_to_odom")
    broadcaster = TransformBroadcaster(node)
    state = {"x": 0.0, "y": 0.0, "yaw": 0.0, "stamp": None}

    def on_twist(msg: TwistWithCovarianceStamped) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1.0e-9
        if state["stamp"] is not None:
            dt = stamp - state["stamp"]
            if dt <= 0.0 or dt > 1.0:  # out of order, or a gap: restart the step
                state["stamp"] = stamp
                return
            v = msg.twist.twist.linear
            yaw_mid = state["yaw"] + 0.5 * msg.twist.twist.angular.z * dt
            state["x"] += (v.x * math.cos(yaw_mid) - v.y * math.sin(yaw_mid)) * dt
            state["y"] += (v.x * math.sin(yaw_mid) + v.y * math.cos(yaw_mid)) * dt
            state["yaw"] += msg.twist.twist.angular.z * dt
        state["stamp"] = stamp
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = odom_frame
        t.child_frame_id = base_frame
        t.transform.translation.x = state["x"]
        t.transform.translation.y = state["y"]
        t.transform.rotation.z = math.sin(state["yaw"] / 2.0)
        t.transform.rotation.w = math.cos(state["yaw"] / 2.0)
        broadcaster.sendTransform(t)

    # Deep enough for the 100 Hz twist while the interpreter is busy.
    qos = qos_profile_sensor_data
    qos.depth = 200
    node.create_subscription(TwistWithCovarianceStamped, topic, on_twist, qos)
    with contextlib.suppress(KeyboardInterrupt, ExternalShutdownException):
        rclpy.spin(node)
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
