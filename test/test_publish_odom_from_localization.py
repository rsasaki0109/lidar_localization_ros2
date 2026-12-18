#!/usr/bin/env python3
"""The odometry made from the localization pose: its twist is in the base frame.

Requires a sourced ROS 2 env; skipped otherwise.
"""

import math
import sys
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import publish_odom_from_localization as pol
from geometry_msgs.msg import PoseWithCovarianceStamped


def rotation(roll_deg, pitch_deg, yaw_deg):
    """Quaternion of yaw, then pitch, then roll (the ROS convention)."""
    x, y, z = (math.radians(angle) / 2 for angle in (roll_deg, pitch_deg, yaw_deg))
    roll = (math.sin(x), 0.0, 0.0, math.cos(x))
    pitch = (0.0, math.sin(y), 0.0, math.cos(y))
    yaw = (0.0, 0.0, math.sin(z), math.cos(z))
    return pol.quaternion_multiply(pol.quaternion_multiply(yaw, pitch), roll)


def pose(stamp_sec, position, orientation):
    msg = PoseWithCovarianceStamped()
    msg.header.stamp.sec = stamp_sec
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    p.x, p.y, p.z = position
    q.x, q.y, q.z, q.w = orientation
    return msg


@pytest.fixture
def node():
    rclpy.init()
    node = pol.OdomFromLocalizationPublisher()
    node.published = []
    node.odom_pub.publish = node.published.append
    yield node
    node.destroy_node()
    rclpy.shutdown()


@pytest.mark.parametrize("anchor_yaw_deg", [0.0, 30.0])
@pytest.mark.parametrize(
    "attitude_deg",
    [(0, 0, 0), (0, 0, 90), (0, 0, -90), (0, 0, 180), (0, 15, 40), (10, -15, -120)],
)
def test_linear_velocity_is_in_the_base_frame(node, anchor_yaw_deg, attitude_deg):
    body_velocity = (1.0, 0.2, 0.0)
    orientation = rotation(*attitude_deg)
    node._on_pose(pose(1, (5.0, 3.0, 0.0), rotation(0, 0, anchor_yaw_deg)))
    node._on_pose(pose(2, (5.0, 3.0, 0.0), orientation))
    step = pol.rotate_vector(orientation, body_velocity)
    node._on_pose(
        pose(3, (5.0 + step[0], 3.0 + step[1], step[2]), orientation),
    )

    odom = node.published[-1]
    linear = odom.twist.twist.linear
    assert odom.child_frame_id == "base_link"
    assert (linear.x, linear.y, linear.z) == pytest.approx(body_velocity, abs=1e-9)


@pytest.mark.parametrize("turn_deg", [20.0, -20.0])
def test_yaw_rate_keeps_the_sign_of_the_turn(node, turn_deg):
    node._on_pose(pose(1, (0.0, 0.0, 0.0), rotation(0, 0, 0)))
    node._on_pose(pose(2, (0.0, 0.0, 0.0), rotation(0, 0, turn_deg)))

    angular = node.published[-1].twist.twist.angular
    assert angular.z == pytest.approx(math.radians(turn_deg))
