#!/usr/bin/env python3
"""publish_cmd_vel_odom.py: the command timeout when the clock goes back.

Requires a sourced ROS 2 env; skipped otherwise.

Run: python3 -m pytest test/test_publish_cmd_vel_odom.py -q
"""

import sys
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import publish_cmd_vel_odom as pcvo
from geometry_msgs.msg import Twist
from rclpy.time import Time


class _Clock:
    """A clock the test sets by hand, as a replayed /clock would."""

    def __init__(self):
        self.sec = 0.0

    def now(self):
        return Time(nanoseconds=round(self.sec * 1e9))


@pytest.fixture()
def node():
    rclpy.init()
    node = pcvo.CmdVelOdomPublisher()
    node.timer.cancel()
    clock = _Clock()
    node.get_clock = lambda: clock
    published = []
    node.odom_pub.publish = published.append
    node.tf_broadcaster = None
    yield node, clock, published
    node.destroy_node()
    rclpy.shutdown()


def _drive(node, clock, start, stop, step=0.05):
    sec = start
    while sec <= stop + 1e-9:
        clock.sec = sec
        node._tick()
        sec += step


def test_command_times_out(node):
    node, clock, published = node
    clock.sec = 100.0
    node.last_tick_time = clock.now()
    command = Twist()
    command.linear.x = 1.0
    node._cmd_vel_callback(command)
    _drive(node, clock, 100.05, 100.3)
    assert published[-1].twist.twist.linear.x == 1.0
    _drive(node, clock, 100.35, 101.0)
    assert published[-1].twist.twist.linear.x == 0.0


def test_command_is_dropped_when_the_clock_goes_back(node):
    """A bag replayed in a loop sets the clock back. The last command is then
    "in the future", so its age never reaches the timeout: the simulated robot
    must not keep driving on it."""
    node, clock, published = node
    clock.sec = 100.0
    node.last_tick_time = clock.now()
    command = Twist()
    command.linear.x = 1.0
    node._cmd_vel_callback(command)
    _drive(node, clock, 100.05, 100.2)
    assert published[-1].twist.twist.linear.x == 1.0
    x_before = node.x

    # The clock goes back by 90 s and no new command arrives for 2 s.
    _drive(node, clock, 10.0, 12.0)
    assert published[-1].twist.twist.linear.x == 0.0
    assert node.x == pytest.approx(x_before)

    # A new command is followed again.
    node._cmd_vel_callback(command)
    _drive(node, clock, 12.05, 12.2)
    assert published[-1].twist.twist.linear.x == 1.0
    assert node.x > x_before
