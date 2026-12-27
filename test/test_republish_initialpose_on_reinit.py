#!/usr/bin/env python3
"""republish_initialpose_on_reinit.py: cooldown and burst when the clock goes back.

Requires a sourced ROS 2 env; skipped otherwise.

Run: python3 -m pytest test/test_republish_initialpose_on_reinit.py -q
"""

import sys
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import republish_initialpose_on_reinit as rior
from rclpy.time import Time
from std_msgs.msg import Bool


class _Clock:
    """A clock the test sets by hand, as a replayed /clock would."""

    def __init__(self):
        self.sec = 0.0

    def now(self):
        return Time(nanoseconds=round(self.sec * 1e9))


@pytest.fixture()
def supervisor():
    rclpy.init()
    node = rior.ReinitializationSupervisor()
    node.timer.cancel()
    clock = _Clock()
    node.get_clock = lambda: clock
    published = []
    node.initialpose_pub.publish = lambda _msg: published.append(clock.sec)
    yield node, clock, published
    node.destroy_node()
    rclpy.shutdown()


def _run(node, clock, start, stop, step=0.25):
    sec = start
    while sec <= stop + 1e-9:
        clock.sec = sec
        node._tick()
        sec += step


def test_republishes_once_per_cooldown(supervisor):
    node, clock, published = supervisor
    clock.sec = 100.0
    node._on_request(Bool(data=True))
    _run(node, clock, 100.25, 120.0)
    assert published == [100.25, 115.5]


def test_cooldown_ends_when_the_clock_goes_back(supervisor):
    """A bag replayed in a loop sets the clock back. The last publish is then "in
    the future", so the cooldown would last until the clock has caught up: a
    request must still be answered."""
    node, clock, published = supervisor
    clock.sec = 100.0
    node._on_request(Bool(data=True))
    _run(node, clock, 100.25, 101.0)
    node._on_request(Bool(data=False))
    assert published == [100.25]

    # The clock goes back by 90 s, then the localizer asks again.
    _run(node, clock, 10.0, 11.0)
    node._on_request(Bool(data=True))
    _run(node, clock, 11.25, 27.0)
    assert published[1:] == [11.25, 26.5]


def test_small_clock_correction_keeps_the_cooldown(supervisor):
    node, clock, published = supervisor
    clock.sec = 100.0
    node._on_request(Bool(data=True))
    _run(node, clock, 100.25, 100.25)
    _run(node, clock, 100.0, 115.0)
    assert published == [100.25]


def test_burst_goes_on_when_the_clock_goes_back(supervisor):
    node, clock, published = supervisor
    node.publish_count = 3
    clock.sec = 100.0
    node._on_request(Bool(data=True))
    _run(node, clock, 100.25, 100.25)
    assert published == [100.25]

    _run(node, clock, 10.0, 11.0)
    assert published[1:] == [10.0, 10.25]
