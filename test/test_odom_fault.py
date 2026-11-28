#!/usr/bin/env python3

import argparse
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "benchmark"))

import odom_fault


def fault(**kwargs):
    values = {
        "step_x": 0.0,
        "step_y": 0.0,
        "step_yaw_deg": 0.0,
        "drift_speed": 0.0,
        "drift_heading_deg": 0.0,
        "drift_yaw_rate_deg": 0.0,
        "duration": 0.0,
    }
    values.update(kwargs)
    return odom_fault.Fault(argparse.Namespace(**values))


def transform(x, y, yaw=0.0):
    return SimpleNamespace(
        translation=SimpleNamespace(x=x, y=y, z=0.0),
        rotation=SimpleNamespace(
            x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0)
        ),
    )


class TestOdomFault(unittest.TestCase):
    def test_a_step_holds_from_its_start(self):
        step = fault(step_x=0.6, step_yaw_deg=5.0)
        self.assertEqual(step.offset(-0.1), (0.0, 0.0, 0.0))
        for since in (0.0, 10.0):
            dx, dy, dyaw = step.offset(since)
            self.assertAlmostEqual(dx, 0.6)
            self.assertAlmostEqual(dy, 0.0)
            self.assertAlmostEqual(math.degrees(dyaw), 5.0)

    def test_a_drift_grows_for_its_duration_then_holds(self):
        drift = fault(drift_speed=0.2, drift_heading_deg=90.0, duration=3.0)
        self.assertAlmostEqual(drift.offset(1.0)[1], 0.2)
        self.assertAlmostEqual(drift.offset(1.0)[0], 0.0)
        self.assertAlmostEqual(drift.offset(3.0)[1], 0.6)
        self.assertAlmostEqual(drift.offset(30.0)[1], 0.6)

    def test_the_offset_turns_about_the_pivot(self):
        # At the pivot a turn only turns; 1 m ahead of it, it also moves sideways.
        at_pivot = transform(2.0, 1.0)
        odom_fault.apply_offset((2.0, 1.0), (0.1, 0.0, math.pi / 2.0), at_pivot)
        self.assertAlmostEqual(at_pivot.translation.x, 2.1)
        self.assertAlmostEqual(at_pivot.translation.y, 1.0)
        self.assertAlmostEqual(at_pivot.rotation.z, math.sin(math.pi / 4.0))
        self.assertAlmostEqual(at_pivot.rotation.w, math.cos(math.pi / 4.0))
        ahead = transform(3.0, 1.0)
        odom_fault.apply_offset((2.0, 1.0), (0.0, 0.0, math.pi / 2.0), ahead)
        self.assertAlmostEqual(ahead.translation.x, 2.0)
        self.assertAlmostEqual(ahead.translation.y, 2.0)


if __name__ == "__main__":
    unittest.main()
