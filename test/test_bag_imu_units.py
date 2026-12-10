#!/usr/bin/env python3
"""The IMU-unit check of the benchmark and Koide replay entry points, on small sqlite3
bags written here (no ROS needed)."""

from __future__ import annotations

import importlib.util
import math
import sqlite3
import struct
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "tools" / "benchmark"))

import bag_imu_units as units
import run_benchmark as rb

G = 9.80665


def imu_cdr(acceleration, frame_id="imu", little_endian=True):
    """A sensor_msgs/msg/Imu in CDR, as rclpy serializes it."""
    endian = "<" if little_endian else ">"
    header = b"\x00\x01\x00\x00" if little_endian else b"\x00\x00\x00\x00"
    name = frame_id.encode() + b"\x00"
    body = struct.pack(endian + "iII", 12, 345, len(name)) + name
    body += b"\x00" * ((-len(body)) % 8)
    body += struct.pack(endian + "4d", 0.0, 0.0, 0.0, 1.0)
    body += struct.pack(endian + "9d", *([0.0] * 9))
    body += struct.pack(endian + "3d", 0.01, 0.02, 0.03)
    body += struct.pack(endian + "9d", *([0.0] * 9))
    body += struct.pack(endian + "3d", *acceleration)
    body += struct.pack(endian + "9d", *([0.0] * 9))
    return header + body


def write_bag(directory: Path, topics) -> Path:
    """A rosbag2 sqlite3 bag: topics maps a name to (type, [serialized messages])."""
    directory.mkdir(parents=True, exist_ok=True)
    database = directory / "bag_0.db3"
    with sqlite3.connect(database) as connection:
        connection.execute(
            "CREATE TABLE topics (id INTEGER PRIMARY KEY, name TEXT, type TEXT, "
            "serialization_format TEXT, offered_qos_profiles TEXT)"
        )
        connection.execute(
            "CREATE TABLE messages (id INTEGER PRIMARY KEY, topic_id INTEGER, "
            "timestamp INTEGER, data BLOB)"
        )
        for topic_id, (name, (kind, messages)) in enumerate(topics.items(), start=1):
            connection.execute(
                "INSERT INTO topics VALUES (?, ?, ?, 'cdr', '')", (topic_id, name, kind)
            )
            for stamp, data in enumerate(messages):
                connection.execute(
                    "INSERT INTO messages (topic_id, timestamp, data) VALUES (?, ?, ?)",
                    (topic_id, stamp, data),
                )
    (directory / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")
    return directory


def imu_bag(directory: Path, scale: float, count: int = 150) -> Path:
    # A slightly tilted, moving sensor: |a| near the scale.
    messages = [
        imu_cdr((0.1 * scale, -0.05 * scale, (1.0 + 0.01 * (i % 5)) * scale), "livox")
        for i in range(count)
    ]
    return write_bag(
        directory,
        {
            "/livox/points": ("sensor_msgs/msg/PointCloud2", [b"\x00\x01\x00\x00"]),
            "/livox/imu": (units.IMU_TYPE, messages),
        },
    )


class TestImuMessage(unittest.TestCase):
    def test_reads_the_acceleration_after_any_frame_id(self):
        for frame_id in ("", "a", "imu", "livox_frame", "x" * 13):
            for little in (True, False):
                a = units.imu_linear_acceleration(
                    imu_cdr((1.5, -2.0, 9.5), frame_id, little)
                )
                self.assertEqual(a, (1.5, -2.0, 9.5))

    def test_a_short_message_is_an_error(self):
        with self.assertRaises(ValueError):
            units.imu_linear_acceleration(imu_cdr((0.0, 0.0, 9.8))[:150])

    def test_matches_rclpy(self):
        try:
            from rclpy.serialization import serialize_message
            from sensor_msgs.msg import Imu
        except ImportError:
            self.skipTest("rclpy not available")
        message = Imu()
        message.header.frame_id = "livox_frame"
        message.linear_acceleration.x = 0.25
        message.linear_acceleration.y = -0.5
        message.linear_acceleration.z = 9.75
        self.assertEqual(
            units.imu_linear_acceleration(serialize_message(message)),
            (0.25, -0.5, 9.75),
        )


class TestCheck(unittest.TestCase):
    def test_a_bag_in_g_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = imu_bag(Path(directory) / "raw", 1.0)
            self.assertEqual(units.bag_imu_topics(bag), ["/livox/imu"])
            mean, count = units.mean_acceleration_norm(bag, "/livox/imu")
            self.assertEqual(count, 100)
            self.assertAlmostEqual(mean, 1.02, delta=0.02)
            with self.assertRaises(units.ImuUnitsError) as caught:
                units.check_imu_units(bag, ["/livox/imu"])
            self.assertIn("in g", str(caught.exception))
            self.assertIn("scale_imu_bag.py", str(caught.exception))
            # An ImuUnitsError is a ValueError, which the Koide replay reports.
            self.assertIsInstance(caught.exception, ValueError)

    def test_a_bag_in_si_units_passes(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = imu_bag(Path(directory) / "si", G)
            means = units.check_imu_units(bag, ["/livox/points", "/livox/imu"])
            self.assertEqual(list(means), ["/livox/imu"])
            self.assertAlmostEqual(means["/livox/imu"], 10.0, delta=0.3)

    def test_only_imu_topics_the_bag_has_are_checked(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = imu_bag(Path(directory) / "raw", 1.0)
            self.assertEqual(
                units.check_imu_units(bag, ["/livox/points", "/other"]), {}
            )
            self.assertEqual(units.check_imu_units(bag, []), {})

    def test_reads_only_the_first_messages(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = imu_bag(Path(directory) / "raw", 1.0, count=30)
            self.assertEqual(len(units.first_imu_messages(bag, "/livox/imu", 10)), 10)
            self.assertEqual(units.mean_acceleration_norm(bag, "/livox/imu")[1], 30)

    def test_an_empty_imu_topic_is_not_an_error(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = write_bag(Path(directory) / "b", {"/imu": (units.IMU_TYPE, [])})
            mean, count = units.mean_acceleration_norm(bag, "/imu")
            self.assertTrue(math.isnan(mean))
            self.assertEqual(count, 0)
            self.assertEqual(list(units.check_imu_units(bag, ["/imu"])), ["/imu"])


class TestRunBenchmark(unittest.TestCase):
    def test_imu_topics_of_a_case(self):
        case = {
            "bag": "b",
            "topics": ["/livox/points", "/livox/imu"],
            "odometry_args": ["lidar_topic:=/livox/points", "imu_topic:=/imu2"],
        }
        self.assertEqual(
            rb.case_imu_topics(case), ["/livox/points", "/livox/imu", "/imu2"]
        )
        case["imu_units_check"] = False
        self.assertEqual(rb.case_imu_topics(case), [])

    def suite(self, root: Path, bag: Path, extra: str = "") -> Path:
        suite = root / "suite.yaml"
        suite.write_text(
            f"cases:\n  - {{name: c, bag: {bag}, map: m, gt: g, "
            f"topics: [/livox/points, /livox/imu]{extra}}}\n",
            encoding="utf-8",
        )
        return suite

    def run_main(self, root: Path, suite: Path, *flags: str):
        seen = []
        with patch.object(
            rb, "run_once", side_effect=lambda case, *a: seen.append(case)
        ):
            code = rb.main([str(suite), "--out", str(root / "out"), *flags])
        return code, seen

    def test_a_bag_in_g_fails_before_any_run(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            suite = self.suite(root, imu_bag(root / "raw", 1.0))
            code, seen = self.run_main(root, suite)
            self.assertEqual(code, 2)
            self.assertEqual(seen, [])
            code, seen = self.run_main(root, suite, "--skip-imu-units-check")
            self.assertEqual(len(seen), 1)

    def test_a_case_can_turn_the_check_off(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            suite = self.suite(
                root, imu_bag(root / "raw", 1.0), ", imu_units_check: false"
            )
            _, seen = self.run_main(root, suite)
            self.assertEqual(len(seen), 1)

    def test_a_bag_in_si_units_runs(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            suite = self.suite(root, imu_bag(root / "si", G))
            _, seen = self.run_main(root, suite)
            self.assertEqual(len(seen), 1)


class TestKoideReplay(unittest.TestCase):
    def test_the_check_can_be_skipped(self):
        spec = importlib.util.spec_from_file_location(
            "run_koide_public_bag", ROOT / "scripts/run_koide_public_bag.py"
        )
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        self.assertFalse(module.parser().parse_args([]).skip_imu_units_check)
        self.assertTrue(
            module.parser().parse_args(["--skip-imu-units-check"]).skip_imu_units_check
        )


if __name__ == "__main__":
    unittest.main()
