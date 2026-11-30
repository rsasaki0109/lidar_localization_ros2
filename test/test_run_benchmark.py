#!/usr/bin/env python3

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "benchmark"))

import run_benchmark as rb


class FakeProcess:
    def __init__(self, polls_until_exit=None, returncode=0):
        self.polls = 0
        self.polls_until_exit = polls_until_exit
        self.returncode = returncode

    def poll(self):
        self.polls += 1
        if self.polls_until_exit is not None and self.polls > self.polls_until_exit:
            return self.returncode
        return None


CONFIG = """lidar_localization:
  ros__parameters:
    base_frame_id: "livox_frame"
    use_odom_tf_prediction: {}
"""


class TestRunBenchmark(unittest.TestCase):
    def test_odometry_is_expected_when_the_suite_launches_one(self):
        self.assertTrue(rb.expects_odometry({"odometry_launch": "pkg odom.launch.py"}))
        self.assertFalse(rb.expects_odometry({}))
        self.assertFalse(
            rb.expects_odometry(
                {"odometry_launch": "pkg odom.launch.py", "expect_odometry": False}
            )
        )

    def test_odometry_settings_are_passed_unless_the_case_sets_them(self):
        self.assertEqual(
            rb.odometry_quickstart_args(["--global-z-min=0.0"], "livox_frame"),
            [
                "--global-z-min=0.0",
                "--odom-tf-prediction",
                "--base-frame=livox_frame",
            ],
        )
        self.assertEqual(
            rb.odometry_quickstart_args(
                ["--no-odom-tf-prediction", "--base-frame", "base_link"], "livox_frame"
            ),
            ["--no-odom-tf-prediction", "--base-frame", "base_link"],
        )

    def test_the_pose_topic_follows_the_quickstart_profile(self):
        self.assertEqual(rb.pose_topic({"quickstart_args": []}), "/pcl_pose")
        self.assertEqual(
            rb.pose_topic({"quickstart_args": ["--profile=mid360"]}),
            "/localization/pose_with_covariance",
        )
        self.assertEqual(
            rb.pose_topic({"quickstart_args": ["--profile", "nav2"]}),
            "/localization/pose_with_covariance",
        )
        self.assertEqual(
            rb.pose_topic({"quickstart_args": ["--profile", "standalone"]}),
            "/pcl_pose",
        )
        self.assertEqual(
            rb.pose_topic(
                {"quickstart_args": ["--profile=mid360"], "pose_topic": "/pose"}
            ),
            "/pose",
        )

    def test_quickstart_configuration_reports_odometry(self):
        self.assertTrue(rb.quickstart_uses_odometry(CONFIG.format("true")))
        self.assertFalse(rb.quickstart_uses_odometry(CONFIG.format("false")))
        self.assertIsNone(rb.quickstart_uses_odometry("a: {b: 1}\n"))
        self.assertIsNone(rb.quickstart_uses_odometry("a: [unclosed\n"))

    def _supervise(self, directory, config_text, quickstart, expect=True):
        config = Path(directory) / "quickstart.yaml"
        if config_text is not None:
            config.write_text(config_text, encoding="utf-8")
        with patch.object(rb.time, "sleep"):
            return rb.supervise(
                FakeProcess(polls_until_exit=3), quickstart, config, expect, 60.0
            )

    def test_a_run_without_the_expected_odometry_is_invalid(self):
        with tempfile.TemporaryDirectory() as directory:
            self.assertIsNone(
                self._supervise(directory, CONFIG.format("true"), FakeProcess())
            )
            self.assertIn(
                "use_odom_tf_prediction: false",
                self._supervise(directory, CONFIG.format("false"), FakeProcess()),
            )
        with tempfile.TemporaryDirectory() as directory:
            self.assertIn(
                "exited with 2",
                self._supervise(directory, None, FakeProcess(0, returncode=2)),
            )
            self.assertIn(
                "no configuration", self._supervise(directory, None, FakeProcess())
            )
            # Without odometry expected, nothing is checked.
            self.assertIsNone(
                self._supervise(directory, None, FakeProcess(), expect=False)
            )

    def test_odometry_wait_returns_the_child_frame_or_the_reason(self):
        done = subprocess.CompletedProcess([], 0, stdout="livox_frame\n", stderr="")
        with patch.object(rb.subprocess, "run", return_value=done) as run:
            self.assertEqual(
                rb.wait_for_odometry_tf({"odometry_tf_timeout_sec": 5}, {}),
                ("livox_frame", ""),
            )
        self.assertEqual(run.call_args.args[0][-1], "5.0")
        timeout = subprocess.CompletedProcess(
            [], 1, stdout="", stderr="no odom TF on /tf within 30 s"
        )
        with patch.object(rb.subprocess, "run", return_value=timeout):
            self.assertEqual(
                rb.wait_for_odometry_tf({}, {}),
                (None, "no odom TF on /tf within 30 s"),
            )

    def test_injection_replays_the_cloud_as_raw_and_republishes_it(self):
        case = {
            "topics": ["/livox/lidar", "/livox/imu"],
            "gt": "gt.txt",
            "inject": ["--pattern=random:-7:52"],
        }
        command = rb.injector_command(case, Path("run"), ["--scenario", "crowd"])
        self.assertEqual(command[1], str(rb.TOOL_DIR / "dynamic_obstacles.py"))
        self.assertEqual(
            command[2:10],
            [
                "--input",
                "/livox/lidar_raw",
                "--output",
                "/livox/lidar",
                "--gt",
                "gt.txt",
                "--log",
                str(Path("run") / "obstacles.csv"),
            ],
        )
        self.assertEqual(
            command[10:], ["--pattern=random:-7:52", "--scenario", "crowd"]
        )
        # Another topic on request; none without injector arguments.
        case["inject_topic"] = "/livox/points"
        self.assertIn("/livox/points_raw", rb.injector_command(case, Path("r"), []))
        self.assertIsNone(
            rb.injector_command({"topics": ["/a"], "gt": "g"}, Path("r"), [])
        )

    def test_a_prefilter_sits_between_the_injector_and_the_localizer(self):
        case = {
            "topics": ["/livox/points", "/livox/imu"],
            "gt": "gt.txt",
            "map": "map.ply",
            "inject": ["--seed=1"],
        }
        injector = rb.injector_command(case, Path("run"), [], prefiltered=True)
        self.assertEqual(
            injector[2:8],
            [
                "--input",
                "/livox/points_raw",
                "--output",
                "/livox/points_injected",
                "--label-topic",
                "/livox/points_labels",
            ],
        )
        command = rb.prefilter_command(case, Path("run"), ["--off-map-m", "0.4"])
        self.assertEqual(
            command[1], str(rb.PERCEPTION_DIR / "map_diff_object_detector.py")
        )
        self.assertEqual(
            command[2:],
            [
                "--mode",
                "filter",
                "--input",
                "/livox/points_injected",
                "--output",
                "/livox/points",
                "--labels",
                "/livox/points_labels",
                "--map",
                "map.ply",
                "--log",
                str(Path("run") / "prefilter.csv"),
                "--off-map-m",
                "0.4",
            ],
        )
        # On with its defaults (an empty list); off when neither asks for it.
        self.assertIsNotNone(rb.prefilter_command(case, Path("run"), []))
        self.assertIsNone(rb.prefilter_command(case, Path("run"), None))
        case["prefilter"] = []
        self.assertIsNotNone(rb.prefilter_command(case, Path("run"), None))

    def test_a_detector_listens_beside_the_localizer(self):
        case = {
            "topics": ["/livox/points", "/livox/imu"],
            "gt": "gt.txt",
            "map": "map.ply",
            "inject": ["--seed=1"],
        }
        # The localizer keeps /livox/points; the injector adds labels and objects.
        injector = rb.injector_command(case, Path("run"), [], perceived=True)
        self.assertEqual(
            injector[2:12],
            [
                "--input",
                "/livox/points_raw",
                "--output",
                "/livox/points",
                "--label-topic",
                "/livox/points_labels",
                "--objects-topic",
                "/livox/points_objects_gt",
                "--gt",
                "gt.txt",
            ],
        )
        command = rb.detector_command(case, Path("run"), ["--min-track-scans", "7"])
        self.assertEqual(
            command[1], str(rb.PERCEPTION_DIR / "map_diff_object_detector.py")
        )
        self.assertEqual(command[2:6], ["--mode", "detect", "--input", "/livox/points"])
        self.assertIn("--reliable", command)
        self.assertIn("/livox/points_labels", command)
        self.assertEqual(command[-5:-1], ["--min-track-scans", "7", "--ros-args", "-p"])
        self.assertEqual(command[-1], "use_sim_time:=true")
        recorder = rb.perception_recorder_command(case, Path("run"))
        self.assertIn("/livox/points_objects_gt", recorder)
        self.assertIn(rb.DETECTIONS_TOPIC, recorder)
        self.assertIsNone(rb.detector_command(case, Path("run"), None))
        case["detector"] = []
        self.assertIsNotNone(rb.detector_command(case, Path("run"), None))

    def test_odom_fault_relays_the_renamed_odometry_tf(self):
        case = {"odometry_launch": "pkg odom.launch.py", "odom_fault": ["--at", "5"]}
        command = rb.odom_fault_command(case, Path("run"), ["--step-x", "0.5"], 100.0)
        self.assertEqual(command[1], str(rb.TOOL_DIR / "odom_fault.py"))
        self.assertEqual(
            command[2:],
            [
                "--bag-start",
                "100.000000",
                "--input-frame",
                "odom_raw",
                "--input-child",
                "odom_raw_base",
                "--output-frame",
                "odom",
                "--output-child",
                "livox_frame",
                "--log",
                str(Path("run") / "odom_fault.csv"),
                "--at",
                "5",
                "--step-x",
                "0.5",
            ],
        )
        case["odom_fault_base_frame"] = "base_link"
        self.assertIn("base_link", rb.odom_fault_command(case, Path("r"), [], 0.0))
        # None without fault arguments or without an odometry to relay.
        self.assertIsNone(
            rb.odom_fault_command({"odometry_launch": "p"}, Path("r"), [], 0.0)
        )
        self.assertIsNone(rb.odom_fault_command({}, Path("r"), ["--at", "1"], 0.0))

    def test_play_duration_caps_the_replay_from_the_offset(self):
        self.assertEqual(rb.played_duration({}, 300.0), 300.0)
        self.assertEqual(rb.played_duration({"start_offset_sec": 20.0}, 300.0), 280.0)
        case = {"start_offset_sec": 20.0, "play_duration_sec": 90.0}
        self.assertEqual(rb.played_duration(case, 300.0), 90.0)
        case["play_duration_sec"] = 500.0
        self.assertEqual(rb.played_duration(case, 300.0), 280.0)

    def test_quickstart_args_are_added_to_every_case(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            suite = root / "suite.yaml"
            suite.write_text(
                "cases:\n  - {name: c, bag: b, map: m, gt: g, topics: [], "
                "quickstart_args: [--a]}\n",
                encoding="utf-8",
            )
            seen = []
            with patch.object(
                rb, "run_once", side_effect=lambda case, *a: seen.append(case)
            ):
                rb.main(
                    [
                        str(suite),
                        "--out",
                        str(root / "out"),
                        "--quickstart-args",
                        "--map-distance-filter-m=1 --b",
                    ]
                )
            self.assertEqual(
                seen[0]["quickstart_args"], ["--a", "--map-distance-filter-m=1", "--b"]
            )

    def test_invalid_runs_are_left_out_and_fail_the_benchmark(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            suite = root / "suite.yaml"
            suite.write_text(
                "cases:\n  - {name: c, bag: b, map: m, gt: g, topics: []}\n",
                encoding="utf-8",
            )
            run_dir = root / "out" / "c" / "run1"
            run_dir.mkdir(parents=True)
            (run_dir / rb.INVALID_FILE).write_text("no odometry: test\n")
            (run_dir / "est.tum").write_text("")
            with patch.object(rb, "score") as score:
                code = rb.main(
                    [str(suite), "--out", str(root / "out"), "--evaluate-only"]
                )
            score.assert_not_called()
            self.assertEqual(code, 1)
            summary = (root / "out" / "summary.md").read_text()
            self.assertIn("c run 1: no odometry: test", summary)


if __name__ == "__main__":
    unittest.main()
