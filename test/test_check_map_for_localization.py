#!/usr/bin/env python3
"""scripts/check_map_for_localization.py: the judging without the registration,
and, when lidarloc_align_batch is built (LIDARLOC_ALIGN_BATCH or on PATH), the
whole check on a synthetic room that opens into a plain corridor."""

from __future__ import annotations

import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import check_map_for_localization as check


def result(pose, **values):
    """An alignment that converged at pose, as read_results gives it."""
    base = {
        "ok": True,
        "target_ready": True,
        "converged": True,
        "fitness": 0.05,
        "inlier_ratio": 0.95,
        "source_points": 5000,
        "localizability_valid": True,
        "weak_ratio": 0.3,
        "horizontal_constraint": [0.2, 0.0, 0.0, 0.1],
        "pose": pose.copy(),
    }
    base.update(values)
    return base


def turned_by(yaw, position=(0.0, 0.0, 0.0)):
    return check.pose_matrix(position, [0, 0, math.sin(yaw / 2), math.cos(yaw / 2)])


# A LiDAR whose x axis points to the body's right.
TURNED_LIDAR = turned_by(-math.pi / 2)


def sample_at(x=0.0, y=0.0, yaw=0.0, sensor_pose=None):
    sensor_pose = np.eye(4) if sensor_pose is None else sensor_pose
    return {
        "sample": 0,
        "stamp": 1.0,
        "distance_m": 0.0,
        "pose": turned_by(yaw, [x, y, 1.0]) @ sensor_pose,
        "sensor_pose": sensor_pose,
    }


def all_back(pose):
    return {name: result(pose) for name in check.PERTURBATIONS}


class ArgumentsTest(unittest.TestCase):
    def test_sensor_pose_takes_negative_numbers_with_an_exponent(self):
        pose = ["0", "0", "0.2", "-8.7e-05", "0", "0", "1"]
        files = ["--map=m.pcd", "--trajectory=t.tum", "--bag=b", "--out=o"]
        args = check.parse_args([*files, "--sensor-pose", *pose])
        self.assertEqual(args.sensor_pose[3], -8.7e-05)


class TestJudging(unittest.TestCase):
    def test_a_place_that_holds_passes(self):
        sample = sample_at()
        row = check.judge_sample(
            sample, result(sample["pose"]), all_back(sample["pose"]), check.Thresholds()
        )
        self.assertEqual(row["status"], "PASS")
        self.assertEqual(row["reasons"], "")
        self.assertEqual(row["return_share"], 1.0)

    def test_offsets_warn_then_fail(self):
        sample = sample_at()
        for shift, status in ((0.3, "WARN"), (0.8, "FAIL")):
            moved = sample["pose"].copy()
            moved[0, 3] += shift
            row = check.judge_sample(
                sample, result(moved), all_back(moved), check.Thresholds()
            )
            self.assertEqual(row["status"], status)
            self.assertIn("pose_offset", row["reasons"])
            self.assertAlmostEqual(row["offset_dx"], shift)

    def test_not_converged_fails_and_skips_the_rest(self):
        sample = sample_at()
        row = check.judge_sample(
            sample,
            result(sample["pose"], converged=False),
            all_back(sample["pose"]),
            check.Thresholds(),
        )
        self.assertEqual(row["status"], "FAIL")
        self.assertEqual(row["reasons"], "not_converged")
        self.assertTrue(math.isnan(row["offset_m"]))

    def test_guesses_that_do_not_come_back(self):
        sample = sample_at()
        lost = sample["pose"].copy()
        lost[0, 3] += 0.5
        perturbed = all_back(sample["pose"])
        perturbed["forward"] = result(lost)
        row = check.judge_sample(
            sample, result(sample["pose"]), perturbed, check.Thresholds()
        )
        self.assertEqual(row["status"], "WARN")
        self.assertIn("no_return_forward", row["reasons"])
        for name in ("backward", "left", "right"):
            perturbed[name] = result(lost)
        row = check.judge_sample(
            sample, result(sample["pose"]), perturbed, check.Thresholds()
        )
        self.assertEqual(row["status"], "FAIL")
        self.assertIn("no_return_forward+backward+left+right", row["reasons"])

    def test_guesses_come_back_to_the_best_fit(self):
        # The alignment from the pose stopped 0.3 m short of the minimum every guess
        # reached with a better fit: the guesses came back, the offset still counts.
        sample = sample_at()
        short = sample["pose"].copy()
        short[0, 3] += 0.3
        settled = sample["pose"].copy()
        settled[0, 3] += 0.05
        perturbed = {
            name: result(settled, fitness=0.02) for name in check.PERTURBATIONS
        }
        row = check.judge_sample(sample, result(short), perturbed, check.Thresholds())
        self.assertEqual(row["status"], "WARN")
        self.assertEqual(row["reasons"], "pose_offset")
        self.assertEqual(row["return_share"], 1.0)
        # Guesses that land elsewhere with a worse fit still do not come back.
        perturbed = {name: result(settled, fitness=0.2) for name in check.PERTURBATIONS}
        row = check.judge_sample(sample, result(short), perturbed, check.Thresholds())
        self.assertEqual(row["return_anchor"], "ref")
        self.assertEqual(row["return_share"], 0.0)
        self.assertEqual(row["status"], "FAIL")

    def test_scan_off_map_and_score(self):
        sample = sample_at()
        thresholds = check.Thresholds(score_threshold=1.0)
        row = check.judge_sample(
            sample,
            result(sample["pose"], inlier_ratio=0.6, fitness=1.5),
            all_back(sample["pose"]),
            thresholds,
        )
        self.assertEqual(row["status"], "FAIL")
        self.assertEqual(row["reasons"].split(), ["scan_off_map", "score_rejected"])

    def test_unconstrained_direction_is_named_against_the_heading(self):
        # A corridor along the map's x: the walls' normals are along y.
        corridor = [0.0, 0.0, 0.0, 0.4]
        along = sample_at(yaw=0.0)
        row = check.judge_sample(
            along,
            result(along["pose"], horizontal_constraint=corridor),
            all_back(along["pose"]),
            check.Thresholds(),
        )
        self.assertEqual(row["reasons"], "unconstrained_along")
        across = sample_at(yaw=math.pi / 2)
        row = check.judge_sample(
            across,
            result(across["pose"], horizontal_constraint=corridor),
            all_back(across["pose"]),
            check.Thresholds(),
        )
        self.assertEqual(row["reasons"], "unconstrained_across")
        row = check.judge_sample(
            across,
            result(across["pose"], horizontal_constraint=[0.001, 0, 0, 0.001]),
            all_back(across["pose"]),
            check.Thresholds(),
        )
        self.assertEqual(row["reasons"], "unconstrained_horizontal")

    def test_directions_follow_the_body_with_a_turned_lidar(self):
        # Driving along the map's x in a corridor along it.
        sample = sample_at(sensor_pose=TURNED_LIDAR)
        pose = sample["pose"]
        row = check.judge_sample(
            sample,
            result(pose, horizontal_constraint=[0.0, 0.0, 0.0, 0.4]),
            all_back(pose),
            check.Thresholds(),
        )
        self.assertEqual(row["reasons"], "unconstrained_along")
        for name, shift in (("forward", [0.5, 0, 0]), ("left", [0, 0.5, 0])):
            guess = check.perturbed_guess(pose, name, 0.5, 5.0, TURNED_LIDAR)
            np.testing.assert_allclose(guess[:3, 3] - pose[:3, 3], shift, atol=1e-9)
            np.testing.assert_allclose(guess[:3, :3], pose[:3, :3])

    def test_perturbed_guesses_follow_the_heading(self):
        pose, mounting = sample_at(yaw=math.pi / 2)["pose"], np.eye(4)
        forward = check.perturbed_guess(pose, "forward", 0.5, 5.0, mounting)
        np.testing.assert_allclose(forward[:3, 3] - pose[:3, 3], [0, 0.5, 0], atol=1e-9)
        left = check.perturbed_guess(pose, "left", 0.5, 5.0, mounting)
        np.testing.assert_allclose(left[:3, 3] - pose[:3, 3], [-0.5, 0, 0], atol=1e-9)
        turned = check.perturbed_guess(pose, "yaw_left", 0.5, 5.0, mounting)
        self.assertAlmostEqual(
            math.degrees(
                check.heading(turned, mounting) - check.heading(pose, mounting)
            ),
            5.0,
        )
        np.testing.assert_allclose(turned[:3, 3], pose[:3, 3])


class TestRoute(unittest.TestCase):
    def test_samples_every_metres_at_the_nearest_scan(self):
        trajectory = np.array(
            [[t, t * 2.0, 0, 0, 0, 0, 0, 1] for t in np.arange(0.0, 10.01, 0.5)]
        )
        stamps = np.arange(0.02, 10.0, 0.1)
        sensor = check.pose_matrix([0.1, 0, 0.2], [0, 0, 0, 1])
        samples = check.select_samples(trajectory, stamps, 5.0, sensor)
        # The scans nearest the marks; the last one before the route's end.
        np.testing.assert_allclose(
            [s["distance_m"] for s in samples], [0.04, 5.04, 10.04, 15.04, 19.84]
        )
        for sample in samples:
            np.testing.assert_allclose(
                sample["pose"][:3, 3], [2.0 * sample["stamp"] + 0.1, 0, 0.2]
            )

    def test_a_shared_offset_is_a_frame_mismatch(self):
        thresholds = check.Thresholds()
        rows = []
        for k in range(6):
            sample = sample_at(x=5.0 * k)
            moved = sample["pose"].copy()
            moved[:3, 3] += [1.5, 0.0, 0.0]
            rows.append(check.judge_sample(sample, result(moved), {}, thresholds))
        summary = check.summarize(rows, thresholds)
        self.assertEqual(summary["verdict"], "FAIL")
        np.testing.assert_allclose(summary["systematic_offset_m"], [1.5, 0, 0])
        self.assertTrue(summary["notes"])

    def test_stretches_merge_places_of_one_status(self):
        thresholds = check.Thresholds()
        rows = []
        for k, inliers in enumerate((0.95, 0.6, 0.6, 0.95)):
            sample = sample_at(x=5.0 * k)
            sample["distance_m"] = 5.0 * k
            rows.append(
                check.judge_sample(
                    sample,
                    result(sample["pose"], inlier_ratio=inliers),
                    {},
                    thresholds,
                )
            )
        summary = check.summarize(rows, thresholds)
        self.assertEqual(summary["verdict"], "WARN")
        self.assertIsNone(summary["systematic_offset_m"])
        self.assertEqual(len(summary["stretches"]), 1)
        stretch = summary["stretches"][0]
        self.assertEqual((stretch["start_m"], stretch["end_m"]), (5.0, 10.0))
        self.assertEqual(stretch["reasons"], {"scan_off_map": 2})


def align_batch():
    path = os.environ.get("LIDARLOC_ALIGN_BATCH") or shutil.which(
        "lidarloc_align_batch"
    )
    return path if path and os.access(path, os.X_OK) else None


def surface(rng, a, b, density):
    """Points spread at random over an axis-aligned rectangle: a and b give the
    (low, high) bounds of x, y, z, one of them flat."""
    low, high = np.array(a, dtype=float), np.array(b, dtype=float)
    area = np.prod([h - lo for lo, h in zip(low, high) if h > lo])
    return rng.uniform(low, high, size=(int(area * density) + 1, 3))


def room_and_corridor(rng, density=12.0) -> np.ndarray:
    """A 30 x 20 m room with eight pillars, open at x = 15 into a 4 m wide plain
    corridor up to x = 75."""
    parts = [
        surface(rng, (-15, -10, 0), (15, 10, 0), density),
        surface(rng, (-15, -10, 0), (15, -10, 3), density),
        surface(rng, (-15, 10, 0), (15, 10, 3), density),
        surface(rng, (-15, -10, 0), (-15, 10, 3), density),
        surface(rng, (15, -10, 0), (15, -2, 3), density),
        surface(rng, (15, 2, 0), (15, 10, 3), density),
        surface(rng, (15, -2, 0), (75, 2, 0), density),
        surface(rng, (15, -2, 3), (75, 2, 3), density),
        surface(rng, (15, -2, 0), (75, -2, 3), density),
        surface(rng, (15, 2, 0), (75, 2, 3), density),
    ]
    for cx, cy in rng.uniform([-12, -8], [11, 7], size=(8, 2)):
        parts += [
            surface(rng, (cx, cy, 0), (cx + 1, cy, 3), density),
            surface(rng, (cx, cy + 1, 0), (cx + 1, cy + 1, 3), density),
            surface(rng, (cx, cy, 0), (cx, cy + 1, 3), density),
            surface(rng, (cx + 1, cy, 0), (cx + 1, cy + 1, 3), density),
        ]
    return np.concatenate(parts)


@unittest.skipUnless(align_batch(), "lidarloc_align_batch is not built")
class TestWholeCheck(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory()
        root = Path(cls.directory.name)
        rng = np.random.default_rng(7)
        world = room_and_corridor(rng)
        check.write_pcd(root / "map.pcd", world)
        check.write_pcd(root / "shifted.pcd", world + np.array([1.5, 0.0, 0.0]))
        (root / "scans").mkdir()
        (root / "scans_turned").mkdir()
        rows = []
        for k, x in enumerate(np.arange(-10.0, 66.0, 1.0)):
            stamp = 100.0 + 0.1 * k
            y = 0.0 if x > 10 else -3.0 + 0.3 * x
            yaw = 0.05 * math.sin(k / 7.0)
            quaternion = [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]
            pose = check.pose_matrix([x, y, 1.0], quaternion)
            rows.append([stamp, x, y, 1.0, *quaternion])
            local = (world - pose[:3, 3]) @ pose[:3, :3]
            seen = local[
                (np.linalg.norm(local, axis=1) < 25.0) & (rng.random(len(local)) < 0.5)
            ]
            seen += rng.normal(0, 0.02, seen.shape)
            check.write_pcd(root / "scans" / f"{stamp:.6f}.pcd", seen)
            # The same scan from a LiDAR mounted turned.
            check.write_pcd(
                root / "scans_turned" / f"{stamp:.6f}.pcd", seen @ TURNED_LIDAR[:3, :3]
            )
        np.savetxt(root / "traj.tum", np.array(rows), fmt="%.6f")
        cls.root = root

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def run_check(self, map_name, out_name, scans="scans", extra=()):
        out = self.root / out_name
        process = subprocess.run(
            [
                sys.executable,
                str(ROOT / "scripts" / "check_map_for_localization.py"),
                "--map",
                str(self.root / map_name),
                "--trajectory",
                str(self.root / "traj.tum"),
                "--scans-dir",
                str(self.root / scans),
                "--out",
                str(out),
                "--every-m",
                "10",
                "--align-batch",
                align_batch(),
                *extra,
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        summary = json.loads((out / "summary.json").read_text())
        rows = (out / "places.csv").read_text().splitlines()
        return process, summary, rows

    def check_corridor(self, corridor):
        # Which guesses a place in the plain corridor loses depends on the random
        # points, and rounding draws other ones on ARM: not every place loses "forward".
        for place in corridor:
            self.assertIn("unconstrained_along", place["reasons"], place)
            self.assertIn("no_return_", place["reasons"], place)
        self.assertTrue(
            any("no_return_forward" in place["reasons"] for place in corridor), corridor
        )

    def test_room_passes_and_corridor_is_flagged(self):
        process, summary, rows = self.run_check("map.pcd", "good")
        self.assertIsNone(summary["systematic_offset_m"])
        header = rows[0].split(",")
        places = [dict(zip(header, line.split(","))) for line in rows[1:]]
        room = [p for p in places if float(p["x"]) < 10.0]
        corridor = [p for p in places if float(p["x"]) > 40.0]
        self.assertTrue(room and corridor)
        for place in room:
            self.assertEqual(place["status"], "PASS", place)
        self.check_corridor(corridor)
        self.assertIn(summary["verdict"], ("WARN", "FAIL"))
        self.assertTrue((self.root / "good" / "report.md").is_file())
        self.assertTrue((self.root / "good" / "places.ply").is_file())
        self.assertEqual(process.returncode, 1 if summary["verdict"] == "FAIL" else 0)

    def test_a_turned_lidar_gives_the_same_directions(self):
        half = math.sqrt(0.5)
        _process, _summary, rows = self.run_check("map.pcd", "straight")
        _process, _summary, turned_rows = self.run_check(
            "map.pcd",
            "turned",
            scans="scans_turned",
            extra=("--sensor-pose", "0", "0", "0", "0", "0", str(-half), str(half)),
        )
        header = rows[0].split(",")
        places = [dict(zip(header, line.split(","))) for line in rows[1:]]
        turned = [dict(zip(header, line.split(","))) for line in turned_rows[1:]]
        self.assertEqual(
            [p["pin_weak_direction"] for p in places],
            [p["pin_weak_direction"] for p in turned],
        )
        corridor = [p for p in turned if float(p["x"]) > 40.0]
        self.assertTrue(corridor)
        self.check_corridor(corridor)

    def test_a_shifted_map_is_a_frame_mismatch(self):
        process, summary, _rows = self.run_check("shifted.pcd", "shifted")
        self.assertEqual(process.returncode, 1)
        self.assertEqual(summary["verdict"], "FAIL")
        np.testing.assert_allclose(
            summary["systematic_offset_m"], [1.5, 0, 0], atol=0.1
        )


if __name__ == "__main__":
    unittest.main()
