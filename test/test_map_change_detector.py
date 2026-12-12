#!/usr/bin/env python3
"""Unit tests for the map change detector core (numpy only, no ROS)."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "perception"))

import map_change_detector as mcd

RNG = np.random.default_rng(7)


def plane(x, y, z, n):
    """N points uniformly in the box spanned by the (low, high) ranges."""
    return np.column_stack([RNG.uniform(*x, n), RNG.uniform(*y, n), RNG.uniform(*z, n)])


def mapped_world():
    """Floor, an inner wall at x = 5 (y -3..3) and an outer wall at x = 10."""
    floor = plane((-2, 12), (-8, 8), (0.0, 0.0), 40000)
    inner = plane((4.95, 5.05), (-3, 3), (0, 2.5), 6000)
    outer = plane((9.95, 10.05), (-8, 8), (0, 2.5), 12000)
    return np.vstack([floor, inner, outer])


def scan_of_changed_world(person_at=None):
    """What a sensor at (0, 0, 1) sees now: the inner wall's y 0..3 half is gone, so
    the outer wall shows through the gap, and a 1 m box stands at (2.5, -1.5)."""
    floor = plane((1.5, 9), (-6, 6), (0.0, 0.0), 3000)
    inner = plane((4.95, 5.05), (-3, 0), (0, 2.5), 1500)
    outer = plane((9.95, 10.05), (0.2, 5.5), (0, 2.5), 2500)
    box = plane((2.0, 3.0), (-2.0, -1.0), (0.0, 1.0), 800)
    parts = [floor, inner, outer, box]
    if person_at is not None:
        parts.append(plane(person_at[0], person_at[1], (0, 1.7), 200))
    world = np.vstack(parts)
    return world - np.array([0.0, 0.0, 1.0])  # sensor frame, identity rotation


def params(**overrides):
    values = {"min_scans": 8, "min_persist_sec": 2.0, "min_region_voxels": 4}
    values.update(overrides)
    return mcd.ChangeParams(**values)


class TestMapChangeAccumulator(unittest.TestCase):
    def run_scans(self, core, count=30, period=0.2, person=False):
        for i in range(count):
            # A person crossing quickly through the room in the first scans only.
            person_at = None
            if person and i < 6:
                x = 1.5 + 0.5 * i
                person_at = ((x, x + 0.4), (1.5, 1.9))
            core.process(
                i * period,
                scan_of_changed_world(person_at),
                np.eye(3),
                np.array([0.0, 0.0, 1.0]),
            )

    def test_unchanged_world_reports_nothing(self):
        world = mapped_world()
        core = mcd.MapChangeAccumulator(world, params())
        for i in range(20):
            # Scan the mapped world itself (in the sensor frame).
            visible = world[RNG.choice(len(world), 6000, replace=False)]
            visible = visible[(visible[:, 0] > 1.5) & (visible[:, 0] < 5.2)]
            core.process(i * 0.2, visible - [0, 0, 1], np.eye(3), np.array([0, 0, 1.0]))
        report = core.report()
        self.assertEqual(report["regions"], [])
        self.assertEqual(mcd.consistency_status(report)[0], 0)
        self.assertEqual(report["trusted_scans"], 20)

    def test_added_box_and_removed_wall_are_found(self):
        core = mcd.MapChangeAccumulator(mapped_world(), params())
        self.run_scans(core)
        regions = core.regions()
        added = [r for r in regions if r.kind == mcd.KIND_ADDED]
        removed = [r for r in regions if r.kind == mcd.KIND_REMOVED]
        self.assertEqual(len(added), 1, regions)
        box = added[0]
        self.assertAlmostEqual(box.centre[0], 2.5, delta=0.5)
        self.assertAlmostEqual(box.centre[1], -1.5, delta=0.5)
        self.assertGreater(box.centre[2], 0.3)
        self.assertGreaterEqual(box.scans, 8)

        self.assertGreaterEqual(len(removed), 1, regions)
        wall = removed[0]
        self.assertAlmostEqual(wall.centre[0], 5.0, delta=0.5)
        self.assertGreater(wall.centre[1], 0.0)  # the y 0..3 half
        self.assertLess(wall.minimum[1], 1.0)
        # Nothing reported in the remaining (still hit) half of the wall.
        for region in removed:
            self.assertGreater(region.maximum[1], 0.0)

        level, message = mcd.consistency_status(core.report())
        self.assertEqual(level, 1)
        self.assertIn("map may need updating", message)

    def test_a_person_walking_by_is_not_a_change(self):
        core = mcd.MapChangeAccumulator(mapped_world(), params())
        self.run_scans(core, person=True)
        for region in core.regions():
            if region.kind == mcd.KIND_ADDED:
                # Only the box, nowhere near the person's path (y 1.5..1.9).
                self.assertLess(region.maximum[1], 0.5)

    def test_short_or_sparse_evidence_is_not_reported(self):
        core = mcd.MapChangeAccumulator(mapped_world(), params(min_persist_sec=100.0))
        self.run_scans(core)
        self.assertEqual(core.regions(), [])
        core = mcd.MapChangeAccumulator(mapped_world(), params(min_scans=50))
        self.run_scans(core)
        self.assertEqual(core.regions(), [])

    def test_outside_the_mapped_area_is_ignored(self):
        core = mcd.MapChangeAccumulator(mapped_world(), params())
        for i in range(30):
            # A building 25 m away, beyond the map's ground.
            far = plane((24, 26), (-2, 2), (0, 3), 2000) - [0, 0, 1]
            core.process(i * 0.2, far, np.eye(3), np.array([0, 0, 1.0]))
        self.assertEqual([r for r in core.regions() if r.kind == mcd.KIND_ADDED], [])

    def test_report_and_voxels_are_consistent(self):
        core = mcd.MapChangeAccumulator(mapped_world(), params())
        self.run_scans(core)
        report = core.report()
        centres, evidence = core.changed_voxels(mcd.KIND_ADDED)
        self.assertEqual(len(centres), report["added_voxels"])
        self.assertTrue((evidence >= 8).all())
        first = report["regions"][0]
        for key in (
            "kind",
            "centre",
            "min",
            "max",
            "volume_m3",
            "first_seen",
            "last_seen",
        ):
            self.assertIn(key, first)
        self.assertLessEqual(first["first_seen"], first["last_seen"])

    def test_rays_over_a_wall_top_are_no_evidence(self):
        # The map's low wall reaches z 1.05, into the 1.0-1.5 voxel. The scans hit it
        # only below 1.0 and look over it at the outer wall: their rays cross the
        # empty part of that voxel, not the map's cells.
        floor = plane((-2, 12), (-8, 8), (0.0, 0.0), 40000)
        low = plane((4.95, 5.05), (-3, 3), (0, 1.05), 8000)
        outer = plane((9.95, 10.05), (-8, 8), (0, 2.5), 12000)
        world = np.vstack([floor, low, outer])
        sensor = np.array([0.0, 0.0, 1.2])

        def run(core):
            for i in range(30):
                scan = np.vstack(
                    [
                        plane((1.5, 4.5), (-3, 3), (0.0, 0.0), 1500),
                        plane((4.95, 5.05), (-3, 3), (0, 0.98), 1500),
                        plane((9.95, 10.05), (-5, 5), (1.2, 2.5), 2000),
                    ]
                )
                core.process(i * 0.2, scan - sensor, np.eye(3), sensor)
            return [r for r in core.regions() if r.kind == mcd.KIND_REMOVED]

        self.assertEqual(run(mcd.MapChangeAccumulator(world, params())), [])
        # Counting every voxel a ray crosses (cells as large as the voxels) reports
        # the wall's top as removed.
        coarse = mcd.MapChangeAccumulator(world, params(ray_cell_m=0.5, ray_step_m=0.1))
        self.assertTrue(run(coarse))

    def test_removed_platform_that_hid_its_floor(self):
        # The map never saw the floor under a 4 m x 4 m platform 0.75 m high, so in
        # the columns of its middle the platform's top is the lowest map point.
        floor = plane((-2, 12), (-8, 8), (0.0, 0.0), 40000)
        floor = floor[
            ~((floor[:, 0] > 3) & (floor[:, 0] < 7) & (np.abs(floor[:, 1]) < 2))
        ]
        top = plane((3, 7), (-2, 2), (0.7, 0.75), 10000)
        sides = np.vstack(
            [
                plane((2.98, 3.02), (-2, 2), (0, 0.75), 1500),
                plane((6.98, 7.02), (-2, 2), (0, 0.75), 1500),
                plane((3, 7), (-2.02, -1.98), (0, 0.75), 1500),
                plane((3, 7), (1.98, 2.02), (0, 0.75), 1500),
            ]
        )
        outer = plane((9.95, 10.05), (-8, 8), (0, 2.5), 12000)
        world = np.vstack([floor, top, sides, outer])
        sensor = np.array([0.0, 0.0, 1.0])

        def middle_removed(core):
            for i in range(30):
                # The platform is gone: the rays reach the floor and the outer wall.
                scan = np.vstack(
                    [
                        plane((1.5, 9.5), (-3, 3), (0.0, 0.0), 3000),
                        plane((9.95, 10.05), (-4, 4), (0, 2.5), 2000),
                    ]
                )
                core.process(i * 0.2, scan - sensor, np.eye(3), sensor)
            centres, _ = core.changed_voxels(mcd.KIND_REMOVED)
            middle = (np.abs(centres[:, 0] - 5) < 1) & (np.abs(centres[:, 1]) < 1)
            return int(middle.sum())

        self.assertGreater(middle_removed(mcd.MapChangeAccumulator(world, params())), 4)
        # With the ground of its own column only, the middle is the ground.
        core = mcd.MapChangeAccumulator(world, params(removed_ground_radius_cells=0))
        self.assertEqual(middle_removed(core), 0)

    def test_keys_round_trip_and_grouping(self):
        cells = np.array([[0, 0, 0], [1, 1, 1], [5, 5, 5], [-3, 2, -1]])
        keys = mcd.pack_keys(cells)
        np.testing.assert_array_equal(mcd.unpack_keys(keys), cells)
        groups = mcd._connected(keys.tolist())
        sizes = sorted(len(g) for g in groups)
        self.assertEqual(sizes, [1, 1, 2])

    def test_write_report_is_atomic(self):
        import json
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "sub" / "report.json"
            mcd.write_report(path, {"regions": []})
            self.assertEqual(json.loads(path.read_text()), {"regions": []})
            self.assertFalse(path.with_suffix(".json.tmp").exists())


if __name__ == "__main__":
    unittest.main()
