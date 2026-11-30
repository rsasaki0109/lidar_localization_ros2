#!/usr/bin/env python3
"""tools/benchmark/dynamic_object_filter.py without ROS: the off-map test, the
clustering, track association and the dynamic/static decision on synthetic scans."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "perception"))

import map_diff_object_detector as dof


def _ground_and_wall(step=0.1):
    """A level ground (z = 0, 40 x 40 m) and a wall at x = 15 m, 3 m high."""
    g = np.arange(-20.0, 20.0, step)
    xx, yy = np.meshgrid(g, g)
    ground = np.stack([xx.ravel(), yy.ravel(), np.zeros(xx.size)], axis=1)
    wy, wz = np.meshgrid(g, np.arange(0.0, 3.0, step))
    wall = np.stack([np.full(wy.size, 15.0), wy.ravel(), wz.ravel()], axis=1)
    return np.vstack([ground, wall])


def _person(x, y, rng, n=60):
    """Points of a 0.5 x 0.5 x 1.7 m body standing on z = 0 at (x, y)."""
    return np.stack(
        [
            x + rng.uniform(-0.25, 0.25, n),
            y + rng.uniform(-0.25, 0.25, n),
            rng.uniform(0.05, 1.7, n),
        ],
        axis=1,
    )


class MapIndexTest(unittest.TestCase):
    def setUp(self):
        self.index = dof.MapIndex(_ground_and_wall(), dof.FilterParams(off_map_m=0.3))

    def test_points_on_the_map_are_not_off_it(self):
        points = np.array([[1.0, 2.0, 0.05], [15.05, 3.0, 1.5], [-5.0, 5.0, 0.2]])
        np.testing.assert_array_equal(self.index.off_map(points), [False] * 3)

    def test_points_clear_of_the_map_are_off_it(self):
        points = np.array([[1.0, 2.0, 1.0], [14.0, 3.0, 1.5], [0.0, 0.0, 2.5]])
        np.testing.assert_array_equal(self.index.off_map(points), [True] * 3)

    def test_ground_under_a_place_and_none_far_away(self):
        ground = self.index.ground(np.array([[3.0, 3.0], [100.0, 100.0]]))
        self.assertAlmostEqual(ground[0], 0.15, places=6)  # the voxel centre
        self.assertTrue(np.isnan(ground[1]))


class ClusterTest(unittest.TestCase):
    def test_separate_groups_get_separate_labels(self):
        rng = np.random.default_rng(0)
        a = rng.uniform(-0.2, 0.2, (30, 2))
        b = rng.uniform(-0.2, 0.2, (30, 2)) + np.array([3.0, 0.0])
        labels = dof.cluster_cells(np.vstack([a, b]), 0.3)
        self.assertEqual(len(set(labels[:30])), 1)
        self.assertEqual(len(set(labels[30:])), 1)
        self.assertNotEqual(labels[0], labels[30])

    def test_a_chain_of_cells_is_one_cluster(self):
        xy = np.stack([np.arange(0.0, 5.0, 0.2), np.zeros(25)], axis=1)
        self.assertEqual(set(dof.cluster_cells(xy, 0.3)), {0})

    def test_no_points(self):
        self.assertEqual(len(dof.cluster_cells(np.zeros((0, 2)), 0.3)), 0)


class AssociationTest(unittest.TestCase):
    def test_closest_pairs_first_within_the_gate(self):
        tracker = dof.Tracker(dof.FilterParams(gate_m=1.0))
        predicted = np.array([[0.0, 0.0], [2.0, 0.0], [10.0, 0.0]])
        centroids = np.array([[2.1, 0.0], [0.3, 0.0], [0.5, 0.0], [20.0, 0.0]])
        pairs = tracker.associate(predicted, centroids)
        self.assertEqual(sorted(pairs), [(0, 1), (1, 0)])

    def test_two_crossing_walkers_keep_their_tracks(self):
        tracker = dof.Tracker(dof.FilterParams())
        ids = None
        for k in range(30):
            t = 0.1 * k
            a = [-3.0 + 1.0 * t, 0.0]
            b = [3.0 - 1.0 * t, 1.2]
            tracks = tracker.update(t, np.array([a, b]))
            if ids is None:
                ids = [tr.id for tr in tracks]
            self.assertEqual([tr.id for tr in tracks], ids)

    def test_a_gap_in_the_scans_widens_the_gate(self):
        tracker = dof.Tracker(dof.FilterParams(gate_m=0.5, gate_growth_mps=1.5))
        first = tracker.update(0.0, np.array([[0.0, 0.0]]))[0]
        # A walker at 1.2 m/s, next seen 0.8 s later: 0.96 m away.
        second = tracker.update(0.8, np.array([[0.96, 0.0]]))[0]
        self.assertIs(first, second)


class DecisionTest(unittest.TestCase):
    def _run(self, path, noise=0.05, scans=40, dt=0.1):
        tracker = dof.Tracker(dof.FilterParams())
        rng = np.random.default_rng(1)
        track = None
        for k in range(scans):
            centroid = np.asarray(path(k * dt)) + rng.normal(0.0, noise, 2)
            track = tracker.update(k * dt, centroid[None, :])[0]
        return track

    def test_a_walker_is_dynamic(self):
        track = self._run(lambda t: [0.8 * t, 0.0])
        self.assertTrue(track.dynamic)

    def test_a_static_object_with_jitter_is_not(self):
        self.assertFalse(self._run(lambda t: [5.0, 2.0]).dynamic)

    def test_a_slow_drift_is_not(self):
        self.assertFalse(self._run(lambda t: [0.1 * t, 0.0], scans=30).dynamic)

    def test_a_walker_who_stops_stays_dynamic(self):
        track = self._run(lambda t: [min(t, 2.0), 0.0], scans=60)
        self.assertTrue(track.dynamic)

    def test_not_before_the_minimum_scans(self):
        track = self._run(lambda t: [1.5 * t, 0.0], scans=4)
        self.assertFalse(track.dynamic)


class FilterTest(unittest.TestCase):
    def setUp(self):
        self.map_points = _ground_and_wall()

    def _scan(self, t, rng, with_static=True):
        """Map points plus a walker crossing at 1 m/s and (optionally) a box that is
        not in the map but stands still. The sensor sits at the origin, 1.5 m up."""
        idx = rng.choice(len(self.map_points), 3000, replace=False)
        parts = [self.map_points[idx]]
        walker = _person(-4.0 + 1.0 * t, 3.0, rng)
        parts.append(walker)
        if with_static:
            parts.append(_person(6.0, -4.0, rng))
        world = np.vstack(parts)
        sensor = world - [0.0, 0.0, 1.5]
        n_map = len(idx)
        return (
            sensor,
            slice(n_map, n_map + len(walker)),
            slice(n_map + len(walker), None),
        )

    def _walk(self, params=None):
        core = dof.DynamicObjectFilter(self.map_points, params)
        rng = np.random.default_rng(2)
        eye = np.eye(3)
        position = np.array([0.0, 0.0, 1.5])
        for k in range(30):
            scan, walker, static = self._scan(0.1 * k, rng)
            result = core.process(0.1 * k, scan, eye, position)
        return scan, walker, static, result

    def test_removes_the_walker_and_keeps_the_static_object(self):
        scan, walker, static, result = self._walk()
        removed = ~result.keep
        # Off the map: above the ground voxels and their neighbours.
        high = scan[walker, 2] + 1.5 > 0.6
        self.assertTrue(removed[walker][high].all())
        self.assertGreater(removed[walker].mean(), 0.7)
        self.assertEqual(removed[static].sum(), 0)
        self.assertEqual(removed[: walker.start].sum(), 0)
        self.assertGreaterEqual(result.dynamic_tracks, 1)

    def test_reports_the_walker_as_a_box_and_not_the_static_object(self):
        _, walker, _, result = self._walk()
        self.assertEqual(len(result.detections), 1)
        d = result.detections[0]
        # The walker of the last scan (t = 2.9 s) is at x = -4 + 2.9, y = 3.
        np.testing.assert_allclose(d.center[:2], [-1.1, 3.0], atol=0.3)
        self.assertGreater(d.speed, 0.7)
        self.assertAlmostEqual(d.yaw, 0.0, delta=0.4)  # heading +x
        # The box is its size in x and y, and the points above the near ground in z.
        self.assertTrue(0.3 < d.size[0] < 0.9 and 0.3 < d.size[1] < 0.9)
        self.assertGreater(d.size[2], 0.8)
        self.assertTrue(0.0 < d.score < 1.0)
        # All its points are the walker's.
        self.assertTrue(np.isin(d.points, np.arange(walker.start, walker.stop)).all())

    def test_a_detection_is_reported_only_while_the_track_is_seen(self):
        core = dof.DynamicObjectFilter(self.map_points)
        rng = np.random.default_rng(2)
        eye, position = np.eye(3), np.array([0.0, 0.0, 1.5])
        for k in range(30):
            scan, _, _ = self._scan(0.1 * k, rng, with_static=False)
            result = core.process(0.1 * k, scan, eye, position)
        self.assertEqual(len(result.detections), 1)
        empty = core.process(3.0, scan[:3000], eye, position)  # the map only
        self.assertEqual(len(empty.detections), 0)

    def test_expanded_removal_takes_the_legs_too(self):
        _, walker, static, plain = self._walk()
        _, _, _, expanded = self._walk(dof.FilterParams(expand_removal=True))
        self.assertGreater(
            (~expanded.keep[walker]).mean(), (~plain.keep[walker]).mean() + 0.05
        )
        self.assertGreater((~expanded.keep[walker]).mean(), 0.8)
        self.assertEqual((~expanded.keep[static]).sum(), 0)
        self.assertEqual((~expanded.keep[: walker.start]).sum(), 0)

    def test_the_removal_cap_holds(self):
        params = dof.FilterParams(max_removed_ratio=0.001)
        core = dof.DynamicObjectFilter(self.map_points, params)
        rng = np.random.default_rng(3)
        for k in range(30):
            scan, _, _ = self._scan(0.1 * k, rng, with_static=False)
            result = core.process(0.1 * k, scan, np.eye(3), np.array([0.0, 0.0, 1.5]))
        self.assertEqual(result.removed, 0)
        self.assertEqual(result.status, "capped")

    def test_far_and_near_points_are_ignored(self):
        core = dof.DynamicObjectFilter(self.map_points)
        scan = np.array([[0.3, 0.0, 0.0], [80.0, 0.0, 0.0], [np.nan, 0.0, 0.0]])
        result = core.process(0.0, scan, np.eye(3), np.array([0.0, 0.0, 1.5]))
        self.assertEqual(result.candidates, 0)
        self.assertTrue(result.keep.all())


def _detection(ident, x, y, scans=5):
    """A detection of a 0.3 m blob at (x, y), 1 m high."""
    xyz = np.array([[x - 0.15, y - 0.15, 0.2], [x + 0.15, y + 0.15, 1.2], [x, y, 0.7]])
    centre, size = dof.oriented_box(xyz, 0.0)
    return dof.Detection(
        ident, centre, size, 0.0, 1.0, dof.detection_score(scans), np.arange(3), xyz
    )


class MergeTest(unittest.TestCase):
    def test_fragments_of_one_person_become_one_box(self):
        parts = [_detection(3, 0.0, 0.0, 9), _detection(4, 0.6, 0.0, 2)]
        # The blobs' edges are 0.3 m apart: within the gap, apart without it.
        self.assertEqual(len(dof.merge_detections(parts, 0.0)), 2)
        (merged,) = dof.merge_detections(parts, 0.4)
        self.assertEqual(merged.id, 3)  # the longer-dynamic track's
        self.assertEqual(len(merged.points), 6)
        np.testing.assert_allclose(merged.center[:2], [0.3, 0.0], atol=1e-9)
        self.assertAlmostEqual(merged.size[0], 0.9)
        self.assertAlmostEqual(merged.size[2], 1.0)

    def test_people_apart_stay_apart_and_chains_merge(self):
        apart = [_detection(1, 0.0, 0.0), _detection(2, 2.0, 0.0)]
        self.assertEqual(len(dof.merge_detections(apart, 0.4)), 2)
        chain = [_detection(i, 0.6 * i, 0.0) for i in range(4)]
        self.assertEqual(len(dof.merge_detections(chain, 0.4)), 1)
        self.assertEqual(dof.merge_detections([], 0.4), [])


class BoxTest(unittest.TestCase):
    def test_oriented_box_round_points_heading_along_y(self):
        # A 2 x 1 m footprint along y, 1.5 m high, centred on (5, 3).
        corners = np.array(
            [[4.5, 2.0, 0.2], [5.5, 4.0, 1.7], [4.5, 4.0, 0.9], [5.5, 2.0, 1.0]]
        )
        centre, size = dof.oriented_box(corners, np.pi / 2)
        np.testing.assert_allclose(centre, [5.0, 3.0, 0.95], atol=1e-9)
        np.testing.assert_allclose(size, [2.0, 1.0, 1.5], atol=1e-9)

    def test_score_grows_with_the_scans_a_track_has_been_dynamic(self):
        scores = [dof.detection_score(n) for n in (0, 1, 5, 20)]
        self.assertEqual(scores[0], 0.0)
        self.assertEqual(sorted(scores), scores)
        self.assertTrue(all(0.0 <= v < 1.0 for v in scores))


def _have_vision_msgs():
    try:
        import vision_msgs.msg as vm

        return hasattr(vm.ObjectHypothesisWithPose(), "hypothesis")
    except ImportError:
        return False


@unittest.skipUnless(_have_vision_msgs(), "vision_msgs 4 not installed")
class MessageTest(unittest.TestCase):
    def test_detection_array_follows_the_interface(self):
        from builtin_interfaces.msg import Time

        detection = dof.Detection(
            7,
            np.array([1.0, 2.0, 0.9]),
            np.array([0.6, 0.5, 1.7]),
            np.pi / 2,
            1.2,
            0.8,
            np.arange(3),
        )
        array = dof.build_detection_array([detection], Time(sec=12, nanosec=5), "map")
        self.assertEqual((array.header.stamp.sec, array.header.stamp.nanosec), (12, 5))
        self.assertEqual(array.header.frame_id, "map")
        msg = array.detections[0]
        self.assertEqual(msg.id, "7")
        self.assertEqual(msg.header.frame_id, "map")
        self.assertEqual(
            (msg.bbox.center.position.x, msg.bbox.center.position.z), (1.0, 0.9)
        )
        self.assertAlmostEqual(msg.bbox.center.orientation.z, np.sqrt(0.5))
        self.assertAlmostEqual(msg.bbox.center.orientation.w, np.sqrt(0.5))
        self.assertEqual(
            (msg.bbox.size.x, msg.bbox.size.y, msg.bbox.size.z), (0.6, 0.5, 1.7)
        )
        self.assertEqual(len(msg.results), 1)
        self.assertEqual(msg.results[0].hypothesis.class_id, "dynamic")
        self.assertAlmostEqual(msg.results[0].hypothesis.score, 0.8)

    def test_no_detections_is_an_empty_array_with_the_stamp(self):
        from builtin_interfaces.msg import Time

        array = dof.build_detection_array([], Time(sec=3), "map")
        self.assertEqual(len(array.detections), 0)
        self.assertEqual(array.header.stamp.sec, 3)


class ArgsTest(unittest.TestCase):
    def test_every_parameter_is_an_option(self):
        args = dof.parse_args(
            ["--input", "a", "--output", "b", "--map", "m.ply", "--off-map-m", "0.4"]
        )
        self.assertEqual((args.input, args.output, args.map_path), ("a", "b", "m.ply"))
        self.assertEqual(args.mode, "detect")
        params = dof.params_from_args(args)
        self.assertEqual(params.off_map_m, 0.4)
        self.assertEqual(params.min_track_scans, dof.FilterParams().min_track_scans)


if __name__ == "__main__":
    unittest.main()
