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


class SplitTest(unittest.TestCase):
    PARAMS = (0.1, 0.15, 0.7)  # cell, sigma, saddle ratio: the defaults

    def _groups(self, xy):
        labels = dof.cluster_cells(xy, 0.3)
        self.assertEqual(len(set(labels)), 1)  # one cluster before the split
        return dof.split_clusters(xy, labels, *self.PARAMS)

    def test_two_people_side_by_side_are_two(self):
        rng = np.random.default_rng(1)
        a = rng.normal(0.0, 0.13, (80, 2))
        b = rng.normal(0.0, 0.13, (80, 2)) + np.array([0.7, 0.0])
        labels = self._groups(np.vstack([a, b]))
        main_a = np.bincount(labels[:80]).argmax()
        main_b = np.bincount(labels[80:]).argmax()
        self.assertNotEqual(main_a, main_b)
        self.assertGreater((labels[:80] == main_a).mean(), 0.9)
        self.assertGreater((labels[80:] == main_b).mean(), 0.9)

    def test_one_person_stays_one(self):
        rng = np.random.default_rng(2)
        self.assertEqual(len(set(self._groups(rng.normal(0.0, 0.13, (80, 2))))), 1)

    def test_clusters_are_never_joined_and_zero_splits_nothing(self):
        xy = np.array([[0.0, 0.0], [0.05, 0.0], [0.35, 0.0]])
        labels = np.array([0, 0, 1])
        split = dof.split_clusters(xy, labels, *self.PARAMS)
        self.assertNotEqual(split[1], split[2])
        same = dof.split_clusters(xy, labels, 0.1, 0.15, 0.0)
        np.testing.assert_array_equal(same, labels)
        empty = dof.split_clusters(np.zeros((0, 2)), labels[:0], *self.PARAMS)
        self.assertEqual(len(empty), 0)


class SteadyMotionTest(unittest.TestCase):
    def test_a_walk_is_steady_and_jitter_is_not(self):
        rng = np.random.default_rng(3)
        t = np.arange(0.0, 2.0, 0.1)
        noise = rng.normal(0.0, 0.1, (20, 2))
        walk = [(s, np.array([1.0 * s, 0.0]) + e) for s, e in zip(t, noise)]
        still = list(zip(t, noise))
        speed, ratio, span = dof.steady_motion(walk, 2.0)
        self.assertAlmostEqual(speed, 1.0, delta=0.2)
        self.assertGreater(ratio, 10.0)
        self.assertAlmostEqual(span, 1.9)
        self.assertLess(dof.steady_motion(still, 2.0)[1], 4.0)

    def test_too_little_history(self):
        self.assertEqual(
            dof.steady_motion([(0.0, np.zeros(2)), (0.1, np.ones(2))], 2.0),
            (0.0, 0.0, 0.0),
        )


class BackgroundTest(unittest.TestCase):
    def test_structure_becomes_static_and_a_walker_does_not(self):
        background = dof.Background(dof.FilterParams())
        wall = np.array([[5.1, 0.1, 1.1]])
        for k in range(40):
            walker = np.array([[0.1 * k, 3.1, 1.1]])
            static = background.update(0.1 * k, np.vstack([wall, walker]))
            self.assertFalse(static[1])
            if k == 5:
                self.assertFalse(static[0])
        self.assertTrue(static[0])

    def test_what_left_is_forgotten(self):
        background = dof.Background(dof.FilterParams())
        wall = np.array([[5.1, 0.1, 1.1]])
        for k in range(40):
            background.update(0.1 * k, wall)
        for k in range(40, 120):
            background.update(0.1 * k, wall[:0])
        self.assertFalse(background.update(12.0, wall)[0])
        self.assertEqual(len(background.keys), 1)


class CanopyTest(unittest.TestCase):
    def test_only_what_hangs_over_a_gap_goes(self):
        person = [0.3, 0.6, 0.9, 1.2, 1.5]
        for heights, kept in (
            ([*person, 2.6, 2.8], 5),
            (person, 5),
            ([0.5, 0.8, 1.1, 1.4, 1.7, 2.0, 2.3, 2.6, 2.9], 9),  # a truck's side
            ([2.5, 2.8], 2),
        ):
            keep = dof.under_canopy(np.array(heights), 2.1, 0.4)
            self.assertEqual(int(keep.sum()), kept)


class ScenesTest(unittest.TestCase):
    """Whole scans, the sensor 1.5 m over the origin."""

    @classmethod
    def setUpClass(cls):
        cls.map = _ground_and_wall()

    def _run(self, scene, scans=30):
        """The detections of the last scan; SCENE(k) gives scan K's points."""
        detector = dof.DynamicObjectFilter(self.map)
        position = np.array([0.0, 0.0, 1.5])
        for k in range(scans):
            result = detector.process(0.1 * k, scene(k) - position, np.eye(3), position)
        return result.detections

    def test_two_people_walking_together_are_two_boxes(self):
        rng = np.random.default_rng(4)
        found = self._run(
            lambda k: np.vstack(
                [
                    _person(0.1 * k, 5.0, rng, 80),
                    _person(0.1 * k, 5.9, rng, 80),
                ]
            )
        )
        self.assertEqual(len(found), 2)
        y = sorted(d.center[1] for d in found)
        np.testing.assert_allclose(y, [5.0, 5.9], atol=0.15)

    def test_branches_over_a_walker_are_not_in_the_box(self):
        rng = np.random.default_rng(7)

        def scene(k):
            branch = rng.uniform([-0.4, -0.4, 2.6], [0.4, 0.4, 3.6], (40, 3))
            x = 0.1 * k
            return np.vstack([_person(x, 5.0, rng), branch + np.array([x, 5.0, 0.0])])

        found = self._run(scene)
        self.assertEqual(len(found), 1)
        self.assertLess(found[0].center[2] + 0.5 * found[0].size[2], 1.8)

    def test_a_walking_group_is_not_a_vehicle(self):
        # People 1.2 m apart in a line, joined by one more at its front every scan:
        # the middle of the group runs ahead at several m/s, the people walk.
        rng = np.random.default_rng(8)

        def scene(k):
            n = 2 + k // 4
            return np.vstack(
                [_person(0.1 * k + 1.2 * i - 5.0, 5.0, rng, 40) for i in range(n)]
            )

        for scans in (20, 24, 28):
            for found in self._run(scene, scans):
                self.assertLess(np.hypot(*found.size[:2]), 1.5)

    def test_a_fast_sparse_car_is_one_box(self):
        rng = np.random.default_rng(5)

        def car(k):
            n = 30
            x = 1.0 * k - 15.0 + rng.uniform(-2.2, 2.2, n)
            return np.stack([x, np.full(n, 8.0), rng.uniform(0.4, 1.4, n)], axis=1)

        found = self._run(car, 25)
        self.assertEqual(len(found), 1)
        self.assertGreater(found[0].size[0], 3.0)
        self.assertAlmostEqual(found[0].speed, 10.0, delta=2.0)

    def test_unmapped_structure_is_not_a_mover_but_a_walker_there_is(self):
        rng = np.random.default_rng(6)

        def scene(k):
            n = 60  # a bush 30 m outside the map's ground
            bush = np.array([26.0, 3.0, 1.0]) + rng.normal(0.0, 0.4, (n, 3))
            return np.vstack([bush, _person(27.0, -8.0 + 0.1 * k, rng)])

        found = self._run(scene, 40)
        self.assertEqual(len(found), 1)
        self.assertAlmostEqual(found[0].center[1], -4.1, delta=0.4)


if __name__ == "__main__":
    unittest.main()
