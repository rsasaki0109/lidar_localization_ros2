#!/usr/bin/env python3

import math
import os
import sys
import tempfile
import threading
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np
import pytest
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import global_localization_query as glq


def write_occupancy_map(directory: Path) -> Path:
    # 60x60 grid at 0.5 m; an L-shaped wall pattern with a distinctive corner.
    grid = np.zeros((60, 60), dtype=bool)
    grid[20, 10:50] = True
    grid[20:55, 10] = True
    grid[40, 25:45] = True
    # PGM rows are top-down; the loader flips them back up.
    pixels = np.where(np.flipud(grid), 0, 254).astype(np.uint8)
    image_path = directory / "map.pgm"
    Image.fromarray(pixels, mode="L").save(image_path)
    yaml_path = directory / "map.yaml"
    yaml_path.write_text(
        'image: "map.pgm"\n'
        "resolution: 0.5\n"
        "origin: [-10.0, -5.0, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.196\n"
    )
    return yaml_path


def make_scan(grid_yaml: Path, true_x: float, true_y: float, true_yaw: float):
    # Sample world points on the walls near the true pose and express them in
    # the scan frame, inside the z band and outside the min-range filter.
    engine_map = glq.bbs_engine.load_occupancy_map(grid_yaml)
    occupied = np.argwhere(engine_map.occupied)
    world_x = engine_map.origin_x_m + (occupied[:, 1] + 0.5) * engine_map.resolution_m
    world_y = engine_map.origin_y_m + (occupied[:, 0] + 0.5) * engine_map.resolution_m
    near = (np.abs(world_x - true_x) < 15.0) & (np.abs(world_y - true_y) < 15.0)
    world = np.stack([world_x[near], world_y[near]], axis=1)

    c = math.cos(-true_yaw)
    s = math.sin(-true_yaw)
    dx = world[:, 0] - true_x
    dy = world[:, 1] - true_y
    scan_x = c * dx - s * dy
    scan_y = s * dx + c * dy
    keep = np.hypot(scan_x, scan_y) >= 1.5
    points = np.stack(
        [scan_x[keep], scan_y[keep], np.full(int(keep.sum()), 1.0)], axis=1
    )
    clutter = np.array([[0.1, 0.0, 1.0], [3.0, 1.0, 9.0], [2.0, -1.0, -3.0]])
    return np.vstack([points, clutter])


def test_query_recovers_known_pose():
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        true_x, true_y, true_yaw = -1.0, 7.0, math.radians(30.0)
        config = glq.GlobalLocalizationConfig(
            angular_resolution_rad=math.radians(15.0),
            max_candidates=8,
            min_range_m=1.0,
        )
        engine = glq.GlobalLocalizationEngine(config, occupancy_yaml=yaml_path)
        result = engine.query(make_scan(yaml_path, true_x, true_y, true_yaw))

        assert result.candidates, "expected at least one candidate"
        assert len(result.candidates) <= 8
        top = result.candidates[0]
        assert math.hypot(top.x_m - true_x, top.y_m - true_y) <= 1.0, (top.x_m, top.y_m)
        yaw_error = abs(glq.bbs_engine.normalize_angle_rad(top.yaw_rad - true_yaw))
        assert yaw_error <= math.radians(15.0) + 1.0e-9, yaw_error
        scores = [candidate.score for candidate in result.candidates]
        assert scores == sorted(scores, reverse=True)


def test_query_handles_empty_scan():
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        engine = glq.GlobalLocalizationEngine(
            glq.GlobalLocalizationConfig(), occupancy_yaml=yaml_path
        )
        result = engine.query(np.empty((0, 3), dtype=np.float64))
        assert result.candidates == []
        assert result.scan_point_count == 0


def test_the_2d_search_drops_points_beyond_the_range():
    # Points beyond what the map covers: with them the right place scores no better.
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        true_x, true_y, true_yaw = -1.0, 7.0, math.radians(30.0)
        scan = make_scan(yaml_path, true_x, true_y, true_yaw)
        angle = np.linspace(-math.pi, math.pi, len(scan), endpoint=False)
        far = 200.0 * np.stack([np.cos(angle), np.sin(angle), 0.0 * angle], axis=1)
        far[:, 2] = 1.0

        def query(max_range_m):
            config = glq.GlobalLocalizationConfig(
                angular_resolution_rad=math.radians(15.0),
                max_candidates=8,
                max_range_m=max_range_m,
            )
            engine = glq.GlobalLocalizationEngine(config, occupancy_yaml=yaml_path)
            return engine.query(np.vstack([scan, far]))

        assert query(0.0).candidates[0].score < 0.7
        result = query(100.0)
        top = result.candidates[0]
        assert top.score > 0.9, top.score
        assert math.hypot(top.x_m - true_x, top.y_m - true_y) <= 1.0, (top.x_m, top.y_m)


def test_sparse_height_band_is_searched_again_from_the_sensor_plane():
    # A sensor low above the ground: the walls show up below the default band
    # (0.5-5 m above the sensor), so the band holds almost nothing.
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        true_x, true_y, true_yaw = -1.0, 7.0, math.radians(30.0)
        scan = make_scan(yaml_path, true_x, true_y, true_yaw)
        low = scan.copy()
        low[:-3, 2] = 0.2

        def query(points, min_points):
            config = glq.GlobalLocalizationConfig(
                angular_resolution_rad=math.radians(15.0),
                max_candidates=8,
                sparse_band_min_points=min_points,
            )
            engine = glq.GlobalLocalizationEngine(config, occupancy_yaml=yaml_path)
            return engine.query(points)

        assert query(low, 0).candidates == []
        result = query(low, 20)
        assert result.sparse_band_search
        top = result.candidates[0]
        assert math.hypot(top.x_m - true_x, top.y_m - true_y) <= 1.0, (top.x_m, top.y_m)
        # A band with enough points is searched as configured.
        assert not query(scan, 20).sparse_band_search


def test_threaded_cpp_search_returns_the_python_candidates():
    try:
        glq._append_module_dirs("bbs_cpp")
        import bbs_cpp  # noqa: F401
    except ImportError:
        print("skipping: bbs_cpp is not built")
        return
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        scan = make_scan(yaml_path, -1.0, 7.0, math.radians(30.0))

        def candidates(**overrides):
            config = glq.GlobalLocalizationConfig(
                angular_resolution_rad=math.radians(15.0),
                max_candidates=8,
                min_range_m=1.0,
                **overrides,
            )
            engine = glq.GlobalLocalizationEngine(config, occupancy_yaml=yaml_path)
            return [
                (c.x_m, c.y_m, c.yaw_rad, c.hit_count)
                for c in engine.query(scan).candidates
            ]

        expected = candidates()
        assert expected
        assert candidates(use_cpp_backend=True, bbs_num_threads=4) == expected


def test_cpp_engine_keeps_the_map_pyramid_between_queries():
    try:
        glq._append_module_dirs("bbs_cpp")
        import bbs_cpp  # noqa: F401
    except ImportError:
        print("skipping: bbs_cpp is not built")
        return
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        scans = [
            make_scan(yaml_path, -1.0, 7.0, math.radians(30.0)),
            make_scan(yaml_path, 2.0, 5.0, math.radians(-45.0)),
        ]

        def engine(use_cpp_backend):
            config = glq.GlobalLocalizationConfig(
                angular_resolution_rad=math.radians(15.0),
                max_candidates=8,
                min_range_m=1.0,
                use_cpp_backend=use_cpp_backend,
            )
            return glq.GlobalLocalizationEngine(config, occupancy_yaml=yaml_path)

        def candidates(from_engine, scan):
            return [
                (c.x_m, c.y_m, c.yaw_rad, c.hit_count, c.score)
                for c in from_engine.query(scan).candidates
            ]

        cpp, python = engine(True), engine(False)

        def rebuilt(*args, **kwargs):
            raise AssertionError("the pyramid was built again")

        cpp._search = rebuilt
        for scan in (scans[0], scans[1], scans[0]):
            expected = candidates(python, scan)
            assert expected
            assert candidates(cpp, scan) == expected


def test_near_query_searches_only_around_the_given_position():
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        true_x, true_y, true_yaw = -1.0, 7.0, math.radians(30.0)
        for turned_deg in (0.0, 90.0):
            text = yaml_path.read_text().replace("-5.0, 0.0]", "-5.0, %r]")
            turned = Path(tmp) / f"map_{turned_deg:.0f}.yaml"
            turned.write_text(text % math.radians(turned_deg))
            # The same place in the frame of the turned map.
            c = round(math.cos(math.radians(turned_deg)))
            s = round(math.sin(math.radians(turned_deg)))
            gx, gy = true_x + 10.0, true_y + 5.0
            x, y = -10.0 + c * gx - s * gy, -5.0 + s * gx + c * gy
            engine = glq.GlobalLocalizationEngine(
                glq.GlobalLocalizationConfig(
                    angular_resolution_rad=math.radians(15.0),
                    max_candidates=8,
                    near_search_radius_m=14.0,
                ),
                occupancy_yaml=turned,
            )
            scan = make_scan(yaml_path, true_x, true_y, true_yaw)
            candidates = engine.query_near(scan, x + 2.0, y - 2.0).candidates
            top = candidates[0]
            assert math.hypot(top.x_m - x, top.y_m - y) <= 1.0, (top.x_m, top.y_m)
            for candidate in candidates:
                assert abs(candidate.x_m - x - 2.0) <= 14.5
                assert abs(candidate.y_m - y + 2.0) <= 14.5
            # Around another place it answers from there; off the map, nothing.
            far = engine.query_near(scan, x - s * 18.0, y + c * 18.0).candidates
            assert all(math.hypot(a.x_m - x, a.y_m - y) > 3.0 for a in far)
            assert engine.query_near(scan, x + 500.0, y) is None
            # A smaller half-width than the configured one leaves the place out.
            closer = engine.query_near(scan, x + 8.0, y - 8.0, 3.0).candidates
            assert all(math.hypot(c.x_m - x, c.y_m - y) > 1.0 for c in closer)
            # The map-wide search still covers the whole map.
            whole = engine.query(scan).candidates[0]
            assert math.hypot(whole.x_m - x, whole.y_m - y) <= 1.0


def test_near_search_adds_places_apart_from_a_stretch_that_looks_alike():
    def at(x, score):
        return glq.GlobalLocalizationCandidate(
            x_m=x,
            y_m=0.0,
            z_m=0.0,
            yaw_rad=0.0,
            score=score,
            hit_count=0,
            point_count=1,
            bbs_score=score,
        )

    # Six places along one stretch score better than the ones 200 m away.
    found = [at(3.0 * i, 0.4 - 0.01 * i) for i in range(6)]
    found += [at(-200.0 - i, 0.3 - 0.01 * i) for i in range(4)]
    kept = glq.add_places_apart(found, 4, 3, 20.0)
    # The best four stay, similar or not; the rest of the stretch is passed over.
    assert [c.x_m for c in kept] == [0.0, 3.0, 6.0, 9.0, -200.0, -201.0]
    assert glq.add_places_apart(found[:3], 4, 3, 20.0) == found[:3]


def test_near_search_registers_the_best_candidates_and_some_apart():
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        engine = glq.GlobalLocalizationEngine(
            glq.GlobalLocalizationConfig(
                angular_resolution_rad=math.radians(15.0),
                near_search_angular_resolution_rad=math.radians(15.0),
                max_candidates=6,
                nms_radius_m=0.5,
                near_search_radius_m=14.0,
            ),
            occupancy_yaml=yaml_path,
        )
        scan = make_scan(yaml_path, -1.0, 7.0, math.radians(30.0))
        # The whole small map is one stretch: nothing is added.
        near = engine.query_near(scan, 1.0, 5.0).candidates
        assert len(near) == 6
        with mock.patch.object(glq, "NEAR_STRETCH_M", 1.0):
            apart = engine.query_near(scan, 1.0, 5.0).candidates
        assert len(apart) == 9
        assert apart[:6] == near
        assert math.hypot(near[0].x_m + 1.0, near[0].y_m - 7.0) <= 1.0
        assert len(engine.query(scan).candidates) == 6


def test_near_search_needs_a_grid():
    with tempfile.TemporaryDirectory() as tmp:
        reference = Path(tmp) / "reference.csv"
        row = dict.fromkeys(("position_x", "position_y", "position_z"), "0.0")
        row.update(dict.fromkeys(("orientation_x", "orientation_y"), "0.0"))
        row.update(stamp_sec="1.0", orientation_z="0.0", orientation_w="1.0")
        _write_reference_csv(reference, [row])
        config = glq.GlobalLocalizationConfig(
            candidate_source="route_crop",
            reference_csv=str(reference),
            near_search_radius_m=50.0,
        )
        try:
            glq.GlobalLocalizationEngine(config)
        except ValueError as exc:
            assert "near_search_radius_m" in str(exc)
        else:
            raise AssertionError("near_search_radius_m without a grid was accepted")


def test_near_search_retry_must_be_closer():
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        for near_m, retry_m, valid in ((50.0, 40.0, True), (50.0, 50.0, False)):
            config = glq.GlobalLocalizationConfig(
                near_search_radius_m=near_m, near_search_retry_radius_m=retry_m
            )
            try:
                glq.GlobalLocalizationEngine(config, occupancy_yaml=yaml_path)
            except ValueError as exc:
                assert not valid and "near_search_retry_radius_m" in str(exc)
            else:
                assert valid


def test_trusted_pose_stays_where_the_localizer_was_last_on_the_map():
    trusted = glq.TrustedPose(min_inlier_ratio=0.5, samples=3)
    for i in range(2):
        trusted.observe_pose(float(i), 10.0 + i, 0.0)
        trusted.observe_alignment(float(i), True, 0.8)
    assert trusted.pose is None
    trusted.observe_pose(2.0, 12.0, 0.0)
    # A wrong /initialpose heard before the scan ahead of it was reported.
    trusted.observe_pose(2.1, 500.0, 500.0)
    trusted.observe_alignment(2.0, True, 0.8)
    assert trusted.pose == (2.0, 12.0, 0.0)
    # Accepted off the map, rejected, or without a ratio: the pose is not trusted.
    for i, (accepted, ratio) in enumerate(
        [(True, 0.3), (False, 0.9), (True, math.nan), (True, 0.8), (True, 0.8)]
    ):
        trusted.observe_pose(3.0 + i, 600.0, 0.0)
        trusted.observe_alignment(3.0 + i, accepted, ratio)
        assert trusted.pose == (2.0, 12.0, 0.0)
    trusted.observe_alignment(8.0, True, 0.8)
    assert trusted.pose == (7.0, 600.0, 0.0)


def test_trusted_pose_waits_for_the_check_of_a_reset():
    trusted = glq.TrustedPose(min_inlier_ratio=0.5, samples=2)

    def drive(start, stop, x):
        for i in range(start, stop):
            trusted.observe_pose(float(i), x + i, 0.0)
            trusted.observe_alignment(float(i), True, 0.8)

    drive(0, 5, 0.0)
    # Reset to a look-alike after scan 4. Heard late: it was tracked there already.
    drive(5, 8, 500.0)
    assert trusted.pose == (7.0, 507.0, 0.0)
    trusted.hold(4.0)
    assert trusted.pose == (4.0, 4.0, 0.0)
    drive(8, 12, 500.0)
    trusted.hold(4.0)  # said again every tick
    assert trusted.pose == (4.0, 4.0, 0.0)
    # Confirmed: the next good scan moves it on, without a new row of them.
    trusted.release()
    assert trusted.pose == (4.0, 4.0, 0.0)
    drive(12, 13, 500.0)
    assert trusted.pose == (12.0, 512.0, 0.0)
    # Without the time of the reset it stays where it is.
    trusted.hold(None)
    drive(13, 15, 900.0)
    assert trusted.pose == (12.0, 512.0, 0.0)

    # Nothing was trusted before the reset.
    fresh = trusted = glq.TrustedPose(min_inlier_ratio=0.5, samples=2)
    drive(5, 8, 500.0)
    fresh.hold(4.0)
    assert fresh.pose is None

    # The localizer answers a reset with a pose stamped as the older searched scan.
    trusted = glq.TrustedPose(min_inlier_ratio=0.5, samples=2)
    drive(0, 5, 0.0)
    trusted.observe_pose(5.0, 5.0, 0.0)
    trusted.observe_pose(2.0, 500.0, 0.0)
    trusted.observe_alignment(5.0, True, 0.8)
    assert trusted.pose == (5.0, 5.0, 0.0)


def test_bbs_cpp_search_path_includes_installed_lib_dir():
    with tempfile.TemporaryDirectory() as tmp:
        prefix = Path(tmp) / "install"
        module_dir = prefix / "lib" / "lidar_localization_ros2"
        module_dir.mkdir(parents=True)
        old_ament = os.environ.get("AMENT_PREFIX_PATH")
        old_path = list(sys.path)
        try:
            os.environ["AMENT_PREFIX_PATH"] = str(prefix)
            glq._append_module_dirs("bbs_cpp")
            assert str(module_dir) in sys.path
        finally:
            if old_ament is None:
                os.environ.pop("AMENT_PREFIX_PATH", None)
            else:
                os.environ["AMENT_PREFIX_PATH"] = old_ament
            sys.path[:] = old_path


class _FakeScoreResult:
    def __init__(
        self, fitness, converged, refined_x, refined_y, refined_z, refined_yaw
    ):
        self.fitness = fitness
        self.converged = converged
        self.refined_x = refined_x
        self.refined_y = refined_y
        self.refined_z = refined_z
        self.refined_yaw = refined_yaw
        self.target_point_count = 1000
        self.source_point_count = 512


class _FakeRegistrationScorer:
    def __init__(self, results):
        self._results = results

    def score_candidates(self, scan_xyz, poses):
        return [self._results[tuple(pose)] for pose in poses]


def test_score_with_registration_rewrites_converged_candidate_pose():
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        engine = glq.GlobalLocalizationEngine(
            glq.GlobalLocalizationConfig(registration_refine_candidates=True),
            occupancy_yaml=yaml_path,
        )
        engine.registration_scorer = _FakeRegistrationScorer(
            {
                (-13.5, 29.7, 0.0, math.radians(10.0)): _FakeScoreResult(
                    fitness=0.042,
                    converged=True,
                    refined_x=-10.5,
                    refined_y=27.1,
                    refined_z=1.2,
                    refined_yaw=math.radians(12.0),
                ),
                (5.0, 6.0, 0.0, math.radians(20.0)): _FakeScoreResult(
                    fitness=float("inf"),
                    converged=False,
                    refined_x=99.0,
                    refined_y=99.0,
                    refined_z=99.0,
                    refined_yaw=math.radians(99.0),
                ),
            }
        )
        raw_candidates = [
            glq.GlobalLocalizationCandidate(
                x_m=-13.5,
                y_m=29.7,
                z_m=0.0,
                yaw_rad=math.radians(10.0),
                score=0.99,
                hit_count=100,
                point_count=512,
                bbs_score=0.99,
            ),
            glq.GlobalLocalizationCandidate(
                x_m=5.0,
                y_m=6.0,
                z_m=0.0,
                yaw_rad=math.radians(20.0),
                score=0.95,
                hit_count=90,
                point_count=512,
                bbs_score=0.95,
            ),
        ]
        ranked = engine._score_with_registration(
            np.zeros((8, 3), dtype=np.float64), raw_candidates
        )

        assert ranked[0].x_m == -10.5
        assert ranked[0].y_m == 27.1
        assert ranked[0].z_m == 1.2
        assert ranked[0].yaw_rad == math.radians(12.0)
        assert ranked[0].bbs_score == 0.99
        assert ranked[0].registration_fitness == 0.042
        assert ranked[0].registration_refined

        unconverged = next(
            candidate
            for candidate in ranked
            if candidate.x_m == 5.0 and candidate.y_m == 6.0
        )
        assert unconverged.yaw_rad == math.radians(20.0)
        assert unconverged.z_m == 0.0
        assert not unconverged.registration_converged
        assert not unconverged.registration_refined


class _DistanceScorer:
    """Registers the better the closer a candidate is to the true position."""

    def __init__(self, x: float, y: float):
        self.x, self.y = x, y

    def score_candidates(self, points_xyz, poses, *args, **kwargs):
        return [
            _FakeScoreResult(math.hypot(p[0] - self.x, p[1] - self.y), True, *p[:4])
            for p in poses
        ]


def test_a_second_grid_adds_the_places_the_first_one_hides():
    with tempfile.TemporaryDirectory() as tmp:
        clear = write_occupancy_map(Path(tmp))
        true_x, true_y, true_yaw = 6.0, 11.0, math.radians(30.0)
        scan = make_scan(clear, true_x, true_y, true_yaw)
        # Undergrowth: every cell occupied, so any scan matches anywhere.
        dense_dir = Path(tmp) / "dense"
        dense_dir.mkdir()
        dense = write_occupancy_map(dense_dir)
        Image.fromarray(np.zeros((60, 60), dtype=np.uint8), mode="L").save(
            dense_dir / "map.pgm"
        )
        config = glq.GlobalLocalizationConfig(
            angular_resolution_rad=math.radians(15.0),
            max_candidates=4,
            min_range_m=1.0,
            near_search_radius_m=20.0,
        )

        def top_error(result):
            top = result.candidates[0]
            return math.hypot(top.x_m - true_x, top.y_m - true_y)

        one = glq.GlobalLocalizationEngine(config, occupancy_yaml=dense)
        both = glq.GlobalLocalizationEngine(
            config, occupancy_yaml=dense, second_occupancy_yaml=clear
        )
        # Without registration nothing can rank the two grids' answers together.
        assert len(both.query(scan).candidates) <= 4
        for engine in (one, both):
            engine.registration_scorer = _DistanceScorer(true_x, true_y)
        assert top_error(one.query(scan)) > 2.0
        assert top_error(both.query(scan)) < 1.0
        assert top_error(both.query_near(scan, 8.0, 10.0)) < 1.0

        coarse = dense_dir / "coarse.yaml"
        coarse.write_text(dense.read_text().replace("0.5\n", "0.2\n", 1))
        with pytest.raises(ValueError, match="resolution"):
            glq.GlobalLocalizationEngine(
                config, occupancy_yaml=dense, second_occupancy_yaml=coarse
            )


def test_score_with_registration_keeps_raw_pose_by_default():
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        engine = glq.GlobalLocalizationEngine(
            glq.GlobalLocalizationConfig(), occupancy_yaml=yaml_path
        )
        engine.registration_scorer = _FakeRegistrationScorer(
            {
                (-13.5, 29.7, 0.0, math.radians(10.0)): _FakeScoreResult(
                    fitness=0.042,
                    converged=True,
                    refined_x=-10.5,
                    refined_y=27.1,
                    refined_z=1.2,
                    refined_yaw=math.radians(12.0),
                ),
            }
        )
        raw_candidates = [
            glq.GlobalLocalizationCandidate(
                x_m=-13.5,
                y_m=29.7,
                z_m=0.0,
                yaw_rad=math.radians(10.0),
                score=0.99,
                hit_count=100,
                point_count=512,
                bbs_score=0.99,
            ),
        ]
        ranked = engine._score_with_registration(
            np.zeros((8, 3), dtype=np.float64), raw_candidates
        )

        assert ranked[0].x_m == -13.5
        assert ranked[0].y_m == 29.7
        assert ranked[0].yaw_rad == math.radians(10.0)
        # Reported beside it: where the registration converged.
        assert ranked[0].refined_pose == (-10.5, 27.1, 1.2, 0.0, 0.0, math.radians(12))
        assert ranked[0].registration_fitness == 0.042
        assert not ranked[0].registration_refined
        # The 2D cell has no height; report the one registration converged to.
        assert ranked[0].z_m == 1.2


def test_score_with_registration_reports_scoring_height_when_unconverged():
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        engine = glq.GlobalLocalizationEngine(
            glq.GlobalLocalizationConfig(registration_seed_z_m=-11.4),
            occupancy_yaml=yaml_path,
        )
        engine.registration_scorer = _FakeRegistrationScorer(
            {
                (-13.5, 29.7, -11.4, 0.0): _FakeScoreResult(
                    fitness=float("nan"),
                    converged=False,
                    refined_x=99.0,
                    refined_y=99.0,
                    refined_z=99.0,
                    refined_yaw=99.0,
                ),
            }
        )
        raw_candidates = [
            glq.GlobalLocalizationCandidate(
                x_m=-13.5,
                y_m=29.7,
                z_m=0.0,
                yaw_rad=0.0,
                score=0.99,
                hit_count=100,
                point_count=512,
                bbs_score=0.99,
            ),
        ]
        ranked = engine._score_with_registration(
            np.zeros((8, 3), dtype=np.float64), raw_candidates
        )

        assert ranked[0].z_m == -11.4
        assert not ranked[0].registration_converged


def test_resolve_pclomp_search_method_mapping():
    assert glq.resolve_pclomp_search_method("kdtree") == 0
    assert glq.resolve_pclomp_search_method("direct26") == 1
    assert glq.resolve_pclomp_search_method("direct7") == 2
    assert glq.resolve_pclomp_search_method("DIRECT7") == 2
    assert glq.resolve_pclomp_search_method(" direct1 ") == 3

    try:
        glq.resolve_pclomp_search_method("octree")
        raise AssertionError("expected ValueError for an unknown search method")
    except ValueError:
        pass


def test_default_ndt_search_method_preserves_direct7_behavior():
    # The runtime default stays DIRECT7 so the G2 scorer behavior is unchanged
    # until the WP1 A/B explicitly selects KDTREE.
    assert glq.GlobalLocalizationConfig().ndt_search_method == "direct7"


def _write_reference_csv(path: Path, rows):
    import csv

    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=[
                "stamp_sec",
                "position_x",
                "position_y",
                "position_z",
                "orientation_x",
                "orientation_y",
                "orientation_z",
                "orientation_w",
            ],
        )
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def test_route_crop_generates_local_candidates():
    with tempfile.TemporaryDirectory() as tmp:
        reference_csv = Path(tmp) / "reference.csv"
        _write_reference_csv(
            reference_csv,
            [
                {
                    "stamp_sec": "100.0",
                    "position_x": "1.0",
                    "position_y": "2.0",
                    "position_z": "0.5",
                    "orientation_x": "0.0",
                    "orientation_y": "0.0",
                    "orientation_z": "0.0",
                    "orientation_w": "1.0",
                },
                {
                    "stamp_sec": "110.0",
                    "position_x": "11.0",
                    "position_y": "2.0",
                    "position_z": "0.5",
                    "orientation_x": "0.0",
                    "orientation_y": "0.0",
                    "orientation_z": "0.0",
                    "orientation_w": "1.0",
                },
            ],
        )
        config = glq.GlobalLocalizationConfig(
            candidate_source=glq.CANDIDATE_SOURCE_ROUTE_CROP,
            reference_csv=str(reference_csv),
            route_time_radius_sec=20.0,
            route_min_spacing_m=1.0,
            route_max_poses=8,
            route_yaw_offsets_deg="0",
            route_lateral_offsets_m="0",
            route_longitudinal_offsets_m="0",
            max_candidates=8,
        )
        engine = glq.GlobalLocalizationEngine(config)
        scan = np.array([[1.0, 0.0, 1.0], [2.0, 0.5, 1.0]], dtype=np.float64)
        result = engine.query(scan, scan_stamp_sec=105.0)

        assert result.candidate_source == glq.CANDIDATE_SOURCE_ROUTE_CROP
        assert result.candidates
        assert len(result.candidates) <= 8
        for candidate in result.candidates:
            assert math.hypot(candidate.x_m - 1.0, candidate.y_m - 2.0) <= 12.0
            assert math.hypot(candidate.x_m - 11.0, candidate.y_m - 2.0) <= 12.0


def test_route_crop_requires_scan_stamp():
    with tempfile.TemporaryDirectory() as tmp:
        reference_csv = Path(tmp) / "reference.csv"
        _write_reference_csv(
            reference_csv,
            [
                {
                    "stamp_sec": "100.0",
                    "position_x": "1.0",
                    "position_y": "2.0",
                    "position_z": "0.5",
                    "orientation_x": "0.0",
                    "orientation_y": "0.0",
                    "orientation_z": "0.0",
                    "orientation_w": "1.0",
                }
            ],
        )
        config = glq.GlobalLocalizationConfig(
            candidate_source=glq.CANDIDATE_SOURCE_ROUTE_CROP,
            reference_csv=str(reference_csv),
        )
        engine = glq.GlobalLocalizationEngine(config)
        scan = np.array([[1.0, 0.0, 1.0]], dtype=np.float64)
        result = engine.query(scan)

        assert result.candidates == []
        assert result.route_crop_error == "scan_stamp_sec required for route_crop"


def _route_rows(stamps):
    return [
        {
            "stamp_sec": str(stamp),
            "position_x": str(-1.0 + i),
            "position_y": "7.0",
            "position_z": "0.5",
            "orientation_x": "0.0",
            "orientation_y": "0.0",
            "orientation_z": "0.0",
            "orientation_w": "1.0",
        }
        for i, stamp in enumerate(stamps)
    ]


def test_route_crop_reports_scans_from_another_session():
    with tempfile.TemporaryDirectory() as tmp:
        reference_csv = Path(tmp) / "reference.csv"
        _write_reference_csv(reference_csv, _route_rows([100.0, 110.0]))
        config = glq.GlobalLocalizationConfig(
            candidate_source=glq.CANDIDATE_SOURCE_ROUTE_CROP,
            reference_csv=str(reference_csv),
            route_time_radius_sec=20.0,
        )
        engine = glq.GlobalLocalizationEngine(config)
        scan = np.array([[1.0, 0.0, 1.0]], dtype=np.float64)

        result = engine.query(scan, scan_stamp_sec=10_000.0)

        assert result.candidates == []
        assert "outside the reference trajectory" in result.route_crop_error


def test_route_crop_falls_back_to_bbs_outside_the_session():
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        reference_csv = Path(tmp) / "reference.csv"
        _write_reference_csv(reference_csv, _route_rows([100.0, 110.0]))
        config = glq.GlobalLocalizationConfig(
            candidate_source=glq.CANDIDATE_SOURCE_ROUTE_CROP,
            reference_csv=str(reference_csv),
            route_time_radius_sec=20.0,
            route_yaw_offsets_deg="0",
            route_lateral_offsets_m="0",
            route_longitudinal_offsets_m="0",
            angular_resolution_rad=math.radians(15.0),
            max_candidates=8,
            min_range_m=1.0,
        )
        engine = glq.GlobalLocalizationEngine(config, occupancy_yaml=yaml_path)
        true_x, true_y, true_yaw = -1.0, 7.0, math.radians(30.0)
        scan = make_scan(yaml_path, true_x, true_y, true_yaw)

        in_session = engine.query(scan, scan_stamp_sec=105.0)
        new_session = engine.query(scan, scan_stamp_sec=10_000.0)

        assert in_session.candidate_source == glq.CANDIDATE_SOURCE_ROUTE_CROP
        assert new_session.candidate_source == glq.CANDIDATE_SOURCE_BBS
        top = new_session.candidates[0]
        assert math.hypot(top.x_m - true_x, top.y_m - true_y) <= 1.0, (top.x_m, top.y_m)


def test_default_candidate_source_is_bbs():
    assert glq.GlobalLocalizationConfig().candidate_source == glq.CANDIDATE_SOURCE_BBS


def test_query_progress_callback_reports_phases():
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        true_x, true_y, true_yaw = -1.0, 7.0, math.radians(30.0)
        config = glq.GlobalLocalizationConfig(
            angular_resolution_rad=math.radians(15.0),
            max_candidates=8,
            min_range_m=1.0,
        )
        engine = glq.GlobalLocalizationEngine(config, occupancy_yaml=yaml_path)
        phases = []
        result = engine.query(
            make_scan(yaml_path, true_x, true_y, true_yaw),
            progress_callback=lambda phase, done, total: phases.append(phase),
        )
        assert result.candidates, "expected at least one candidate"
        assert "search" in phases
        assert phases[-1] == "done"


def _write_wall_map_pcd(path: Path) -> None:
    # Vertical walls along a 200 m strip, sampled every 0.2 m up to 3 m high.
    rng = np.random.default_rng(7)
    points = []
    for wall_y in (-6.0, 6.0):
        for x in np.arange(-100.0, 100.0, 0.2):
            for z in np.arange(0.0, 3.0, 0.2):
                points.append((x, wall_y + rng.normal(0.0, 0.01), z))
    for wall_x in np.arange(-95.0, 100.0, 15.0):
        for y in np.arange(-6.0, 6.0, 0.2):
            for z in np.arange(0.0, 3.0, 0.2):
                points.append((wall_x + 0.37 * abs(wall_x) % 3.0, y, z))
    lines = [
        "VERSION .7",
        "FIELDS x y z",
        "SIZE 4 4 4",
        "TYPE F F F",
        "COUNT 1 1 1",
        f"WIDTH {len(points)}",
        "HEIGHT 1",
        "VIEWPOINT 0 0 0 1 0 0 0",
        f"POINTS {len(points)}",
        "DATA ascii",
    ]
    lines += [f"{x:.3f} {y:.3f} {z:.3f}" for x, y, z in points]
    path.write_text("\n".join(lines) + "\n")


def _zyx(yaw_deg, pitch_deg, roll_deg):
    y, p, r = np.radians([yaw_deg, pitch_deg, roll_deg])
    rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    return rz @ ry @ rx


def test_level_attitude_levels_an_upside_down_or_tilted_scan():
    roll, pitch, level = glq.level_attitude(_zyx(90.0, 0.0, 180.0))
    assert math.isclose(abs(math.degrees(roll)), 180.0, abs_tol=1e-6)
    assert math.isclose(pitch, 0.0, abs_tol=1e-9)
    # A point above an upside-down sensor has negative z in its own frame.
    assert np.allclose(level @ np.array([1.0, 2.0, -3.0]), [1.0, -2.0, 3.0])

    tilted = _zyx(30.0, 7.0, -4.0)
    roll, pitch, level = glq.level_attitude(tilted)
    assert math.isclose(math.degrees(roll), -4.0, abs_tol=1e-6)
    assert math.isclose(math.degrees(pitch), 7.0, abs_tol=1e-6)
    # Levelling keeps the heading: tilted == Rz(30 deg) @ level.
    assert np.allclose(_zyx(30.0, 0.0, 0.0) @ level, tilted)


def test_base_pose_of_levelled_undoes_the_levelling():
    # The base stands at this attitude; its scan is levelled imperfectly, and the
    # registration finds the rest.
    truth = glq.rotation_from_rpy(-0.05, 0.02, 2.0)
    level_roll, level_pitch = 0.1, -0.03
    levelled = truth @ glq.rotation_from_rpy(level_roll, level_pitch, 0.0).T
    roll, pitch, _ = glq.level_attitude(levelled)
    yaw = math.atan2(levelled[1, 0], levelled[0, 0])
    pose = glq.base_pose_of_levelled(
        (1.0, 2.0, 3.0, roll, pitch, yaw), level_roll, level_pitch
    )
    assert np.allclose(pose, (1.0, 2.0, 3.0, -0.05, 0.02, 2.0))
    assert np.allclose(glq.rotation_from_rpy(*pose[3:]), truth)


def test_quaternion_matrix_matches_the_zyx_rotation():
    # Roll 180 deg about x then yaw 90 deg: q = qz(90) * qx(180).
    s = math.sqrt(0.5)
    assert np.allclose(glq.quaternion_matrix(s, s, 0.0, 0.0), _zyx(90.0, 0.0, 180.0))


class _GroundScorer:
    """Unconverged results; the ground is at z = -10 for x > 0 and unknown elsewhere."""

    def __init__(self):
        self.poses = []

    def ground_z(self, x, y):
        return -10.0 if x > 0.0 else float("nan")

    def score_candidates(self, scan_xyz, poses):
        self.poses.extend(poses)
        return [
            _FakeScoreResult(
                fitness=float("nan"),
                converged=False,
                refined_x=0.0,
                refined_y=0.0,
                refined_z=0.0,
                refined_yaw=0.0,
            )
            for _ in poses
        ]


def test_flat_candidates_are_scored_at_the_ground_plus_the_sensor_height():
    def candidate(x_m, z_m=0.0):
        return glq.GlobalLocalizationCandidate(
            x_m=x_m,
            y_m=0.0,
            z_m=z_m,
            yaw_rad=0.0,
            score=0.9,
            hit_count=100,
            point_count=512,
            bbs_score=0.9,
        )

    candidates = [candidate(5.0), candidate(-5.0), candidate(5.0, z_m=-3.0)]
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        for sensor_height, expected in (
            (1.5, [-8.5, 0.4, -3.0]),
            (-1.0, [0.4, 0.4, -3.0]),
        ):
            engine = glq.GlobalLocalizationEngine(
                glq.GlobalLocalizationConfig(
                    registration_seed_z_m=0.4,
                    registration_sensor_height_m=sensor_height,
                ),
                occupancy_yaml=yaml_path,
            )
            engine.registration_scorer = _GroundScorer()
            ranked = engine._score_with_registration(
                np.zeros((8, 3), dtype=np.float64), candidates
            )
            # A candidate with a height keeps it; without ground, the seed height.
            assert [pose[2] for pose in engine.registration_scorer.poses] == expected
            assert sorted(c.z_m for c in ranked) == sorted(expected)


class _SlopeScorer(_GroundScorer):
    def ground_tilt(self, x, y, yaw):
        return (0.01, -0.1)


def test_candidates_are_registered_also_from_the_slope_when_asked():
    candidate = glq.GlobalLocalizationCandidate(
        x_m=5.0,
        y_m=0.0,
        z_m=0.0,
        yaw_rad=0.3,
        score=0.9,
        hit_count=100,
        point_count=512,
        bbs_score=0.9,
    )
    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = write_occupancy_map(Path(tmp))
        for seed_slope, levelled, scorer, tilt in (
            (False, False, _SlopeScorer(), ()),
            (True, False, _SlopeScorer(), (0.01, -0.1)),
            # A levelled scan has its tilt already.
            (True, True, _SlopeScorer(), ()),
            # A scorer built before this has no ground_tilt.
            (True, False, _GroundScorer(), ()),
        ):
            engine = glq.GlobalLocalizationEngine(
                glq.GlobalLocalizationConfig(
                    registration_sensor_height_m=0.0,
                    registration_seed_slope=seed_slope,
                ),
                occupancy_yaml=yaml_path,
            )
            engine.registration_scorer = scorer
            engine.scan_levelled = levelled
            engine._score_with_registration(
                np.zeros((8, 3), dtype=np.float64), [candidate]
            )
            level = (5.0, 0.0, -10.0, 0.3)
            assert scorer.poses == ([level, (*level, *tilt)] if tilt else [level])


class _StartScorer(_SlopeScorer):
    """FITNESS (level start, tilted start) of a candidate; ends 1 m or 2 m further."""

    def __init__(self, fitness):
        super().__init__()
        self.fitness = fitness

    def score_candidates(self, scan_xyz, poses):
        ends = [(p, self.fitness[len(p) == 6]) for p in poses]
        return [
            _FakeScoreResult(
                fit, math.isfinite(fit), p[0] + len(p) / 2 - 1, p[1], p[2], p[3]
            )
            for p, fit in ends
        ]


def test_the_better_of_the_level_and_the_tilted_start_counts():
    candidate = glq.GlobalLocalizationCandidate(
        x_m=5.0,
        y_m=0.0,
        z_m=0.0,
        yaw_rad=0.3,
        score=0.9,
        hit_count=100,
        point_count=512,
        bbs_score=0.9,
    )
    with tempfile.TemporaryDirectory() as tmp:
        engine = glq.GlobalLocalizationEngine(
            glq.GlobalLocalizationConfig(
                registration_sensor_height_m=0.0, registration_seed_slope=True
            ),
            occupancy_yaml=write_occupancy_map(Path(tmp)),
        )
        for fitness, best, end_x in (
            ((8.0, 0.4), 0.4, 7.0),
            ((0.2, 0.4), 0.2, 6.0),
            ((float("inf"), 0.4), 0.4, 7.0),
            ((0.2, float("inf")), 0.2, 6.0),
        ):
            engine.registration_scorer = _StartScorer(fitness)
            (scored,) = engine._score_with_registration(np.zeros((8, 3)), [candidate])
            assert scored.registration_fitness == best
            assert scored.refined_pose[0] == end_x


class _RestartScorer(_SlopeScorer):
    """Each start ends where it began, with the fitness ENDS gives for its number."""

    def __init__(self, ends):
        super().__init__()
        self.ends = ends

    def score_candidates(self, scan_xyz, poses):
        self.poses.extend(poses)
        return [
            _FakeScoreResult(self.ends.get(i, 5.0), True, x, y, z, yaw)
            for i, (x, y, z, yaw, _, _) in enumerate(poses)
        ]


def test_restarts_change_only_the_refined_pose_of_the_top_candidate():
    def candidate(x_m, fitness):
        return glq.GlobalLocalizationCandidate(
            x_m=x_m,
            y_m=0.0,
            z_m=-10.0,
            yaw_rad=0.0,
            score=0.9,
            hit_count=100,
            point_count=512,
            bbs_score=0.9,
            registration_fitness=fitness,
            registration_converged=True,
            refined_pose=(x_m + 2.0, 0.0, -10.0, 0.0, 0.0, 0.0),
        )

    with tempfile.TemporaryDirectory() as tmp:
        engine = glq.GlobalLocalizationEngine(
            glq.GlobalLocalizationConfig(
                registration_sensor_height_m=0.0,
                registration_seed_slope=True,
                registration_restarts=True,
            ),
            occupancy_yaml=write_occupancy_map(Path(tmp)),
        )
        result = glq.GlobalLocalizationResult(
            candidates=[candidate(5.0, 1.0), candidate(50.0, 3.0)],
            scan_point_count=512,
        )
        # The 27th start fits best but ends 3.5 m from the cell: another place.
        engine.registration_scorer = _RestartScorer({4: 0.3, 9: 0.4, 26: 0.1})
        top, second = engine._restart_registration(np.zeros((8, 3)), result).candidates
        assert len(engine.registration_scorer.poses) == 27
        assert engine.registration_scorer.poses[13] == (
            7.0,
            0.0,
            -10.0,
            0.0,
            0.01,
            -0.1,
        )
        assert top.refined_fitness == 0.3
        assert top.refined_pose[:3] == (5.5, 0.0, -10.0)
        # What the answer is judged by stays.
        assert top.registration_fitness == 1.0 and top.x_m == 5.0
        assert second == result.candidates[1]

        # No restart fits better: nothing changes.
        engine.registration_scorer = _RestartScorer({})
        assert engine._restart_registration(np.zeros((8, 3)), result) == result


def test_registration_scorer_reports_the_ground_height():
    try:
        glq._append_module_dirs("g2_ndt_score")
        import g2_ndt_score
    except ImportError:
        print("skipping: g2_ndt_score is not built")
        return
    with tempfile.TemporaryDirectory() as tmp:
        # A ramp rising 1 m every 10 m, a wall on it, and one stray return 3 m
        # below the ground at the origin.
        points = [
            (x, y, 0.1 * x)
            for x in np.arange(-20.0, 20.0, 0.2)
            for y in np.arange(-5.0, 5.0, 0.2)
        ]
        points += [
            (x, 5.0, 0.1 * x + z)
            for x in np.arange(-20.0, 20.0, 0.2)
            for z in (1.0, 2.0)
        ]
        points.append((0.1, 0.1, -3.0))
        lines = [
            "VERSION .7",
            "FIELDS x y z",
            "SIZE 4 4 4",
            "TYPE F F F",
            "COUNT 1 1 1",
            f"WIDTH {len(points)}",
            "HEIGHT 1",
            "VIEWPOINT 0 0 0 1 0 0 0",
            f"POINTS {len(points)}",
            "DATA ascii",
        ]
        lines += [f"{x:.3f} {y:.3f} {z:.3f}" for x, y, z in points]
        map_path = Path(tmp) / "ramp.pcd"
        map_path.write_text("\n".join(lines) + "\n")
        scorer = g2_ndt_score.MapNdtScorer(str(map_path))

        assert abs(scorer.ground_z(10.5, 0.5) - 1.0) < 0.15
        assert abs(scorer.ground_z(-10.5, 4.5) + 1.1) < 0.15
        assert abs(scorer.ground_z(0.5, 0.5)) < 0.15
        assert math.isnan(scorer.ground_z(500.0, 0.0))

        # Uphill the nose points up (negative pitch), across the slope it leans.
        slope = math.atan(0.1)
        for yaw, expected in (
            (0.0, (0.0, -slope)),
            (math.pi, (0.0, slope)),
            (math.pi / 2.0, (-slope, 0.0)),
        ):
            assert np.allclose(scorer.ground_tilt(8.5, 0.5, yaw), expected, atol=0.01)
        # The stray return does not tilt it, and the wall 1.5 m beside hardly.
        assert np.allclose(scorer.ground_tilt(0.5, 0.5, 0.0), (0.0, -slope), atol=0.01)
        assert np.allclose(scorer.ground_tilt(8.5, 3.5, 0.0), (0.0, -slope), atol=0.03)
        # Level where the map has no ground.
        assert scorer.ground_tilt(500.0, 0.0, 0.0) == (0.0, 0.0)


def test_registration_scorer_shares_map_crops_without_changing_scores():
    try:
        glq._append_module_dirs("g2_ndt_score")
        import g2_ndt_score
    except ImportError:
        print("skipping: g2_ndt_score is not built")
        return
    with tempfile.TemporaryDirectory() as tmp:
        map_path = Path(tmp) / "walls.pcd"
        _write_wall_map_pcd(map_path)
        scorer = g2_ndt_score.MapNdtScorer(
            str(map_path),
            target_voxel_leaf_size=0.2,
            local_map_radius=60.0,
        )
        map_points = np.loadtxt(map_path, skiprows=10)
        sensor = np.array([40.0, 0.0, 0.0])
        offsets = map_points - sensor
        scan = offsets[np.hypot(offsets[:, 0], offsets[:, 1]) < 25.0]
        # Two candidates whose 25 m scan fits one 60 m crop (the second crop alone
        # would reach past the map's end at x = 100), and one far away.
        poses = [(40.0, 0.0, 0.0, 0.0), (48.0, 0.5, 0.0, 0.05), (-40.0, 0.0, 0.0, 0.0)]

        together = scorer.score_candidates(scan, poses)
        alone = [scorer.score_candidate(scan, *pose) for pose in poses]

        assert len(together) == len(alone)
        for shared, single in zip(together, alone):
            assert shared.converged == single.converged
            assert math.isclose(shared.fitness, single.fitness, rel_tol=1e-6)
            assert math.isclose(shared.refined_x, single.refined_x, abs_tol=1e-6)
        assert together[0].fitness < together[2].fitness
        # The near candidate reused the first crop; the far one needed its own.
        assert together[1].target_point_count == together[0].target_point_count
        assert alone[1].target_point_count != alone[0].target_point_count
        assert together[2].target_point_count == alone[2].target_point_count


def test_registration_scorer_reports_the_attitude_it_converged_to():
    try:
        glq._append_module_dirs("g2_ndt_score")
        import g2_ndt_score
    except ImportError:
        print("skipping: g2_ndt_score is not built")
        return
    with tempfile.TemporaryDirectory() as tmp:
        map_path = Path(tmp) / "walls.pcd"
        _write_wall_map_pcd(map_path)
        scorer = g2_ndt_score.MapNdtScorer(
            str(map_path),
            target_voxel_leaf_size=0.2,
            local_map_radius=60.0,
            scan_voxel_leaf_size=0.3,
            transform_epsilon=1.0e-4,
            max_iterations=200,
        )
        offsets = np.loadtxt(map_path, skiprows=10) - np.array([40.0, 0.0, 0.0])
        near = offsets[np.hypot(offsets[:, 0], offsets[:, 1]) < 25.0]
        truth = (math.radians(-3.0), math.radians(1.0), math.radians(2.0))
        scan = near @ glq.rotation_from_rpy(*truth)
        result = scorer.score_candidate(scan, 40.0, 0.0, 0.0, 0.0)
        assert result.converged
        found = (result.refined_roll, result.refined_pitch, result.refined_yaw)
        assert np.allclose(found, truth, atol=math.radians(0.5)), np.degrees(found)


def test_registration_scorer_prepares_the_whole_map_once():
    try:
        glq._append_module_dirs("g2_ndt_score")
        import g2_ndt_score
    except ImportError:
        print("skipping: g2_ndt_score is not built")
        return
    with tempfile.TemporaryDirectory() as tmp:
        map_path = Path(tmp) / "walls.pcd"
        _write_wall_map_pcd(map_path)
        map_points = np.loadtxt(map_path, skiprows=10)
        sensor = np.array([40.0, 0.0, 0.0])
        offsets = map_points - sensor
        scan = offsets[np.hypot(offsets[:, 0], offsets[:, 1]) < 25.0]
        poses = [(40.0, 0.0, 0.0, 0.0), (41.0, 0.5, 0.0, 0.05), (-40.0, 0.0, 0.0, 0.0)]

        # A crop wider than the map holds every map point, as the whole map does.
        cropped = g2_ndt_score.MapNdtScorer(
            str(map_path), target_voxel_leaf_size=0.2, local_map_radius=1000.0
        ).score_candidates(scan, poses)
        whole_map = g2_ndt_score.MapNdtScorer(
            str(map_path), target_voxel_leaf_size=0.2, local_map_radius=0.0
        )
        first = whole_map.score_candidates(scan, poses)
        # A later query reuses the prepared target, and finds the same.
        again = whole_map.score_candidates(scan, poses[::-1])[::-1]
        threaded = g2_ndt_score.MapNdtScorer(
            str(map_path),
            num_threads=4,
            target_voxel_leaf_size=0.2,
            local_map_radius=0.0,
        ).score_candidates(scan, poses)

        assert len(cropped) == len(first) == len(again) == len(threaded)
        for crop, whole, repeat, parallel in zip(cropped, first, again, threaded):
            assert whole.converged == crop.converged
            assert whole.target_point_count == crop.target_point_count
            assert math.isclose(whole.fitness, crop.fitness, rel_tol=1e-6)
            assert math.isclose(whole.refined_x, crop.refined_x, abs_tol=1e-6)
            assert math.isclose(repeat.fitness, whole.fitness, rel_tol=1e-6)
            assert math.isclose(repeat.refined_x, whole.refined_x, abs_tol=1e-6)
            assert math.isclose(parallel.fitness, whole.fitness, rel_tol=1e-4)
            assert math.isclose(parallel.refined_x, whole.refined_x, abs_tol=1e-3)
        assert first[0].fitness < 0.05
        assert first[0].fitness < first[2].fitness


def test_registration_scan_points_drop_returns_beyond_the_range():
    points = np.array(
        [[1.0, 0.0, 0.0], [0.0, 59.0, 10.0], [70.0, 0.0, 0.0], [0.0, 0.0, -80.0]]
    )

    assert glq.registration_scan_points(points, 0.0) is points
    kept = glq.registration_scan_points(points, 60.0)
    np.testing.assert_array_equal(kept, points[:2])


def test_score_with_registration_scores_only_points_within_the_scan_max_range():
    class RecordingScorer:
        def __init__(self):
            self.scans = []

        def score_candidates(self, points_xyz, poses):
            self.scans.append(np.asarray(points_xyz))
            return [
                SimpleNamespace(
                    fitness=0.5,
                    converged=True,
                    refined_x=x,
                    refined_y=y,
                    refined_z=z,
                    refined_yaw=yaw,
                )
                for x, y, z, yaw in poses
            ]

    with tempfile.TemporaryDirectory() as tmp:
        grid_yaml = write_occupancy_map(Path(tmp))
        engine = glq.GlobalLocalizationEngine(
            glq.GlobalLocalizationConfig(ndt_scan_max_range=50.0), grid_yaml
        )
        engine.registration_scorer = RecordingScorer()
        points = np.array([[10.0, 0.0, 1.0], [0.0, -49.0, 0.0], [120.0, 5.0, 2.0]])
        candidate = glq.GlobalLocalizationCandidate(
            x_m=1.0,
            y_m=2.0,
            z_m=0.5,
            yaw_rad=0.0,
            score=0.9,
            hit_count=9,
            point_count=10,
            bbs_score=0.9,
        )

        ranked = engine._score_with_registration(points, [candidate])

        np.testing.assert_array_equal(engine.registration_scorer.scans[0], points[:2])
        assert ranked[0].registration_fitness == 0.5


def test_registration_is_repeated_on_the_near_points_when_no_candidate_is_clear():
    # Koide outdoor_kidnap_a: with points beyond the map the right place fits badly and
    # loses to a wrong one; with those within 30 m it fits 20 times better.
    def run(full, near, retry=30.0):
        """Fitness of the places at x = 0, 100, .. with all and with the near points."""
        calls = []

        class Scorer:
            def score_candidates(self, points_xyz, poses):
                fits = full if len(points_xyz) == 2 else near
                calls.append(len(points_xyz))
                return [
                    SimpleNamespace(
                        fitness=fits[round(x / 100.0)],
                        converged=True,
                        refined_x=x,
                        refined_y=y,
                        refined_z=z,
                        refined_yaw=yaw,
                    )
                    for x, y, z, yaw in poses
                ]

        with tempfile.TemporaryDirectory() as tmp:
            engine = glq.GlobalLocalizationEngine(
                glq.GlobalLocalizationConfig(ndt_scan_retry_range=retry),
                write_occupancy_map(Path(tmp)),
            )
        engine.registration_scorer = Scorer()
        candidates = [
            glq.GlobalLocalizationCandidate(
                x_m=100.0 * i,
                y_m=0.0,
                z_m=0.0,
                yaw_rad=0.0,
                score=0.9,
                hit_count=9,
                point_count=10,
                bbs_score=0.9,
            )
            for i in range(len(full))
        ]
        points = np.array([[10.0, 0.0, 1.0], [60.0, 0.0, 1.0]])
        ranked = engine._score_with_registration(points, candidates)
        return ranked[0].x_m, ranked[0].registration_fitness, calls

    assert run([6.0, 1.8], [0.07, 2.0]) == (0.0, 0.07, [2, 1])
    assert run([6.0, 1.8], [0.07, 2.0], retry=0.0) == (100.0, 1.8, [2])
    # Clear with the whole scan: not asked again.
    assert run([0.2, 1.8], [2.0, 0.07]) == (0.0, 0.2, [2])
    # Not clear within 30 m either, or not a close fit: the first answer stays.
    assert run([6.0, 1.8], [0.07, 0.1]) == (100.0, 1.8, [2, 1])
    assert run([6.0, 1.8], [0.9, 5.0]) == (100.0, 1.8, [2, 1])


def test_the_registration_retry_range_must_be_the_shorter_one():
    with tempfile.TemporaryDirectory() as tmp, pytest.raises(ValueError):
        glq.GlobalLocalizationEngine(
            glq.GlobalLocalizationConfig(
                ndt_scan_max_range=30.0, ndt_scan_retry_range=30.0
            ),
            write_occupancy_map(Path(tmp)),
        )


def test_search_runner_runs_on_the_calling_thread_without_a_nice_value():
    runner = glq.SearchRunner(0)
    assert runner.run(threading.get_ident) == threading.get_ident()
    assert runner.run(lambda a, b=1: a + b, 2, b=3) == 5


def test_search_runner_lowers_only_the_priority_of_its_own_thread():
    if not hasattr(os, "setpriority"):
        return
    before = os.getpriority(os.PRIO_PROCESS, 0)
    runner = glq.SearchRunner(7)
    try:
        thread_id, nice = runner.run(
            lambda: (
                threading.get_ident(),
                os.getpriority(os.PRIO_PROCESS, threading.get_native_id()),
            )
        )
        assert thread_id != threading.get_ident()
        assert nice == max(before, 7)
        assert runner.error is None
        assert os.getpriority(os.PRIO_PROCESS, 0) == before
    finally:
        runner.shutdown()


def test_search_runner_passes_an_error_on_and_stays_usable():
    runner = glq.SearchRunner(3)
    try:
        try:
            runner.run(lambda: 1 / 0)
        except ZeroDivisionError:
            pass
        else:
            raise AssertionError("the search error was swallowed")
        assert runner.run(lambda: "next") == "next"
    finally:
        runner.shutdown()


def test_search_runner_rejects_a_nice_value_out_of_range():
    for nice in (-1, glq.MAX_SEARCH_NICE + 1):
        try:
            glq.SearchRunner(nice)
        except ValueError:
            continue
        raise AssertionError(f"nice {nice} accepted")


def test_lower_thread_priority_reports_why_it_failed():
    assert glq.lower_thread_priority(0) is None
    original = os.setpriority

    def refuse(*args):
        raise PermissionError("no")

    os.setpriority = refuse
    try:
        assert glq.lower_thread_priority(5) == "no"
    finally:
        os.setpriority = original


if __name__ == "__main__":
    test_query_recovers_known_pose()
    test_query_handles_empty_scan()
    test_the_2d_search_drops_points_beyond_the_range()
    test_bbs_cpp_search_path_includes_installed_lib_dir()
    test_score_with_registration_rewrites_converged_candidate_pose()
    test_score_with_registration_keeps_raw_pose_by_default()
    test_resolve_pclomp_search_method_mapping()
    test_default_ndt_search_method_preserves_direct7_behavior()
    test_route_crop_generates_local_candidates()
    test_route_crop_requires_scan_stamp()
    test_route_crop_reports_scans_from_another_session()
    test_route_crop_falls_back_to_bbs_outside_the_session()
    test_default_candidate_source_is_bbs()
    test_query_progress_callback_reports_phases()
    test_registration_scorer_shares_map_crops_without_changing_scores()
    test_registration_scorer_prepares_the_whole_map_once()
    test_registration_scan_points_drop_returns_beyond_the_range()
    test_score_with_registration_scores_only_points_within_the_scan_max_range()
    test_search_runner_runs_on_the_calling_thread_without_a_nice_value()
    test_search_runner_lowers_only_the_priority_of_its_own_thread()
    test_search_runner_passes_an_error_on_and_stays_usable()
    test_search_runner_rejects_a_nice_value_out_of_range()
    test_lower_thread_priority_reports_why_it_failed()
    print("test_global_localization_query: all tests passed")


def _registered(x_m, fitness, end_x_m):
    return glq.GlobalLocalizationCandidate(
        x_m=x_m,
        y_m=0.0,
        z_m=0.0,
        yaw_rad=0.0,
        score=0.9,
        hit_count=100,
        point_count=512,
        bbs_score=0.9,
        registration_fitness=fitness,
        registration_converged=True,
        refined_pose=(end_x_m, 0.0, 0.0, 0.0, 0.0, 0.0),
    )


def test_only_an_answer_that_can_name_a_place_is_refined_by_restarts():
    top = _registered(5.0, 1.0, 5.5)
    cases = (
        ([], False),
        ([top], True),
        ([top, _registered(50.0, 3.0, 50.0)], True),
        ([top, _registered(50.0, 1.9, 50.0)], False),
        ([top, _registered(9.0, 1.1, 9.0)], True),  # the same place
        ([top, _registered(50.0, 1.9, 7.0)], True),  # ends where the top may
        ([_registered(5.0, 6.1, 5.0)], False),  # registers nowhere
        ([_registered(5.0, float("inf"), 5.0)], False),
    )
    with tempfile.TemporaryDirectory() as tmp:
        engine = glq.GlobalLocalizationEngine(
            glq.GlobalLocalizationConfig(registration_score_gate=6.0),
            occupancy_yaml=write_occupancy_map(Path(tmp)),
        )
        for candidates, wanted in cases:
            assert engine._worth_restarting(candidates) is wanted, candidates


def test_rescore_registers_earlier_candidates_with_another_scan():
    with tempfile.TemporaryDirectory() as tmp:
        engine = glq.GlobalLocalizationEngine(
            glq.GlobalLocalizationConfig(),
            occupancy_yaml=write_occupancy_map(Path(tmp)),
        )
        earlier = [_registered(5.0, 0.1, 5.0), _registered(50.0, 3.0, 50.0)]
        assert engine.rescore(np.zeros((8, 3)), earlier) is None  # no registration
        engine.registration_scorer = _RestartScorer({0: 4.0, 1: 0.2})
        engine._registration_seed_tilt = lambda candidate: None
        engine.registration_scorer.score_candidates = lambda scan, poses: [
            _FakeScoreResult({5.0: 4.0, 50.0: 0.2}[p[0]], True, p[0], p[1], p[2], p[3])
            for p in poses
        ]
        result = engine.rescore(np.zeros((8, 3)), earlier)
        assert [c.x_m for c in result.candidates] == [50.0, 5.0]
        assert [c.registration_fitness for c in result.candidates] == [0.2, 4.0]
        assert engine.rescore(np.zeros((8, 3)), []) is None


def test_search_finds_a_place_whose_walls_are_on_the_map_edge():
    # The bound of the search was too low for points in the first cells of the map.
    grid = np.zeros((60, 70), dtype=bool)
    grid[[0, -1], :] = grid[:, [0, -1]] = True
    grid[13, 20] = grid[41, 9] = True
    ys, xs = np.nonzero(grid)
    scan = np.stack([xs - 30, ys - 25], axis=1)[::3].astype(float)
    found = glq.bbs_engine.branch_and_bound_candidates(
        grid, scan, 1.0, math.pi / 2, 4, 1
    )
    assert (found[0].tx_cell, found[0].ty_cell) == (30, 25)
    assert found[0].hit_count == len(scan)
