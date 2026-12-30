#!/usr/bin/env python3
"""tools/benchmark/dynamic_obstacles.py without ROS: ray casting, occlusion, the
obstacle share it reaches, determinism and the scenarios."""

from __future__ import annotations

import math
import struct
import sys
import types
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "benchmark"))

import dynamic_obstacles as dyn


def _straight_trajectory(speed=1.0, seconds=20.0, height=1.0):
    """A sensor driving along +x at SPEED, HEIGHT m over a level ground at z = 0."""
    t = np.arange(0.0, seconds, 0.1)
    rows = np.zeros((len(t), 8))
    rows[:, 0] = 100.0 + t
    rows[:, 1] = speed * t
    rows[:, 3] = height
    rows[:, 7] = 1.0
    return dyn.Trajectory(rows)


def _ring_scan(radius=20.0, height=1.0):
    """A cylinder wall at RADIUS and the ground, seen from the origin HEIGHT m up."""
    az = np.radians(np.arange(-180.0, 180.0, 1.0))
    el = np.radians(np.arange(-15.0, 15.0, 1.0))
    a, e = (g.ravel() for g in np.meshgrid(az, el, indexing="ij"))
    dirs = np.column_stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    wall = radius / np.cos(e)
    ground = np.where(dirs[:, 2] < 0, height / np.maximum(-dirs[:, 2], 1e-9), np.inf)
    return dirs * np.minimum(wall, ground)[:, None]


def test_ray_hits_a_box_at_its_near_face():
    obstacle = dyn.Obstacle("car", 10.0, 0.0, 0.0, 0.0)
    box = dyn.box_in_sensor(obstacle, np.eye(3), np.array([0.0, 0.0, 1.0]))
    dirs = np.array([[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
    distance = dyn.ray_box_distance(dirs, box)
    # The car is 4.5 m long: its near face is 7.75 m ahead.
    assert math.isclose(distance[0], 7.75, abs_tol=1e-5)
    assert np.isinf(distance[1]) and np.isinf(distance[2])


def test_box_reach_bounds_the_box():
    obstacle = dyn.Obstacle("truck", 0.0, 4.0, 0.0, 0.0)
    box = dyn.box_in_sensor(obstacle, np.eye(3), np.array([0.0, 0.0, 2.0]))
    near, far, bottom, top = dyn.box_reach(box)
    # The truck's side is 2.75 m away; its roof is 1 m above the sensor.
    assert math.isclose(near, 2.75, abs_tol=1e-6)
    assert far > 6.0
    assert bottom < 0.0 < top


def test_azimuth_window_wraps_behind_the_sensor():
    obstacle = dyn.Obstacle("car", -10.0, 0.0, 0.0, 0.0)
    box = dyn.box_in_sensor(obstacle, np.eye(3), np.zeros(3))
    window = dyn.azimuth_window(box)
    assert window is not None
    assert dyn.in_window(np.array([math.pi, -math.pi + 0.01]), window).all()
    assert not dyn.in_window(np.array([0.0]), window).any()


def test_render_occludes_and_samples_the_obstacle():
    xyz = _ring_scan()
    obstacle = dyn.Obstacle("truck", 0.0, 5.0, -1.0, 0.0)
    box = dyn.box_in_sensor(obstacle, np.eye(3), np.zeros(3))
    pattern = dyn.RayPattern.parse("rings:-15:15:31:1")
    rendered = dyn.render(
        xyz, [box], pattern, np.random.default_rng(0), None, 0.0, 0.5, 100.0
    )
    hidden = ~rendered.keep
    # Wall points behind the truck are gone, the ones in front of the sensor stay.
    assert hidden.any()
    assert (xyz[hidden, 1] > 0).all()
    assert rendered.keep[(xyz[:, 1] < -1.0)].all()
    # The new points lie on the truck's near side, 3.75 m to the left.
    side = rendered.obstacle_points
    assert len(side) > 50
    assert np.allclose(side[:, 1], 3.75, atol=1e-3)
    assert 0.0 < rendered.fraction < 1.0
    assert rendered.shown == 1


def test_render_adds_obstacles_until_the_share_is_reached():
    xyz = _ring_scan()
    boxes = [
        dyn.box_in_sensor(
            dyn.Obstacle("pedestrian", 3.0 * math.cos(a), 3.0 * math.sin(a), -1.0, 0.0),
            np.eye(3),
            np.zeros(3),
        )
        for a in np.linspace(0.0, 2.0 * math.pi, 24, endpoint=False)
    ]
    pattern = dyn.RayPattern.parse("rings:-15:15:31:1")
    shares = []
    for target in (0.0, 0.05, 0.15, 1.0):
        rendered = dyn.render(
            xyz, boxes, pattern, np.random.default_rng(0), target, 0.0, 0.5, 100.0
        )
        shares.append((rendered.shown, rendered.fraction))
    assert shares[0] == (0, 0.0)
    assert shares[1][1] >= 0.05 and shares[2][1] >= 0.15
    assert shares[1][0] < shares[2][0] < shares[3][0] == 24
    # Counted in 2 m voxels, near obstacles weigh less than their points.
    voxels = dyn.render(
        xyz, boxes, pattern, np.random.default_rng(0), None, 0.0, 0.5, 100.0, 2.0
    )
    assert voxels.fraction < voxels.point_fraction


def test_scenarios_are_deterministic_and_seeded():
    traj = _straight_trajectory(speed=5.0)
    for scenario in dyn.SCENARIOS:
        a = dyn.scenario_obstacles(scenario, 105.0, traj, 7, 1.0)
        b = dyn.scenario_obstacles(scenario, 105.0, traj, 7, 1.0)
        c = dyn.scenario_obstacles(scenario, 105.0, traj, 8, 1.0)
        assert a == b, scenario
        if scenario != "alongside":
            assert a != c, scenario
        assert all(o.ground_z == 0.0 for o in a)


def test_alongside_moves_with_the_sensor_and_crowd_walks():
    traj = _straight_trajectory(speed=5.0)
    first = dyn.scenario_obstacles("alongside", 102.0, traj, 0, 1.0)[0]
    later = dyn.scenario_obstacles("alongside", 104.0, traj, 0, 1.0)[0]
    # Static relative to the sensor: 10 m further after 2 s at 5 m/s.
    assert math.isclose(later.x - first.x, 10.0, abs_tol=1e-6)
    assert math.isclose(first.y, 3.5) and first.kind == "truck"
    walker = dyn.scenario_obstacles("crowd", 102.0, traj, 0, 1.0, count=1)[0]
    step = dyn.scenario_obstacles("crowd", 102.1, traj, 0, 1.0, count=1)[0]
    assert 0.04 <= math.hypot(step.x - walker.x, step.y - walker.y) <= 0.16
    # Parked obstacles do not move.
    assert dyn.scenario_obstacles(
        "parked", 101.0, traj, 0, 1.0
    ) == dyn.scenario_obstacles("parked", 110.0, traj, 0, 1.0)


def test_level_ground_overrides_the_sensor_height():
    traj = _straight_trajectory(height=2.0)
    obstacles = dyn.scenario_obstacles("startup", 100.0, traj, 0, ("z", 0.25))
    assert all(o.ground_z == 0.25 for o in obstacles)


def test_placement_skips_the_sensor_and_map_structure():
    sensor = np.array([0.0, 0.0])
    assert not dyn.placement_ok(dyn.Obstacle("car", 1.0, 0.0, 0.0, 0.0), sensor, None)
    assert dyn.placement_ok(dyn.Obstacle("car", 6.0, 0.0, 0.0, 0.0), sensor, None)
    wall = np.array(
        [[6.0, y, z] for y in np.arange(-3, 3, 0.1) for z in np.arange(0, 3, 0.1)]
    )
    occupancy = dyn.MapOccupancy(wall)
    assert not dyn.placement_ok(
        dyn.Obstacle("car", 6.0, 0.0, 0.0, 0.0), sensor, occupancy
    )
    assert dyn.placement_ok(dyn.Obstacle("car", -6.0, 0.0, 0.0, 0.0), sensor, occupancy)


def test_sensor_height_is_estimated_from_the_ground():
    xyz = _ring_scan(height=1.8)
    assert math.isclose(dyn.estimate_sensor_height(xyz, np.eye(3)), 1.8, abs_tol=0.05)


def test_map_ground_sets_the_sensor_height():
    # Floor at z = 0.5 with a wall rising above it; columns without a map point
    # are not used.
    floor = np.array(
        [[x, y, 0.5] for x in np.arange(-5, 5, 0.2) for y in np.arange(-5, 5, 0.2)]
    )
    wall = np.array([[2.0, y, z] for y in np.arange(-5, 5, 0.2) for z in (1, 2, 3)])
    occupancy = dyn.MapOccupancy(np.vstack([floor, wall]))
    assert math.isclose(occupancy.ground_z(0.0, 0.0), 0.5)
    assert occupancy.ground_z(50.0, 50.0) is None
    # An upright sensor 1.3 m up sees no ground near it; the map gives the height.
    traj = _straight_trajectory(height=1.8)
    args = types.SimpleNamespace(
        pattern="rings:-15:15:31:1",
        sensor_height="auto",
        ground_z=None,
        active=None,
        scenario="crowd",
        seed=0,
        fraction=None,
        obstacle_leaf=0.0,
        min_range=0.5,
        max_range=100.0,
        count_leaf=0.0,
    )
    injector = dyn.Injector(args, traj, occupancy)
    injector.process(100.0, _ring_scan(height=0.3))
    _rotation, position = traj.pose(100.0)
    expected = position[2] - occupancy.ground_z(position[0], position[1])
    assert math.isclose(injector.sensor_height, expected)


def test_trajectory_interpolates_and_reports_heading():
    rows = np.array(
        [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            [1.0, 2.0, 0.0, 0.0, 0.0, 0.0, math.sin(0.25), math.cos(0.25)],
        ]
    )
    traj = dyn.Trajectory(rows)
    _, position = traj.pose(0.5)
    assert np.allclose(position, [1.0, 0.0, 0.0])
    assert math.isclose(traj.heading(1.0), 0.5, abs_tol=1e-9)
    assert traj.covers(0.5) and not traj.covers(5.0)
    assert math.isclose(traj.at_distance(1.5), 1.0)


def test_pattern_parsing():
    rings = dyn.RayPattern.parse("rings:-25:15:128:0.2")
    assert rings.kind == "rings" and rings.rings == 128
    random = dyn.RayPattern.parse("random:-7:52:20000")
    assert random.kind == "random" and random.count == 20000
    rays = random.rays(None, np.random.default_rng(0), 100)
    assert len(rays) == 20000
    assert np.allclose(np.linalg.norm(rays, axis=1), 1.0)
    for bad in ("rings:1:2", "spiral:0:1"):
        try:
            dyn.RayPattern.parse(bad)
        except ValueError:
            continue
        raise AssertionError(bad)


def _cloud(points, extra=b"\x07"):
    """A PointCloud2-like message of float32 x, y, z plus one more byte."""
    step = 13
    data = b"".join(struct.pack("<fff", *p) + extra for p in points)
    fields = [
        types.SimpleNamespace(name=n, offset=4 * i, datatype=7)
        for i, n in enumerate("xyz")
    ]
    return types.SimpleNamespace(
        fields=fields,
        width=len(points),
        height=1,
        point_step=step,
        row_step=step * len(points),
        data=data,
    )


def test_cloud_rows_keep_their_other_fields():
    msg = _cloud([(1.0, 0.0, 0.0), (0.0, 2.0, 0.0), (-3.0, 0.0, 0.0)])
    raw, xyz, fields = dyn.cloud_arrays(msg)
    assert np.allclose(xyz[1], [0.0, 2.0, 0.0])
    keep = np.array([True, False, True])
    rows = dyn.compose_rows(raw, xyz, keep, np.array([[0.0, 5.0, 1.0]]), fields)
    assert rows.shape == (3, 13)
    added = struct.unpack("<fff", rows[2, :12].tobytes())
    assert np.allclose(added, [0.0, 5.0, 1.0])
    # The added point copies the extra byte of the real point nearest in azimuth.
    assert rows[2, 12] == 7


def test_injector_passes_scans_outside_the_trajectory_and_window():
    traj = _straight_trajectory()
    args = types.SimpleNamespace(
        pattern="rings:-15:15:31:1",
        sensor_height="1.0",
        ground_z=None,
        active="5:",
        scenario="alongside",
        seed=0,
        fraction=None,
        obstacle_leaf=0.0,
        min_range=0.5,
        max_range=100.0,
        count_leaf=0.0,
    )
    injector = dyn.Injector(args, traj, None)
    xyz = _ring_scan()
    assert injector.process(50.0, xyz) == (None, [])
    # The window counts from the first scan in the trajectory.
    assert injector.process(103.0, xyz) == (None, [])
    assert injector.process(107.0, xyz) == (None, [])
    rendered, obstacles = injector.process(110.0, xyz)
    assert rendered is not None and rendered.shown == len(obstacles) > 0


def _person(x=5.0, stride=None):
    return dyn.Obstacle("pedestrian", x, 0.0, 0.0, 0.0, 1.7, 1.0, stride)


def test_human_body_is_hit_where_a_person_is_and_not_between_the_legs():
    sensor = np.array([0.0, 0.0, 1.0])
    body = dyn.human_in_sensor(_person(), np.eye(3), sensor)
    box = dyn.box_in_sensor(_person(), np.eye(3), sensor)

    def toward(z):
        d = np.array([[5.0, 0.0, z - 1.0]])
        return d / np.linalg.norm(d, axis=1)[:, None]

    # The torso at 1.1 m and the head at 1.55 m face the sensor 0.1-0.12 m before x = 5.
    for z in (1.1, 1.55):
        t = dyn.shape_distance(toward(z), body)[0]
        assert np.isfinite(t) and 4.8 < t * toward(z)[0, 0] < 5.0
    # Between the legs at 0.3 m a box is hit and the body is not; nor is 1.85 m.
    assert np.isfinite(dyn.shape_distance(toward(0.3), box)[0])
    assert np.isinf(dyn.shape_distance(toward(0.3), body)[0])
    assert np.isinf(dyn.shape_distance(toward(1.85), body)[0])


def test_human_parts_stay_in_the_bound_while_walking():
    signs = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)])
    for stride in (None, 0.0, math.pi / 2, -math.pi / 2):
        body = dyn.human_in_sensor(_person(stride=stride), np.eye(3), np.zeros(3))
        centre, rotation, half = body.bound
        for c, r, h in body.parts:
            corners = c + (signs * h) @ r.T
            local = (corners - centre) @ rotation
            assert (np.abs(local) <= half + 1e-6).all()
    # The legs swing when walking.
    standing = dyn.human_parts(_person())
    walking = dyn.human_parts(_person(stride=math.pi / 2))
    assert not np.allclose(standing[0][0], walking[0][0])


def test_crowd_bodies_are_seeded_and_do_not_move_the_crowd():
    traj = _straight_trajectory()
    a = dyn.scenario_obstacles("crowd", 105.0, traj, 3, 1.0, count=20)
    b = dyn.scenario_obstacles("crowd", 105.0, traj, 3, 1.0, count=20)
    assert a == b
    assert all(1.6 <= o.stature <= 1.8 and 0.9 <= o.build <= 1.1 for o in a)
    assert all(o.stride is not None for o in a)
    assert len({o.stature for o in a}) > 1


def test_render_samples_a_human_body_with_fewer_points_than_its_box():
    xyz = _ring_scan()
    pattern = dyn.RayPattern.parse("rings:-15:15:31:1")
    person = dyn.Obstacle("pedestrian", 0.0, 4.0, -1.0, 0.0, 1.7, 1.0, 0.3)
    counts = []
    for shape in ("box", "human"):
        body = dyn.obstacle_in_sensor(person, np.eye(3), np.zeros(3), shape)
        rendered = dyn.render(
            xyz, [body], pattern, np.random.default_rng(0), None, 0.0, 0.5, 100.0
        )
        assert len(rendered.obstacle_points) > 0
        assert not rendered.keep.all()
        counts.append(len(rendered.obstacle_points))
    assert counts[1] < counts[0]
    # Vehicles keep their box.
    car = dyn.Obstacle("car", 10.0, 0.0, 0.0, 0.0)
    assert not isinstance(
        dyn.obstacle_in_sensor(car, np.eye(3), np.zeros(3), "human"), dyn.Compound
    )


def _street_map():
    """A level street at z = 0 that steps up to 0.5 m at x = 15, with a wall along
    y = 5 and a pillar at (12, -2)."""
    xs, ys = np.meshgrid(np.arange(-30.0, 60.0, 0.3), np.arange(-20.0, 20.0, 0.3))
    ground = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    ground[ground[:, 0] >= 15.0, 2] = 0.5
    wx, wz = np.meshgrid(np.arange(-30.0, 60.0, 0.2), np.arange(0.0, 3.0, 0.2))
    wall = np.column_stack([wx.ravel(), np.full(wx.size, 5.0), wz.ravel()])
    px, py, pz = np.meshgrid(
        np.arange(11.6, 12.4, 0.1), np.arange(-2.4, -1.6, 0.1), np.arange(0.0, 3.0, 0.2)
    )
    pillar = np.column_stack([px.ravel(), py.ravel(), pz.ravel()])
    return dyn.MapOccupancy(np.vstack([ground, wall, pillar]))


def _crowd(seed=4, count=40):
    traj = _straight_trajectory(speed=1.0, seconds=40.0, height=1.3)
    return dyn.PedestrianCrowd(seed, traj, count, _street_map(), 1.3), traj


def test_pedestrians_do_not_depend_on_query_order_or_rate():
    a, traj = _crowd()
    b, _ = _crowd()
    stamps = [traj.start + t for t in np.arange(0.0, 20.0, 0.37)]
    first = [a.obstacles(t) for t in stamps]
    # The other crowd is asked at 10 Hz, then backwards.
    for t in np.arange(traj.start, traj.start + 20.0, 0.1):
        b.obstacles(t)
    second = [b.obstacles(t) for t in reversed(stamps)][::-1]
    assert first == second


def test_pedestrians_do_not_pop_in_or_out_near_the_sensor():
    crowd, traj = _crowd()
    previous = None
    for t in np.arange(traj.start, traj.start + 30.0, 0.1):
        _, sensor = traj.pose(t)
        now = np.array([[o.x, o.y] for o in crowd.obstacles(t)])
        if previous is not None:
            moved = np.hypot(*(now - previous).T)
            near = np.minimum(
                np.hypot(*(now - sensor[:2]).T), np.hypot(*(previous - sensor[:2]).T)
            )
            # Within 12 m nobody moves more than a walking step in 0.1 s.
            assert (moved[near < 12.0] < 0.3).all()
        previous = now


def test_pedestrians_keep_apart_and_clear_of_the_map():
    crowd, traj = _crowd()
    crowd.advance_to(traj.start + 30.0)
    for pos, *_ in crowd.history[::5]:
        diff = pos[:, None, :] - pos[None, :, :]
        dist = np.hypot(diff[..., 0], diff[..., 1])
        np.fill_diagonal(dist, np.inf)
        assert dist.min() > 0.5
        assert not crowd.blocked(pos).any()
    # Nobody walks through the wall at y = 5 (a recycled person may land behind it).
    for (p0, *_), (p1, *_) in zip(crowd.history, crowd.history[1:]):
        walked = np.hypot(*(p1 - p0).T) < 1.0
        assert (np.sign(p0[walked, 1] - 5.0) == np.sign(p1[walked, 1] - 5.0)).all()


def test_pedestrians_stand_on_the_local_ground_and_walk():
    crowd, traj = _crowd()
    occupancy = crowd.occupancy
    people = crowd.obstacles(traj.start + 25.0)
    for o in people:
        expected = occupancy.ground_z(o.x, o.y)
        if expected is None:  # off the map: the ground under the trajectory's start
            expected = crowd.fallback_ground
        assert math.isclose(o.ground_z, expected, abs_tol=0.3)
    assert any(o.ground_z > 0.3 for o in people) and any(
        o.ground_z < 0.2 for o in people
    )
    assert any(o.stride is not None for o in people)
    assert all(1.6 <= o.stature <= 1.8 for o in people)
    # Some walk, some stand; the walkers move 0.5-1.5 m/s at most.
    a = crowd.obstacles(traj.start + 25.0)
    b = crowd.obstacles(traj.start + 26.0)
    speeds = [math.hypot(q.x - p.x, q.y - p.y) for p, q in zip(a, b)]
    walking = [v for v in speeds if v < 3.0]  # not recycled (far away) in between
    assert max(walking) < 1.7 and min(walking) < 0.1 and max(walking) > 0.5


def test_pedestrians_scenario_renders_everyone_and_refuses_a_fraction():
    traj = _straight_trajectory(speed=1.0, seconds=40.0, height=1.3)
    args = types.SimpleNamespace(
        pattern="rings:-15:15:31:1",
        sensor_height="1.3",
        ground_z=None,
        active=None,
        scenario="pedestrians",
        seed=0,
        fraction=None,
        people=20,
        person_shape="human",
        obstacle_leaf=0.0,
        min_range=0.5,
        max_range=100.0,
        count_leaf=0.0,
    )
    injector = dyn.Injector(args, traj, None)
    injector._crowd_thread.join()
    rendered, obstacles = injector.process(110.0, _ring_scan(height=1.3))
    assert len(obstacles) == 20 and rendered.shown == 20
    args.fraction = 0.3
    try:
        dyn.Injector(args, traj, None)
    except ValueError:
        pass
    else:
        raise AssertionError("a fraction with pedestrians must be refused")


# ----------------------------------------------------------------------------------
# A reference trajectory from TF (no ground truth) and the sensor presets


def _growing(rows, upto=None):
    """A GrowingTrajectory fed with ROWS (TUM) up to stamp UPTO."""
    traj = dyn.GrowingTrajectory()
    for row in rows:
        if upto is not None and row[0] > upto:
            break
        assert traj.add(row[0], row[1:4], row[4:8])
    return traj


def _curvy_rows(seconds=40.0):
    t = np.arange(0.0, seconds, 0.1)
    rows = np.zeros((len(t), 8))
    rows[:, 0] = 100.0 + t
    rows[:, 1] = 1.2 * t
    rows[:, 2] = 3.0 * np.sin(t / 6.0)
    rows[:, 3] = 1.3
    yaw = 0.5 * np.cos(t / 6.0)
    rows[:, 6], rows[:, 7] = np.sin(yaw / 2), np.cos(yaw / 2)
    return rows


def test_growing_trajectory_matches_the_full_one_up_to_its_last_pose():
    rows = _curvy_rows()
    full = dyn.Trajectory(rows)
    traj = _growing(rows, upto=110.0)
    assert not traj.complete and full.complete
    assert traj.start == full.start and len(traj) == 101
    for stamp in (100.0, 103.37, 109.99, 110.0):
        r0, p0 = full.pose(stamp)
        r1, p1 = traj.pose(stamp)
        assert np.allclose(r0, r1) and np.allclose(p0, p1)
    assert np.isclose(traj.s[-1], full.s[100])
    # Beyond its last pose it holds it.
    assert np.allclose(traj.pose(115.0)[1], full.pose(110.0)[1])
    # A pose that is not after the last is refused.
    assert not traj.add(110.0, (0, 0, 0), (0, 0, 0, 1))
    assert not traj.add(105.0, (0, 0, 0), (0, 0, 0, 1))
    assert len(traj) == 101


def test_growing_trajectory_with_one_pose_and_its_tum_row():
    traj = dyn.GrowingTrajectory()
    assert not traj.covers(5.0)
    q = np.array([0.0, 0.0, math.sin(0.3), math.cos(0.3)])
    traj.add(5.0, (1.0, 2.0, 3.0), q)
    assert traj.covers(5.0)
    rotation, position = traj.pose(7.0)
    assert np.allclose(position, [1.0, 2.0, 3.0])
    assert math.isclose(traj.heading(5.0), 0.6, abs_tol=1e-9)
    values = [float(v) for v in traj.tum_row().split()]
    assert np.allclose(values, [5.0, 1.0, 2.0, 3.0, *q], atol=1e-6)
    # tum_line writes the same pose from a rotation matrix.
    again = [float(v) for v in dyn.tum_line(5.0, rotation, position).split()]
    assert np.allclose(again, values, atol=1e-6)


def test_online_pedestrians_use_only_poses_already_known():
    rows = _curvy_rows()
    occupancy = _street_map()
    # Fed one pose per scan, as from TF...
    online = dyn.GrowingTrajectory()
    crowd = None
    seen = []
    for row in rows[:250]:
        online.add(row[0], row[1:4], row[4:8])
        if crowd is None:
            crowd = dyn.PedestrianCrowd(3, online, 25, occupancy, 1.3)
        seen.append(crowd.obstacles(row[0] + 0.03))
        # ... no grid step is simulated past the last pose.
        last_step = crowd.t0 + (len(crowd.history) - 1) * crowd.STEP_SEC
        assert last_step <= online.t[-1] + 1e-6
    # The same crowd on the trajectory known to its end gives the same people: later
    # poses never change what was shown (and the run is deterministic).
    known = _growing(rows)
    later = dyn.PedestrianCrowd(3, known, 25, occupancy, 1.3)
    again = [later.obstacles(row[0] + 0.03) for row in rows[:250]]
    assert seen == again
    # The people walk, and are shown one grid step (0.1 s) late: at 120 s where the
    # simulation had them at 119.9 s (grid step 199).
    assert any(o.stride is not None for o in seen[-1])
    shown = np.array([[o.x, o.y] for o in later.obstacles(120.0)])
    assert np.allclose(shown, later.history[199][0], atol=1e-6)


def test_online_scenarios_do_not_look_ahead():
    rows = _curvy_rows()
    for scenario in ("crowd", "crossing", "alongside", "startup"):
        # TF gives the pose at each scan's own stamp.
        for stamp in rows[[0, 42, 177, 250], 0]:
            partial = _growing(rows, upto=stamp)
            full = _growing(rows)
            a = dyn.scenario_obstacles(scenario, stamp, partial, 2, 1.3)
            b = dyn.scenario_obstacles(scenario, stamp, full, 2, 1.3)
            assert a == b, (scenario, stamp)
    # With the whole route known, crowd and crossing look ahead as before.
    full = dyn.Trajectory(rows)
    stamp = rows[42, 0]
    ahead = dyn.scenario_obstacles("crowd", stamp, full, 2, 1.3)
    online = dyn.scenario_obstacles("crowd", stamp, _growing(rows, upto=stamp), 2, 1.3)
    assert ahead != online
    try:
        dyn.scenario_obstacles("parked", stamp, _growing(rows, upto=stamp), 2, 1.3)
    except ValueError:
        pass
    else:
        raise AssertionError("parked needs the whole route")


def _online_args(**overrides):
    args = types.SimpleNamespace(
        pattern="rings:-15:15:31:1",
        sensor_height="1.3",
        ground_z=None,
        active=None,
        scenario="pedestrians",
        seed=0,
        fraction=None,
        people=20,
        person_shape="box",
        obstacle_leaf=0.0,
        min_range=0.5,
        max_range=100.0,
        count_leaf=0.0,
    )
    vars(args).update(overrides)
    return args


def test_injector_on_a_growing_trajectory():
    rows = _curvy_rows()
    traj = dyn.GrowingTrajectory()
    injector = dyn.Injector(_online_args(), traj, None)
    assert injector.crowd is None  # started with the first pose
    xyz = _ring_scan(height=1.3)
    shown = []
    for row in rows[:60:3]:
        traj.add(row[0], row[1:4], row[4:8])
        rendered, obstacles = injector.process(row[0], xyz)
        assert rendered is not None and len(obstacles) == 20
        shown.append(len(rendered.obstacle_points))
    assert injector.crowd.t0 == rows[0, 0] and max(shown) > 0
    for scenario in ("crowd", "crossing", "alongside", "startup"):
        traj = _growing(rows, upto=101.0)
        injector = dyn.Injector(_online_args(scenario=scenario), traj, None)
        rendered, obstacles = injector.process(101.0, xyz)
        assert rendered is not None and obstacles, scenario
    try:
        dyn.Injector(_online_args(scenario="parked"), dyn.GrowingTrajectory(), None)
    except ValueError:
        pass
    else:
        raise AssertionError("parked must be refused without the whole route")


def test_sensor_presets_parse_to_their_field_of_view():
    expected = {
        "mid360": ("random", -7.0, 52.0, None),
        "velodyne_vlp16": ("rings", -15.0, 15.0, 16),
        "velodyne_hdl32": ("rings", -30.67, 10.67, 32),
        "velodyne_vls128": ("rings", -25.0, 15.0, 128),
        "ouster_os1_64": ("rings", -22.5, 22.5, 64),
        "ouster_os1_128": ("rings", -22.5, 22.5, 128),
        "hesai_xt32": ("rings", -16.0, 15.0, 32),
    }
    assert set(dyn.SENSOR_PRESETS) == set(expected)
    for name, (kind, low, high, rings) in expected.items():
        pattern = dyn.RayPattern.parse(dyn.SENSOR_PRESETS[name])
        assert pattern.kind == kind, name
        assert math.isclose(math.degrees(pattern.el_min), low, abs_tol=1e-9)
        assert math.isclose(math.degrees(pattern.el_max), high, abs_tol=1e-9)
        if rings:
            assert pattern.rings == rings
            assert 0.05 < math.degrees(pattern.az_step) < 0.5
    # The default pattern is the VLS-128 preset, as before.
    assert dyn.SENSOR_PRESETS["velodyne_vls128"] == dyn.DEFAULT_PATTERN


def test_command_line_reference_and_presets():
    base = ["--input", "/a_raw", "--output", "/a", "--scenario", "pedestrians"]
    args = dyn.parse_args([*base, "--reference-frame", "odom", "--sensor", "mid360"])
    assert args.gt is None and args.reference_frame == "odom"
    assert args.pattern == "random:-7:52"
    args = dyn.parse_args([*base, "--gt", "gt.tum"])
    assert args.pattern == dyn.DEFAULT_PATTERN and args.reference_frame is None
    # --pattern wins over --sensor.
    args = dyn.parse_args(
        [*base, "--gt", "x", "--sensor", "mid360", "--pattern", "random:0:10"]
    )
    assert args.pattern == "random:0:10"
    for bad in ([], ["--gt", "x", "--reference-frame", "odom"], ["--sensor", "x"]):
        try:
            dyn.parse_args([*base, *bad])
        except SystemExit:
            pass
        else:
            raise AssertionError(f"accepted {bad}")
    assert dyn.strip_ros_args(
        [
            "--gt",
            "x",
            "--ros-args",
            "-r",
            "__node:=d",
            "-p",
            "a:=1",
            "--",
            "--seed",
            "2",
        ]
    ) == ["--gt", "x", "--seed", "2"]
    assert dyn.strip_ros_args(["--ros-args", "-p", "use_sim_time:=true"]) == []


def test_render_attributes_each_obstacle_point_to_its_obstacle():
    xyz = _ring_scan()
    near = dyn.Obstacle("truck", 0.0, 5.0, -1.0, 0.0)
    far = dyn.Obstacle("car", -8.0, -8.0, -1.0, 0.5)
    boxes = [dyn.box_in_sensor(o, np.eye(3), np.zeros(3)) for o in (near, far)]
    pattern = dyn.RayPattern.parse("rings:-15:15:31:1")
    for leaf in (0.0, 0.3):
        rendered = dyn.render(
            xyz, boxes, pattern, np.random.default_rng(0), None, leaf, 0.5, 100.0
        )
        assert len(rendered.owners) == len(rendered.obstacle_points) > 0
        assert set(np.unique(rendered.owners)) == {0, 1}
        # The points of obstacle 0 are on the truck: within its footprint's reach.
        mine = rendered.obstacle_points[rendered.owners == 0]
        assert np.abs(mine[:, 1] - 5.0).max() < 1.6 and np.abs(mine[:, 0]).max() < 5.5
        other = rendered.obstacle_points[rendered.owners == 1]
        assert np.linalg.norm(other[:, :2] - [-8.0, -8.0], axis=1).max() < 3.5


def test_object_boxes_are_the_obstacles_footprint_and_height():
    person = dyn.Obstacle("pedestrian", 3.0, -2.0, 0.4, 0.5, 1.8, 1.0, None, 12)
    car = dyn.Obstacle("car", 10.0, 0.0, 0.0, 1.0, ident=3)
    box = dyn.object_box(person, 40)
    assert (box.ident, box.class_id, box.points) == (12, "person", 40)
    assert box.size == (0.5, 0.5, 1.7)
    assert box.center == (3.0, -2.0, 0.4 + 1.7 / 2)
    assert box.yaw == 0.5
    # A human body is as tall as its stature.
    assert dyn.object_box(person, 1, "human").size == (0.5, 0.5, 1.8)
    assert dyn.object_box(person, 1, "human").center[2] == 0.4 + 0.9
    assert dyn.object_box(car, 1, "human").size == (4.5, 1.8, 1.5)
    assert dyn.object_box(car, 1).class_id == "car"


def test_object_boxes_keep_the_obstacles_with_enough_points():
    obstacles = [
        dyn.Obstacle("pedestrian", float(i), 0.0, 0.0, 0.0, ident=i) for i in range(3)
    ]
    owners = np.array([0] * 12 + [2] * 3)
    visible = dyn.object_boxes(obstacles, owners, 10)
    assert [b.ident for b in visible] == [0]
    assert visible[0].points == 12
    everyone = dyn.object_boxes(obstacles, owners, 0)
    assert [(b.ident, b.points) for b in everyone] == [(0, 12), (1, 0), (2, 3)]
    assert dyn.object_boxes(obstacles, np.zeros(0, dtype=int), 1) == []


def test_pedestrian_obstacles_carry_their_crowd_index():
    crowd, _ = _crowd(count=6)
    obstacles = crowd.obstacles(105.0)
    assert [o.ident for o in obstacles] == list(range(6))


def test_objects_message_follows_the_detection_interface():
    try:
        import vision_msgs.msg as vm
        from builtin_interfaces.msg import Time
    except ImportError:
        return  # vision_msgs 4 is only needed for --objects-topic
    if not hasattr(vm.ObjectHypothesisWithPose(), "hypothesis"):
        return
    box = dyn.ObjectBox(5, "person", (1.0, 2.0, 0.85), (0.5, 0.5, 1.7), 0.0, 33)
    array = dyn.objects_message([box], Time(sec=7, nanosec=9), "map")
    assert array.header.frame_id == "map"
    assert (array.header.stamp.sec, array.header.stamp.nanosec) == (7, 9)
    msg = array.detections[0]
    assert msg.id == "5" and msg.results[0].hypothesis.class_id == "person"
    assert (msg.bbox.size.x, msg.bbox.size.z) == (0.5, 1.7)
    assert (msg.bbox.center.position.y, msg.bbox.center.orientation.w) == (2.0, 1.0)


# -- natural motion (--people-motion smooth, --scenario traffic)


def _turn(a, b):
    return abs((b - a + math.pi) % (2.0 * math.pi) - math.pi)


def test_smooth_people_turn_gradually_and_stay_out_of_structure():
    _, traj = _crowd()
    occupancy = _street_map()
    crowd = dyn.SmoothCrowd(4, traj, 40, occupancy, 1.3)
    before = crowd.obstacles(traj.start)
    walked = turned = 0
    for t in np.arange(traj.start + 0.05, traj.start + 20.0, 0.05):
        now = crowd.obstacles(t)
        for a, b in zip(before, now):
            step = math.hypot(b.x - a.x, b.y - a.y)
            if step > 1.0:  # recycled
                continue
            assert _turn(a.yaw, b.yaw) <= crowd.TURN_RATE * 0.05 + 1e-6
            assert abs(b.ground_z - a.ground_z) <= crowd.CLIMB_RATE * 0.05 + 1e-6
            walked += step > 0.02
            turned += _turn(a.yaw, b.yaw) > 0.01
        assert not crowd.blocked(np.array([[o.x, o.y] for o in now])).any()
        before = now
    assert walked > 1000 and turned > 100


def test_smooth_people_turn_back_at_a_ledge():
    # Level ground, 1 m lower beyond x = 6.
    grid = np.arange(-30.0, 60.0, 0.25)
    x, y = (g.ravel() for g in np.meshgrid(grid, grid))
    ground = np.column_stack([x, y, np.where(x > 6.0, -1.0, 0.0)])
    traj = _straight_trajectory(speed=0.0, seconds=60.0, height=1.3)
    crowd = dyn.SmoothCrowd(1, traj, 30, dyn.MapOccupancy(ground), None)
    heights = np.array(
        [[o.ground_z for o in crowd.obstacles(traj.start + t)] for t in range(40)]
    )
    places = np.array(
        [[o.x for o in crowd.obstacles(traj.start + t)] for t in range(40)]
    )
    # Nobody floats between the two levels away from the edge.
    away = np.abs(places - 6.0) > 3.0
    assert np.all((np.abs(heights) < 0.05) | (np.abs(heights + 1.0) < 0.05) | ~away)


def _overlapping(a, b):
    """Whether two vehicles' footprints cut each other (separating axes)."""
    if math.hypot(a.x - b.x, a.y - b.y) > 10.4:  # two trucks' diagonals
        return False
    axes, corners = [], []
    for o in (a, b):
        c, s = math.cos(o.yaw), math.sin(o.yaw)
        u, v = np.array([c, s]), np.array([-s, c])
        axes += [u, v]
        length, width, _ = o.size
        corners.append(
            np.array(
                [
                    np.array([o.x, o.y]) + i * length / 2 * u + j * width / 2 * v
                    for i in (-1, 1)
                    for j in (-1, 1)
                ]
            )
        )
    for axis in axes:
        p, q = (c @ axis for c in corners)
        if p.max() <= q.min() or q.max() <= p.min():
            return False
    return True


def test_traffic_never_overlaps_and_is_not_interrupted():
    traj = _straight_trajectory(speed=1.0, seconds=60.0, height=1.3)
    for seed in (1, 2):
        traffic = dyn.Traffic(seed, traj, None, 1.3)
        seen = {}
        for i, t in enumerate(np.arange(traj.start, traj.start + 60.0, 0.1)):
            vehicles = traffic.obstacles(t)
            for n, a in enumerate(vehicles):
                seen.setdefault(a.ident, []).append((i, a.x, a.y))
                assert not any(_overlapping(a, b) for b in vehicles[:n])
        assert len(seen) > 20
        for track in seen.values():
            index, x, y = np.array(track).T
            assert np.all(np.diff(index) == 1)
            assert np.all(np.hypot(np.diff(x), np.diff(y)) < 12.0 * 0.1 + 1e-6)


def test_traffic_brakes_for_the_sensor_in_its_lane():
    # The sensor walks onto the road and stands in it.
    probe = dyn.Traffic(3, _straight_trajectory(0.0, 10.0, 1.3), None, 1.3)
    lane = probe.lanes[0]
    spot = lane.start + 60.0 * lane.along
    rows = [
        [100.0 + t, *(spot * min(1.0, t / 20.0)), 1.3, 0.0, 0.0, 0.0, 1.0]
        for t in np.arange(0.0, 60.0, 0.1)
    ]
    traj = dyn.Trajectory(np.array(rows))
    traffic = dyn.Traffic(3, traj, None, 1.3)
    assert np.allclose(traffic.lanes[0].start, lane.start)
    for t in np.arange(130.0, 159.0, 0.5):
        for o in traffic.obstacles(t):
            assert dyn.placement_ok(o, spot, None, 0.2)


def test_traffic_lanes_are_clear_of_the_map():
    # A wall 20 m to the left of the route, along it.
    grid = np.arange(-40.0, 80.0, 0.3)
    x, y = (g.ravel() for g in np.meshgrid(grid, grid))
    ground = np.column_stack([x, y, np.zeros(len(x))])
    x, z = (g.ravel() for g in np.meshgrid(grid, np.arange(0.0, 4.0, 0.3)))
    occupancy = dyn.MapOccupancy(
        np.vstack([ground, np.column_stack([x, np.full(len(x), 20.0), z])])
    )
    traj = _straight_trajectory(speed=0.5, seconds=30.0, height=1.3)
    traffic = dyn.Traffic(1, traj, occupancy, 1.3)
    assert traffic.lanes
    shown = 0
    for t in np.arange(traj.start, traj.start + 25.0, 0.5):
        for o in traffic.obstacles(t):
            shown += 1
            assert o.y + o.size[0] / 2 * abs(math.sin(o.yaw)) < 20.5
            assert abs(o.ground_z) < 0.05
    assert shown > 20


def test_natural_motion_online_uses_only_poses_already_known():
    rows = _curvy_rows()
    make = (
        lambda traj: dyn.SmoothCrowd(3, traj, 20, None, 1.3),
        lambda traj: dyn.Traffic(3, traj, None, 1.3),
    )
    for build in make:
        online = dyn.GrowingTrajectory()
        simulation, seen = None, []
        for row in rows[:200]:
            online.add(row[0], row[1:4], row[4:8])
            simulation = simulation or build(online)
            seen.append(simulation.obstacles(row[0] + 0.03))
            last = simulation.t0 + (len(simulation.history) - 1) * simulation.STEP_SEC
            assert last <= online.t[-1] + 1e-6
        later = build(_growing(rows))
        assert seen == [later.obstacles(row[0] + 0.03) for row in rows[:200]]


def test_injector_runs_the_natural_motion_options():
    base = ["--input", "/a_raw", "--output", "/a", "--sensor", "mid360", "--gt", "x"]
    people = [*base, "--scenario", "pedestrians"]
    assert dyn.parse_args(people).people_motion == "stepped"
    traj = _straight_trajectory(speed=1.0, seconds=20.0, height=1.3)
    for options, kind in (
        ([*people, "--people-motion", "smooth"], dyn.SmoothCrowd),
        (people, dyn.PedestrianCrowd),
        ([*base, "--scenario", "traffic"], dyn.Traffic),
    ):
        injector = dyn.Injector(dyn.parse_args(options), traj, None)
        assert type(injector.crowd) is kind
        rendered, obstacles = injector.process(traj.start + 5.0, _ring_scan())
        assert obstacles and len(rendered.obstacle_points)
    try:
        dyn.Injector(
            dyn.parse_args([*base, "--scenario", "traffic", "--fraction", "0.2"]),
            traj,
            None,
        )
    except ValueError as error:
        assert "traffic" in str(error)
    else:
        raise AssertionError("--fraction should be refused")
