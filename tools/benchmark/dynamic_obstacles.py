#!/usr/bin/env python3
"""Inject synthetic dynamic obstacles into replayed LiDAR scans, online and seeded.

A stress test for localization against a prior map: people, cars and trucks that are
not in the map are rendered into real scans with ground truth, so occlusion and the
outlier load can be varied without recording new data. The tool subscribes to the
replayed cloud (play the bag with ``--remap TOPIC:=TOPIC_raw``), adds the obstacles and
republishes it on the original topic, so nothing else in the replay changes and no
rewritten bag is kept.

Obstacles are boxes standing on the ground:

  pedestrian 0.5 x 0.5 x 1.7 m, car 4.5 x 1.8 x 1.5 m, truck or bus 10 x 2.5 x 3 m

With ``--person-shape human`` a pedestrian is a body of boxes instead: two legs, a
torso, shoulders, two arms and a head, 1.6-1.8 m tall and 0.9-1.1 times as wide (from
the seed), legs and arms swinging in step with its walk (standing people do not
swing). It is cast and sampled like a box; a ray stops at the nearest part.

They are placed in the frame of a reference trajectory of the sensor, and rendered by
ray casting from the sensor. The reference is either

  * a TUM file (``--gt``: ground truth, or poses recorded from a clean run), known in
    full from the start, or
  * TF (``--reference-frame F``): the sensor's pose in frame F (e.g. ``odom`` from the
    odometry) at each scan stamp, looked up online. The trajectory then grows with the
    scans, and the scenarios only use the poses up to the current scan (below).

The rendering:
  * every real point whose ray hits an obstacle before it is removed (occlusion);
  * the obstacle's surface is sampled with the sensor's pattern: rings (``--pattern
    rings:EL_MIN:EL_MAX:RINGS:AZ_STEP_DEG``, e.g. a spinning Velodyne) or uniformly
    random rays (``--pattern random:EL_MIN:EL_MAX[:COUNT]``, a Livox MID-360; COUNT
    defaults to the scan's point count), thinned to ``--obstacle-leaf`` like the bag;
  * a synthetic return behind a real one in the same direction is dropped.

``--sensor NAME`` picks a pattern for a common sensor (SENSOR_PRESETS; approximate:
uniform rings over the datasheet's vertical field of view).

Scenarios (``--scenario``):

  crowd      pedestrians walking around the sensor, 1.5-10 m away
  crossing   cars (every fourth a truck) crossing 5-25 m ahead at 6-12 m/s
  alongside  trucks and cars that move with the sensor: static relative to it
  parked     cars, trucks and standing people along the route, fixed in the map
  startup    cars and people fixed around the start pose (global localization)
  pedestrians  a walking population of ``--people N`` (default 60), all rendered
  traffic    a two-way road across the sensor's way with cars and trucks that keep their
             distance, brake for the sensor and drive from one end to the other

The ``pedestrians`` scenario is a simulation rather than a selection. N people are
placed around the route at the trajectory's start and walk for the whole run on a
fixed 0.1 s grid from it, so a person's place depends only on the seed and the time
(interpolated between grid steps), not on the scan rate or the replay's start. Each
walks at 0.5-1.5 m/s, turns now and then and sometimes stands for 2-8 s; people keep
0.6 m apart and 1.4 m from the sensor, turn or stop instead of walking into map
structure (with ``--map``), and stand on the map's ground under them. One who falls
20 m behind the sensor (or 26 m away anywhere) is moved 13-17 m ahead of it, so nobody
appears or disappears within 12 m. Every person within range is rendered in every
scan: the share of the points follows from N and the scene (the log reports it), and
``--fraction`` is refused. The ``crowd`` scenario is unchanged (it re-draws its
pedestrians every 10 s and adds them until ``--fraction`` is reached).

``--people-motion smooth`` moves them the way people walk: they turn at up to 120 deg/s,
speed up and slow down gradually, slow down before structure and turn back at a ledge
instead of jumping to the next ground height. The default, ``stepped``, turns them on
the spot and is what the published benchmarks used; the two give different crowds.

``traffic`` is simulated on the same grid. One road at a time, two lanes each way, is
placed 8-20 m ahead of the sensor (farther for a fast one) and stays there until the
sensor is 45 m from it. Vehicles cruise at 6-12 m/s, never overlap and are not dropped
from single scans, unlike ``crossing``, which re-draws its platoons every 4 s wherever
they fall and skips a vehicle in each scan where it cuts the map. With ``--map`` a lane
is the stretch clear of structure around the crossing, and vehicles come and go where it
ends. If no road fits, none is shown until one does. ``--fraction`` is refused.

``--fraction F`` sets the load: obstacles are added in a fixed, seeded order until F of
the output points within ``--min-range``..``--max-range`` lie on obstacles (0 adds
none). Without it, every obstacle of the scenario is shown. Each obstacle's
placement is a function of the seed, the scenario and the time only, so a run is
reproducible whatever the scan rate or start. A placement that cuts the map (a wall)
or the sensor is skipped when ``--map`` is given.

With ``--reference-frame`` (no ground truth) nothing may look ahead along the route:
``crowd`` centres an episode on the sensor at its start (not halfway through it),
``crossing`` aims its cars from the sensor's pose at their spawn, ``pedestrians``
and ``traffic`` simulate each 0.1 s step once the trajectory reaches it and show it
as it was one step (0.1 s) before the scan, and ``parked`` (which needs the whole route) is
refused. A run is still a function of the seed and the poses: the same bag and
odometry give the same obstacles. A scan whose pose TF cannot give within
``--tf-timeout`` passes through unchanged. ``--save-trajectory TUM`` writes the poses
used, for a second run with ``--gt``.

``--log CSV`` writes one row per scan: the achieved share, the share after a voxel
filter of ``--count-leaf`` (the localizer's), the obstacles shown and the time taken.
``--label-topic T`` publishes each scan's obstacle points alone on T, just before the
scan: they are the last rows of the output cloud, so a filter can be scored against
them (map_diff_object_detector.py ``--labels``).
``--objects-topic T`` publishes the obstacles themselves as ground truth for a
detector: a ``vision_msgs/Detection3DArray`` per scan (header.stamp the scan's,
header.frame_id ``--objects-frame``, default ``map``, the frame of the poses used),
one Detection3D per obstacle that has at least ``--objects-min-points`` (10) of the
scan's injected points: ``bbox.center`` (position, yaw), ``bbox.size`` (the footprint
and the height; a ``--person-shape human`` is as tall as its stature), ``id`` (a
pedestrian's index in the crowd, a ``traffic`` vehicle's number; otherwise the obstacle's place in the scenario's
priority order) and ``class_id`` person, car or truck. ``--objects-all-topic`` has
every obstacle in range, seen or not. An empty array is published for a scan that
gets no obstacles, so a subscriber sees every scan.

usage: dynamic_obstacles.py --input T_raw --output T --scenario S
                            (--gt GT.tum | --reference-frame F [--fixed-frame O]
                             [--sensor-frame S] [--tf-timeout SEC]
                             [--tf-tolerance SEC])
                            [--fraction F] [--seed N] [--pattern P | --sensor NAME]
                            [--map MAP] [--save-trajectory TUM]
                            [--sensor-height H|auto] [--log CSV] [--active A:B]
                            [--person-shape box|human] [--people N]
                            [--people-motion stepped|smooth]
                            [--label-topic T] [--objects-topic T]
                            [--objects-all-topic T] [--objects-min-points N]
                            [--objects-frame map]
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import threading
import time
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

KINDS = {
    "pedestrian": (0.5, 0.5, 1.7),
    "car": (4.5, 1.8, 1.5),
    "truck": (10.0, 2.5, 3.0),
}
SCENARIOS = ("crowd", "crossing", "alongside", "parked", "startup")
# Scenarios with state: simulated people (PedestrianCrowd) or vehicles (Traffic).
SIMULATED = ("pedestrians", "traffic")
# --sensor presets: approximate scan patterns (uniform rings over the datasheet's
# vertical field of view, the horizontal step at 10 Hz). The real ring spacing of
# some sensors is not uniform; the obstacles only need a plausible density.
SENSOR_PRESETS = {
    # Livox MID-360: non-repeating, 360 x 59 deg (-7 to +52), ~200k points/s.
    "mid360": "random:-7:52",
    # Livox Avia / HAP-like forward sensors are not 360 deg and are not covered.
    # Velodyne VLP-16 (Puck): 16 rings over +-15 deg, 0.2 deg at 10 Hz.
    "velodyne_vlp16": "rings:-15:15:16:0.2",
    # Velodyne HDL-32E: 32 rings, -30.67 to +10.67 deg, 0.16 deg at 10 Hz.
    "velodyne_hdl32": "rings:-30.67:10.67:32:0.16",
    # Velodyne VLS-128 (Alpha Prime): 128 rings, -25 to +15 deg, 0.2 deg at 10 Hz.
    "velodyne_vls128": "rings:-25:15:128:0.2",
    # Ouster OS1-64 / OS1-128: 45 deg (+-22.5), 1024 columns at 10 Hz (0.35 deg).
    "ouster_os1_64": "rings:-22.5:22.5:64:0.35",
    "ouster_os1_128": "rings:-22.5:22.5:128:0.35",
    # Hesai XT32: 32 rings, -16 to +15 deg (1 deg apart), 0.18 deg at 10 Hz.
    "hesai_xt32": "rings:-16:15:32:0.18",
}
DEFAULT_PATTERN = "rings:-25:15:128:0.2"
# A synthetic return this much behind a real one in the same direction is hidden.
HIDE_MARGIN_M = 0.5
# Obstacles farther than this from the sensor are left out: they add little.
OBSTACLE_RANGE_M = 45.0
# Angular cells of the real returns' range image, for hiding synthetic returns.
RANGE_IMAGE_CELL_DEG = 1.0


@dataclass(frozen=True)
class Obstacle:
    """A box standing on the ground, in the map frame."""

    kind: str
    x: float
    y: float
    ground_z: float
    yaw: float
    # A pedestrian's body for --person-shape human (the box ignores them): height,
    # width scale, and the walking phase in radians (None: standing still).
    stature: float = 1.7
    build: float = 1.0
    stride: float | None = None
    # A stable id: a pedestrian's index in the crowd, else the obstacle's place in
    # the scenario's priority order (--objects-topic). -1: none given.
    ident: int = -1
    # The share of the full leg and arm swing (--people-motion smooth: less when slow).
    swing: float = 1.0

    @property
    def size(self) -> tuple[float, float, float]:
        return KINDS[self.kind]


# ----------------------------------------------------------------------------------
# Trajectory


def quaternion_matrix(q) -> np.ndarray:
    x, y, z, w = (float(v) for v in q)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


class Trajectory:
    """Ground-truth sensor poses (TUM: t x y z qx qy qz qw), interpolated."""

    # Known in full from the start: scenarios may look ahead along the route.
    complete = True

    def __init__(self, rows: np.ndarray):
        rows = np.asarray(rows, dtype=float)
        rows = rows[np.argsort(rows[:, 0])]
        self.t = rows[:, 0]
        self.p = rows[:, 1:4]
        self.q = rows[:, 4:8] / np.linalg.norm(rows[:, 4:8], axis=1, keepdims=True)
        step = np.linalg.norm(np.diff(self.p[:, :2], axis=0), axis=1)
        self.s = np.concatenate([[0.0], np.cumsum(step)])

    @classmethod
    def load(cls, path) -> Trajectory:
        return cls(np.loadtxt(path, comments="#"))

    @property
    def start(self) -> float:
        return float(self.t[0])

    def covers(self, stamp: float, slack: float = 0.1) -> bool:
        return self.t[0] - slack <= stamp <= self.t[-1] + slack

    def pose(self, stamp: float) -> tuple[np.ndarray, np.ndarray]:
        """(R, p) of the sensor in the map frame at STAMP (clamped to the ends)."""
        i = int(np.clip(np.searchsorted(self.t, stamp), 1, len(self.t) - 1))
        t0, t1 = self.t[i - 1], self.t[i]
        a = 0.0 if t1 <= t0 else float(np.clip((stamp - t0) / (t1 - t0), 0.0, 1.0))
        q0, q1 = self.q[i - 1], self.q[i]
        if np.dot(q0, q1) < 0.0:
            q1 = -q1
        q = (1.0 - a) * q0 + a * q1
        return quaternion_matrix(q), (1.0 - a) * self.p[i - 1] + a * self.p[i]

    def heading(self, stamp: float) -> float:
        """The sensor's x axis projected on the ground, as a map-frame yaw."""
        rotation, _ = self.pose(stamp)
        return math.atan2(rotation[1, 0], rotation[0, 0])

    def at_distance(self, s: float) -> float:
        """The first stamp at which the route has covered S metres (clamped)."""
        i = int(np.clip(np.searchsorted(self.s, s), 0, len(self.t) - 1))
        return float(self.t[i])

    def __len__(self) -> int:
        return len(self.t)


class GrowingTrajectory(Trajectory):
    """A trajectory known only up to now: one pose is added per scan (from TF).

    Poses after the last one are clamped to it, so scenarios built on it must not
    look ahead (``complete`` is False); everything up to the last pose is exact and
    does not change when later poses are added.
    """

    complete = False

    def __init__(self):
        self.t = np.zeros(0)
        self.p = np.zeros((0, 3))
        self.q = np.zeros((0, 4))
        self.s = np.zeros(0)

    def add(self, stamp: float, position, quaternion) -> bool:
        """Append the pose at STAMP (x, y, z and qx, qy, qz, qw); False (and nothing
        added) if STAMP is not after the last pose."""
        if len(self.t) and stamp <= self.t[-1]:
            return False
        q = np.asarray(quaternion, dtype=float)
        q = q / np.linalg.norm(q)
        p = np.asarray(position, dtype=float)
        step = float(np.hypot(*(p[:2] - self.p[-1, :2]))) if len(self.t) else 0.0
        self.t = np.append(self.t, float(stamp))
        self.p = np.vstack([self.p, p])
        self.q = np.vstack([self.q, q])
        self.s = np.append(self.s, (self.s[-1] if len(self.s) else 0.0) + step)
        return True

    def covers(self, stamp: float, slack: float = 0.1) -> bool:
        return len(self.t) > 0 and super().covers(stamp, slack)

    def pose(self, stamp: float) -> tuple[np.ndarray, np.ndarray]:
        if len(self.t) == 1:
            return quaternion_matrix(self.q[0]), self.p[0].copy()
        return super().pose(stamp)

    def tum_row(self, i: int = -1) -> str:
        p, q = self.p[i], self.q[i]
        return (
            f"{self.t[i]:.9f} {p[0]:.6f} {p[1]:.6f} {p[2]:.6f} "
            f"{q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}"
        )


# ----------------------------------------------------------------------------------
# Scenarios: each obstacle's placement is a function of (seed, scenario, index, time).


def _rng(seed: int, *keys: int) -> np.random.Generator:
    return np.random.default_rng([int(seed) & 0xFFFFFFFF, *[int(k) for k in keys]])


def _ground(traj: Trajectory, stamp: float, sensor_height) -> np.ndarray:
    """The ground under the sensor at STAMP. SENSOR_HEIGHT is the sensor's height over
    it, or ("z", Z) for a level ground at map height Z."""
    _, p = traj.pose(stamp)
    if isinstance(sensor_height, tuple):
        return np.array([p[0], p[1], sensor_height[1]])
    return np.array([p[0], p[1], p[2] - sensor_height])


def _episode(seed, salt, index, stamp, start, length):
    """(rng, spawn stamp) of obstacle INDEX's current episode of LENGTH seconds."""
    phase = _rng(seed, salt, index, 0).uniform(0.0, length)
    episode = math.floor((stamp - start - phase) / length)
    return _rng(
        seed, salt, index, episode + 1_000_000
    ), start + phase + episode * length


def _body(seed: int, salt: int, index: int) -> tuple[float, float]:
    """(stature, build) of pedestrian INDEX, from its own stream: drawing them does
    not change any placement."""
    rng = _rng(seed, 7, salt, index)
    return float(rng.uniform(1.6, 1.8)), float(rng.uniform(0.9, 1.1))


# A full walking cycle (two steps) covers this distance.
STRIDE_CYCLE_M = 1.4


def scenario_obstacles(
    scenario: str,
    stamp: float,
    traj: Trajectory,
    seed: int,
    sensor_height: float,
    count: int | None = None,
) -> list[Obstacle]:
    """The scenario's obstacles at STAMP, in their fixed priority order."""
    start = traj.start
    if scenario == "crowd":
        length = 10.0
        out = []
        for i in range(count or 120):
            rng, spawn = _episode(seed, 1, i, stamp, start, length)
            # Centred on where the sensor is halfway through the episode, so a moving
            # sensor passes through the crowd (online: where it was at the start).
            anchor = spawn + 0.5 * length if traj.complete else spawn
            centre = _ground(traj, anchor, sensor_height)
            radius = rng.uniform(1.5, 10.0)
            bearing = rng.uniform(-math.pi, math.pi)
            walk = rng.uniform(-math.pi, math.pi)
            speed = rng.uniform(0.5, 1.5)
            dt = stamp - (spawn + 0.5 * length)
            stature, build = _body(seed, 1, i)
            out.append(
                Obstacle(
                    "pedestrian",
                    centre[0]
                    + radius * math.cos(bearing)
                    + speed * dt * math.cos(walk),
                    centre[1]
                    + radius * math.sin(bearing)
                    + speed * dt * math.sin(walk),
                    centre[2],
                    walk,
                    stature,
                    build,
                    2.0 * math.pi * speed * (stamp - spawn) / STRIDE_CYCLE_M,
                )
            )
        return out
    if scenario == "crossing":
        # Platoons of three, 7 m apart (the last a truck in every other platoon).
        length = 4.0
        out = []
        for i in range(count or 48):
            platoon, member = divmod(i, 3)
            rng, spawn = _episode(seed, 2, platoon, stamp, start, length)
            middle = spawn + 0.5 * length
            # Aimed from the sensor's pose when they cross (online: at their spawn).
            anchor = middle if traj.complete else spawn
            centre = _ground(traj, anchor, sensor_height)
            heading = traj.heading(anchor)
            ahead = rng.uniform(5.0, 25.0)
            direction = heading + (math.pi / 2 if rng.uniform() < 0.5 else -math.pi / 2)
            speed = rng.uniform(6.0, 12.0)
            travelled = speed * (stamp - middle) - 7.0 * member
            out.append(
                Obstacle(
                    "truck" if member == 2 and platoon % 2 else "car",
                    centre[0]
                    + ahead * math.cos(heading)
                    + travelled * math.cos(direction),
                    centre[1]
                    + ahead * math.sin(heading)
                    + travelled * math.sin(direction),
                    centre[2],
                    direction,
                )
            )
        return out
    if scenario == "alongside":
        # (ahead, left, kind) in the sensor's heading frame: static relative to it.
        slots = [
            (0.0, 3.5, "truck"),
            (0.0, -3.5, "truck"),
            (11.0, 3.5, "car"),
            (-11.0, -3.5, "car"),
            (0.0, 7.0, "truck"),
            (0.0, -7.0, "truck"),
            (11.0, -3.5, "car"),
            (-11.0, 3.5, "car"),
            (13.0, 7.0, "truck"),
            (-13.0, -7.0, "truck"),
            (6.5, 0.0, "car"),
            (-6.5, 0.0, "car"),
            (0.0, 2.6, "car"),
            (0.0, -2.6, "car"),
            (-13.0, 7.0, "truck"),
            (13.0, -7.0, "truck"),
            (24.0, 3.5, "truck"),
            (-24.0, -3.5, "truck"),
            (24.0, -3.5, "truck"),
            (-24.0, 3.5, "truck"),
            (13.0, 0.0, "truck"),
            (-13.0, 0.0, "truck"),
            (24.0, 7.0, "truck"),
            (-24.0, -7.0, "truck"),
            (24.0, -7.0, "truck"),
            (-24.0, 7.0, "truck"),
        ]
        ground = _ground(traj, stamp, sensor_height)
        heading = traj.heading(stamp)
        c, s = math.cos(heading), math.sin(heading)
        return [
            Obstacle(
                kind,
                ground[0] + c * a - s * b,
                ground[1] + s * a + c * b,
                ground[2],
                heading,
            )
            for a, b, kind in slots[: count or len(slots)]
        ]
    if scenario == "parked":
        if not traj.complete:
            raise ValueError(
                "parked needs the whole route: use --gt (e.g. a trajectory saved with "
                "--save-trajectory from a clean run)"
            )
        spacing = 3.0
        n = count or 2 * (int(traj.s[-1] / spacing) + 4)
        out = []
        for i in range(n):
            anchor, row = divmod(i, 2)
            rng = _rng(seed, 4, i)
            along = traj.at_distance(anchor * spacing + rng.uniform(0.0, spacing))
            base = _ground(traj, along, sensor_height)
            heading = traj.heading(along)
            roll = rng.uniform()
            kind = "car" if roll < 0.7 else ("truck" if roll < 0.85 else "pedestrian")
            side = 1.0 if row == 0 else -1.0
            lateral = side * rng.uniform(2.5, 5.0)
            ahead = rng.uniform(-2.0, 2.0)
            c, s = math.cos(heading), math.sin(heading)
            yaw = heading + rng.uniform(-0.15, 0.15)
            if kind == "car" and rng.uniform() < 0.2:
                yaw += math.pi / 2
            out.append(
                Obstacle(
                    kind,
                    base[0] + c * ahead - s * lateral,
                    base[1] + s * ahead + c * lateral,
                    base[2],
                    yaw,
                    *_body(seed, 4, i),
                )
            )
        return out
    if scenario == "startup":
        base = _ground(traj, start, sensor_height)
        out = []
        for i in range(count or 48):
            rng = _rng(seed, 5, i)
            kind = "pedestrian" if i % 3 != 2 else "car"
            radius = (
                rng.uniform(1.5, 6.0)
                if kind == "pedestrian"
                else rng.uniform(3.5, 12.0)
            )
            bearing = rng.uniform(-math.pi, math.pi)
            out.append(
                Obstacle(
                    kind,
                    base[0] + radius * math.cos(bearing),
                    base[1] + radius * math.sin(bearing),
                    base[2],
                    rng.uniform(-math.pi, math.pi),
                    *_body(seed, 5, i),
                )
            )
        return out
    if scenario == "pedestrians":
        raise ValueError("pedestrians is a simulation: use PedestrianCrowd (--people)")
    raise ValueError(f"unknown scenario {scenario!r}; one of {', '.join(SCENARIOS)}")


# ----------------------------------------------------------------------------------
# A walking population (scenario "pedestrians")


class GridSimulation:
    """A population advanced on a fixed STEP_SEC grid from the trajectory's start, with
    a snapshot of every step, so its state at a time does not depend on the scans."""

    STEP_SEC = 0.1

    def advance_to(self, stamp: float) -> None:
        """Simulate up to the grid step after STAMP."""
        self.advance_steps(math.ceil((stamp - self.t0) / self.STEP_SEC) + 1)

    def advance_steps(self, last: int) -> None:
        """Simulate up to grid step LAST."""
        while len(self.history) <= last:
            self._step(len(self.history))
            self.history.append(self._snapshot())

    def bracket(self, stamp: float) -> tuple[tuple, tuple, float]:
        """The snapshots of the two grid steps around STAMP, and the share of the way
        from the first to the second.

        On a trajectory that is still growing (``traj.complete`` False) STAMP is taken
        one grid step earlier, so both grid steps are at or before the scan: a step is
        simulated only from poses already known, and adding later poses never changes
        it."""
        stamp = max(stamp, self.t0)
        if self.traj.complete:
            self.advance_to(stamp)
            f = (stamp - self.t0) / self.STEP_SEC
            k = math.floor(f)
            after = k + 1
        else:
            # The last grid step at or before STAMP (whose pose is known: the
            # scan's own pose is added before it is rendered).
            reached = math.floor((stamp - self.t0) / self.STEP_SEC + 1e-6)
            stamp = max(self.t0, stamp - self.STEP_SEC)
            f = (stamp - self.t0) / self.STEP_SEC
            k = math.floor(f)
            self.advance_steps(max(k, min(k + 1, reached)))
            # (Within the first step: the start itself.)
            after = k + 1 if k + 1 <= reached else k
        return self.history[k], self.history[after], f - k


class PedestrianCrowd(GridSimulation):
    """N people who walk around the route for the whole run.

    Simulated on a fixed STEP_SEC grid from the trajectory start, from the seed alone,
    so a person's place at a time does not depend on the scan rate or on when the
    replay started; between grid steps it is interpolated. Each person walks at
    0.5-1.5 m/s, turns now and then, and sometimes stands for a while. People keep
    MIN_GAP_M apart and RIGHT_OF_WAY_M from the sensor, turn or stop instead of walking
    into map structure (MapOccupancy), and stand on the map's ground at their own
    place (where the map has none within 3 m: the sensor's ground at the trajectory
    start, FALLBACK_HEIGHT_M under it without a map). One who falls more than
    RECYCLE_M from the sensor (behind it, or anywhere beyond RECYCLE_FAR_M) is moved
    ahead of the sensor, SPAWN_M away, so nobody appears or vanishes near it.
    """

    MIN_GAP_M = 0.6
    RIGHT_OF_WAY_M = 1.4
    START_M = (2.0, 17.0)
    SPAWN_M = (13.0, 17.0)
    RECYCLE_M = 20.0
    RECYCLE_FAR_M = 26.0
    FALLBACK_HEIGHT_M = 1.5
    # Footprint samples (the 0.5 m box, 0.9-1.7 m up) that must be free of the map.
    FOOT = np.array(
        [[x, y, z] for x in (-0.2, 0.2) for y in (-0.2, 0.2) for z in (0.9, 1.3, 1.7)]
    )

    def __init__(self, seed, traj, count, occupancy=None, sensor_height=None):
        self.seed = int(seed)
        self.traj = traj
        self.n = int(count)
        self.occupancy = occupancy
        self.t0 = traj.start
        self._ground_cache = {}
        start_ground = None
        if isinstance(sensor_height, tuple):
            start_ground = float(sensor_height[1])
        else:
            _, p = traj.pose(self.t0)
            if occupancy is not None:
                start_ground = occupancy.ground_z(p[0], p[1])
            if start_ground is None:
                height = (
                    sensor_height
                    if isinstance(sensor_height, (int, float))
                    else self.FALLBACK_HEIGHT_M
                )
                start_ground = float(p[2] - height)
        self.fallback_ground = start_ground
        bodies = [_body(seed, 8, i) for i in range(self.n)]
        self.stature = np.array([b[0] for b in bodies])
        self.build = np.array([b[1] for b in bodies])
        rng = _rng(seed, 8, 0, 0)
        self.speed = rng.uniform(0.5, 1.5, self.n)
        _, p0 = traj.pose(self.t0)
        self.pos = np.zeros((self.n, 2))
        for i in range(self.n):
            self.pos[i] = self._free_spot(
                rng, p0[:2], 0.0, math.pi, self.START_M, self.pos[:i]
            )
        self.yaw = rng.uniform(-math.pi, math.pi, self.n)
        self.walking = rng.uniform(size=self.n) < 0.8
        self.timer = rng.uniform(0.0, 8.0, self.n)
        self.walked = np.zeros(self.n)
        self.history = [self._snapshot()]

    # -- helpers

    def ground(self, x: float, y: float) -> float:
        return float(self.grounds(np.array([[x, y]]))[0])

    def grounds(self, xy: np.ndarray) -> np.ndarray:
        """The ground under each place, per GROUND_CELL_M cell, cached."""
        cells = np.floor(np.atleast_2d(xy) / GROUND_CELL_M).astype(np.int64)
        keys, first, inverse = np.unique(
            cells[:, 0] * 1_000_003 + cells[:, 1],
            return_index=True,
            return_inverse=True,
        )
        cells = cells[first]
        out = np.empty(len(keys))
        for j, (key, cell) in enumerate(zip(keys.tolist(), cells.tolist())):
            z = self._ground_cache.get(key)
            if z is None:
                z = (
                    self.occupancy.ground_z(
                        (cell[0] + 0.5) * GROUND_CELL_M, (cell[1] + 0.5) * GROUND_CELL_M
                    )
                    if self.occupancy is not None
                    else None
                )
                z = self.fallback_ground if z is None else z
                self._ground_cache[key] = z
            out[j] = z
        return out[inverse.ravel()]

    def blocked(self, xy: np.ndarray) -> np.ndarray:
        """Whether each place's footprint cuts map structure."""
        xy = np.atleast_2d(xy)
        if self.occupancy is None or not len(xy):
            return np.zeros(len(xy), dtype=bool)
        base = np.column_stack([xy, self.grounds(xy)])
        samples = (base[:, None, :] + self.FOOT[None]).reshape(-1, 3)
        hit = self.occupancy.occupied(samples).reshape(len(xy), -1)
        return hit.any(axis=1)

    def _free_spot(self, rng, centre, bearing, spread, radii, others, tries=40):
        for _ in range(tries):
            r = rng.uniform(*radii)
            a = bearing + rng.uniform(-spread, spread)
            xy = centre + r * np.array([math.cos(a), math.sin(a)])
            if len(others) and np.min(np.hypot(*(others - xy).T)) < self.MIN_GAP_M:
                continue
            if not self.blocked(xy)[0]:
                return xy
        return xy

    @staticmethod
    def _pair_push(pos: np.ndarray, reach: float, strength) -> np.ndarray:
        """Sum over the pairs closer than REACH of STRENGTH(distance) along the unit
        vector from the other person."""
        diff = pos[:, None, :] - pos[None, :, :]
        dist2 = diff[..., 0] ** 2 + diff[..., 1] ** 2
        i, j = np.nonzero(np.triu(dist2 < reach * reach, 1))
        out = np.zeros_like(pos)
        if len(i):
            d = np.sqrt(dist2[i, j])
            vec = diff[i, j] / np.maximum(d, 1e-6)[:, None] * strength(d)[:, None]
            np.add.at(out, i, vec)
            np.add.at(out, j, -vec)
        return out

    def _snapshot(self):
        return (
            self.pos.copy(),
            self.grounds(self.pos),
            self.yaw.copy(),
            self.walked.copy(),
            self.walking.copy(),
        )

    # -- simulation

    def _step(self, k: int) -> None:
        """Advance from grid step K - 1 to K."""
        dt = self.STEP_SEC
        t = self.t0 + k * dt
        rng = _rng(self.seed, 8, 1, k)
        _, sensor = self.traj.pose(t)
        sensor = sensor[:2]
        heading = self.traj.heading(t)
        # Episodes: walk 4-12 s with a new heading, or stand 2-8 s.
        self.timer -= dt
        due = np.flatnonzero(self.timer <= 0.0)
        for i in due:
            if rng.uniform() < 0.25:
                self.walking[i] = False
                self.timer[i] = rng.uniform(2.0, 8.0)
            else:
                self.walking[i] = True
                self.timer[i] = rng.uniform(4.0, 12.0)
                self.yaw[i] += rng.normal(0.0, math.radians(40.0))
        # Social force: a light push away from people within 1.5 m, then the walk.
        push = self._pair_push(
            self.pos, 1.5, lambda d: np.exp(-(d - self.MIN_GAP_M) / 0.3)
        )
        direction = np.column_stack([np.cos(self.yaw), np.sin(self.yaw)])
        velocity = np.where(self.walking[:, None], self.speed[:, None] * direction, 0.0)
        velocity = velocity + 0.5 * push
        step = velocity * dt
        size = np.hypot(step[:, 0], step[:, 1])
        too_far = size > 1.6 * dt
        step[too_far] *= (1.6 * dt / size[too_far])[:, None]
        candidate = self.pos + step
        # Map structure: turn left, right or back instead of walking into it; stand
        # if all are blocked.
        hit = self.blocked(candidate)
        for i in np.flatnonzero(hit):
            moved = False
            for turn in rng.permutation([math.pi / 2, -math.pi / 2, math.pi]):
                yaw = self.yaw[i] + turn
                xy = self.pos[i] + self.speed[i] * dt * np.array(
                    [math.cos(yaw), math.sin(yaw)]
                )
                if not self.blocked(xy)[0]:
                    candidate[i], self.yaw[i], moved = xy, yaw, True
                    break
            if not moved:
                candidate[i] = self.pos[i]
                self.walking[i] = False
                self.timer[i] = rng.uniform(1.0, 3.0)
        # Hard separation: push overlapping pairs apart, and out of the sensor's way,
        # unless that would enter structure.
        for _ in range(3):
            shift = self._pair_push(
                candidate, self.MIN_GAP_M, lambda d: 0.5 * (self.MIN_GAP_M - d)
            )
            if not shift.any():
                break
            moved = candidate + shift
            ok = ~self.blocked(moved)
            candidate[ok] = moved[ok]
        rel = candidate - sensor
        d = np.hypot(rel[:, 0], rel[:, 1])
        close = d < self.RIGHT_OF_WAY_M
        if close.any():
            out = sensor + rel[close] / np.maximum(d[close], 1e-6)[:, None] * (
                self.RIGHT_OF_WAY_M
            )
            free = ~self.blocked(out)
            idx = np.flatnonzero(close)
            candidate[idx[free]] = out[free]
        self.walked += np.hypot(*(candidate - self.pos).T) * self.walking
        self.pos = candidate
        # Recycle those left far behind: ahead of the sensor, out of the way.
        rel = self.pos - sensor
        d = np.hypot(rel[:, 0], rel[:, 1])
        ahead = rel @ np.array([math.cos(heading), math.sin(heading)])
        gone = ((d > self.RECYCLE_M) & (ahead < 0.0)) | (d > self.RECYCLE_FAR_M)
        for i in np.flatnonzero(gone):
            others = np.delete(self.pos, i, axis=0)
            self.pos[i] = self._free_spot(
                rng, sensor, heading, math.radians(75.0), self.SPAWN_M, others
            )
            self.yaw[i] = rng.uniform(-math.pi, math.pi)
            self.walking[i] = True
            self.timer[i] = rng.uniform(4.0, 12.0)

    def obstacles(self, stamp: float) -> list[Obstacle]:
        """Every person at STAMP, interpolated between the two grid steps around it
        (one step late on a growing trajectory, see bracket)."""
        (p0, z0, _, w0, walking0), (p1, z1, yaw1, w1, walking1), a = self.bracket(stamp)
        jump = np.hypot(*(p1 - p0).T) > 1.0  # recycled in between: no sweep
        pos = np.where(jump[:, None], p1, (1 - a) * p0 + a * p1)
        z = np.where(jump, z1, (1 - a) * z0 + a * z1)
        walked = (1 - a) * w0 + a * w1
        motion = p1 - p0
        moving = np.hypot(motion[:, 0], motion[:, 1]) > 1e-4
        yaw = np.where(moving & ~jump, np.arctan2(motion[:, 1], motion[:, 0]), yaw1)
        return [
            Obstacle(
                "pedestrian",
                float(pos[i, 0]),
                float(pos[i, 1]),
                float(z[i]),
                float(yaw[i]),
                float(self.stature[i]),
                float(self.build[i]),
                2.0 * math.pi * float(walked[i]) / STRIDE_CYCLE_M
                if walking0[i] or walking1[i]
                else None,
                i,
            )
            for i in range(self.n)
        ]


def _wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class SmoothCrowd(PedestrianCrowd):
    """The same population moving the way people do (``--people-motion smooth``).

    PedestrianCrowd turns people on the spot from one grid step to the next, lets the
    body follow every small push and drops them on the ground of the cell they enter.
    Here each person has a facing that turns at up to TURN_RATE and a pace that changes
    gradually: they slow down to turn, look LOOK_M ahead for structure, and turn back at
    a ledge (a ground step of more than LEDGE_M) instead of jumping up or down it.
    """

    TURN_RATE = math.radians(120.0)
    ACCEL = 1.5
    LOOK_M = 0.6
    LEDGE_M = 0.4
    CLIMB_RATE = 0.8
    # Nobody starts on ground this much above or below the sensor's (roofs).
    SPAWN_STEP_M = 2.0

    def __init__(self, seed, traj, count, occupancy=None, sensor_height=None):
        # Read by _snapshot, which the base class calls once at its end.
        self.z = None
        super().__init__(seed, traj, count, occupancy, sensor_height)
        self.z = self.grounds(self.pos)
        self.face = self.yaw.copy()
        self.pace = self.speed * self.walking
        self.drift = np.zeros((self.n, 2))
        self.history = [self._snapshot()]

    def _snapshot(self):
        if self.z is None:
            return ()
        return (
            self.pos.copy(),
            self.z.copy(),
            self.face.copy(),
            self.walked.copy(),
            np.clip(self.pace / 0.6, 0.0, 1.0),
        )

    def _free_spot(self, rng, centre, bearing, spread, radii, others, tries=40):
        level = self.ground(centre[0], centre[1])
        for _ in range(5):
            xy = super()._free_spot(rng, centre, bearing, spread, radii, others, tries)
            if abs(self.ground(xy[0], xy[1]) - level) < self.SPAWN_STEP_M:
                break
        return xy

    def _closed(self, xy: np.ndarray, z: np.ndarray) -> np.ndarray:
        """Whether people at height Z cannot stand at XY: structure or a ledge."""
        xy = np.atleast_2d(xy)
        if self.occupancy is None or not len(xy):
            return np.zeros(len(xy), dtype=bool)
        return self.blocked(xy) | (np.abs(self.grounds(xy) - z) > self.LEDGE_M)

    def _step(self, k: int) -> None:
        """Advance from grid step K - 1 to K."""
        dt = self.STEP_SEC
        t = self.t0 + k * dt
        rng = _rng(self.seed, 8, 2, k)
        _, sensor = self.traj.pose(t)
        sensor = sensor[:2]
        heading = self.traj.heading(t)
        self.timer -= dt
        for i in np.flatnonzero(self.timer <= 0.0):
            self.walking[i] = rng.uniform() >= 0.25
            if self.walking[i]:
                self.timer[i] = rng.uniform(4.0, 12.0)
                self.yaw[i] += rng.normal(0.0, math.radians(40.0))
            else:
                self.timer[i] = rng.uniform(2.0, 8.0)
        # Look ahead along the wanted heading; pick another before reaching structure.
        ahead = self.pos + self.LOOK_M * np.column_stack(
            [np.cos(self.yaw), np.sin(self.yaw)]
        )
        for i in np.flatnonzero(self.walking & self._closed(ahead, self.z)):
            turns = rng.permutation([math.pi / 2, -math.pi / 2, math.pi])
            yaws = self.yaw[i] + turns + rng.uniform(-0.4, 0.4, 3)
            spots = self.pos[i] + self.LOOK_M * np.column_stack(
                [np.cos(yaws), np.sin(yaws)]
            )
            free = np.flatnonzero(~self._closed(spots, self.z[i]))
            if len(free):
                self.yaw[i] = yaws[free[0]]
            else:
                self.walking[i] = False
                self.timer[i] = rng.uniform(1.0, 3.0)
                self.yaw[i] += math.pi
        # Turn towards the wanted heading, slower the farther off it is.
        off = _wrap(self.yaw - self.face) * self.walking
        self.face += np.clip(off, -self.TURN_RATE * dt, self.TURN_RATE * dt)
        wanted = self.speed * self.walking * np.maximum(0.0, np.cos(off))
        self.pace += np.clip(
            wanted - self.pace, -2.0 * self.ACCEL * dt, self.ACCEL * dt
        )
        # Social force from the people and the sensor, eased in.
        push = 0.5 * self._pair_push(
            self.pos, 1.5, lambda d: np.exp(-(d - self.MIN_GAP_M) / 0.3)
        )
        rel = self.pos - sensor
        d = np.maximum(np.hypot(rel[:, 0], rel[:, 1]), 1e-6)
        push += (rel / d[:, None]) * np.exp(-(d - self.RIGHT_OF_WAY_M) / 0.4)[:, None]
        self.drift += (push - self.drift) * dt / 0.3
        direction = np.column_stack([np.cos(self.face), np.sin(self.face)])
        step = (self.pace[:, None] * direction + self.drift) * dt
        size = np.hypot(step[:, 0], step[:, 1])
        step *= np.minimum(1.0, 1.6 * dt / np.maximum(size, 1e-9))[:, None]
        candidate = self.pos + step
        stuck = self._closed(candidate, self.z)
        candidate[stuck] = self.pos[stuck]
        self.pace[stuck] = 0.0
        self.drift[stuck] = 0.0
        # Hard separation, and out of the sensor's way, as in PedestrianCrowd.
        for _ in range(3):
            shift = self._pair_push(
                candidate, self.MIN_GAP_M, lambda d: 0.5 * (self.MIN_GAP_M - d)
            )
            if not shift.any():
                break
            moved = candidate + shift
            ok = ~self._closed(moved, self.z)
            candidate[ok] = moved[ok]
        rel = candidate - sensor
        d = np.hypot(rel[:, 0], rel[:, 1])
        close = np.flatnonzero(d < self.RIGHT_OF_WAY_M)
        if len(close):
            out = sensor + rel[close] / np.maximum(d[close], 1e-6)[:, None] * (
                self.RIGHT_OF_WAY_M
            )
            free = ~self.blocked(out)
            candidate[close[free]] = out[free]
        self.pos = candidate
        self.walked += self.pace * dt
        climb = self.CLIMB_RATE * dt
        self.z += np.clip(self.grounds(self.pos) - self.z, -climb, climb)
        # Recycle those left far behind: ahead of the sensor, out of the way.
        rel = self.pos - sensor
        d = np.hypot(rel[:, 0], rel[:, 1])
        front = rel @ np.array([math.cos(heading), math.sin(heading)])
        gone = ((d > self.RECYCLE_M) & (front < 0.0)) | (d > self.RECYCLE_FAR_M)
        for i in np.flatnonzero(gone):
            others = np.delete(self.pos, i, axis=0)
            self.pos[i] = self._free_spot(
                rng, sensor, heading, math.radians(75.0), self.SPAWN_M, others
            )
            self.z[i] = self.ground(*self.pos[i])
            self.yaw[i] = self.face[i] = rng.uniform(-math.pi, math.pi)
            self.walking[i] = True
            self.pace[i] = self.speed[i]
            self.drift[i] = 0.0
            self.timer[i] = rng.uniform(4.0, 12.0)

    def obstacles(self, stamp: float) -> list[Obstacle]:
        """Every person at STAMP, interpolated between the two grid steps around it."""
        (p0, z0, y0, w0, s0), (p1, z1, y1, w1, s1), a = self.bracket(stamp)
        # Recycled in between: no sweep.
        b = np.where(np.hypot(*(p1 - p0).T) > 1.0, 1.0, a)
        pos = p0 + b[:, None] * (p1 - p0)
        z = z0 + b * (z1 - z0)
        yaw = y0 + b * _wrap(y1 - y0)
        walked = w0 + b * (w1 - w0)
        swing = s0 + b * (s1 - s0)
        return [
            Obstacle(
                "pedestrian",
                float(pos[i, 0]),
                float(pos[i, 1]),
                float(z[i]),
                float(yaw[i]),
                float(self.stature[i]),
                float(self.build[i]),
                2.0 * math.pi * float(walked[i]) / STRIDE_CYCLE_M
                if swing[i] > 0.0
                else None,
                i,
                float(swing[i]),
            )
            for i in range(self.n)
        ]


@dataclass
class _Lane:
    """A straight lane: from START along the unit vector ALONG for LENGTH metres, with
    the ground height HEIGHTS every Traffic.SAMPLE_M."""

    start: np.ndarray
    along: np.ndarray
    length: float
    heights: np.ndarray
    vehicles: list = field(default_factory=list)  # front first
    gap: float = 0.0  # to leave free before the next one enters


@dataclass
class _Vehicle:
    ident: int
    kind: str
    x: float  # of its centre, along the lane
    speed: float
    cruise: float


class Traffic(GridSimulation):
    """Cars and trucks on a road across the sensor's way (``--scenario traffic``).

    The road has two lanes each way (right-hand traffic) and stays where it is in the
    map. Vehicles enter at one end of their lane, keep a distance to the one ahead and
    brake for the sensor when it is in or near their lane, so they never overlap, and
    each is there from one end of its lane to the other. When the sensor is out of range
    of the road the next one is placed ahead of it. With a map, a lane is the stretch
    around the crossing that is clear of structure: vehicles come and go where it ends.
    """

    HALF_M = 60.0
    SAMPLE_M = 3.0
    LANES_M = (1.75, 5.25)  # from the road's centre line, on either side
    MIN_LANE_M = 24.0
    AHEAD_M = (8.0, 20.0)
    CRUISE = (6.0, 12.0)
    GAP_M = (6.0, 25.0)
    ACCEL = 2.0
    BRAKE = 4.0
    STAND_M = 2.0  # behind a stopped vehicle
    YIELD_M = 1.5  # the sensor this far beside a vehicle's path is in its way
    TRIES = 12
    RETRY_SEC = 1.0

    def __init__(self, seed, traj, occupancy=None, sensor_height=None):
        self.seed = int(seed)
        self.traj = traj
        self.occupancy = occupancy
        self.sensor_height = sensor_height
        self.t0 = traj.start
        self.lanes = []
        self.next_ident = 0
        self.told = False
        self.wait = 0.0
        self._place_road(self.t0, _rng(self.seed, 9, 0))
        # The first road is already busy.
        for i in range(round(2.0 * self.HALF_M / self.CRUISE[0] / self.STEP_SEC)):
            self._drive(None, _rng(self.seed, 9, 1, i))
        # Nobody is standing on the sensor's place at the start.
        _, p = traj.pose(self.t0)
        for lane in self.lanes:
            rel = p[:2] - lane.start
            along = float(rel @ lane.along)
            if self._beside(lane, p[:2]) < self.YIELD_M + 1.25:
                lane.vehicles = [v for v in lane.vehicles if abs(v.x - along) > 9.0]
        self.history = [self._snapshot()]

    # -- the road

    def _ground_at(self, xy, level):
        if self.occupancy is None:
            return level
        z = self.occupancy.ground_z(float(xy[0]), float(xy[1]))
        return level if z is None else z

    def _lane(self, centre, along, level):
        """The free stretch around CENTRE of a lane along ALONG, or None."""
        n = round(self.HALF_M / self.SAMPLE_M)
        s = np.arange(-n, n + 1) * self.SAMPLE_M
        places = centre + s[:, None] * along
        heights = np.array([self._ground_at(xy, level) for xy in places])
        if self.occupancy is None:
            free = np.ones(len(s), dtype=bool)
        else:
            yaw = math.atan2(along[1], along[0])
            free = np.array(
                [
                    self.occupancy.occupied(
                        box_samples(Obstacle("car", x, y, z, yaw))
                    ).mean()
                    <= 0.03
                    for (x, y), z in zip(places, heights)
                ]
            )
            # A wall, a roof edge or a ledge is no road.
            steep = np.abs(np.diff(heights)) > 0.25 * self.SAMPLE_M
            free[1:] &= ~steep
            free[:-1] &= ~steep
        if not free[n]:
            return None
        first = last = n
        while first > 0 and free[first - 1]:
            first -= 1
        while last < len(s) - 1 and free[last + 1]:
            last += 1
        if (last - first) * self.SAMPLE_M < self.MIN_LANE_M:
            return None
        # A level drive over the cells' small steps.
        padded = np.pad(heights[first : last + 1], 2, mode="edge")
        smooth = np.convolve(padded, np.ones(5) / 5.0, "valid")
        return _Lane(places[first], along, (last - first) * self.SAMPLE_M, smooth)

    def _place_road(self, t: float, rng) -> None:
        """Try TRIES roads ahead of the sensor and keep the one with the most room."""
        _, p = self.traj.pose(t)
        _, before = self.traj.pose(max(self.t0, t - 1.0))
        speed = float(np.hypot(*(p[:2] - before[:2])))
        heading = self.traj.heading(t)
        level = float(_ground(self.traj, t, self.sensor_height)[2])
        best = 0.0
        for _ in range(self.TRIES if self.occupancy is not None else 1):
            # Farther ahead of a fast sensor, which is there sooner.
            ahead = rng.uniform(*self.AHEAD_M) + min(25.0, 3.0 * speed)
            across = heading + math.pi / 2 + rng.uniform(-0.35, 0.35)
            u = np.array([math.cos(across), math.sin(across)])
            left = np.array([-u[1], u[0]])
            centre = p[:2] + ahead * np.array([math.cos(heading), math.sin(heading)])
            lanes = []
            for offset in self.LANES_M:
                lanes.append(self._lane(centre - offset * left, u, level))
                lanes.append(self._lane(centre + offset * left, -u, level))
            lanes = [lane for lane in lanes if lane is not None]
            room = sum(lane.length for lane in lanes)
            if room > best:
                best, self.lanes = room, lanes

    def _road_distance(self, xy) -> float:
        """From XY to the nearest lane (its clear stretch)."""
        distance = math.inf
        for lane in self.lanes:
            rel = xy - lane.start
            along = float(np.clip(rel @ lane.along, 0.0, lane.length))
            distance = min(distance, float(np.hypot(*(rel - along * lane.along))))
        return distance

    # -- the vehicles

    @staticmethod
    def _beside(lane, xy) -> float:
        rel = xy - lane.start
        return abs(float(lane.along[0] * rel[1] - lane.along[1] * rel[0]))

    def _drive(self, sensor, rng) -> None:
        dt = self.STEP_SEC
        for lane in self.lanes:
            sensor_x = beside = None
            if sensor is not None:
                sensor_x = float((sensor - lane.start) @ lane.along)
                beside = self._beside(lane, sensor)
            ahead_rear, ahead_speed = math.inf, 0.0
            for v in lane.vehicles:
                length, width, _ = KINDS[v.kind]
                front = v.x + length / 2
                room, other = ahead_rear - front - self.STAND_M, ahead_speed
                if beside is not None and beside < width / 2 + self.YIELD_M:
                    to_sensor = sensor_x - 1.0 - front - self.STAND_M
                    # (Not once the vehicle is alongside: it drives on.)
                    if sensor_x > v.x and to_sensor < room:
                        room, other = to_sensor, 0.0
                # The speed from which it can still stop behind what is ahead.
                room = max(0.0, room - v.speed * dt)
                wanted = min(v.cruise, math.sqrt(other**2 + 2 * self.BRAKE * room))
                v.speed = max(0.0, min(wanted, v.speed + self.ACCEL * dt))
                v.x += v.speed * dt
                ahead_rear, ahead_speed = v.x - length / 2, v.speed
            lane.vehicles = [
                v for v in lane.vehicles if v.x + KINDS[v.kind][0] / 2 < lane.length
            ]
            kind = "truck" if rng.uniform() < 0.25 else "car"
            length = KINDS[kind][0]
            rear = min(
                (v.x - KINDS[v.kind][0] / 2 for v in lane.vehicles), default=math.inf
            )
            if rear - length > lane.gap + self.STAND_M:
                cruise = rng.uniform(*self.CRUISE)
                # Slow enough to follow the one it comes up behind.
                last = lane.vehicles[-1].speed if lane.vehicles else cruise
                lane.vehicles.append(
                    _Vehicle(
                        self.next_ident, kind, length / 2, min(cruise, last), cruise
                    )
                )
                self.next_ident += 1
                lane.gap = rng.uniform(*self.GAP_M)

    def _step(self, k: int) -> None:
        """Advance from grid step K - 1 to K."""
        t = self.t0 + k * self.STEP_SEC
        rng = _rng(self.seed, 9, 2, k)
        _, p = self.traj.pose(t)
        if self.lanes and self._road_distance(p[:2]) > OBSTACLE_RANGE_M:
            self.lanes = []
            self.wait = 0.0
        if not self.lanes:
            self.wait -= self.STEP_SEC
            if self.wait <= 0.0:
                self.wait = self.RETRY_SEC
                self._place_road(t, rng)
                if not self.lanes and not self.told:
                    self.told = True
                    print(
                        f"traffic: no road of {self.MIN_LANE_M:.0f} m clear of the map "
                        "fits near the sensor yet; no vehicles until one does",
                        file=sys.stderr,
                        flush=True,
                    )
        self._drive(p[:2], rng)

    def _snapshot(self):
        out = {}
        for lane in self.lanes:
            yaw = math.atan2(lane.along[1], lane.along[0])
            grid = np.arange(len(lane.heights)) * self.SAMPLE_M
            for v in lane.vehicles:
                x, y = lane.start + v.x * lane.along
                z = float(np.interp(v.x, grid, lane.heights))
                out[v.ident] = (v.kind, float(x), float(y), z, yaw)
        return out

    def obstacles(self, stamp: float) -> list[Obstacle]:
        """The vehicles at STAMP, interpolated between the two grid steps around it."""
        before, after, a = self.bracket(stamp)
        out = []
        for ident, (kind, x, y, z, yaw) in sorted(before.items()):
            _, x1, y1, z1, _ = after.get(ident, before[ident])
            out.append(
                Obstacle(
                    kind,
                    x + a * (x1 - x),
                    y + a * (y1 - y),
                    z + a * (z1 - z),
                    yaw,
                    ident=ident,
                )
            )
        return out


# ----------------------------------------------------------------------------------
# Free space


GROUND_CELL_M = 0.5


class MapOccupancy:
    """Occupied voxels of the map, to skip obstacles placed inside structure."""

    def __init__(self, points: np.ndarray, leaf: float = 0.4):
        self.leaf = leaf
        points = np.asarray(points, dtype=float)
        self.keys = np.unique(self._keys(points))
        # Lowest map height per GROUND_CELL_M column, for the ground under the sensor.
        cells = np.floor(points[:, :2] / GROUND_CELL_M).astype(np.int64)
        order = np.lexsort((points[:, 2], cells[:, 1], cells[:, 0]))
        cells, heights = cells[order], points[order, 2]
        first = np.r_[True, (np.diff(cells, axis=0) != 0).any(axis=1)]
        self.ground_cells = {
            (int(cx), int(cy)): float(z)
            for (cx, cy), z in zip(cells[first], heights[first])
        }

    def ground_z(self, x: float, y: float, radius: float = 3.0) -> float | None:
        """The ground under (x, y): the median of the lowest map heights of the
        columns within RADIUS, or None where the map has fewer than 5 columns."""
        reach = math.ceil(radius / GROUND_CELL_M)
        cx, cy = math.floor(x / GROUND_CELL_M), math.floor(y / GROUND_CELL_M)
        lows = [
            self.ground_cells[(cx + i, cy + j)]
            for i in range(-reach, reach + 1)
            for j in range(-reach, reach + 1)
            if (cx + i, cy + j) in self.ground_cells
        ]
        return float(np.median(lows)) if len(lows) >= 5 else None

    def _keys(self, points: np.ndarray) -> np.ndarray:
        return voxel_keys(points, self.leaf)

    def occupied(self, points: np.ndarray) -> np.ndarray:
        keys = self._keys(points)
        index = np.clip(np.searchsorted(self.keys, keys), 0, len(self.keys) - 1)
        return self.keys[index] == keys


def box_samples(obstacle: Obstacle, step: float = 0.4, ground_clearance: float = 0.8):
    """Points inside the box, above GROUND_CLEARANCE, in the map frame."""
    length, width, height = obstacle.size
    axes = [
        np.arange(-length / 2 + step / 2, length / 2, step),
        np.arange(-width / 2 + step / 2, width / 2, step),
        np.arange(ground_clearance, height, step),
    ]
    a, b, z = (g.ravel() for g in np.meshgrid(*axes, indexing="ij"))
    c, s = math.cos(obstacle.yaw), math.sin(obstacle.yaw)
    return np.column_stack(
        [obstacle.x + c * a - s * b, obstacle.y + s * a + c * b, obstacle.ground_z + z]
    )


def placement_ok(
    obstacle: Obstacle,
    sensor_xy: np.ndarray,
    occupancy: MapOccupancy | None,
    clearance: float = 0.7,
    max_occupied_share: float = 0.03,
) -> bool:
    """Not around the sensor, and (with a map) not cutting map structure: at most
    MAX_OCCUPIED_SHARE of the box above 0.8 m (curbs, slopes and stray points aside)
    in occupied map voxels."""
    length, width, _ = obstacle.size
    rel = sensor_xy - np.array([obstacle.x, obstacle.y])
    c, s = math.cos(obstacle.yaw), math.sin(obstacle.yaw)
    along, across = c * rel[0] + s * rel[1], -s * rel[0] + c * rel[1]
    if abs(along) < length / 2 + clearance and abs(across) < width / 2 + clearance:
        return False
    if occupancy is None:
        return True
    return occupancy.occupied(box_samples(obstacle)).mean() <= max_occupied_share


# ----------------------------------------------------------------------------------
# Rendering


def box_in_sensor(obstacle: Obstacle, rotation: np.ndarray, position: np.ndarray):
    """(centre, rotation, half extents) of the box in the sensor frame."""
    length, width, height = obstacle.size
    centre = np.array([obstacle.x, obstacle.y, obstacle.ground_z + height / 2])
    c, s = math.cos(obstacle.yaw), math.sin(obstacle.yaw)
    yaw = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return (
        rotation.T @ (centre - position),
        rotation.T @ yaw,
        np.array([length / 2, width / 2, height / 2]),
    )


@dataclass(frozen=True)
class Compound:
    """A body made of boxes: rays stop at the nearest part; BOUND (a box holding every
    part) gives the azimuth span and reach used to cast them."""

    bound: tuple
    parts: tuple


# Leg and arm swing at full stride, radians.
SWING_RAD = math.radians(25.0)


def human_parts(obstacle: Obstacle) -> list[tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """(centre, rotation, half extents) of each body part in the person's frame (x
    along the walk, z up from the ground): two legs, a torso, shoulders, two arms and
    a head. Legs and arms swing in opposite phase while walking."""
    h, w = obstacle.stature, obstacle.build
    swing = (
        0.0
        if obstacle.stride is None
        else obstacle.swing * SWING_RAD * math.sin(obstacle.stride)
    )
    leg, torso, neck, head = 0.48 * h, 0.30 * h, 0.04 * h, 0.13 * h
    arm = 0.34 * h
    shoulder_z = leg + torso

    def pitched(pivot, angle, length, half_xy):
        c, s = math.cos(angle), math.sin(angle)
        rot = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
        centre = np.asarray(pivot) + rot @ np.array([0.0, 0.0, -length / 2])
        return centre, rot, np.array([half_xy[0], half_xy[1], length / 2])

    hip_y, arm_y = 0.10 * w, 0.24 * w
    parts = [
        pitched([0.0, hip_y, leg], swing, leg, (0.08, 0.08)),
        pitched([0.0, -hip_y, leg], -swing, leg, (0.08, 0.08)),
        (
            np.array([0.0, 0.0, leg + torso / 2]),
            np.eye(3),
            np.array([0.12, 0.19 * w, torso / 2]),
        ),
        (
            np.array([0.0, 0.0, shoulder_z - 0.04]),
            np.eye(3),
            np.array([0.11, 0.23 * w, 0.05]),
        ),
        pitched([0.0, arm_y, shoulder_z - 0.02], -swing, arm, (0.05, 0.05)),
        pitched([0.0, -arm_y, shoulder_z - 0.02], swing, arm, (0.05, 0.05)),
        (
            np.array([0.0, 0.0, shoulder_z + neck + head / 2]),
            np.eye(3),
            np.array([0.10, 0.08, head / 2]),
        ),
    ]
    return parts


def human_in_sensor(obstacle: Obstacle, rotation: np.ndarray, position: np.ndarray):
    """The person as a Compound of boxes in the sensor frame."""
    c, s = math.cos(obstacle.yaw), math.sin(obstacle.yaw)
    yaw = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    base = np.array([obstacle.x, obstacle.y, obstacle.ground_z])
    parts = tuple(
        (rotation.T @ (base + yaw @ centre - position), rotation.T @ yaw @ rot, half)
        for centre, rot, half in human_parts(obstacle)
    )
    h = obstacle.stature
    bound = (
        rotation.T @ (base + np.array([0.0, 0.0, h / 2]) - position),
        rotation.T @ yaw,
        np.array([0.45, 0.42, h / 2 + 0.05]),
    )
    return Compound(bound, parts)


def obstacle_in_sensor(
    obstacle: Obstacle, rotation: np.ndarray, position: np.ndarray, person_shape="box"
):
    """A box, or with PERSON_SHAPE "human" a pedestrian's body, in the sensor frame."""
    if obstacle.kind == "pedestrian" and person_shape == "human":
        return human_in_sensor(obstacle, rotation, position)
    return box_in_sensor(obstacle, rotation, position)


@dataclass(frozen=True)
class ObjectBox:
    """An injected obstacle as a ground-truth object, in the map frame."""

    ident: int
    class_id: str
    center: tuple[float, float, float]
    size: tuple[float, float, float]
    yaw: float
    points: int  # the obstacle's points in this scan


def object_box(obstacle: Obstacle, points: int, person_shape="box") -> ObjectBox:
    """The box a detector should report for OBSTACLE: its footprint and height. A
    walking person (PERSON_SHAPE "human") is 0.5 x 0.5 m and as tall as their
    stature, as the box; the legs and arms swing within it."""
    length, width, height = obstacle.size
    if obstacle.kind == "pedestrian" and person_shape == "human":
        height = obstacle.stature
    return ObjectBox(
        obstacle.ident,
        "person" if obstacle.kind == "pedestrian" else obstacle.kind,
        (obstacle.x, obstacle.y, obstacle.ground_z + height / 2),
        (length, width, height),
        obstacle.yaw,
        points,
    )


def object_boxes(
    obstacles: list[Obstacle],
    owners: np.ndarray,
    min_points: int = 1,
    person_shape="box",
) -> list[ObjectBox]:
    """The ground-truth boxes of OBSTACLES that have at least MIN_POINTS of the scan's
    injected points (OWNERS: the obstacle index of each of them); 0 gives all."""
    counts = np.bincount(np.asarray(owners, dtype=np.int64), minlength=len(obstacles))
    return [
        object_box(o, int(counts[i]), person_shape)
        for i, o in enumerate(obstacles)
        if counts[i] >= min_points
    ]


def objects_message(boxes: list[ObjectBox], stamp, frame_id: str):
    """A vision_msgs/Detection3DArray of BOXES (ids as strings, class_id as given, score
    1) with header.stamp STAMP (a builtin_interfaces/Time)."""
    from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

    array = Detection3DArray()
    array.header.stamp = stamp
    array.header.frame_id = frame_id
    for box in boxes:
        msg = Detection3D()
        msg.header = array.header
        msg.id = str(box.ident)
        center = msg.bbox.center
        center.position.x, center.position.y, center.position.z = box.center
        center.orientation.z = math.sin(0.5 * box.yaw)
        center.orientation.w = math.cos(0.5 * box.yaw)
        msg.bbox.size.x, msg.bbox.size.y, msg.bbox.size.z = box.size
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = box.class_id
        hypothesis.hypothesis.score = 1.0
        hypothesis.pose.pose = center
        msg.results.append(hypothesis)
        array.detections.append(msg)
    return array


def bound_of(shape):
    return shape.bound if isinstance(shape, Compound) else shape


def shape_distance(dirs: np.ndarray, shape) -> np.ndarray:
    """Distance along each unit ray to a box or the nearest part of a Compound."""
    if not isinstance(shape, Compound):
        return ray_box_distance(dirs, shape)
    t = np.full(len(dirs), np.inf, dtype=np.float32)
    # Only the rays that reach the bound can reach a part.
    hit = np.flatnonzero(np.isfinite(ray_box_distance(dirs, shape.bound)))
    if len(hit):
        # Every part at once: one product gives the rays in each part's frame.
        rotations = np.concatenate([p[1] for p in shape.parts], axis=1)  # (3, 3P)
        n_parts = len(shape.parts)
        d = (dirs[hit].astype(np.float32) @ rotations.astype(np.float32)).reshape(
            len(hit), n_parts, 3
        )
        d[np.abs(d) < 1e-9] = 1e-9
        o = -np.stack([p[0] @ p[1] for p in shape.parts]).astype(np.float32)
        half = np.stack([p[2] for p in shape.parts]).astype(np.float32)
        inv = 1.0 / d
        t1, t2 = (-half - o) * inv, (half - o) * inv
        lo, hi = np.minimum(t1, t2), np.maximum(t1, t2)
        near = np.maximum(np.maximum(lo[..., 0], lo[..., 1]), lo[..., 2])
        far = np.minimum(np.minimum(hi[..., 0], hi[..., 1]), hi[..., 2])
        dist = np.where((far >= near) & (near > 0.0), near, np.inf)
        t[hit] = dist.min(axis=1)
    return t


def ray_box_distance(dirs: np.ndarray, box) -> np.ndarray:
    """Distance along each unit ray from the origin to the box; inf for a miss."""
    centre, rotation, half = box
    d = dirs.astype(np.float32) @ rotation.astype(np.float32)  # the rays, box frame
    d[np.abs(d) < 1e-9] = 1e-9
    o = -(centre @ rotation).astype(np.float32)  # the origin in the box frame
    half = half.astype(np.float32)
    inv = 1.0 / d
    t1 = (-half - o) * inv
    t2 = (half - o) * inv
    lo, hi = np.minimum(t1, t2), np.maximum(t1, t2)
    near = np.maximum(np.maximum(lo[:, 0], lo[:, 1]), lo[:, 2])
    far = np.minimum(np.minimum(hi[:, 0], hi[:, 1]), hi[:, 2])
    return np.where((far >= near) & (near > 0.0), near, np.inf)


def box_reach(box) -> tuple[float, float, float, float]:
    """(nearest distance, farthest distance, lowest and highest elevation) of the box
    from the sensor; the elevations conservatively."""
    centre, rotation, half = box
    signs = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)])
    z = (centre + (signs * half) @ rotation.T)[:, 2]
    origin = -(centre @ rotation)  # the sensor in the box frame
    near = max(0.05, float(np.linalg.norm(origin - np.clip(origin, -half, half))))
    far = float(np.linalg.norm(centre)) + float(np.linalg.norm(half))

    def elevation(value, distance):
        return math.asin(max(-1.0, min(1.0, value / distance)))

    top = elevation(z.max(), near if z.max() >= 0.0 else far)
    bottom = elevation(z.min(), near if z.min() <= 0.0 else far)
    return near, far, bottom, top


def azimuth_window(box) -> tuple[float, float] | None:
    """(start, width) of the box's azimuth span seen from the sensor; None if it
    surrounds the sensor's z axis."""
    centre, rotation, half = box
    signs = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)])
    corners = centre + (signs * half) @ rotation.T
    if np.hypot(centre[0], centre[1]) < np.linalg.norm(half[:2]):
        return None
    az = np.arctan2(corners[:, 1], corners[:, 0])
    mid = math.atan2(centre[1], centre[0])
    rel = np.angle(np.exp(1j * (az - mid)))
    return mid + rel.min(), rel.max() - rel.min()


def in_window(azimuth: np.ndarray, window) -> np.ndarray:
    if window is None:
        return np.ones(len(azimuth), dtype=bool)
    start, width = window
    return np.mod(azimuth - start, 2.0 * math.pi) <= width


@dataclass
class RayPattern:
    """Rings at fixed elevations, or uniformly random rays over an elevation band."""

    kind: str
    el_min: float
    el_max: float
    rings: int = 64
    az_step: float = math.radians(0.2)
    count: int = 0

    @classmethod
    def parse(cls, text: str) -> RayPattern:
        parts = text.split(":")
        if parts[0] == "rings" and len(parts) == 5:
            return cls(
                "rings",
                math.radians(float(parts[1])),
                math.radians(float(parts[2])),
                rings=int(parts[3]),
                az_step=math.radians(float(parts[4])),
            )
        if parts[0] == "random" and len(parts) in (3, 4):
            return cls(
                "random",
                math.radians(float(parts[1])),
                math.radians(float(parts[2])),
                count=int(parts[3]) if len(parts) == 4 else 0,
            )
        raise ValueError(
            f"bad --pattern {text!r}: rings:EL_MIN:EL_MAX:RINGS:AZ_STEP_DEG or "
            "random:EL_MIN:EL_MAX[:COUNT]"
        )

    def rays(
        self,
        window,
        rng: np.random.Generator,
        scan_points: int,
        min_spacing_rad: float = 0.0,
        band: tuple[float, float] = (-math.pi / 2, math.pi / 2),
    ) -> np.ndarray:
        """Unit rays within the azimuth WINDOW (None: all around) and the elevation
        BAND, no denser than MIN_SPACING_RAD apart (0: the pattern's own density)."""
        el_low, el_high = max(band[0], self.el_min), min(band[1], self.el_max)
        if el_high < el_low:
            return np.zeros((0, 3))
        span = 2.0 * math.pi if window is None else window[1]
        if self.kind == "rings":
            el_step = (self.el_max - self.el_min) / max(1, self.rings - 1)
            az_stride = max(1, int(min_spacing_rad / self.az_step))
            el_stride = max(1, int(min_spacing_rad / el_step)) if self.rings > 1 else 1
            az = np.arange(-math.pi, math.pi, self.az_step * az_stride)
            az = az[in_window(az, window)]
            el = np.linspace(self.el_min, self.el_max, self.rings)[::el_stride]
            el = el[(el >= el_low) & (el <= el_high)]
            az, el = (g.ravel() for g in np.meshgrid(az, el, indexing="ij"))
        else:
            count = self.count or scan_points
            low, high = math.sin(el_low), math.sin(el_high)
            # The pattern's density over the band's share of its solid angle.
            share = (high - low) / (math.sin(self.el_max) - math.sin(self.el_min))
            n = count * share * span / (2.0 * math.pi)
            if min_spacing_rad > 0.0:
                n = min(n, span * (el_high - el_low) / min_spacing_rad**2)
            n = int(n)
            start = -math.pi if window is None else window[0]
            az = start + span * rng.uniform(size=n)
            el = np.arcsin(low + (high - low) * rng.uniform(size=n))
        ce = np.cos(el)
        return np.column_stack([ce * np.cos(az), ce * np.sin(az), np.sin(el)])


def voxel_keys(points: np.ndarray, leaf: float) -> np.ndarray:
    """One int64 key per LEAF voxel (21 bits per axis)."""
    k = np.floor(points / leaf).astype(np.int64) + (1 << 20)
    return (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]


def voxel_count(points: np.ndarray, leaf: float) -> int:
    if leaf <= 0.0 or len(points) == 0:
        return len(points)
    return len(np.unique(voxel_keys(points, leaf)))


def voxel_thin_index(points: np.ndarray, leaf: float) -> np.ndarray:
    """Indices of one point (the first) per LEAF voxel, in order."""
    if leaf <= 0.0 or len(points) == 0:
        return np.arange(len(points))
    _, first = np.unique(voxel_keys(points, leaf), return_index=True)
    return np.sort(first)


def voxel_thin(points: np.ndarray, leaf: float) -> np.ndarray:
    """One point (the first) per LEAF voxel."""
    return points[voxel_thin_index(points, leaf)]


@dataclass
class Rendered:
    keep: np.ndarray  # mask over the input points: not occluded
    obstacle_points: np.ndarray  # (K, 3) in the sensor frame
    shown: int  # obstacles used, from the front of the list
    fraction: float  # obstacle share of the output within range, on the count leaf
    point_fraction: float  # the same share of the points themselves
    # The index in BOXES of the obstacle each of OBSTACLE_POINTS belongs to.
    owners: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=np.int64))


class _AzimuthIndex:
    """Directions sorted by azimuth, to pick those in a window without a full pass."""

    def __init__(self, azimuth: np.ndarray):
        self.order = np.argsort(azimuth, kind="stable")
        self.sorted = azimuth[self.order]

    def select(self, window) -> np.ndarray:
        if window is None:
            return self.order
        start = (window[0] + math.pi) % (2.0 * math.pi) - math.pi
        end = start + window[1]
        lo = np.searchsorted(self.sorted, start)
        if end <= math.pi:
            return self.order[lo : np.searchsorted(self.sorted, end, side="right")]
        hi = np.searchsorted(self.sorted, end - 2.0 * math.pi, side="right")
        return np.concatenate([self.order[lo:], self.order[:hi]])


def render(
    xyz: np.ndarray,
    boxes: list,
    pattern: RayPattern,
    rng: np.random.Generator,
    fraction: float | None,
    obstacle_leaf: float,
    min_range: float,
    max_range: float,
    count_leaf: float = 0.0,
) -> Rendered:
    """Occlude XYZ by BOXES (front of the list first) and sample their surfaces, with
    as many boxes as make FRACTION of the output within range (all with None, none
    with 0). The share is counted in COUNT_LEAF voxels (0: points), as the localizer's
    voxel filter would see it."""
    ranges = np.linalg.norm(xyz, axis=1)
    in_range = (ranges >= min_range) & (ranges <= max_range)
    nothing = Rendered(np.ones(len(xyz), dtype=bool), np.zeros((0, 3)), 0, 0.0, 0.0)
    if not boxes or (fraction is not None and fraction <= 0.0):
        return nothing
    valid = np.isfinite(ranges) & (ranges > 0.0)
    with np.errstate(invalid="ignore", divide="ignore"):
        dirs = xyz / ranges[:, None]
    azimuth = np.arctan2(xyz[:, 1], xyz[:, 0])
    elevation = np.arcsin(np.clip(np.nan_to_num(dirs[:, 2]), -1.0, 1.0))
    windows = [azimuth_window(bound_of(box)) for box in boxes]
    reaches = [box_reach(bound_of(box)) for box in boxes]
    # Each box's own rays, half the leaf apart at its centre or half its far side,
    # whichever is farther: its surface is thinned to that leaf anyway.
    ray_sets, owners = [], []
    for j, (box, window, reach) in enumerate(zip(boxes, windows, reaches)):
        typical = max(float(np.linalg.norm(bound_of(box)[0])), 0.5 * reach[1])
        spacing = 0.5 * obstacle_leaf / typical if obstacle_leaf > 0.0 else 0.0
        rays_j = pattern.rays(window, rng, len(xyz), spacing, (reach[2], reach[3]))
        ray_sets.append(rays_j)
        owners.append(np.full(len(rays_j), j))
    rays = np.vstack(ray_sets)
    owner = np.concatenate(owners)
    ray_az = np.arctan2(rays[:, 1], rays[:, 0])
    ray_el = np.arcsin(np.clip(rays[:, 2], -1.0, 1.0))
    # Range image of the real returns: the nearest per cell hides synthetic returns
    # behind it. Occluded returns lie behind the obstacle, so counting them changes
    # nothing.
    cell = math.radians(RANGE_IMAGE_CELL_DEG)
    n_az = math.ceil(2.0 * math.pi / cell)
    n_el = math.ceil(math.pi / cell) + 1

    def cells(az, el):
        a = np.clip(((az + math.pi) / cell).astype(np.int64), 0, n_az - 1)
        e = np.clip(((el + math.pi / 2) / cell).astype(np.int64), 0, n_el - 1)
        return a * n_el + e

    nearest = np.full(n_az * n_el, np.inf)
    real_cells = cells(azimuth[valid], elevation[valid])
    order = np.lexsort((ranges[valid], real_cells))
    sorted_cells = real_cells[order]
    first = np.concatenate([[True], sorted_cells[1:] != sorted_cells[:-1]])
    nearest[sorted_cells[first]] = ranges[valid][order][first]
    ray_limit = nearest[cells(ray_az, ray_el)] + HIDE_MARGIN_M
    # The real points within range by count voxel, for the share as boxes are added.
    counted = np.flatnonzero(in_range & valid)
    if count_leaf > 0.0 and len(counted):
        _, voxel_of = np.unique(
            voxel_keys(xyz[counted], count_leaf), return_inverse=True
        )
        voxel_of = voxel_of.ravel()
    else:
        voxel_of = np.arange(len(counted))
    n_voxels = int(voxel_of.max()) + 1 if len(voxel_of) else 0
    real_index = _AzimuthIndex(np.where(valid, azimuth, 10.0))
    ray_index = _AzimuthIndex(ray_az)

    def cast(box, window, reach):
        near, _, bottom, top = reach
        # Only returns beyond the box's nearest point, within its elevation band and
        # azimuth span, can be hidden by it.
        idx = real_index.select(window)
        idx = idx[valid[idx] & (ranges[idx] > near)]
        idx = idx[(elevation[idx] >= bottom) & (elevation[idx] <= top)]
        t = shape_distance(dirs[idx], box) if len(idx) else np.zeros(0)
        idx, t = idx[np.isfinite(t)], t[np.isfinite(t)]
        # Every ray, of this box or another, that this box may catch.
        ridx = ray_index.select(window)
        ridx = ridx[(ray_el[ridx] >= bottom) & (ray_el[ridx] <= top)]
        rt = shape_distance(rays[ridx], box) if len(ridx) else np.zeros(0)
        return (idx, t), (ridx[np.isfinite(rt)], rt[np.isfinite(rt)])

    real_hit = np.full(len(xyz), np.inf)
    ray_hit = np.full(len(rays), np.inf)
    ray_box = np.full(len(rays), -1)  # the box each ray hits first
    added = 0

    def evaluate(k):
        nonlocal added
        for j in range(added, k):
            (idx, t), (ridx, rt) = cast(boxes[j], windows[j], reaches[j])
            real_hit[idx] = np.minimum(real_hit[idx], t)
            closer = rt < ray_hit[ridx]
            ray_box[ridx[closer]] = j
            ray_hit[ridx] = np.minimum(ray_hit[ridx], rt)
        added = max(added, k)
        hidden = real_hit < ranges
        shown = (owner < k) & np.isfinite(ray_hit) & (ray_hit <= ray_limit)
        shown_index = np.flatnonzero(shown)
        thin = voxel_thin_index(rays[shown] * ray_hit[shown, None], obstacle_leaf)
        points = rays[shown][thin] * ray_hit[shown][thin, None]
        owners = ray_box[shown_index[thin]]
        r_obs = np.linalg.norm(points, axis=1)
        mine = points[(r_obs >= min_range) & (r_obs <= max_range)]
        n_obs = voxel_count(mine, count_leaf)
        alive = ~hidden[counted]
        n_real = int(np.count_nonzero(np.bincount(voxel_of[alive], minlength=n_voxels)))
        n_points = int(alive.sum())
        return Rendered(
            ~hidden,
            points,
            k,
            n_obs / max(1, n_obs + n_real),
            len(mine) / max(1, len(mine) + n_points),
            owners,
        )

    if fraction is None:
        return evaluate(len(boxes))
    # The first of 1, 2, ..., 8, then steps of about 1.2 times, that reaches the share.
    k = 1
    while True:
        result = evaluate(k)
        if result.fraction >= fraction or k == len(boxes):
            return result
        k = min(len(boxes), k + 1 if k < 8 else math.ceil(k * 1.2))


# ----------------------------------------------------------------------------------
# PointCloud2


FLOAT_TYPES = {7: np.float32, 8: np.float64}


def cloud_arrays(msg):
    """(raw rows (N, point_step) uint8, xyz (N, 3) float64, field offsets/types)."""
    fields = {f.name: (f.offset, f.datatype) for f in msg.fields}
    n = msg.width * msg.height
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    raw = raw[: n * msg.point_step].reshape(n, msg.point_step)
    if msg.row_step != msg.width * msg.point_step and msg.height > 1:
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, -1)
        raw = raw[:, : msg.width * msg.point_step].reshape(n, msg.point_step)
    xyz = np.empty((n, 3))
    for i, name in enumerate("xyz"):
        offset, datatype = fields[name]
        dtype = FLOAT_TYPES[datatype]
        width = np.dtype(dtype).itemsize
        xyz[:, i] = raw[:, offset : offset + width].copy().view(dtype).ravel()
    return raw, xyz, fields


def compose_rows(raw, xyz, keep, obstacle_points, fields):
    """Kept rows, then one row per obstacle point copied from the real point nearest
    in azimuth (so time, ring and intensity stay plausible) with its xyz replaced."""
    kept = raw[keep]
    if not len(obstacle_points) or not len(kept):
        return np.ascontiguousarray(kept)
    az = np.arctan2(xyz[keep, 1], xyz[keep, 0])
    order = np.argsort(az)
    target = np.arctan2(obstacle_points[:, 1], obstacle_points[:, 0])
    pos = np.clip(np.searchsorted(az[order], target), 0, len(order) - 1)
    rows = kept[order[pos]].copy()
    for i, name in enumerate("xyz"):
        offset, datatype = fields[name]
        dtype = FLOAT_TYPES[datatype]
        width = np.dtype(dtype).itemsize
        rows[:, offset : offset + width] = (
            obstacle_points[:, i].astype(dtype).view(np.uint8).reshape(-1, width)
        )
    return np.ascontiguousarray(np.vstack([kept, rows]))


# ----------------------------------------------------------------------------------
# Map files, for --map and --sensor-height auto


def read_map_points(path) -> np.ndarray:
    """x, y, z of a binary float32 PLY or a binary PCD."""
    data = Path(path).read_bytes()
    if str(path).endswith(".ply"):
        end = data.index(b"end_header\n") + len(b"end_header\n")
        header = data[:end].decode(errors="replace").splitlines()
        count = int(
            next(h for h in header if h.startswith("element vertex")).split()[2]
        )
        props = [h.split()[2] for h in header if h.startswith("property float")]
        if len(props) != sum(h.startswith("property") for h in header):
            raise ValueError(f"{path}: only float PLY properties are supported")
        values = np.frombuffer(data, np.float32, count * len(props), end)
        values = values.reshape(count, len(props))
        return values[:, [props.index(c) for c in "xyz"]].astype(float)
    lines, pos = [], 0
    while True:
        end = data.index(b"\n", pos)
        lines.append(data[pos:end].decode(errors="replace"))
        pos = end + 1
        if lines[-1].startswith("DATA"):
            break
    header = {line.split()[0]: line.split()[1:] for line in lines if line.split()}
    if header["DATA"][0] != "binary" or set(header["SIZE"]) != {"4"}:
        raise ValueError(f"{path}: only binary float32 PCD is supported")
    fields = header["FIELDS"]
    count = int(header["POINTS"][0])
    values = np.frombuffer(data, np.float32, count * len(fields), pos)
    values = values.reshape(count, len(fields))
    return values[:, [fields.index(c) for c in "xyz"]].astype(float)


def tum_line(stamp: float, rotation: np.ndarray, position: np.ndarray) -> str:
    """One TUM row (t x y z qx qy qz qw) for a pose."""
    m = rotation
    w = math.sqrt(max(0.0, 1.0 + m[0, 0] + m[1, 1] + m[2, 2])) / 2.0
    x = math.copysign(
        math.sqrt(max(0.0, 1.0 + m[0, 0] - m[1, 1] - m[2, 2])) / 2.0, m[2, 1] - m[1, 2]
    )
    y = math.copysign(
        math.sqrt(max(0.0, 1.0 - m[0, 0] + m[1, 1] - m[2, 2])) / 2.0, m[0, 2] - m[2, 0]
    )
    z = math.copysign(
        math.sqrt(max(0.0, 1.0 - m[0, 0] - m[1, 1] + m[2, 2])) / 2.0, m[1, 0] - m[0, 1]
    )
    p = position
    return (
        f"{stamp:.9f} {p[0]:.6f} {p[1]:.6f} {p[2]:.6f} {x:.9f} {y:.9f} {z:.9f} {w:.9f}"
    )


def estimate_sensor_height(xyz: np.ndarray, rotation: np.ndarray) -> float:
    """Height of the sensor over the ground from one scan: the median map-frame height
    of the lowest third of the returns 2-10 m away horizontally."""
    world = xyz @ rotation.T
    horizontal = np.hypot(world[:, 0], world[:, 1])
    near = np.sort(world[(horizontal > 2.0) & (horizontal < 10.0), 2])
    if len(near) < 50:
        return 0.0
    return float(-np.median(near[: len(near) // 3]))


# ----------------------------------------------------------------------------------
# The node


class Injector:
    """Everything but the ROS plumbing: one scan in, one scan out."""

    def __init__(self, args, traj: Trajectory, occupancy: MapOccupancy | None):
        self.args = args
        self.traj = traj
        self.occupancy = occupancy
        self.pattern = RayPattern.parse(args.pattern)
        if args.ground_z is not None:
            self.sensor_height = ("z", float(args.ground_z))
        elif args.sensor_height == "auto":
            self.sensor_height = None
        else:
            self.sensor_height = float(args.sensor_height)
        # As given (None: auto), for a crowd that starts later (below).
        self.configured_height = self.sensor_height
        self.active = None
        self.first_stamp = None
        if args.active:
            a, _, b = args.active.partition(":")
            self.active = (float(a or "-inf"), float(b or "inf"))
        self.crowd = None
        if args.scenario == "parked" and not traj.complete:
            raise ValueError(
                "parked needs the whole route: use --gt (e.g. a trajectory saved with "
                "--save-trajectory from a clean run)"
            )
        if args.scenario in SIMULATED and getattr(args, "fraction", None) is not None:
            hint = "; use --people" if args.scenario == "pedestrians" else ""
            raise ValueError(f"--fraction does not apply to {args.scenario}{hint}")
        if args.scenario in SIMULATED and traj.complete:
            self.crowd = self._simulation()
            self._crowd_lock = threading.Lock()
            # Simulate the whole run in the background; a scan waits only if it
            # gets ahead of it.
            self._crowd_thread = threading.Thread(
                target=self._advance_crowd, args=(traj.t[-1],), daemon=True
            )
            self._crowd_thread.start()

    def _simulation(self):
        """The scenario's population, from the first pose of the trajectory."""
        args = self.args
        if args.scenario == "traffic":
            height = self.configured_height
            if height is None:
                height = PedestrianCrowd.FALLBACK_HEIGHT_M
                if self.occupancy is not None:
                    _, p = self.traj.pose(self.traj.start)
                    ground = self.occupancy.ground_z(p[0], p[1])
                    if ground is not None:
                        height = float(p[2] - ground)
            return Traffic(args.seed, self.traj, self.occupancy, height)
        smooth = getattr(args, "people_motion", "stepped") == "smooth"
        return (SmoothCrowd if smooth else PedestrianCrowd)(
            args.seed,
            self.traj,
            getattr(args, "people", 0) or 0,
            self.occupancy,
            self.configured_height,
        )

    def _advance_crowd(self, end: float) -> None:
        stamp = self.crowd.t0
        while stamp < end:
            stamp = min(end, stamp + 5.0)
            with self._crowd_lock:
                self.crowd.advance_to(stamp)

    def crowd_obstacles(self, stamp: float) -> list[Obstacle]:
        with self._crowd_lock:
            return self.crowd.obstacles(stamp)

    def _scenario_obstacles(self, stamp: float, position: np.ndarray):
        return [
            o
            for o in (
                replace(o, ident=i)
                for i, o in enumerate(
                    scenario_obstacles(
                        self.args.scenario,
                        stamp,
                        self.traj,
                        self.args.seed,
                        self.sensor_height,
                    )
                )
            )
            if math.hypot(o.x - position[0], o.y - position[1]) < OBSTACLE_RANGE_M
            and placement_ok(o, position[:2], self.occupancy)
        ]

    def process(self, stamp: float, xyz: np.ndarray):
        """(Rendered or None, the obstacles considered) for one scan."""
        if not self.traj.covers(stamp):
            return None, []
        rotation, position = self.traj.pose(stamp)
        if self.sensor_height is None:
            # From the map where there is one: an upright MID-360 sees no ground
            # within 10 m from 1.3 m up, so the scan alone under-estimates it.
            ground = (
                self.occupancy.ground_z(position[0], position[1])
                if self.occupancy is not None
                else None
            )
            self.sensor_height = (
                float(position[2] - ground)
                if ground is not None
                else estimate_sensor_height(xyz, rotation)
            )
            print(
                f"sensor height {self.sensor_height:.2f} m", file=sys.stderr, flush=True
            )
        if self.first_stamp is None:
            self.first_stamp = stamp
        elapsed = stamp - self.first_stamp
        if self.active and not self.active[0] <= elapsed <= self.active[1]:
            return None, []
        if self.crowd is None and self.args.scenario in SIMULATED:
            # A growing trajectory: the simulation starts at its first pose and goes
            # step by step as the scans come (no background thread). Its ground is the
            # one it would get with --gt: the map's, the given --sensor-height, else
            # 1.5 m under the first pose.
            self.crowd = self._simulation()
            self._crowd_lock = threading.Lock()
        if self.crowd is not None:
            # Placed by the simulation clear of the map and the sensor: all of them,
            # with no placement test that could drop one near the sensor.
            obstacles = [
                o
                for o in self.crowd_obstacles(stamp)
                if math.hypot(o.x - position[0], o.y - position[1]) < OBSTACLE_RANGE_M
                # A vehicle the sensor itself has walked into.
                and (o.kind == "pedestrian" or placement_ok(o, position[:2], None, 0.2))
            ]
        else:
            obstacles = self._scenario_obstacles(stamp, position)
        shape = getattr(self.args, "person_shape", "box")
        boxes = [obstacle_in_sensor(o, rotation, position, shape) for o in obstacles]
        rng = _rng(self.args.seed, 99, round(stamp * 1000))
        rendered = render(
            xyz,
            boxes,
            self.pattern,
            rng,
            self.args.fraction,
            self.args.obstacle_leaf,
            self.args.min_range,
            self.args.max_range,
            self.args.count_leaf,
        )
        return rendered, obstacles


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--input", required=True, help="cloud topic to read")
    parser.add_argument("--output", required=True, help="cloud topic to publish")
    reference = parser.add_mutually_exclusive_group(required=True)
    reference.add_argument(
        "--gt",
        type=Path,
        help="TUM trajectory of the sensor (ground truth or a clean run's poses)",
    )
    reference.add_argument(
        "--reference-frame",
        help="no ground truth: the sensor's pose in this TF frame at each scan "
        "(odom from the odometry is safest; map from the localizer feeds its own "
        "output back)",
    )
    parser.add_argument(
        "--sensor-frame",
        help="the sensor's TF frame (default: the cloud's header.frame_id)",
    )
    parser.add_argument(
        "--fixed-frame",
        help="with --reference-frame: look the pose up through this frame, taking "
        "the reference frame at its latest time (e.g. odom, for --reference-frame "
        "map: the localizer's map -> odom of the scan does not exist yet)",
    )
    parser.add_argument(
        "--tf-timeout",
        type=float,
        default=0.3,
        help="seconds to wait for the scan's pose in TF; else it passes unchanged",
    )
    parser.add_argument(
        "--tf-tolerance",
        type=float,
        default=0.05,
        help="seconds: take the latest pose in TF if it is this close to the scan "
        "(odometry often stamps its pose a little before the cloud)",
    )
    parser.add_argument(
        "--save-trajectory",
        type=Path,
        help="write the reference pose of each scan here (TUM), e.g. for --gt",
    )
    parser.add_argument("--scenario", required=True, choices=SCENARIOS + SIMULATED)
    parser.add_argument("--fraction", type=float, help="obstacle share of the points")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument(
        "--people",
        type=int,
        default=60,
        help="pedestrians: the size of the walking population (all rendered)",
    )
    parser.add_argument(
        "--person-shape",
        choices=("box", "human"),
        default="box",
        help="pedestrians as 0.5 x 0.5 x 1.7 m boxes (the default), or as a body: "
        "legs, torso, shoulders, arms and head, 1.6-1.8 m tall, walking",
    )
    parser.add_argument(
        "--people-motion",
        choices=("stepped", "smooth"),
        default="stepped",
        help="pedestrians: stepped (the default, as in the published benchmarks) turns "
        "people on the spot; smooth turns and speeds up gradually, slows for walls and "
        "turns back at ledges",
    )
    parser.add_argument(
        "--pattern",
        help="rings:EL_MIN:EL_MAX:RINGS:AZ_STEP_DEG or random:EL_MIN:EL_MAX[:COUNT] "
        f"(default {DEFAULT_PATTERN}, or --sensor's)",
    )
    parser.add_argument(
        "--sensor",
        choices=sorted(SENSOR_PRESETS),
        help="a scan pattern preset (approximate); --pattern overrides it",
    )
    parser.add_argument("--obstacle-leaf", type=float, default=0.0)
    parser.add_argument("--count-leaf", type=float, default=0.0)
    parser.add_argument("--min-range", type=float, default=0.5)
    parser.add_argument("--max-range", type=float, default=100.0)
    parser.add_argument(
        "--sensor-height",
        default="auto",
        help="over the ground, m (auto: from --map under the first pose, else a scan)",
    )
    parser.add_argument("--ground-z", type=float, help="a level ground at this map z")
    parser.add_argument("--map", type=Path, help="skip obstacles that cut this map")
    parser.add_argument("--active", help="START:END seconds from the first scan")
    parser.add_argument("--log", type=Path)
    parser.add_argument(
        "--label-topic",
        help="also publish each scan's obstacle points alone on this topic (the "
        "same header and fields; they are the last rows of the output cloud), "
        "e.g. to score a filter",
    )
    parser.add_argument(
        "--objects-topic",
        help="publish the obstacles of each scan as a vision_msgs/Detection3DArray "
        "(ground truth for a detector): header.stamp the scan's, header.frame_id "
        "--objects-frame, one Detection3D per obstacle with at least "
        "--objects-min-points of the scan's injected points (box centre and yaw, "
        "size, id = the obstacle's id as a string, class_id person, car or truck), "
        "just before the scan",
    )
    parser.add_argument(
        "--objects-all-topic",
        help="the same for every obstacle in range, seen or not",
    )
    parser.add_argument(
        "--objects-min-points",
        type=int,
        default=10,
        help="points of the scan an obstacle needs to count as visible (default 10)",
    )
    parser.add_argument(
        "--objects-frame",
        default="map",
        help="header.frame_id of the objects: the frame of --gt or --reference-frame "
        "poses (default map)",
    )
    parser.add_argument("--reliable", action="store_true", help="reliable subscription")
    args = parser.parse_args(argv)
    args.pattern = resolve_pattern(args.pattern, args.sensor)
    return args


def resolve_pattern(pattern: str | None, sensor: str | None) -> str:
    """--pattern if given, else --sensor's preset, else the default (a VLS-128)."""
    if pattern:
        return pattern
    if sensor:
        return SENSOR_PRESETS[sensor]
    return DEFAULT_PATTERN


def strip_ros_args(argv: list[str]) -> list[str]:
    """ARGV without the ``--ros-args ... [--]`` blocks that ros2 run and launch add."""
    out, inside = [], False
    for arg in argv:
        if arg == "--ros-args":
            inside = True
        elif inside and arg == "--":
            inside = False
        elif not inside:
            out.append(arg)
    return out


class TfReference:
    """The sensor's pose in a reference frame at a scan stamp, from TF.

    An odometry publishes the pose of a scan only after it has the scan, and often
    stamped a little before the cloud's header (at its first or last point). So the
    exact stamp is tried first, then the latest pose if it is within TOLERANCE of the
    scan, waiting up to TIMEOUT for either. After a scan without a pose, scans wait
    at most RETRY_WAIT_SEC until one has a pose again, so a stalled odometry does
    not hold every scan back by the full timeout.
    """

    RETRY_WAIT_SEC = 0.05

    def __init__(self, node, frame, fixed_frame=None, timeout=0.3, tolerance=0.05):
        from tf2_ros import Buffer, TransformListener

        self.frame = frame
        self.fixed_frame = fixed_frame
        self.timeout = timeout
        self.tolerance = tolerance
        self.buffer = Buffer()
        # Its own thread: a lookup waits inside the cloud callback.
        self.listener = TransformListener(self.buffer, node, spin_thread=True)
        self.failures = 0
        self.last_ok = True

    def _once(self, sensor_frame: str, stamp):
        from rclpy.time import Time

        if self.fixed_frame:
            return self.buffer.lookup_transform_full(
                self.frame, Time(), sensor_frame, stamp, self.fixed_frame
            )
        try:
            return self.buffer.lookup_transform(self.frame, sensor_frame, stamp)
        except Exception:  # try the latest pose instead
            latest = self.buffer.lookup_transform(self.frame, sensor_frame, Time())
            got = Time.from_msg(latest.header.stamp).nanoseconds * 1e-9
            if abs(got - stamp.nanoseconds * 1e-9) <= self.tolerance:
                return latest
            raise

    def lookup(self, sensor_frame: str, stamp_msg):
        """(position, quaternion xyzw) or None, with the reason printed once in a
        while."""
        from rclpy.time import Time

        stamp = Time.from_msg(stamp_msg)
        wait = self.timeout if self.last_ok else min(self.timeout, self.RETRY_WAIT_SEC)
        deadline = time.monotonic() + wait
        while True:
            try:
                tf = self._once(sensor_frame, stamp)
                break
            except Exception as error:  # noqa: BLE001 - any TF failure passes the scan
                if time.monotonic() < deadline:
                    time.sleep(0.005)
                    continue
                self.failures += 1
                self.last_ok = False
                if self.failures in (1, 10, 100) or self.failures % 1000 == 0:
                    print(
                        f"no {self.frame} -> {sensor_frame} pose for a scan "
                        f"({self.failures} so far), passed unchanged: {error}",
                        file=sys.stderr,
                        flush=True,
                    )
                return None
        self.last_ok = True
        t, r = tf.transform.translation, tf.transform.rotation
        return (t.x, t.y, t.z), (r.x, r.y, r.z, r.w)


def main(argv=None) -> int:
    ros_argv = list(sys.argv if argv is None else [sys.argv[0], *argv])
    args = parse_args(strip_ros_args(ros_argv[1:]))
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2

    traj = Trajectory.load(args.gt) if args.gt else GrowingTrajectory()
    if args.reference_frame and args.map:
        print(
            f"--map must be in the reference frame {args.reference_frame!r}: "
            "skip it unless the map is in that frame",
            file=sys.stderr,
            flush=True,
        )
    occupancy = MapOccupancy(read_map_points(args.map)) if args.map else None
    try:
        injector = Injector(args, traj, occupancy)
    except ValueError as error:
        print(f"dynamic_obstacles.py: {error}", file=sys.stderr)
        return 2
    saved = (
        args.save_trajectory.open("w", encoding="utf-8")
        if args.save_trajectory
        else None
    )
    log = args.log.open("w", newline="", encoding="utf-8") if args.log else None
    writer = None
    if log:
        writer = csv.writer(log)
        writer.writerow(
            [
                "stamp",
                "points_in",
                "points_out",
                "obstacle_points",
                "point_fraction",
                "fraction",
                "obstacles_shown",
                "obstacles_considered",
                "ms",
            ]
        )

    rclpy.init(args=ros_argv)
    node = Node("dynamic_obstacles")
    tf_reference = (
        TfReference(
            node,
            args.reference_frame,
            args.fixed_frame,
            args.tf_timeout,
            args.tf_tolerance,
        )
        if args.reference_frame
        else None
    )
    publisher = node.create_publisher(
        PointCloud2,
        args.output,
        QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
    )

    objects_publisher = objects_all_publisher = None
    if args.objects_topic or args.objects_all_topic:
        try:
            import vision_msgs.msg  # noqa: F401
        except ImportError:
            print(
                "--objects-topic needs vision_msgs: "
                "sudo apt install ros-$ROS_DISTRO-vision-msgs",
                file=sys.stderr,
            )
            return 2
        from vision_msgs.msg import Detection3DArray

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        if args.objects_topic:
            objects_publisher = node.create_publisher(
                Detection3DArray, args.objects_topic, reliable
            )
        if args.objects_all_topic:
            objects_all_publisher = node.create_publisher(
                Detection3DArray, args.objects_all_topic, reliable
            )

    label_publisher = (
        node.create_publisher(
            PointCloud2,
            args.label_topic,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        if args.label_topic
        else None
    )

    def on_cloud(msg):
        began = time.perf_counter()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        raw, xyz, fields = cloud_arrays(msg)
        finite = np.isfinite(xyz).all(axis=1)
        pose_ok = True
        if tf_reference is not None:
            pose = tf_reference.lookup(
                args.sensor_frame or msg.header.frame_id, msg.header.stamp
            )
            pose_ok = pose is not None and traj.add(stamp, *pose)
        if saved and pose_ok:
            if tf_reference is not None:
                saved.write(traj.tum_row() + "\n")
            elif traj.covers(stamp):
                rotation, position = traj.pose(stamp)
                saved.write(tum_line(stamp, rotation, position) + "\n")
            saved.flush()
        if pose_ok:
            rendered, obstacles = injector.process(
                stamp, np.where(finite[:, None], xyz, 0.0)
            )
        else:
            rendered, obstacles = None, []
        out = PointCloud2()
        out.header = msg.header
        out.fields = msg.fields
        out.is_bigendian = msg.is_bigendian
        out.point_step = msg.point_step
        out.is_dense = False
        if rendered is None:
            rows = raw
            stats = (0, 0.0, 0.0, 0)
        else:
            rows = compose_rows(
                raw, xyz, rendered.keep & finite, rendered.obstacle_points, fields
            )
            stats = (
                len(rendered.obstacle_points),
                rendered.point_fraction,
                rendered.fraction,
                rendered.shown,
            )
        out.height = 1
        out.width = len(rows)
        out.row_step = out.width * out.point_step
        out.data = rows.tobytes()
        if label_publisher is not None:
            # Published first, so a subscriber has it before the scan.
            labels = PointCloud2()
            labels.header = msg.header
            labels.fields = msg.fields
            labels.is_bigendian = msg.is_bigendian
            labels.point_step = msg.point_step
            labels.is_dense = False
            # compose_rows appends the obstacle rows after the kept real ones (and
            # drops them only when no real point is kept).
            count = stats[0] if len(rows) > stats[0] else 0
            labels.height = 1
            labels.width = count
            labels.row_step = count * msg.point_step
            labels.data = rows[len(rows) - count :].tobytes()
            label_publisher.publish(labels)
        if objects_publisher is not None or objects_all_publisher is not None:
            # Also before the scan. Obstacles not rendered (outside the trajectory,
            # the active window) are no ground truth.
            shape = getattr(args, "person_shape", "box")
            owners = rendered.owners if rendered is not None else np.zeros(0, int)
            rendered_obstacles = obstacles[: rendered.shown] if rendered else []
            for target, minimum in (
                (objects_publisher, args.objects_min_points),
                (objects_all_publisher, 0),
            ):
                if target is not None:
                    target.publish(
                        objects_message(
                            object_boxes(rendered_obstacles, owners, minimum, shape),
                            msg.header.stamp,
                            args.objects_frame,
                        )
                    )
        publisher.publish(out)
        if writer:
            writer.writerow(
                [
                    f"{stamp:.6f}",
                    len(xyz),
                    len(rows),
                    stats[0],
                    f"{stats[1]:.4f}",
                    f"{stats[2]:.4f}",
                    stats[3],
                    len(obstacles),
                    f"{1000 * (time.perf_counter() - began):.1f}",
                ]
            )
            log.flush()

    qos = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE
        if args.reliable
        else ReliabilityPolicy.BEST_EFFORT,
    )
    node.create_subscription(PointCloud2, args.input, on_cloud, qos)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if log:
            log.close()
        if saved:
            saved.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
