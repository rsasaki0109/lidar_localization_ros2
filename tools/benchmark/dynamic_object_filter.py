#!/usr/bin/env python3
"""Remove tracked moving objects from LiDAR scans before registration (experiment).

A prefilter between a cloud source and the localizer: cloud in, filtered cloud out.
Per scan it

1. takes the sensor's pose in the map from the odometry prediction: the localizer's
   last ``map -> odom`` (the latest on TF, not this scan's registration) composed
   with ``odom -> sensor`` at the scan stamp. Without it the scan passes unchanged;
2. picks the off-map candidates: points at least ``--off-map-m`` from the map (a
   voxel test against the map loaded once, see MapIndex) between
   ``--ground-clearance-m`` and ``--max-height-m`` above the map's local ground;
3. clusters them (connected cells of ``--cluster-cell-m`` in x, y) and keeps the
   clusters of plausible size, from a person to a bus;
4. tracks the clusters in the map frame (greedy nearest-neighbour association
   within ``--gate-m``, widened by ``--gate-growth-mps`` with the time since a track
   was last seen; a constant-velocity Kalman filter per track);
5. removes the points of clusters whose track is confirmed dynamic: seen in at least
   ``--min-track-scans`` scans and moving faster than ``--dynamic-speed-mps`` over
   ``--speed-window-sec`` (window displacement and filtered velocity both), or
   displaced more than ``--dynamic-displacement-m`` from where it was first seen.
   A track once dynamic stays dynamic (a walker who stops is still not map).
   Clusters within ``--near-track-m`` of a dynamic track's prediction go too. Static
   off-map clusters are kept: that is the difference from the localizer's
   map-distance filter. If more than ``--max-removed-ratio`` of the scan would go,
   only the most confident clusters (longest dynamic) are removed, up to it.
   ``--expand-removal true`` also removes the other points in a removed cluster's
   cells from ``--expand-min-height-m`` over the ground (legs near the ground).

Measured on Koide 02b with a simulated crowd (docs/benchmark.md, "Removing tracked
moving objects before registration"): it finds the people while the pose is good,
but did not make the localization more robust there. An experiment, not a product.

``--labels TOPIC`` reads a cloud of the obstacle points a scan was given (from
``dynamic_obstacles.py --label-topic``, which appends them after the real points),
only to score the filter: the log then counts the removed points that were injected.

``--log CSV`` writes one row per scan: points in, candidates, clusters, tracks,
confirmed dynamic tracks, points removed, the time taken and, with labels, the
injected points and those of them removed.

The core (MapIndex, Tracker, DynamicObjectFilter) needs only numpy.

usage: dynamic_object_filter.py --input T_in --output T --map MAP
                                [--map-frame map] [--odom-frame odom]
                                [--labels T_labels] [--log CSV] [--tracks-topic T]
"""

from __future__ import annotations

import argparse
import csv
import sys
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

# Voxel keys: three signed 21-bit integers packed into an int64.
_KEY_BITS = 21
_KEY_OFFSET = 1 << (_KEY_BITS - 1)
_KEY_MASK = (1 << _KEY_BITS) - 1


def pack_keys(ijk: np.ndarray) -> np.ndarray:
    """(N, 2 or 3) integer cell indices -> (N,) int64 keys."""
    ijk = np.asarray(ijk, dtype=np.int64) + _KEY_OFFSET
    key = ijk[:, 0] & _KEY_MASK
    for column in range(1, ijk.shape[1]):
        key = (key << _KEY_BITS) | (ijk[:, column] & _KEY_MASK)
    return key


def _in_sorted(sorted_keys: np.ndarray, keys: np.ndarray) -> np.ndarray:
    if not len(sorted_keys):
        return np.zeros(len(keys), dtype=bool)
    pos = np.searchsorted(sorted_keys, keys)
    pos = np.minimum(pos, len(sorted_keys) - 1)
    return sorted_keys[pos] == keys


@dataclass
class FilterParams:
    off_map_m: float = 0.2
    ground_cell_m: float = 1.0
    ground_search_cells: int = 3
    ground_clearance_m: float = 0.2
    max_height_m: float = 4.0
    min_range_m: float = 1.0
    max_range_m: float = 40.0
    cluster_cell_m: float = 0.3
    min_cluster_points: int = 5
    max_cluster_extent_m: float = 12.0
    max_cluster_area_m2: float = 35.0
    gate_m: float = 1.0
    gate_growth_mps: float = 1.5
    max_coast_sec: float = 1.5
    min_track_scans: int = 5
    dynamic_speed_mps: float = 0.3
    speed_window_sec: float = 0.5
    dynamic_displacement_m: float = 1.0
    near_track_m: float = 0.5
    expand_removal: bool = False
    expand_min_height_m: float = 0.1
    max_removed_ratio: float = 0.5
    accel_noise: float = 2.0
    measurement_noise_m: float = 0.15


class MapIndex:
    """Which points lie off the map, and the map's ground under a place.

    The map is cut into voxels of ``off_map_m``; a point is near the map when its
    voxel or one of the 26 around it holds a map point. So a point called off-map is
    at least ``off_map_m`` from every map point, and one called near is within
    ``2 * sqrt(3) * off_map_m`` of one (closer in most places). The ground is the
    lowest map voxel in each ``ground_cell_m`` column, searched up to
    ``ground_search_cells`` columns away where a column is empty.
    """

    def __init__(self, points: np.ndarray, params: FilterParams):
        self.leaf = float(params.off_map_m)
        self.ground_cell = float(params.ground_cell_m)
        self.search_cells = int(params.ground_search_cells)
        points = np.asarray(points, dtype=float)
        points = points[np.isfinite(points).all(axis=1)]
        cells = np.unique(np.floor(points / self.leaf).astype(np.int64), axis=0)
        offsets = np.array(
            [(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1)],
            dtype=np.int64,
        )
        near = [pack_keys(cells + offset) for offset in offsets]
        self.near_keys = np.unique(np.concatenate(near))
        # Ground: the lowest voxel centre per column.
        centres_z = (cells[:, 2] + 0.5) * self.leaf
        columns = np.floor((cells[:, :2] + 0.5) * self.leaf / self.ground_cell).astype(
            np.int64
        )
        column_keys = pack_keys(columns)
        order = np.lexsort((centres_z, column_keys))
        column_keys, centres_z = column_keys[order], centres_z[order]
        first = np.ones(len(column_keys), dtype=bool)
        first[1:] = column_keys[1:] != column_keys[:-1]
        self.ground_keys = column_keys[first]
        self.ground_z = centres_z[first]
        self.voxels = len(cells)

    def off_map(self, points: np.ndarray) -> np.ndarray:
        keys = pack_keys(np.floor(points / self.leaf).astype(np.int64))
        return ~_in_sorted(self.near_keys, keys)

    def _column(self, ij: np.ndarray):
        keys = pack_keys(ij)
        pos = np.minimum(
            np.searchsorted(self.ground_keys, keys), len(self.ground_keys) - 1
        )
        hit = self.ground_keys[pos] == keys
        return hit, self.ground_z[pos]

    def ground(self, xy: np.ndarray) -> np.ndarray:
        """The map's ground z under each (x, y); NaN where none is near."""
        ij = np.floor(np.asarray(xy) / self.ground_cell).astype(np.int64)
        out = np.full(len(ij), np.nan)
        if not len(self.ground_keys) or not len(ij):
            return out
        hit, z = self._column(ij)
        out[hit] = z[hit]
        for ring in range(1, self.search_cells + 1):
            missing = np.flatnonzero(np.isnan(out))
            if not len(missing):
                break
            best = np.full(len(missing), np.inf)
            for di in range(-ring, ring + 1):
                for dj in range(-ring, ring + 1):
                    if max(abs(di), abs(dj)) != ring:
                        continue
                    hit, z = self._column(ij[missing] + np.array([di, dj]))
                    best = np.where(hit, np.minimum(best, z), best)
            found = np.isfinite(best)
            out[missing[found]] = best[found]
        return out


def cluster_cells(xy: np.ndarray, cell: float) -> np.ndarray:
    """Connected components of the occupied (x, y) cells (8-neighbourhood): one
    label per point, 0..K-1."""
    if not len(xy):
        return np.zeros(0, dtype=np.int64)
    ij = np.floor(xy / cell).astype(np.int64)
    keys = pack_keys(ij)
    unique, inverse = np.unique(keys, return_inverse=True)
    unique_ij = ij[np.unique(inverse, return_index=True)[1]]
    n = len(unique)
    a_list, b_list = [], []
    for offset in ((1, 0), (0, 1), (1, 1), (1, -1)):
        neighbour = pack_keys(unique_ij + np.array(offset))
        pos = np.minimum(np.searchsorted(unique, neighbour), n - 1)
        hit = unique[pos] == neighbour
        a_list.append(np.flatnonzero(hit))
        b_list.append(pos[hit])
    a = np.concatenate(a_list)
    b = np.concatenate(b_list)
    labels = np.arange(n)
    while len(a):
        low = np.minimum(labels[a], labels[b])
        before = labels.copy()
        np.minimum.at(labels, a, low)
        np.minimum.at(labels, b, low)
        while True:  # pointer jumping
            jumped = labels[labels]
            if np.array_equal(jumped, labels):
                break
            labels = jumped
        if np.array_equal(before, labels):
            break
    _, compact = np.unique(labels, return_inverse=True)
    return compact[inverse]


@dataclass
class Track:
    id: int
    x: np.ndarray  # px, py, vx, vy
    P: np.ndarray
    stamp: float
    first_xy: np.ndarray
    hits: int = 1
    updated: float = 0.0  # stamp of the last measurement
    dynamic: bool = False
    dynamic_scans: int = 0
    history: deque = field(default_factory=lambda: deque(maxlen=64))


class Tracker:
    """Constant-velocity Kalman tracks of cluster centroids in the map's x, y."""

    def __init__(self, params: FilterParams):
        self.params = params
        self.tracks: list[Track] = []
        self.next_id = 0

    def _predict(self, track: Track, stamp: float) -> None:
        dt = max(0.0, stamp - track.stamp)
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = self.params.accel_noise**2
        G = np.array([[0.5 * dt * dt, 0], [0, 0.5 * dt * dt], [dt, 0], [0, dt]])
        track.x = F @ track.x
        track.P = F @ track.P @ F.T + q * (G @ G.T)
        track.stamp = stamp

    def _correct(self, track: Track, z: np.ndarray) -> None:
        H = np.zeros((2, 4))
        H[0, 0] = H[1, 1] = 1.0
        R = np.eye(2) * self.params.measurement_noise_m**2
        S = H @ track.P @ H.T + R
        K = track.P @ H.T @ np.linalg.inv(S)
        track.x = track.x + K @ (z - H @ track.x)
        track.P = (np.eye(4) - K @ H) @ track.P

    def associate(self, predicted: np.ndarray, centroids: np.ndarray, gates=None):
        """Greedy nearest-neighbour pairs (track index, cluster index) within each
        track's gate (default ``gate_m``), closest first."""
        if not len(predicted) or not len(centroids):
            return []
        if gates is None:
            gates = np.full(len(predicted), self.params.gate_m)
        d = np.linalg.norm(predicted[:, None, :] - centroids[None, :, :], axis=2)
        d = np.where(d <= np.asarray(gates)[:, None], d, np.inf)
        pairs = []
        used_t, used_c = set(), set()
        for flat in np.argsort(d, axis=None):
            ti, ci = divmod(int(flat), d.shape[1])
            if not np.isfinite(d[ti, ci]):
                break
            if ti in used_t or ci in used_c:
                continue
            pairs.append((ti, ci))
            used_t.add(ti)
            used_c.add(ci)
        return pairs

    def _decide(self, track: Track) -> None:
        p = self.params
        if track.dynamic:
            track.dynamic_scans += 1
            return
        if track.hits < p.min_track_scans:
            return
        now_t, now_xy = track.history[-1]
        old = None
        for t, xy in track.history:
            if now_t - t >= p.speed_window_sec:
                old = (t, xy)
            else:
                break
        moving = False
        if old is not None:
            window_speed = np.linalg.norm(now_xy - old[1]) / (now_t - old[0])
            moving = (
                window_speed >= p.dynamic_speed_mps
                and np.linalg.norm(track.x[2:]) >= p.dynamic_speed_mps
            )
        displaced = np.linalg.norm(track.x[:2] - track.first_xy) >= (
            p.dynamic_displacement_m
        )
        if moving or displaced:
            track.dynamic = True
            track.dynamic_scans = 1

    def update(self, stamp: float, centroids: np.ndarray) -> list[Track | None]:
        """Advance to STAMP with these cluster centroids; the track of each."""
        self.tracks = [
            t for t in self.tracks if stamp - t.updated <= self.params.max_coast_sec
        ]
        for track in self.tracks:
            self._predict(track, stamp)
        predicted = np.array([t.x[:2] for t in self.tracks]).reshape(-1, 2)
        # The gate widens with the time since a track's last measurement (a gap in
        # the scans, or a track not seen for a few).
        gates = np.array(
            [
                self.params.gate_m
                + self.params.gate_growth_mps * max(0.0, stamp - t.updated - 0.1)
                for t in self.tracks
            ]
        )
        pairs = self.associate(predicted, centroids, gates)
        assigned: list[Track | None] = [None] * len(centroids)
        for ti, ci in pairs:
            track = self.tracks[ti]
            self._correct(track, centroids[ci])
            track.hits += 1
            track.updated = stamp
            track.history.append((stamp, track.x[:2].copy()))
            self._decide(track)
            assigned[ci] = track
        for ci in range(len(centroids)):
            if assigned[ci] is None:
                P = np.diag([0.2**2, 0.2**2, 1.5**2, 1.5**2])
                track = Track(
                    self.next_id,
                    np.array([*centroids[ci], 0.0, 0.0]),
                    P,
                    stamp,
                    centroids[ci].copy(),
                    updated=stamp,
                )
                track.history.append((stamp, centroids[ci].copy()))
                self.next_id += 1
                self.tracks.append(track)
                assigned[ci] = track
        # Unmatched tracks keep their prediction (stamp already advanced).
        return assigned


@dataclass
class ScanResult:
    keep: np.ndarray
    candidates: int = 0
    clusters: int = 0
    tracks: int = 0
    dynamic_tracks: int = 0
    removed: int = 0
    status: str = "applied"
    dynamic_positions: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))
    candidate_index: np.ndarray = field(
        default_factory=lambda: np.zeros(0, dtype=np.int64)
    )


class DynamicObjectFilter:
    """One scan in (sensor frame, with its pose in the map), a keep mask out."""

    def __init__(self, map_points: np.ndarray, params: FilterParams | None = None):
        self.params = params or FilterParams()
        self.map = MapIndex(map_points, self.params)
        self.tracker = Tracker(self.params)

    def process(
        self,
        stamp: float,
        xyz: np.ndarray,
        rotation: np.ndarray,
        position: np.ndarray,
    ) -> ScanResult:
        p = self.params
        n = len(xyz)
        keep = np.ones(n, dtype=bool)
        finite = np.isfinite(xyz).all(axis=1)
        rng = np.linalg.norm(np.where(finite[:, None], xyz, 0.0), axis=1)
        valid = finite & (rng >= p.min_range_m) & (rng <= p.max_range_m)
        index = np.flatnonzero(valid)
        all_index = index
        all_world = xyz[index] @ np.asarray(rotation).T + np.asarray(position)
        off = self.map.off_map(all_world)
        index, world = index[off], all_world[off]
        height = world[:, 2] - self._ground(world[:, :2], position)
        band = (height >= p.ground_clearance_m) & (height <= p.max_height_m)
        index, world, height = index[band], world[band], height[band]
        result = ScanResult(keep=keep, candidates=len(index), candidate_index=index)
        labels = cluster_cells(world[:, :2], p.cluster_cell_m)
        count = int(labels.max()) + 1 if len(labels) else 0
        members, centroids = [], []
        order = np.argsort(labels, kind="stable")
        bounds = np.searchsorted(labels[order], np.arange(count + 1))
        for k in range(count):
            m = order[bounds[k] : bounds[k + 1]]
            if len(m) < p.min_cluster_points:
                continue
            xy = world[m, :2]
            lo, hi = xy.min(axis=0), xy.max(axis=0)
            size = hi - lo
            if (
                float(np.hypot(*size)) > p.max_cluster_extent_m
                or float(size[0] * size[1]) > p.max_cluster_area_m2
            ):
                continue
            members.append(m)
            centroids.append(xy.mean(axis=0))
        centroids = np.array(centroids).reshape(-1, 2)
        result.clusters = len(members)
        assigned = self.tracker.update(stamp, centroids)
        dynamic = [t for t in self.tracker.tracks if t.dynamic]
        result.tracks = len(self.tracker.tracks)
        result.dynamic_tracks = len(dynamic)
        result.dynamic_positions = np.array([t.x[:2] for t in dynamic]).reshape(-1, 2)
        chosen = []  # (confidence, cluster)
        for ci, track in enumerate(assigned):
            if track is not None and track.dynamic:
                chosen.append((track.dynamic_scans, ci))
            elif len(dynamic) and p.near_track_m > 0.0:
                gap = np.linalg.norm(
                    result.dynamic_positions - centroids[ci], axis=1
                ).min()
                if gap <= p.near_track_m:
                    chosen.append((0, ci))
        chosen.sort(key=lambda item: -item[0])
        groups = [index[members[ci]] for _, ci in chosen]
        if p.expand_removal and groups:
            groups = self._expand(
                groups, chosen, members, world, height, all_index, all_world, position
            )
        budget = int(p.max_removed_ratio * max(1, int(valid.sum())))
        removed = 0
        for group in groups:
            group = group[keep[group]]  # an expanded group can overlap another
            if removed + len(group) > budget:
                result.status = "capped"
                continue
            keep[group] = False
            removed += len(group)
        result.removed = removed
        return result

    def _ground(self, xy: np.ndarray, position: np.ndarray) -> np.ndarray:
        ground = self.map.ground(xy)
        # No ground near: measure from 1.5 m under the sensor.
        return np.where(np.isnan(ground), position[2] - 1.5, ground)

    def _expand(
        self, groups, chosen, members, world, height, all_index, all_world, position
    ):
        """Each removed cluster's points plus every other scan point in its cells
        (near the map or not) from ``expand_min_height_m`` over the ground to just
        above the cluster's top: the legs by the ground, a shoulder by a wall."""
        p = self.params
        cell = p.cluster_cell_m
        all_keys = pack_keys(np.floor(all_world[:, :2] / cell).astype(np.int64))
        cluster_keys = []
        for _, ci in chosen:
            m = members[ci]
            keys = np.unique(pack_keys(np.floor(world[m, :2] / cell).astype(np.int64)))
            cluster_keys.append((keys, float(height[m].max())))
        union = np.unique(np.concatenate([k for k, _ in cluster_keys]))
        inside = np.flatnonzero(_in_sorted(union, all_keys))
        if not len(inside):
            return groups
        h = all_world[inside, 2] - self._ground(all_world[inside, :2], position)
        out = []
        for group, (keys, top) in zip(groups, cluster_keys):
            mine = _in_sorted(keys, all_keys[inside])
            mine &= (h >= p.expand_min_height_m) & (h <= top + 0.2)
            out.append(np.union1d(group, all_index[inside[mine]]))
        return out


# ----------------------------------------------------------------------------------
# ROS


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--input", required=True, help="cloud topic to read")
    parser.add_argument("--output", required=True, help="cloud topic to publish")
    parser.add_argument("--map", required=True, type=Path, help="PLY or PCD map")
    parser.add_argument("--map-frame", default="map")
    parser.add_argument("--odom-frame", default="odom")
    parser.add_argument("--sensor-frame", help="default: the cloud's frame_id")
    parser.add_argument("--tf-timeout", type=float, default=0.1)
    parser.add_argument("--labels", help="obstacle-point clouds, to score the filter")
    parser.add_argument("--tracks-topic", help="publish dynamic tracks as a PoseArray")
    parser.add_argument("--log", type=Path)
    parser.add_argument("--reliable", action="store_true", help="reliable subscription")
    defaults = FilterParams()
    for name, value in vars(defaults).items():
        kind = _flag if isinstance(value, bool) else type(value)
        parser.add_argument("--" + name.replace("_", "-"), type=kind, default=value)
    return parser.parse_args(argv)


def _flag(text: str) -> bool:
    if text.lower() in ("1", "true", "yes", "on"):
        return True
    if text.lower() in ("0", "false", "no", "off"):
        return False
    raise argparse.ArgumentTypeError(f"not a boolean: {text!r}")


def params_from_args(args) -> FilterParams:
    return FilterParams(**{k: getattr(args, k) for k in vars(FilterParams())})


def quaternion_matrix(q) -> np.ndarray:
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def transform_matrix(tf) -> np.ndarray:
    t, r = tf.transform.translation, tf.transform.rotation
    m = np.eye(4)
    m[:3, :3] = quaternion_matrix((r.x, r.y, r.z, r.w))
    m[:3, 3] = (t.x, t.y, t.z)
    return m


def main(argv=None) -> int:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import dynamic_obstacles as dyn

    ros_argv = list(sys.argv if argv is None else [sys.argv[0], *argv])
    args = parse_args(dyn.strip_ros_args(ros_argv[1:]))
    import rclpy
    from geometry_msgs.msg import Pose, PoseArray
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from tf2_ros import Buffer, TransformListener

    began = time.perf_counter()
    core = DynamicObjectFilter(dyn.read_map_points(args.map), params_from_args(args))
    print(
        f"map: {core.map.voxels} voxels of {core.params.off_map_m} m, "
        f"{len(core.map.ground_keys)} ground columns, "
        f"{time.perf_counter() - began:.1f} s",
        file=sys.stderr,
        flush=True,
    )
    log = args.log.open("w", newline="", encoding="utf-8") if args.log else None
    writer = csv.writer(log) if log else None
    if writer:
        writer.writerow(
            [
                "stamp",
                "status",
                "points_in",
                "candidates",
                "clusters",
                "tracks",
                "dynamic_tracks",
                "removed",
                "injected",
                "removed_injected",
                "ms",
            ]
        )
    rclpy.init(args=ros_argv)
    node = Node("dynamic_object_filter")
    buffer = Buffer()
    TransformListener(buffer, node, spin_thread=True)
    publisher = node.create_publisher(
        PointCloud2,
        args.output,
        QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
    )
    tracks_pub = (
        node.create_publisher(PoseArray, args.tracks_topic, 10)
        if args.tracks_topic
        else None
    )
    qos = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE
        if args.reliable
        else ReliabilityPolicy.BEST_EFFORT,
    )
    labels: dict[int, np.ndarray] = {}

    def on_labels(msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        _, xyz, _ = dyn.cloud_arrays(msg)
        labels[stamp] = xyz
        for old in sorted(labels)[:-20]:
            del labels[old]

    if args.labels:
        node.create_subscription(PointCloud2, args.labels, on_labels, qos)

    def pose_of(msg):
        """The sensor's pose in the map from the odometry prediction, or None."""
        sensor = args.sensor_frame or msg.header.frame_id
        try:
            map_odom = buffer.lookup_transform(args.map_frame, args.odom_frame, Time())
        except Exception:  # noqa: BLE001 - no localization yet
            return None
        deadline = time.monotonic() + args.tf_timeout
        while True:
            try:
                odom_sensor = buffer.lookup_transform(
                    args.odom_frame, sensor, Time.from_msg(msg.header.stamp)
                )
                break
            except Exception:  # noqa: BLE001
                if time.monotonic() >= deadline:
                    try:  # the latest odometry, as the localizer would
                        odom_sensor = buffer.lookup_transform(
                            args.odom_frame, sensor, Time()
                        )
                        break
                    except Exception:  # noqa: BLE001
                        return None
                time.sleep(0.003)
        return transform_matrix(map_odom) @ transform_matrix(odom_sensor)

    def on_cloud(msg):
        began = time.perf_counter()
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        stamp = stamp_ns * 1e-9
        raw, xyz, _ = dyn.cloud_arrays(msg)
        pose = pose_of(msg)
        if pose is None:
            result = ScanResult(keep=np.ones(len(xyz), dtype=bool), status="no_pose")
        else:
            result = core.process(stamp, xyz, pose[:3, :3], pose[:3, 3])
        out = PointCloud2()
        out.header = msg.header
        out.fields = msg.fields
        out.is_bigendian = msg.is_bigendian
        out.point_step = msg.point_step
        out.is_dense = msg.is_dense
        rows = raw if result.removed == 0 else np.ascontiguousarray(raw[result.keep])
        out.height = 1
        out.width = len(rows)
        out.row_step = out.width * out.point_step
        out.data = rows.tobytes()
        publisher.publish(out)
        elapsed_ms = 1000 * (time.perf_counter() - began)
        if tracks_pub is not None and len(result.dynamic_positions):
            poses = PoseArray()
            poses.header.stamp = msg.header.stamp
            poses.header.frame_id = args.map_frame
            for x, y in result.dynamic_positions:
                pose_msg = Pose()
                pose_msg.position.x, pose_msg.position.y = float(x), float(y)
                pose_msg.orientation.w = 1.0
                poses.poses.append(pose_msg)
            tracks_pub.publish(poses)
        if writer:
            injected, removed_injected = "", ""
            label = labels.pop(stamp_ns, None) if args.labels else None
            if label is not None:
                k = len(label)
                tail = xyz[len(xyz) - k :] if k else xyz[:0]
                if k <= len(xyz) and np.allclose(tail, label, atol=1e-4):
                    injected = k
                    removed_injected = int((~result.keep[len(xyz) - k :]).sum())
            writer.writerow(
                [
                    f"{stamp:.6f}",
                    result.status,
                    len(xyz),
                    result.candidates,
                    result.clusters,
                    result.tracks,
                    result.dynamic_tracks,
                    result.removed,
                    injected,
                    removed_injected,
                    f"{elapsed_ms:.1f}",
                ]
            )
            log.flush()

    node.create_subscription(PointCloud2, args.input, on_cloud, qos)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if log:
            log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
