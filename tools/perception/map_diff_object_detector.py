#!/usr/bin/env python3
"""Detect moving objects by comparing LiDAR scans with the map, using the localizer's pose.

A node that reads the sensor's scans and the localizer's pose and finds the things
that are not part of the map and are moving: people, vehicles. Per scan it

1. takes the sensor's pose in the map: ``map -> sensor`` from TF at the scan's stamp
   (a scan waits up to ``--tf-timeout`` for the localizer to have registered it), or
   else the localizer's latest ``map -> odom`` composed with ``odom -> sensor`` at the
   scan stamp (the odometry prediction). Without a pose the scan is skipped (the
   inline filter passes it unchanged);
2. picks the off-map candidates: points at least ``--off-map-m`` from the map (a
   voxel test against the map loaded once, see MapIndex) between
   ``--ground-clearance-m`` and ``--max-height-m`` above the map's local ground;
3. where the map has no ground near, leaves out what stays in its voxels
   (``--background-sec``): with nothing to compare with, that is structure;
4. clusters the rest (connected cells of ``--cluster-cell-m`` in x, y), cuts each
   cluster between its density peaks (``--split-saddle-ratio``: people side by side)
   and keeps the clusters of plausible size, from a person to a bus;
5. tracks the clusters in the map frame (greedy nearest-neighbour association
   within ``--gate-m``, widened by ``--gate-growth-mps`` with the time since a track
   was last seen; a constant-velocity Kalman filter per track). Clusters on coarser
   cells (``--vehicle-cell-m``) that move at ``--vehicle-min-speed-mps`` or more are
   vehicles: tracked apart, and reported whole;
6. calls a track dynamic once it was seen in at least ``--min-track-scans`` scans and
   the straight motion fitted to its last ``--motion-window-sec`` is at least
   ``--dynamic-speed-mps`` and ``--motion-ratio`` times its standard error (the
   centre of a bush jumps about, but goes nowhere). One that has clearly moved
   ``--dynamic-displacement-m`` stays dynamic (a walker who stops is still not map);
   before that it is dropped when its motion fades. Static off-map clusters are not
   reported: that is the difference from a plain map-distance filter.

Two modes (``--mode``):

``detect`` (default)
    Subscribes to the raw scan and publishes, per scan, a
    ``vision_msgs/Detection3DArray`` on ``--detections-topic`` (default
    ``dynamic_objects``): header.stamp is the scan's stamp, header.frame_id the map
    frame, one Detection3D per dynamic track seen in this scan with ``bbox.center``
    (position, yaw of its heading), ``bbox.size`` (x, y, z extents including height),
    ``id`` (the track id as a string) and one hypothesis ``class_id`` "dynamic" with
    a ``score`` in [0, 1] (1 - exp(-N / 5) for a track dynamic for N scans). The
    points of those objects go on ``--points-topic`` (default ``dynamic_points``,
    sensor frame, the scan's header and fields; "" turns it off). The scan is not
    republished.
``filter``
    Also republishes the scan without the points of dynamic clusters on ``--output``
    (and the clusters near a dynamic track), for an experiment that puts the filter
    in front of the localizer (run_benchmark.py ``--prefilter``). The pose then can
    only be the odometry composition, as the localizer waits for this scan. If more
    than ``--max-removed-ratio`` of the scan would go, only the most confident
    clusters (longest dynamic) are removed, up to it. ``--expand-removal true`` also
    removes the other points in a removed cluster's cells from
    ``--expand-min-height-m`` over the ground (legs near the ground). Detections are
    published as well.

Measured on Koide outdoor_hard_02b with a simulated crowd (docs/perception.md,
docs/benchmark.md): it finds the people while the pose is good, but removing them
before registration did not make the localization more robust there.

Every parameter is both a command-line option and a ROS parameter (a ``-p name:=value``
overrides the option). ``--labels TOPIC`` reads a cloud of the obstacle points a scan
was given (from ``dynamic_obstacles.py --label-topic``, which appends them after the
real points), only to score the detector: ``--log CSV`` then counts the injected
points flagged. ``--log CSV`` writes one row per scan: points in, candidates,
clusters, tracks, dynamic tracks, detections, points flagged, the pose source, the
time the scan waited for its pose, the time taken and, with labels, the injected
points and those of them flagged.

The core (MapIndex, Tracker, DynamicObjectFilter) needs only numpy. The node needs
``vision_msgs`` (``ros-<distro>-vision-msgs``, version 4 or later: Humble, Jazzy).

usage: map_diff_object_detector.py --input T_scan --map MAP [--mode detect|filter]
                                   [--output T_filtered] [--map-frame map]
                                   [--odom-frame odom] [--sensor-frame F]
                                   [--detections-topic dynamic_objects]
                                   [--points-topic dynamic_points]
                                   [--labels T_labels] [--log CSV]
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from collections import deque
from dataclasses import dataclass, field, replace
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
    # In order: a large table is then walked once, not jumped about in.
    order = np.argsort(keys)
    ordered = keys[order]
    pos = np.minimum(np.searchsorted(sorted_keys, ordered), len(sorted_keys) - 1)
    out = np.empty(len(keys), dtype=bool)
    out[order] = sorted_keys[pos] == ordered
    return out


@dataclass
class FilterParams:
    off_map_m: float = 0.2
    ground_cell_m: float = 1.0
    ground_search_cells: int = 3
    ground_clearance_m: float = 0.2
    max_height_m: float = 4.0
    min_range_m: float = 1.0
    max_range_m: float = 40.0
    background_cell_m: float = 0.4
    background_sec: float = 1.5
    background_share: float = 0.5
    cluster_cell_m: float = 0.3
    split_cell_m: float = 0.1
    split_sigma_m: float = 0.15
    split_saddle_ratio: float = 0.7
    min_cluster_points: int = 5
    max_cluster_extent_m: float = 12.0
    max_cluster_area_m2: float = 35.0
    gate_m: float = 1.0
    gate_growth_mps: float = 1.5
    vehicle_extent_m: float = 1.5
    vehicle_speed_mps: float = 15.0
    vehicle_min_speed_mps: float = 3.0
    vehicle_motion_ratio: float = 10.0
    vehicle_cell_m: float = 1.0
    vehicle_gate_m: float = 2.0
    vehicle_noise_m: float = 0.5
    vehicle_walker_share: float = 0.5
    vehicle_min_points: int = 10
    person_top_m: float = 2.1
    canopy_gap_m: float = 0.4
    max_coast_sec: float = 1.5
    min_track_scans: int = 5
    dynamic_speed_mps: float = 0.3
    speed_window_sec: float = 0.5
    motion_window_sec: float = 2.0
    motion_ratio: float = 4.0
    motion_keep_ratio: float = 2.5
    dynamic_displacement_m: float = 1.0
    near_track_m: float = 0.5
    merge_gap_m: float = 0.0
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
        if not len(self.ground_keys) or not len(ij):
            return np.full(len(ij), np.nan)
        # Once per column.
        _, first, inverse = np.unique(
            pack_keys(ij), return_index=True, return_inverse=True
        )
        return self._column_ground(ij[first])[inverse.reshape(-1)]

    def _column_ground(self, ij: np.ndarray) -> np.ndarray:
        out = np.full(len(ij), np.nan)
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


class Background:
    """What stays where it is in places the map does not cover.

    Every occupied voxel has the share of the time it was seen occupied, over about
    the last ``background_sec`` seconds (a decaying average). Structure stays in its
    voxels, a walker is through one in half a second."""

    def __init__(self, params: FilterParams):
        self.cell = float(params.background_cell_m)
        self.tau = float(params.background_sec)
        self.share = float(params.background_share)
        self.keys = np.zeros(0, dtype=np.int64)
        self.value = np.zeros(0)
        self.stamp = None

    def update(self, stamp: float, points: np.ndarray) -> np.ndarray:
        """Which of POINTS (of this scan, in the map) are in a voxel that was mostly
        occupied before; then add them."""
        if self.tau <= 0.0:
            return np.zeros(len(points), dtype=bool)
        dt = 0.0 if self.stamp is None else stamp - self.stamp
        if dt < 0.0:  # a replay started again
            self.keys, self.value, dt = self.keys[:0], self.value[:0], 0.0
        self.stamp = stamp
        # A pause in the scans is no evidence that a voxel emptied.
        fade = math.exp(-min(dt, 0.3) / self.tau)
        keys = pack_keys(np.floor(points / self.cell).astype(np.int64))
        static = np.zeros(len(points), dtype=bool)
        if len(self.keys) and len(points):
            pos = np.minimum(np.searchsorted(self.keys, keys), len(self.keys) - 1)
            static = (self.keys[pos] == keys) & (self.value[pos] >= self.share)
        seen = np.unique(keys)
        merged = np.union1d(self.keys, seen)
        value = np.zeros(len(merged))
        value[np.searchsorted(merged, self.keys)] = self.value * fade
        value[np.searchsorted(merged, seen)] += 1.0 - fade
        kept = value > 0.02
        # (Every voxel of the first scan has 0 and is added again with the next.)
        self.keys, self.value = merged[kept], value[kept]
        return static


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


def group_clusters(xy: np.ndarray, labels: np.ndarray):
    """(members, centroids, sizes): per label, its point indices, the mean of its
    points and their extents in x, y."""
    if not len(labels):
        return [], np.zeros((0, 2)), np.zeros((0, 2))
    order = np.argsort(labels, kind="stable")
    counts = np.bincount(labels)
    starts = np.cumsum(counts) - counts
    ordered = xy[order]
    lo = np.minimum.reduceat(ordered, starts, axis=0)
    hi = np.maximum.reduceat(ordered, starts, axis=0)
    centroids = np.add.reduceat(ordered, starts, axis=0) / counts[:, None]
    return np.split(order, starts[1:]), centroids, hi - lo


def under_canopy(height: np.ndarray, top: float, gap: float) -> np.ndarray:
    """Which points of a cluster (HEIGHT over the ground) are not something hanging
    over it: the points above TOP go when nothing fills a GAP below them, as between a
    person and the branches overhead. A truck is filled all the way up."""
    keep = np.ones(len(height), dtype=bool)
    if gap <= 0.0 or not (height > top).any() or not (height <= top).any():
        return keep
    levels = np.sort(height)
    jumps = np.flatnonzero((np.diff(levels) >= gap) & (levels[1:] > top))
    if len(jumps):
        keep = height <= levels[jumps[0]]
    return keep


def split_clusters(
    xy: np.ndarray, labels: np.ndarray, cell: float, sigma: float, saddle_ratio: float
) -> np.ndarray:
    """LABELS (one per point, 0..K-1) with every cluster cut between its density peaks:
    two people side by side are one connected cluster with a peak each.

    The point density is smoothed (a Gaussian of SIGMA) on cells of CELL. Each cell
    climbs to its densest neighbour up to a peak, and two neighbouring peaks stay one
    where the density on the way between them is at least SADDLE_RATIO of the lower
    peak's (the side of a car, a person's shoulders). 0 splits nothing."""
    if saddle_ratio <= 0.0 or cell <= 0.0 or not len(xy):
        return labels
    ij = np.floor(xy / cell).astype(np.int64)
    # Cells of different clusters never mix: the cluster is part of the key.
    keys, inverse, counts = np.unique(
        pack_keys(np.column_stack([labels, ij])),
        return_inverse=True,
        return_counts=True,
    )
    inverse = inverse.reshape(-1)
    n = len(keys)
    first = np.zeros(n, dtype=np.int64)
    first[inverse] = np.arange(len(xy))
    node = np.column_stack([labels[first], ij[first]])
    # Pairs of occupied cells of a cluster within 2.5 sigma of each other.
    reach = max(1, math.ceil(2.5 * sigma / cell))
    density = counts.astype(float)
    a_list, b_list, d_list = [], [], []
    for di in range(0, reach + 1):
        for dj in range(-reach, reach + 1):
            distance = cell * math.hypot(di, dj)
            if (di == 0 and dj <= 0) or distance > 2.5 * sigma + 1e-9:
                continue
            other = pack_keys(node + np.array([0, di, dj]))
            pos = np.minimum(np.searchsorted(keys, other), n - 1)
            a = np.flatnonzero(keys[pos] == other)
            a_list.append(a)
            b_list.append(pos[a])
            d_list.append(np.full(len(a), distance))
    a, b = np.concatenate(a_list), np.concatenate(b_list)
    distance = np.concatenate(d_list)
    weight = np.exp(-0.5 * (distance / sigma) ** 2)
    density += np.bincount(a, weight * counts[b], n) + np.bincount(
        b, weight * counts[a], n
    )
    # A strict order, so that cells of equal density have one peak between them.
    rank = np.empty(n, dtype=np.int64)
    rank[np.lexsort((np.arange(n), density))] = np.arange(n)
    # Climb to the densest cell within 1.5 sigma.
    near = distance <= 1.5 * sigma + 1e-9
    a, b = a[near], b[near]
    best = rank.copy()
    np.maximum.at(best, a, rank[b])
    np.maximum.at(best, b, rank[a])
    peak = np.argsort(rank)[best]
    while True:
        jumped = peak[peak]
        if np.array_equal(jumped, peak):
            break
        peak = jumped
    # The highest way between neighbouring peaks, highest first.
    pa, pb = peak[a], peak[b]
    border = pa != pb
    if border.any():
        height = np.minimum(density[a[border]], density[b[border]])
        parent = np.arange(n)

        def find(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i

        pa, pb = pa[border], pb[border]
        for k in np.argsort(-height, kind="stable"):
            i, j = find(pa[k]), find(pb[k])
            if i == j:
                continue
            if rank[i] < rank[j]:
                i, j = j, i
            if height[k] >= saddle_ratio * density[j]:
                parent[j] = i
        for root in np.unique(peak):
            parent[root] = find(root)
        peak = parent[peak]
    return np.unique(peak[inverse], return_inverse=True)[1].reshape(-1)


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
    proven: bool = False  # went far enough to stay dynamic when it stops
    extent: float = 0.0  # of its last cluster
    history: deque = field(default_factory=lambda: deque(maxlen=64))


def steady_motion(history, window: float) -> tuple[float, float, float]:
    """(speed, ratio, span) of the straight motion fitted to the last WINDOW seconds
    of HISTORY, (stamp, xy) pairs. The ratio is the speed over its standard error:
    large for something that goes somewhere, small for the centre of a bush or a
    corner of a wall that jumps about as the view of it changes."""
    now = history[-1][0]
    rows = [(t, xy[0], xy[1]) for t, xy in history if now - t <= window]
    if len(rows) < 3:
        return 0.0, 0.0, 0.0
    data = np.array(rows)
    t = data[:, 0] - data[:, 0].mean()
    xy = data[:, 1:] - data[:, 1:].mean(axis=0)
    spread = float(t @ t)
    if spread <= 0.0:
        return 0.0, 0.0, 0.0
    velocity = t @ xy / spread
    residual = xy - t[:, None] * velocity
    # At least 3 cm of noise, so that a few lucky points do not count as certain.
    noise = max(float((residual**2).sum()) / (len(rows) - 2), 0.03**2)
    speed = float(np.hypot(*velocity))
    return speed, speed / math.sqrt(noise / spread), float(data[-1, 0] - data[0, 0])


class Tracker:
    """Constant-velocity Kalman tracks of cluster centroids in the map's x, y.

    VEHICLES: only what moves at ``vehicle_min_speed_mps`` or more is dynamic."""

    def __init__(self, params: FilterParams, vehicles: bool = False):
        if vehicles:
            params = replace(
                params,
                dynamic_speed_mps=params.vehicle_min_speed_mps,
                motion_ratio=params.vehicle_motion_ratio,
                motion_keep_ratio=0.5 * params.vehicle_motion_ratio,
                gate_m=params.vehicle_gate_m,
                measurement_noise_m=params.vehicle_noise_m,
            )
        self.params = params
        self.measurement = np.eye(2) * params.measurement_noise_m**2
        self.tracks: list[Track] = []
        self.next_id = 0

    def _predict_all(self, stamp: float) -> None:
        steps: dict[float, tuple] = {}  # most tracks share their last stamp
        for track in self.tracks:
            if track.stamp not in steps:
                dt = max(0.0, stamp - track.stamp)
                F = np.eye(4)
                F[0, 2] = F[1, 3] = dt
                G = np.array([[0.5 * dt * dt, 0], [0, 0.5 * dt * dt], [dt, 0], [0, dt]])
                steps[track.stamp] = F, self.params.accel_noise**2 * (G @ G.T)
            F, Q = steps[track.stamp]
            track.x = F @ track.x
            track.P = F @ track.P @ F.T + Q
            track.stamp = stamp

    def _correct(self, track: Track, z: np.ndarray) -> None:
        # The position is measured: H = [I 0], so H P H' is P's top left corner.
        S = track.P[:2, :2] + self.measurement
        a, b, c, d = S[0, 0], S[0, 1], S[1, 0], S[1, 1]
        inverse = np.array([[d, -b], [-c, a]]) / (a * d - b * c)
        K = track.P[:, :2] @ inverse
        track.x = track.x + K @ (z - track.x[:2])
        track.P = track.P - K @ track.P[:2]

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
        speed, ratio, span = steady_motion(track.history, p.motion_window_sec)
        if track.dynamic:
            if not track.proven:
                far = np.linalg.norm(track.x[:2] - track.first_xy)
                track.proven = bool(
                    far >= p.dynamic_displacement_m and ratio >= 2.0 * p.motion_ratio
                )
            if track.proven or (
                speed >= 0.5 * p.dynamic_speed_mps and ratio >= p.motion_keep_ratio
            ):
                track.dynamic_scans += 1
            else:
                track.dynamic = False
                track.dynamic_scans = 0
        elif (
            track.hits >= p.min_track_scans
            and span >= p.speed_window_sec
            and speed >= p.dynamic_speed_mps
            and ratio >= p.motion_ratio
        ):
            track.dynamic = True
            track.dynamic_scans = 1

    def update(
        self, stamp: float, centroids: np.ndarray, extents=None
    ) -> list[Track | None]:
        """Advance to STAMP with these cluster centroids (and their extents); the track
        of each."""
        if extents is None:
            extents = np.zeros(len(centroids))
        self.tracks = [
            t for t in self.tracks if stamp - t.updated <= self.params.max_coast_sec
        ]
        self._predict_all(stamp)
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
        # A new track has no velocity yet, and a vehicle leaves the gate in one scan.
        for i, t in enumerate(self.tracks):
            if t.hits == 1 and t.extent >= self.params.vehicle_extent_m:
                reach = self.params.vehicle_speed_mps * max(0.0, stamp - t.updated)
                gates[i] = max(gates[i], reach)
        pairs = self.associate(predicted, centroids, gates)
        assigned: list[Track | None] = [None] * len(centroids)
        for ti, ci in pairs:
            track = self.tracks[ti]
            self._correct(track, centroids[ci])
            track.hits += 1
            track.extent = float(extents[ci])
            track.updated = stamp
            track.history.append((stamp, np.array(centroids[ci])))
            self._decide(track)
            assigned[ci] = track
        for ci in range(len(centroids)):
            if assigned[ci] is None:
                vehicle = extents[ci] >= self.params.vehicle_extent_m
                v = 0.5 * self.params.vehicle_speed_mps if vehicle else 1.5
                P = np.diag([0.2**2, 0.2**2, v**2, v**2])
                track = Track(
                    self.next_id,
                    np.array([*centroids[ci], 0.0, 0.0]),
                    P,
                    stamp,
                    centroids[ci].copy(),
                    updated=stamp,
                    extent=float(extents[ci]),
                )
                track.history.append((stamp, centroids[ci].copy()))
                self.next_id += 1
                self.tracks.append(track)
                assigned[ci] = track
        # Unmatched tracks keep their prediction (stamp already advanced).
        return assigned


@dataclass
class Detection:
    """A dynamic track seen in one scan, in the map frame."""

    id: int
    center: np.ndarray  # x, y, z of the box centre
    size: np.ndarray  # extents along the box's x and y (yaw) and z
    yaw: float
    speed: float
    score: float
    points: np.ndarray  # indices of its points in the scan
    xyz: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))  # in the map


def merge_detections(detections: list, gap: float) -> list:
    """DETECTIONS with those whose points lie within GAP of each other (the gap
    between their x, y bounds) made one: a person seen as legs, torso and arms is
    one box. The merged detection keeps the id, heading and score of its longest
    dynamic member (the highest score). 0 merges nothing."""
    n = len(detections)
    if gap <= 0.0 or n < 2:
        return detections
    lo = np.array([d.xyz[:, :2].min(axis=0) for d in detections])
    hi = np.array([d.xyz[:, :2].max(axis=0) for d in detections])
    # Gap between two boxes: zero where they overlap on an axis.
    between = np.maximum(
        0.0,
        np.maximum(lo[:, None, :] - hi[None, :, :], lo[None, :, :] - hi[:, None, :]),
    )
    close = np.hypot(between[..., 0], between[..., 1]) <= gap
    parent = list(range(n))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i, j in zip(*np.nonzero(np.triu(close, 1))):
        parent[find(int(j))] = find(int(i))
    groups: dict[int, list] = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(detections[i])
    out = []
    for members in groups.values():
        if len(members) == 1:
            out.append(members[0])
            continue
        lead = max(members, key=lambda d: (d.score, -d.id))
        xyz = np.vstack([d.xyz for d in members])
        centre, size = oriented_box(xyz, lead.yaw)
        out.append(
            Detection(
                lead.id,
                centre,
                size,
                lead.yaw,
                lead.speed,
                lead.score,
                np.concatenate([d.points for d in members]),
                xyz,
            )
        )
    return out


def detection_score(dynamic_scans: int) -> float:
    """Confidence in [0, 1) of a track that has been dynamic for DYNAMIC_SCANS scans."""
    return float(1.0 - math.exp(-max(0, dynamic_scans) / 5.0))


def oriented_box(points: np.ndarray, yaw: float) -> tuple[np.ndarray, np.ndarray]:
    """(centre, size) of the box with heading YAW round POINTS (N, 3): the extents in
    the heading's frame in x and y, the height in z."""
    c, s = math.cos(yaw), math.sin(yaw)
    along = points[:, 0] * c + points[:, 1] * s
    across = -points[:, 0] * s + points[:, 1] * c
    lo = np.array([along.min(), across.min(), points[:, 2].min()])
    hi = np.array([along.max(), across.max(), points[:, 2].max()])
    mid = 0.5 * (lo + hi)
    centre = np.array(
        [c * mid[0] - s * mid[1], s * mid[0] + c * mid[1], mid[2]], dtype=float
    )
    return centre, hi - lo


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
    detections: list = field(default_factory=list)
    candidate_index: np.ndarray = field(
        default_factory=lambda: np.zeros(0, dtype=np.int64)
    )


class DynamicObjectFilter:
    """One scan in (sensor frame, with its pose in the map), a keep mask out."""

    def __init__(self, map_points: np.ndarray, params: FilterParams | None = None):
        self.params = params or FilterParams()
        self.map = MapIndex(map_points, self.params)
        self.tracker = Tracker(self.params)
        self.vehicles = Tracker(self.params, vehicles=True)
        self.background = Background(self.params)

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
        ground = self.map.ground(world[:, :2])
        # Where the map holds nothing everything is off it: there, what stays in place
        # is structure.
        unmapped = np.flatnonzero(np.isnan(ground))
        static = np.zeros(len(index), dtype=bool)
        static[unmapped] = self.background.update(stamp, world[unmapped])
        index, world, ground = index[~static], world[~static], ground[~static]
        ground = np.where(np.isnan(ground), position[2] - 1.5, ground)
        height = world[:, 2] - ground
        band = (height >= p.ground_clearance_m) & (height <= p.max_height_m)
        index, world, height = index[band], world[band], height[band]
        result = ScanResult(keep=keep, candidates=len(index), candidate_index=index)
        labels = cluster_cells(world[:, :2], p.cluster_cell_m)
        labels = split_clusters(
            world[:, :2],
            labels,
            p.split_cell_m,
            p.split_sigma_m,
            p.split_saddle_ratio,
        )
        members, centroids, extents = [], [], []
        for m, centroid, size in zip(*group_clusters(world[:, :2], labels)):
            under = under_canopy(height[m], p.person_top_m, p.canopy_gap_m)
            if not under.all() and under.sum() >= p.min_cluster_points:
                m = m[under]
                centroid = world[m, :2].mean(axis=0)
                size = np.ptp(world[m, :2], axis=0)
            if len(m) < p.min_cluster_points or not self._plausible(size):
                continue
            members.append(m)
            centroids.append(centroid)
            extents.append(math.hypot(*size))
        centroids = np.array(centroids).reshape(-1, 2)
        assigned = self.tracker.update(stamp, centroids, extents)
        # Fast clusters are vehicles, reported whole instead of their parts. A group of
        # people can look fast as they join and leave it, but they are seen walking.
        walking = np.zeros(len(world), dtype=bool)
        for m, track in zip(members, assigned):
            if track.dynamic and math.hypot(*track.x[2:]) < p.vehicle_min_speed_mps:
                walking[m] = True
        vehicles, vehicle_tracks, vehicle_centroids = self._vehicles(
            stamp, world, walking
        )
        vehicle = np.zeros(len(world), dtype=bool)
        for m in vehicles:
            vehicle[m] = True
        parts = [i for i, m in enumerate(members) if not vehicle[m[0]]]
        members = vehicles + [members[i] for i in parts]
        assigned = vehicle_tracks + [assigned[i] for i in parts]
        centroids = np.vstack([vehicle_centroids, centroids[parts]])
        result.clusters = len(members)
        everything = self.tracker.tracks + self.vehicles.tracks
        dynamic = [t for t in everything if t.dynamic]
        result.tracks = len(everything)
        result.dynamic_tracks = len(dynamic)
        result.dynamic_positions = np.array([t.x[:2] for t in dynamic]).reshape(-1, 2)
        chosen = []  # (confidence, cluster)
        for ci, track in enumerate(assigned):
            if track is not None and track.dynamic:
                chosen.append((track.dynamic_scans, ci))
                result.detections.append(
                    self._detection(track, world[members[ci]], index[members[ci]])
                )
            elif len(dynamic) and p.near_track_m > 0.0:
                gap = np.linalg.norm(
                    result.dynamic_positions - centroids[ci], axis=1
                ).min()
                if gap <= p.near_track_m:
                    chosen.append((0, ci))
        result.detections = merge_detections(result.detections, p.merge_gap_m)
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

    def _plausible(self, size: np.ndarray) -> bool:
        """Whether SIZE (extents in x, y) can be a person's to a bus's."""
        p = self.params
        return (
            float(np.hypot(*size)) <= p.max_cluster_extent_m
            and float(size[0] * size[1]) <= p.max_cluster_area_m2
        )

    def _vehicles(self, stamp: float, world: np.ndarray, walking: np.ndarray):
        """The clusters (point indices) that move like a vehicle, their tracks and
        their centroids. The cells are coarser: a car 25 m away is a few dozen points
        over 4 m. A cluster with more than ``vehicle_walker_share`` of its points
        WALKING is none."""
        p = self.params
        labels = cluster_cells(world[:, :2], p.vehicle_cell_m)
        members, centroids, extents = [], [], []
        for m, centroid, size in zip(*group_clusters(world[:, :2], labels)):
            extent = math.hypot(*size)
            if (
                len(m) >= p.vehicle_min_points
                and extent >= p.vehicle_extent_m
                and self._plausible(size)
            ):
                members.append(m)
                centroids.append(centroid)
                extents.append(extent)
        centroids = np.array(centroids).reshape(-1, 2)
        # Ids of one series for people and vehicles.
        self.vehicles.next_id = self.tracker.next_id
        tracks = self.vehicles.update(stamp, centroids, extents)
        self.tracker.next_id = self.vehicles.next_id
        fast = [
            i
            for i, t in enumerate(tracks)
            if t.dynamic and walking[members[i]].mean() <= p.vehicle_walker_share
        ]
        return [members[i] for i in fast], [tracks[i] for i in fast], centroids[fast]

    @staticmethod
    def _detection(track: Track, world: np.ndarray, index: np.ndarray) -> Detection:
        """The box round a dynamic track's cluster (WORLD, in the map frame)."""
        speed = float(np.linalg.norm(track.x[2:]))
        # The heading of a mover; a track that has stopped faces along x.
        yaw = float(math.atan2(track.x[3], track.x[2])) if speed >= 0.3 else 0.0
        centre, size = oriented_box(world, yaw)
        return Detection(
            track.id,
            centre,
            size,
            yaw,
            speed,
            detection_score(track.dynamic_scans),
            index,
            world,
        )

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

# Options of the node that are not FilterParams: (name, default, type, help). Each is
# also a ROS parameter of that name.
NODE_OPTIONS = (
    ("input", "", str, "scan topic to read (sensor_msgs/PointCloud2)"),
    ("mode", "detect", str, "detect: detections only; filter: also republish the scan"),
    ("output", "", str, "filter mode: the scan without the dynamic points"),
    ("map_path", "", str, "binary float32 PLY or PCD map, in the map frame"),
    ("map_frame", "map", str, "the localizer's map frame"),
    ("odom_frame", "odom", str, "the odometry frame (map -> odom is the localizer's)"),
    ("sensor_frame", "", str, "the sensor's TF frame (default: the scan's frame_id)"),
    (
        "pose_source",
        "auto",
        str,
        "stamped: map -> sensor at the scan stamp, else composed; composed: the "
        "latest map -> odom with odom -> sensor; auto: stamped in detect mode, "
        "composed in filter mode (the localizer waits for the filtered scan)",
    ),
    ("tf_timeout", 0.2, float, "seconds to wait for a pose in TF at the scan stamp"),
    ("detections_topic", "dynamic_objects", str, "Detection3DArray topic"),
    ("points_topic", "dynamic_points", str, "dynamic points topic ('' off)"),
    ("labels", "", str, "obstacle-point clouds, only to score the points flagged"),
    ("log", "", str, "per-scan CSV log"),
    ("reliable", False, bool, "reliable subscription (default best effort)"),
)
MODES = ("detect", "filter")
# Scans waiting for their pose at most; the oldest is dropped past it.
PENDING_SCANS = 20
POSE_SOURCES = ("auto", "stamped", "composed")


def _flag(text: str) -> bool:
    if text.lower() in ("1", "true", "yes", "on"):
        return True
    if text.lower() in ("0", "false", "no", "off"):
        return False
    raise argparse.ArgumentTypeError(f"not a boolean: {text!r}")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    for name, default, kind, text in NODE_OPTIONS:
        flag = "--" + name.replace("_", "-")
        if name == "map_path":
            flag = "--map"
        if kind is bool:
            parser.add_argument(
                flag,
                dest=name,
                type=_flag,
                nargs="?",
                const=True,
                default=default,
                help=text,
            )
        else:
            parser.add_argument(flag, dest=name, type=kind, default=default, help=text)
    defaults = FilterParams()
    for name, value in vars(defaults).items():
        kind = _flag if isinstance(value, bool) else type(value)
        parser.add_argument("--" + name.replace("_", "-"), type=kind, default=value)
    return parser.parse_args(argv)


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


VISION_MSGS_HELP = (
    "map_diff_object_detector.py needs vision_msgs 4 or later (Humble, Jazzy): "
    "sudo apt install ros-$ROS_DISTRO-vision-msgs"
)


def import_vision_msgs():
    """(Detection3D, Detection3DArray, ObjectHypothesisWithPose); SystemExit with the
    package to install if vision_msgs is missing or older than 4."""
    try:
        from vision_msgs.msg import (
            Detection3D,
            Detection3DArray,
            ObjectHypothesisWithPose,
        )

        if not hasattr(ObjectHypothesisWithPose(), "hypothesis"):
            raise ImportError("vision_msgs older than 4")
    except ImportError as error:
        raise SystemExit(f"{VISION_MSGS_HELP} ({error})") from error
    return Detection3D, Detection3DArray, ObjectHypothesisWithPose


def build_detection_array(detections, stamp, frame_id, class_id="dynamic"):
    """A vision_msgs/Detection3DArray of DETECTIONS (Detection objects in the map
    frame) with header.stamp STAMP (a builtin_interfaces/Time) and FRAME_ID."""
    Detection3D, Detection3DArray, ObjectHypothesisWithPose = import_vision_msgs()
    array = Detection3DArray()
    array.header.stamp = stamp
    array.header.frame_id = frame_id
    for d in detections:
        msg = Detection3D()
        msg.header = array.header
        msg.id = str(d.id)
        center = msg.bbox.center
        center.position.x, center.position.y, center.position.z = (
            float(v) for v in d.center
        )
        center.orientation.z = math.sin(0.5 * d.yaw)
        center.orientation.w = math.cos(0.5 * d.yaw)
        msg.bbox.size.x, msg.bbox.size.y, msg.bbox.size.z = (float(v) for v in d.size)
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = class_id
        hypothesis.hypothesis.score = float(d.score)
        hypothesis.pose.pose = center
        msg.results.append(hypothesis)
        array.detections.append(msg)
    return array


def main(argv=None) -> int:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    # Beside it when installed; in a source tree, with the injector's tools.
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "benchmark"))
    import dynamic_obstacles as dyn

    ros_argv = list(sys.argv if argv is None else [sys.argv[0], *argv])
    args = parse_args(dyn.strip_ros_args(ros_argv[1:]))
    import_vision_msgs()
    import rclpy
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from tf2_ros import Buffer, TransformListener

    rclpy.init(args=ros_argv)
    node = Node("map_diff_object_detector")
    # Every option is also a ROS parameter, taking the command line's value as its
    # default; the type follows the option's.
    dynamic = ParameterDescriptor(dynamic_typing=True)
    resolved = {}
    for name, value in {**vars(args)}.items():
        node.declare_parameter(name, value, dynamic)
        got = node.get_parameter(name).value
        resolved[name] = type(value)(got) if value is not None else got
    for name, value in resolved.items():
        setattr(args, name, value)
    if args.mode not in MODES or args.pose_source not in POSE_SOURCES:
        print(f"mode is one of {MODES}, pose_source one of {POSE_SOURCES}")
        return 2
    if not args.input or not args.map_path:
        print("an input scan topic and a map are required (input, map)")
        return 2
    if args.mode == "filter" and not args.output:
        print("mode filter needs an output topic")
        return 2
    stamped = args.pose_source == "stamped" or (
        args.pose_source == "auto" and args.mode == "detect"
    )
    # Filter mode cannot wait long: the localizer waits for the filtered scan.
    tf_timeout = args.tf_timeout if args.mode == "detect" else min(args.tf_timeout, 0.1)
    params = params_from_args(args)
    if args.mode == "detect":
        params.max_removed_ratio = 1.0  # every dynamic point is reported
    began = time.perf_counter()
    core = DynamicObjectFilter(dyn.read_map_points(Path(args.map_path)), params)
    print(
        f"map: {core.map.voxels} voxels of {params.off_map_m} m, "
        f"{len(core.map.ground_keys)} ground columns, "
        f"{time.perf_counter() - began:.1f} s; mode {args.mode}, pose from "
        f"{'the stamped map -> sensor TF, else ' if stamped else ''}map -> odom "
        "composed with odom -> sensor",
        file=sys.stderr,
        flush=True,
    )
    log = (
        Path(args.log).open("w", newline="", encoding="utf-8")  # noqa: SIM115
        if args.log
        else None
    )
    writer = csv.writer(log) if log else None
    if writer:
        writer.writerow(
            [
                "stamp",
                "status",
                "pose",
                "points_in",
                "candidates",
                "clusters",
                "tracks",
                "dynamic_tracks",
                "detections",
                "removed",
                "injected",
                "removed_injected",
                "wait_ms",
                "ms",
            ]
        )
    buffer = Buffer()
    TransformListener(buffer, node, spin_thread=True)
    reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    detections_pub = (
        node.create_publisher(import_vision_msgs()[1], args.detections_topic, reliable)
        if args.detections_topic
        else None
    )
    points_pub = (
        node.create_publisher(PointCloud2, args.points_topic, reliable)
        if args.points_topic
        else None
    )
    filtered_pub = (
        node.create_publisher(PointCloud2, args.output, reliable)
        if args.mode == "filter"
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

    def lookup(target, source, stamp):
        try:
            return buffer.lookup_transform(target, source, stamp)
        except Exception:  # noqa: BLE001 - not there (yet)
            return None

    def try_pose(msg, final):
        """(sensor's pose in the map, how it was found), or (None, "wait") while the
        pose may still come (not FINAL), or (None, why not). Never blocks."""
        sensor = args.sensor_frame or msg.header.frame_id
        at = Time.from_msg(msg.header.stamp)
        map_odom = lookup(args.map_frame, args.odom_frame, Time())
        if map_odom is None:  # no localization yet: nothing to wait for
            return None, "no_map_odom"
        if stamped:
            tf = lookup(args.map_frame, sensor, at)
            if tf is not None:
                return transform_matrix(tf), "stamped"
            if not final:
                return None, "wait"
        odom_sensor = lookup(args.odom_frame, sensor, at)
        if odom_sensor is None:
            if not final:
                return None, "wait"
            # The latest odometry, as the localizer would.
            odom_sensor = lookup(args.odom_frame, sensor, Time())
            if odom_sensor is None:
                return None, "no_odom_sensor"
        return transform_matrix(map_odom) @ transform_matrix(odom_sensor), "composed"

    def copy_header(msg, rows):
        out = PointCloud2()
        out.header = msg.header
        out.fields = msg.fields
        out.is_bigendian = msg.is_bigendian
        out.point_step = msg.point_step
        out.is_dense = msg.is_dense
        out.height = 1
        out.width = len(rows)
        out.row_step = out.width * out.point_step
        out.data = rows.tobytes()
        return out

    def process_scan(msg, pose, how, arrived):
        began = time.perf_counter()
        wait_ms = 1000 * (time.monotonic() - arrived)
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        stamp = stamp_ns * 1e-9
        raw, xyz, _ = dyn.cloud_arrays(msg)
        if pose is None:
            result = ScanResult(keep=np.ones(len(xyz), dtype=bool), status=how)
            how = ""
        else:
            result = core.process(stamp, xyz, pose[:3, :3], pose[:3, 3])
        if filtered_pub is not None:
            rows = (
                raw if result.removed == 0 else np.ascontiguousarray(raw[result.keep])
            )
            filtered_pub.publish(copy_header(msg, rows))
        if pose is not None:
            if detections_pub is not None:
                detections_pub.publish(
                    build_detection_array(
                        result.detections, msg.header.stamp, args.map_frame
                    )
                )
            if points_pub is not None:
                points_pub.publish(
                    copy_header(msg, np.ascontiguousarray(raw[~result.keep]))
                )
        elapsed_ms = 1000 * (time.perf_counter() - began)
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
                    how,
                    len(xyz),
                    result.candidates,
                    result.clusters,
                    result.tracks,
                    result.dynamic_tracks,
                    len(result.detections),
                    result.removed,
                    injected,
                    removed_injected,
                    f"{wait_ms:.0f}",
                    f"{elapsed_ms:.1f}",
                ]
            )
            log.flush()

    # Scans wait here, in order, for their pose: TF at a stamp comes when the
    # localizer has registered the scan, and the tracks need the scans in order.
    pending: deque = deque(maxlen=PENDING_SCANS)
    dropped = [0]

    def drain():
        while pending:
            msg, arrived = pending[0]
            final = time.monotonic() - arrived >= tf_timeout
            pose, how = try_pose(msg, final)
            if how == "wait":
                return
            pending.popleft()
            process_scan(msg, pose, how, arrived)

    def on_cloud(msg):
        if len(pending) == pending.maxlen:
            dropped[0] += 1
            if dropped[0] in (1, 10, 100) or dropped[0] % 1000 == 0:
                print(
                    f"{dropped[0]} scans dropped: the detector is behind the scans",
                    file=sys.stderr,
                    flush=True,
                )
        pending.append((msg, time.monotonic()))
        drain()

    node.create_subscription(PointCloud2, args.input, on_cloud, qos)
    node.create_timer(0.01, drain)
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
