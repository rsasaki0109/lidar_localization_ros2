#!/usr/bin/env python3
"""Find where the map no longer matches the place: structure added or removed.

A monitoring node next to the localizer. It reads the localizer's scans, its pose and
its ``/alignment_status``, and only uses a scan the localizer accepted as healthy
(matched by stamp), so a lost localizer does not paint changes everywhere. It never
changes what the localizer does.

Per trusted scan, in voxels of ``--voxel-m`` in the map frame:

added
    scan voxels whose points lie off the map (MapIndex of map_diff_object_detector.py:
    at least ``--off-map-m`` from every map point), above the map's ground by
    ``--ground-clearance-m`` and below ``--max-height-m``, inside the mapped area (map
    ground within a few columns). A voxel becomes an added change once it was off the
    map in ``--min-scans`` scans spanning ``--min-persist-sec``, and in at least
    ``--min-ratio`` of the scans that saw it. A person walking by stays in a voxel for
    a fraction of a second and is not reported; a parked car is, as long as it stays
    (the report keeps first and last seen, to tell the two apart).
removed
    map voxels (above the ground) that the scan's rays pass through: sampled every
    ``--ray-step-m`` from the sensor to ``--ray-margin-m`` before each end point, and
    counted only where a sample falls in a map cell of ``--ray-cell-m`` that holds map
    points (a ray crossing the empty part of a voxel that a wall only touches is no
    evidence). The ground under a map voxel is the lowest within
    ``--removed-ground-radius-cells`` columns, so a platform whose floor the map never
    saw is still a candidate. A map voxel becomes a removed change once rays passed
    through it in ``--min-scans`` scans spanning ``--min-persist-sec`` while the scans
    hit it in at most ``1 - --removed-min-ratio`` of the scans that looked at it.
    Furniture with gaps (chairs, shelves, railings) is hit now and then and is not
    reported.

Changed voxels are grouped into regions (connected voxels, 26-neighbourhood), and a
region of at least ``--min-region-voxels`` is reported:

* ``~/regions`` (visualization_msgs/MarkerArray): a box per region, red added, blue
  removed, with its volume as text;
* ``~/added`` and ``~/removed`` (PointCloud2, map frame): the voxel centres, with the
  evidence (scans) as intensity;
* ``/diagnostics``: ``<node>: map consistency``, WARN while a region is reported,
  naming the largest; numbers as key/values;
* ``--report PATH``: a JSON report written every ``--publish-period-sec`` and at
  shutdown: every region with its kind, centre, extent, volume, voxels, scans and
  first/last seen, for deciding which part of the map to rebuild.

The core (MapChangeAccumulator) needs only numpy. A single run looks at what it sees;
the change grid is kept for the whole run (about 100 bytes per changed voxel).

usage: map_change_detector.py --input T_scan --map MAP [--report PATH]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from map_diff_object_detector import FilterParams, MapIndex, _in_sorted, pack_keys

KIND_ADDED = "added"
KIND_REMOVED = "removed"
_NEIGHBOURS = np.array(
    [
        (i, j, k)
        for i in (-1, 0, 1)
        for j in (-1, 0, 1)
        for k in (-1, 0, 1)
        if (i, j, k) != (0, 0, 0)
    ],
    dtype=np.int64,
)
# The accepted failure categories of /alignment_status (as localization_status_model).
TRUSTED_CATEGORIES = frozenset({"", "healthy", "overload"})


@dataclass
class ChangeParams:
    voxel_m: float = 0.5
    off_map_m: float = 0.2
    ground_cell_m: float = 1.0
    ground_search_cells: int = 3
    ground_clearance_m: float = 0.3
    max_height_m: float = 4.0
    min_range_m: float = 1.0
    max_range_m: float = 30.0
    ray_margin_m: float = 1.0
    ray_step_m: float = 0.05
    ray_cell_m: float = 0.1
    max_rays: int = 2000
    min_scans: int = 10
    min_persist_sec: float = 5.0
    min_ratio: float = 0.7
    removed_min_ratio: float = 0.98
    removed_ground_radius_cells: int = 2
    min_region_voxels: int = 4


@dataclass
class Region:
    kind: str
    voxels: int
    centre: tuple
    minimum: tuple
    maximum: tuple
    volume_m3: float
    scans: int
    first_seen: float
    last_seen: float

    def as_dict(self) -> dict:
        return {
            "kind": self.kind,
            "voxels": self.voxels,
            "centre": [round(v, 2) for v in self.centre],
            "min": [round(v, 2) for v in self.minimum],
            "max": [round(v, 2) for v in self.maximum],
            "volume_m3": round(self.volume_m3, 2),
            "scans": self.scans,
            "first_seen": round(self.first_seen, 3),
            "last_seen": round(self.last_seen, 3),
        }


@dataclass
class ScanSummary:
    points: int = 0
    voxels: int = 0
    off_map_voxels: int = 0
    rays: int = 0
    through_map_voxels: int = 0

    @property
    def off_map_ratio(self) -> float:
        return self.off_map_voxels / self.voxels if self.voxels else math.nan


class _Evidence:
    """Per-voxel counts: scans that saw it, scans with the change, first/last change."""

    __slots__ = ("changed", "first", "last", "seen")

    def __init__(self) -> None:
        self.seen = 0
        self.changed = 0
        self.first = math.inf
        self.last = -math.inf


class MapChangeAccumulator:
    def __init__(self, map_points: np.ndarray, params: ChangeParams | None = None):
        self.params = params or ChangeParams()
        p = self.params
        self.index = MapIndex(
            map_points,
            FilterParams(
                off_map_m=p.off_map_m,
                ground_cell_m=p.ground_cell_m,
                ground_search_cells=p.ground_search_cells,
            ),
        )
        points = np.asarray(map_points, dtype=float)
        points = points[np.isfinite(points).all(axis=1)]
        cells = np.unique(np.floor(points / p.voxel_m).astype(np.int64), axis=0)
        centres = (cells + 0.5) * p.voxel_m
        ground = self.index.ground(centres[:, :2])
        radius = max(0, int(p.removed_ground_radius_cells))
        for i in range(-radius, radius + 1):
            for j in range(-radius, radius + 1):
                if i or j:
                    offset = np.array([i, j]) * p.ground_cell_m
                    ground = np.fmin(ground, self.index.ground(centres[:, :2] + offset))
        # Map voxels that can be "removed": above the ground (the ground itself is
        # grazed by rays) and below the height limit. The lowest ground around, so a
        # platform that hid its own floor from the map is above it.
        above = np.isfinite(ground) & (centres[:, 2] > ground + p.ground_clearance_m)
        above &= centres[:, 2] < ground + p.max_height_m
        self.map_keys = np.unique(pack_keys(cells[above]))
        # The map's occupied fine cells: a ray only crosses the map where it crosses one.
        self.ray_cells = np.unique(
            pack_keys(np.floor(points / p.ray_cell_m).astype(np.int64))
        )
        self.added: dict[int, _Evidence] = {}
        # Removed: per map voxel (index into map_keys), from the first scan on.
        n = len(self.map_keys)
        self.removed_seen = np.zeros(n, dtype=np.int32)
        self.removed_changed = np.zeros(n, dtype=np.int32)
        self.removed_first = np.full(n, np.inf)
        self.removed_last = np.full(n, -np.inf)
        self.trusted_scans = 0

    # ------------------------------------------------------------------ per scan
    def process(
        self,
        stamp: float,
        points: np.ndarray,
        rotation: np.ndarray,
        translation: np.ndarray,
    ) -> ScanSummary:
        """Add one trusted scan (sensor-frame points, sensor pose in the map)."""
        p = self.params
        summary = ScanSummary()
        points = np.asarray(points, dtype=float)
        points = points[np.isfinite(points).all(axis=1)]
        ranges = np.linalg.norm(points, axis=1)
        points = points[(ranges >= p.min_range_m) & (ranges <= p.max_range_m)]
        summary.points = len(points)
        if not len(points):
            return summary
        self.trusted_scans += 1
        origin = np.asarray(translation, dtype=float)
        world = points @ np.asarray(rotation, dtype=float).T + origin

        cells = np.floor(world / p.voxel_m).astype(np.int64)
        keys = pack_keys(cells)
        unique_keys, first_index, inverse = np.unique(
            keys, return_index=True, return_inverse=True
        )
        inverse = inverse.reshape(-1)
        summary.voxels = len(unique_keys)
        # A voxel is off the map when most of its points are.
        off = self.index.off_map(world).astype(float)
        off_share = np.bincount(inverse, weights=off) / np.bincount(inverse)
        centres = (cells[first_index] + 0.5) * p.voxel_m
        ground = self.index.ground(centres[:, :2])
        usable = np.isfinite(ground)
        usable &= centres[:, 2] > ground + p.ground_clearance_m
        usable &= centres[:, 2] < ground + p.max_height_m
        voxel_off = usable & (off_share > 0.5)
        summary.off_map_voxels = int(voxel_off.sum())

        # Added: every usable voxel seen counts, the off ones as changes.
        added = self.added
        for key, is_off in zip(
            unique_keys[usable].tolist(), voxel_off[usable].tolist()
        ):
            evidence = added.get(key)
            if evidence is None:
                if not is_off:
                    continue
                evidence = added[key] = _Evidence()
            evidence.seen += 1
            if is_off:
                evidence.changed += 1
                evidence.first = min(evidence.first, stamp)
                evidence.last = max(evidence.last, stamp)

        # Removed: map voxels the rays pass through (changes) or end in (seen).
        hit = self._map_index(unique_keys)
        through = self._map_index(self._through_map_voxels(world, origin))
        summary.rays = min(len(world), p.max_rays)
        through = np.setdiff1d(through, hit, assume_unique=True)
        summary.through_map_voxels = len(through)
        self.removed_seen[hit] += 1
        self.removed_seen[through] += 1
        self.removed_changed[through] += 1
        self.removed_first[through] = np.minimum(self.removed_first[through], stamp)
        self.removed_last[through] = np.maximum(self.removed_last[through], stamp)
        return summary

    def _map_index(self, keys: np.ndarray) -> np.ndarray:
        """Unique indices into map_keys of the keys that are map voxels."""
        keys = np.unique(keys)
        if not len(self.map_keys) or not len(keys):
            return np.zeros(0, dtype=np.int64)
        pos = np.minimum(np.searchsorted(self.map_keys, keys), len(self.map_keys) - 1)
        return pos[self.map_keys[pos] == keys]

    def _through_map_voxels(self, world: np.ndarray, origin: np.ndarray) -> np.ndarray:
        p = self.params
        if not len(self.map_keys) or not len(world):
            return np.zeros(0, dtype=np.int64)
        ends = world
        if len(ends) > p.max_rays:
            pick = np.linspace(0, len(ends) - 1, p.max_rays).astype(np.int64)
            ends = ends[pick]
        offsets = ends - origin
        lengths = np.linalg.norm(offsets, axis=1)
        usable = lengths - p.ray_margin_m
        steps = math.ceil(max(float(usable.max(initial=0.0)), 0.0) / p.ray_step_m)
        if steps <= 0:
            return np.zeros(0, dtype=np.int64)
        distances = np.arange(1, steps + 1) * p.ray_step_m
        directions = offsets / np.maximum(lengths, 1e-9)[:, None]
        samples = origin + directions[:, None, :] * distances[None, :, None]
        valid = distances[None, :] <= usable[:, None]
        samples = samples[valid]
        fine = pack_keys(np.floor(samples / p.ray_cell_m).astype(np.int64))
        samples = samples[_in_sorted(self.ray_cells, fine)]
        return np.unique(pack_keys(np.floor(samples / p.voxel_m).astype(np.int64)))

    # ------------------------------------------------------------------ results
    def _changed(self, kind: str) -> dict:
        """key -> _Evidence of the voxels that count as changed."""
        p = self.params
        out = {}
        if kind == KIND_ADDED:
            for key, e in self.added.items():
                if e.changed < p.min_scans or e.last - e.first < p.min_persist_sec:
                    continue
                if e.changed < p.min_ratio * e.seen:
                    continue
                out[key] = e
            return out
        changed = self.removed_changed
        mask = changed >= p.min_scans
        mask &= self.removed_last - self.removed_first >= p.min_persist_sec
        mask &= changed >= p.removed_min_ratio * self.removed_seen
        for i in np.flatnonzero(mask).tolist():
            e = _Evidence()
            e.seen = int(self.removed_seen[i])
            e.changed = int(changed[i])
            e.first = float(self.removed_first[i])
            e.last = float(self.removed_last[i])
            out[int(self.map_keys[i])] = e
        return out

    def changed_voxels(self, kind: str) -> tuple[np.ndarray, np.ndarray]:
        """(centres (N, 3), evidence scans (N,)) of the changed voxels of a kind."""
        table = self._changed(kind)
        if not table:
            return np.zeros((0, 3)), np.zeros(0)
        keys = np.fromiter(table.keys(), dtype=np.int64, count=len(table))
        scans = np.array([e.changed for e in table.values()], dtype=float)
        return (unpack_keys(keys) + 0.5) * self.params.voxel_m, scans

    def regions(self) -> list[Region]:
        out = []
        for kind in (KIND_ADDED, KIND_REMOVED):
            changed = self._changed(kind)
            for group in _connected(list(changed.keys())):
                if len(group) < self.params.min_region_voxels:
                    continue
                cells = unpack_keys(np.array(group, dtype=np.int64))
                low = cells.min(axis=0) * self.params.voxel_m
                high = (cells.max(axis=0) + 1) * self.params.voxel_m
                centre = (cells.mean(axis=0) + 0.5) * self.params.voxel_m
                evidence = [changed[k] for k in group]
                out.append(
                    Region(
                        kind=kind,
                        voxels=len(group),
                        centre=tuple(float(v) for v in centre),
                        minimum=tuple(float(v) for v in low),
                        maximum=tuple(float(v) for v in high),
                        volume_m3=len(group) * self.params.voxel_m**3,
                        scans=max(e.changed for e in evidence),
                        first_seen=min(e.first for e in evidence),
                        last_seen=max(e.last for e in evidence),
                    )
                )
        out.sort(key=lambda r: r.voxels, reverse=True)
        return out

    def report(self) -> dict:
        regions = self.regions()
        return {
            "voxel_m": self.params.voxel_m,
            "trusted_scans": self.trusted_scans,
            "added_voxels": len(self._changed(KIND_ADDED)),
            "removed_voxels": len(self._changed(KIND_REMOVED)),
            "regions": [r.as_dict() for r in regions],
        }


def unpack_keys(keys: np.ndarray) -> np.ndarray:
    """Inverse of pack_keys for 3-column keys."""
    from map_diff_object_detector import _KEY_BITS, _KEY_MASK, _KEY_OFFSET

    keys = np.asarray(keys, dtype=np.int64)
    out = np.empty((len(keys), 3), dtype=np.int64)
    for column in (2, 1, 0):
        out[:, column] = (keys & _KEY_MASK) - _KEY_OFFSET
        keys = keys >> _KEY_BITS
    return out


def _connected(keys: list) -> list[list]:
    """Connected groups of voxel keys (26-neighbourhood)."""
    if not keys:
        return []
    remaining = set(keys)
    cells = dict(zip(keys, unpack_keys(np.array(keys, dtype=np.int64))))
    groups = []
    while remaining:
        seed = remaining.pop()
        group, stack = [seed], [seed]
        while stack:
            current = stack.pop()
            neighbours = pack_keys(cells[current] + _NEIGHBOURS).tolist()
            for n in neighbours:
                if n in remaining:
                    remaining.remove(n)
                    group.append(n)
                    stack.append(n)
        groups.append(group)
    return groups


def consistency_status(report: dict) -> tuple[int, str]:
    """(diagnostic level, message) of a report."""
    regions = report["regions"]
    if not regions:
        return 0, "no change found in {} trusted scans".format(report["trusted_scans"])
    largest = regions[0]
    x, y, z = largest["centre"]
    kinds = sorted({r["kind"] for r in regions})
    return 1, (
        f"{len(regions)} changed region{'s' if len(regions) > 1 else ''} "
        f"({', '.join(kinds)}); largest {largest['volume_m3']:.1f} m3 "
        f"{largest['kind']} at ({x:.1f}, {y:.1f}, {z:.1f}): the map may need updating there"
    )


# ---------------------------------------------------------------------- node


def parse_args(argv=None):
    defaults = ChangeParams()
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--input", default="", help="scan topic (PointCloud2)")
    parser.add_argument("--map", dest="map_path", default="", help="binary PLY or PCD")
    parser.add_argument("--map-frame", default="map")
    parser.add_argument("--sensor-frame", default="", help="default: the scan's frame")
    parser.add_argument("--alignment-status-topic", default="/alignment_status")
    parser.add_argument("--diagnostics-topic", default="/diagnostics")
    parser.add_argument("--report", default="", help="JSON report path")
    parser.add_argument("--publish-period-sec", type=float, default=2.0)
    parser.add_argument("--tf-timeout", type=float, default=0.5)
    parser.add_argument("--reliable", default="false")
    for name, value in vars(defaults).items():
        parser.add_argument(
            "--" + name.replace("_", "-"), type=type(value), default=value
        )
    return parser.parse_args(argv)


def params_from_args(args) -> ChangeParams:
    return ChangeParams(**{k: getattr(args, k) for k in vars(ChangeParams())})


def main(argv=None) -> int:  # pragma: no cover - needs a ROS graph
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "benchmark"))
    import dynamic_obstacles as dyn
    from map_diff_object_detector import _flag, transform_matrix

    ros_argv = list(sys.argv if argv is None else [sys.argv[0], *argv])
    args = parse_args(dyn.strip_ros_args(ros_argv[1:]))
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from geometry_msgs.msg import Point
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2, PointField
    from tf2_ros import Buffer, TransformListener
    from visualization_msgs.msg import Marker, MarkerArray

    rclpy.init(args=ros_argv)
    node = Node("map_change_detector")
    dynamic = ParameterDescriptor(dynamic_typing=True)
    for name, value in dict(vars(args)).items():
        node.declare_parameter(name, value, dynamic)
        got = node.get_parameter(name).value
        setattr(args, name, type(value)(got) if value is not None else got)
    if not args.input or not args.map_path:
        print("an input scan topic and a map are required (input, map)")
        return 2
    began = time.perf_counter()
    core = MapChangeAccumulator(
        dyn.read_map_points(Path(args.map_path)), params_from_args(args)
    )
    node.get_logger().info(
        f"map: {len(core.map_keys)} voxels of {core.params.voxel_m} m above the ground, "
        f"{time.perf_counter() - began:.1f} s"
    )

    buffer = Buffer()
    # The lookups never wait, so the node's own spin feeds the buffer (a listener
    # thread would also outlive rclpy.shutdown and complain at exit).
    listener = TransformListener(buffer, node, spin_thread=False)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
    latched.durability = DurabilityPolicy.TRANSIENT_LOCAL
    regions_pub = node.create_publisher(MarkerArray, "~/regions", latched)
    added_pub = node.create_publisher(PointCloud2, "~/added", latched)
    removed_pub = node.create_publisher(PointCloud2, "~/removed", latched)
    diag_pub = node.create_publisher(DiagnosticArray, args.diagnostics_topic, 10)
    scan_qos = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE
        if _flag(args.reliable)
        else ReliabilityPolicy.BEST_EFFORT,
    )

    trusted: dict[int, bool] = {}  # alignment verdict per scan stamp (ns)
    pending: list = []  # (msg, arrived)
    stats = {"scans": 0, "untrusted": 0, "no_pose": 0, "ms": 0.0, "last": ScanSummary()}

    def stamp_ns(stamp) -> int:
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def on_alignment(msg):
        for status in msg.status:
            values = {kv.key: kv.value for kv in status.values}
            if "failure_category" not in values:
                continue
            level = status.level[0] if isinstance(status.level, bytes) else status.level
            category = str(values.get("failure_category", ""))
            trusted[stamp_ns(msg.header.stamp)] = (
                int(level) == 0 and category in TRUSTED_CATEGORIES
            )
        for old in sorted(trusted)[:-200]:
            del trusted[old]
        drain()

    def drain():
        now = time.monotonic()
        keep = []
        for msg, arrived in pending:
            key = stamp_ns(msg.header.stamp)
            verdict = trusted.get(key)
            final = now - arrived >= args.tf_timeout
            if verdict is None and not final:
                keep.append((msg, arrived))
                continue
            stats["scans"] += 1
            if not verdict:
                stats["untrusted"] += 1
                continue
            sensor = args.sensor_frame or msg.header.frame_id
            try:
                tf = buffer.lookup_transform(
                    args.map_frame, sensor, Time.from_msg(msg.header.stamp)
                )
            except Exception:  # noqa: BLE001 - not there (yet)
                if not final:
                    keep.append((msg, arrived))
                else:
                    stats["no_pose"] += 1
                continue
            pose = transform_matrix(tf)
            _, xyz, _ = dyn.cloud_arrays(msg)
            t0 = time.perf_counter()
            stats["last"] = core.process(key * 1e-9, xyz, pose[:3, :3], pose[:3, 3])
            stats["ms"] = 1000 * (time.perf_counter() - t0)
        pending[:] = keep

    def on_cloud(msg):
        pending.append((msg, time.monotonic()))
        del pending[:-50]
        drain()

    def cloud_message(centres, evidence):
        msg = PointCloud2()
        msg.header.frame_id = args.map_frame
        msg.header.stamp = node.get_clock().now().to_msg()
        data = np.column_stack([centres, evidence]).astype(np.float32)
        msg.height, msg.width = 1, len(data)
        msg.fields = [
            PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, n in enumerate(("x", "y", "z", "intensity"))
        ]
        msg.point_step, msg.row_step = 16, 16 * len(data)
        msg.is_dense = True
        msg.data = data.tobytes()
        return msg

    def publish():
        report = core.report()
        stamp = node.get_clock().now().to_msg()
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for i, region in enumerate(report["regions"]):
            added = region["kind"] == KIND_ADDED
            for marker_type, ns in (
                (Marker.CUBE, "box"),
                (Marker.TEXT_VIEW_FACING, "label"),
            ):
                m = Marker()
                m.header.frame_id, m.header.stamp = args.map_frame, stamp
                m.ns, m.id, m.type, m.action = (
                    f"map_change_{ns}",
                    i,
                    marker_type,
                    Marker.ADD,
                )
                low, high = np.array(region["min"]), np.array(region["max"])
                centre = (low + high) / 2
                m.pose.position = Point(x=centre[0], y=centre[1], z=centre[2])
                m.pose.orientation.w = 1.0
                if marker_type == Marker.CUBE:
                    m.scale.x, m.scale.y, m.scale.z = (float(v) for v in high - low)
                    m.color.a = 0.4
                else:
                    m.pose.position.z = float(high[2]) + 0.5
                    m.scale.z = 0.6
                    m.text = f"{region['kind']} {region['volume_m3']:.1f} m3"
                    m.color.a = 1.0
                m.color.r, m.color.g, m.color.b = (
                    (1.0, 0.2, 0.2) if added else (0.2, 0.5, 1.0)
                )
                markers.markers.append(m)
        regions_pub.publish(markers)
        added_pub.publish(cloud_message(*core.changed_voxels(KIND_ADDED)))
        removed_pub.publish(cloud_message(*core.changed_voxels(KIND_REMOVED)))

        level, message = consistency_status(report)
        status = DiagnosticStatus()
        status.level = bytes([level])
        status.name = f"{node.get_name()}: map consistency"
        status.message = message
        status.hardware_id = args.map_path
        last = stats["last"]
        values = {
            "trusted_scans": report["trusted_scans"],
            "scans_seen": stats["scans"],
            "untrusted_scans": stats["untrusted"],
            "scans_without_pose": stats["no_pose"],
            "regions": len(report["regions"]),
            "added_voxels": report["added_voxels"],
            "removed_voxels": report["removed_voxels"],
            "last_scan_off_map_ratio": f"{last.off_map_ratio:.3f}",
            "last_scan_ms": f"{stats['ms']:.1f}",
        }
        status.values = [KeyValue(key=k, value=str(v)) for k, v in values.items()]
        array = DiagnosticArray()
        array.header.stamp = stamp
        array.status = [status]
        diag_pub.publish(array)
        if args.report:
            write_report(Path(args.report), report)

    node.create_subscription(
        DiagnosticArray, args.alignment_status_topic, on_alignment, 10
    )
    node.create_subscription(PointCloud2, args.input, on_cloud, scan_qos)
    node.create_timer(0.05, drain)
    node.create_timer(max(args.publish_period_sec, 0.1), publish)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if args.report:
            write_report(Path(args.report), core.report())
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def write_report(path: Path, report: dict) -> None:
    """Write atomically, so a reader never sees half a report."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(report, indent=1))
    tmp.replace(path)


if __name__ == "__main__":
    sys.exit(main())
