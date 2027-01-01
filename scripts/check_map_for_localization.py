#!/usr/bin/env python3
"""Check whether a point cloud map is fit for localization along a route.

Every --every-m metres of a trajectory, a scan taken there is aligned to the map
with the node's own registration (lidarloc_align_batch, lidar_localization_core):
once from the trajectory's pose, and once from each of six guesses off it (forward,
backward, left, right by --offset-m; yaw by +-offset-yaw-deg). A place passes when
the alignment from the pose stays near it, the node's score gate would accept it,
most of the scan lies on the map, and every guess off it comes back to the same
pose. The verdict (PASS, WARN, FAIL), the stretches of the route that fail and why,
and a coloured PLY of the checked places are written to --out (docs/map_check.md).

  check_map_for_localization.py --map pointcloud_map/ --trajectory traj.tum \\
      (--bag BAG --topic /points | --scans-dir DIR) --out map_check \\
      [--params param/localization.yaml] [--sensor-pose x y z qx qy qz qw]

The trajectory (TUM) holds poses of a body frame in the map frame; --sensor-pose is
the scan frame's pose in that body frame (identity by default). With --scans-dir,
the scans are binary PCD files named by their stamp in seconds (1700000000.1.pcd).

Exit status: 0 for PASS (and WARN without --strict), 1 for FAIL, 2 for bad input.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
from argparse_compat import accept_negative_exponents

STATUS_RANK = {"PASS": 0, "WARN": 1, "FAIL": 2}
PERTURBATIONS = ("forward", "backward", "left", "right", "yaw_left", "yaw_right")
# Node parameters (ros__parameters) the check takes from --params, and the
# lidarloc_align_batch flag each one sets.
PARAMETER_FLAGS = {
    "registration_method": "--method",
    "ndt_resolution": "--ndt-resolution",
    "ndt_step_size": "--ndt-step-size",
    "ndt_max_iterations": "--ndt-max-iterations",
    "transform_epsilon": "--transform-epsilon",
    "voxel_leaf_size": "--voxel-leaf-size",
    "scan_max_range": "--scan-max-range",
    "inlier_ratio_distance_m": "--inlier-distance",
}


class Thresholds:
    """What a place must meet. The defaults are set for a map checked with the
    run it was built from; a held-out run sees more change (a lower inlier ratio)."""

    def __init__(self, **values):
        self.warn_offset_m = 0.2
        self.fail_offset_m = 0.5
        self.warn_offset_deg = 1.0
        self.fail_offset_deg = 3.0
        self.warn_inlier_ratio = 0.7
        self.fail_inlier_ratio = 0.4
        self.return_m = 0.2
        self.return_deg = 1.0
        self.fail_return_share = 0.5
        self.better_fit_ratio = 0.8
        self.min_horizontal_constraint = 0.02
        self.score_threshold = None
        self.min_source_points = 200
        for key, value in values.items():
            if not hasattr(self, key):
                raise TypeError(f"unknown threshold {key}")
            setattr(self, key, value)

    def as_dict(self) -> dict:
        return dict(vars(self))


# --- poses ---


def quat_to_matrix(q) -> np.ndarray:
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def pose_matrix(position, quaternion) -> np.ndarray:
    pose = np.eye(4)
    pose[:3, :3] = quat_to_matrix(quaternion)
    pose[:3, 3] = position
    return pose


def load_tum(path: Path) -> np.ndarray:
    data = np.loadtxt(path, ndmin=2, comments="#")
    if data.shape[1] < 8 or len(data) < 2:
        raise ValueError(f"{path}: expected TUM rows (t x y z qx qy qz qw)")
    return data[np.argsort(data[:, 0])]


def slerp(q0: np.ndarray, q1: np.ndarray, t: float) -> np.ndarray:
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1, dot = -q1, -dot
    if dot > 0.9995:
        q = q0 + t * (q1 - q0)
    else:
        theta = math.acos(min(1.0, dot))
        q = (math.sin((1 - t) * theta) * q0 + math.sin(t * theta) * q1) / math.sin(
            theta
        )
    return q / np.linalg.norm(q)


def interpolate_pose(trajectory: np.ndarray, stamp: float, max_gap_sec: float):
    """The trajectory's 4x4 pose at stamp, or None outside it or across a gap."""
    times = trajectory[:, 0]
    if stamp < times[0] or stamp > times[-1]:
        return None
    upper = int(np.clip(np.searchsorted(times, stamp), 1, len(times) - 1))
    lower = upper - 1
    span = times[upper] - times[lower]
    if span > max_gap_sec:
        return None
    t = 0.0 if span <= 0 else (stamp - times[lower]) / span
    position = trajectory[lower, 1:4] + t * (
        trajectory[upper, 1:4] - trajectory[lower, 1:4]
    )
    quaternion = slerp(trajectory[lower, 4:8], trajectory[upper, 4:8], t)
    return pose_matrix(position, quaternion)


def heading(pose: np.ndarray, sensor_pose: np.ndarray) -> float:
    """The body's heading in the map, from the scan frame's pose there and its
    mounting in the body: a LiDAR's own x axis need not point forward."""
    body = pose @ np.linalg.inv(sensor_pose)
    return math.atan2(body[1, 0], body[0, 0])


def perturbed_guess(
    pose: np.ndarray,
    name: str,
    offset_m: float,
    yaw_deg: float,
    sensor_pose: np.ndarray,
):
    """pose moved along the body's heading in the map's horizontal plane, or turned
    about the map's vertical axis."""
    h = heading(pose, sensor_pose)
    forward = np.array([math.cos(h), math.sin(h), 0.0])
    left = np.array([-math.sin(h), math.cos(h), 0.0])
    guess = pose.copy()
    shifts = {
        "forward": forward,
        "backward": -forward,
        "left": left,
        "right": -left,
    }
    if name in shifts:
        guess[:3, 3] += offset_m * shifts[name]
        return guess
    angle = math.radians(yaw_deg if name == "yaw_left" else -yaw_deg)
    turn = np.array(
        [
            [math.cos(angle), -math.sin(angle), 0.0],
            [math.sin(angle), math.cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    guess[:3, :3] = turn @ pose[:3, :3]
    return guess


def pose_difference(a: np.ndarray, b: np.ndarray) -> tuple[float, float]:
    """Translation (m) and rotation (deg) between two poses."""
    delta = np.linalg.inv(a) @ b
    cos = (np.trace(delta[:3, :3]) - 1.0) / 2.0
    return float(np.linalg.norm(b[:3, 3] - a[:3, 3])), math.degrees(
        math.acos(max(-1.0, min(1.0, cos)))
    )


# --- sampling ---


def path_lengths(positions: np.ndarray) -> np.ndarray:
    steps = np.linalg.norm(np.diff(positions, axis=0), axis=1)
    return np.concatenate([[0.0], np.cumsum(steps)])


def select_samples(
    trajectory: np.ndarray,
    scan_stamps,
    every_m: float,
    sensor_pose: np.ndarray,
    max_gap_sec: float = 1.0,
) -> list[dict]:
    """One scan every every_m metres of the trajectory's path: the scan nearest in
    time to where the path reaches each mark, with its sensor pose in the map."""
    stamps = np.asarray(sorted(scan_stamps), dtype=float)
    if len(stamps) == 0:
        return []
    distance = path_lengths(trajectory[:, 1:4])
    samples, used = [], set()
    for mark in np.arange(0.0, distance[-1] + 1e-9, every_m):
        k = int(np.searchsorted(distance, mark))
        k = min(k, len(trajectory) - 1)
        stamp_at_mark = trajectory[k, 0]
        index = int(np.argmin(np.abs(stamps - stamp_at_mark)))
        if index in used:
            continue
        stamp = float(stamps[index])
        body = interpolate_pose(trajectory, stamp, max_gap_sec)
        if body is None:
            continue
        used.add(index)
        samples.append(
            {
                "sample": len(samples),
                "stamp": stamp,
                "distance_m": float(np.interp(stamp, trajectory[:, 0], distance)),
                "pose": body @ sensor_pose,
                "sensor_pose": sensor_pose,
            }
        )
    return samples


# --- judging ---


def horizontal_pinning(information, pose: np.ndarray, sensor_pose: np.ndarray):
    """The eigenvalues (ascending) of the horizontal constraint and how the weaker
    direction lies to the heading: "along" or "across" the route."""
    values, vectors = np.linalg.eigh(np.asarray(information, dtype=float).reshape(2, 2))
    h = heading(pose, sensor_pose)
    along = abs(vectors[0, 0] * math.cos(h) + vectors[1, 0] * math.sin(h))
    return (
        float(values[0]),
        float(values[1]),
        "along" if along >= math.sqrt(0.5) else "across",
    )


def judge_sample(
    sample: dict, reference: dict, perturbed: dict, thresholds: Thresholds
) -> dict:
    """The status of one place and its reasons, from the alignment from the pose
    (reference) and those from the guesses off it (perturbed: name -> result).
    A result is a row of lidarloc_align_batch with 'pose' a 4x4 array."""
    reasons, status = [], "PASS"

    def flag(level: str, reason: str) -> None:
        nonlocal status
        reasons.append(reason)
        if STATUS_RANK[level] > STATUS_RANK[status]:
            status = level

    row = {
        "sample": sample["sample"],
        "stamp": sample["stamp"],
        "distance_m": sample["distance_m"],
        "x": float(sample["pose"][0, 3]),
        "y": float(sample["pose"][1, 3]),
        "z": float(sample["pose"][2, 3]),
    }
    aligned = reference["ok"] and reference["target_ready"] and reference["converged"]
    offset_m, offset_deg = pose_difference(sample["pose"], reference["pose"])
    row.update(
        {
            "converged": int(aligned),
            "fitness": reference["fitness"],
            "inlier_ratio": reference["inlier_ratio"],
            "source_points": reference["source_points"],
            "offset_m": offset_m if aligned else math.nan,
            "offset_deg": offset_deg if aligned else math.nan,
            "offset_dx": float(reference["pose"][0, 3] - sample["pose"][0, 3]),
            "offset_dy": float(reference["pose"][1, 3] - sample["pose"][1, 3]),
            "offset_dz": float(reference["pose"][2, 3] - sample["pose"][2, 3]),
            "ndt_weak_ratio": reference["weak_ratio"]
            if reference["localizability_valid"]
            else math.nan,
            "pin_weak": math.nan,
            "pin_strong": math.nan,
            "pin_weak_direction": "",
        }
    )
    if aligned and reference["horizontal_constraint"] is not None:
        weak, strong, direction = horizontal_pinning(
            reference["horizontal_constraint"],
            reference["pose"],
            sample["sensor_pose"],
        )
        row.update(
            {"pin_weak": weak, "pin_strong": strong, "pin_weak_direction": direction}
        )
    if not reference["ok"] or reference["source_points"] < thresholds.min_source_points:
        flag("FAIL", "too_few_scan_points")
    elif not reference["target_ready"]:
        flag("FAIL", "no_map_here")
    elif not reference["converged"]:
        flag("FAIL", "not_converged")
    if aligned:
        if (
            offset_m > thresholds.fail_offset_m
            or offset_deg > thresholds.fail_offset_deg
        ):
            flag("FAIL", "pose_offset")
        elif (
            offset_m > thresholds.warn_offset_m
            or offset_deg > thresholds.warn_offset_deg
        ):
            flag("WARN", "pose_offset")
        inliers = reference["inlier_ratio"]
        if math.isfinite(inliers):
            if inliers < thresholds.fail_inlier_ratio:
                flag("FAIL", "scan_off_map")
            elif inliers < thresholds.warn_inlier_ratio:
                flag("WARN", "scan_off_map")
        if (
            thresholds.score_threshold is not None
            and reference["fitness"] > thresholds.score_threshold
        ):
            flag("FAIL", "score_rejected")
        if row["pin_strong"] < thresholds.min_horizontal_constraint:
            flag("WARN", "unconstrained_horizontal")
        elif row["pin_weak"] < thresholds.min_horizontal_constraint:
            flag("WARN", f"unconstrained_{row['pin_weak_direction']}")
    # The guesses come back to where the registration settles: the alignment from
    # the pose, unless it stopped short of a minimum a guess reached with a clearly
    # better fit (fitness under better_fit_ratio of it); then the best such guess.
    anchor, row["return_anchor"] = reference, "ref"
    for name in PERTURBATIONS:
        result = perturbed.get(name)
        if (
            aligned
            and result is not None
            and result["ok"]
            and result["converged"]
            and result["fitness"] < thresholds.better_fit_ratio * reference["fitness"]
            and result["fitness"] < anchor["fitness"]
        ):
            anchor, row["return_anchor"] = result, name
    failed = []
    for name in PERTURBATIONS:
        result = perturbed.get(name)
        if result is None:
            continue
        back = (
            aligned
            and result["ok"]
            and result["converged"]
            and all(
                a <= b
                for a, b in zip(
                    pose_difference(anchor["pose"], result["pose"]),
                    (thresholds.return_m, thresholds.return_deg),
                )
            )
        )
        row[f"return_{name}"] = int(back)
        if not back:
            failed.append(name)
    tried = sum(name in perturbed for name in PERTURBATIONS)
    row["return_share"] = (tried - len(failed)) / tried if tried else math.nan
    if aligned and failed:
        level = "FAIL" if row["return_share"] < thresholds.fail_return_share else "WARN"
        flag(level, "no_return_" + "+".join(failed))
    row["status"] = status
    row["reasons"] = " ".join(reasons)
    return row


def systematic_offset(rows: list[dict], thresholds: Thresholds):
    """The offset (dx, dy, dz) most places share, when it is beyond the fail
    offset: the map and the trajectory are in different frames (or the sensor
    pose is wrong), not a local defect. Only the places the surfaces pin both
    ways can show it."""
    deltas = np.array(
        [
            [r["offset_dx"], r["offset_dy"], r["offset_dz"]]
            for r in rows
            if r["converged"] and r["pin_weak"] >= thresholds.min_horizontal_constraint
        ]
    )
    if len(deltas) < 3:
        return None
    median = np.median(deltas, axis=0)
    if np.linalg.norm(median) <= thresholds.fail_offset_m:
        return None
    agree = np.linalg.norm(deltas - median, axis=1) < max(0.3, thresholds.warn_offset_m)
    if agree.mean() < 0.8:
        return None
    return [float(v) for v in median]


def stretches(rows: list[dict]) -> list[dict]:
    """Consecutive places of the same status, with the reasons met in them."""
    out: list[dict] = []
    for row in rows:
        if out and out[-1]["status"] == row["status"]:
            current = out[-1]
            current["end_m"] = row["distance_m"]
            current["samples"] += 1
            for reason in row["reasons"].split():
                current["reasons"][reason] = current["reasons"].get(reason, 0) + 1
            continue
        out.append(
            {
                "status": row["status"],
                "start_m": row["distance_m"],
                "end_m": row["distance_m"],
                "start_xyz": [row["x"], row["y"], row["z"]],
                "samples": 1,
                "reasons": dict.fromkeys(row["reasons"].split(), 1),
            }
        )
    return out


def summarize(rows: list[dict], thresholds: Thresholds) -> dict:
    counts = dict.fromkeys(STATUS_RANK, 0)
    for row in rows:
        counts[row["status"]] += 1
    verdict = "PASS"
    for status, count in counts.items():
        if count and STATUS_RANK[status] > STATUS_RANK[verdict]:
            verdict = status
    offset = systematic_offset(rows, thresholds)
    notes = []
    if offset is not None:
        verdict = "FAIL"
        notes.append(
            "The places the surfaces pin are offset from the trajectory by the same "
            f"({offset[0]:.2f}, {offset[1]:.2f}, {offset[2]:.2f}) m: the map and the "
            "trajectory are in different frames, or --sensor-pose is wrong. Fix that "
            "before reading the rest."
        )
    if not rows:
        verdict = "FAIL"
        notes.append("No scan could be placed on the trajectory.")
    reasons: dict[str, int] = {}
    for row in rows:
        for reason in row["reasons"].split():
            reasons[reason] = reasons.get(reason, 0) + 1
    finite = [r["offset_m"] for r in rows if math.isfinite(r["offset_m"])]
    return {
        "verdict": verdict,
        "samples": len(rows),
        "counts": counts,
        "route_m": rows[-1]["distance_m"] if rows else 0.0,
        "reasons": dict(sorted(reasons.items(), key=lambda kv: -kv[1])),
        "median_offset_m": float(np.median(finite)) if finite else None,
        "systematic_offset_m": offset,
        "stretches": [s for s in stretches(rows) if s["status"] != "PASS"],
        "notes": notes,
        "thresholds": thresholds.as_dict(),
    }


# --- input and output ---


def write_pcd(path: Path, points: np.ndarray) -> None:
    points = np.ascontiguousarray(points, dtype=np.float32)
    header = (
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(points)}\nDATA binary\n"
    )
    with path.open("wb") as stream:
        stream.write(header.encode("ascii"))
        stream.write(points.tobytes())


def pointcloud2_xyz(message) -> np.ndarray:
    """x, y, z (float32 fields) of a sensor_msgs/PointCloud2, finite points only."""
    offsets = {f.name: f.offset for f in message.fields}
    if not all(c in offsets for c in "xyz"):
        raise ValueError("PointCloud2 without x, y, z fields")
    count = message.width * message.height
    dtype = np.dtype(
        {
            "names": ["x", "y", "z"],
            "formats": ["<f4", "<f4", "<f4"],
            "offsets": [offsets["x"], offsets["y"], offsets["z"]],
            "itemsize": message.point_step,
        }
    )
    data = np.frombuffer(bytes(message.data), dtype=dtype, count=count)
    xyz = np.stack([data["x"], data["y"], data["z"]], axis=1).astype(np.float32)
    return xyz[np.all(np.isfinite(xyz), axis=1)]


def bag_scan_stamps(bag: Path, topic: str) -> dict[float, int]:
    """stamp (header, s) -> message index of every cloud on topic."""
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2

    stamps = {}
    for index, message in enumerate(_bag_messages(bag, topic)):
        cloud = deserialize_message(message, PointCloud2)
        stamps[cloud.header.stamp.sec + cloud.header.stamp.nanosec * 1e-9] = index
    return stamps


def _bag_messages(bag: Path, topic: str):
    import rosbag2_py

    info = rosbag2_py.Info().read_metadata(str(bag), "")
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id=info.storage_identifier),
        rosbag2_py.ConverterOptions("", ""),
    )
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    while reader.has_next():
        yield reader.read_next()[1]


def extract_bag_scans(bag: Path, topic: str, wanted: dict[int, Path]) -> None:
    """Write the clouds at the wanted message indices as PCD files."""
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2

    for index, message in enumerate(_bag_messages(bag, topic)):
        if index in wanted:
            write_pcd(
                wanted[index],
                pointcloud2_xyz(deserialize_message(message, PointCloud2)),
            )
        if index >= max(wanted):
            break


def scans_dir_stamps(directory: Path) -> dict[float, Path]:
    stamps = {}
    for path in sorted(directory.glob("*.pcd")):
        try:
            stamps[float(path.stem)] = path
        except ValueError:
            continue
    return stamps


def node_parameters(path: Path) -> dict:
    """The ros__parameters of the first node in a parameter YAML."""
    import yaml

    data = yaml.safe_load(path.read_text()) or {}
    stack = [data]
    while stack:
        item = stack.pop()
        if isinstance(item, dict):
            if "ros__parameters" in item:
                return dict(item["ros__parameters"])
            stack.extend(item.values())
    return {}


def find_align_batch(explicit: str | None) -> str:
    if explicit:
        return explicit
    found = shutil.which("lidarloc_align_batch")
    if found:
        return found
    candidates = [Path(__file__).resolve().parent / "lidarloc_align_batch"]
    try:
        from ament_index_python.packages import get_package_prefix

        prefix = Path(get_package_prefix("lidar_localization_ros2"))
        candidates.append(
            prefix / "lib" / "lidar_localization_ros2" / "lidarloc_align_batch"
        )
    except (ImportError, LookupError):
        pass
    for candidate in candidates:
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)
    raise FileNotFoundError(
        "lidarloc_align_batch not found: build the package (or the core with "
        "-DLIDAR_LOCALIZATION_CORE_ONLY=ON) and pass --align-batch"
    )


def read_results(path: Path) -> dict[str, dict]:
    results = {}
    with path.open() as stream:
        for row in csv.DictReader(stream):
            results[row["id"]] = {
                "ok": row["ok"] == "1",
                "target_ready": row["target_ready"] == "1",
                "converged": row["converged"] == "1",
                "fitness": float(row["fitness"]),
                "inlier_ratio": float(row["inlier_ratio"]),
                "source_points": int(row["source_points"]),
                "localizability_valid": row["localizability_valid"] == "1",
                "weak_ratio": float(row["weak_ratio"]),
                "horizontal_constraint": [
                    float(row[f"horizontal_constraint{k}"]) for k in range(4)
                ]
                if row["horizontal_constraint_valid"] == "1"
                else None,
                "pose": np.array([float(row[f"pose{k}"]) for k in range(16)]).reshape(
                    4, 4
                ),
            }
    return results


STATUS_COLOURS = {"PASS": (40, 180, 70), "WARN": (240, 180, 0), "FAIL": (220, 40, 40)}


def write_ply(path: Path, rows: list[dict]) -> None:
    lines = [
        "ply",
        "format ascii 1.0",
        f"element vertex {len(rows)}",
        "property float x",
        "property float y",
        "property float z",
        "property uchar red",
        "property uchar green",
        "property uchar blue",
        "end_header",
    ]
    for row in rows:
        r, g, b = STATUS_COLOURS[row["status"]]
        lines.append(f"{row['x']:.3f} {row['y']:.3f} {row['z']:.3f} {r} {g} {b}")
    path.write_text("\n".join(lines) + "\n")


REASON_TEXT = {
    "too_few_scan_points": "the scan has too few points",
    "no_map_here": "no map around the pose",
    "not_converged": "the registration did not converge",
    "pose_offset": "the registration moved off the trajectory's pose: a distorted "
    "or doubled map, a wrong trajectory, or a place the geometry does not pin",
    "scan_off_map": "much of the scan is off the map (missing or changed structure)",
    "score_rejected": "the node's score_threshold would reject the scan",
    "unconstrained_along": "few surfaces pin the pose along the route "
    "(a corridor, a tunnel, a long plain wall)",
    "unconstrained_across": "few surfaces pin the pose across the route",
    "unconstrained_horizontal": "few surfaces pin the pose horizontally at all "
    "(open ground)",
}


def describe(reason: str) -> str:
    if reason.startswith("no_return_"):
        return (
            "guesses off the pose do not come back ("
            + reason[len("no_return_") :].replace("+", ", ")
            + "): an ambiguous or repetitive place, or one the geometry barely pins"
        )
    return REASON_TEXT.get(reason, reason)


def write_report(path: Path, summary: dict, inputs: dict) -> None:
    c = summary["counts"]
    lines = [
        f"# Map check for localization: {summary['verdict']}",
        "",
        f"- Map: `{inputs['map']}`",
        f"- Trajectory: `{inputs['trajectory']}`, {summary['route_m']:.0f} m checked",
        f"- Places: {summary['samples']} (PASS {c['PASS']}, WARN {c['WARN']}, "
        f"FAIL {c['FAIL']}), every {inputs['every_m']} m",
        f"- Guesses off each place: {inputs['offset_m']} m, {inputs['offset_yaw_deg']} deg",
    ]
    if summary["median_offset_m"] is not None:
        lines.append(
            f"- Median offset from the trajectory: {summary['median_offset_m']:.3f} m"
        )
    lines.append("")
    for note in summary["notes"]:
        lines += [f"> {note}", ""]
    if summary["reasons"]:
        lines += ["## Reasons", "", "| Reason | Places | Meaning |", "|---|---|---|"]
        for reason, count in summary["reasons"].items():
            lines.append(f"| `{reason}` | {count} | {describe(reason)} |")
        lines.append("")
    if summary["stretches"]:
        lines += [
            "## Stretches that need attention",
            "",
            "| Status | Route (m) | Start (x, y, z) | Places | Reasons |",
            "|---|---|---|---|---|",
        ]
        for s in summary["stretches"]:
            xyz = ", ".join(f"{v:.1f}" for v in s["start_xyz"])
            reasons = ", ".join(f"{k} x{v}" for k, v in s["reasons"].items())
            lines.append(
                f"| {s['status']} | {s['start_m']:.0f}-{s['end_m']:.0f} | {xyz} | "
                f"{s['samples']} | {reasons} |"
            )
        lines.append("")
    lines += [
        "`places.ply` colours each checked place (green PASS, yellow WARN, red FAIL); "
        "open it over the map. `places.csv` has every number.",
        "",
    ]
    path.write_text("\n".join(lines))


def write_rows(path: Path, rows: list[dict]) -> None:
    keys: list[str] = []
    for row in rows:
        keys += [k for k in row if k not in keys]
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def jobs_for(samples: list[dict], scan_paths: dict[int, Path], args) -> list[str]:
    lines = []
    for sample in samples:
        scan = scan_paths[sample["sample"]]
        guesses = {"ref": sample["pose"]}
        for name in PERTURBATIONS:
            guesses[name] = perturbed_guess(
                sample["pose"],
                name,
                args.offset_m,
                args.offset_yaw_deg,
                sample["sensor_pose"],
            )
        for name, guess in guesses.items():
            values = " ".join(f"{v:.9f}" for v in guess.ravel())
            lines.append(f"{sample['sample']}:{name} {scan} {values}")
    return lines


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description=__doc__.splitlines()[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="\n".join(__doc__.splitlines()[2:]),
    )
    accept_negative_exponents(parser)
    parser.add_argument("--map", required=True, action="append", type=Path)
    parser.add_argument("--trajectory", required=True, type=Path)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--bag", type=Path)
    source.add_argument("--scans-dir", type=Path)
    parser.add_argument("--topic", default="/points_raw")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--params", type=Path, help="the node's parameter YAML")
    parser.add_argument(
        "--sensor-pose",
        nargs=7,
        type=float,
        metavar=("X", "Y", "Z", "QX", "QY", "QZ", "QW"),
        help="the scan frame's pose in the trajectory's body frame",
    )
    parser.add_argument("--every-m", type=float, default=5.0)
    parser.add_argument("--offset-m", type=float, default=0.5)
    parser.add_argument("--offset-yaw-deg", type=float, default=5.0)
    parser.add_argument("--score-threshold", type=float)
    parser.add_argument("--warn-inlier-ratio", type=float)
    parser.add_argument("--fail-inlier-ratio", type=float)
    parser.add_argument("--max-gap-sec", type=float, default=1.0)
    parser.add_argument("--threads", type=int, default=0)
    parser.add_argument("--align-batch", help="path of lidarloc_align_batch")
    parser.add_argument("--strict", action="store_true", help="exit 1 on WARN too")
    return parser.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    try:
        align_batch = find_align_batch(args.align_batch)
        trajectory = load_tum(args.trajectory)
    except (OSError, ValueError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    sensor_pose = (
        pose_matrix(args.sensor_pose[:3], args.sensor_pose[3:])
        if args.sensor_pose
        else np.eye(4)
    )
    parameters = node_parameters(args.params) if args.params else {}
    thresholds = Thresholds()
    if args.score_threshold is not None:
        thresholds.score_threshold = args.score_threshold
    elif "score_threshold" in parameters and str(
        parameters.get("registration_method", "NDT")
    ).upper().startswith("NDT"):
        thresholds.score_threshold = float(parameters["score_threshold"])
    if args.warn_inlier_ratio is not None:
        thresholds.warn_inlier_ratio = args.warn_inlier_ratio
    if args.fail_inlier_ratio is not None:
        thresholds.fail_inlier_ratio = args.fail_inlier_ratio

    args.out.mkdir(parents=True, exist_ok=True)
    scans_out = args.out / "scans"
    scans_out.mkdir(exist_ok=True)
    if args.scans_dir:
        by_stamp = scans_dir_stamps(args.scans_dir)
    else:
        by_stamp = bag_scan_stamps(args.bag, args.topic)
    samples = select_samples(
        trajectory, list(by_stamp), args.every_m, sensor_pose, args.max_gap_sec
    )
    if not samples:
        print("error: no scan lies on the trajectory", file=sys.stderr)
        return 2
    scan_paths = {}
    if args.scans_dir:
        for sample in samples:
            scan_paths[sample["sample"]] = by_stamp[sample["stamp"]]
    else:
        wanted = {}
        for sample in samples:
            path = scans_out / f"{sample['stamp']:.6f}.pcd"
            wanted[by_stamp[sample["stamp"]]] = path
            scan_paths[sample["sample"]] = path
        extract_bag_scans(args.bag, args.topic, wanted)

    jobs = args.out / "jobs.txt"
    jobs.write_text("\n".join(jobs_for(samples, scan_paths, args)) + "\n")
    results_path = args.out / "alignments.csv"
    command = [align_batch, "--jobs", str(jobs), "--out", str(results_path)]
    for map_path in args.map:
        command += ["--map", str(map_path)]
    for key, flag in PARAMETER_FLAGS.items():
        if key in parameters:
            command += [flag, str(parameters[key])]
    if parameters.get("enable_local_map_crop"):
        command += [
            "--local-map-radius",
            str(parameters.get("local_map_radius", 150.0)),
        ]
    if args.threads:
        command += ["--threads", str(args.threads)]
    print(
        f"aligning {len(samples)} places x {1 + len(PERTURBATIONS)} guesses", flush=True
    )
    if subprocess.call(command) != 0:
        print("error: lidarloc_align_batch failed", file=sys.stderr)
        return 2
    results = read_results(results_path)
    rows = []
    for sample in samples:
        key = sample["sample"]
        perturbed = {
            name: results[f"{key}:{name}"]
            for name in PERTURBATIONS
            if f"{key}:{name}" in results
        }
        rows.append(judge_sample(sample, results[f"{key}:ref"], perturbed, thresholds))

    summary = summarize(rows, thresholds)
    inputs = {
        "map": ", ".join(str(m) for m in args.map),
        "trajectory": str(args.trajectory),
        "every_m": args.every_m,
        "offset_m": args.offset_m,
        "offset_yaw_deg": args.offset_yaw_deg,
    }
    summary["inputs"] = inputs
    write_rows(args.out / "places.csv", rows)
    write_ply(args.out / "places.ply", rows)
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    write_report(args.out / "report.md", summary, inputs)
    c = summary["counts"]
    print(
        f"{summary['verdict']}: {summary['samples']} places over {summary['route_m']:.0f} m "
        f"(PASS {c['PASS']}, WARN {c['WARN']}, FAIL {c['FAIL']}); see {args.out / 'report.md'}"
    )
    if summary["verdict"] == "FAIL" or (args.strict and summary["verdict"] == "WARN"):
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
