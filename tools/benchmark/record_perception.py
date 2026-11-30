#!/usr/bin/env python3
"""Record what a detector reports and what the simulator injected, for scoring.

Writes into <run_dir>:
  perception_events.csv  one row per array message and per object in it: kind
                         (gt_scan, gt, det_scan, det), the receive time and the
                         message stamp (seconds), id, class_id, box centre, size,
                         yaw and score
  perception_points.csv  per scan with injected points: the stamp, the points
                         injected (the labels topic), the points the detector
                         flagged (its points topic) and the flagged ones that are
                         injected

The ground truth is dynamic_obstacles.py's ``--objects-topic`` and ``--label-topic``;
the detector is map_diff_object_detector.py (or anything publishing a
Detection3DArray and a cloud of the points it calls dynamic). The receive time is the
node's clock: run it with use_sim_time when replaying a bag, so a detection's latency
is its receive time less its stamp.

usage: record_perception.py RUN_DIR --detections T --objects T [--labels T]
                            [--points T] [--use-sim-time]
"""

from __future__ import annotations

import argparse
import contextlib
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import dynamic_obstacles as dyn

EVENT_COLUMNS = (
    "kind",
    "recv",
    "stamp",
    "id",
    "class_id",
    "x",
    "y",
    "z",
    "sx",
    "sy",
    "sz",
    "yaw",
    "score",
)
POINT_COLUMNS = ("stamp", "injected", "flagged", "true_positive")


def array_rows(kind: str, msg, recv: float) -> list[list]:
    """The CSV rows of one Detection3DArray: a scan row, then one per detection."""
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    rows = [[f"{kind}_scan", f"{recv:.6f}", f"{stamp:.6f}"] + [""] * 10]
    for d in msg.detections:
        c, s = d.bbox.center, d.bbox.size
        q = c.orientation
        yaw = 2.0 * np.arctan2(q.z, q.w)
        hypothesis = d.results[0].hypothesis if d.results else None
        rows.append(
            [
                kind,
                f"{recv:.6f}",
                f"{stamp:.6f}",
                d.id,
                hypothesis.class_id if hypothesis else "",
                f"{c.position.x:.4f}",
                f"{c.position.y:.4f}",
                f"{c.position.z:.4f}",
                f"{s.x:.4f}",
                f"{s.y:.4f}",
                f"{s.z:.4f}",
                f"{yaw:.4f}",
                f"{hypothesis.score:.4f}" if hypothesis else "",
            ]
        )
    return rows


def count_matches(injected: np.ndarray, flagged: np.ndarray) -> int:
    """How many FLAGGED points are INJECTED points (exact, to a millimetre)."""
    if not len(injected) or not len(flagged):
        return 0
    keys = np.unique(dyn.voxel_keys(injected, 0.001))
    got = dyn.voxel_keys(flagged, 0.001)
    pos = np.minimum(np.searchsorted(keys, got), len(keys) - 1)
    return int((keys[pos] == got).sum())


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--detections", required=True)
    parser.add_argument("--objects", required=True)
    parser.add_argument("--labels")
    parser.add_argument("--points")
    parser.add_argument("--use-sim-time", action="store_true")
    args = parser.parse_args(
        dyn.strip_ros_args((sys.argv if argv is None else argv)[1:])
    )

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from vision_msgs.msg import Detection3DArray

    rclpy.init(
        args=["--ros-args", "-p", f"use_sim_time:={str(args.use_sim_time).lower()}"]
    )
    node = rclpy.create_node("benchmark_perception_recorder")
    reliable = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE)
    args.run_dir.mkdir(parents=True, exist_ok=True)
    labels: dict[int, np.ndarray] = {}
    flagged: dict[int, np.ndarray] = {}

    def now() -> float:
        return node.get_clock().now().nanoseconds * 1e-9

    with contextlib.ExitStack() as stack:
        events = stack.enter_context(
            (args.run_dir / "perception_events.csv").open("w", newline="")
        )
        points = stack.enter_context(
            (args.run_dir / "perception_points.csv").open("w", newline="")
        )
        event_writer = csv.writer(events)
        event_writer.writerow(EVENT_COLUMNS)
        point_writer = csv.writer(points)
        point_writer.writerow(POINT_COLUMNS)

        def record(kind):
            def on_array(msg):
                event_writer.writerows(array_rows(kind, msg, now()))
                events.flush()

            return on_array

        def stamp_ns(msg):
            return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

        def settle(key):
            """Score a scan once its labels and its flagged points have both come."""
            if key in labels and key in flagged:
                injected, got = labels.pop(key), flagged.pop(key)
                point_writer.writerow(
                    [
                        f"{key * 1e-9:.6f}",
                        len(injected),
                        len(got),
                        count_matches(injected, got),
                    ]
                )
                points.flush()
            for table in (labels, flagged):
                for old in sorted(table)[:-50]:
                    del table[old]

        def on_labels(msg):
            _, xyz, _ = dyn.cloud_arrays(msg)
            labels[stamp_ns(msg)] = xyz
            settle(stamp_ns(msg))

        def on_points(msg):
            _, xyz, _ = dyn.cloud_arrays(msg)
            flagged[stamp_ns(msg)] = xyz
            settle(stamp_ns(msg))

        node.create_subscription(Detection3DArray, args.objects, record("gt"), reliable)
        node.create_subscription(
            Detection3DArray, args.detections, record("det"), reliable
        )
        if args.labels and args.points:
            node.create_subscription(PointCloud2, args.labels, on_labels, reliable)
            node.create_subscription(PointCloud2, args.points, on_points, reliable)
        with contextlib.suppress(KeyboardInterrupt, ExternalShutdownException):
            rclpy.spin(node)
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
