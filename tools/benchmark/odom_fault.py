#!/usr/bin/env python3
"""Inject an odometry fault into a replay: a step, or a drift, in the odom TF.

The odometry publishes its TF under other frames (``odom_frame:=odom_raw
base_frame:=odom_raw_base``); this relay republishes each ``odom_raw -> odom_raw_base``
transform as ``odom -> BASE`` (``--output-child``), moved by the fault at its stamp, so
the localizer reads a faulty odometry and nothing else in the replay changes. Both
frames must be renamed: a frame with two parents on /tf (``odom_raw`` and ``odom``)
breaks the localizer's lookups. The fault is applied in the odom frame, about the robot's position
when it starts:

  step   at ``--at`` the odometry jumps by ``--step-x/--step-y`` (m) and turns by
         ``--step-yaw-deg`` about the robot, and keeps the offset;
  drift  from ``--at`` for ``--duration`` seconds the offset grows at ``--drift-speed``
         (m/s) along ``--drift-heading-deg`` (odom frame) and ``--drift-yaw-rate-deg``
         (deg/s), then is held.

Both can be combined. ``--at`` is in seconds after ``--bag-start`` (the bag's first
stamp; run_benchmark.py passes it), else after the first odom TF. ``--log CSV`` writes
the offset at every republished stamp (stamp, dx, dy, dyaw_deg in the odom frame).

usage: odom_fault.py --at SEC [--bag-start STAMP] [--step-x M] [--step-y M]
                     [--step-yaw-deg DEG] [--drift-speed M_S] [--drift-heading-deg DEG]
                     [--drift-yaw-rate-deg DEG_S] [--duration SEC]
                     [--input-frame odom_raw] [--input-child odom_raw_base]
                     [--output-frame odom] [--output-child BASE] [--log CSV]
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path


def quat_multiply(a: tuple, b: tuple) -> tuple:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


class Fault:
    """The offset (dx, dy, dyaw) at a time after the fault starts."""

    def __init__(self, args: argparse.Namespace):
        self.step = (args.step_x, args.step_y, math.radians(args.step_yaw_deg))
        self.speed = args.drift_speed
        self.heading = math.radians(args.drift_heading_deg)
        self.yaw_rate = math.radians(args.drift_yaw_rate_deg)
        self.duration = max(0.0, args.duration)

    def offset(self, since_sec: float) -> tuple[float, float, float]:
        if since_sec < 0.0:
            return 0.0, 0.0, 0.0
        drift_sec = min(since_sec, self.duration)
        distance = self.speed * drift_sec
        return (
            self.step[0] + distance * math.cos(self.heading),
            self.step[1] + distance * math.sin(self.heading),
            self.step[2] + self.yaw_rate * drift_sec,
        )


def apply_offset(
    pivot: tuple[float, float], offset: tuple[float, float, float], transform
) -> None:
    """Move TRANSFORM (geometry_msgs/Transform, odom frame) by the offset about PIVOT."""
    dx, dy, dyaw = offset
    c, s = math.cos(dyaw), math.sin(dyaw)
    t = transform.translation
    rx, ry = t.x - pivot[0], t.y - pivot[1]
    t.x = pivot[0] + c * rx - s * ry + dx
    t.y = pivot[1] + s * rx + c * ry + dy
    q = transform.rotation
    turn = (0.0, 0.0, math.sin(dyaw / 2.0), math.cos(dyaw / 2.0))
    q.x, q.y, q.z, q.w = quat_multiply(turn, (q.x, q.y, q.z, q.w))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--at", type=float, required=True)
    parser.add_argument("--bag-start", type=float, default=float("nan"))
    parser.add_argument("--step-x", type=float, default=0.0)
    parser.add_argument("--step-y", type=float, default=0.0)
    parser.add_argument("--step-yaw-deg", type=float, default=0.0)
    parser.add_argument("--drift-speed", type=float, default=0.0)
    parser.add_argument("--drift-heading-deg", type=float, default=0.0)
    parser.add_argument("--drift-yaw-rate-deg", type=float, default=0.0)
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--input-frame", default="odom_raw")
    parser.add_argument("--input-child", default="odom_raw_base")
    parser.add_argument("--output-frame", default="odom")
    parser.add_argument("--output-child", required=True)
    parser.add_argument("--log", type=Path)
    args = parser.parse_args(argv)

    import rclpy
    import rclpy.executors
    from tf2_msgs.msg import TFMessage

    fault = Fault(args)
    state = {"reference": args.bag_start, "pivot": None}
    rows: list[list[str]] = []

    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    node = rclpy.create_node("odom_fault")
    publisher = node.create_publisher(TFMessage, "/tf", 100)

    def relay(message) -> None:
        out = []
        for transform in message.transforms:
            if (
                transform.header.frame_id.lstrip("/") != args.input_frame
                or transform.child_frame_id.lstrip("/") != args.input_child
            ):
                continue
            stamp = transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9
            if not math.isfinite(state["reference"]):
                state["reference"] = stamp
            since = stamp - (state["reference"] + args.at)
            if since >= 0.0 and state["pivot"] is None:
                t = transform.transform.translation
                state["pivot"] = (t.x, t.y)
                print(
                    f"fault starts at {stamp:.3f} (pivot {t.x:.3f} {t.y:.3f})",
                    flush=True,
                )
            offset = fault.offset(since)
            if state["pivot"] is not None:
                apply_offset(state["pivot"], offset, transform.transform)
            transform.header.frame_id = args.output_frame
            transform.child_frame_id = args.output_child
            out.append(transform)
            rows.append(
                [
                    f"{stamp:.6f}",
                    f"{offset[0]:.4f}",
                    f"{offset[1]:.4f}",
                    f"{math.degrees(offset[2]):.3f}",
                ]
            )
        if out:
            publisher.publish(TFMessage(transforms=out))

    node.create_subscription(TFMessage, "/tf", relay, 100)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        if args.log:
            with open(args.log, "w", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(["stamp", "dx", "dy", "dyaw_deg"])
                writer.writerows(rows)
    return 0


if __name__ == "__main__":
    sys.exit(main())
