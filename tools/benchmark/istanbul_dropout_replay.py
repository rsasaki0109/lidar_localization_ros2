#!/usr/bin/env python3
"""Replay a window of the Autoware Istanbul localization bag with LiDAR dropouts
through the localizer and the safety gate, and report how each part reacts.

usage: istanbul_dropout_replay.py --ws WS --fixture DIR --bag BAG --map PCD
                                  --start SEC --duration SEC --out DIR
                                  [--dropout AT:LEN ...] [--preset FILE] [--set KEY=VALUE ...]

A relay sits between the bag's cloud topic and the localizer and drops the scans
of each dropout (AT seconds into the window, LEN seconds long, by header stamp).
The safety gate (localization_safety_gate.py) gates a constant 0.5 m/s command.
For every dropout the report gives, in wall seconds from the last scan before it:
when the watchdog's `cloud input` turned ERROR and when the gate's output went to
zero, and, from the first scan after it, when the gate passed commands again, and
the pose error against the bag's GNSS pose in the 10 s after it. FIXTURE is
istanbul_prepare.py's output; the run directory gets istanbul_replay.py's files
plus probe.jsonl (relay, diagnostics and gate events) and dropouts.json.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import istanbul_replay as ir

RELAYED = "/cloud_after_dropouts"
CMD_IN = "/dropout_probe/cmd_vel_in"
CMD_OUT = "/dropout_probe/cmd_vel_out"


def parse_dropouts(items):
    dropouts = []
    for item in items:
        at, length = (float(v) for v in item.split(":", 1))
        dropouts.append((at, length))
    return sorted(dropouts)


def probe(t_start, dropouts, out):
    """Relay the clouds minus the dropouts, drive the gate, log what happens."""
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2

    rclpy.init()
    node = Node("dropout_probe")
    log = open(out / "probe.jsonl", "w")  # noqa: SIM115 - closed after spin

    def event(kind, **fields):
        log.write(json.dumps({"wall": time.time(), "kind": kind, **fields}) + "\n")
        log.flush()

    relay = node.create_publisher(PointCloud2, RELAYED, 10)

    def on_cloud(msg):
        rel = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 - t_start
        dropped = any(at <= rel < at + length for at, length in dropouts)
        if not dropped:
            relay.publish(msg)
        event("scan", rel=round(rel, 3), dropped=dropped)

    def on_diag(msg):
        for status in msg.status:
            if status.name.startswith("lidar_localization: "):
                level = status.level
                level = (
                    level[0] if isinstance(level, (bytes, bytearray)) else int(level)
                )
                event("health", task=status.name.split(": ", 1)[1], level=level)

    # The bag offers its recorded best-effort QoS.
    node.create_subscription(PointCloud2, ir.CLOUD, on_cloud, qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, "/diagnostics", on_diag, 50)
    node.create_subscription(
        Twist, CMD_OUT, lambda m: event("cmd", vx=round(m.linear.x, 3)), 50
    )
    cmd = node.create_publisher(Twist, CMD_IN, 10)
    command = Twist()
    command.linear.x = 0.5
    node.create_timer(0.05, lambda: cmd.publish(command))
    signal.signal(signal.SIGINT, lambda *_: rclpy.try_shutdown())
    with contextlib.suppress(Exception):  # the SIGINT shutdown
        rclpy.spin(node)
    log.close()


def start(ws, command, env, log_path):
    return subprocess.Popen(
        ["bash", "-c", ir.shell(ws, f"exec {command}")],
        stdout=open(log_path, "w"),
        stderr=subprocess.STDOUT,
        env=env,
        start_new_session=True,
    )


def stop(*procs):
    for proc in procs:
        with contextlib.suppress(ProcessLookupError):
            os.killpg(proc.pid, signal.SIGINT)
    for proc in procs:
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)


def run(args):
    out, fixture = Path(args.out), Path(args.fixture)
    out.mkdir(parents=True, exist_ok=True)
    dropouts = parse_dropouts(args.dropout)
    ref = ir.load_reference(fixture)
    t_start = ir.window_start_stamp(fixture, args.start)
    params = ir.window_params(
        ir.REPO / "param" / args.preset, args.map, ref, t_start, args.set
    )
    (out / "params.yaml").write_text(yaml.safe_dump(params))
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), RCUTILS_COLORIZED_OUTPUT="0")
    lib = f"{args.ws}/install/lidar_localization_ros2/lib/lidar_localization_ros2"

    node = start(
        args.ws,
        f"{lib}/lidar_localization_node --ros-args --params-file {out}/params.yaml "
        f"-r cloud:={RELAYED} -r twist:={ir.TWIST}",
        env,
        out / "node.log",
    )
    procs = [node]
    try:
        for transition in ("configure", "activate"):
            deadline = time.time() + 900
            while True:
                result = subprocess.run(
                    [
                        "bash",
                        "-c",
                        ir.shell(
                            args.ws,
                            f"{ir.ROS2} lifecycle set /lidar_localization {transition}",
                        ),
                    ],
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=900,
                )
                if "successful" in result.stdout:
                    break
                if time.time() > deadline or node.poll() is not None:
                    raise RuntimeError(f"{transition} failed; see node.log")
                time.sleep(2.0)
        procs.append(
            start(
                args.ws,
                f"{ir.PYTHON} {lib}/localization_safety_gate.py --ros-args "
                f"-p cmd_vel_in:={CMD_IN} -p cmd_vel_out:={CMD_OUT}",
                env,
                out / "gate.log",
            )
        )
        procs.append(
            start(
                args.ws,
                f"{ir.PYTHON} {ir.REPO}/tools/benchmark/record_pose.py {out}",
                env,
                out / "recorder.log",
            )
        )
        procs.append(
            start(
                args.ws,
                f"{ir.PYTHON} {Path(__file__).resolve()} --probe {t_start!r} "
                f"--out {out} " + " ".join(f"--dropout {a}:{b}" for a, b in dropouts),
                env,
                out / "probe.log",
            )
        )
        time.sleep(3.0)
        subprocess.run(
            [
                "bash",
                "-c",
                ir.shell(
                    args.ws,
                    f"{ir.ROS2} bag play {args.bag} --delay 2.0 --start-offset {args.start} "
                    f"--playback-duration {args.duration} --topics /clock {ir.CLOUD} {ir.TWIST}",
                ),
            ],
            env=env,
            check=True,
            capture_output=True,
        )
        time.sleep(3.0)
    finally:
        stop(*reversed(procs))

    report = analyze(out, dropouts, ref, t_start, args.duration)
    report["window"] = ir.evaluate(
        out / "est.tum", ref, t_start, t_start + args.duration
    )
    report.update(
        {"start": args.start, "duration": args.duration, "preset": args.preset}
    )
    (out / "dropouts.json").write_text(json.dumps(report, indent=1))
    print(json.dumps(report, indent=1))


def analyze(out, dropouts, ref, t_start, duration):
    events = [
        json.loads(line) for line in (out / "probe.jsonl").read_text().splitlines()
    ]
    scans = [e for e in events if e["kind"] == "scan"]
    results = []
    for at, length in dropouts:
        before = [e for e in scans if not e["dropped"] and e["rel"] < at]
        after = [e for e in scans if not e["dropped"] and e["rel"] >= at + length]
        if not before or not after:
            results.append({"at": at, "length": length, "error": "no scans around it"})
            continue
        last, first = before[-1]["wall"], after[0]["wall"]

        def first_event(predicate, since, until=None):
            for e in events:
                within = until is None or e["wall"] <= until
                if e["wall"] >= since and within and predicate(e):
                    return round(e["wall"] - since, 2)
            return None

        resume = first_event(lambda e: e["kind"] == "cmd" and e["vx"] > 0.1, first)
        t0 = after[0]["rel"] + t_start
        recovered = ir.evaluate(out / "est.tum", ref, t0, t0 + 10.0)
        results.append(
            {
                "at": at,
                "length": length,
                "cloud_error_after_last_scan_sec": first_event(
                    lambda e: (
                        e["kind"] == "health"
                        and e["task"] == "cloud input"
                        and e["level"] >= 2
                    ),
                    last,
                    first,
                ),
                "gate_zero_after_last_scan_sec": first_event(
                    lambda e: e["kind"] == "cmd" and e["vx"] == 0.0, last, first + 1.0
                ),
                "localization_error_during": first_event(
                    lambda e: (
                        e["kind"] == "health"
                        and e["task"] == "localization"
                        and e["level"] >= 2
                    ),
                    last,
                    first,
                )
                is not None,
                "gate_resume_after_first_scan_sec": resume,
                "next_10s_trans3d_m": recovered.get("trans3d_m"),
                "next_10s_yaw_deg": recovered.get("yaw_deg"),
            }
        )
    return {"dropouts": results}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--probe", type=float, help=argparse.SUPPRESS)
    parser.add_argument("--ws")
    parser.add_argument("--fixture")
    parser.add_argument("--bag")
    parser.add_argument("--map")
    parser.add_argument("--start", type=float, default=0.0)
    parser.add_argument("--duration", type=float, default=90.0)
    parser.add_argument("--out", required=True)
    parser.add_argument(
        "--dropout",
        action="append",
        default=[],
        help="AT:LEN, seconds into the window and length (repeatable)",
    )
    parser.add_argument("--preset", default="istanbul_gtsam_smoother.yaml")
    parser.add_argument("--domain", type=int, default=74)
    parser.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    args = parser.parse_args()
    if args.probe is not None:
        probe(args.probe, parse_dropouts(args.dropout), Path(args.out))
    else:
        for name in ("ws", "fixture", "bag", "map"):
            if not getattr(args, name):
                parser.error(f"--{name} is required")
        run(args)
