#!/usr/bin/env python3
"""Replay a window of the Autoware Istanbul localization bag with LiDAR dropouts
(and optionally a kidnap) through the localizer and the safety gate, and report how
each part reacts.

usage: istanbul_dropout_replay.py --ws WS --fixture DIR --bag BAG --map PCD
                                  --start SEC --duration SEC --out DIR
                                  [--dropout AT:LEN ...] [--kidnap AT:DX:DY:DYAW]
                                  [--obey-gate [--brake A] [--speed-up A]]
                                  [--recovery GRID_YAML] [--preset FILE]
                                  [--set KEY=VALUE ...] [--g2-set KEY=VALUE ...]
                                  [--supervisor-set KEY=VALUE ...] [--gate-set KEY:=VALUE ...]

A relay sits between the bag's cloud topic and the localizer and drops the scans
of each dropout (AT seconds into the window, LEN seconds long, by header stamp).
The safety gate (localization_safety_gate.py) gates a constant 0.5 m/s command.
For every dropout the report gives, in wall seconds from the last scan before it:
when the watchdog's `cloud input` turned ERROR and when the gate's output went to
zero, and, from the first scan after it, when the gate passed commands again, and
the pose error against the bag's GNSS pose in the 10 s after it. FIXTURE is
istanbul_prepare.py's output; the run directory gets istanbul_replay.py's files
plus probe.jsonl (relay, diagnostics, gate, reset and request events) and
dropouts.json.

--recovery also starts G2 (global_localization_node.py on GRID_YAML, an occupancy
grid of the map, and the map for registration) and the reinitialization supervisor
with the defaults of global_localization_recovery.launch.py, both on the bag clock.
--kidnap publishes a wrong /initialpose AT seconds into the window: the GNSS pose
then, moved by DX, DY metres in the map frame and turned by DYAW degrees. The report
then gives when reinitialization was requested, each reset the supervisor published
and how far it was from the GNSS pose, and when the pose came back within 2 m and
stayed there for 10 s.

A recorded vehicle drives on while the gate holds the commands. --obey-gate replays one
that does as it is told: from the kidnap on it brakes (--brake M/S2) while the gate's
output is zero, stands still, and speeds up again (--speed-up M/S2) when the gate opens.
The relay does that by playing the recorded clouds and twist late: each output stamp maps
to the place the vehicle has reached. It sees the nearest recorded cloud, moved by the way
between; a standing vehicle repeats it with a zero twist. The report is then against the
GNSS pose of that place. The repeated cloud carries no new noise and nothing moves in it.

--cloud-reliable plays, relays and receives the clouds with reliable QoS. Best effort
(the default) loses large ones, as many as half of Boreas' 1.3 MB on a slow machine, and
the gate then stops the vehicle for a relay it would not have on the road.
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

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import istanbul_replay as ir

RELAYED = "/cloud_after_dropouts"
RELAYED_TWIST = "/twist_of_obedient_vehicle"
CMD_IN = "/dropout_probe/cmd_vel_in"
CMD_OUT = "/dropout_probe/cmd_vel_out"
# global_localization_recovery.launch.py's defaults for G2 and the supervisor.
G2_PARAMS = {
    "enable_registration_scoring": True,
    "registration_score_gate": 6.0,
    "use_cpp_backend": True,
    "angular_resolution_deg": 10.0,
    "max_scan_points": 256,
    "pyramid_depth": 4,
    "max_candidates": 16,
    "nms_radius_m": 2.0,
    "ndt_local_map_radius": 150.0,
    # base_link is on the ground: seed each 2D candidate at the map's ground there.
    "registration_sensor_height_m": 0.0,
}
SUPERVISOR_PARAMS = {
    "min_candidate_score": 0.15,
    "max_attempts": 5,
    "query_timeout_sec": 45.0,
    "settle_timeout_sec": 20.0,
    "recovery_confirmation_samples": 3,
    "recovery_fitness_threshold": 1.5,
    "max_walk_candidates": 4,
    "confirm_cross_check": True,
    "cross_check_mismatch_m": 5.0,
}


def parse_dropouts(items):
    dropouts = []
    for item in items:
        at, length = (float(v) for v in item.split(":", 1))
        dropouts.append((at, length))
    return sorted(dropouts)


class ObedientDrive:
    """Where on the recorded drive a vehicle is that brakes while it is told to stop.

    Times are header stamps. drive_time(t) is the recorded time whose place the
    vehicle has reached at t: t itself until it first brakes, later behind it.
    """

    def __init__(self, brake, speed_up):
        self.brake, self.speed_up = brake, speed_up
        self.limit = None  # the speed the vehicle may drive, None = as recorded
        self.ratio = 1.0  # its speed as a share of the recorded one
        self.times, self.places = [], []

    def step(self, t, recorded_speed, stop):
        """Advance to T, at RECORDED_SPEED where the vehicle is now; return the place."""
        if not self.times:
            self.times, self.places = [t], [t]
            return t
        dt = t - self.times[-1]
        if dt <= 0.0:
            return self.places[-1]
        speed = abs(recorded_speed)
        if stop:
            now = speed * self.ratio if self.limit is None else self.limit
            self.limit = max(0.0, min(now, speed) - self.brake * dt)
        elif self.limit is not None:
            self.limit += self.speed_up * dt
            if self.limit >= speed:
                self.limit = None
        if self.limit is None:
            self.ratio = 1.0
        else:
            self.ratio = min(1.0, self.limit / speed) if speed > 0.1 else 0.0
        self.times.append(t)
        self.places.append(self.places[-1] + self.ratio * dt)
        return self.places[-1]

    def drive_time(self, t):
        if not self.times:
            return t
        # The latest step may be a little older than T.
        ahead = max(0.0, t - self.times[-1]) * self.ratio
        return float(np.interp(t, self.times, self.places)) + ahead


def seen_from(points, twist, dt):
    """POINTS (N x 3, vehicle frame) as seen DT s further along TWIST (vx, vy, wz)."""
    vx, vy, wz = twist
    # Halfway of the turn is the direction of the chord.
    half = 0.5 * wz * dt
    c, s = np.cos(half), np.sin(half)
    x = points[:, 0] - (c * vx - s * vy) * dt
    y = points[:, 1] - (s * vx + c * vy) * dt
    c, s = np.cos(wz * dt), np.sin(wz * dt)
    return np.stack([c * x + s * y, -s * x + c * y, points[:, 2]], axis=1)


def driven_reference(ref, scans):
    """REF with the time axis of a vehicle that obeyed the gate.

    SCANS are the (stamp, recorded stamp) pairs of the relayed clouds.
    """
    scans = np.asarray(sorted(scans))
    out = np.empty((len(scans), ref.shape[1]))
    out[:, 0] = scans[:, 0]
    for i in (1, 2, 3):
        out[:, i] = np.interp(scans[:, 1], ref[:, 0], ref[:, i])
    nearest = np.clip(np.searchsorted(ref[:, 0], scans[:, 1]), 0, len(ref) - 1)
    out[:, 4:] = ref[nearest, 4:]
    # A scan can be stamped a little before the one relayed ahead of it.
    return out[np.concatenate(([True], np.diff(out[:, 0]) > 0.0))]


def probe(t_start, dropouts, out, kidnap=None, obey=None, reliable=False):
    """Relay the clouds minus the dropouts, drive the gate, log what happens."""
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import (
        PoseWithCovarianceStamped,
        Twist,
        TwistWithCovarianceStamped,
    )
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Bool

    rclpy.init()
    node = Node("dropout_probe")
    log = open(out / "probe.jsonl", "w")  # noqa: SIM115 - closed after spin

    def event(kind, **fields):
        log.write(json.dumps({"wall": time.time(), "kind": kind, **fields}) + "\n")
        log.flush()

    relay = node.create_publisher(PointCloud2, RELAYED, 10)
    initialpose = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    kidnapped = []
    drive = ObedientDrive(*obey) if obey else None
    relay_twist = node.create_publisher(TwistWithCovarianceStamped, RELAYED_TWIST, 50)
    clouds, twists = [], []  # recorded and not passed yet, oldest first
    gate = {"stopped": False, "standing": False}

    def sec(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def on_twist(msg):
        t = sec(msg.header.stamp)
        twists.append((t, msg))
        while len(twists) > 1 and twists[1][0] <= drive.places[-1]:
            twists.pop(0)
        recorded = twists[0][1].twist.twist
        drive.step(t, recorded.linear.x, bool(kidnapped) and gate["stopped"])
        moved = TwistWithCovarianceStamped()
        moved.header.frame_id = msg.header.frame_id
        moved.header.stamp = msg.header.stamp
        moved.twist.covariance = twists[0][1].twist.covariance
        for part in ("linear", "angular"):
            for axis in ("x", "y", "z"):
                value = getattr(getattr(recorded, part), axis) * drive.ratio
                setattr(getattr(moved.twist.twist, part), axis, value)
        relay_twist.publish(moved)
        standing = drive.ratio == 0.0
        if standing != gate["standing"]:
            gate["standing"] = standing
            event("standing" if standing else "moving", rel=round(t - t_start, 3))

    def on_cloud_obeying(msg):
        t = sec(msg.header.stamp)
        place = drive.drive_time(t)
        clouds.append((t, msg))
        if t - place < 1.0e-3:  # it has never braked
            del clouds[:-1]
            on_cloud(msg, t)
            return
        # The sensor keeps its rate. The vehicle is between two recorded clouds: the
        # nearer one, moved by the way between. Unmoved, a crawling vehicle would see
        # the scene jump by a whole recorded step (2 m at 20 m/s) at a speed of 0.
        while len(clouds) > 1 and abs(clouds[1][0] - place) <= abs(
            clouds[0][0] - place
        ):
            clouds.pop(0)
        at, cloud = clouds[0]
        recorded = twists[0][1].twist.twist
        twist = (recorded.linear.x, recorded.linear.y, recorded.angular.z)
        offsets = {field.name: field.offset for field in cloud.fields}
        data = np.frombuffer(cloud.data, np.uint8).reshape(-1, cloud.point_step).copy()
        columns = [slice(offsets[axis], offsets[axis] + 4) for axis in "xyz"]
        points = np.concatenate([data[:, c] for c in columns], axis=1)
        points = seen_from(points.copy().view(np.float32), twist, place - at)
        for column, values in zip(columns, points.T):
            data[:, column] = values.astype(np.float32).view(np.uint8).reshape(-1, 4)
        moved = PointCloud2(
            header=msg.header,
            height=cloud.height,
            width=cloud.width,
            fields=cloud.fields,
            is_bigendian=cloud.is_bigendian,
            point_step=cloud.point_step,
            row_step=cloud.row_step,
            is_dense=cloud.is_dense,
        )
        moved.data = data.tobytes()
        on_cloud(moved, place)

    def on_cloud(msg, place=None):
        rel = sec(msg.header.stamp) - t_start
        dropped = any(at <= rel < at + length for at, length in dropouts)
        if kidnap is not None and not kidnapped and rel >= kidnap[0]:
            _, x, y, z, yaw = kidnap
            pose = PoseWithCovarianceStamped()
            pose.header.stamp = msg.header.stamp
            pose.header.frame_id = "map"
            pose.pose.pose.position.x, pose.pose.pose.position.y = x, y
            pose.pose.pose.position.z = z
            pose.pose.pose.orientation.z = float(np.sin(yaw / 2.0))
            pose.pose.pose.orientation.w = float(np.cos(yaw / 2.0))
            initialpose.publish(pose)
            kidnapped.append(rel)
            event("kidnap", rel=round(rel, 3))
        if not dropped:
            relay.publish(msg)
        extra = {} if place is None else {"recorded_rel": round(place - t_start, 3)}
        event("scan", rel=round(rel, 3), dropped=dropped, **extra)

    def on_initialpose(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        event(
            "initialpose",
            rel=round(stamp - t_start, 3),
            x=p.x,
            y=p.y,
            z=p.z,
            yaw=ir.yaw_of(q.x, q.y, q.z, q.w),
        )

    def on_diag(msg):
        for status in msg.status:
            if status.name.startswith("lidar_localization: "):
                level = status.level
                level = (
                    level[0] if isinstance(level, (bytes, bytearray)) else int(level)
                )
                event("health", task=status.name.split(": ", 1)[1], level=level)

    # The bag offers its recorded best-effort QoS unless --cloud-reliable changes it.
    node.create_subscription(
        PointCloud2,
        ir.CLOUD,
        on_cloud_obeying if drive else on_cloud,
        10 if reliable else qos_profile_sensor_data,
    )
    if drive:
        node.create_subscription(
            TwistWithCovarianceStamped, ir.TWIST, on_twist, qos_profile_sensor_data
        )
    node.create_subscription(DiagnosticArray, "/diagnostics", on_diag, 50)
    node.create_subscription(
        PoseWithCovarianceStamped, "/initialpose", on_initialpose, 10
    )
    node.create_subscription(
        Bool,
        "/reinitialization_requested",
        lambda m: event("request", value=bool(m.data)),
        10,
    )

    def on_command(msg):
        gate["stopped"] = msg.linear.x == 0.0
        event("cmd", vx=round(msg.linear.x, 3))

    node.create_subscription(Twist, CMD_OUT, on_command, 50)
    cmd = node.create_publisher(Twist, CMD_IN, 10)
    command = Twist()
    command.linear.x = 0.5
    node.create_timer(0.05, lambda: cmd.publish(command))
    signal.signal(signal.SIGINT, lambda *_: rclpy.try_shutdown())
    with contextlib.suppress(Exception):  # the SIGINT shutdown
        rclpy.spin(node)
    log.close()


def ref_pose(ref, stamp):
    """GNSS x, y, z and yaw at STAMP."""
    k = min(int(np.searchsorted(ref[:, 0], stamp)), len(ref) - 1)
    xyz = [float(np.interp(stamp, ref[:, 0], ref[:, i])) for i in (1, 2, 3)]
    return (*xyz, ir.yaw_of(*ref[k, 4:8]))


def ros_args(params):
    return " ".join(
        f"-p {key}:={str(value).lower() if isinstance(value, bool) else value}"
        for key, value in params.items()
    )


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
    settings, play_qos = list(args.set), ""
    if args.cloud_reliable:
        settings.append(f"qos_overrides.{RELAYED}.subscription.reliability=reliable")
        qos = {
            ir.CLOUD: {"reliability": "reliable", "history": "keep_last", "depth": 10}
        }
        (out / "play_qos.yaml").write_text(yaml.safe_dump(qos))
        play_qos = f" --qos-profile-overrides-path {out}/play_qos.yaml"
    params = ir.window_params(
        ir.REPO / "param" / args.preset, args.map, ref, t_start, settings
    )
    (out / "params.yaml").write_text(yaml.safe_dump(params))
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), RCUTILS_COLORIZED_OUTPUT="0")
    lib = f"{args.ws}/install/lidar_localization_ros2/lib/lidar_localization_ros2"
    kidnap = [float(v) for v in args.kidnap.split(":")] if args.kidnap else None
    kidnap_pose = None
    if kidnap:
        at, dx, dy, dyaw = kidnap
        x, y, z, yaw = ref_pose(ref, t_start + at)
        kidnap_pose = f"{at},{x + dx},{y + dy},{z},{yaw + np.radians(dyaw)}"

    node = start(
        args.ws,
        f"{lib}/lidar_localization_node --ros-args --params-file {out}/params.yaml "
        f"-r cloud:={RELAYED} -r twist:={RELAYED_TWIST if args.obey_gate else ir.TWIST}",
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
        if args.recovery:
            g2 = dict(
                G2_PARAMS,
                occupancy_yaml=args.recovery,
                cloud_topic=RELAYED,
                map_path=args.map,
                use_sim_time=True,
            )
            for item in args.g2_set:
                key, _, value = item.partition("=")
                g2[key] = value
            procs.append(
                start(
                    args.ws,
                    f"{ir.PYTHON} {lib}/global_localization_node.py --ros-args "
                    + ros_args(g2),
                    env,
                    out / "g2.log",
                )
            )
            supervisor = dict(
                SUPERVISOR_PARAMS,
                event_log_csv=str(out / "supervisor_events.csv"),
                use_sim_time=True,
            )
            for item in args.supervisor_set:
                key, _, value = item.partition("=")
                supervisor[key] = value
            procs.append(
                start(
                    args.ws,
                    f"{ir.PYTHON} {lib}/reinitialization_supervisor_node.py --ros-args "
                    + ros_args(supervisor),
                    env,
                    out / "supervisor.log",
                )
            )
            # G2 loads the grid and the map before it answers.
            deadline = time.time() + 600
            while (
                "/global_localization_node/query"
                not in subprocess.run(
                    ["bash", "-c", ir.shell(args.ws, f"{ir.ROS2} service list")],
                    env=env,
                    capture_output=True,
                    text=True,
                ).stdout
            ):
                if time.time() > deadline:
                    raise RuntimeError("G2 did not come up; see g2.log")
                time.sleep(3.0)
        procs.append(
            start(
                args.ws,
                f"{ir.PYTHON} {lib}/localization_safety_gate.py --ros-args "
                f"-p cmd_vel_in:={CMD_IN} -p cmd_vel_out:={CMD_OUT}"
                + "".join(f" -p {item}" for item in args.gate_set),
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
                f"--out {out} "
                + " ".join(f"--dropout {a}:{b}" for a, b in dropouts)
                + (f" --kidnap-pose {kidnap_pose}" if kidnap_pose else "")
                + (" --cloud-reliable" if args.cloud_reliable else "")
                + (
                    f" --obey-gate --brake {args.brake} --speed-up {args.speed_up}"
                    if args.obey_gate
                    else ""
                ),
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
                    f"--playback-duration {args.duration} --topics /clock {ir.CLOUD} {ir.TWIST}"
                    + play_qos,
                ),
            ],
            env=env,
            check=True,
            capture_output=True,
        )
        time.sleep(3.0)
    finally:
        stop(*reversed(procs))

    if args.obey_gate:
        scans = [
            (t_start + e["rel"], t_start + e["recorded_rel"])
            for e in map(json.loads, (out / "probe.jsonl").read_text().splitlines())
            if e["kind"] == "scan"
        ]
        ref = driven_reference(ref, scans)
    report = analyze(out, dropouts, ref, t_start, args.duration)
    if kidnap:
        report["kidnap"] = analyze_kidnap(out, kidnap, ref, t_start, args.duration)
    report["window"] = ir.evaluate(
        out / "est.tum", ref, t_start, t_start + args.duration
    )
    report.update(
        {
            "start": args.start,
            "duration": args.duration,
            "preset": args.preset,
            "recovery": bool(args.recovery),
        }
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


def analyze_kidnap(out, kidnap, ref, t_start, duration, near_m=2.0, hold_sec=10.0):
    events = [
        json.loads(line) for line in (out / "probe.jsonl").read_text().splitlines()
    ]
    marks = [e for e in events if e["kind"] == "kidnap"]
    if not marks:
        return {"error": "the kidnap was not published"}
    mark = marks[0]
    after = [e for e in events if e["wall"] > mark["wall"]]
    request = next((e for e in after if e["kind"] == "request" and e["value"]), None)
    resets = []
    for e in after:
        # The probe hears its own kidnap pose too.
        if e["kind"] != "initialpose" or e["rel"] == mark["rel"]:
            continue
        x, y, _, yaw = ref_pose(ref, t_start + e["rel"])
        dyaw = (e["yaw"] - yaw + np.pi) % (2 * np.pi) - np.pi
        resets.append(
            {
                "after_kidnap_sec": round(e["wall"] - mark["wall"], 1),
                "scan_rel": e["rel"],
                "horizontal_error_m": round(float(np.hypot(e["x"] - x, e["y"] - y)), 2),
                "yaw_error_deg": round(float(np.degrees(abs(dyaw))), 1),
            }
        )
    est = np.loadtxt(out / "est.tum", ndmin=2)
    est = est[est[:, 0] >= t_start + mark["rel"]]
    dh = np.hypot(
        est[:, 1] - np.interp(est[:, 0], ref[:, 0], ref[:, 1]),
        est[:, 2] - np.interp(est[:, 0], ref[:, 0], ref[:, 2]),
    )
    # The first pose from which the poses stay within NEAR_M for HOLD_SEC (or to the
    # end of the window, if that is shorter), with no gap over a second between them:
    # a reset is published as a pose at its own stamp, and the next pose may come
    # much later.
    recovered = None
    window_end = t_start + duration
    for i in range(len(est)):
        until = min(est[i, 0] + hold_sec, window_end)
        stamps = est[i:, 0][est[i:, 0] <= until]
        span = dh[i:][est[i:, 0] <= until]
        edges = np.concatenate((stamps, [until]))
        if np.all(span <= near_m) and np.max(np.diff(edges), initial=0.0) <= 1.0:
            recovered = i
            break
    kidnap_stamp = t_start + mark["rel"]
    # The gate from the kidnap to the recovery (or the end): when it first stopped
    # the commands, and how long it let them through while the pose was wrong.
    end_wall = after[-1]["wall"]
    if recovered is not None:
        rel = est[recovered, 0] - t_start
        end_wall = next(
            (e["wall"] for e in after if e["kind"] == "scan" and e["rel"] >= rel),
            end_wall,
        )
    cmds = [e for e in after if e["kind"] == "cmd" and e["wall"] <= end_wall]
    stop = next((e for e in cmds if e["vx"] == 0.0), None)
    passed = sum(
        later["wall"] - e["wall"]
        for e, later in zip(cmds, cmds[1:])
        if stop and e["wall"] > stop["wall"] and e["vx"] > 0.1
    )
    # When the gate first let commands through again, recovered or not.
    resumed = next(
        (
            e
            for e in after
            if stop
            and e["kind"] == "cmd"
            and e["wall"] > stop["wall"]
            and e["vx"] > 0.1
        ),
        None,
    )
    standing = next((e for e in after if e["kind"] == "standing"), None)
    return {
        **(
            {"standing_after_kidnap_sec": round(standing["wall"] - mark["wall"], 1)}
            if standing
            else {}
        ),
        "gate_zero_after_kidnap_sec": (
            round(stop["wall"] - mark["wall"], 1) if stop else None
        ),
        "gate_passed_after_stopping_sec": round(passed, 1),
        "gate_resumed_after_kidnap_sec": (
            round(resumed["wall"] - mark["wall"], 1) if resumed else None
        ),
        "at": kidnap[0],
        "offset_m": round(float(np.hypot(kidnap[1], kidnap[2])), 1),
        "offset_yaw_deg": kidnap[3],
        "request_after_kidnap_sec": (
            round(request["wall"] - mark["wall"], 1) if request else None
        ),
        "resets": resets,
        f"within_{near_m:g}m_for_{hold_sec:g}s_after_kidnap_sec": (
            round(float(est[recovered, 0] - kidnap_stamp), 1)
            if recovered is not None
            else None
        ),
        "after_recovery": (
            ir.evaluate(out / "est.tum", ref, est[recovered, 0], t_start + duration)
            if recovered is not None
            else None
        ),
    }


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
    parser.add_argument(
        "--kidnap", help="AT:DX:DY:DYAW, a wrong /initialpose AT seconds in"
    )
    parser.add_argument("--kidnap-pose", help=argparse.SUPPRESS)
    parser.add_argument(
        "--obey-gate",
        action="store_true",
        help="after the kidnap the vehicle stops while the gate holds the commands",
    )
    parser.add_argument(
        "--cloud-reliable",
        action="store_true",
        help="reliable QoS for the clouds, from the bag to the localizer",
    )
    parser.add_argument("--brake", type=float, default=3.0, help="m/s^2")
    parser.add_argument("--speed-up", type=float, default=1.5, help="m/s^2")
    parser.add_argument(
        "--recovery", metavar="GRID_YAML", help="also run G2 and the supervisor"
    )
    parser.add_argument("--preset", default="istanbul_gtsam_smoother.yaml")
    parser.add_argument("--domain", type=int, default=74)
    parser.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    parser.add_argument(
        "--g2-set",
        action="append",
        default=[],
        metavar="KEY=VALUE",
        help="a global_localization_node parameter (with --recovery)",
    )
    parser.add_argument(
        "--supervisor-set",
        action="append",
        default=[],
        metavar="KEY=VALUE",
        help="a reinitialization_supervisor_node parameter (with --recovery)",
    )
    parser.add_argument(
        "--gate-set",
        action="append",
        default=[],
        metavar="KEY:=VALUE",
        help="a localization_safety_gate parameter, e.g. hold_until_reset_verified:=true",
    )
    args = parser.parse_args()
    if args.probe is not None:
        kidnap_pose = (
            [float(v) for v in args.kidnap_pose.split(",")]
            if args.kidnap_pose
            else None
        )
        probe(
            args.probe,
            parse_dropouts(args.dropout),
            Path(args.out),
            kidnap_pose,
            (args.brake, args.speed_up) if args.obey_gate else None,
            args.cloud_reliable,
        )
    else:
        for name in ("ws", "fixture", "bag", "map"):
            if not getattr(args, name):
                parser.error(f"--{name} is required")
        run(args)
