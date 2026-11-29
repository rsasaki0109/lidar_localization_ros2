#!/usr/bin/env python3
"""Render a localization run among injected people as a README GIF.

The GIF follows a ``tools/benchmark/run_benchmark.py --inject`` run of the
dynamic-obstacle stress test (``tools/benchmark/suites/dynamic_obstacles.yaml``):
the map, the scan the localizer received drawn at the published pose,
with the injected people in a strong colour, the estimated path against the
dashed ground truth, and the time, the error and the crowd's share of the points.

The scans with people are not recorded during the run. ``dynamic_obstacles.py``
places and renders its obstacles from the seed, the scenario and the scan stamp
alone, so this script replays the bag through the same injector, with the same
arguments and the first stamp the run's injector saw (row 1 of its
``obstacles.csv``), and gets the clouds the localizer was given. It checks that
the obstacle point counts match the run's ``obstacles.csv``.

Display choices: ``--view chase`` (the default) is a perspective camera behind and
above the published pose, turned with the smoothed direction of travel, drawn by a
software renderer (points sorted by depth, sized and fogged by it, the map in one
cool grey lighter with height, cropped to ``--map-radius``, the scan in orange with a
dark edge); ``--view top`` is a fixed 3/4 view fitted to the published path in the
window. Map points more than ``--map-z-max`` over the
ground are left out and the map is thinned to ``--map-leaf``; scans are subsampled
for drawing (every person point is kept); poses between two published ones are
interpolated linearly. With ``--person-shape human`` in the inject arguments, the
renderer also draws the injector's body model of every person it rendered into the
scan (``dynamic_obstacles.human_parts``, at the ground-truth placement) as faint
filled outlines under the points, labelled "people (model)": not sensor data.

usage: render_crowd_localization.py --map MAP --bag BAG --topic TOPIC
           --run RUN_DIR --gt GT.tum --inject "ARGS" --start S --end S --out OUT.gif
Needs numpy, Pillow, a sourced ROS 2 (rosbag2_py, sensor_msgs) and ffmpeg.
"""

from __future__ import annotations

import argparse
import math
import shlex
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "benchmark"))
import dynamic_obstacles as dyn  # noqa: E402
import render_global_localization as rgl  # noqa: E402

W, H = rgl.W, rgl.H
SS = rgl.SS
TOP, BOTTOM = rgl.TOP, rgl.BOTTOM
BG = rgl.BG
SCAN = np.array([255, 163, 26], dtype=np.float32)
HALO = np.array([30, 16, 0], dtype=np.float32)
MAP_LOW = np.array([44, 54, 70], dtype=np.float32)
MAP_HIGH = np.array([165, 186, 214], dtype=np.float32)
CROWD = np.array([240, 60, 215], dtype=np.float32)
EST = rgl.EST
GT_COLOR = rgl.GT_COLOR
TEXT, DIM, TITLE = rgl.TEXT, rgl.DIM, rgl.TITLE


def voxel_thin(points: np.ndarray, leaf: float) -> np.ndarray:
    keys = np.floor(points / leaf).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(first)]


def read_scans(bag: Path, topic: str, t_from: float, t_to: float):
    """(stamp, xyz) of every cloud on TOPIC with t_from <= stamp <= t_to."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id=""),
        rosbag2_py.ConverterOptions("", ""),
    )
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    out = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data, PointCloud2)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp < t_from:
            continue
        if stamp > t_to:
            break
        _, xyz, _ = dyn.cloud_arrays(msg)
        out.append((stamp, xyz))
    return out


def make_injector(inject: str, gt: Path, first_stamp: float):
    """The run's injector, set to the state its first scan left it in."""
    args = dyn.parse_args(
        ["--input", "in", "--output", "out", "--gt", str(gt), *shlex.split(inject)]
    )
    traj = dyn.Trajectory.load(args.gt)
    occupancy = dyn.MapOccupancy(dyn.read_map_points(args.map)) if args.map else None
    injector = dyn.Injector(args, traj, occupancy)
    if injector.sensor_height is None:
        # As Injector.process does on the first scan, from the map under its pose.
        _, position = traj.pose(first_stamp)
        ground = occupancy.ground_z(position[0], position[1]) if occupancy else None
        if ground is None:
            raise SystemExit("--sensor-height auto needs --map in the inject args")
        injector.sensor_height = float(position[2] - ground)
    injector.first_stamp = first_stamp
    return injector


class FixedCamera:
    """Orthographic 3/4 view fitted to a set of points (the path in the window)."""

    def __init__(
        self, fit: np.ndarray, margin_m: float, azimuth_deg: float, elevation_deg: float
    ):
        self.az = math.radians(azimuth_deg)
        self.el = math.radians(elevation_deg)
        self.scale, self.offset = 1.0, np.zeros(2)
        lo, hi = fit.min(axis=0) - margin_m, fit.max(axis=0) + margin_m
        corners = np.array(
            [
                [x, y, z]
                for x in (lo[0], hi[0])
                for y in (lo[1], hi[1])
                for z in (lo[2], hi[2])
            ]
        )
        uv, _ = self.project(corners)
        ulo, uhi = uv.min(axis=0), uv.max(axis=0)
        avail = np.array([W - 24, H - TOP - BOTTOM - 16], dtype=float)
        self.scale = float(np.min(avail / (uhi - ulo)))
        center = (ulo + uhi) / 2 * self.scale
        self.offset = np.array([W / 2, TOP + 8 + avail[1] / 2]) - center
        self.lo, self.hi = lo, hi

    def project(self, xyz: np.ndarray):
        c, s = math.cos(self.az), math.sin(self.az)
        xr = c * xyz[:, 0] + s * xyz[:, 1]
        yr = -s * xyz[:, 0] + c * xyz[:, 1]
        up = yr * math.sin(self.el) + xyz[:, 2] * math.cos(self.el)
        depth = yr * math.cos(self.el) - xyz[:, 2] * math.sin(self.el)
        uv = np.stack([xr * self.scale, -up * self.scale], axis=1) + self.offset
        return uv, depth


def map_canvas(cam: FixedCamera, points: np.ndarray, ground_z: float) -> np.ndarray:
    canvas = np.zeros((H * SS, W * SS, 3), dtype=np.float32)
    canvas[:] = BG
    uv, depth = cam.project(points)
    inside = (
        (uv[:, 0] > -4) & (uv[:, 0] < W + 4) & (uv[:, 1] > TOP - 4) & (uv[:, 1] < H)
    )
    uv, depth, z = uv[inside], depth[inside], points[inside, 2]
    order = np.argsort(-depth)
    uv, z = uv[order], z[order]
    # Blue-grey by height over the ground: the ground darker, walls and trees lighter.
    level = np.clip((z - ground_z - 0.3) / 4.0, 0.0, 1.0)[:, None]
    color = MAP_LOW + (MAP_HIGH - MAP_LOW) * level
    rgl.splat(canvas, uv, color, 0.9, 2)
    return canvas


class ChaseCamera:
    """Perspective view from behind and above a moving point, looking ahead of it."""

    def __init__(self, back_m: float, up_m: float, ahead_m: float, fov_deg: float):
        self.back, self.up, self.ahead = back_m, up_m, ahead_m
        self.focal = (W / 2) / math.tan(math.radians(fov_deg) / 2)
        self.center = np.array([W / 2, TOP + (H - TOP - BOTTOM) / 2 - 20])
        self.eye = np.zeros(3)
        self.axes = np.eye(3)

    def follow(self, position: np.ndarray, yaw: float, ground_z: float) -> None:
        heading = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        self.eye = position - self.back * heading
        self.eye[2] = ground_z + self.up
        target = position + self.ahead * heading
        target[2] = ground_z + 0.5
        forward = target - self.eye
        forward /= np.linalg.norm(forward)
        right = np.cross(forward, [0.0, 0.0, 1.0])
        right /= np.linalg.norm(right)
        self.axes = np.stack([right, np.cross(right, forward), forward])

    def project(self, xyz: np.ndarray):
        """Screen pixels and depth along the view; points behind come out NaN."""
        local = (xyz - self.eye) @ self.axes.T
        depth = local[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            scale = np.where(depth > 0.5, self.focal / depth, np.nan)
        uv = np.stack([local[:, 0] * scale, -local[:, 1] * scale], axis=1) + self.center
        return uv, depth


# Map colour by height over the ground, low to high: one cool grey, dark to light.
HEIGHT_RAMP = np.array(
    [[46, 50, 58], [74, 80, 92], [112, 120, 134], [152, 160, 174], [186, 192, 204]],
    dtype=np.float32,
)


def chase_map_canvas(
    cam: ChaseCamera, points: np.ndarray, ground_z: float, fog_m: float
):
    canvas = np.zeros((H * SS, W * SS, 3), dtype=np.float32)
    canvas[:] = BG
    uv, depth = cam.project(points)
    ok = np.isfinite(uv).all(axis=1)
    ok &= (uv[:, 0] > -4) & (uv[:, 0] < W + 4) & (uv[:, 1] > TOP - 4) & (uv[:, 1] < H)
    uv, depth, z = uv[ok], depth[ok], points[ok, 2]
    order = np.argsort(-depth)
    uv, depth, z = uv[order], depth[order], z[order]
    t = np.clip((z - ground_z) / 7.0, 0.0, 1.0) * (len(HEIGHT_RAMP) - 1)
    i = np.minimum(t.astype(int), len(HEIGHT_RAMP) - 2)
    color = HEIGHT_RAMP[i] + (HEIGHT_RAMP[i + 1] - HEIGHT_RAMP[i]) * (t - i)[:, None]
    # Near structure brighter, far structure fading into the background.
    fog = np.clip(1.25 - (depth - 5.0) / fog_m, 0.3, 1.25)[:, None]
    color = np.minimum(
        color * fog + np.asarray(BG, dtype=np.float32) * np.maximum(1.0 - fog, 0.0),
        215.0,
    )
    # Near points larger: far first, so near ones are drawn over them.
    for lo, hi, size in ((25.0, np.inf, 2), (10.0, 25.0, 3), (-np.inf, 10.0, 3)):
        m = (depth >= lo) & (depth < hi)
        rgl.splat(canvas, uv[m], color[m], 0.9, size)
    return canvas


def front(uv: np.ndarray) -> list:
    """Runs of consecutive projected points in front of the camera."""
    runs, run = [], []
    for p in uv:
        if np.isfinite(p).all() and -200 < p[0] < W + 200 and -200 < p[1] < H + 200:
            run.append(p)
        elif run:
            runs.append(np.array(run))
            run = []
    if run:
        runs.append(np.array(run))
    return [r for r in runs if len(r) > 1]


def heading_at(traj: np.ndarray, t: float, span: float = 1.5) -> float | None:
    """Direction of travel around t, from the positions span seconds either side."""
    a, b = rgl.pose_at(traj, t - span)[:2, 3], rgl.pose_at(traj, t + span)[:2, 3]
    d = b - a
    if np.hypot(*d) < 0.3:
        return None
    return math.atan2(d[1], d[0])


MODEL = np.array([255, 150, 235], dtype=np.float32)  # the people's body model


def hull(points: np.ndarray) -> np.ndarray:
    """Convex hull of 2D points, counter-clockwise (monotone chain)."""
    pts = sorted(map(tuple, points))
    if len(pts) < 3:
        return np.array(pts)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


def body_silhouettes(cam, people, alpha: float) -> np.ndarray | None:
    """(fill, edge) masks at the canvas resolution of the people's body models: each
    part's projected box as a filled hull and its outline. Display only."""
    if not people:
        return None
    fill = Image.new("L", (W * SS, H * SS), 0)
    edge = Image.new("L", (W * SS, H * SS), 0)
    df, de = ImageDraw.Draw(fill), ImageDraw.Draw(edge)
    signs = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)])
    drawn = 0
    for o in people:
        c, s = math.cos(o.yaw), math.sin(o.yaw)
        yaw = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        base = np.array([o.x, o.y, o.ground_z])
        for centre, rot, half in dyn.human_parts(o):
            corners = base + (yaw @ centre) + (signs * half) @ (yaw @ rot).T
            uv, depth = cam.project(corners)
            # Bodies right at the camera would cover the view.
            if not np.isfinite(uv).all() or depth.min() < 2.5:
                continue
            if (uv[:, 0] < 0).all() or (uv[:, 0] > W).all() or (uv[:, 1] > H).all():
                continue
            poly = [tuple(p) for p in hull(uv * SS)]
            if len(poly) < 3:
                continue
            df.polygon(poly, fill=255)
            de.polygon(poly, outline=255, width=1)
            drawn += 1
    if not drawn:
        return None
    return (
        np.asarray(fill, dtype=np.float32)[..., None] / 255.0 * alpha,
        np.asarray(edge, dtype=np.float32)[..., None] / 255.0 * min(1.0, 2.5 * alpha),
    )


def build(args) -> list:
    t0 = rgl.bag_start(args.bag)
    est = np.loadtxt(args.run / "est.tum", ndmin=2)
    gt = np.loadtxt(args.gt, ndmin=2)
    log = np.genfromtxt(args.run / "obstacles.csv", delimiter=",", names=True)
    injector = make_injector(args.inject, args.gt, float(log["stamp"][0]))
    logged = {
        round(float(s), 3): int(n) for s, n in zip(log["stamp"], log["obstacle_points"])
    }

    t_from, t_to = t0 + args.start, t0 + args.end
    scans = read_scans(args.bag, args.topic, t_from, t_to)
    if not scans:
        raise SystemExit("no scans in the window")
    full_map = dyn.read_map_points(args.map)
    map_pts = voxel_thin(full_map, args.map_leaf)
    del full_map

    gt_win = gt[(gt[:, 0] >= t_from) & (gt[:, 0] <= t_to)]
    est_win = est[(est[:, 0] >= t_from) & (est[:, 0] <= t_to)]
    ground_z = float(np.median(gt_win[:, 3])) - injector.sensor_height
    if args.view == "top":
        cam = FixedCamera(est_win[:, 1:4], args.margin, args.azimuth, args.elevation)
        box = np.all((map_pts >= cam.lo - 40.0) & (map_pts <= cam.hi + 40.0), axis=1)
        local = map_pts[box]
        local = local[local[:, 2] < ground_z + args.map_z_max]
        base = map_canvas(cam, local, ground_z)
    else:
        cam = ChaseCamera(args.chase_back, args.chase_up, args.chase_ahead, args.fov)
        near = map_pts[map_pts[:, 2] < ground_z + args.map_z_max]
        yaw = None
    human = getattr(injector.args, "person_shape", "box") == "human"
    rng = np.random.default_rng(0)
    frames, mismatched, errors, shares = [], 0, [], []
    frame_times = np.arange(t_from, t_to, args.speed / args.fps)
    stamps = np.array([s for s, _ in scans])
    for t in frame_times:
        k = int(np.argmin(np.abs(stamps - t)))
        stamp, xyz = scans[k]
        finite = np.isfinite(xyz).all(axis=1)
        rendered, considered = injector.process(
            stamp, np.where(finite[:, None], xyz, 0.0)
        )
        # The people the injector rendered into this scan (front of its list).
        people = []
        if rendered is not None and args.body_model and human:
            people = [o for o in considered[: rendered.shown] if o.kind == "pedestrian"]
        if rendered is None:
            kept, crowd, share = xyz[finite], np.zeros((0, 3)), 0.0
        else:
            kept = xyz[rendered.keep & finite]
            crowd = rendered.obstacle_points
            share = rendered.point_fraction
            want = logged.get(round(stamp, 3))
            if want is not None and want != len(crowd):
                mismatched += 1
        rk = np.linalg.norm(kept, axis=1)
        kept = kept[(rk > 0.8) & (rk < args.scan_range)]
        if len(kept) > args.scan_points:
            kept = kept[rng.choice(len(kept), args.scan_points, replace=False)]
        pose = rgl.pose_at(est, stamp)
        truth = rgl.pose_at(gt, stamp)
        err = float(np.linalg.norm(pose[:2, 3] - truth[:2, 3]))
        errors.append(err)
        shares.append(share)
        if args.view == "top":
            canvas = base.copy()
        else:
            # The view follows the smoothed direction of travel (display only).
            target = heading_at(est, stamp, args.heading_span)
            if yaw is None:
                yaw = target if target is not None else 0.0
            elif target is not None:
                yaw += args.yaw_smoothing * math.remainder(target - yaw, 2 * math.pi)
            cam.follow(pose[:3, 3], yaw, ground_z)
            crop = np.hypot(*(near[:, :2] - pose[:2, 3]).T) < args.map_radius
            canvas = chase_map_canvas(cam, near[crop], ground_z, args.fog)
        masks = body_silhouettes(cam, people, args.body_alpha) if people else None
        if masks is not None:
            fill, edge = masks
            canvas = canvas * (1.0 - fill) + MODEL * fill
            canvas = canvas * (1.0 - edge) + MODEL * edge
        world = kept @ pose[:3, :3].T + pose[:3, 3]
        uv = cam.project(world)[0]
        uv = uv[np.isfinite(uv).all(axis=1)]
        # A dark halo one pixel around each scan point keeps it on top of the map.
        rgl.splat(canvas, uv - 1.0 / SS, HALO, 0.8, args.scan_size + 2)
        rgl.splat(canvas, uv, SCAN, 1.0, args.scan_size)
        if len(crowd):
            people = crowd @ pose[:3, :3].T + pose[:3, 3]
            uv = cam.project(people)[0]
            rgl.splat(canvas, uv[np.isfinite(uv).all(axis=1)], CROWD, 0.95, 3)
        img = rgl.to_image(canvas)
        draw = ImageDraw.Draw(img)
        e = est_win[est_win[:, 0] <= stamp]
        for run in front(cam.project(e[:, 1:4])[0]):
            draw.line([tuple(p) for p in run], fill=EST, width=3)
        g = gt_win[gt_win[:, 0] <= stamp]
        for run in front(cam.project(g[::2, 1:4])[0]):
            rgl.dashed(draw, run, GT_COLOR, dash=5, gap=4, width=1)
        u, v = cam.project(pose[None, :3, 3])[0][0]
        if math.isfinite(u) and math.isfinite(v):
            draw.ellipse(
                [u - 5, v - 5, u + 5, v + 5], outline=(0, 0, 0), fill=EST, width=1
            )
        rgl.bars(
            draw,
            args.title,
            f"t = {stamp - t0:5.1f} s",
            args.caption,
        )
        rgl.label(
            draw,
            (W - 12, TOP + 10),
            f"error {err:4.2f} m   people: {100 * share:2.0f}% of the points",
            size=13,
            anchor="ra",
        )
        legend_y = H - BOTTOM - 22
        map_legend = MAP_HIGH if args.view == "top" else HEIGHT_RAMP[3]
        legend = [
            ("people (LiDAR points)", CROWD),
            ("people (model)", MODEL) if human and args.body_model else None,
            ("scan", SCAN),
            ("estimate", np.array(EST)),
            ("truth (dashed)", np.array(GT_COLOR)),
            ("map", map_legend),
        ]
        x = 12
        for item in filter(None, legend):
            text, color = item
            rgl.label(
                draw, (x, legend_y), text, color=tuple(int(c) for c in color), size=12
            )
            x += int(draw.textlength(text, font=rgl.font(12))) + 14
        frames.append(img)
    print(
        f"{len(frames)} frames, error median {np.median(errors):.2f} m, max"
        f" {np.max(errors):.2f} m, people {100 * np.mean(shares):.0f}% of the points"
        f" (mean); {mismatched} scans with a person point count unlike the run's log",
        file=sys.stderr,
    )
    return frames


def encode(frames, out: Path, colors: int, fps: int, dither: str) -> None:
    """GIF through ffmpeg's palettegen / paletteuse (as render_global_localization)."""
    tmp = Path(tempfile.mkdtemp())
    try:
        for i, img in enumerate(frames):
            img.save(tmp / f"f{i:04d}.png")
        src = ["-framerate", str(fps), "-i", str(tmp / "f%04d.png")]
        palette = tmp / "palette.png"
        ff = ["ffmpeg", "-v", "error", "-y"]
        subprocess.run(
            [*ff, *src, "-vf", f"palettegen=max_colors={colors}", str(palette)],
            check=True,
        )
        use = "paletteuse=dither=" + (
            "bayer:bayer_scale=4" if dither == "bayer" else "none"
        )
        use += ":diff_mode=rectangle"
        subprocess.run(
            [*ff, *src, "-i", str(palette), "-lavfi", use, "-loop", "0", str(out)],
            check=True,
        )
    finally:
        shutil.rmtree(tmp)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--map", type=Path, required=True, help="PCD or float PLY")
    ap.add_argument("--bag", type=Path, required=True)
    ap.add_argument("--topic", required=True, help="the clean cloud topic in the bag")
    ap.add_argument("--run", type=Path, required=True, help="run_benchmark run dir")
    ap.add_argument("--gt", type=Path, required=True)
    ap.add_argument("--inject", required=True, help="the run's --inject arguments")
    ap.add_argument("--start", type=float, required=True, help="s from the bag start")
    ap.add_argument("--end", type=float, required=True, help="s from the bag start")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--title", default="lidar_localization_ros2 — tracking in a crowd")
    ap.add_argument("--caption", default="")
    ap.add_argument("--speed", type=float, default=2.0, help="run s per GIF s")
    ap.add_argument("--fps", type=int, default=10)
    ap.add_argument("--view", choices=("chase", "top"), default="chase")
    ap.add_argument("--chase-back", type=float, default=10.0, help="m behind")
    ap.add_argument("--chase-up", type=float, default=5.0, help="m above the ground")
    ap.add_argument("--chase-ahead", type=float, default=4.0, help="look-at, m ahead")
    ap.add_argument("--fov", type=float, default=70.0, help="horizontal, degrees")
    ap.add_argument("--map-radius", type=float, default=35.0, help="chase map crop, m")
    ap.add_argument("--fog", type=float, default=35.0, help="chase fog depth, m")
    ap.add_argument("--scan-size", type=int, default=4, help="scan point size")
    ap.add_argument("--heading-span", type=float, default=1.5, help="chase heading, s")
    ap.add_argument("--yaw-smoothing", type=float, default=0.1, help="per frame, 0-1")
    ap.add_argument(
        "--no-body-model",
        dest="body_model",
        action="store_false",
        help="do not draw the injected people's body model (with --person-shape human)",
    )
    ap.add_argument("--body-alpha", type=float, default=0.18, help="model fill")
    ap.add_argument("--margin", type=float, default=6.0, help="top view margin, m")
    ap.add_argument("--azimuth", type=float, default=-90.0)
    ap.add_argument("--elevation", type=float, default=35.0)
    ap.add_argument("--map-leaf", type=float, default=0.2)
    ap.add_argument("--map-z-max", type=float, default=8.0, help="over the ground, m")
    ap.add_argument("--scan-range", type=float, default=40.0)
    ap.add_argument("--scan-points", type=int, default=9000)
    ap.add_argument("--colors", type=int, default=128)
    ap.add_argument("--dither", choices=("bayer", "none"), default="none")
    ap.add_argument("--stills", default="", help="frame numbers to save as PNG")
    args = ap.parse_args(argv)

    frames = build(args)
    for index in filter(None, args.stills.split(",")):
        if int(index) < len(frames):
            frames[int(index)].save(args.out.with_name(f"{args.out.stem}_{index}.png"))
    encode(frames, args.out, args.colors, args.fps, args.dither)
    size = args.out.stat().st_size / 1e6
    print(
        f"{args.out}: {len(frames)} frames, {len(frames) / args.fps:.1f} s, {size:.1f} MB",
        file=sys.stderr,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
