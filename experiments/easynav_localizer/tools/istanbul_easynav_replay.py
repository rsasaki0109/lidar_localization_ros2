#!/usr/bin/env python3
"""Replay one window of the Autoware Istanbul localization bag through EasyNav with the
LidarLocalizer plugin, and score it as tools/benchmark/istanbul_replay.py scores the node.

The plugin gets the node preset's registration parameters (NDT_OMP, resolution, crop,
score threshold, ...), the window start's GNSS pose as its initial pose, and the bag's
clouds through EasyNav's sensors node. The bag has no odometry: by default the plugin runs with
use_odom: false. With --odom-from-twist, twist_to_odom.py dead-reckons the bag's twist
into odom -> base_link, as a robot's wheel odometry would give it, and the plugin seeds
each scan from it (use_odom: true). The node's GTSAM smoother has no counterpart in the
plugin.

usage: istanbul_easynav_replay.py --ws WS --fixture DIR --bag BAG --map PCD --start SEC
                                  --duration SEC --out DIR [--preset FILE] [--set KEY=VALUE]

WS is a colcon workspace with easynav_lidar_localization installed (EasyNav from apt or
the same workspace). The run directory gets system.yaml, node.log, est.tum,
alignment.jsonl and score.json, in istanbul_replay.py's format.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools" / "benchmark"))
import istanbul_replay as base  # noqa: E402

PLUGIN = "lidarloc"
POSE_TOPIC = f"/localizer_node/{PLUGIN}/pose"
# The node preset's parameters the plugin reads under the same name.
SHARED_KEYS = (
    "registration_method",
    "score_threshold",
    "reject_above_score_threshold",
    "ndt_resolution",
    "ndt_step_size",
    "ndt_num_threads",
    "ndt_max_iterations",
    "gicp_max_correspondence_distance",
    "transform_epsilon",
    "voxel_leaf_size",
    "scan_max_range",
    "scan_min_range",
    "scan_period",
    "enable_local_map_crop",
    "local_map_radius",
    "local_map_update_distance",
    "local_map_async_rebuild",
    "predict_pose_from_previous_delta",
    "min_inlier_ratio",
    "enable_seed_correction_guard",
    "seed_correction_guard_translation_m",
    "seed_correction_guard_yaw_deg",
    "enable_recovery_retry_from_last_pose",
    "map_path",
    "set_initial_pose",
    "initial_pose_x",
    "initial_pose_y",
    "initial_pose_z",
    "initial_pose_qx",
    "initial_pose_qy",
    "initial_pose_qz",
    "initial_pose_qw",
)


def system_params(node_params, freq, use_odom, system_overrides=()):
    p = node_params["/**"]["ros__parameters"]
    plugin = {k: p[k] for k in SHARED_KEYS if k in p}
    plugin.update(
        {
            "plugin": "easynav_lidar_localization/LidarLocalizer",
            "rt_freq": 50.0,
            "freq": float(freq),
            "sensor": "lidar",
            "base_frame": p.get("base_frame_id", "base_link"),
            "use_odom": bool(use_odom),
            "publish_tf": bool(use_odom),
        }
    )
    system = {}
    for item in system_overrides:
        key, value = item.split("=", 1)
        system[key] = yaml.safe_load(value)
    return {
        "/**": {"ros__parameters": {"use_sim_time": True}},
        "system_node": {"ros__parameters": system},
        "sensors_node": {
            "ros__parameters": {
                "forget_time": 1.0,
                "sensors": ["lidar"],
                "lidar": {"topic": base.CLOUD, "type": "sensor_msgs/msg/PointCloud2"},
            }
        },
        "localizer_node": {
            "ros__parameters": {"localizer_types": [PLUGIN], PLUGIN: plugin}
        },
    }


def replay(args, out, env, node_log, recorder_log):
    system_bin = "/opt/ros/" + os.environ.get("ROS_DISTRO", "jazzy")
    system_bin += "/lib/easynav_system/system_main"
    system = subprocess.Popen(
        [
            "bash",
            "-c",
            base.shell(
                args.ws, f"exec {system_bin} --ros-args --params-file {out}/system.yaml"
            ),
        ],
        stdout=node_log,
        stderr=subprocess.STDOUT,
        env=env,
        start_new_session=True,
    )
    try:
        # The system node configures and activates the localizer itself; the map load
        # is part of it.
        deadline = time.time() + 600.0
        while "Activating [localizer_node]" not in (out / "node.log").read_text():
            if time.time() > deadline or system.poll() is not None:
                raise RuntimeError("EasyNav did not come up; see node.log")
            time.sleep(1.0)
        time.sleep(2.0)
    except BaseException:
        os.killpg(system.pid, signal.SIGINT)
        raise
    helpers = []
    if args.odom_from_twist:
        helpers.append(
            subprocess.Popen(
                [
                    "bash",
                    "-c",
                    base.shell(
                        args.ws,
                        f"exec {base.PYTHON} {Path(__file__).parent / 'twist_to_odom.py'} "
                        f"{base.TWIST} odom base_link",
                    ),
                ],
                stdout=recorder_log,
                stderr=subprocess.STDOUT,
                env=env,
                start_new_session=True,
            )
        )
    recorder = subprocess.Popen(
        [
            "bash",
            "-c",
            base.shell(
                args.ws,
                f"exec {base.PYTHON} {REPO}/tools/benchmark/record_pose.py {out} "
                f"{POSE_TOPIC}",
            ),
        ],
        stdout=recorder_log,
        stderr=subprocess.STDOUT,
        env=env,
        start_new_session=True,
    )
    time.sleep(2.0)
    # The bag's clouds were recorded best effort; EasyNav's sensors node subscribes
    # reliable and gets nothing from a best-effort publisher.
    qos = out / "qos_overrides.yaml"
    qos.write_text(
        yaml.safe_dump(
            {
                base.CLOUD: {
                    "reliability": "reliable",
                    "history": "keep_last",
                    "depth": 10,
                }
            }
        )
    )
    topics = f"/clock {base.CLOUD}" + (f" {base.TWIST}" if args.odom_from_twist else "")
    began = time.time()
    subprocess.run(
        [
            "bash",
            "-c",
            base.shell(
                args.ws,
                f"{base.ROS2} bag play {args.bag} --delay 2.0 --start-offset {args.start} "
                f"--playback-duration {args.duration} --topics {topics} "
                f"--qos-profile-overrides-path {qos}",
            ),
        ],
        env=env,
        check=True,
        capture_output=True,
    )
    play_sec = time.time() - began
    time.sleep(3.0)
    for proc in (recorder, *helpers, system):
        os.killpg(proc.pid, signal.SIGINT)
    for proc in (recorder, *helpers, system):
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
    return play_sec


def run_window(args):
    out, fixture = Path(args.out), Path(args.fixture)
    out.mkdir(parents=True, exist_ok=True)
    ref = base.load_reference(fixture)
    t_start = base.window_start_stamp(fixture, args.start)
    node_params = base.window_params(
        REPO / "param" / args.preset, args.map, ref, t_start, args.set
    )
    params = system_params(
        node_params, args.freq, args.odom_from_twist, args.system_set
    )
    if args.global_init:
        # No initial pose: the plugin searches the whole map on the first scans.
        plugin = params["localizer_node"]["ros__parameters"][PLUGIN]
        plugin["set_initial_pose"] = False
        plugin["global_localization.enable"] = True
    for item in args.plugin_set:
        key, value = item.split("=", 1)
        params["localizer_node"]["ros__parameters"][PLUGIN][key] = yaml.safe_load(value)
    (out / "system.yaml").write_text(yaml.safe_dump(params))

    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), RCUTILS_COLORIZED_OUTPUT="0")
    with open(out / "node.log", "w") as node_log, open(
        out / "recorder.log", "w"
    ) as recorder_log:
        play_sec = replay(args, out, env, node_log, recorder_log)

    score = base.evaluate(out / "est.tum", ref, t_start, t_start + args.duration)
    score["alignment"] = base.evaluate_alignment(
        out / "alignment.jsonl",
        fixture / "time_map.txt",
        t_start,
        t_start + args.duration,
        node_params["/**"]["ros__parameters"].get("ndt_max_iterations", 35),
    )
    score.update(
        {
            "ws": str(args.ws),
            "localizer": "easynav_lidar_localization/LidarLocalizer",
            "preset": args.preset,
            "odom_from_twist": args.odom_from_twist,
            "global_init": args.global_init,
            "freq": args.freq,
            "overrides": args.set,
            "system_overrides": args.system_set,
            "plugin_overrides": args.plugin_set,
            "start": args.start,
            "duration": args.duration,
            "wall_play_sec": round(play_sec, 1),
        }
    )
    (out / "score.json").write_text(json.dumps(score, indent=1))
    print(json.dumps(score))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ws", required=True, help="colcon workspace with install/")
    parser.add_argument(
        "--fixture", required=True, help="istanbul_prepare.py output directory"
    )
    parser.add_argument("--bag", required=True)
    parser.add_argument("--map", required=True)
    parser.add_argument(
        "--start", type=float, required=True, help="seconds from bag start"
    )
    parser.add_argument("--duration", type=float, required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--preset", default="istanbul_gtsam_smoother.yaml")
    parser.add_argument(
        "--freq", type=float, default=20.0, help="the plugin's update() rate (Hz)"
    )
    parser.add_argument(
        "--odom-from-twist",
        action="store_true",
        help="dead-reckon the bag's twist into odom -> base_link; the plugin uses it",
    )
    parser.add_argument(
        "--global-init",
        action="store_true",
        help="no initial pose: the plugin's global localization finds it",
    )
    parser.add_argument("--domain", type=int, default=74)
    parser.add_argument(
        "--set",
        action="append",
        default=[],
        metavar="KEY=VALUE",
        help="override a preset parameter (YAML value); repeatable",
    )
    parser.add_argument(
        "--system-set",
        action="append",
        default=[],
        metavar="KEY=VALUE",
        help="set an EasyNav system_node parameter (YAML value); repeatable",
    )
    parser.add_argument(
        "--plugin-set",
        action="append",
        default=[],
        metavar="KEY=VALUE",
        help="set a plugin parameter (YAML value), after the preset's; repeatable",
    )
    run_window(parser.parse_args())
