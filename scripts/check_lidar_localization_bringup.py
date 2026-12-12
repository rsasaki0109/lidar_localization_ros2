#!/usr/bin/env python3

from __future__ import annotations

import argparse
import sys
import time
from collections.abc import Sequence
from pathlib import Path

from argparse_compat import BooleanOptionalAction
from lidar_localization_mid360.bringup_model import (
    BringupCheckConfig,
    evaluate_snapshot,
    exit_code,
    report_lines,
)

PROFILE_DEFAULTS: dict[str, dict[str, object]] = {
    "standalone": {
        "cloud_topic": "/velodyne_points",
        "imu_topic": "/imu",
        "pose_topic": "/pcl_pose",
        "lidar_frame": "velodyne",
        "imu_frame": "imu_link",
        "require_cloud_time_field": False,
        "require_imu_base_tf": False,
        "require_odom_base_tf": False,
        "require_map_odom_tf": False,
    },
    "nav2": {
        "cloud_topic": "/velodyne_points",
        "imu_topic": "/imu/data",
        "pose_topic": "/localization/pose_with_covariance",
        "lidar_frame": "velodyne",
        "imu_frame": "imu_link",
        "require_cloud_time_field": False,
        "require_imu_base_tf": False,
        "require_odom_base_tf": True,
        "require_map_odom_tf": True,
    },
    "mid360": {
        "cloud_topic": "/livox/points",
        "imu_topic": "/livox/imu",
        "pose_topic": "/localization/pose_with_covariance",
        "lidar_frame": "livox_frame",
        "imu_frame": "livox_imu_frame",
        "require_cloud_time_field": False,
        "require_imu_base_tf": False,
        "require_odom_base_tf": True,
        "require_map_odom_tf": False,
    },
}


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Check lidar_localization_ros2 bringup topics, TF, pose, and diagnostics."
    )
    parser.add_argument(
        "--profile",
        choices=sorted(PROFILE_DEFAULTS.keys()),
        default="standalone",
        help="Preset defaults for common bringup modes.",
    )
    parser.add_argument("--duration-sec", type=float, default=5.0)
    parser.add_argument("--cloud-topic")
    parser.add_argument("--imu-topic")
    parser.add_argument("--pose-topic")
    parser.add_argument("--alignment-status-topic", default="/alignment_status")
    parser.add_argument("--global-frame", default="map")
    parser.add_argument("--odom-frame", default="odom")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--lidar-frame")
    parser.add_argument("--imu-frame")
    parser.add_argument("--require-imu", action="store_true")
    parser.add_argument(
        "--require-cloud-time-field",
        action=BooleanOptionalAction,
        default=None,
        help=(
            "Require a per-point timing field on PointCloud2 for continuous-time "
            "deskew readiness checks."
        ),
    )
    parser.add_argument(
        "--require-imu-base-tf",
        action=BooleanOptionalAction,
        default=None,
        help="Require base_frame <- imu_frame TF. Enable when IMU preintegration transforms samples into base_frame.",
    )
    parser.add_argument(
        "--require-odom-base-tf",
        action=BooleanOptionalAction,
        default=None,
        help="Require odom <- base_link TF. Disable for standalone map -> base_link mode.",
    )
    parser.add_argument(
        "--require-map-odom-tf",
        action=BooleanOptionalAction,
        default=None,
        help="Require map <- odom TF. Enable for Nav2 map->odom integration.",
    )
    parser.add_argument("--require-localization-output", action="store_true")
    parser.add_argument(
        "--health-topic",
        default="/diagnostics",
        help="The localizer's runtime watchdog (DiagnosticArray); empty: skip.",
    )
    parser.add_argument(
        "--require-health",
        action="store_true",
        help="Fail when no runtime health arrives on --health-topic.",
    )
    parser.add_argument(
        "--wait-for-localization-sec",
        type=float,
        default=0.0,
        help=(
            "Wait up to this long for the quickstart startup to report an active pose "
            "before checking, so a running global search is not reported as missing "
            "pose or TF (0: check right away)."
        ),
    )
    parser.add_argument(
        "--startup-status-topic", default="/startup_initialization/status"
    )
    return parser


def _arg_or_profile(args: argparse.Namespace, key: str):
    value = getattr(args, key)
    if value is not None:
        return value
    return PROFILE_DEFAULTS[args.profile][key]


def config_from_args(args: argparse.Namespace) -> BringupCheckConfig:
    return BringupCheckConfig(
        cloud_topic=str(_arg_or_profile(args, "cloud_topic")),
        imu_topic=str(_arg_or_profile(args, "imu_topic")),
        pose_topic=str(_arg_or_profile(args, "pose_topic")),
        alignment_status_topic=args.alignment_status_topic,
        global_frame=args.global_frame,
        odom_frame=args.odom_frame,
        base_frame=args.base_frame,
        lidar_frame=str(_arg_or_profile(args, "lidar_frame")),
        imu_frame=str(_arg_or_profile(args, "imu_frame")),
        require_imu=args.require_imu,
        require_cloud_time_field=bool(
            _arg_or_profile(args, "require_cloud_time_field")
        ),
        require_imu_base_tf=bool(_arg_or_profile(args, "require_imu_base_tf")),
        require_odom_base_tf=bool(_arg_or_profile(args, "require_odom_base_tf")),
        require_map_odom_tf=bool(_arg_or_profile(args, "require_map_odom_tf")),
        require_localization_output=args.require_localization_output,
        health_topic=args.health_topic,
        require_health=args.require_health,
    )


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    """Parse CLI arguments, ignoring the --ros-args block a launch Node appends."""
    argv = list(sys.argv[1:] if argv is None else argv)
    if "--ros-args" in argv:
        from rclpy.utilities import remove_ros_args

        argv = remove_ros_args(["check_lidar_localization_bringup", *argv])[1:]
    return build_arg_parser().parse_args(argv)


def wait_for_active_startup(node, topic: str, timeout_sec: float) -> str | None:
    """Spin until the startup status is active; the message to print otherwise."""
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import quickstart_model

    latest: dict = {}
    qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    subscription = node.create_subscription(
        String,
        topic,
        lambda msg: latest.update(
            status=quickstart_model.parse_startup_status(msg.data)
        ),
        qos,
    )
    started = time.monotonic()
    try:
        while rclpy.ok() and time.monotonic() - started < timeout_sec:
            rclpy.spin_once(node, timeout_sec=0.2)
            if quickstart_model.startup_is_active(latest.get("status", {})):
                return None
        return quickstart_model.bringup_wait_message(
            latest.get("status", {}), time.monotonic() - started
        )
    finally:
        node.destroy_subscription(subscription)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)

    import rclpy
    from lidar_localization_mid360.ros_doctor import Mid360BringupDoctor

    config = config_from_args(args)
    rclpy.init()
    node = Mid360BringupDoctor(
        config,
        node_name="lidar_localization_bringup_doctor",
    )
    try:
        if args.wait_for_localization_sec > 0:
            message = wait_for_active_startup(
                node, args.startup_status_topic, args.wait_for_localization_sec
            )
            if message:
                print(message)
        deadline = time.monotonic() + max(args.duration_sec, 0.1)
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

        snapshot = node.snapshot()
        results = evaluate_snapshot(config, snapshot)
        for line in report_lines(config, snapshot, results):
            print(line)
        return exit_code(results)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
