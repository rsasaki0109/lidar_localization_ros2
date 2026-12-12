from __future__ import annotations

import argparse
import sys
import time
from collections.abc import Sequence

from argparse_compat import BooleanOptionalAction

from lidar_localization_mid360.bringup_model import (
    BringupCheckConfig,
    evaluate_snapshot,
    exit_code,
    report_lines,
)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Check MID-360 legged-robot localization bringup topics and TF."
    )
    parser.add_argument("--duration-sec", type=float, default=5.0)
    parser.add_argument("--cloud-topic", default="/livox/points")
    parser.add_argument("--imu-topic", default="/livox/imu")
    parser.add_argument("--pose-topic", default="/localization/pose_with_covariance")
    parser.add_argument("--alignment-status-topic", default="/alignment_status")
    parser.add_argument("--global-frame", default="map")
    parser.add_argument("--odom-frame", default="odom")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--lidar-frame", default="livox_frame")
    parser.add_argument("--imu-frame", default="livox_imu_frame")
    parser.add_argument("--require-imu", action="store_true")
    parser.add_argument(
        "--require-cloud-time-field",
        action=BooleanOptionalAction,
        default=False,
        help=(
            "Require a per-point timing field on PointCloud2 for continuous-time "
            "deskew readiness checks."
        ),
    )
    parser.add_argument(
        "--require-imu-base-tf",
        action=BooleanOptionalAction,
        default=False,
        help="Require base_frame <- imu_frame TF when IMU preintegration uses base-frame rotation.",
    )
    parser.add_argument("--require-map-odom-tf", action="store_true")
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
    return parser


def config_from_args(args: argparse.Namespace) -> BringupCheckConfig:
    return BringupCheckConfig(
        cloud_topic=args.cloud_topic,
        imu_topic=args.imu_topic,
        pose_topic=args.pose_topic,
        alignment_status_topic=args.alignment_status_topic,
        global_frame=args.global_frame,
        odom_frame=args.odom_frame,
        base_frame=args.base_frame,
        lidar_frame=args.lidar_frame,
        imu_frame=args.imu_frame,
        require_imu=args.require_imu,
        require_cloud_time_field=args.require_cloud_time_field,
        require_imu_base_tf=args.require_imu_base_tf,
        require_map_odom_tf=args.require_map_odom_tf,
        require_localization_output=args.require_localization_output,
        health_topic=args.health_topic,
        require_health=args.require_health,
    )


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)

    import rclpy

    from lidar_localization_mid360.ros_doctor import Mid360BringupDoctor

    config = config_from_args(args)
    rclpy.init()
    node = Mid360BringupDoctor(config)
    try:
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
