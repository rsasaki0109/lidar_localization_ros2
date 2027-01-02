#!/usr/bin/env python3
"""On-demand global localization service node (G2).

Loads a 2D occupancy map, keeps the latest scan from the localization cloud
topic, and answers std_srvs/Trigger queries on `~/query` by running the BBS_2D
branch-and-bound search map-wide. Ranked candidates are published as a
geometry_msgs/PoseArray on `~/candidates` and summarized as JSON in the
service response. Opt-in only: nothing is published or changed unless the
service is called, and the node is never part of the default launch files.
"""

import contextlib
import json
import math
import os
import sys
import time
from pathlib import Path

# Threads of the search that wait for each other sleep instead of spinning: with other
# programs on the cores the spinning ones kept the working one waiting, and a search of
# 5 s took a minute. Read by the OpenMP runtime when the C++ modules load it.
os.environ.setdefault("OMP_WAIT_POLICY", "passive")

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Pose, PoseArray, PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parent))

import make_bbs_relocalization_attempts as bbs_engine
import quickstart_model
from global_localization_query import (
    GLOBAL_SEARCH_ENGINE_BBS2D,
    GLOBAL_SEARCH_ENGINE_BBS3D,
    GlobalLocalizationConfig,
    GlobalLocalizationEngine,
    SearchRunner,
    TrustedPose,
    base_pose_of_levelled,
    bbs3d_scorer_error,
    level_attitude,
    quaternion_matrix,
)

# GlobalLocalizationConfig fields of the bbs3d engine, declared under the same
# names and types.
BBS3D_PARAMETERS = (
    "bbs3d_min_level_res_m",
    "bbs3d_max_level",
    "bbs3d_map_leaf_m",
    "bbs3d_scan_leaf_m",
    "bbs3d_scan_min_range_m",
    "bbs3d_scan_max_range_m",
    "bbs3d_max_tilt_rad",
    "bbs3d_top_k",
    "bbs3d_min_separation_m",
    "bbs3d_min_score_ratio",
    "bbs3d_relative_score_floor",
    "bbs3d_min_scan_points",
    "bbs3d_timeout_sec",
    "bbs3d_max_queue_nodes",
    "bbs3d_num_threads",
)


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def _round_optional(value, digits: int):
    if value is None:
        return None
    return round(value, digits)


def _quaternion_from_rpy(roll: float, pitch: float, yaw: float):
    """Quaternion (x, y, z, w) of Rz(yaw) Ry(pitch) Rx(roll)."""
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _scan_age_sec(now_sec: float, scan_stamp_sec: float):
    if now_sec <= 0.0 or scan_stamp_sec <= 0.0:
        return None
    return max(0.0, now_sec - scan_stamp_sec)


class GlobalLocalizationNode(Node):
    def __init__(self) -> None:
        super().__init__("global_localization_node")

        self.declare_parameter("occupancy_yaml", "")
        self.declare_parameter("second_occupancy_yaml", "")
        self.declare_parameter("cloud_topic", "cloud")
        self.declare_parameter("global_frame_id", "map")
        # The scan is moved into base_frame_id and levelled with the roll and
        # pitch of odom_frame_id -> base_frame_id (a gravity-aligned odometry
        # frame) before the 2D search; empty frames keep the scan as received.
        self.declare_parameter("base_frame_id", "")
        self.declare_parameter("odom_frame_id", "")
        self.declare_parameter("z_min_m", 0.5)
        self.declare_parameter("z_max_m", 5.0)
        # Opt-in (0 = off): search again from the sensor plane up when the height
        # band holds fewer 2D points than this (a sensor mounted low).
        self.declare_parameter("sparse_band_min_points", 0)
        self.declare_parameter("min_range_m", 1.0)
        # Opt-in (0 = off): the 2D search uses only scan points within this range (m).
        self.declare_parameter("max_range_m", 0.0)
        self.declare_parameter("max_scan_points", 512)
        self.declare_parameter("angular_resolution_deg", 5.0)
        self.declare_parameter("pyramid_depth", 4)
        self.declare_parameter("max_candidates", 16)
        self.declare_parameter("nms_radius_m", 2.0)
        self.declare_parameter("dilate_cells", 1)
        self.declare_parameter("seed_z_m", 0.0)
        # Opt-in C++ backend (bbs_cpp). Default False -> pure Python; if the
        # compiled module is unavailable the engine falls back to Python.
        self.declare_parameter("use_cpp_backend", False)
        # Threads of the C++ BBS search; any count returns the same candidates.
        self.declare_parameter("bbs_num_threads", 1)
        # Opt-in (0 = off): also search the square of this half-width (m) around the
        # localizer's last trusted pose and add the answer as "near". A pose is
        # trusted after 10 accepted scans in a row with at least
        # near_search_min_inlier_ratio of their points on the map.
        self.declare_parameter("near_search_radius_m", 0.0)
        # Opt-in (0 = off): when neither the map-wide nor the near search names a
        # place, search once more within this half-width (m) of the trusted pose. The
        # wider search can fill its candidates with places that only look alike in 2D.
        self.declare_parameter("near_search_retry_radius_m", 0.0)
        self.declare_parameter("near_search_min_inlier_ratio", 0.5)
        self.declare_parameter("near_search_angular_resolution_deg", 3.0)
        self.declare_parameter("near_search_max_scan_points", 1024)
        # Opt-in: refine the top candidate from 27 starts around where it ended. Its
        # registration_fitness, which decides whether it is used, does not change.
        self.declare_parameter("registration_restarts", False)
        # A map-wide answer that names a place but registers worse than this is
        # searched again around that place: the coarse search can start the
        # registration where it ends a metre and some degrees off.
        self.declare_parameter("near_search_sharpen_fitness", 0.5)
        self.declare_parameter("pose_topic", "/pcl_pose")
        self.declare_parameter("alignment_status_topic", "/alignment_status")
        # No pose is trusted while this supervisor ("" = any) reports a reset that it has
        # not verified: it may be the wrong place, and the search around it would stay there.
        self.declare_parameter("reset_verification_topic", "/diagnostics")
        self.declare_parameter("supervisor_name", "reinitialization_supervisor_node")
        # Opt-in NDT registration scoring against a 3D map (g2_ndt_score).
        self.declare_parameter("enable_registration_scoring", False)
        self.declare_parameter("registration_refine_candidates", False)
        self.declare_parameter("map_path", "")
        self.declare_parameter("registration_score_gate", 6.0)
        self.declare_parameter("ndt_resolution", 1.0)
        self.declare_parameter("ndt_step_size", 0.1)
        self.declare_parameter("ndt_transform_epsilon", 0.01)
        self.declare_parameter("ndt_max_iterations", 30)
        self.declare_parameter("ndt_num_threads", 1)
        # Nice value (0-19) of the thread that runs the search; 0 runs it on the
        # service thread at the node's own priority.
        self.declare_parameter("search_nice", 0)
        self.declare_parameter("ndt_search_method", "direct7")
        self.declare_parameter("ndt_scan_voxel_leaf_size", 1.0)
        self.declare_parameter("ndt_target_voxel_leaf_size", 0.2)
        self.declare_parameter("ndt_local_map_radius", 150.0)
        self.declare_parameter("ndt_min_target_points", 100)
        # Opt-in (0 = off): score only scan points within this range (m).
        self.declare_parameter("ndt_scan_max_range", 0.0)
        # When no candidate fits clearly best, register again with the points within
        # this shorter range (m); 0 = off.
        self.declare_parameter("ndt_scan_retry_range", 0.0)
        self.declare_parameter("registration_seed_z_m", 0.0)
        self.declare_parameter("registration_sensor_height_m", -1.0)
        # Opt-in: register each candidate also from the tilt of the map's ground
        # there and keep the better fit. Without effect on a scan levelled with odom_frame_id -> base_frame_id.
        self.declare_parameter("registration_seed_slope", False)
        self.declare_parameter("candidate_source", "bbs")
        self.declare_parameter("reference_csv", "")
        self.declare_parameter("route_time_radius_sec", 20.0)
        self.declare_parameter("route_min_spacing_m", 8.0)
        self.declare_parameter("route_max_poses", 32)
        self.declare_parameter("route_yaw_offsets_deg", "-15,0,15")
        self.declare_parameter("route_lateral_offsets_m", "-2,0,2")
        self.declare_parameter("route_longitudinal_offsets_m", "-1,0,1")
        # Map-wide search engine: bbs2d (2D grid, default) or bbs3d (3D-BBS voxel
        # maps of map_path, opt-in for multi-level maps). Without bbs3d_cpp or
        # map_path the node logs an error and answers with bbs2d.
        self.declare_parameter("global_search_engine", "bbs2d")
        defaults = GlobalLocalizationConfig()
        for name in BBS3D_PARAMETERS:
            self.declare_parameter(name, getattr(defaults, name))

        candidate_source = str(
            self.get_parameter("candidate_source").get_parameter_value().string_value
        )
        occupancy_yaml = (
            self.get_parameter("occupancy_yaml").get_parameter_value().string_value
        )
        second_occupancy_yaml = str(self.get_parameter("second_occupancy_yaml").value)
        if candidate_source.strip().lower() == "bbs" and not occupancy_yaml:
            raise RuntimeError(
                "occupancy_yaml parameter is required when candidate_source=bbs "
                "(output of generate_occupancy_map_from_pcd)"
            )

        map_path = self.get_parameter("map_path").get_parameter_value().string_value
        reference_csv = (
            self.get_parameter("reference_csv").get_parameter_value().string_value
        )
        enable_registration_scoring = bool(
            self.get_parameter("enable_registration_scoring").value
        )
        config = GlobalLocalizationConfig(
            z_min_m=self.get_parameter("z_min_m").value,
            z_max_m=self.get_parameter("z_max_m").value,
            sparse_band_min_points=int(
                self.get_parameter("sparse_band_min_points").value
            ),
            min_range_m=self.get_parameter("min_range_m").value,
            max_range_m=float(self.get_parameter("max_range_m").value),
            max_scan_points=int(self.get_parameter("max_scan_points").value),
            angular_resolution_rad=math.radians(
                self.get_parameter("angular_resolution_deg").value
            ),
            pyramid_depth=int(self.get_parameter("pyramid_depth").value),
            max_candidates=int(self.get_parameter("max_candidates").value),
            nms_radius_m=self.get_parameter("nms_radius_m").value,
            dilate_cells=int(self.get_parameter("dilate_cells").value),
            seed_z_m=self.get_parameter("seed_z_m").value,
            use_cpp_backend=bool(self.get_parameter("use_cpp_backend").value),
            bbs_num_threads=int(self.get_parameter("bbs_num_threads").value),
            near_search_radius_m=float(
                self.get_parameter("near_search_radius_m").value
            ),
            near_search_retry_radius_m=float(
                self.get_parameter("near_search_retry_radius_m").value
            ),
            near_search_angular_resolution_rad=math.radians(
                self.get_parameter("near_search_angular_resolution_deg").value
            ),
            near_search_max_scan_points=int(
                self.get_parameter("near_search_max_scan_points").value
            ),
            registration_restarts=bool(
                self.get_parameter("registration_restarts").value
            ),
            enable_registration_scoring=enable_registration_scoring,
            registration_refine_candidates=bool(
                self.get_parameter("registration_refine_candidates").value
            ),
            map_path=map_path or None,
            registration_score_gate=float(
                self.get_parameter("registration_score_gate").value
            ),
            ndt_resolution=float(self.get_parameter("ndt_resolution").value),
            ndt_step_size=float(self.get_parameter("ndt_step_size").value),
            ndt_transform_epsilon=float(
                self.get_parameter("ndt_transform_epsilon").value
            ),
            ndt_max_iterations=int(self.get_parameter("ndt_max_iterations").value),
            ndt_num_threads=int(self.get_parameter("ndt_num_threads").value),
            ndt_search_method=str(self.get_parameter("ndt_search_method").value),
            ndt_scan_voxel_leaf_size=float(
                self.get_parameter("ndt_scan_voxel_leaf_size").value
            ),
            ndt_target_voxel_leaf_size=float(
                self.get_parameter("ndt_target_voxel_leaf_size").value
            ),
            ndt_local_map_radius=float(
                self.get_parameter("ndt_local_map_radius").value
            ),
            ndt_min_target_points=int(
                self.get_parameter("ndt_min_target_points").value
            ),
            ndt_scan_max_range=float(self.get_parameter("ndt_scan_max_range").value),
            ndt_scan_retry_range=float(
                self.get_parameter("ndt_scan_retry_range").value
            ),
            registration_seed_z_m=float(
                self.get_parameter("registration_seed_z_m").value
            ),
            registration_sensor_height_m=float(
                self.get_parameter("registration_sensor_height_m").value
            ),
            registration_seed_slope=bool(
                self.get_parameter("registration_seed_slope").value
            ),
            candidate_source=candidate_source,
            reference_csv=reference_csv or None,
            route_time_radius_sec=float(
                self.get_parameter("route_time_radius_sec").value
            ),
            route_min_spacing_m=float(self.get_parameter("route_min_spacing_m").value),
            route_max_poses=int(self.get_parameter("route_max_poses").value),
            route_yaw_offsets_deg=str(
                self.get_parameter("route_yaw_offsets_deg").value
            ),
            route_lateral_offsets_m=str(
                self.get_parameter("route_lateral_offsets_m").value
            ),
            route_longitudinal_offsets_m=str(
                self.get_parameter("route_longitudinal_offsets_m").value
            ),
            global_search_engine=str(self.get_parameter("global_search_engine").value),
            **{
                name: type(getattr(defaults, name))(self.get_parameter(name).value)
                for name in BBS3D_PARAMETERS
            },
        )
        self.engine = GlobalLocalizationEngine(
            config,
            occupancy_yaml=Path(occupancy_yaml) if occupancy_yaml else None,
            second_occupancy_yaml=Path(second_occupancy_yaml)
            if second_occupancy_yaml
            else None,
        )
        if config.use_cpp_backend and self.engine.backend != "cpp":
            self.get_logger().warn(
                f"use_cpp_backend requested but bbs_cpp is unavailable ({self.engine.backend_error}); "
                "falling back to the Python search"
            )
        if self.engine.global_search_engine_error:
            self.get_logger().error(
                "global_search_engine=bbs3d requested but unavailable: "
                f"{self.engine.global_search_engine_error}; answering with the 2D "
                "search (bbs2d)"
            )
        elif self.engine.global_search_engine == GLOBAL_SEARCH_ENGINE_BBS3D:
            info = self.engine.bbs3d_info or {}
            rss_before = info.get("rss_before_mb")
            rss_after = info.get("rss_after_mb")
            rss_text = (
                f"{rss_after:.0f} MB (+{rss_after - rss_before:.0f} MB)"
                if rss_before is not None and rss_after is not None
                else "unknown"
            )
            self.get_logger().info(
                "global search engine bbs3d: map %s, %d of %d points after %g m "
                "thinning, voxel maps %.1f MB built in %.0f ms, RSS %s; top %d "
                "answers %g m apart, limit %g s / %d nodes, %d threads"
                % (
                    map_path,
                    int(info.get("map_points", 0)),
                    int(info.get("loaded_points", 0)),
                    config.bbs3d_map_leaf_m,
                    float(info.get("voxelmap_bytes", 0)) / 1.0e6,
                    float(info.get("build_ms", 0.0)),
                    rss_text,
                    config.bbs3d_top_k,
                    config.bbs3d_min_separation_m,
                    config.bbs3d_timeout_sec,
                    config.bbs3d_max_queue_nodes,
                    config.bbs3d_num_threads,
                )
            )
        if (
            self.engine.global_search_engine == GLOBAL_SEARCH_ENGINE_BBS3D
            and self.engine.registration_scorer is None
        ):
            self.get_logger().error(
                bbs3d_scorer_error(self.engine.registration_scoring_error)
                + "; every global localization query will fail"
            )
        elif enable_registration_scoring:
            if self.engine.registration_scorer is None:
                self.get_logger().warn(
                    "enable_registration_scoring requested but g2_ndt_score is "
                    f"unavailable ({self.engine.registration_scoring_error}); using BBS score only"
                )
            else:
                self.get_logger().info(
                    f"registration scoring enabled: map={map_path} gate={config.registration_score_gate:.2f} "
                    f"local_map_radius={config.ndt_local_map_radius:g} m "
                    f"({'whole map, prepared once' if config.ndt_local_map_radius <= 0.0 else 'crop per candidate'}) "
                    f"scan_max_range={config.ndt_scan_max_range:g} m threads={config.ndt_num_threads}"
                )
        if self.engine.candidate_source == "route_crop":
            self.get_logger().info(
                f"route-crop candidate source enabled: reference={reference_csv} radius={config.route_time_radius_sec:.1f}s"
            )
        self.global_frame_id = (
            self.get_parameter("global_frame_id").get_parameter_value().string_value
        )
        self.latest_cloud = None
        # Candidates of the last search, for ~/recheck: map-wide, and near the trusted
        # pose with the radius of that search.
        self._searched = None
        self._near_searched = None
        self.base_frame_id = self.get_parameter("base_frame_id").value
        self.odom_frame_id = self.get_parameter("odom_frame_id").value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self._warned_frames = set()

        cloud_topic = (
            self.get_parameter("cloud_topic").get_parameter_value().string_value
        )
        self.cloud_sub = self.create_subscription(
            PointCloud2, cloud_topic, self.cloud_received, qos_profile_sensor_data
        )
        self.trusted_pose = None
        if config.near_search_radius_m > 0.0:
            self.near_search_sharpen_fitness = float(
                self.get_parameter("near_search_sharpen_fitness").value
            )
            self.trusted_pose = TrustedPose(
                float(self.get_parameter("near_search_min_inlier_ratio").value)
            )
            self.create_subscription(
                PoseWithCovarianceStamped,
                self.get_parameter("pose_topic").value,
                self._on_pose,
                50,
            )
            self.create_subscription(
                DiagnosticArray,
                self.get_parameter("alignment_status_topic").value,
                self._on_alignment_status,
                50,
            )
            self.supervisor_name = str(self.get_parameter("supervisor_name").value)
            verification_topic = str(
                self.get_parameter("reset_verification_topic").value
            ).strip()
            if verification_topic:
                self.create_subscription(
                    DiagnosticArray,
                    verification_topic,
                    self._on_reset_verification,
                    50,
                )
            self.get_logger().info(
                f"near search enabled: {config.near_search_radius_m:g} m around the "
                "last trusted pose"
            )
            if not enable_registration_scoring:
                self.get_logger().warn(
                    "near search without enable_registration_scoring: the supervisor "
                    "uses only answers with a registration fitness"
                )
        candidate_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.candidates_pub = self.create_publisher(
            PoseArray, "~/candidates", candidate_qos
        )
        # Query progress (diagnostics only): JSON phases published while the
        # blocking BBS+NDT search runs, so a 10-20 s query is observable via
        # `ros2 topic echo ~/status`. Volatile: late joiners use ~/candidates.
        self.status_pub = self.create_publisher(String, "~/status", 10)
        self._query_seq = 0
        # Whether the last search also fitted near the trusted pose, so that the place
        # the map-wide answer names does not stand alone.
        self._near_decides = False
        self._warned_search_priority = False
        self.search_runner = SearchRunner(int(self.get_parameter("search_nice").value))
        if self.search_runner.nice > 0:
            self.get_logger().info(
                "search thread nice %d (it takes the cores the odometry and the "
                "localizer leave idle)" % self.search_runner.nice
            )
        self.query_srv = self.create_service(Trigger, "~/query", self.handle_query)
        # Registers the candidates of the last answer with the newest scan, without a
        # search: a quick second look for a robot that has not moved since.
        self.recheck_srv = self.create_service(
            Trigger, "~/recheck", self.handle_recheck
        )
        self.get_logger().info(
            f"global localization service ready: source={self.engine.candidate_source} map={occupancy_yaml or reference_csv} scan={cloud_topic} backend={self.engine.backend} "
            f"bbs_threads={config.bbs_num_threads} "
            f"z_band=[{config.z_min_m:g}, {config.z_max_m:g}] m "
            f"max_range_m={config.max_range_m:g} "
            f"sparse_band_min_points={config.sparse_band_min_points}"
        )

    def cloud_received(self, msg: PointCloud2) -> None:
        self.latest_cloud = msg

    def _on_pose(self, msg: PoseWithCovarianceStamped) -> None:
        position = msg.pose.pose.position
        self.trusted_pose.observe_pose(
            _stamp_to_sec(msg.header.stamp), position.x, position.y
        )

    def _on_alignment_status(self, msg: DiagnosticArray) -> None:
        for status in msg.status:
            values = {kv.key: kv.value for kv in status.values}
            if "inlier_ratio" not in values:
                continue
            try:
                ratio = float(values["inlier_ratio"])
            except ValueError:
                ratio = math.nan
            self.trusted_pose.observe_alignment(
                _stamp_to_sec(msg.header.stamp), status.message == "ok", ratio
            )

    def _on_reset_verification(self, msg: DiagnosticArray) -> None:
        wanted = self.supervisor_name.strip().lstrip("/")
        for status in msg.status:
            node, sep, task = status.name.rpartition(": ")
            if not sep or task != "reset verification":
                continue
            if wanted and node.lstrip("/") != wanted:
                continue
            values = {kv.key: kv.value for kv in status.values}
            if values.get("verified") != "false":
                self.trusted_pose.release()
                continue
            try:
                last_scan = float(values["last_scan_before_reset_sec"])
            except (KeyError, ValueError):
                last_scan = None
            self.trusted_pose.hold(last_scan)

    def _names_a_place(self, ranked) -> bool:
        """Whether the map-wide answer stands alone, so the near one would not be used.

        By the supervisor's default distinctiveness, with half the fitness gate: a
        doubtful case costs one more search, not the near answer.
        """
        return (
            quickstart_model.distinct_near_answer(ranked, *self._distinctiveness())
            is not None
        )

    def _distinctiveness(self):
        params = quickstart_model.StartupParams(
            max_registration_fitness_ratio=0.5,
            registration_alternative_min_separation_m=5.0,
        )
        return params, 0.5 * self.engine.config.registration_score_gate

    def _query_near(
        self, points_xyz, scan_stamp_sec, prior, roll, pitch, around="trusted_pose"
    ):
        """The answer around PRIOR (stamp, x, y), for the summary's "near"."""
        if prior is None:
            return {"around": around, "error": "no_trusted_pose"}
        stamp_sec, x, y = prior
        near = {
            "around": around,
            "x": round(x, 3),
            "y": round(y, 3),
            "radius_m": self.engine.config.near_search_radius_m,
            "pose_age_sec": round(scan_stamp_sec - stamp_sec, 3),
        }
        started = time.monotonic()
        result = self.search_runner.run(self.engine.query_near, points_xyz, x, y)
        near["runtime_sec"] = round(time.monotonic() - started, 3)
        if result is None:
            near["error"] = "off_the_grid"
        else:
            near["candidates"] = self._ranked_entries(result, roll, pitch)
            if around == "trusted_pose":
                self._near_searched = (result.candidates, near["radius_m"])
        return near

    def _second_look(self, points_xyz, scan_stamp_sec, ranked, roll, pitch):
        """The finer search to go with the map-wide answer RANKED, or None."""
        trusted = self.trusted_pose.pose
        if not self._names_a_place(ranked):
            near = self._query_near(points_xyz, scan_stamp_sec, trusted, roll, pitch)
            self._retry_closer(points_xyz, near, ranked, roll, pitch)
            return near
        top = ranked[0]
        wide = None
        wide_fitness = top["registration_fitness"]
        if wide_fitness > self.near_search_sharpen_fitness:
            prior = (scan_stamp_sec, top["x"], top["y"])
            wide = self._query_near(
                points_xyz, scan_stamp_sec, prior, roll, pitch, around="map_wide_answer"
            )
            wide_fitness = min(wide_fitness, self._best_fitness(wide.get("candidates")))
        # A place far from where the robot was last can stand alone because the right
        # one is missing from the answer: look there as well.
        radius_m = self.engine.config.near_search_radius_m
        if trusted is None or (
            abs(top["x"] - trusted[1]) <= radius_m
            and abs(top["y"] - trusted[2]) <= radius_m
        ):
            return wide
        near = self._query_near(points_xyz, scan_stamp_sec, trusted, roll, pitch)
        ratio = self._distinctiveness()[0].max_registration_fitness_ratio
        if wide_fitness <= ratio * self._best_fitness(near.get("candidates")):
            self._near_searched = None
            return wide
        near["map_wide_fitness"] = wide_fitness
        self._near_decides = True
        return near

    @staticmethod
    def _best_fitness(ranked):
        fitness = ranked[0]["registration_fitness"] if ranked else None
        return math.inf if fitness is None else fitness

    def _retry_closer(self, points_xyz, near, ranked, roll, pitch) -> None:
        """Search closer to the trusted pose if NEAR names no place, and add it there."""
        radius_m = self.engine.config.near_search_retry_radius_m
        found = near.get("candidates")
        if radius_m <= 0.0 or found is None or self._names_a_place(found):
            return
        started = time.monotonic()
        result = self.search_runner.run(
            self.engine.query_near, points_xyz, near["x"], near["y"], radius_m
        )
        closer = []
        if result is not None:
            closer = quickstart_model.closer_answer(
                self._ranked_entries(result, roll, pitch),
                [*found, *ranked],
                *self._distinctiveness(),
            )
        near["retry_runtime_sec"] = round(time.monotonic() - started, 3)
        if closer:
            near["radius_m"] = radius_m
            near["candidates"] = [*closer, *found]
            self._near_searched = (
                [*result.candidates, *self._near_searched[0]],
                radius_m,
            )

    @staticmethod
    def _ranked_entries(result, roll, pitch):
        ranked = []
        for candidate in result.candidates:
            entry = {
                "x": round(candidate.x_m, 3),
                "y": round(candidate.y_m, 3),
                "z": round(candidate.z_m, 3),
                "yaw_deg": round(math.degrees(candidate.yaw_rad), 1),
                # Attitude of the base frame the scan was levelled with.
                "roll_deg": round(math.degrees(roll), 2),
                "pitch_deg": round(math.degrees(pitch), 2),
                "score": round(candidate.score, 4),
                "bbs_score": round(candidate.bbs_score, 4),
            }
            if candidate.registration_fitness is not None:
                entry["registration_fitness"] = round(candidate.registration_fitness, 4)
            if candidate.registration_converged is not None:
                entry["registration_converged"] = candidate.registration_converged
            if candidate.registration_refined:
                entry["registration_refined"] = True
            if candidate.refined_pose is not None:
                *xyz, r, p, yaw = base_pose_of_levelled(
                    candidate.refined_pose, roll, pitch
                )
                entry["refined"] = {
                    **{key: round(value, 3) for key, value in zip("xyz", xyz)},
                    "roll_deg": round(math.degrees(r), 2),
                    "pitch_deg": round(math.degrees(p), 2),
                    "yaw_deg": round(math.degrees(yaw), 2),
                }
                if candidate.refined_fitness is not None:
                    entry["refined"]["fitness"] = round(candidate.refined_fitness, 4)
            ranked.append(entry)
        return ranked

    def _lookup(self, target: str, source: str, stamp):
        """Transform at the scan stamp, else the latest one, else None."""
        for when in (Time.from_msg(stamp), Time()):
            try:
                return self.tf_buffer.lookup_transform(
                    target, source, when, timeout=Duration(seconds=0.1)
                )
            except TransformException:
                continue
        if (target, source) not in self._warned_frames:
            self._warned_frames.add((target, source))
            self.get_logger().warn(
                f"no TF {target} <- {source}; the global search uses the scan without it"
            )
        return None

    def _level_scan(self, cloud: PointCloud2, points_xyz):
        """Scan points in a levelled base frame, with the base roll and pitch."""
        rotation = np.eye(3)
        translation = np.zeros(3)
        scan_frame = cloud.header.frame_id.lstrip("/")
        if self.base_frame_id and scan_frame and scan_frame != self.base_frame_id:
            transform = self._lookup(self.base_frame_id, scan_frame, cloud.header.stamp)
            if transform is not None:
                q = transform.transform.rotation
                v = transform.transform.translation
                rotation = quaternion_matrix(q.x, q.y, q.z, q.w)
                translation = np.array([v.x, v.y, v.z])
        roll = pitch = 0.0
        self.engine.scan_levelled = False
        if self.base_frame_id and self.odom_frame_id:
            transform = self._lookup(
                self.odom_frame_id, self.base_frame_id, cloud.header.stamp
            )
            if transform is not None:
                self.engine.scan_levelled = True
                q = transform.transform.rotation
                roll, pitch, level = level_attitude(
                    quaternion_matrix(q.x, q.y, q.z, q.w)
                )
                rotation = level @ rotation
                translation = level @ translation
        if np.allclose(rotation, np.eye(3)) and not translation.any():
            return points_xyz, roll, pitch
        return points_xyz @ rotation.T + translation, roll, pitch

    def _recheck_near(self, points_xyz, ranked, roll, pitch):
        """The near candidates of the last search registered with another scan."""
        candidates, radius_m = self._near_searched
        result = self.search_runner.run(self.engine.rescore, points_xyz, candidates)
        found = self._ranked_entries(result, roll, pitch) if result else []
        if radius_m == self.engine.config.near_search_retry_radius_m:
            found = quickstart_model.closer_answer(
                found, ranked, *self._distinctiveness()
            )
        return {"around": "trusted_pose", "radius_m": radius_m, "candidates": found}

    def handle_recheck(self, request, response):
        """Register the candidates of the last search with the newest scan.

        The reply reads as one of ~/query, plus the stamp of the scan that was searched
        (searched_scan_stamp_sec): whether the robot stood since is for the caller.
        """
        response.success = False
        if self.latest_cloud is None or self._searched is None:
            missing = "no_scan_received" if self.latest_cloud is None else "no_search"
            response.message = json.dumps({"error": missing})
            return response
        cloud = self.latest_cloud
        started = time.monotonic()
        searched_stamp_sec, candidates = self._searched
        points_xyz, roll, pitch = self._level_scan(
            cloud, bbs_engine.pointcloud2_xyz_array(cloud)
        )
        result = self.search_runner.run(self.engine.rescore, points_xyz, candidates)
        if result is None or points_xyz.shape[0] == 0:
            response.message = json.dumps({"error": "no_registration_scoring"})
            return response
        ranked = self._ranked_entries(result, roll, pitch)
        summary = {
            "candidate_count": len(ranked),
            "scan_point_count": int(points_xyz.shape[0]),
            "scan_stamp_sec": round(_stamp_to_sec(cloud.header.stamp), 9),
            "searched_scan_stamp_sec": round(searched_stamp_sec, 9),
            "scan_frame_id": cloud.header.frame_id,
            "candidate_source": result.candidate_source,
            "registration_scoring_enabled": True,
            "candidates": ranked,
            "top": ranked[0],
        }
        if self._near_searched is not None and (
            self._near_decides or not self._names_a_place(ranked)
        ):
            summary["near"] = self._recheck_near(points_xyz, ranked, roll, pitch)
        summary["runtime_sec"] = round(time.monotonic() - started, 3)
        response.success = True
        response.message = json.dumps(summary)
        self.get_logger().info(f"recheck answered: {response.message}")
        return response

    def handle_query(self, request, response):
        if self.latest_cloud is None:
            response.success = False
            response.message = json.dumps({"error": "no_scan_received"})
            return response

        cloud = self.latest_cloud
        query_start_ros_sec = _stamp_to_sec(self.get_clock().now().to_msg())
        scan_stamp_sec = _stamp_to_sec(cloud.header.stamp)
        scan_age_at_start_sec = _scan_age_sec(query_start_ros_sec, scan_stamp_sec)
        points_xyz, roll, pitch = self._level_scan(
            cloud, bbs_engine.pointcloud2_xyz_array(cloud)
        )
        started = time.monotonic()
        self._query_seq += 1
        query_id = self._query_seq

        def publish_progress(phase, done=0, total=0):
            self.status_pub.publish(
                String(
                    data=json.dumps(
                        {
                            "query_id": query_id,
                            "phase": phase,
                            "done": done,
                            "total": total,
                            "elapsed_sec": round(time.monotonic() - started, 3),
                            "candidate_source": self.engine.candidate_source,
                        }
                    )
                )
            )

        self.get_logger().info(
            "query %d started: points=%d source=%s backend=%s"
            % (
                query_id,
                int(points_xyz.shape[0]),
                self.engine.candidate_source,
                self.engine.backend,
            )
        )
        publish_progress("started")
        result = self.search_runner.run(
            self.engine.query,
            points_xyz,
            scan_stamp_sec=scan_stamp_sec,
            progress_callback=lambda phase, done, total: publish_progress(
                phase, done, total
            ),
        )
        if self.search_runner.error and not self._warned_search_priority:
            self._warned_search_priority = True
            self.get_logger().warn(
                f"could not lower the search thread's priority: {self.search_runner.error}"
            )
        ranked = self._ranked_entries(result, roll, pitch)
        self._searched = (scan_stamp_sec, result.candidates)
        self._near_searched = None
        self._near_decides = False
        near = None
        if self.trusted_pose is not None:
            near = self._second_look(points_xyz, scan_stamp_sec, ranked, roll, pitch)
        publish_progress("done")
        runtime_sec = time.monotonic() - started
        query_end_ros_sec = _stamp_to_sec(self.get_clock().now().to_msg())
        scan_age_at_end_sec = _scan_age_sec(query_end_ros_sec, scan_stamp_sec)
        candidate_age_sec = (
            runtime_sec
            if scan_age_at_start_sec is None
            else scan_age_at_start_sec + runtime_sec
        )

        pose_array = PoseArray()
        pose_array.header.stamp = cloud.header.stamp
        pose_array.header.frame_id = self.global_frame_id
        for candidate in result.candidates:
            pose = Pose()
            pose.position.x = candidate.x_m
            pose.position.y = candidate.y_m
            pose.position.z = candidate.z_m
            (
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            ) = _quaternion_from_rpy(roll, pitch, candidate.yaw_rad)
            pose_array.poses.append(pose)
        self.candidates_pub.publish(pose_array)

        summary = {
            "candidate_count": len(result.candidates),
            "scan_point_count": result.scan_point_count,
            "sparse_band_search": result.sparse_band_search,
            "runtime_sec": round(runtime_sec, 3),
            "scan_stamp_sec": round(scan_stamp_sec, 9),
            "scan_frame_id": cloud.header.frame_id,
            "query_start_sec": round(query_start_ros_sec, 9),
            "query_end_sec": round(query_end_ros_sec, 9),
            "scan_age_sec": _round_optional(scan_age_at_start_sec, 3),
            "scan_age_at_response_sec": _round_optional(scan_age_at_end_sec, 3),
            "candidate_age_sec": _round_optional(candidate_age_sec, 3),
            "backend": self.engine.backend,
            "candidate_source": result.candidate_source,
            "registration_scoring_enabled": result.registration_scoring_enabled,
            # Full ranked list (high-to-low) so a consumer can walk past an
            # aliased top candidate; "top" kept for back-compat.
            "candidates": ranked,
        }
        if result.registration_scoring_backend:
            summary["registration_scoring_backend"] = (
                result.registration_scoring_backend
            )
        if result.registration_scoring_error:
            summary["registration_scoring_error"] = result.registration_scoring_error
        if result.route_crop_error:
            summary["route_crop_error"] = result.route_crop_error
        # Only off the default engine, so a bbs2d answer reads as before.
        if (
            result.global_search_engine != GLOBAL_SEARCH_ENGINE_BBS2D
            or self.engine.global_search_engine_error
        ):
            summary["global_search_engine"] = result.global_search_engine
        if self.engine.global_search_engine_error:
            summary["global_search_engine_error"] = (
                self.engine.global_search_engine_error
            )
        if result.search_info is not None:
            summary["search_info"] = result.search_info
        if result.search_error:
            summary["search_error"] = result.search_error
        if ranked:
            summary["top"] = ranked[0]
        if near is not None:
            summary["near"] = near
        response.success = bool(result.candidates)
        response.message = json.dumps(summary)
        self.get_logger().info(f"query answered: {response.message}")
        return response


def main() -> None:
    rclpy.init()
    node = GlobalLocalizationNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # A second Ctrl-C (from both the terminal and ros2 launch) can land here.
        with contextlib.suppress(KeyboardInterrupt):
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
