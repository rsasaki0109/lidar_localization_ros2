#!/usr/bin/env python3
"""ROS integration smoke for the G3 reinitialization supervisor node.

Validates the ROS glue that the pure-policy unit tests cannot: that the node
actually receives /reinitialization_requested + /alignment_status, calls the G2
~/query service, parses the candidate JSON, and publishes /initialpose behind the
guards. Requires a sourced ROS 2 env; skipped otherwise so the pure-Python test
runs are unaffected.

Run: source scripts/setup_local_env.sh && python3 -m pytest \
        test/test_reinitialization_supervisor_node_ros.py -q
"""

import dataclasses
import json
import math
import sys
import threading
import time
from dataclasses import replace
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import reinitialization_supervisor_node as rsn
from diagnostic_msgs.msg import (
    DiagnosticArray,
    DiagnosticStatus,
    KeyValue,
)
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

_REL = QoSProfile(depth=1)
_REL.reliability = ReliabilityPolicy.RELIABLE
_POSE_QOS = QoSProfile(depth=10)
_POSE_QOS.reliability = ReliabilityPolicy.RELIABLE
_POSE_QOS.durability = DurabilityPolicy.TRANSIENT_LOCAL


class _Harness(Node):
    """Fakes the localizer + G2 service and watches /initialpose.

    The G2 reply carries a ranked ``candidates`` list (top is aliased-wrong). If
    ``recover_on_second`` is set, fitness drops to recovered only after the node has
    walked to the second candidate -- exercising the ranked-candidate walk glue.
    """

    def __init__(
        self,
        recover_on_second=False,
        pose_z=None,
        top_candidate=None,
        second_candidate=None,
    ):
        super().__init__("g3_test_harness")
        self.create_service(Trigger, "/global_localization_node/query", self._on_query)
        self._reinit = self.create_publisher(Bool, "/reinitialization_requested", _REL)
        self._status = self.create_publisher(DiagnosticArray, "/alignment_status", 10)
        self.create_subscription(
            PoseWithCovarianceStamped, "/initialpose", self._on_pose, _REL
        )
        # Optionally fake the localizer pose output so the supervisor can carry z.
        self._pose_z = pose_z
        self._top_candidate = top_candidate or {
            "x": 12.0,
            "y": 34.0,
            "yaw_deg": 45.0,
            "score": 0.99,
        }
        self._second_candidate = second_candidate or {
            "x": 99.0,
            "y": 88.0,
            "yaw_deg": -90.0,
            "score": 0.98,
        }
        self._pcl_pose = self.create_publisher(
            PoseWithCovarianceStamped, "/pcl_pose", _POSE_QOS
        )
        self.query_calls = 0
        self.recover_on_second = recover_on_second
        self.poses = []
        self.create_timer(0.1, self._drive)

    @property
    def initialpose(self):
        return self.poses[-1] if self.poses else None

    def _on_query(self, request, response):
        self.query_calls += 1
        response.success = True
        response.message = json.dumps(
            {
                "candidate_count": 2,
                "candidates": [
                    self._top_candidate,
                    self._second_candidate,
                ],
            }
        )
        return response

    def _on_pose(self, msg):
        self.poses.append(msg)

    def _drive(self):
        self._reinit.publish(Bool(data=True))
        # Recover only once the node has walked to the 2nd candidate, else stay bad.
        recovered = self.recover_on_second and len(self.poses) >= 2

        def kv(key, value):
            item = KeyValue()
            item.key, item.value = key, value
            return item

        status = DiagnosticStatus()
        status.message = "ok" if recovered else "fitness_score_over_threshold_rejected"
        status.values = [
            kv("fitness_score", "0.2" if recovered else "9.0"),
            kv("reinitialization_requested", "false" if recovered else "true"),
            kv(
                "recovery_state",
                "tracking" if recovered else "reinitialization_requested",
            ),
            kv(
                "recovery_action",
                "accept_measurement" if recovered else "request_reinitialization",
            ),
        ]
        array = DiagnosticArray()
        array.status = [status]
        self._status.publish(array)
        if self._pose_z is not None:
            pose = PoseWithCovarianceStamped()
            pose.header.frame_id = "map"
            pose.pose.pose.position.z = self._pose_z
            pose.pose.pose.orientation.w = 1.0
            self._pcl_pose.publish(pose)


def test_supervisor_node_closes_the_loop():
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    harness = _Harness()
    executor = SingleThreadedExecutor()
    executor.add_node(sup)
    executor.add_node(harness)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline and harness.initialpose is None:
            time.sleep(0.1)

        assert harness.query_calls >= 1, "supervisor never queried the G2 service"
        assert harness.initialpose is not None, (
            "supervisor never published /initialpose"
        )
        pose = harness.initialpose.pose.pose
        assert abs(pose.position.x - 12.0) < 1e-3
        assert abs(pose.position.y - 34.0) < 1e-3
        # position covariance reflects the default reset_position_std (0.5 m)^2.
        assert abs(harness.initialpose.pose.covariance[0] - 0.25) < 1e-3
        # Having published a reset, the policy is now awaiting recovery evidence.
        assert sup.state.name == rsn.rsp.STATE_SETTLING
    finally:
        executor.shutdown()
        sup.destroy_node()
        harness.destroy_node()
        rclpy.shutdown()


def test_supervisor_node_walks_to_second_candidate_and_recovers():
    # The top candidate is aliased-wrong (fitness stays bad); the node must walk to
    # the second candidate from the same query, at which point the localizer locks.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    # Walk fast and within a single query (max_attempts=1 proves walking does not
    # spend attempts -- a fresh query would have given up).
    sup.params = replace(
        sup.params,
        settle_timeout_sec=2.0,
        request_debounce_sec=0.5,
        min_seconds_between_attempts=1.0,
        max_attempts=1,
        enable_confirm_cross_check=False,
    )
    harness = _Harness(recover_on_second=True)
    executor = SingleThreadedExecutor()
    executor.add_node(sup)
    executor.add_node(harness)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline and sup.state.name != rsn.rsp.STATE_STANDDOWN:
            time.sleep(0.1)

        assert len(harness.poses) >= 2, "node never walked to the second candidate"
        first, second = harness.poses[0].pose.pose, harness.poses[1].pose.pose
        assert (
            abs(first.position.x - 12.0) < 1e-3 and abs(first.position.y - 34.0) < 1e-3
        )
        assert (
            abs(second.position.x - 99.0) < 1e-3
            and abs(second.position.y - 88.0) < 1e-3
        )
        # Recovered on the walked candidate, within one query, without giving up.
        assert sup.state.name == rsn.rsp.STATE_STANDDOWN
        assert harness.query_calls == 1
    finally:
        executor.shutdown()
        sup.destroy_node()
        harness.destroy_node()
        rclpy.shutdown()


def test_reset_carries_z_from_localizer_pose():
    # A 2D candidate (z=0) on a map whose true z is far from zero seeds the reset
    # outside the registration z-basin. The supervisor must carry z from the last
    # /pcl_pose so the published reset uses the real height, not 0.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    sup.params = replace(sup.params, request_debounce_sec=0.5)
    harness = _Harness(pose_z=-11.05)
    executor = SingleThreadedExecutor()
    executor.add_node(sup)
    executor.add_node(harness)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline and harness.initialpose is None:
            time.sleep(0.1)
        assert harness.initialpose is not None, (
            "supervisor never published /initialpose"
        )
        # Candidate carried x/y from the query but z from the localizer pose.
        pose = harness.initialpose.pose.pose
        assert abs(pose.position.x - 12.0) < 1e-3
        assert abs(pose.position.z - (-11.05)) < 1e-2, pose.position.z
    finally:
        executor.shutdown()
        sup.destroy_node()
        harness.destroy_node()
        rclpy.shutdown()


def test_reset_uses_registration_verified_candidate_height():
    # The localizer pose may have been bridged on drifting odometry for minutes
    # (Koide outdoor_kidnap_b: +12.5 m); a height G2 verified against the map wins.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    sup.params = replace(sup.params, request_debounce_sec=0.5)
    harness = _Harness(
        pose_z=1.2,
        top_candidate={
            "x": 12.0,
            "y": 34.0,
            "z": -11.3,
            "yaw_deg": 45.0,
            "score": 0.99,
            "registration_fitness": 0.3,
            "registration_converged": True,
        },
    )
    executor = SingleThreadedExecutor()
    executor.add_node(sup)
    executor.add_node(harness)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline and harness.initialpose is None:
            time.sleep(0.1)
        assert harness.initialpose is not None, (
            "supervisor never published /initialpose"
        )
        assert abs(harness.initialpose.pose.pose.position.z - (-11.3)) < 1e-3
    finally:
        executor.shutdown()
        sup.destroy_node()
        harness.destroy_node()
        rclpy.shutdown()


def test_aliased_answer_is_not_published_as_a_reset():
    # Koide 02b quickstart: while odometry bridged a correct pose, G2 answered from
    # an aliased area (fitness 1.19 vs 1.78 elsewhere) and the walk reset onto it.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    sup.params = replace(sup.params, request_debounce_sec=0.5)
    harness = _Harness(
        top_candidate={
            "x": -59.1,
            "y": -79.8,
            "yaw_deg": 25.0,
            "score": 0.80,
            "registration_fitness": 1.189,
        },
        second_candidate={
            "x": -57.1,
            "y": -70.8,
            "yaw_deg": 100.0,
            "score": 0.79,
            "registration_fitness": 1.784,
        },
    )
    executor = SingleThreadedExecutor()
    executor.add_node(sup)
    executor.add_node(harness)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            time.sleep(0.1)
        assert harness.query_calls >= 1, "supervisor never queried G2"
        assert harness.initialpose is None, "aliased G2 answer was published"
    finally:
        executor.shutdown()
        sup.destroy_node()
        harness.destroy_node()
        rclpy.shutdown()


def test_aliased_verify_reply_does_not_reseed():
    # Koide outdoor_kidnap_b: a correct reset (1.0 m) was verified against an aliased
    # answer (fitness 4.05 vs 4.72 elsewhere); the mismatch reseeded 46 m off.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        sup.state = replace(sup.state, name=rsn.rsp.STATE_VERIFYING, attempts=1)
        reply = {
            "scan_stamp_sec": 100.0,
            "candidates": [
                {
                    "x": -63.3,
                    "y": -75.6,
                    "yaw_deg": 90.0,
                    "score": 0.32,
                    "registration_fitness": 4.054,
                },
                {
                    "x": -63.5,
                    "y": -73.2,
                    "yaw_deg": 90.0,
                    "score": 0.27,
                    "registration_fitness": 4.377,
                },
                {
                    "x": -57.3,
                    "y": -78.0,
                    "yaw_deg": 100.0,
                    "score": 0.21,
                    "registration_fitness": 4.720,
                },
            ],
        }

        class _Future:
            def result(self):
                return Trigger.Response(success=True, message=json.dumps(reply))

        sup._on_query_response(_Future())

        assert sup._pending_reply == (0.0, 0.0, 0.0), sup._pending_reply
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_odometry_confirmation_needs_a_second_agreeing_answer():
    # Koide 02b quickstart: a single wrong answer (65 m off, ratio 0.30) passed
    # the distinctiveness gate while the odometry bridge held the right pose.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        for stamp in range(0, 40):
            sup._odom_bridge_history.append((float(stamp), 1.0 * stamp, 0.0, 0.0))
        sup._odometry_stamps.extend(0.1 * step for step in range(0, 400))

        def answer(stamp, x, y, yaw_deg=0.0):
            summary = {"scan_stamp_sec": float(stamp)}
            candidates = [{"x": x, "y": y, "yaw_deg": yaw_deg, "score": 0.9}]
            return sup._withhold_unconfirmed_answer(summary, candidates, (0.9,))

        # The bridge drifted: the robot is really 30 m north of the bridged pose.
        assert answer(10, 10.0, 30.0) == (0.0,)
        assert answer(20, -40.0, -70.0) == (0.0,), "unrelated answer accepted"
        assert answer(30, 30.5, 30.4) == (0.9,), "agreeing answer withheld"
        assert answer(35, 35.0, 30.0) == (0.0,), "confirmation was not consumed"
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_only_an_odometry_dropout_after_the_confirming_scan_counts():
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        dropped = sup._odometry_dropped_out_since_confirmation
        assert not dropped()
        sup._odometry_stamps.extend(0.1 * step for step in range(0, 100))
        sup._last_sim_stamp_sec = 9.9
        assert not dropped()
        sup._odometry_stamps.extend(30.0 + 0.1 * step for step in range(0, 100))
        sup._last_sim_stamp_sec = 39.9
        assert dropped()
        sup._confirmed_scan_sec = 35.0
        assert not dropped()
        sup._confirmed_scan_sec = 5.0  # Covered while the check still ran.
        assert dropped()
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_odometry_dropout_waives_confirmation():
    # Koide outdoor_kidnap_b: the LIO front end stops for 14-34 s while the sensor is
    # covered, so bridged motion across the gap cannot confirm the next answer.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        for stamp in range(0, 40):
            sup._odom_bridge_history.append((float(stamp), 1.0 * stamp, 0.0, 0.0))
        sup._odometry_stamps.extend(0.1 * step for step in range(0, 100))
        sup._odometry_stamps.extend(30.0 + 0.1 * step for step in range(0, 100))

        summary = {"scan_stamp_sec": 35.0}
        candidates = [{"x": 35.0, "y": 30.0, "yaw_deg": 0.0, "score": 0.9}]
        scores = sup._withhold_unconfirmed_answer(summary, candidates, (0.9,))

        assert scores == (0.9,), "answer after an odometry dropout was withheld"
    finally:
        sup.destroy_node()
        rclpy.shutdown()


# Koide outdoor_hard_02b with a pedestrian crowd (benchmark.md, 2026-11-30): the
# supervisor's inputs from the run, in bag seconds since 1694534018.0. G2's answers
# 3-6 (x, y, yaw_deg, score, registration_fitness); the localizer's published pose
# as the bridged pose (it was 0.1 m from the ground truth at 254 s); RKO-LIO's odom
# TF stopped from 232.6 to 236.3 s while G2 ran a query (from the localizer log).
_C_S3_ANSWERS = (
    (
        220.200,
        (
            (-52.7, -69.558, -70, 0.337, 3.9779),
            (-55.7, -71.758, -75, 0.2424, 4.5454),
            (-55.3, -74.958, -75, 0.0896, 5.4626),
            (-53.5, -75.158, -75, 0.0583, 5.6499),
            (-58.3, -75.758, -80, 0.0415, 5.7509),
            (-55.1, -76.958, -75, 0, 6.7762),
            (-60.9, -76.158, -85, 0, 7.1251),
            (-60.5, -78.958, -85, 0, 8.71),
        ),
    ),
    (
        231.801,
        (
            (-64.5, -73.758, -105, 0, 17.1116),
            (-48.5, -68.358, -85, 0, 23.0476),
            (-57.5, -73.358, -95, 0, 27.1912),
            (-49.7, -80.358, 65, 0, 36.4589),
            (-50.9, -83.358, 65, 0, 43.0814),
            (-53.5, -87.758, 50, 0, 55.1248),
            (-62.1, -88.558, 45, 0, 55.959),
            (-59.3, -86.958, 45, 0, 56.7828),
        ),
    ),
    (
        242.701,
        (
            (54.9, -54.558, -180, 0, 11.843),
            (-68.5, -72.358, -110, 0, 21.4479),
            (-66.3, -73.358, -110, 0, 22.2838),
            (-68.3, -74.158, -105, 0, 23.8527),
            (-73.3, -72.558, -115, 0, 24.5414),
            (-51.5, -88.958, 60, 0, 45.5525),
            (-49.7, -88.358, 55, 0, 46.037),
            (-53.3, -89.958, 60, 0, 51.1001),
        ),
    ),
    (
        254.300,
        (
            (-42.9, -74.358, 90, 0.3253, 4.0483),
            (-45.3, -71.358, 110, 0.0444, 5.7334),
            (-47.1, -72.158, 105, 0, 6.4072),
            (86.3, -70.558, 40, 0, 11.2831),
            (83.3, -70.358, 35, 0, 12.3269),
            (71.1, -62.358, -120, 0, 14.3912),
            (83.7, -72.158, 30, 0, 16.8654),
            (-51.9, -85.758, 5, 0, 34.5612),
        ),
    ),
)
_C_S3_BRIDGE = (
    (213.60, -94.03, -107.73, -1.369),
    (215.10, -96.20, -107.95, -1.434),
    (215.90, -97.54, -108.04, -1.523),
    (216.70, -98.71, -107.95, -1.664),
    (218.00, -99.80, -107.87, -1.657),
    (219.00, -101.04, -107.49, -1.718),
    (220.20, -103.03, -107.28, -1.494),
    (221.00, -104.35, -107.26, -1.409),
    (222.00, -106.03, -107.41, -1.384),
    (222.90, -107.56, -107.56, -1.383),
    (224.00, -109.39, -107.75, -1.395),
    (225.00, -111.04, -107.87, -1.379),
    (226.20, -113.07, -108.09, -1.451),
    (227.10, -114.41, -108.19, -1.466),
    (228.00, -115.18, -108.23, -1.495),
    (229.30, -115.95, -108.24, -1.229),
    (230.00, -116.18, -108.39, -1.766),
    (231.00, -117.49, -107.92, -1.759),
    (231.80, -118.59, -107.26, -2.212),
    (232.00, -118.86, -107.08, -2.342),
    (233.80, -119.81, -104.52, -2.865),
    (235.70, -120.13, -100.46, 3.132),
    (237.20, -119.89, -98.05, -3.095),
    (237.30, -119.84, -97.75, -3.050),
    (239.30, -120.06, -94.52, -3.014),
    (239.90, -120.10, -93.53, -3.029),
    (241.10, -120.19, -91.59, -3.074),
    (242.00, -119.96, -90.14, -3.123),
    (242.70, -119.93, -89.02, 3.081),
    (242.90, -119.88, -88.74, 3.054),
    (243.90, -119.48, -87.17, 2.813),
    (245.00, -118.62, -85.60, 2.628),
    (245.90, -117.68, -84.53, 2.506),
    (247.00, -116.48, -83.18, 2.383),
    (247.90, -115.39, -82.21, 2.304),
    (248.70, -114.32, -81.45, 2.192),
    (250.00, -112.44, -80.50, 2.063),
    (251.00, -110.96, -79.90, 2.018),
    (251.80, -109.77, -79.47, 1.991),
    (253.20, -107.59, -78.83, 2.038),
    (254.00, -106.45, -78.25, 2.359),
    (254.30, -105.72, -79.08, 2.486),
    (255.00, -104.95, -78.24, 2.709),
    (256.10, -104.16, -76.62, 2.976),
)


def _replay_c_s3(sup):
    """Feed the logged answers through the reply handler; return the last scores."""
    sup.enable_seed_motion = True
    sup.max_seed_speed = 30.0
    sup.max_seed_latency = 30.0
    sup._odom_bridge_history.extend(_C_S3_BRIDGE)
    sup._odometry_stamps.extend(
        stamp
        for stamp in (round(110.0 + 0.1 * step, 1) for step in range(0, 1470))
        if not 232.6 < stamp < 236.3
    )
    for scan_stamp, rows in _C_S3_ANSWERS:
        candidates = [
            {
                "x": x,
                "y": y,
                "yaw_deg": yaw,
                "score": score,
                "registration_fitness": fit,
            }
            for x, y, yaw, score, fit in rows
        ]
        reply = {
            "scan_stamp_sec": scan_stamp,
            "candidate_age_sec": 5.0,
            "candidates": candidates,
        }

        class _Future:
            def result(self, reply=reply):
                return Trigger.Response(success=True, message=json.dumps(reply))

        sup._on_query_response(_Future())
    # The reset went out 7.2 s after the last answer's scan.
    sup._last_sim_stamp_sec = _C_S3_ANSWERS[-1][0] + 7.2
    return sup._pending_reply


def _candidate(x, y, fitness):
    score = 1.0 - fitness / 6.0 if fitness < 6.0 else 0.0
    return {
        "x": x,
        "y": y,
        "z": 1.0,
        "yaw_deg": 0.0,
        "score": score,
        "registration_fitness": fitness,
    }


def test_near_answer_is_used_only_when_the_map_wide_one_names_no_place():
    clear = [_candidate(500.0, 0.0, 0.3), _candidate(0.0, 0.0, 5.0)]
    aliased = [_candidate(500.0, 0.0, 1.8), _candidate(0.0, 0.0, 2.5)]
    lost = [_candidate(500.0, 0.0, 9.0), _candidate(0.0, 0.0, 9.4)]
    near = [_candidate(10.0, 0.0, 1.0), _candidate(40.0, 0.0, 4.0)]

    def answer(sup, candidates, near_block):
        reply = {
            "scan_stamp_sec": 100.0,
            "candidate_age_sec": 1.0,
            "candidates": candidates,
        }
        if near_block is not None:
            reply["near"] = near_block

        class _Future:
            def result(self):
                return Trigger.Response(success=True, message=json.dumps(reply))

        sup._on_query_response(_Future())
        return max(sup._pending_reply), sup._candidates[0]["x"]

    def block(candidates):
        return {"x": 0.0, "y": 0.0, "radius_m": 100.0, "candidates": candidates}

    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        # As before without a near answer, or when the map-wide one names a place.
        assert answer(sup, aliased, None)[0] == 0.0
        score, x = answer(sup, clear, block(near))
        assert score > 0.9 and x == 500.0
        for map_wide in (aliased, lost):
            score, x = answer(sup, map_wide, block(near))
            assert score > 0.8 and x == 10.0
            assert len(sup._pending_reply) == 1
            # Not good enough, not distinct, or no prior yet: still no answer.
            weak = [_candidate(10.0, 0.0, 3.1)]
            twice = [_candidate(10.0, 0.0, 1.0), _candidate(40.0, 0.0, 1.5)]
            for useless in (
                block(weak),
                block(twice),
                block([]),
                {"error": "no_trusted_pose"},
            ):
                assert answer(sup, map_wide, useless)[0] == 0.0
        # An answer around a withheld map-wide one repeats it: not a second opinion.
        around_wide = {**block(near), "around": "map_wide_answer"}
        assert answer(sup, aliased, around_wide)[0] == 0.0
        # At the place the map-wide answer names, the better fit goes first.
        rough = [_candidate(500.0, 0.0, 1.5), _candidate(0.0, 0.0, 5.0)]
        finer = {**block([_candidate(501.0, 1.0, 0.2)]), "around": "map_wide_answer"}
        score, x = answer(sup, rough, finer)
        assert score > 0.9 and x == 501.0
        assert [c["x"] for c in sup._candidates] == [501.0, 500.0, 0.0]
        for useless in (
            [_candidate(501.0, 1.0, 1.6)],  # no better
            [_candidate(510.0, 0.0, 0.2)],  # another place
        ):
            again = {**block(useless), "around": "map_wide_answer"}
            assert answer(sup, rough, again)[1] == 500.0
        # Koide outdoor_kidnap_a, 167 and 180 s: the map-wide answer stood alone among
        # poor fits, 147-161 m off. What fits near the last trusted pose decides.
        usual = sup.params
        sup.params = dataclasses.replace(usual, min_candidate_score=0.4)
        poor = [_candidate(500.0, 0.0, 2.6), _candidate(0.0, 0.0, 8.9)]
        score, x = answer(sup, poor, block([_candidate(10.0, 0.0, 0.06)]))
        assert score > 0.9 and x == 10.0
        assert answer(sup, poor, block([_candidate(10.0, 0.0, 2.7)]))[0] == 0.0
        assert answer(sup, poor, block([_candidate(10.0, 0.0, 6.0)]))[1] == 500.0
        assert answer(sup, poor, block([]))[1] == 500.0
        # The finer search around the map-wide answer counts for it as well.
        close = {**block([_candidate(10.0, 0.0, 0.3)]), "map_wide_fitness": 0.44}
        assert answer(sup, poor, close)[0] == 0.0
        sup.params = usual
        # The check of a reset compares the localizer with the near answer, too.
        sup.state = rsn.rsp.SupervisorState(name=rsn.rsp.STATE_VERIFYING)
        sup._pose_history.append((100.0, 11.0, 0.0))
        answer(sup, aliased, block(near))
        assert sup._pending_cross_check_mismatch == pytest.approx(1.0)
        sup.near_answer_max_fitness = 0.0
        assert answer(sup, aliased, block(near))[0] == 0.0
        # An answer that names no place confirms none, not even where its top is.
        sup._pose_history.clear()
        sup._pose_history.append((100.0, 500.0, 0.0))
        answer(sup, aliased, None)
        assert sup._pending_cross_check_mismatch == math.inf
        # That a reset is still withheld by the motion gate is no such verdict.
        sup.enable_bbs_shadow_motion_gate = True
        assert answer(sup, clear, None)[0] == 0.0
        assert sup._pending_cross_check_mismatch == pytest.approx(0.0)
        answer(sup, aliased, None)
        assert sup._pending_cross_check_mismatch == math.inf
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_a_failed_check_query_does_not_verify_the_reset():
    class _Failed:
        def result(self):
            return Trigger.Response(
                success=False, message=json.dumps({"error": "no_scan_received"})
            )

    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        now = sup._wall_now_sec()
        sup.state = rsn.rsp.SupervisorState(
            name=rsn.rsp.STATE_VERIFYING, query_issued_sec=now, last_reset_sec=now
        )
        sup._on_query_response(_Failed())
        sup._tick()
        assert sup.state.name == rsn.rsp.STATE_COOLDOWN
        assert rsn.rsp.reset_verification(sup.state)[0] is False
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_an_unverified_reset_says_after_which_scan_it_was_published():
    class _Publisher:
        def publish(self, msg):
            self.values = {kv.key: kv.value for kv in msg.status[0].values}

    def said():
        sup._publish_reset_verification()
        return sup._verification_pub.values

    def aligned(stamp):
        msg = DiagnosticArray()
        msg.header.stamp.sec = stamp
        status = DiagnosticStatus(message="ok")
        status.values = [KeyValue(key="fitness_score", value="0.1")]
        msg.status = [status]
        sup._on_alignment_status(msg)

    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        sup.destroy_publisher(sup._verification_pub)
        sup._verification_pub = _Publisher()
        aligned(100)
        assert "last_scan_before_reset_sec" not in said()
        # Resets of the same episode do not move it: none of them was verified.
        for stamp in (100, 110):
            aligned(stamp)
            sup._publish_initialpose(PoseWithCovarianceStamped())
            sup.state = rsn.rsp.SupervisorState(
                name=rsn.rsp.STATE_VERIFYING, last_reset_sec=1.0
            )
            values = said()
            assert values["verified"] == "false"
            assert float(values["last_scan_before_reset_sec"]) == 100.0
        sup.state = rsn.rsp.SupervisorState()
        assert "last_scan_before_reset_sec" not in said()
        aligned(120)
        sup._publish_initialpose(PoseWithCovarianceStamped())
        sup.state = rsn.rsp.SupervisorState(
            name=rsn.rsp.STATE_VERIFYING, last_reset_sec=1.0
        )
        assert float(said()["last_scan_before_reset_sec"]) == 120.0
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_dropout_waiver_is_bounded_by_the_motion_the_gap_can_hide():
    # The waiver reset the pose onto the last answer, 63 m from the ground truth
    # (fitness 4.05), 18 s after a 3.7 s odometry gap; motion compensation then
    # moved it 61 m more. It can only stand for what the gap hid: 5 m/s over the
    # gap plus the 23 m walked since is 52 m, and the answer is 83 m away.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        assert sup.odometry_dropout_max_speed_mps == 5.0
        scores = _replay_c_s3(sup)
        assert max(scores) == 0.0, f"wrong answer released: {scores}"
        # Had it gone out, the localizer moves it from its scan stamp by odometry.
        assert sup._compensate_seed(-42.9, -74.358) == (-42.9, -74.358)
    finally:
        sup.destroy_node()
        rclpy.shutdown()

    # The same inputs without the bound reproduce the run: the answer is released
    # and, without a bridged pose at its scan, compensated as logged ("sim
    # fix-to-fix 8.60m/s, staleness 7.20s" to -103.61, -86.65).
    rclpy.init(args=["--ros-args", "-p", "odometry_dropout_max_speed_mps:=0.0"])
    sup = rsn.ReinitializationSupervisorNode()
    try:
        scores = _replay_c_s3(sup)
        assert scores[0] == pytest.approx(0.3253)
        sup._odom_bridge_history.clear()
        x, y = sup._compensate_seed(-42.9, -74.358)
        assert (round(x, 2), round(y, 2)) == (-103.61, -86.65)
        assert "8.60m/s, staleness 7.20s" in sup._last_seed_motion_status
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_dropout_waiver_keeps_answers_the_gap_can_explain():
    # Koide outdoor_kidnap_b: carried 46 m while the LIO was out for 20 s. Within
    # the bound, one answer still resets; several gaps add up their reach.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        for step in range(0, 400):
            stamp = round(0.1 * step, 1)
            if 10.0 < stamp < 30.0:
                continue
            x = min(stamp, 10.0) + max(stamp - 30.0, 0.0)
            sup._odom_bridge_history.append((stamp, x, 0.0, 0.0))
            sup._odometry_stamps.append(stamp)
        assert _answer(sup, 35, 45.0, 30.0) == (0.9,), "carried answer withheld"
        bridged = sup._nearest_history_entry(sup._odom_bridge_history, 35.0, 0.5)
        reach = sup._dropout_reach(35.0, bridged)
        # 2 m + 5 m/s x 20 s + the 5 m walked after the gap.
        assert reach[:2] == (10.0, 0.0) and reach[2] == pytest.approx(107.0, abs=0.2)
        # 200 m away is beyond it: the answer waits for a second one.
        assert _answer(sup, 36, 210.0, 0.0) == (0.0,)
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def _status(stamp_sec, ok):
    def kv(key, value):
        item = KeyValue()
        item.key, item.value = key, value
        return item

    status = DiagnosticStatus()
    status.message = "ok" if ok else "fitness_score_over_threshold_rejected"
    status.values = [
        kv("fitness_score", "0.2" if ok else "15.0"),
        kv("reinitialization_requested", "false"),
        kv("recovery_state", "recovering"),
        kv("recovery_action", "accept_measurement" if ok else "reject_measurement"),
    ]
    array = DiagnosticArray()
    array.header.stamp.sec = int(stamp_sec)
    array.header.stamp.nanosec = round((stamp_sec % 1.0) * 1e9)
    array.status = [status]
    return array


SEGMENT_DEFER_ARGS = ["--ros-args", "-p", "odometry_confirmation_mode:=segment_defer"]


def _dropout_supervisor(gap_start, gap_end):
    """Bridge and odom TF at 10 Hz over 0-60 s, both missing inside the gap."""
    sup = rsn.ReinitializationSupervisorNode()
    for step in range(0, 600):
        stamp = 0.1 * step
        if gap_start < stamp < gap_end:
            continue
        sup._odom_bridge_history.append((stamp, 1.0 * stamp, 0.0, 0.0))
        sup._odometry_stamps.append(stamp)
    return sup


def _answer(sup, stamp, x, y):
    summary = {"scan_stamp_sec": float(stamp)}
    candidates = [{"x": x, "y": y, "yaw_deg": 0.0, "score": 0.9}]
    return sup._withhold_unconfirmed_answer(summary, candidates, (0.9,))


def test_segment_defer_confirms_only_across_gapless_odometry():
    # Koide outdoor_hard_02b: RKO dropped frames for a few seconds, and the first
    # answer after the gap reset the pose 128 m away (window_waiver accepts it).
    rclpy.init(args=SEGMENT_DEFER_ARGS)
    sup = _dropout_supervisor(20.0, 23.5)
    try:
        assert sup.segment_confirmation
        assert _answer(sup, 18, 18.0, 30.0) == (0.0,)
        # Agrees with the answer before the gap, but no odometry vouches for it.
        assert _answer(sup, 26, 26.0, 30.0) == (0.0,), "paired across the gap"
        assert _answer(sup, 30, 30.0, 30.0) == (0.9,), "gapless pair withheld"
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_segment_defer_withholds_an_answer_inside_a_dropout():
    rclpy.init(args=SEGMENT_DEFER_ARGS)
    sup = _dropout_supervisor(20.0, 24.0)
    try:
        assert _answer(sup, 22, -70.0, 90.0) == (0.0,), "unguarded answer in the gap"
        # Without any external odometry a single gated answer still resets.
        sup._odom_bridge_history.clear()
        sup._odometry_stamps.clear()
        assert _answer(sup, 22, -70.0, 90.0) == (0.9,)
    finally:
        sup.destroy_node()
        rclpy.shutdown()

    rclpy.init()
    sup = _dropout_supervisor(20.0, 24.0)
    try:
        assert not sup.segment_confirmation
        assert _answer(sup, 22, -70.0, 90.0) == (0.9,), "default mode changed"
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_segment_defer_holds_the_query_while_odometry_is_out(monkeypatch):
    rclpy.init(args=SEGMENT_DEFER_ARGS)
    sup = _dropout_supervisor(20.0, 100.0)
    queries = []
    monkeypatch.setattr(sup, "_issue_query", lambda *_: queries.append(True))
    try:
        sup._requested = True
        sup.state = replace(sup.state, name=rsn.rsp.STATE_AWAIT_QUERY)
        sup._last_sim_stamp_sec = 23.0
        sup._tick()
        assert sup.state.name == rsn.rsp.STATE_AWAIT_QUERY
        assert sup.state.attempts == 0 and not queries, "queried while odometry out"

        # Odometry gone for the whole window: one gated answer is enough again.
        sup._last_sim_stamp_sec = 20.0 + sup.odometry_confirmation_window_sec + 1.0
        assert not sup._odometry_out()
        sup._last_sim_stamp_sec = 23.0
        sup._odometry_stamps.extend(23.0 + 0.1 * step for step in range(0, 10))
        sup._tick()
        assert queries == [True], "query not issued once odometry was back"
        assert sup.state.name == rsn.rsp.STATE_AWAIT_CANDIDATES
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_unknown_odometry_confirmation_mode_is_rejected():
    rclpy.init(args=["--ros-args", "-p", "odometry_confirmation_mode:=segment"])
    try:
        with pytest.raises(ValueError, match="odometry_confirmation_mode"):
            rsn.ReinitializationSupervisorNode()
    finally:
        rclpy.shutdown()


def test_failing_scans_after_odometry_dropout_request_a_query():
    # Koide outdoor_kidnap_b: after the sensor was covered and the robot carried
    # 12 m, one accepted scan restarted the localizer's 30 s request timer, so the
    # pose stayed 12 m off for 40 s.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        sup._odometry_stamps.extend(0.1 * step for step in range(0, 100))
        sup._odometry_stamps.extend(20.0 + 0.1 * step for step in range(0, 300))
        for step in range(0, 30):
            sup._on_alignment_status(_status(25.0 + 0.2 * step, ok=step == 10))
        assert sup._requested_after_odometry_dropout(), "no query after the dropout"

        for step in range(0, 3):
            sup._on_alignment_status(_status(31.0 + 0.2 * step, ok=True))
        assert not sup._requested_after_odometry_dropout(), "stable scans ignored"

        # A give-up ends the dropout's requests until odometry drops out again.
        for step in range(0, 30):
            sup._on_alignment_status(_status(32.0 + 0.2 * step, ok=False))
        assert sup._requested_after_odometry_dropout()
        sup.state = replace(
            sup.state,
            name=rsn.rsp.STATE_COOLDOWN,
            attempts=sup.params.max_attempts,
            cooldown_since_sec=0.0,
        )
        sup._tick()
        assert sup.state.name == rsn.rsp.STATE_EXHAUSTED
        assert not sup._requested_after_odometry_dropout(), "request kept latched"
        sup._odometry_stamps.extend(55.0 + 0.1 * step for step in range(0, 50))
        sup._on_alignment_status(_status(56.0, ok=False))
        assert sup._requested_after_odometry_dropout(), "new dropout ignored"

        sup._odometry_stamps.clear()
        sup._odometry_stamps.extend(0.1 * step for step in range(0, 900))
        for step in range(0, 40):
            sup._on_alignment_status(_status(70.0 + 0.2 * step, ok=False))
        assert not sup._requested_after_odometry_dropout(), (
            "queried while odometry was continuous"
        )
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_walk_skips_lower_candidates_from_other_places():
    # Koide outdoor_kidnap_b: after the correct top (1.4 m) did not settle, the walk
    # reset onto lower-ranked candidates 35 m and 136 m away.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        candidates = [
            {"x": 50.0, "y": -70.0, "yaw_deg": -80.0, "registration_fitness": 0.20},
            {"x": 52.0, "y": -71.0, "yaw_deg": -80.0, "registration_fitness": 0.35},
            {"x": 85.0, "y": -70.0, "yaw_deg": 10.0, "registration_fitness": 1.20},
            {
                "x": -80.0,
                "y": -60.0,
                "yaw_deg": 90.0,
                "registration_fitness": float("inf"),
            },
            {"x": 20.0, "y": 10.0, "yaw_deg": 0.0},
        ]
        scores = sup._restrict_walk_to_distinct_candidates(
            candidates, (0.9, 0.85, 0.8, 0.7, 0.6)
        )
        assert scores == (0.9, 0.85, 0.0, 0.0, 0.6), scores
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_seed_motion_history_uses_one_fix_per_query(monkeypatch):
    # Candidate walking inside one query must not overwrite the previous-query
    # motion sample. Otherwise a wrong walked candidate poisons the next query's
    # velocity estimate and compensation never fires.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        sup.enable_seed_motion = True
        sup.seed_motion_wall_fallback = True
        sup.max_seed_speed = 30.0
        sup.max_seed_latency = 30.0
        sup._prev_fix = (0.0, 0.0, 100.0)
        sup._query_issue_time = 110.0
        sup._current_query_issue_time = 110.0

        monkeypatch.setattr(rsn.time, "monotonic", lambda: 115.0)
        first = sup._compensate_seed(10.0, 0.0, candidate_index=0)
        walked = sup._compensate_seed(99.0, 0.0, candidate_index=1)

        assert first == (15.0, 0.0)
        assert walked == (104.0, 0.0)
        assert sup._prev_fix == (10.0, 0.0, 110.0)

        sup._query_issue_time = 120.0
        sup._current_query_issue_time = 120.0
        monkeypatch.setattr(rsn.time, "monotonic", lambda: 122.0)
        next_query = sup._compensate_seed(20.0, 0.0, candidate_index=0)

        assert next_query == (22.0, 0.0)
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_seed_motion_uses_candidate_age_from_query_reply(monkeypatch):
    # New G2 replies include candidate_age_sec: the seed should be compensated
    # from the scan time, not from the query issue time. This matters when the
    # latest scan was already a little old or a publish happens after response.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        sup.enable_seed_motion = True
        sup.seed_motion_wall_fallback = True
        sup.max_seed_speed = 30.0
        sup.max_seed_latency = 30.0
        sup._prev_fix = (0.0, 0.0, 100.0)
        sup._query_issue_time = 110.0
        sup._current_query_issue_time = 110.0
        sup._current_query_candidate_age_sec = 3.0
        sup._current_query_response_sec = 113.0

        monkeypatch.setattr(rsn.time, "monotonic", lambda: 115.0)
        compensated = sup._compensate_seed(10.0, 0.0, candidate_index=0)

        assert compensated == (15.0, 0.0)
        # The stored fix timestamp is response_time - candidate_age, not the
        # query issue timestamp.
        assert sup._prev_fix == (10.0, 0.0, 110.0)
        assert "candidate age" in sup._last_seed_motion_status
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_bbs_reset_preserves_source_scan_stamp():
    """GLIL uses this stamp to compose the delayed fix with matching odometry."""
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    published = []

    class Publisher:
        def publish(self, message):
            published.append(message)

    try:
        sup.initialpose_pub = Publisher()
        sup._candidates = [{"x": -110.0, "y": 46.0, "yaw_deg": -170.0, "score": 0.7}]
        sup._current_query_scan_stamp_sec = 1693922514.4998405
        sup._publish_reset()

        assert len(published) == 1
        stamp = published[0].header.stamp
        assert stamp.sec == 1693922514
        assert abs(stamp.nanosec - 499840498) <= 1
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_reset_is_seeded_where_the_registration_converged_if_asked():
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    published = []
    candidate = {
        "x": 10.0,
        "y": 20.0,
        "z": 1.0,
        "yaw_deg": -130.0,
        "roll_deg": 0.0,
        "pitch_deg": 0.0,
        "score": 0.9,
        "registration_fitness": 0.2,
        "registration_converged": True,
        "refined": {
            "x": 10.7,
            "y": 20.4,
            "z": 1.2,
            "yaw_deg": -127.5,
            "roll_deg": -3.0,
            "pitch_deg": -1.0,
        },
    }

    class Publisher:
        def publish(self, message):
            published.append(message.pose.pose)

    def seeded():
        sup._publish_reset()
        p, q = published[-1].position, published[-1].orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        angles = (*rsn._roll_pitch_from_quat(q.x, q.y, q.z, q.w), yaw)
        return (p.x, p.y, p.z, *map(math.degrees, angles))

    try:
        sup.initialpose_pub = Publisher()
        sup._candidates = [candidate]
        cell = (10.0, 20.0, 1.0, 0.0, 0.0, -130.0)
        assert seeded() == pytest.approx(cell)
        sup.seed_refined_pose = True
        assert seeded() == pytest.approx((10.7, 20.4, 1.2, -3.0, -1.0, -127.5))
        # The checks go on comparing the cell.
        assert sup._candidates[0]["x"] == 10.0
        # Without a converged registration there is only the cell.
        sup._candidates = [{k: v for k, v in candidate.items() if k != "refined"}]
        assert seeded() == pytest.approx(cell)
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_verified_glil_request_clear_confirms_recovery(monkeypatch):
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        sup.request_clear_confirms_recovery = True
        sup.params = replace(
            sup.params,
            recovery_confirmation_samples=1,
            enable_confirm_cross_check=False,
        )
        sup._requested = False
        sup.state = replace(
            sup.state,
            name=rsn.rsp.STATE_SETTLING,
            attempts=1,
            last_reset_sec=100.0,
            candidate_scores=(0.9,),
            candidate_index=0,
        )
        monkeypatch.setattr(rsn.time, "monotonic", lambda: 101.0)

        sup._tick()

        assert sup.state.name == rsn.rsp.STATE_STANDDOWN
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_no_scan_reply_is_marked_retryable_without_spending_budget():
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()

    class Response:
        success = False
        message = json.dumps({"error": "no_scan_received", "scan_point_count": 0})

    class Future:
        @staticmethod
        def result():
            return Response()

    try:
        sup._query_in_flight = True
        sup._on_query_response(Future())

        assert sup._pending_reply == ()
        assert sup._pending_reply_retryable is True
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_first_query_seed_motion_uses_local_pose_delta(monkeypatch):
    # The first query has no previous BBS fix, but the localizer still publishes
    # /pcl_pose. Use that local pose delta to compensate query latency.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        sup.enable_seed_motion = True
        sup.seed_motion_wall_fallback = True
        sup.max_seed_speed = 3.0
        sup.max_seed_latency = 30.0
        sup._query_issue_time = 100.0
        sup._current_query_issue_time = 100.0
        sup._query_issue_pose = (10.0, 20.0, 100.0)
        sup._query_issue_pose_trusted = True
        sup._stable_tracking = True
        sup._last_pose_x = 11.5
        sup._last_pose_y = 24.0
        sup._last_pose_observed_sec = 102.0

        monkeypatch.setattr(rsn.time, "monotonic", lambda: 102.5)
        compensated = sup._compensate_seed(-109.0, 14.0, candidate_index=0)

        assert compensated == (-107.5, 18.0)
        assert sup._prev_fix == (-109.0, 14.0, 100.0)
        assert sup._current_query_pose_delta == (1.5, 4.0)
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_first_query_seed_motion_falls_back_to_last_pose_velocity(monkeypatch):
    # If tracking is already lost, /pcl_pose may not update during the slow query.
    # Use the last accepted local pose velocity to keep the first seed fresh.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        sup.enable_seed_motion = True
        sup.seed_motion_wall_fallback = True
        sup.max_seed_speed = 3.0
        sup.max_seed_latency = 30.0
        sup._query_issue_time = 100.0
        sup._current_query_issue_time = 100.0
        sup._query_issue_pose = None
        sup._query_issue_velocity = rsn.rsp.SeedVelocity(0.0, 1.2, True)

        monkeypatch.setattr(rsn.time, "monotonic", lambda: 110.0)
        compensated = sup._compensate_seed(-109.0, 14.0, candidate_index=0)

        assert compensated == (-109.0, 26.0)
        assert sup._current_query_pose_delta == (0.0, 12.0)
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_first_query_velocity_fallback_uses_candidate_age(monkeypatch):
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        sup.enable_seed_motion = True
        sup.seed_motion_wall_fallback = True
        sup.max_seed_speed = 3.0
        sup.max_seed_latency = 30.0
        sup._query_issue_time = 100.0
        sup._current_query_issue_time = 100.0
        sup._query_issue_pose = None
        sup._query_issue_velocity = rsn.rsp.SeedVelocity(0.0, 1.2, True)
        sup._current_query_candidate_age_sec = 3.0
        sup._current_query_response_sec = 104.0

        monkeypatch.setattr(rsn.time, "monotonic", lambda: 106.0)
        compensated = sup._compensate_seed(-109.0, 14.0, candidate_index=0)

        assert compensated == (-109.0, 20.0)
        assert sup._current_query_pose_delta == (0.0, 6.0)
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_seed_motion_history_survives_brief_request_drop(monkeypatch):
    # The C++ request line can briefly de-assert after a reset even when the whole
    # episode has not actually recovered. Keep the previous top fix through that
    # transient so the next fresh query can estimate velocity.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        sup._requested = True
        sup._prev_fix = (10.0, 0.0, 100.0)
        sup.state = replace(
            sup.state,
            name=rsn.rsp.STATE_COOLDOWN,
            attempts=1,
            cooldown_since_sec=200.0,
        )

        sup._on_reinit(Bool(data=False))
        assert sup._prev_fix == (10.0, 0.0, 100.0)

        monkeypatch.setattr(rsn.time, "monotonic", lambda: 206.0)
        sup._tick()
        assert sup.state.name == rsn.rsp.STATE_IDLE
        assert sup._prev_fix is None
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_recovery_confirmation_requires_post_reset_fitness(monkeypatch):
    # A low fitness sample observed before /initialpose publication is not recovery
    # evidence for that reset. The node must wait for a fresh alignment_status row.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        sup._requested = True
        sup._fitness = 0.1
        sup._fitness_observed_sec = 99.0
        sup.state = replace(
            sup.state,
            name=rsn.rsp.STATE_SETTLING,
            attempts=1,
            last_reset_sec=100.0,
            candidate_scores=(0.9,),
            candidate_index=0,
        )
        sup.params = replace(sup.params, enable_confirm_cross_check=False)

        monkeypatch.setattr(rsn.time, "monotonic", lambda: 101.0)
        sup._tick()
        assert sup.state.name == rsn.rsp.STATE_SETTLING

        sup._fitness_observed_sec = 101.5
        monkeypatch.setattr(rsn.time, "monotonic", lambda: 102.0)
        sup._tick()
        assert sup.state.name == rsn.rsp.STATE_SETTLING

        sup._fitness_observed_sec = 102.5
        monkeypatch.setattr(rsn.time, "monotonic", lambda: 103.0)
        sup._tick()
        assert sup.state.name == rsn.rsp.STATE_SETTLING

        sup._fitness_observed_sec = 103.5
        monkeypatch.setattr(rsn.time, "monotonic", lambda: 104.0)
        sup._tick()
        assert sup.state.name == rsn.rsp.STATE_STANDDOWN
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def _foreign_initialpose(stamp_sec):
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    msg.header.stamp.sec = stamp_sec
    msg.pose.pose.position.x = -5.03
    msg.pose.pose.position.y = 0.36
    msg.pose.pose.orientation.w = 1.0
    return msg


def test_foreign_initialpose_ends_the_episode_but_its_own_reset_does_not(
    monkeypatch,
):
    # Boreas soak gl3_fast_b: the soak's lap-start /initialpose arrived while the
    # episode cooled down after an unconfirmed reset. The supervisor must end the
    # episode instead of checking the localizer against a scan from before it.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    published = []

    class Publisher:
        def publish(self, message):
            published.append(message)

    try:
        sup.initialpose_pub = Publisher()
        sup._candidates = [{"x": -72.98, "y": -9.06, "yaw_deg": 10.0, "score": 0.9}]
        sup._current_query_scan_stamp_sec = 1630597788.455
        sup._publish_reset()
        assert len(published) == 1
        sup._on_initialpose(published[0])
        assert sup._external_reset_pending is False

        sup._requested = False
        sup.state = replace(
            sup.state,
            name=rsn.rsp.STATE_COOLDOWN,
            attempts=1,
            last_reset_sec=90.0,
            cooldown_since_sec=100.0,
        )
        monkeypatch.setattr(rsn.time, "monotonic", lambda: 102.0)
        sup._tick()
        assert sup.state.name == rsn.rsp.STATE_COOLDOWN

        sup._on_initialpose(_foreign_initialpose(1630597819))
        assert sup._external_reset_pending is True
        monkeypatch.setattr(rsn.time, "monotonic", lambda: 103.0)
        sup._tick()
        assert sup.state.name == rsn.rsp.STATE_IDLE
        assert sup._external_reset_pending is False

        # The cooldown would have ended here and issued the self-clear check.
        monkeypatch.setattr(rsn.time, "monotonic", lambda: 106.0)
        sup._tick()
        assert sup.state.name == rsn.rsp.STATE_IDLE
        assert len(published) == 1
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_supervisor_hears_a_foreign_initialpose_over_ros():
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    other = Node("g3_test_operator")
    pub = other.create_publisher(PoseWithCovarianceStamped, "/initialpose", _REL)
    executor = SingleThreadedExecutor()
    executor.add_node(sup)
    executor.add_node(other)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        sup.state = replace(
            sup.state,
            name=rsn.rsp.STATE_AWAIT_CANDIDATES,
            attempts=1,
            query_issued_sec=time.monotonic(),
        )
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and sup.state.name != rsn.rsp.STATE_IDLE:
            pub.publish(_foreign_initialpose(100))
            time.sleep(0.2)
        assert sup.state.name == rsn.rsp.STATE_IDLE
    finally:
        executor.shutdown()
        sup.destroy_node()
        other.destroy_node()
        rclpy.shutdown()


def test_light_cross_check_confirms_only_a_standing_robot():
    def twist(stamp, speed):
        msg = TwistWithCovarianceStamped()
        msg.header.stamp.sec = int(stamp)
        msg.header.stamp.nanosec = round((stamp % 1.0) * 1e9)
        msg.twist.twist.linear.x = speed
        return msg

    def answer(sup, light, x=10.0, stamp=110.0, success=True, fitness=0.3):
        reply = {
            "scan_stamp_sec": stamp,
            "searched_scan_stamp_sec": 100.0,
            "candidates": [_candidate(x, 0.0, fitness), _candidate(80.0, 0.0, 5.0)],
        }

        class _Future:
            def result(self):
                return Trigger.Response(success=success, message=json.dumps(reply))

        sup._pending_reply = None
        sup._on_query_response(_Future(), light=light)

    class _Ready:
        @staticmethod
        def service_is_ready():
            return True

    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()
    try:
        assert not sup._can_recheck()  # off by default
        sup.recheck_client = _Ready()
        answer(sup, False, stamp=100.0)
        assert sup._searched_scan_stamp_sec == 100.0 and not sup._pending_reply_light
        sup._last_sim_stamp_sec = 110.0
        assert not sup._can_recheck()  # no speed measured
        for i in range(101):
            sup._on_twist(twist(100.0 + 0.1 * i, 0.01))
        assert sup._can_recheck()

        sup.state = rsn.rsp.SupervisorState(name=rsn.rsp.STATE_VERIFYING)
        sup._pose_history.append((110.0, 10.4, 0.0))
        answer(sup, True)
        assert sup._pending_reply_light
        assert sup._pending_cross_check_mismatch == pytest.approx(0.4)
        assert sup._searched_scan_stamp_sec == 100.0  # not a search
        # A poor fit may be the same mistake twice: the search has to say.
        answer(sup, True, fitness=0.6)
        assert sup._pending_cross_check_mismatch == math.inf
        answer(sup, False, fitness=0.6)
        assert sup._pending_cross_check_mismatch == pytest.approx(0.4)
        sup._searched_scan_stamp_sec = 100.0
        answer(sup, True, x=60.0)
        assert sup._pending_cross_check_mismatch == pytest.approx(49.6)
        answer(sup, True, success=False)
        assert sup._pending_reply == () and sup._pending_reply_light

        # It set off before the scan of the reply was taken.
        for i in range(1, 21):
            sup._on_twist(twist(110.0 + 0.1 * i, 1.0))
        sup._last_sim_stamp_sec = 112.0
        assert not sup._can_recheck()
        sup._pose_history.append((112.0, 10.4, 0.0))
        answer(sup, True, stamp=112.0)
        assert sup._pending_cross_check_mismatch == math.inf

        # A late one is not taken for the answer of a search.
        sup.state = rsn.rsp.SupervisorState(name=rsn.rsp.STATE_AWAIT_CANDIDATES)
        answer(sup, True)
        assert sup._pending_reply is None
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_check_ignores_poses_from_before_the_stamps_went_back():
    # A looped bag: the first pass had the right pose at the stamp of the check.
    rclpy.init()
    sup = rsn.ReinitializationSupervisorNode()

    def scan(stamp, x):
        pose = _foreign_initialpose(stamp)
        pose.pose.pose.position.x = x
        sup._on_pose(pose)
        status = DiagnosticArray()
        status.header.stamp.sec = stamp
        sup._on_alignment_status(status)

    answer = {"candidates": [], "scan_stamp_sec": 100.0}
    fix = {"x": 100.0, "y": 0.0, "score": 0.9}
    try:
        for stamp in range(90, 130):
            scan(stamp, float(stamp))
        for stamp in range(95, 101):
            scan(stamp, stamp + 60.0)  # the second pass, after a wrong reset
        assert sup._cross_check_mismatch_m(answer, fix) > 50.0
        # The motion history of the old time is gone too, and stays monotonic.
        assert sup._last_sim_stamp_sec == 100.0
        assert [p[0] for p in sup._pose_history] == [96.0, 97.0, 98.0, 99.0, 100.0]
    finally:
        sup.destroy_node()
        rclpy.shutdown()


def test_startup_search_goes_on_after_the_stamps_went_back(tmp_path):
    import startup_initialization_node as startup
    from sensor_msgs.msg import PointCloud2

    map_path = tmp_path / "map.pcd"
    map_path.write_bytes(b"map")
    rclpy.init(args=["--ros-args", "-p", f"map_path:={map_path}"])
    node = startup.StartupInitializationNode()
    try:
        node.tf_buffer = None
        node.last_query_scan_stamp_sec = 500.0
        cloud = PointCloud2()
        cloud.header.stamp.sec = 100
        node._on_cloud(cloud)
        assert node.last_query_scan_stamp_sec is None
    finally:
        node.destroy_node()
        rclpy.shutdown()
