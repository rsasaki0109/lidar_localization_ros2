#!/usr/bin/env python3
"""G3 guarded automatic reinitialization node.

Closes the global-localization recovery loop: it watches the localization
component's `/reinitialization_requested` signal (raised by the C++ recovery
supervisor when tracking is judged lost) and, behind the safety guards in
``reinitialization_supervisor_policy``, queries the G2 global-localization
service and republishes `/initialpose` to reseed tracking.

All of the *decision* logic -- when to query, when it is safe to publish a reset,
when to give up -- lives in the ROS-free policy module and is regression-tested in
``test/test_reinitialization_supervisor_policy.py``. This node is only the I/O
shell: subscribe, call the service, publish, and feed observations to the policy.

Opt-in only, exactly like the G2 node: it is never part of the default launch and
publishes nothing until `/reinitialization_requested` is asserted and every guard
in the policy is satisfied.

Wiring::

    /reinitialization_requested (std_msgs/Bool)      --in-->  supervisor
    /alignment_status (diagnostic_msgs/DiagnosticArray) --in--> supervisor (fitness)
    odom_bridge_pose (geometry_msgs/PoseWithCovarianceStamped) --in--> supervisor (opt-in)
    <query_service> (std_srvs/Trigger)               <--call-- supervisor
    /initialpose (geometry_msgs/PoseWithCovarianceStamped) <-pub- supervisor
"""

import contextlib
import csv
import functools
import json
import math
import time
from collections import deque
from pathlib import Path

import localization_safety_gate_policy as gate_policy
import localization_status_model
import quickstart_model
import rclpy
import reinitialization_supervisor_policy as rsp
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

_ACCEPT_MEASUREMENT_ACTIONS = frozenset(
    {
        "accept_measurement",
        "accept_measurement_with_warning",
        "accept_measurement_after_recovery",
    }
)
_ACCEPT_TRACKING_STATES = frozenset(
    {
        "tracking",
        "degraded",
        "recovering",
    }
)
_ODOMETRY_CONFIRMATION_MODES = ("window_waiver", "segment_defer")


def _roll_pitch_from_quat(x: float, y: float, z: float, w: float):
    """Extract (roll, pitch) from a quaternion (yaw is taken from the candidate)."""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    return roll, pitch


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _quat_from_rpy(roll: float, pitch: float, yaw: float):
    """Quaternion (x, y, z, w) from roll/pitch/yaw (ZYX convention)."""
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    w = cr * cp * cy + sr * sp * sy
    return x, y, z, w


class ReinitializationSupervisorNode(Node):
    def __init__(self) -> None:
        super().__init__("reinitialization_supervisor_node")

        self.declare_parameter("reinitialization_topic", "/reinitialization_requested")
        self.declare_parameter("alignment_status_topic", "/alignment_status")
        self.declare_parameter("initialpose_topic", "/initialpose")
        self.declare_parameter("query_service", "/global_localization_node/query")
        self.declare_parameter("global_frame_id", "map")
        self.declare_parameter("tick_period_sec", 0.5)
        # Where the "<node>: reset verification" status goes (every tick), for the
        # safety gate's hold_until_reset_verified. "" publishes none.
        self.declare_parameter("reset_verification_topic", "/diagnostics")
        # Localizer pose output, used to carry z / roll / pitch onto a 2D candidate.
        self.declare_parameter("pose_topic", "/pcl_pose")
        # Fallback z if no pose has been observed yet (e.g. a cold kidnapped start).
        self.declare_parameter("reset_default_z_m", 0.0)
        self.declare_parameter("prefer_reset_default_z_m", False)
        # Initial-pose covariance to advertise on a reset (diagonal x, y, yaw).
        self.declare_parameter("reset_position_std_m", 0.5)
        self.declare_parameter("reset_yaw_std_rad", 0.25)
        # Guard policy parameters (see reinitialization_supervisor_policy).
        self.declare_parameter("request_debounce_sec", 1.0)
        self.declare_parameter("min_seconds_between_attempts", 5.0)
        self.declare_parameter("max_attempts", 3)
        self.declare_parameter("min_candidate_score", 0.6)
        self.declare_parameter("query_timeout_sec", 10.0)
        self.declare_parameter("settle_timeout_sec", 8.0)
        self.declare_parameter("recovery_fitness_threshold", 1.5)
        self.declare_parameter("recovery_confirmation_samples", 3)
        self.declare_parameter("request_clear_confirms_recovery", False)
        self.declare_parameter("max_walk_candidates", 4)
        self.declare_parameter("max_walk_answer_age_sec", 0.0)
        self.declare_parameter("confirm_cross_check", True)
        self.declare_parameter("cross_check_mismatch_m", 5.0)
        self.declare_parameter("cross_check_ambiguous_retries", 0)
        # While the robot stands, check a reset by registering the candidates of the
        # last answer with the newest scan instead of searching again. The speed on
        # twist_topic says whether it stood; a check that does not confirm is
        # followed by the search.
        self.declare_parameter("light_cross_check", False)
        self.declare_parameter("light_cross_check_max_travel_m", 0.5)
        # It tries only the places the last search named, so a wrong one can pass
        # twice. Above this registration fitness, the search has to confirm it.
        self.declare_parameter("light_cross_check_max_fitness", 0.5)
        self.declare_parameter("recheck_service", "/global_localization_node/recheck")
        self.declare_parameter("twist_topic", "/twist")
        self.declare_parameter("standdown_rearm_sec", 0.0)
        # Before publishing any BBS reset, require successive BBS fixes to
        # describe the same relative SE(2) motion as the odom bridge. This is a
        # shadow gate: withheld fixes never touch /initialpose or public TF.
        self.declare_parameter("enable_bbs_shadow_motion_gate", False)
        # Same distinctiveness gate as startup: an aliased area scores several
        # similar, mediocre poses, and walking them resets onto a wrong place.
        self.declare_parameter("max_registration_fitness_ratio", 0.5)
        self.declare_parameter("registration_alternative_min_separation_m", 5.0)
        # Seed the reset where G2's registration of the candidate converged (its
        # "refined" pose, with roll and pitch) instead of the search cell, level: the
        # candidate's fitness is that pose's, and the localizer may not get there from
        # the cell. Ranking and the checks still use the cell.
        self.declare_parameter("seed_refined_pose", False)
        # G2's answer around the last trusted pose (near_search_radius_m there) is used
        # when the map-wide one names no place, up to this registration fitness; it has
        # not been compared with the rest of the map, hence below G2's own gate. 0 = never.
        self.declare_parameter("near_answer_max_fitness", 3.0)
        # While the odometry bridge holds a pose, one G2 answer is not enough to
        # reset it: the answer must agree with an earlier one moved forward by the
        # bridged motion (the startup consensus, applied to recovery).
        self.declare_parameter("require_odometry_confirmation", True)
        self.declare_parameter("odometry_confirmation_window_sec", 120.0)
        # Odometry that dropped out (e.g. a LIO front end blinded by a cover) cannot
        # vouch for motion across the gap; a robot carried away then needs a single
        # gated answer to recover, as before confirmation existed.
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("odometry_max_gap_sec", 2.0)
        # The waiver covers only the motion the odometry missed: an answer farther
        # from the bridged pose before the gaps than these many m/s over the gaps
        # (plus the bridged motion between and after them) still needs a second
        # answer. 0 waives without a bound, as before. A sensor carried while
        # covered (Koide outdoor_kidnap) moved at up to 2.5 m/s.
        self.declare_parameter("odometry_dropout_max_speed_mps", 5.0)
        # After such a dropout the bridged pose may be far off while the localizer
        # keeps rejecting scans; its own request needs 30 s without an accepted scan,
        # and one lucky accept restarts that. Query once scans have failed this long.
        self.declare_parameter("query_after_odometry_dropout_sec", 5.0)
        # How answers are confirmed around a dropout. "window_waiver" accepts one
        # gated answer as above. "segment_defer" (experimental, opt-in) pairs answers
        # only across odometry without a gap, withholds an answer whose scan falls
        # inside a dropout, and holds G2 queries while odometry is out; after
        # odometry_confirmation_window_sec without odometry, one gated answer is
        # enough again. See experiments/odometry_dropout_confirmation.
        self.declare_parameter("odometry_confirmation_mode", "window_waiver")
        self.declare_parameter("bbs_shadow_required_samples", 2)
        self.declare_parameter("bbs_shadow_max_translation_mismatch_m", 5.0)
        self.declare_parameter("bbs_shadow_max_yaw_mismatch_deg", 20.0)
        self.declare_parameter("bbs_shadow_bridge_stamp_tolerance_sec", 2.0)
        # Odom bridge (see reinitialization_supervisor_policy): a candidate built
        # from the C++ recovery supervisor's odom_bridge_pose topic, which -- with
        # enable_map_odom_tf's frozen map -> odom rebroadcast and an external LIO
        # front end's continuous odom -> base_link (e.g. GLIM) -- carries
        # map -> odom(last accepted) x odom -> base_link(now). Published on a
        # plain topic rather than read back off /tf: a separate process's TF
        # listener was found not to reliably receive this node's /tf in testing.
        # Opt-in; off by default because it needs that external front end.
        self.declare_parameter("use_odom_bridge_candidate", False)
        self.declare_parameter("odom_bridge_pose_topic", "/odom_bridge_pose")
        self.declare_parameter("odom_bridge_max_attempts", 1)
        self.declare_parameter("odom_bridge_max_age_sec", 2.0)
        self.declare_parameter("odom_bridge_position_std_m", 0.3)
        self.declare_parameter("odom_bridge_yaw_std_rad", 0.1)
        # Seed motion compensation: forward-extrapolate a candidate by the measured
        # query->publish latency so it lands where the moving vehicle is *now*, not
        # where it was when the (slow) BBS query was issued. Off by default; the
        # velocity is inferred from successive query fixes (see the policy module's
        # seed-motion section). max_seed_speed_mps rejects an implausible estimate
        # (a wrong perceptual-aliasing candidate); max_seed_latency_sec clamps how
        # far the first-order extrapolation is trusted.
        self.declare_parameter("enable_seed_motion_compensation", False)
        self.declare_parameter("max_seed_speed_mps", 30.0)
        self.declare_parameter("max_seed_latency_sec", 30.0)
        self.declare_parameter("seed_velocity_max_age_sec", 60.0)
        self.declare_parameter("seed_motion_wall_fallback", False)
        self.declare_parameter("seed_motion_skip_registration_fitness_threshold", 1.0)
        self.declare_parameter("event_log_csv", "")
        # Hold (no query, settle clock frozen) while the localizer's runtime
        # watchdog reports an input fault; "" turns the hold off.
        self.declare_parameter("health_topic", "/diagnostics")
        self.declare_parameter("health_localizer_name", "lidar_localization")
        self.declare_parameter("health_hold_tasks", "cloud input,processing")
        self.declare_parameter("health_timeout_sec", 3.0)

        self.params = rsp.SupervisorParams(
            request_debounce_sec=float(
                self.get_parameter("request_debounce_sec").value
            ),
            min_seconds_between_attempts=float(
                self.get_parameter("min_seconds_between_attempts").value
            ),
            max_attempts=int(self.get_parameter("max_attempts").value),
            min_candidate_score=float(self.get_parameter("min_candidate_score").value),
            query_timeout_sec=float(self.get_parameter("query_timeout_sec").value),
            settle_timeout_sec=float(self.get_parameter("settle_timeout_sec").value),
            recovery_fitness_threshold=float(
                self.get_parameter("recovery_fitness_threshold").value
            ),
            recovery_confirmation_samples=int(
                self.get_parameter("recovery_confirmation_samples").value
            ),
            max_walk_candidates=int(self.get_parameter("max_walk_candidates").value),
            max_walk_answer_age_sec=float(
                self.get_parameter("max_walk_answer_age_sec").value
            ),
            enable_confirm_cross_check=bool(
                self.get_parameter("confirm_cross_check").value
            ),
            cross_check_mismatch_m=float(
                self.get_parameter("cross_check_mismatch_m").value
            ),
            cross_check_ambiguous_retries=int(
                self.get_parameter("cross_check_ambiguous_retries").value
            ),
            standdown_rearm_sec=float(self.get_parameter("standdown_rearm_sec").value),
            use_odom_bridge_candidate=bool(
                self.get_parameter("use_odom_bridge_candidate").value
            ),
            odom_bridge_max_attempts=int(
                self.get_parameter("odom_bridge_max_attempts").value
            ),
        )
        self.state = rsp.initial_state()

        self.global_frame_id = self.get_parameter("global_frame_id").value
        self.use_odom_bridge_candidate = self.params.use_odom_bridge_candidate
        self.odom_bridge_max_age_sec = float(
            self.get_parameter("odom_bridge_max_age_sec").value
        )
        self.odom_bridge_position_std = float(
            self.get_parameter("odom_bridge_position_std_m").value
        )
        self.odom_bridge_yaw_std = float(
            self.get_parameter("odom_bridge_yaw_std_rad").value
        )
        self.registration_params = quickstart_model.StartupParams(
            max_registration_fitness_ratio=float(
                self.get_parameter("max_registration_fitness_ratio").value
            ),
            registration_alternative_min_separation_m=float(
                self.get_parameter("registration_alternative_min_separation_m").value
            ),
        )
        self.seed_refined_pose = bool(self.get_parameter("seed_refined_pose").value)
        self.near_answer_max_fitness = float(
            self.get_parameter("near_answer_max_fitness").value
        )
        self.enable_bbs_shadow_motion_gate = bool(
            self.get_parameter("enable_bbs_shadow_motion_gate").value
        )
        self.require_odometry_confirmation = bool(
            self.get_parameter("require_odometry_confirmation").value
        )
        self.odometry_confirmation_window_sec = float(
            self.get_parameter("odometry_confirmation_window_sec").value
        )
        # (scan stamp, map pose relative to the bridged pose, bridged pose, gated)
        self._confirmation_anchors = deque(maxlen=5)
        self.odom_frame = str(self.get_parameter("odom_frame_id").value)
        self.odometry_max_gap_sec = float(
            self.get_parameter("odometry_max_gap_sec").value
        )
        self._odometry_stamps = deque()
        self.odometry_dropout_max_speed_mps = float(
            self.get_parameter("odometry_dropout_max_speed_mps").value
        )
        self.query_after_odometry_dropout_sec = float(
            self.get_parameter("query_after_odometry_dropout_sec").value
        )
        self.odometry_confirmation_mode = str(
            self.get_parameter("odometry_confirmation_mode").value
        )
        if self.odometry_confirmation_mode not in _ODOMETRY_CONFIRMATION_MODES:
            raise ValueError(
                "odometry_confirmation_mode must be one of "
                f"{', '.join(_ODOMETRY_CONFIRMATION_MODES)}, "
                f"not {self.odometry_confirmation_mode!r}"
            )
        self.segment_confirmation = (
            self.require_odometry_confirmation
            and self.odometry_confirmation_mode == "segment_defer"
        )
        self._unstable_since_sec = None
        self._stable_samples = 0
        # Start of the odometry gap whose episode gave up: that gap requests no more.
        self._given_up_gap_start_sec = None
        self.bbs_shadow_required_samples = max(
            2, int(self.get_parameter("bbs_shadow_required_samples").value)
        )
        self.bbs_shadow_max_translation_mismatch = float(
            self.get_parameter("bbs_shadow_max_translation_mismatch_m").value
        )
        self.bbs_shadow_max_yaw_mismatch_deg = float(
            self.get_parameter("bbs_shadow_max_yaw_mismatch_deg").value
        )
        self.bbs_shadow_bridge_stamp_tolerance_sec = float(
            self.get_parameter("bbs_shadow_bridge_stamp_tolerance_sec").value
        )
        # Latest odom_bridge_pose message and the wall time it was received, for
        # the freshness check in _odom_bridge_status. None while none has arrived
        # yet (or use_odom_bridge_candidate is off).
        self._odom_bridge_pose_msg = None
        self._odom_bridge_pose_received_sec = None
        self._odom_bridge_history = deque()
        self._bbs_shadow_gate = rsp.BbsShadowMotionGate(
            self.bbs_shadow_required_samples,
            self.bbs_shadow_max_translation_mismatch,
            self.bbs_shadow_max_yaw_mismatch_deg,
        )
        self.position_std = float(self.get_parameter("reset_position_std_m").value)
        self.request_clear_confirms_recovery = bool(
            self.get_parameter("request_clear_confirms_recovery").value
        )
        self.yaw_std = float(self.get_parameter("reset_yaw_std_rad").value)
        self.reset_default_z = float(self.get_parameter("reset_default_z_m").value)
        self.prefer_reset_default_z = bool(
            self.get_parameter("prefer_reset_default_z_m").value
        )
        self.enable_seed_motion = bool(
            self.get_parameter("enable_seed_motion_compensation").value
        )
        self.max_seed_speed = float(self.get_parameter("max_seed_speed_mps").value)
        self.max_seed_latency = float(self.get_parameter("max_seed_latency_sec").value)
        self.seed_velocity_max_age = float(
            self.get_parameter("seed_velocity_max_age_sec").value
        )
        self.seed_motion_wall_fallback = bool(
            self.get_parameter("seed_motion_wall_fallback").value
        )
        self.seed_motion_skip_registration_fitness = float(
            self.get_parameter("seed_motion_skip_registration_fitness_threshold").value
        )
        event_log_csv = (
            self.get_parameter("event_log_csv").get_parameter_value().string_value
        )
        self._event_log_csv = Path(event_log_csv) if event_log_csv else None
        self._stable_window_count = 0
        self._awaiting_stable_window = False
        self._stable_window_logged = False
        if self._event_log_csv is not None:
            self._event_log_csv.parent.mkdir(parents=True, exist_ok=True)
            with self._event_log_csv.open("w", newline="", encoding="utf-8") as handle:
                csv.writer(handle).writerow(["stamp_sec", "event"])

        # Latest observed signals.
        self._requested = False
        self._fitness = None
        self._fitness_observed_sec = None
        self._stable_tracking = None
        # Latest z / roll / pitch from the localizer pose. A G2 candidate is 2D
        # (x, y, yaw, z=0); on an outdoor map the true z can be tens of metres from
        # zero, which seeds the reset outside the registration z-basin and the lock
        # never takes. The vehicle's height and attitude drift slowly even while xy
        # tracking is lost, so the most recent pose's z / roll / pitch are a good
        # carry-over -- we override only x / y / yaw from the candidate.
        self._last_pose_z = None
        self._last_pose_x = None
        self._last_pose_y = None
        self._last_pose_observed_sec = None
        self._seed_velocity_tracker = rsp.TrustedSeedVelocityTracker(
            self.max_seed_speed
        )
        self._last_pose_roll = 0.0
        self._last_pose_pitch = 0.0
        # One-shot service reply delivered to the policy once: a tuple of ranked
        # candidate scores (high-to-low), or () for a reply that carried no usable
        # candidate. None means no reply is pending this tick.
        self._pending_reply = None
        self._pending_reply_retryable = False
        self._query_in_flight = False
        # Ranked candidate poses from the most recent query reply, indexed by the
        # policy's candidate_index when it asks for a publish (the ranked-candidate
        # walk -- see reinitialization_supervisor_policy).
        self._candidates = []
        # Seed motion compensation bookkeeping: the monotonic time the in-flight
        # query was issued (a proxy for its fix's scan time), and the previously
        # published query's top fix (x, y, issue_time) used to infer map velocity.
        # Candidate walking inside one query must not clobber this history: every
        # candidate in that list came from the same scan time, so the first
        # candidate of each new query is the representative motion sample.
        self._query_issue_time = None
        self._query_issue_pose = None
        self._query_issue_pose_trusted = False
        self._query_issue_velocity = rsp.SeedVelocity()
        self._prev_fix = None
        self._last_sim_stamp_sec = None
        self._prev_sim_fix = None
        self._sim_fix_velocity = rsp.SeedVelocity()
        self._current_query_velocity = rsp.SeedVelocity()
        self._current_query_pose_delta = None
        self._current_query_issue_time = None
        self._current_query_candidate_age_sec = None
        self._current_query_scan_stamp_sec = None
        self._current_query_response_sec = None
        self._last_seed_motion_status = "disabled"
        # Bag-clock pose history for post-confirm cross-check mismatch (pruned in
        # _on_pose). Sim fix-to-fix velocity history is separate and preserved
        # across episode boundaries by _clear_wall_seed_motion_history.
        self._pose_history = deque()
        self._pending_cross_check_mismatch = None
        # light_cross_check: whether the reply waiting for the policy is one, the scan
        # of the last search and how far the robot drove.
        self._pending_reply_light = False
        self._searched_scan_stamp_sec = None
        # The scan of the last answer, and the one whose answer confirmed a recovery.
        self._answered_scan_sec = None
        self._confirmed_scan_sec = None
        self._travel = rsp.TravelLog()
        self.light_cross_check = bool(self.get_parameter("light_cross_check").value)
        self.light_cross_check_max_travel = float(
            self.get_parameter("light_cross_check_max_travel_m").value
        )
        self.light_cross_check_max_fitness = float(
            self.get_parameter("light_cross_check_max_fitness").value
        )
        # Resets this node published, to tell them from someone else's
        # /initialpose; one the localizer would admit ends the episode.
        self._own_initialposes = deque(maxlen=32)
        # The last scan the localizer reported, and the one before the first reset
        # that is not verified yet: poses after it are not to be trusted.
        self._last_aligned_scan_sec = None
        self._last_scan_before_reset_sec = None
        self._external_reset_pending = False
        self._input_health = None
        self._input_holding = False
        health_topic = str(self.get_parameter("health_topic").value).strip()
        if health_topic:
            self._input_health = gate_policy.SafetyGatePolicy(
                gate_policy.input_health_params(
                    self.get_parameter("health_hold_tasks").value,
                    float(self.get_parameter("health_timeout_sec").value),
                    str(self.get_parameter("health_localizer_name").value),
                )
            )

        reliable = QoSProfile(depth=1)
        reliable.reliability = ReliabilityPolicy.RELIABLE
        pose_qos = QoSProfile(depth=10)
        pose_qos.reliability = ReliabilityPolicy.RELIABLE
        pose_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        if (
            self.use_odom_bridge_candidate
            or self.enable_bbs_shadow_motion_gate
            or self.require_odometry_confirmation
        ):
            # Subscribe only when the bridge is consumed as a candidate, as the
            # relative-motion reference for shadow BBS, or to confirm answers.
            self.create_subscription(
                PoseWithCovarianceStamped,
                self.get_parameter("odom_bridge_pose_topic").value,
                self._on_odom_bridge_pose,
                pose_qos,
            )

        if self.require_odometry_confirmation:
            self.create_subscription(TFMessage, "/tf", self._on_tf, 100)

        self.create_subscription(
            Bool,
            self.get_parameter("reinitialization_topic").value,
            self._on_reinit,
            reliable,
        )
        self.create_subscription(
            DiagnosticArray,
            self.get_parameter("alignment_status_topic").value,
            self._on_alignment_status,
            10,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            self.get_parameter("pose_topic").value,
            self._on_pose,
            pose_qos,
        )
        self.initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            self.get_parameter("initialpose_topic").value,
            reliable,
        )
        # The localizer subscribes with the system default QoS; match it so an
        # operator's (e.g. RViz) reset reaches this node whenever it reaches the
        # localizer.
        self.create_subscription(
            PoseWithCovarianceStamped,
            self.get_parameter("initialpose_topic").value,
            self._on_initialpose,
            10,
        )
        self.query_client = self.create_client(
            Trigger, self.get_parameter("query_service").value
        )
        self.recheck_client = None
        if self.light_cross_check:
            self.recheck_client = self.create_client(
                Trigger, self.get_parameter("recheck_service").value
            )
            self.create_subscription(
                TwistWithCovarianceStamped,
                self.get_parameter("twist_topic").value,
                self._on_twist,
                qos_profile_sensor_data,
            )
        if self._input_health is not None:
            self.create_subscription(DiagnosticArray, health_topic, self._on_health, 50)

        self.create_timer(
            float(self.get_parameter("tick_period_sec").value), self._tick
        )
        verification_topic = str(
            self.get_parameter("reset_verification_topic").value
        ).strip()
        self._verification_pub = None
        if verification_topic:
            self._verification_pub = self.create_publisher(
                DiagnosticArray, verification_topic, 10
            )
            self.create_timer(
                float(self.get_parameter("tick_period_sec").value),
                self._publish_reset_verification,
            )
        self.get_logger().info(
            f"reinitialization supervisor ready (opt-in); guards={self.params}"
        )
        self.get_logger().info(
            f"seed motion compensation: enabled={self.enable_seed_motion} max_speed_mps={self.max_seed_speed:.2f} max_latency_sec={self.max_seed_latency:.2f} "
            f"velocity_max_age_sec={self.seed_velocity_max_age:.2f} wall_fallback={self.seed_motion_wall_fallback} skip_registration_fitness<={self.seed_motion_skip_registration_fitness:.2f} "
            "(sim fix-to-fix on bag clock preferred when available)"
        )
        if self.segment_confirmation:
            self.get_logger().info(
                "odometry confirmation: segment_defer (experimental); answers pair "
                "only across gapless odometry, and G2 queries wait while it is out"
            )
        elif self.odometry_confirmation_mode != "window_waiver":
            self.get_logger().warn(
                f"odometry_confirmation_mode={self.odometry_confirmation_mode} has no "
                "effect without require_odometry_confirmation"
            )
        if self.prefer_reset_default_z:
            self.get_logger().info(
                f"seed z: using reset_default_z_m={self.reset_default_z:.3f} (prefer_reset_default_z_m=true)"
            )
        if self.use_odom_bridge_candidate:
            self.get_logger().info(
                "odom bridge: enabled, tried before every BBS query; "
                "topic=%s max_attempts=%d max_age_sec=%.2f "
                "position_std_m=%.2f yaw_std_rad=%.2f"
                % (
                    self.get_parameter("odom_bridge_pose_topic").value,
                    self.params.odom_bridge_max_attempts,
                    self.odom_bridge_max_age_sec,
                    self.odom_bridge_position_std,
                    self.odom_bridge_yaw_std,
                )
            )
        if self.enable_bbs_shadow_motion_gate:
            self.get_logger().info(
                "BBS shadow motion gate: required_samples=%d translation<=%.2fm "
                "yaw<=%.1fdeg bridge_stamp_tolerance<=%.2fs"
                % (
                    self.bbs_shadow_required_samples,
                    self.bbs_shadow_max_translation_mismatch,
                    self.bbs_shadow_max_yaw_mismatch_deg,
                    self.bbs_shadow_bridge_stamp_tolerance_sec,
                )
            )

    # --- subscriptions -------------------------------------------------------

    def _on_reinit(self, msg: Bool) -> None:
        requested = bool(msg.data)
        if requested and not self._requested:
            self._bbs_shadow_gate.reset()
        self._requested = requested

    def _on_health(self, msg: DiagnosticArray) -> None:
        now = time.monotonic()
        for status in msg.status:
            self._input_health.update(
                now,
                status.name,
                localization_status_model.diagnostic_level(status.level),
                status.message,
            )

    def _inputs_healthy(self):
        """True/False from the localizer's watchdog; None before any health."""
        health = self._input_health
        if health is None or health.last_health_sec is None:
            return None
        decision = health.evaluate(time.monotonic())
        # Log transitions only: the reason text carries a changing age.
        if not decision.allowed and not self._input_holding:
            self.get_logger().warning(
                f"localizer input fault ({decision.reason}); holding "
                "reinitialization until it clears"
            )
        elif decision.allowed and self._input_holding:
            self.get_logger().info("localizer inputs healthy again")
        self._input_holding = not decision.allowed
        return decision.allowed

    def _publish_reset_verification(self) -> None:
        verified, why = rsp.reset_verification(self.state)
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        status = DiagnosticStatus()
        status.name = f"{self.get_name()}: reset verification"
        status.hardware_id = f"{self.get_namespace().rstrip('/')}/{self.get_name()}"
        status.level = DiagnosticStatus.OK if verified else DiagnosticStatus.ERROR
        status.message = why
        status.values = [
            KeyValue(key="verified", value=str(verified).lower()),
            KeyValue(key="state", value=self.state.name),
        ]
        if verified:
            self._last_scan_before_reset_sec = None
        elif self._last_scan_before_reset_sec is not None:
            status.values.append(
                KeyValue(
                    key="last_scan_before_reset_sec",
                    value=f"{self._last_scan_before_reset_sec:.9f}",
                )
            )
        array.status = [status]
        self._verification_pub.publish(array)

    def _wall_now_sec(self) -> float:
        """Wall clock for supervisor policy timing and G2 query latency."""
        return time.monotonic()

    @staticmethod
    def _stamp_to_sec(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _update_last_sim_stamp(self, stamp) -> None:
        sec = self._stamp_to_sec(stamp)
        if self._last_sim_stamp_sec is None or sec > self._last_sim_stamp_sec:
            self._last_sim_stamp_sec = sec

    def _forget_old_stamps(self) -> None:
        """The scan stamps went back (a looped bag, a clock set back).

        Kept, a pose of the old time would be taken for the one at a new stamp: the
        cross-check compared a wrong reset with the first pass of a loop and confirmed it.
        Told by the scans of /alignment_status, not by /pcl_pose, which answers a reset
        with the stamp of an older scan.
        """
        self.get_logger().warning("scan stamps went back; dropping the stamped history")
        self._last_sim_stamp_sec = None
        self._pose_history.clear()
        self._odom_bridge_history.clear()
        self._odom_bridge_pose_msg = None
        self._odometry_stamps.clear()
        self._confirmation_anchors.clear()
        self._bbs_shadow_gate.reset()
        self._prev_sim_fix = None
        self._sim_fix_velocity = rsp.SeedVelocity()
        self._searched_scan_stamp_sec = None
        self._confirmed_scan_sec = None
        self._unstable_since_sec = None
        self._given_up_gap_start_sec = None

    def _on_alignment_status(self, msg: DiagnosticArray) -> None:
        scan_sec = self._stamp_to_sec(msg.header.stamp)
        if (
            self._last_aligned_scan_sec is not None
            and scan_sec < self._last_aligned_scan_sec - 1.0
        ):
            self._forget_old_stamps()
        self._update_last_sim_stamp(msg.header.stamp)
        self._last_aligned_scan_sec = scan_sec
        for status in msg.status:
            values = {kv.key: kv.value for kv in status.values}
            if "fitness_score" not in values:
                continue
            try:
                self._fitness = float(values["fitness_score"])
                self._fitness_observed_sec = self._wall_now_sec()
                reinit_requested = (
                    str(values.get("reinitialization_requested", "")).lower() == "true"
                )
                recovery_state = str(values.get("recovery_state", ""))
                recovery_action = str(values.get("recovery_action", ""))
                if (
                    recovery_state
                    or recovery_action
                    or "reinitialization_requested" in values
                ):
                    self._stable_tracking = (
                        status.message == "ok"
                        and recovery_state in _ACCEPT_TRACKING_STATES
                        and recovery_action in _ACCEPT_MEASUREMENT_ACTIONS
                        and not reinit_requested
                    )
                else:
                    self._stable_tracking = status.message == "ok"
            except ValueError:
                pass
            self._update_unstable_since(self._stamp_to_sec(msg.header.stamp))
            return

    def _update_unstable_since(self, stamp_sec: float) -> None:
        """Track since when scans fail; a few stable samples in a row end it."""
        if self._stable_tracking:
            self._stable_samples += 1
            if self._stable_samples >= self.params.recovery_confirmation_samples:
                self._unstable_since_sec = None
            return
        self._stable_samples = 0
        if self._unstable_since_sec is None:
            self._unstable_since_sec = stamp_sec

    def _requested_after_odometry_dropout(self) -> bool:
        """True while scans have failed for a while after odometry dropped out."""
        if (
            self.query_after_odometry_dropout_sec <= 0.0
            or self._unstable_since_sec is None
            or self._last_sim_stamp_sec is None
            or not self._odometry_stamps
        ):
            return False
        now = self._last_sim_stamp_sec
        if now - self._unstable_since_sec < self.query_after_odometry_dropout_sec:
            return False
        gap_start = self._last_odometry_gap_start(now)
        if gap_start is None or gap_start == self._given_up_gap_start_sec:
            return False
        self.get_logger().info(
            f"scans failing for {now - self._unstable_since_sec:.0f} s after odometry "
            "dropped out; querying G2 without the localizer's request",
            throttle_duration_sec=10.0,
        )
        return True

    def _pose_velocity_trusted(self) -> bool:
        return bool(self._stable_tracking) and self.state.name in (
            rsp.STATE_IDLE,
            rsp.STATE_STANDDOWN,
        )

    def _on_pose(self, msg: PoseWithCovarianceStamped) -> None:
        sim_stamp_sec = self._stamp_to_sec(msg.header.stamp)
        self._update_last_sim_stamp(msg.header.stamp)
        p = msg.pose.pose
        observed_sec = self._wall_now_sec()
        self._seed_velocity_tracker.observe(
            float(p.position.x),
            float(p.position.y),
            observed_sec,
            self._pose_velocity_trusted(),
        )
        self._last_pose_x = float(p.position.x)
        self._last_pose_y = float(p.position.y)
        self._last_pose_z = float(p.position.z)
        self._last_pose_observed_sec = observed_sec
        self._last_pose_roll, self._last_pose_pitch = _roll_pitch_from_quat(
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w
        )
        self._pose_history.append(
            (sim_stamp_sec, float(p.position.x), float(p.position.y))
        )
        while (
            len(self._pose_history) > 1
            and self._pose_history[-1][0] - self._pose_history[0][0] > 180.0
        ):
            self._pose_history.popleft()

    @staticmethod
    def _initialpose_key(msg: PoseWithCovarianceStamped):
        p = msg.pose.pose
        return (
            msg.header.stamp.sec,
            msg.header.stamp.nanosec,
            p.position.x,
            p.position.y,
            p.position.z,
            p.orientation.x,
            p.orientation.y,
            p.orientation.z,
            p.orientation.w,
        )

    def _publish_initialpose(self, msg: PoseWithCovarianceStamped) -> None:
        self._own_initialposes.append(self._initialpose_key(msg))
        if self._last_scan_before_reset_sec is None:
            self._last_scan_before_reset_sec = self._last_aligned_scan_sec
        self.initialpose_pub.publish(msg)

    def _on_initialpose(self, msg: PoseWithCovarianceStamped) -> None:
        """Note an /initialpose this node did not publish, if the localizer takes it.

        Mirrors the localizer's admission (frame and finite pose): an admitted
        reset is authoritative there, so it supersedes the episode here.
        """
        key = self._initialpose_key(msg)
        if key in self._own_initialposes:
            return
        if msg.header.frame_id != self.global_frame_id or not all(
            math.isfinite(v) for v in key[2:]
        ):
            return
        self.get_logger().info(
            "external /initialpose to (%.2f, %.2f) stamped %d.%09d"
            % (key[2], key[3], key[0], key[1])
        )
        self._external_reset_pending = True

    def _on_odom_bridge_pose(self, msg: PoseWithCovarianceStamped) -> None:
        """Latest map -> odom(last accepted) x odom -> base_link(now) pose.

        Published by the C++ recovery supervisor (publishOdomBridgePose) only
        while both halves are available -- a stale/missing chain (external
        front end down, or no accepted match has ever happened) simply stops
        this topic, which _odom_bridge_status's freshness check below catches.
        """
        if self._odom_bridge_pose_msg is None:
            self.get_logger().info(
                "odom bridge: first odom_bridge_pose received (stamp=%d.%09d)"
                % (msg.header.stamp.sec, msg.header.stamp.nanosec)
            )
        self._odom_bridge_pose_msg = msg
        self._odom_bridge_pose_received_sec = self._wall_now_sec()
        self._update_last_sim_stamp(msg.header.stamp)
        p = msg.pose.pose
        stamp_sec = self._stamp_to_sec(msg.header.stamp)
        self._odom_bridge_history.append(
            (
                stamp_sec,
                float(p.position.x),
                float(p.position.y),
                _yaw_from_quat(
                    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w
                ),
            )
        )
        while (
            len(self._odom_bridge_history) > 1
            and self._odom_bridge_history[-1][0] - self._odom_bridge_history[0][0]
            > 300.0
        ):
            self._odom_bridge_history.popleft()

    def _odom_bridge_status(self):
        """Return the current odom-bridge pose, or None if unavailable/stale."""
        if not self.use_odom_bridge_candidate or self._odom_bridge_pose_msg is None:
            return None
        stamp_sec = self._stamp_to_sec(self._odom_bridge_pose_msg.header.stamp)
        if (
            self._last_sim_stamp_sec is not None
            and self._last_sim_stamp_sec - stamp_sec > self.odom_bridge_max_age_sec
        ):
            # Newer sim-clock traffic has arrived (e.g. /alignment_status) since
            # this pose, but no fresher odom_bridge_pose -- the front end stalled.
            self.get_logger().warn(
                f"odom bridge: pose stale (age {self._last_sim_stamp_sec - stamp_sec:.2f}s > {self.odom_bridge_max_age_sec:.2f}s)",
                throttle_duration_sec=5.0,
            )
            return None
        return self._odom_bridge_pose_msg

    # --- main loop -----------------------------------------------------------

    def _tick(self) -> None:
        now = self._wall_now_sec()
        candidate_scores = None
        retryable_empty_reply = False
        cross_check_mismatch_m = None
        cross_check_light = False
        if self._pending_reply is not None:
            cross_check_light = self._pending_reply_light
            candidate_scores = self._pending_reply
            retryable_empty_reply = self._pending_reply_retryable
            cross_check_mismatch_m = self._pending_cross_check_mismatch
            self._pending_reply = None
            self._pending_reply_retryable = False
            self._pending_cross_check_mismatch = None
        best_fitness = self._fitness
        stable_tracking = self._stable_tracking
        if (
            self.request_clear_confirms_recovery
            and self.state.name == rsp.STATE_SETTLING
            and not self._requested
        ):
            # GLIL only clears its latched request after its own independent
            # three-frame scan-to-prior-map verification has activated a new
            # map-state epoch. Treat that stronger signal as recovery evidence.
            best_fitness = 0.0
            stable_tracking = True
            self._fitness_observed_sec = now
        if (
            self.state.name == rsp.STATE_SETTLING
            and self.state.last_reset_sec is not None
            and (
                self._fitness_observed_sec is None
                or self._fitness_observed_sec <= self.state.last_reset_sec
            )
        ):
            # Recovery evidence must be observed after the reset was published.
            # Otherwise a low fitness sample from before the reset can produce a
            # false recovery_confirmed while the localizer has not consumed the
            # /initialpose yet.
            best_fitness = None
            stable_tracking = None

        odom_bridge_pose = self._odom_bridge_status()

        obs = rsp.SupervisorObservation(
            now_sec=now,
            reinitialization_requested=(
                self._requested or self._requested_after_odometry_dropout()
            ),
            candidate_scores=candidate_scores,
            retryable_empty_reply=retryable_empty_reply,
            best_fitness=best_fitness,
            fitness_observed_sec=self._fitness_observed_sec,
            stable_tracking=stable_tracking,
            cross_check_mismatch_m=cross_check_mismatch_m,
            cross_check_light=cross_check_light,
            odometry_dropped_out=self._odometry_dropped_out_since_confirmation(),
            odom_bridge_available=odom_bridge_pose is not None,
            external_reset=self._external_reset_pending,
            inputs_healthy=self._inputs_healthy(),
        )
        self._external_reset_pending = False
        decision = rsp.decide(self.params, self.state, obs)
        if decision.reason == "query_issued" and self._odometry_out():
            # segment_defer: an answer from now could not be confirmed, so keep the
            # attempt for when odometry is back (the decision is not applied).
            self.get_logger().info(
                "odometry is out; holding the G2 query until it is back",
                throttle_duration_sec=10.0,
            )
            return
        if (
            decision.state.name == rsp.STATE_EXHAUSTED
            and self.state.name != rsp.STATE_EXHAUSTED
            and self._last_sim_stamp_sec is not None
        ):
            # Scans keep failing after a give-up, so the dropout request would
            # hold the episode latched; leave it to the localizer's own request.
            self._given_up_gap_start_sec = self._last_odometry_gap_start(
                self._last_sim_stamp_sec
            )
        self.state = decision.state

        if decision.reason in (
            "recovery_confirmed",
            "request_cleared",
            "standdown_cleared",
            "exhausted_cleared",
            "external_reset",
        ):
            self._clear_wall_seed_motion_history()

        if decision.reason == "recovery_confirmed":
            self._confirmed_scan_sec = self._answered_scan_sec
            self._awaiting_stable_window = True
            self._stable_window_count = 0
            self._stable_window_logged = False
            self._log_event(decision.reason)
        elif decision.reason in (
            "reset_published",
            "next_candidate",
            "recovery_failed_exhausted",
            "attempts_exhausted",
            "query_timeout",
            "weak_candidate_rejected",
            "recovery_unconfirmed",
            "stale_answer_requery",
            "standdown_cleared",
            "standdown_rearmed",
            "confirm_cross_check_query",
            "self_clear_cross_check_query",
            "exhausted_cross_check_query",
            "cross_check_mismatch",
            "cross_check_no_answer",
            "cross_check_timeout",
            "cross_check_retry_query",
            "cross_check_full_query",
            "cross_check_reseed",
            "odom_bridge_reset_published",
            "odom_bridge_unconfirmed",
            "external_reset",
        ):
            self._log_event(decision.reason)

        self._update_stable_window_tracking()

        if decision.action == rsp.ACTION_QUERY:
            light = (
                decision.reason == "confirm_cross_check_query" and self._can_recheck()
            )
            if light:
                self._log_event("light_cross_check_query")
            self._issue_query(light)
        elif decision.action == rsp.ACTION_PUBLISH_RESET:
            if decision.candidate_source == "odom_bridge":
                self._publish_odom_bridge_reset()
            else:
                self._publish_reset(decision.candidate_index)
        elif decision.action == rsp.ACTION_GIVE_UP:
            self.get_logger().error(
                "reinitialization gave up (%s) after %d attempt(s); operator "
                "intervention needed" % (decision.reason, self.state.attempts)
            )

        if decision.reason not in (
            "tracking",
            "inputs_unhealthy_hold",
            "settling",
            "cooldown",
            "standdown",
            "exhausted",
            "awaiting_candidates",
        ):
            self.get_logger().info(
                f"supervisor: {decision.action} -> {self.state.name} ({decision.reason})"
            )

    def _log_event(self, event_name: str) -> None:
        if self._event_log_csv is None:
            return
        with self._event_log_csv.open("a", newline="", encoding="utf-8") as handle:
            csv.writer(handle).writerow([f"{time.time():.6f}", event_name])

    def _update_stable_window_tracking(self) -> None:
        if not self._awaiting_stable_window or self._stable_window_logged:
            return
        if self._requested or self._stable_tracking is not True:
            self._stable_window_count = 0
            return
        self._stable_window_count += 1
        if self._stable_window_count >= self.params.recovery_confirmation_samples:
            self._log_event("stable_recovered_request_window")
            self._stable_window_logged = True
            self._awaiting_stable_window = False

    def _clear_wall_seed_motion_history(self) -> None:
        # The sim fix-to-fix history is grounded in bag-clock scan stamps from G2
        # fixes and is independent of localizer state, so it must survive
        # request_cleared/episode boundaries; estimate_sim_fix_velocity's max_dt
        # bound and estimate_pose_delta_from_sim_fix's staleness clamp already
        # guard against stale reuse.
        self._prev_fix = None
        self._current_query_velocity = rsp.SeedVelocity()
        self._current_query_pose_delta = None
        self._current_query_issue_time = None
        self._current_query_candidate_age_sec = None
        self._current_query_scan_stamp_sec = None
        self._current_query_response_sec = None

    def _reset_failed_query_state(self, *, retryable: bool = False) -> None:
        """Shared reset for an empty or unparseable query reply.

        The empty tuple in _pending_reply still reaches the policy so the
        failed attempt is counted. _prev_sim_fix is kept: the next good reply
        can still pair with the fix from before the failure.
        """
        self._candidates = []
        self._current_query_candidate_age_sec = None
        self._current_query_scan_stamp_sec = None
        self._current_query_response_sec = None
        self._sim_fix_velocity = rsp.SeedVelocity()
        self._pending_reply = ()
        self._pending_reply_retryable = retryable

    def _on_twist(self, msg: TwistWithCovarianceStamped) -> None:
        v = msg.twist.twist.linear
        self._travel.add(
            self._stamp_to_sec(msg.header.stamp), math.hypot(v.x, math.hypot(v.y, v.z))
        )

    def _stood(self, from_sec, to_sec) -> bool:
        """Whether the robot is known to have stood between two stamps."""
        if from_sec is None or to_sec is None:
            return False
        travelled = self._travel.travelled(from_sec, to_sec)
        return travelled is not None and travelled <= self.light_cross_check_max_travel

    def _can_recheck(self) -> bool:
        return (
            self.recheck_client is not None
            and self.recheck_client.service_is_ready()
            and self._stood(self._searched_scan_stamp_sec, self._last_sim_stamp_sec)
        )

    def _issue_query(self, light: bool = False) -> None:
        client = self.recheck_client if light else self.query_client
        if not client.service_is_ready():
            self.get_logger().warn("query service not available; will retry")
            return
        future = client.call_async(Trigger.Request())
        future.add_done_callback(
            functools.partial(self._on_query_response, light=light)
        )
        self._query_in_flight = True
        # The candidate this query returns is a fix of the scan available now, so
        # stamp the issue time for the query->publish latency used in compensation.
        self._query_issue_time = self._wall_now_sec()
        self._query_issue_pose_trusted = self._pose_velocity_trusted()
        if (
            self._last_pose_x is not None
            and self._last_pose_y is not None
            and self._last_pose_observed_sec is not None
            and self._query_issue_time - self._last_pose_observed_sec
            <= self.max_seed_latency
        ):
            self._query_issue_pose = (
                self._last_pose_x,
                self._last_pose_y,
                self._last_pose_observed_sec,
            )
        else:
            self._query_issue_pose = None
        self._query_issue_velocity = self._seed_velocity_tracker.velocity_at(
            self._query_issue_time, self.seed_velocity_max_age
        )

    def _on_query_response(self, future, light: bool = False) -> None:
        self._query_in_flight = False
        if light and self.state.name != rsp.STATE_VERIFYING:
            return  # Too late for its check, and it is no search.
        self._pending_reply_light = light
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001 - log and let the policy time out
            self.get_logger().warn(f"query call failed: {exc}")
            return
        if not response.success:
            self.get_logger().info(f"query returned no candidate: {response.message}")
            try:
                failure = json.loads(response.message)
            except (json.JSONDecodeError, TypeError):
                failure = {}
            # G2 can be ready before its cloud subscription has delivered the
            # first (large) PointCloud2. That is not a failed localization query
            # and must not consume max_attempts.
            retryable = (
                failure.get("error") == "no_scan_received"
                or failure.get("scan_point_count") == 0
            )
            self._reset_failed_query_state(retryable=retryable)
            return
        try:
            summary = json.loads(response.message)
            candidates = summary.get("candidates")
            if not candidates:
                # Back-compat with a G2 that only reports the single "top" candidate.
                candidates = [summary["top"]]
            scores = tuple(float(c["score"]) for c in candidates)
            candidate_age_sec = self._parse_nonnegative_float(
                summary.get("candidate_age_sec")
            )
            scan_stamp_sec = self._parse_nonnegative_float(
                summary.get("scan_stamp_sec")
            )
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().warn(f"could not parse query reply: {exc}")
            self._reset_failed_query_state()
            return
        self._answered_scan_sec = scan_stamp_sec
        if self.enable_bbs_shadow_motion_gate:
            scores = self._apply_bbs_shadow_motion_gate(summary, candidates, scores)
        # A verify reply reseeds and walks on a mismatch, so it is gated the same way.
        aliased = self._answer_is_aliased(candidates)
        if aliased:
            scores = tuple(0.0 for _ in scores)
        candidates, scores = self._near_answer_if_needed(summary, candidates, scores)
        # It confirms a reset only if it names a place: the top of similar places is
        # near a wrong reset as easily as near a right one.
        named = candidates[0] if candidates and (not aliased or any(scores)) else None
        scores = self._restrict_walk_to_distinct_candidates(candidates, scores)
        if self.state.name != rsp.STATE_VERIFYING:
            scores = self._withhold_unconfirmed_answer(summary, candidates, scores)
        self._candidates = candidates
        self._pending_reply = scores
        self._pending_reply_retryable = False
        if light:
            # Only a check: the last search stays the fix that the seed motion uses.
            stood = self._stood(
                self._parse_nonnegative_float(summary.get("searched_scan_stamp_sec")),
                scan_stamp_sec,
            )
            fitness = named.get("registration_fitness") if named else None
            fits = (
                fitness is not None
                and float(fitness) <= self.light_cross_check_max_fitness
                and scores[0] > 0.0
            )
            self._pending_cross_check_mismatch = (
                self._cross_check_mismatch_m(summary, named)
                if stood and fits
                else math.inf
            )
            return
        self._searched_scan_stamp_sec = scan_stamp_sec
        self._current_query_velocity = rsp.SeedVelocity()
        self._current_query_issue_time = self._query_issue_time
        self._current_query_candidate_age_sec = candidate_age_sec
        self._current_query_scan_stamp_sec = scan_stamp_sec
        self._current_query_response_sec = self._wall_now_sec()
        self._update_sim_fix_velocity_from_query(candidates, summary)
        if self.state.name == rsp.STATE_VERIFYING:
            # The verify fix above also becomes the second sim fix-to-fix sample,
            # so a later reset after cross_check_mismatch gets motion compensation.
            self._pending_cross_check_mismatch = self._cross_check_mismatch_m(
                summary, named
            )

    def _restrict_walk_to_distinct_candidates(self, candidates, scores):
        """Keep walk candidates near the top, or distinct on their own registration.

        A lower-ranked candidate at another place registered worse than the top, so
        walking to it after the top failed to settle resets onto an aliased place.
        """
        params = self.registration_params
        restricted = list(scores)
        top = candidates[0] if candidates else None
        for index in range(1, min(len(candidates), len(scores))):
            candidate = candidates[index]
            fitness = candidate.get("registration_fitness")
            if fitness is None or top is None:
                continue
            separation = math.hypot(
                float(candidate["x"]) - float(top["x"]),
                float(candidate["y"]) - float(top["y"]),
            )
            if separation < params.registration_alternative_min_separation_m:
                continue
            alternative = quickstart_model.alternative_registration_fitness(
                candidates, params.registration_alternative_min_separation_m, index
            )
            if not math.isfinite(
                float(fitness)
            ) or quickstart_model.registration_ambiguous(
                params, float(fitness), alternative
            ):
                restricted[index] = 0.0
        return tuple(restricted)

    def _near_answer_if_needed(self, summary, candidates, scores):
        """Use the finer G2 search around a place, where the map-wide answer falls short.

        If the map-wide answer names no place, the one near the last trusted pose
        stands in for it, and also if it fits clearly better than the named place. If
        neither fits clearly better, the answer is withheld. A better fit from the
        search around the named place goes first.
        """
        near = summary.get("near") or {}
        named = any(score >= self.params.min_candidate_score for score in scores)
        if (
            named
            and self.near_answer_max_fitness > 0.0
            and near.get("around", "trusted_pose") == "trusted_pose"
            and self._near_answer_competes(near, candidates[0])
        ):
            near_top = near["candidates"][0]
            if not self._named_near_answer(near, candidates):
                self.get_logger().info(
                    "G2 answer withheld: registration fitness "
                    f"{float(candidates[0]['registration_fitness']):.3f} at the "
                    "map-wide place, "
                    f"{float(near_top['registration_fitness']):.3f} near the last "
                    "trusted pose: neither is clearly better"
                )
                return candidates, tuple(0.0 for _ in scores)
            self.get_logger().info(
                "the G2 answer near the last trusted pose fits clearly better than the "
                f"map-wide one: ({float(near_top['x']):.2f}, "
                f"{float(near_top['y']):.2f}) registration fitness "
                f"{float(near_top['registration_fitness']):.3f} instead of "
                f"{float(candidates[0]['registration_fitness']):.3f}"
            )
            return [near_top], (float(near_top["score"]),)
        top = quickstart_model.distinct_near_answer(
            near.get("candidates") or [],
            self.registration_params,
            self.near_answer_max_fitness,
        )
        if top is None or float(top["score"]) < self.params.min_candidate_score:
            return candidates, scores
        fitness = float(top["registration_fitness"])
        found = (
            f"({float(top['x']):.2f}, {float(top['y']):.2f}) registration fitness "
            f"{fitness:.3f}"
        )
        if named:
            wide = candidates[0]
            apart = math.hypot(
                float(top["x"]) - float(wide["x"]), float(top["y"]) - float(wide["y"])
            )
            wide_fitness = wide.get("registration_fitness")
            if (
                apart
                > self.registration_params.registration_alternative_min_separation_m
                or wide_fitness is None
                or fitness >= float(wide_fitness)
            ):
                return candidates, scores
            self.get_logger().info(
                f"the finer search around the map-wide G2 answer fits better: {found} "
                f"instead of {float(wide_fitness):.3f}"
            )
            return [top, *candidates], (float(top["score"]), *scores)
        # Around an answer that was withheld, the search only finds the same again.
        if near.get("around", "trusted_pose") != "trusted_pose":
            return candidates, scores
        self.get_logger().info(
            "the map-wide G2 answer names no place; using the one within "
            f"{float(near.get('radius_m', 0.0)):.0f} m of the last trusted pose: {found}"
        )
        return [top], (float(top["score"]),)

    def _near_answer_competes(self, near, wide) -> bool:
        """Whether another place near the trusted pose fits about as well as WIDE."""
        fitness = wide.get("registration_fitness")
        found = near.get("candidates") or []
        if fitness is None:
            return False
        alternative = quickstart_model.alternative_registration_fitness(
            [wide, *found],
            self.registration_params.registration_alternative_min_separation_m,
        )
        return quickstart_model.registration_ambiguous(
            self.registration_params, float(fitness), alternative
        )

    def _named_near_answer(self, near, candidates) -> bool:
        """Whether the top near the trusted pose fits clearly better than all others."""
        top = quickstart_model.distinct_near_answer(
            [*near["candidates"], *candidates],
            self.registration_params,
            self.near_answer_max_fitness,
        )
        if top is None or float(top["score"]) < self.params.min_candidate_score:
            return False
        # The finer search around the map-wide place, if G2 made one.
        wide_fitness = near.get("map_wide_fitness")
        return wide_fitness is None or not quickstart_model.registration_ambiguous(
            self.registration_params,
            float(top["registration_fitness"]),
            float(wide_fitness),
        )

    def _answer_is_aliased(self, candidates) -> bool:
        """Whether the top does not register clearly better than another place."""
        top = candidates[0].get("registration_fitness") if candidates else None
        alternative = quickstart_model.alternative_registration_fitness(
            candidates,
            self.registration_params.registration_alternative_min_separation_m,
        )
        if top is None or not quickstart_model.registration_ambiguous(
            self.registration_params, float(top), alternative
        ):
            return False
        self.get_logger().info(
            "aliased G2 answer withheld: top registration fitness "
            f"{float(top):.3f} is not <= "
            f"{self.registration_params.max_registration_fitness_ratio:.2f} x "
            f"{alternative:.3f} elsewhere"
        )
        return True

    def _on_tf(self, msg: TFMessage) -> None:
        for transform in msg.transforms:
            if transform.header.frame_id != self.odom_frame:
                continue
            self._odometry_stamps.append(self._stamp_to_sec(transform.header.stamp))
        while (
            len(self._odometry_stamps) > 1
            and self._odometry_stamps[-1] - self._odometry_stamps[0]
            > self.odometry_confirmation_window_sec + self.odometry_max_gap_sec
        ):
            self._odometry_stamps.popleft()

    def _last_odometry_gap_start(self, stamp_sec: float):
        """Last odom stamp before the latest dropout in the window, if any."""
        stamps = [s for s in self._odometry_stamps if s <= stamp_sec]
        if not stamps:
            return None
        if stamp_sec - stamps[-1] > self.odometry_max_gap_sec:
            return stamps[-1]
        for earlier, later in reversed(list(zip(stamps, stamps[1:]))):
            if later - earlier > self.odometry_max_gap_sec:
                return earlier
        return None

    def _odometry_dropped_out_since_confirmation(self) -> bool:
        """Whether a dropout in the window ended after the scan that confirmed a reset."""
        if self._last_sim_stamp_sec is None:
            return False
        start = self._last_odometry_gap_start(self._last_sim_stamp_sec)
        confirmed = self._confirmed_scan_sec
        if start is None or confirmed is None:
            return start is not None
        # The confirming scan can precede the dropout by little or a lot.
        return start + self.odometry_max_gap_sec > confirmed

    def _odometry_continuous(self, stamp_sec: float) -> bool:
        """True when odom TF arrived without dropouts over the confirmation window."""
        start = stamp_sec - self.odometry_confirmation_window_sec
        stamps = [s for s in self._odometry_stamps if start <= s <= stamp_sec]
        if not stamps or stamp_sec - stamps[-1] > self.odometry_max_gap_sec:
            return False
        return all(
            later - earlier <= self.odometry_max_gap_sec
            for earlier, later in zip(stamps, stamps[1:])
        )

    def _odometry_continuous_between(self, start_sec: float, end_sec: float) -> bool:
        """True when odom TF arrived without dropouts from one answer to another."""
        stamps = sorted(
            s
            for s in self._odometry_stamps
            if start_sec - self.odometry_max_gap_sec <= s <= end_sec
        )
        if (
            not stamps
            or stamps[0] > start_sec
            or end_sec - stamps[-1] > self.odometry_max_gap_sec
        ):
            return False
        return all(
            later - earlier <= self.odometry_max_gap_sec
            for earlier, later in zip(stamps, stamps[1:])
        )

    def _dropout_reach(self, stamp_sec, bridged):
        """Where an answer can be if the odometry gaps are all that went wrong.

        Returns (x, y, reach_m): the bridged position before the first gap in the
        window, and how far from it the answer may lie. The odometry missed at
        most odometry_dropout_max_speed_mps over each gap; between and after the
        gaps it measured the motion, though maybe turned by a yaw it missed,
        which keeps the length of each stretch. None means no bound: the bound is
        off, or a gap is open or has no bridged pose at its edges.
        """
        speed = self.odometry_dropout_max_speed_mps
        if speed <= 0.0 or bridged is None:
            return None
        start = stamp_sec - self.odometry_confirmation_window_sec
        stamps = sorted(s for s in self._odometry_stamps if start <= s <= stamp_sec)
        if not stamps or stamp_sec - stamps[-1] > self.odometry_max_gap_sec:
            return None
        gaps = [
            (earlier, later)
            for earlier, later in zip(stamps, stamps[1:])
            if later - earlier > self.odometry_max_gap_sec
        ]
        if not gaps:
            return None
        history = sorted(self._odom_bridge_history)
        origin = None
        previous = None
        reach = self.registration_params.global_consensus_translation_m
        for gap_start, gap_end in gaps:
            before = next(
                (
                    e
                    for e in reversed(history)
                    if gap_start - self.odometry_max_gap_sec <= e[0] <= gap_start
                ),
                None,
            )
            after = next(
                (
                    e
                    for e in history
                    if gap_end <= e[0] <= gap_end + self.odometry_max_gap_sec
                ),
                None,
            )
            if before is None or after is None:
                return None
            if origin is None:
                origin = before
            else:
                reach += math.hypot(before[1] - previous[1], before[2] - previous[2])
            reach += speed * (after[0] - before[0])
            previous = after
        reach += math.hypot(bridged[1] - previous[1], bridged[2] - previous[2])
        return origin[1], origin[2], reach

    def _reset_carried_by_odometry(self) -> bool:
        """The localizer anchors the reset at its scan stamp and moves it by odometry.

        A reset is stamped with its query's scan. With an odom bridge pose at that
        stamp, the localizer composes map -> odom there, so the odometry already
        carries the reset to now; extrapolating the seed as well counts the
        motion twice.
        """
        stamp = self._current_query_scan_stamp_sec
        return (
            stamp is not None
            and self._nearest_history_entry(self._odom_bridge_history, stamp, 0.5)
            is not None
        )

    def _odometry_out(self, stamp_sec=None) -> bool:
        """segment_defer: odom TF seen within the window has stopped for a while."""
        if stamp_sec is None:
            stamp_sec = self._last_sim_stamp_sec
        if not self.segment_confirmation or stamp_sec is None:
            return False
        last = max((s for s in self._odometry_stamps if s <= stamp_sec), default=None)
        return (
            last is not None
            and self.odometry_max_gap_sec
            < stamp_sec - last
            <= self.odometry_confirmation_window_sec
        )

    def _withhold_unconfirmed_answer(self, summary, candidates, scores):
        """Withhold an answer until another answer agrees after bridged motion."""
        if not self.require_odometry_confirmation or not candidates:
            return scores
        stamp = self._parse_nonnegative_float(summary.get("scan_stamp_sec"))
        bridge = (
            None
            if stamp is None
            else self._nearest_history_entry(self._odom_bridge_history, stamp, 0.5)
        )
        if bridge is None:
            if (
                self.segment_confirmation
                and stamp is not None
                and any(
                    0.0 <= stamp - entry[0] <= self.odometry_confirmation_window_sec
                    for entry in self._odom_bridge_history
                )
            ):
                self.get_logger().info(
                    "G2 answer withheld: its scan is inside an odometry dropout"
                )
                return tuple(0.0 for _ in scores)
            return scores
        if not self.segment_confirmation and not self._odometry_continuous(stamp):
            top = candidates[0]
            reach = self._dropout_reach(stamp, bridge)
            distance = (
                None
                if reach is None
                else math.hypot(float(top["x"]) - reach[0], float(top["y"]) - reach[1])
            )
            if distance is None or distance <= reach[2]:
                self.get_logger().info(
                    "odometry dropped out within "
                    f"{self.odometry_confirmation_window_sec:.0f} s; not waiting for a "
                    "second G2 answer",
                    throttle_duration_sec=10.0,
                )
                self._confirmation_anchors.clear()
                return scores
            self.get_logger().info(
                "odometry dropped out within "
                f"{self.odometry_confirmation_window_sec:.0f} s, but the answer is "
                f"{distance:.0f} m from the bridged pose before the gap, beyond the "
                f"{reach[2]:.0f} m the gaps (at "
                f"{self.odometry_dropout_max_speed_mps:.1f} m/s) and the bridged "
                "motion since can explain; waiting for a second G2 answer"
            )
        bridged = bridge[1:4]
        top = candidates[0]
        pose = (float(top["x"]), float(top["y"]), math.radians(float(top["yaw_deg"])))
        gated = any(score > 0.0 for score in scores)
        params = self.registration_params
        agrees = False
        for (
            prev_stamp,
            prev_offset,
            prev_bridged,
            prev_gated,
        ) in self._confirmation_anchors:
            if not (
                prev_stamp < stamp - 1.0e-9
                and stamp - prev_stamp <= self.odometry_confirmation_window_sec
            ):
                continue
            if self.segment_confirmation and not self._odometry_continuous_between(
                prev_stamp, stamp
            ):
                # Bridged motion across a dropout says nothing about the motion.
                continue
            predicted = quickstart_model.apply_planar_motion(prev_offset, bridged)
            travelled = math.hypot(
                bridged[0] - prev_bridged[0], bridged[1] - prev_bridged[1]
            )
            tolerance = (
                params.global_consensus_translation_m
                + params.global_consensus_translation_per_odom_m * travelled
            )
            yaw_error = abs(
                math.atan2(
                    math.sin(pose[2] - predicted[2]), math.cos(pose[2] - predicted[2])
                )
            )
            if (
                math.hypot(pose[0] - predicted[0], pose[1] - predicted[1]) <= tolerance
                and math.degrees(yaw_error) <= params.global_consensus_yaw_deg
                and (gated or prev_gated)
            ):
                agrees = True
                break
        if not any(a[0] >= stamp - 1.0e-9 for a in self._confirmation_anchors):
            offset = quickstart_model.apply_planar_motion(
                pose, quickstart_model.planar_motion_between(bridged, (0.0, 0.0, 0.0))
            )
            self._confirmation_anchors.append((stamp, offset, bridged, gated))
        if agrees and gated:
            self._confirmation_anchors.clear()
            return scores
        if gated:
            self.get_logger().info(
                "unconfirmed G2 answer withheld: waiting for another answer that "
                f"agrees after odometry with ({pose[0]:.1f}, {pose[1]:.1f})"
            )
        return tuple(0.0 for _ in scores)

    def _apply_bbs_shadow_motion_gate(self, summary, candidates, scores):
        """Withhold BBS candidates until their temporal motion matches odometry."""
        withheld = tuple(0.0 for _ in scores)
        if not candidates or not scores or scores[0] < self.params.min_candidate_score:
            self.get_logger().info("BBS shadow gate: weak/empty top candidate withheld")
            return withheld
        scan_stamp_sec = self._parse_nonnegative_float(summary.get("scan_stamp_sec"))
        if scan_stamp_sec is None:
            self.get_logger().warn("BBS shadow gate: missing scan stamp; withholding")
            return withheld
        bridge = self._nearest_history_entry(
            self._odom_bridge_history,
            scan_stamp_sec,
            self.bbs_shadow_bridge_stamp_tolerance_sec,
        )
        if bridge is None:
            self.get_logger().warn(
                f"BBS shadow gate: no odom bridge sample near {scan_stamp_sec:.3f}; withholding"
            )
            return withheld
        try:
            top = candidates[0]
            candidate_pose = (
                float(top["x"]),
                float(top["y"]),
                math.radians(float(top["yaw_deg"])),
            )
        except (KeyError, TypeError, ValueError):
            self.get_logger().warn("BBS shadow gate: malformed top pose; withholding")
            return withheld
        bridge_pose = (bridge[1], bridge[2], bridge[3])
        result = self._bbs_shadow_gate.observe(candidate_pose, bridge_pose)
        if result.mismatch is None:
            self._log_event("bbs_shadow_primed")
            self.get_logger().info(
                "BBS shadow gate: primed 1/%d; candidate not published"
                % self.bbs_shadow_required_samples
            )
            return withheld
        mismatch = result.mismatch
        if not result.publish_allowed:
            self._log_event("bbs_shadow_withheld")
            self.get_logger().warn(
                "BBS shadow gate: candidate withheld; relative mismatch=%.2fm/%.1fdeg "
                "consistent_samples=%d/%d"
                % (
                    mismatch.translation_m,
                    mismatch.yaw_deg,
                    result.consistent_samples,
                    self.bbs_shadow_required_samples,
                )
            )
            return withheld

        # Only rank 1 participated in the temporal validation. Keep the rest at
        # zero so the policy cannot walk to an unvalidated candidate from this query.
        self._log_event("bbs_shadow_validated")
        self.get_logger().warn(
            "BBS shadow gate: rank-1 candidate validated before publication; "
            "relative mismatch=%.2fm/%.1fdeg samples=%d"
            % (mismatch.translation_m, mismatch.yaw_deg, result.consistent_samples)
        )
        return (scores[0], *tuple(0.0 for _ in scores[1:]))

    def _cross_check_mismatch_m(self, summary, top_candidate):
        # Every "insufficient evidence" branch below returns math.inf, not
        # None: a verify query that comes back empty, weak, or unparseable is
        # not "cannot tell, so assume the reset is good" -- during a genuine
        # recovery a fresh BBS query centered near the (correct) current pose
        # should usually find at least one reasonable-scoring candidate, so a
        # nothing/weak reply is itself mild evidence *against* confirming.
        # (2026-07-18: a fail-open None here let a self-cleared episode
        # confirm recovery off an empty/weak reply -- see g3_live_closed_loop
        # postmortem -- while the localizer was still clearly lost, standing
        # the supervisor down for the rest of the run instead of retrying.)
        # A query that failed or timed out never gets here: the policy asks again.
        if top_candidate is None:
            return math.inf
        try:
            score = float(top_candidate["score"])
        except (KeyError, TypeError, ValueError):
            return math.inf
        if score < self.params.min_candidate_score:
            return math.inf
        scan_stamp_sec = self._parse_nonnegative_float(summary.get("scan_stamp_sec"))
        if scan_stamp_sec is None:
            return math.inf
        try:
            fix_x = float(top_candidate["x"])
            fix_y = float(top_candidate["y"])
        except (KeyError, TypeError, ValueError):
            return math.inf
        nearest = self._nearest_pose_history_entry(scan_stamp_sec, max_delta_sec=2.0)
        if nearest is None:
            # A trustworthy fix with NO localizer pose near its scan stamp is not
            # "cannot tell" -- it means the localizer was rejecting scans (not
            # tracking) while G2 could still fix the scan. Treat it as an
            # unbounded mismatch so the cross-check keeps the episode alive
            # instead of fail-open confirming a dead track.
            return math.inf
        _stamp, pose_x, pose_y = nearest
        return math.hypot(fix_x - pose_x, fix_y - pose_y)

    def _nearest_pose_history_entry(self, stamp_sec, max_delta_sec):
        return self._nearest_history_entry(self._pose_history, stamp_sec, max_delta_sec)

    @staticmethod
    def _nearest_history_entry(history, stamp_sec, max_delta_sec):
        if not history:
            return None
        best = None
        best_delta = None
        for entry in history:
            delta = abs(entry[0] - stamp_sec)
            if best_delta is None or delta < best_delta:
                best = entry
                best_delta = delta
        if best is None or best_delta is None or best_delta > max_delta_sec:
            return None
        return best

    def _update_sim_fix_velocity_from_query(self, candidates, summary) -> None:
        if not candidates:
            self._sim_fix_velocity = rsp.SeedVelocity()
            return
        scan_stamp_sec = self._parse_nonnegative_float(summary.get("scan_stamp_sec"))
        if scan_stamp_sec is None:
            self._sim_fix_velocity = rsp.SeedVelocity()
            return
        top = candidates[0]
        raw_x, raw_y = float(top["x"]), float(top["y"])
        velocity = rsp.SeedVelocity()
        if self._prev_sim_fix is not None:
            prev_x, prev_y, prev_scan_stamp_sec = self._prev_sim_fix
            velocity = rsp.estimate_sim_fix_velocity(
                (prev_x, prev_y),
                prev_scan_stamp_sec,
                (raw_x, raw_y),
                scan_stamp_sec,
                max_speed_mps=self.max_seed_speed,
            )
        self._sim_fix_velocity = velocity
        self._prev_sim_fix = (raw_x, raw_y, scan_stamp_sec)

    @staticmethod
    def _finite_float(value):
        try:
            number = float(value)
        except (TypeError, ValueError):
            return None
        return number if math.isfinite(number) else None

    @staticmethod
    def _parse_nonnegative_float(value):
        if value is None:
            return None
        try:
            number = float(value)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(number) or number < 0.0:
            return None
        return number

    def _publish_reset(self, candidate_index: int = 0) -> None:
        if not self._candidates or candidate_index >= len(self._candidates):
            self.get_logger().error(
                "publish_reset requested with no candidate; skipping"
            )
            return
        top = self._candidates[candidate_index]
        if self.seed_refined_pose and isinstance(top.get("refined"), dict):
            top = {**top, **top["refined"]}
        yaw = math.radians(top["yaw_deg"])
        raw_x, raw_y = float(top["x"]), float(top["y"])
        seed_x, seed_y = self._compensate_seed(raw_x, raw_y, candidate_index)
        # A BBS candidate is 2D (x, y, yaw). If G2 registered it against the map,
        # its z is the height it was verified at; otherwise carry z / roll / pitch
        # from the last localizer pose so the seed lands in the registration
        # z-basin on a non-flat map. That pose may have been bridged on drifting
        # odometry for a long time, so a verified height wins. Fall back to the
        # configured default z if no pose was seen yet.
        candidate_z = self._finite_float(top.get("z"))
        if self.prefer_reset_default_z:
            z = self.reset_default_z
        elif top.get("registration_converged") is True and candidate_z is not None:
            z = candidate_z
        else:
            z = (
                self._last_pose_z
                if self._last_pose_z is not None
                else self.reset_default_z
            )
        # Prefer the attitude the scan was levelled with for the global search
        # over the last localizer pose, which may be lost.
        roll = self._finite_float(top.get("roll_deg"))
        pitch = self._finite_float(top.get("pitch_deg"))
        qx, qy, qz, qw = _quat_from_rpy(
            self._last_pose_roll if roll is None else math.radians(roll),
            self._last_pose_pitch if pitch is None else math.radians(pitch),
            yaw,
        )
        msg = PoseWithCovarianceStamped()
        if self._current_query_scan_stamp_sec is not None:
            stamp_sec = int(self._current_query_scan_stamp_sec)
            stamp_nanosec = round(
                (self._current_query_scan_stamp_sec - stamp_sec) * 1.0e9
            )
            if stamp_nanosec >= 1_000_000_000:
                stamp_sec += 1
                stamp_nanosec -= 1_000_000_000
            msg.header.stamp.sec = stamp_sec
            msg.header.stamp.nanosec = stamp_nanosec
        else:
            msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.global_frame_id
        msg.pose.pose.position.x = seed_x
        msg.pose.pose.position.y = seed_y
        msg.pose.pose.position.z = float(z)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        cov = [0.0] * 36
        cov[0] = self.position_std**2  # x
        cov[7] = self.position_std**2  # y
        cov[35] = self.yaw_std**2  # yaw
        msg.pose.covariance = cov
        self._publish_initialpose(msg)
        comp_note = ""
        if (seed_x, seed_y) != (raw_x, raw_y):
            comp_note = f" (motion-compensated from {raw_x:.2f}, {raw_y:.2f}; {self._last_seed_motion_status})"
        elif self.enable_seed_motion:
            comp_note = (
                f" (motion-compensation skipped: {self._last_seed_motion_status})"
            )
        self.get_logger().warn(
            "published /initialpose reset to (%.2f, %.2f, z=%.2f, %.1f deg) score=%s "
            "[candidate %d/%d]%s"
            % (
                seed_x,
                seed_y,
                z,
                top["yaw_deg"],
                top["score"],
                candidate_index + 1,
                len(self._candidates),
                comp_note,
            )
        )

    def _publish_odom_bridge_reset(self) -> None:
        """Publish /initialpose from the odom bridge's latest pose.

        Unlike a BBS candidate, this pose already carries full 3D position and
        orientation straight from the C++ node's TF composition
        (map -> odom(last accepted) x odom -> base_link(now)) -- no z/roll/pitch
        carry-over and no seed-motion compensation are needed, since it has zero
        query latency by construction (see reinitialization_supervisor_policy's
        odom-bridge section). A tighter covariance than the BBS reset reflects
        the front end's low relative odom drift over a short dropout.
        """
        bridge_pose = self._odom_bridge_status()
        if bridge_pose is None:
            self.get_logger().error(
                "publish_odom_bridge_reset requested with no bridge pose; skipping"
            )
            return
        p = bridge_pose.pose.pose
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.global_frame_id
        msg.pose.pose.position.x = p.position.x
        msg.pose.pose.position.y = p.position.y
        msg.pose.pose.position.z = p.position.z
        msg.pose.pose.orientation = p.orientation
        cov = [0.0] * 36
        cov[0] = self.odom_bridge_position_std**2  # x
        cov[7] = self.odom_bridge_position_std**2  # y
        cov[35] = self.odom_bridge_yaw_std**2  # yaw
        msg.pose.covariance = cov
        self._publish_initialpose(msg)
        self.get_logger().warn(
            "published /initialpose reset from odom bridge to (%.2f, %.2f, z=%.2f) "
            "[map -> odom(last accepted) x odom -> base_link(now), stamp=%d.%09d]"
            % (
                p.position.x,
                p.position.y,
                p.position.z,
                bridge_pose.header.stamp.sec,
                bridge_pose.header.stamp.nanosec,
            )
        )

    def _compensate_seed(self, raw_x: float, raw_y: float, candidate_index: int = 0):
        """Forward-extrapolate (raw_x, raw_y) by the query->publish latency.

        The first candidate of a new query is the representative fix used to
        estimate velocity against the previous query. Within-query candidate
        walking reuses that same velocity but does not update the history, because
        all candidates in one reply correspond to the same scan time.

        Disabled, first-query, or implausible-velocity cases return the raw
        position unchanged (see the policy module).
        """
        issue = self._query_issue_time
        self._last_seed_motion_status = "disabled"
        sim_delta = None
        if self.enable_seed_motion and self._reset_carried_by_odometry():
            self._last_seed_motion_status = (
                "the localizer carries the reset from its scan stamp by odometry"
            )
            return raw_x, raw_y
        if self.enable_seed_motion:
            sim_delta = self._estimate_pose_delta_sim_fix()
            if sim_delta is not None:
                dx, dy, speed, staleness = sim_delta
                self._last_seed_motion_status = (
                    f"sim fix-to-fix {speed:.2f}m/s, staleness {staleness:.2f}s"
                )
                return raw_x + dx, raw_y + dy
        # Staleness is real regardless of how well the candidate registered at its
        # scan stamp; the skip gate below applies only to wall-clock paths whose
        # velocity is less trustworthy.
        if candidate_index < len(self._candidates):
            reg_fit = self._candidates[candidate_index].get("registration_fitness")
            if (
                reg_fit is not None
                and float(reg_fit) <= self.seed_motion_skip_registration_fitness
            ):
                self._last_seed_motion_status = f"skipped: registration_fitness {float(reg_fit):.3f} <= {self.seed_motion_skip_registration_fitness:.3f}"
                return raw_x, raw_y
        if not self.enable_seed_motion:
            return raw_x, raw_y
        # sim_delta is always None here: the sim fix-to-fix branch above returns
        # when it produced a delta.
        if not self.seed_motion_wall_fallback:
            self._last_seed_motion_status = (
                "sim velocity unavailable; wall fallback disabled"
            )
            return raw_x, raw_y
        if issue is None:
            self._last_seed_motion_status = "no query issue time"
            return raw_x, raw_y
        if self._current_query_issue_time != issue:
            self._current_query_velocity = rsp.SeedVelocity()
            self._current_query_pose_delta = None
            self._current_query_issue_time = issue

        if candidate_index == 0:
            velocity = rsp.SeedVelocity()
            fix_time = self._current_query_fix_time(issue)
            if self._prev_fix is not None:
                prev_x, prev_y, prev_fix_time = self._prev_fix
                velocity = rsp.estimate_seed_velocity(
                    (prev_x, prev_y),
                    prev_fix_time,
                    (raw_x, raw_y),
                    fix_time,
                    max_speed_mps=self.max_seed_speed,
                )
                if not velocity.valid:
                    dt = fix_time - prev_fix_time
                    if dt > 0.0:
                        speed = math.hypot(raw_x - prev_x, raw_y - prev_y) / dt
                        self._last_seed_motion_status = (
                            f"invalid velocity estimate {speed:.2f}m/s over {dt:.2f}s"
                        )
                    else:
                        self._last_seed_motion_status = "invalid velocity estimate"
            else:
                pose_delta = self._estimate_pose_delta_since_query_issue()
                if pose_delta is not None:
                    dx, dy, speed, dt = pose_delta
                    self._current_query_pose_delta = (dx, dy)
                    self._last_seed_motion_status = (
                        f"pose delta {speed:.2f}m/s over {dt:.2f}s"
                    )
                else:
                    if self._last_seed_motion_status == "disabled":
                        self._last_seed_motion_status = "no previous query fix"
            self._current_query_velocity = velocity
            # Store the raw, top-ranked fix for the next query's velocity
            # estimate. Do not store walked candidates from the same query.
            self._prev_fix = (raw_x, raw_y, fix_time)
        else:
            if self._current_query_pose_delta is not None:
                dx, dy = self._current_query_pose_delta
                self._last_seed_motion_status = "applied query pose delta"
                return raw_x + dx, raw_y + dy
            velocity = self._current_query_velocity
            if not velocity.valid:
                self._last_seed_motion_status = "no valid velocity for current query"

        if self._current_query_pose_delta is not None:
            dx, dy = self._current_query_pose_delta
            return raw_x + dx, raw_y + dy
        if velocity.valid:
            latency, latency_source = self._seed_latency_sec(issue)
            self._last_seed_motion_status = f"applied {latency_source} {latency:.2f}s"
            return rsp.forward_compensate_xy(
                (raw_x, raw_y), velocity, latency, max_latency_sec=self.max_seed_latency
            )
        return raw_x, raw_y

    def _seed_latency_sec(self, issue):
        if (
            self._current_query_candidate_age_sec is not None
            and self._current_query_response_sec is not None
        ):
            response_age = max(
                0.0, self._wall_now_sec() - self._current_query_response_sec
            )
            return self._current_query_candidate_age_sec + response_age, "candidate age"
        return self._wall_now_sec() - issue, "latency"

    def _current_query_fix_time(self, fallback_issue):
        if (
            self._current_query_candidate_age_sec is not None
            and self._current_query_response_sec is not None
        ):
            return (
                self._current_query_response_sec - self._current_query_candidate_age_sec
            )
        return fallback_issue

    def _estimate_pose_delta_since_query_issue(self):
        if not self._query_issue_pose_trusted or not self._pose_velocity_trusted():
            self._last_seed_motion_status = "pose history untrusted during episode"
            return self._estimate_pose_delta_from_query_velocity()
        if self._query_issue_pose is None:
            return self._estimate_pose_delta_from_query_velocity()
        if (
            self._last_pose_x is None
            or self._last_pose_y is None
            or self._last_pose_observed_sec is None
        ):
            return self._estimate_pose_delta_from_query_velocity()
        issue_x, issue_y, issue_pose_sec = self._query_issue_pose
        dt = self._last_pose_observed_sec - issue_pose_sec
        if dt <= 0.0 or dt > self.max_seed_latency:
            return self._estimate_pose_delta_from_query_velocity()
        dx = self._last_pose_x - issue_x
        dy = self._last_pose_y - issue_y
        speed = math.hypot(dx, dy) / dt
        if speed > self.max_seed_speed:
            self._last_seed_motion_status = (
                f"invalid pose-delta velocity {speed:.2f}m/s over {dt:.2f}s"
            )
            return None
        return dx, dy, speed, dt

    def _estimate_pose_delta_sim_fix(self):
        if (
            not self._sim_fix_velocity.valid
            or self._last_sim_stamp_sec is None
            or self._prev_sim_fix is None
        ):
            return None
        # A valid velocity is always set together with _prev_sim_fix, whose
        # stamp is the fix the velocity ends at.
        return rsp.estimate_pose_delta_from_sim_fix(
            self._sim_fix_velocity,
            self._prev_sim_fix[2],
            self._last_sim_stamp_sec,
            self.max_seed_latency,
        )

    def _estimate_pose_delta_from_query_velocity(self):
        if self._query_issue_time is None:
            return None
        if not self._query_issue_velocity.valid:
            reason = self._seed_velocity_tracker.velocity_rejection_reason(
                self._query_issue_time, self.seed_velocity_max_age
            )
            if reason is not None:
                self._last_seed_motion_status = reason
            return None
        latency, _latency_source = self._seed_latency_sec(self._query_issue_time)
        if latency <= 0.0 or latency > self.max_seed_latency:
            return None
        speed = math.hypot(self._query_issue_velocity.vx, self._query_issue_velocity.vy)
        if speed > self.max_seed_speed:
            return None
        return (
            self._query_issue_velocity.vx * latency,
            self._query_issue_velocity.vy * latency,
            speed,
            latency,
        )


def main() -> None:
    rclpy.init()
    node = ReinitializationSupervisorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Normal shutdown paths: Ctrl-C, or an external SIGTERM / context
        # shutdown (the latter raises ExternalShutdownException from spin).
        pass
    finally:
        # A second Ctrl-C (from both the terminal and ros2 launch) can land here.
        with contextlib.suppress(KeyboardInterrupt):
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
