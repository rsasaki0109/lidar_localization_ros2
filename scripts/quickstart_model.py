#!/usr/bin/env python3
"""ROS-free policy and persistence helpers for the quickstart workflow."""

from __future__ import annotations

import contextlib
import hashlib
import json
import math
import os
import tempfile
from collections.abc import Iterable, Sequence
from dataclasses import asdict, dataclass, replace
from pathlib import Path

POSE_STATE_SCHEMA = 1

STATE_WAITING_FOR_SCAN = "waiting_for_scan"
STATE_QUERYING_GLOBAL = "querying_global"
STATE_VERIFYING = "verifying"
STATE_ACTIVE = "active"
STATE_NEEDS_OPERATOR = "needs_operator"

ACTION_WAIT = "wait"
ACTION_PUBLISH_SAVED = "publish_saved"
ACTION_QUERY_GLOBAL = "query_global"
ACTION_PUBLISH_GLOBAL = "publish_global"
ACTION_ACTIVE = "active"
ACTION_NEEDS_OPERATOR = "needs_operator"


@dataclass(frozen=True)
class MapIdentity:
    size_bytes: int
    sha256: str


@dataclass(frozen=True)
class StoredPose:
    schema_version: int
    map_identity: MapIdentity
    frame_id: str
    stamp_sec: float
    saved_at_sec: float
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]
    covariance: tuple[float, ...]


@dataclass(frozen=True)
class PoseLoadResult:
    pose: StoredPose | None
    reason: str


def compute_map_identity(path: Path, chunk_size: int = 4 * 1024 * 1024) -> MapIdentity:
    """Return a content identity; paths and mtimes are deliberately not trusted."""
    resolved = path.expanduser().resolve(strict=True)
    digest = hashlib.sha256()
    size = 0
    with resolved.open("rb") as stream:
        while True:
            chunk = stream.read(chunk_size)
            if not chunk:
                break
            size += len(chunk)
            digest.update(chunk)
    return MapIdentity(size_bytes=size, sha256=digest.hexdigest())


def _finite(values: Iterable[float]) -> bool:
    return all(math.isfinite(float(value)) for value in values)


def validate_stored_pose(pose: StoredPose) -> str | None:
    if pose.schema_version != POSE_STATE_SCHEMA:
        return "unsupported_schema"
    if not pose.frame_id:
        return "missing_frame"
    if not _finite(
        (*pose.position, *pose.orientation, pose.stamp_sec, pose.saved_at_sec)
    ):
        return "nonfinite_pose"
    norm = math.sqrt(sum(value * value for value in pose.orientation))
    if norm < 0.5 or norm > 1.5:
        return "invalid_quaternion"
    if len(pose.covariance) != 36 or not _finite(pose.covariance):
        return "invalid_covariance"
    if len(pose.map_identity.sha256) != 64 or pose.map_identity.size_bytes < 0:
        return "invalid_map_identity"
    return None


def saved_pose_score_acceptable(
    converged: bool, fitness: float, threshold: float
) -> bool:
    return (
        bool(converged)
        and math.isfinite(float(fitness))
        and math.isfinite(float(threshold))
        and float(fitness) <= float(threshold)
    )


def global_registration_scoring_acceptable(
    registration_scoring_enabled: object, required: bool
) -> bool:
    """Fail closed when automatic global initialization requires 3D scoring."""
    return not required or registration_scoring_enabled is True


def save_stored_pose(path: Path, pose: StoredPose) -> None:
    error = validate_stored_pose(pose)
    if error is not None:
        raise ValueError(error)
    target = path.expanduser()
    target.parent.mkdir(parents=True, exist_ok=True)
    payload = asdict(pose)
    fd, temporary = tempfile.mkstemp(prefix=f".{target.name}.", dir=str(target.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            json.dump(payload, stream, indent=2, sort_keys=True)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, target)
    except BaseException:
        with contextlib.suppress(FileNotFoundError):
            os.unlink(temporary)
        raise


def _stored_pose_from_dict(raw: dict) -> StoredPose:
    identity = raw["map_identity"]
    return StoredPose(
        schema_version=int(raw["schema_version"]),
        map_identity=MapIdentity(
            size_bytes=int(identity["size_bytes"]), sha256=str(identity["sha256"])
        ),
        frame_id=str(raw["frame_id"]),
        stamp_sec=float(raw["stamp_sec"]),
        saved_at_sec=float(raw["saved_at_sec"]),
        position=tuple(float(value) for value in raw["position"]),
        orientation=tuple(float(value) for value in raw["orientation"]),
        covariance=tuple(float(value) for value in raw["covariance"]),
    )


def load_stored_pose(
    path: Path,
    expected_map: MapIdentity,
    expected_frame: str,
    now_sec: float,
    max_age_sec: float = 0.0,
) -> PoseLoadResult:
    source = path.expanduser()
    if not source.exists():
        return PoseLoadResult(None, "not_found")
    try:
        raw = json.loads(source.read_text(encoding="utf-8"))
        pose = _stored_pose_from_dict(raw)
    except (OSError, ValueError, TypeError, KeyError, json.JSONDecodeError):
        return PoseLoadResult(None, "invalid_file")
    error = validate_stored_pose(pose)
    if error is not None:
        return PoseLoadResult(None, error)
    if pose.map_identity != expected_map:
        return PoseLoadResult(None, "map_mismatch")
    if pose.frame_id != expected_frame:
        return PoseLoadResult(None, "frame_mismatch")
    if max_age_sec > 0.0 and now_sec - pose.saved_at_sec > max_age_sec:
        return PoseLoadResult(None, "expired")
    return PoseLoadResult(pose, "ok")


# Clouds the localizer publishes itself; never a LiDAR scan.
LOCALIZER_CLOUD_OUTPUTS = frozenset({"/map", "/initial_map"})
LOCALIZER_STATUS_TOPIC = ("/alignment_status", "diagnostic_msgs/msg/DiagnosticArray")


def without_localizer_outputs(
    typed_topics: Sequence[tuple[str, str]],
) -> list[tuple[str, str]]:
    """Drop the localizer's own map clouds from the discovered inputs."""
    return [
        (name, type_name)
        for name, type_name in typed_topics
        if name not in LOCALIZER_CLOUD_OUTPUTS
    ]


def running_localizer_hint(typed_topics: Sequence[tuple[str, str]]) -> str | None:
    """Warn when a localizer already runs: two would publish the same TF."""
    if LOCALIZER_STATUS_TOPIC not in typed_topics:
        return None
    return (
        "A localizer is already running (/alignment_status is published). Stop it "
        "first (Ctrl-C in its terminal), or both will publish the map TF and pose."
    )


def select_discovered_topic(
    typed_topics: Sequence[tuple[str, str]], message_type: str, preferred: str
) -> tuple[str, str]:
    """Choose an unambiguous live topic, otherwise retain the profile default."""
    candidates = sorted(
        {name for name, type_name in typed_topics if type_name == message_type}
    )
    if preferred in candidates:
        return preferred, "preferred_live"
    if len(candidates) == 1:
        return candidates[0], "single_detected"
    if not candidates:
        return preferred, "not_detected"
    return preferred, "ambiguous"


ODOMETRY_TYPE = "nav_msgs/msg/Odometry"


def odometry_topics(typed_topics: Sequence[tuple[str, str]]) -> list[str]:
    """Published nav_msgs/Odometry topics: an odometry node is running."""
    return sorted({name for name, kind in typed_topics if kind == ODOMETRY_TYPE})


def odometry_tf_pending(
    typed_topics: Sequence[tuple[str, str]],
    tf_edges: Iterable[tuple[str, str]],
    odom_frame: str,
) -> bool:
    """An odometry node runs but its odom -> base TF has not been seen yet.

    LIO front ends advertise their Odometry topic at startup but publish TF only
    after the first scans: RKO-LIO's first odom TF came 7 s after a Koide bag
    started, after quickstart's discovery window had closed in some runs.
    """
    if not odometry_topics(typed_topics):
        return False
    return not any(parent == odom_frame for parent, _ in tf_edges)


def odometry_tf_missing_hint(
    typed_topics: Sequence[tuple[str, str]],
    tf_edges: Iterable[tuple[str, str]],
    odom_frame: str,
    waited_sec: float,
) -> str | None:
    """Explain starting without odometry although an odometry node runs."""
    if not odometry_tf_pending(typed_topics, tf_edges, odom_frame):
        return None
    topics = ", ".join(odometry_topics(typed_topics))
    return (
        f"Odometry is published on {topics}, but no {odom_frame} -> base TF "
        f"arrived within {waited_sec:g} s, so motion prediction from odometry is "
        "off. If the odometry starts later, restart quickstart, or pass "
        "--odom-tf-prediction --base-frame FRAME."
    )


def select_odometry_frame(
    tf_edges: Iterable[tuple[str, str]], odom_frame: str, base_frame: str | None
) -> tuple[str, bool]:
    """Choose the base frame and whether a live odom -> base TF can seed matching.

    tf_edges are (parent, child) pairs seen on /tf and /tf_static. Without an
    explicit base frame, a single child of odom (e.g. RKO-LIO's odom -> livox_frame)
    becomes the base; otherwise the default base_link is kept.
    """
    children: dict[str, set[str]] = {}
    for parent, child in tf_edges:
        children.setdefault(parent, set()).add(child)
    below_odom: set[str] = set()
    stack = [odom_frame]
    while stack:
        for child in children.get(stack.pop(), ()):
            if child not in below_odom:
                below_odom.add(child)
                stack.append(child)
    candidate = base_frame or "base_link"
    if candidate in below_odom:
        return candidate, True
    direct = children.get(odom_frame, set())
    if base_frame is None and len(direct) == 1:
        return next(iter(direct)), True
    return candidate, False


def lidar_tf_needed(
    tf_edges: Iterable[tuple[str, str]], base_frame: str, lidar_frame: str
) -> bool:
    """Publish a static base -> LiDAR TF only when nothing links the frames yet.

    A second publisher for a TF the robot already provides would make it flip
    between two transforms.
    """
    if lidar_frame == base_frame:
        return False
    neighbours: dict[str, set[str]] = {}
    for parent, child in tf_edges:
        neighbours.setdefault(parent, set()).add(child)
        neighbours.setdefault(child, set()).add(parent)
    seen = {base_frame}
    stack = [base_frame]
    while stack:
        for frame in neighbours.get(stack.pop(), ()):
            if frame == lidar_frame:
                return False
            if frame not in seen:
                seen.add(frame)
                stack.append(frame)
    return True


# As kPointTimeFieldNames in point_field_read.hpp.
POINT_TIME_FIELDS = ("time", "t", "timestamp", "offset_time")


def gyro_deskew_blocker(
    tf_edges: Iterable[tuple[str, str]],
    base_frame: str,
    imu_frame: str | None,
    cloud_fields: Iterable[str],
) -> str | None:
    """Why the gyro cannot deskew this input, or None when it can.

    The gyro is turned into the base frame, so a guessed IMU mounting would bend the
    scans: the frames must be the same or linked by a TF the robot already publishes.
    """
    if not set(cloud_fields) & set(POINT_TIME_FIELDS):
        return "no point times in the cloud"
    if not imu_frame:
        return "no IMU message"
    if lidar_tf_needed(tf_edges, base_frame, imu_frame):
        return f"no TF between {base_frame} and {imu_frame}"
    return None


def detect_sim_time(typed_topics: Sequence[tuple[str, str]]) -> bool:
    """A live /clock publisher means a bag replay or simulator drives ROS time."""
    return ("/clock", "rosgraph_msgs/msg/Clock") in typed_topics


# Quickstart settings whose default depends on whether odometry prediction is on
# (use_odom_tf_prediction, discovered or given), under every profile. An explicit
# flag always wins. Measured with odometry prediction (RKO-LIO) on the JEPLO Go2
# and Koide MID-360 replays (docs/benchmark.md#defaults-with-odometry-prediction):
# the 1.5 m radius was evaluated only together with odometry, so without it all
# keep the values of v1.12.0. The agreement release acts on the seed correction
# guards, which only odometry prediction turns on
# (docs/benchmark.md#releasing-toward-the-odometry-the-agreement-release). The
# odometry jump release needs odometry prediction and the agreement release, and
# defaults on exactly when both are on
# (docs/benchmark.md#releasing-toward-an-odometry-jump-the-odometry-jump-release).
# The tilt guard keeps the odometry's vertical in map -> odom
# (docs/benchmark.md#the-115-130-s-rejection-streak-on-outdoor_hard_02b-2026-11-30).
DEFAULT_SETTINGS: dict[str, float | int] = {
    "seed_correction_window_sec": 0.0,
    "global_nms_radius_m": 3.0,
    "global_consensus_near_alias_samples": 0,
    "seed_correction_agreement_release_scans": 0,
    "seed_correction_odometry_jump_release_m": 0.0,
    "seed_correction_tilt_deg": 0.0,
}
ODOMETRY_DEFAULT_SETTINGS: dict[str, float | int] = {
    "seed_correction_window_sec": 2.0,
    "global_nms_radius_m": 1.5,
    "global_consensus_near_alias_samples": 3,
    "seed_correction_agreement_release_scans": 4,
    "seed_correction_odometry_jump_release_m": 0.3,
    "seed_correction_tilt_deg": 5.0,
}
SETTING_FROM_COMMAND_LINE = "command line"
SETTING_FROM_ODOMETRY_DEFAULT = "default with odometry prediction"
SETTING_FROM_DEFAULT = "default"


@dataclass(frozen=True)
class ResolvedSetting:
    """A quickstart setting with an odometry-dependent default, and its source."""

    value: float | int
    source: str


def resolve_odometry_settings(
    explicit: dict[str, float | int | None], odometry: bool | None
) -> dict[str, ResolvedSetting]:
    """The odometry-dependent settings: explicit values, else the defaults.

    ``explicit`` maps a setting to the value given on the command line, or None.
    ``odometry`` is whether odometry prediction is on; None (not known yet) gives
    the defaults without it.
    """
    defaults, source = (
        (ODOMETRY_DEFAULT_SETTINGS, SETTING_FROM_ODOMETRY_DEFAULT)
        if odometry
        else (DEFAULT_SETTINGS, SETTING_FROM_DEFAULT)
    )
    resolved = {}
    for name, default in defaults.items():
        given = explicit.get(name)
        if given is not None:
            resolved[name] = ResolvedSetting(given, SETTING_FROM_COMMAND_LINE)
        else:
            resolved[name] = ResolvedSetting(default, source)
    # The odometry jump release needs the agreement release: with that at 0 its
    # default is off too, as it has no effect.
    jump = "seed_correction_odometry_jump_release_m"
    if (
        explicit.get(jump) is None
        and resolved["seed_correction_agreement_release_scans"].value <= 0
    ):
        resolved[jump] = ResolvedSetting(DEFAULT_SETTINGS[jump], SETTING_FROM_DEFAULT)
    return resolved


def describe_settings(settings: dict[str, ResolvedSetting]) -> list[str]:
    """One ``name=value (source)`` entry per resolved setting."""
    return [
        f"{name}={setting.value:g} ({setting.source})"
        for name, setting in settings.items()
    ]


@dataclass(frozen=True)
class StartupParams:
    min_candidate_score: float = 0.6
    min_score_margin: float = 0.05
    max_candidate_age_sec: float = 30.0
    query_timeout_sec: float = 30.0
    verification_timeout_sec: float = 8.0
    verification_fitness_threshold: float = 1.5
    # A verification sample also needs this inlier ratio (alignment_status
    # inlier_ratio); 0 turns the check off.
    verification_min_inlier_ratio: float = 0.0
    verification_samples: int = 3
    max_global_attempts: int = 6
    global_consensus_samples: int = 2
    global_consensus_translation_m: float = 2.0
    global_consensus_yaw_deg: float = 20.0
    # With odometry, a fix is confirmed by any of this many earlier fixes moved to
    # the new scan time, so one wrong fix does not discard an earlier good one.
    global_consensus_history: int = 5
    # A fix's heading error (G2 searches in 5 degree steps) grows into a position
    # error along the distance travelled, so widen the match by this per metre.
    global_consensus_translation_per_odom_m: float = 0.05
    # Two fixes whose poses NDT refined (G2 --refine-global-candidates, or its
    # sparse-band search) are not quantized to the 5-degree yaw samples, so they
    # must agree this closely instead: an aliased place 1-2 m along a room, or the
    # room turned by 180 degrees, otherwise confirms a wrong fix (Go2, JEPLO, a map
    # from another session). Negative values fall back to the bounds above.
    global_consensus_refined_translation_m: float = 0.5
    global_consensus_refined_yaw_deg: float = 10.0
    # An answer from a place at least this far (by odometry) from the previous
    # answer is new evidence, so it gives its attempt back; a stationary robot
    # still stops after max_global_attempts. max_global_queries bounds the total.
    global_attempt_refund_travel_m: float = 5.0
    max_global_queries: int = 30
    # With odometry, a retry waits for a view the last answer did not have: this
    # much travel or turn, or this long. Without it a robot that is still (or
    # standing up, like a Unitree Go2) spends every attempt on the same view in
    # about a second.
    global_retry_new_view_travel_m: float = 0.5
    global_retry_new_view_turn_deg: float = 15.0
    global_retry_max_wait_sec: float = 2.0
    # When the top G2 candidate's NDT fitness is at or below this threshold, trust
    # registration over occupancy score margin / distinct-scan consensus. Disabled
    # by default (inf). Route-crop quickstart sets ~0.5 for mapping-run seeds.
    registration_fitness_high_confidence_threshold: float = 1.0e9
    # Reject a top G2 candidate whose NDT fitness is not clearly better than the
    # best candidate at another place (an aliased area scores many similar,
    # mediocre poses). Candidates within the separation radius may converge onto
    # the same pose, so they are not alternatives. A ratio of 0 disables the gate.
    max_registration_fitness_ratio: float = 0.5
    registration_alternative_min_separation_m: float = 5.0
    # Refined candidates converge onto their own optimum, so one this far from
    # the top, or turned this much, is another place even within the separation
    # radius: a nearby aliased place along a room or the room turned by 180
    # degrees. The top must also register clearly better than those (by the same
    # ratio). Negative values turn the check off.
    registration_refined_alternative_min_separation_m: float = 1.0
    registration_refined_alternative_min_yaw_deg: float = 20.0
    # With odometry, a refined fix that fails only the check above, and only
    # because of an alternative at about the same heading (a place along the
    # room, not the room turned), is accepted once this many such or fully
    # gated fixes, itself included, agree through odometry. Where a room repeats
    # every 1.5-2 m and the search keeps candidates that close
    # (g2 nms_radius_m 1.5), the right answer has such an alternative in every
    # view. 0 (default) turns it off: such fixes are never published.
    global_consensus_near_alias_samples: int = 0


def verification_sample_good(
    tracking_good: bool,
    fitness: float | None,
    inlier_ratio: float | None,
    params: StartupParams,
) -> bool:
    if not (
        tracking_good
        and fitness is not None
        and math.isfinite(fitness)
        and fitness <= params.verification_fitness_threshold
    ):
        return False
    if params.verification_min_inlier_ratio <= 0.0:
        return True
    return (
        inlier_ratio is not None
        and math.isfinite(inlier_ratio)
        and inlier_ratio >= params.verification_min_inlier_ratio
    )


def validate_startup_params(params: StartupParams) -> str | None:
    finite_values = (
        params.min_candidate_score,
        params.min_score_margin,
        params.max_candidate_age_sec,
        params.query_timeout_sec,
        params.verification_timeout_sec,
        params.verification_fitness_threshold,
        params.verification_min_inlier_ratio,
        params.global_consensus_translation_m,
        params.global_consensus_yaw_deg,
        params.global_consensus_translation_per_odom_m,
        params.global_consensus_refined_translation_m,
        params.global_consensus_refined_yaw_deg,
        params.global_attempt_refund_travel_m,
        params.global_retry_new_view_travel_m,
        params.global_retry_new_view_turn_deg,
        params.global_retry_max_wait_sec,
        params.registration_fitness_high_confidence_threshold,
        params.max_registration_fitness_ratio,
        params.registration_alternative_min_separation_m,
        params.registration_refined_alternative_min_separation_m,
        params.registration_refined_alternative_min_yaw_deg,
    )
    if not _finite(finite_values):
        return "startup thresholds must be finite"
    if params.registration_fitness_high_confidence_threshold < 0.0:
        return "registration_fitness_high_confidence_threshold must be non-negative"
    if params.max_registration_fitness_ratio < 0.0:
        return "max_registration_fitness_ratio must be non-negative"
    if params.registration_alternative_min_separation_m < 0.0:
        return "registration_alternative_min_separation_m must be non-negative"
    if not 0.0 <= params.min_candidate_score <= 1.0:
        return "min_candidate_score must be between 0 and 1"
    if params.min_score_margin < 0.0:
        return "min_score_margin must be non-negative"
    if params.max_candidate_age_sec <= 0.0:
        return "max_candidate_age_sec must be positive"
    if params.query_timeout_sec <= 0.0 or params.verification_timeout_sec <= 0.0:
        return "startup timeouts must be positive"
    if params.verification_fitness_threshold < 0.0:
        return "verification_fitness_threshold must be non-negative"
    if not 0.0 <= params.verification_min_inlier_ratio <= 1.0:
        return "verification_min_inlier_ratio must be between 0 and 1"
    if params.verification_samples < 1 or params.max_global_attempts < 1:
        return "verification samples and global attempts must be positive"
    if params.global_consensus_samples < 1:
        return "global_consensus_samples must be positive"
    if params.global_consensus_near_alias_samples < 0 or (
        params.global_consensus_near_alias_samples == 1
    ):
        return "global_consensus_near_alias_samples must be 0 (off) or at least 2"
    if params.global_consensus_translation_per_odom_m < 0.0:
        return "global_consensus_translation_per_odom_m must be non-negative"
    if params.global_attempt_refund_travel_m < 0.0:
        return "global_attempt_refund_travel_m must be non-negative"
    if (
        params.global_retry_new_view_travel_m < 0.0
        or params.global_retry_new_view_turn_deg < 0.0
        or params.global_retry_max_wait_sec < 0.0
    ):
        return "global retry new-view limits must be non-negative"
    if params.max_global_queries < params.max_global_attempts:
        return "max_global_queries must be at least max_global_attempts"
    if params.global_consensus_history < 1:
        return "global_consensus_history must be positive"
    if params.global_consensus_translation_m < 0.0:
        return "global_consensus_translation_m must be non-negative"
    if not 0.0 <= params.global_consensus_yaw_deg <= 180.0:
        return "global_consensus_yaw_deg must be between 0 and 180"
    if params.global_consensus_refined_yaw_deg > 180.0:
        return "global_consensus_refined_yaw_deg must be at most 180"
    return None


@dataclass(frozen=True)
class OdomAnchor:
    """map -> odom implied by one G2 fix, so it can be moved to later scan times."""

    map_from_odom: tuple[float, float, float]
    odom_pose: tuple[float, float, float]
    scan_stamp_sec: float
    # Whether the fix passed the score, margin, and distinctiveness gates itself.
    gated: bool
    # Whether NDT refined the fix's pose.
    refined: bool = False
    # Whether the fix failed only because of a refined alternative at about its
    # heading (see global_consensus_near_alias_samples).
    near_alias: bool = False


@dataclass(frozen=True)
class StartupState:
    name: str = STATE_WAITING_FOR_SCAN
    source: str = ""
    deadline_sec: float | None = None
    global_attempts: int = 0
    global_queries: int = 0
    last_answer_odom_pose: tuple[float, float, float] | None = None
    confirmation_samples: int = 0
    saved_attempted: bool = False
    consensus_samples: int = 0
    consensus_pose: tuple[float, float, float] | None = None
    consensus_scan_stamp_sec: float | None = None
    consensus_refined: bool = False
    # Earlier fixes that had odometry, newest last.
    consensus_odom_anchors: tuple[OdomAnchor, ...] = ()


@dataclass(frozen=True)
class StartupObservation:
    now_sec: float
    scan_ready: bool
    saved_pose_available: bool
    global_available: bool
    preconfigured_pose_available: bool = False
    query_in_flight: bool = False
    query_candidate_scores: tuple[float, ...] | None = None
    query_candidate_age_sec: float | None = None
    query_top_pose: tuple[float, float, float] | None = None
    query_scan_stamp_sec: float | None = None
    query_top_registration_fitness: float | None = None
    query_alternative_registration_fitness: float | None = None
    # Best fitness of a refined candidate at another pose near the refined top
    # (refined_alternative_registration_fitness); None when the top is not refined.
    query_refined_alternative_registration_fitness: float | None = None
    # The same among refined candidates turned by at least
    # registration_refined_alternative_min_yaw_deg (turned_refined_alternative_...).
    query_refined_turned_alternative_registration_fitness: float | None = None
    # odom -> base at this query's scan; None when odometry is unavailable.
    query_odom_pose: tuple[float, float, float] | None = None
    # Whether NDT refined the top candidate's pose (G2 registration_refined).
    query_top_refined: bool = False
    diagnostic_fresh: bool = False
    tracking_good: bool = False
    fitness: float | None = None
    inlier_ratio: float | None = None


@dataclass(frozen=True)
class StartupDecision:
    action: str
    reason: str
    state: StartupState
    candidate_index: int = 0


def _operator(state: StartupState, reason: str) -> StartupDecision:
    return StartupDecision(
        ACTION_NEEDS_OPERATOR,
        reason,
        replace(state, name=STATE_NEEDS_OPERATOR, deadline_sec=None),
    )


def _query(params: StartupParams, state: StartupState, now_sec: float, reason: str):
    if state.global_attempts >= params.max_global_attempts:
        return _operator(state, "global_attempts_exhausted")
    if state.global_queries >= params.max_global_queries:
        return _operator(state, "global_queries_exhausted")
    next_state = replace(
        state,
        name=STATE_QUERYING_GLOBAL,
        source="global",
        deadline_sec=now_sec + params.query_timeout_sec,
        global_attempts=state.global_attempts + 1,
        global_queries=state.global_queries + 1,
        confirmation_samples=0,
    )
    return StartupDecision(ACTION_QUERY_GLOBAL, reason, next_state)


def _angle_error_rad(first: float, second: float) -> float:
    return abs(math.atan2(math.sin(first - second), math.cos(first - second)))


def _wrap_angle_rad(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def retry_sees_new_view(
    params: StartupParams,
    waited_sec: float,
    motion: tuple[float, float, float] | None,
) -> bool:
    """Whether another global query would see something the last one did not.

    motion is the planar odometry motion since the last answered scan, or None
    without odometry (then every retry goes ahead, as before).
    """
    if motion is None or waited_sec >= params.global_retry_max_wait_sec:
        return True
    return (
        math.hypot(motion[0], motion[1]) >= params.global_retry_new_view_travel_m
        or abs(math.degrees(motion[2])) >= params.global_retry_new_view_turn_deg
    )


_SEARCH_DETAIL = {
    "ambiguous_candidate_retry": "the view matches more than one place; trying again",
    "ambiguous_registration_retry": "the view matches more than one place; trying again",
    "weak_candidate_retry": "no good match yet; trying again",
    "global_consensus_primed": "found a candidate; confirming it from another view",
    "global_consensus_mismatch_retry": "two views disagreed; trying again",
    "query_timeout_retry": "the search took too long; trying again",
    "stale_candidate_retry": "the answer was too old; trying again",
    "global_verification_failed": "the found pose did not match the next scans; "
    "trying again",
}
_OPERATOR_REASON = {
    "global_attempts_exhausted": "no unambiguous match was found",
    "global_queries_exhausted": "no unambiguous match was found",
    "global_query_timeout": "the global search did not answer",
    "no_safe_automatic_source": "there is no saved pose for this map and no grid to search",
    "nonfinite_pose": "the pose was invalid",
    "global_verification_failed": "the found pose did not match the next scans",
    "saved_verification_failed": "the saved pose did not match the scans",
    "explicit_verification_failed": "the given pose did not match the scans",
}
_SOURCE = {
    "saved": "the saved pose",
    "global": "a map search",
    "explicit": "the given pose",
}


def describe_startup(
    state: str, reason: str, source: str = "", attempts: int = 0, max_attempts: int = 0
) -> str:
    """One line for the terminal: what localization is doing and what to do."""
    if state == STATE_ACTIVE:
        return f"Localized from {_SOURCE.get(source, 'a pose')}."
    if state == STATE_NEEDS_OPERATOR:
        why = _OPERATOR_REASON.get(reason, "the automatic start did not succeed")
        return (
            f"Could not localize automatically: {why}. Set 2D Pose Estimate in RViz, "
            "or restart with --initial-pose."
        )
    if state == STATE_VERIFYING:
        found = {"saved": "saved", "global": "found", "explicit": "given"}.get(
            source, ""
        )
        return (
            f"Checking the {found + ' ' if found else ''}pose against the next scans."
        )
    if state == STATE_QUERYING_GLOBAL:
        tries = f" (try {attempts} of {max_attempts})" if max_attempts else ""
        detail = _SEARCH_DETAIL.get(reason)
        return f"Searching the map for the robot{tries}" + (
            f": {detail}." if detail else "."
        )
    return "Waiting for the first LiDAR scan."


def parse_startup_status(text: str | None) -> dict:
    """The JSON payload of /startup_initialization/status, or {} when unreadable."""
    if not text:
        return {}
    try:
        payload = json.loads(text)
    except ValueError:
        return {}
    return payload if isinstance(payload, dict) else {}


def startup_is_active(status: dict) -> bool:
    return status.get("state") == STATE_ACTIVE


def bringup_wait_message(status: dict, waited_sec: float) -> str:
    """What the bringup check prints when localization has not started in time."""
    if not status:
        return f"Bringup check: no startup status after {waited_sec:.0f} s; checking anyway."
    line = describe_startup(
        str(status.get("state", "")),
        str(status.get("reason", "")),
        str(status.get("source", "")),
    )
    return (
        f"Bringup check: localization is not active after {waited_sec:.0f} s "
        f"({line}) Checking anyway."
    )


def planar_motion_between(
    start: tuple[float, float, float], end: tuple[float, float, float]
) -> tuple[float, float, float]:
    """Motion from planar pose ``start`` to ``end``, expressed in the start frame."""
    cos_yaw = math.cos(start[2])
    sin_yaw = math.sin(start[2])
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    return (
        cos_yaw * dx + sin_yaw * dy,
        -sin_yaw * dx + cos_yaw * dy,
        _wrap_angle_rad(end[2] - start[2]),
    )


def quaternion_from_rpy(roll: float, pitch: float, yaw: float):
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


def _quaternion_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _quaternion_rotate(q, v):
    x, y, z, _w = _quaternion_multiply(
        _quaternion_multiply(q, (v[0], v[1], v[2], 0.0)), (-q[0], -q[1], -q[2], q[3])
    )
    return (x, y, z)


def _quaternion_normalized(q):
    norm = math.sqrt(sum(c * c for c in q))
    if not math.isfinite(norm) or norm <= 0.0:
        raise ValueError("quaternion must be finite and non-zero")
    return tuple(c / norm for c in q)


def move_pose_by_odometry(position, yaw, odom_start, odom_end):
    """Move a global fix from its scan to now by the odometry, in 3D.

    ``position`` (x, y, z) and ``yaw`` (rad) are the fix in the map at the time of
    ``odom_start``; ``odom_start`` and ``odom_end`` are odom -> base as
    ``((x, y, z), (qx, qy, qz, qw))``. Map and odom are taken to differ by a
    translation and a yaw (both gravity-aligned, as the global search assumes when it
    levels the scan with the odometry): the position moves as by planar motion plus
    the height change, and the orientation is the odometry's at ``odom_end`` turned
    by that yaw. So it carries the roll and pitch the base has now, not the ones its
    scan was levelled with, which are stale after the sensor tilted. Returns
    ``((x, y, z), (qx, qy, qz, qw))``.
    """
    start_position, start_rotation = (
        odom_start[0],
        _quaternion_normalized(odom_start[1]),
    )
    end_position, end_rotation = odom_end[0], _quaternion_normalized(odom_end[1])
    offset = _wrap_angle_rad(yaw - yaw_from_quaternion(start_rotation))
    turn = (0.0, 0.0, math.sin(offset * 0.5), math.cos(offset * 0.5))
    moved = _quaternion_rotate(
        turn, tuple(e - s for e, s in zip(end_position, start_position))
    )
    return (
        tuple(p + m for p, m in zip(position, moved)),
        _quaternion_normalized(_quaternion_multiply(turn, end_rotation)),
    )


def yaw_from_quaternion(q) -> float:
    """ZYX yaw (rad) of quaternion (x, y, z, w)."""
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def global_fix_position_std(
    trusted_std_m: float,
    default_std_m: float,
    refined: bool,
    odometry_compensated: bool,
) -> float:
    """Position std to publish a global fix with.

    The trusted std (a localizer with a matching
    seed_correction_guard_trusted_start_position_std_m holds the fix to the odometry
    from the first scan) only for an NDT-refined fix that odometry moved from its
    scan to now; a fix that is not refined, or was published where odometry
    could not move it, gets the default std, so the localizer may still correct it.
    """
    if (
        math.isfinite(trusted_std_m)
        and trusted_std_m > 0.0
        and refined
        and odometry_compensated
    ):
        return trusted_std_m
    return default_std_m


def apply_planar_motion(
    pose: tuple[float, float, float], motion: tuple[float, float, float]
) -> tuple[float, float, float]:
    """Move planar ``pose`` by ``motion`` expressed in the pose's own frame."""
    cos_yaw = math.cos(pose[2])
    sin_yaw = math.sin(pose[2])
    return (
        pose[0] + cos_yaw * motion[0] - sin_yaw * motion[1],
        pose[1] + sin_yaw * motion[0] + cos_yaw * motion[1],
        _wrap_angle_rad(pose[2] + motion[2]),
    )


def registration_high_confidence(
    params: StartupParams,
    fitness: float | None,
) -> bool:
    """True when NDT fitness alone is strong enough to skip BBS-style ambiguity gates."""
    threshold = params.registration_fitness_high_confidence_threshold
    if not math.isfinite(threshold) or threshold > 1.0e6:
        return False
    if fitness is None or not math.isfinite(fitness):
        return False
    return float(fitness) <= threshold


# Two candidates whose registrations end this close are one answer.
SAME_REFINED_POSE_M = 1.0
SAME_REFINED_POSE_DEG = 10.0


def same_refined_pose(first: dict, second: dict) -> bool:
    """Whether the registrations of two candidates, both reported, ended at one pose."""
    a, b = first.get("refined"), second.get("refined")
    if not a or not b:
        return False
    turned = math.radians(float(a["yaw_deg"]) - float(b["yaw_deg"]))
    return (
        math.hypot(float(a["x"]) - float(b["x"]), float(a["y"]) - float(b["y"]))
        <= SAME_REFINED_POSE_M
        and math.degrees(abs(math.remainder(turned, math.tau))) <= SAME_REFINED_POSE_DEG
    )


def alternative_registration_fitness(
    candidates: Sequence[dict], min_separation_m: float, index: int = 0
) -> float | None:
    """Best finite NDT fitness among candidates away from candidate ``index``.

    A candidate that started away but registered to the same pose is no alternative.
    """
    if index >= len(candidates):
        return None
    reference = candidates[index]
    best = None
    for other_index, candidate in enumerate(candidates):
        if other_index == index:
            continue
        fitness = candidate.get("registration_fitness")
        if fitness is None or not math.isfinite(float(fitness)):
            continue
        separation = math.hypot(
            float(candidate["x"]) - float(reference["x"]),
            float(candidate["y"]) - float(reference["y"]),
        )
        if separation < min_separation_m or same_refined_pose(reference, candidate):
            continue
        if best is None or float(fitness) < best:
            best = float(fitness)
    return best


def refined_alternative_registration_fitness(
    candidates: Sequence[dict],
    min_separation_m: float,
    min_yaw_deg: float,
    index: int = 0,
) -> float | None:
    """Best finite NDT fitness among refined candidates at another pose than ``index``.

    Only for a refined candidate ``index``; another pose is ``min_separation_m``
    away or turned by ``min_yaw_deg``. A negative bound turns the check off.
    """
    if min_separation_m < 0.0 or min_yaw_deg < 0.0 or index >= len(candidates):
        return None
    reference = candidates[index]
    if not reference.get("registration_refined"):
        return None
    best = None
    for other_index, candidate in enumerate(candidates):
        if other_index == index or not candidate.get("registration_refined"):
            continue
        fitness = candidate.get("registration_fitness")
        if fitness is None or not math.isfinite(float(fitness)):
            continue
        separation = math.hypot(
            float(candidate["x"]) - float(reference["x"]),
            float(candidate["y"]) - float(reference["y"]),
        )
        turn = math.degrees(
            _angle_error_rad(
                math.radians(float(candidate["yaw_deg"])),
                math.radians(float(reference["yaw_deg"])),
            )
        )
        if separation < min_separation_m and turn < min_yaw_deg:
            continue
        if best is None or float(fitness) < best:
            best = float(fitness)
    return best


def turned_refined_alternative_registration_fitness(
    candidates: Sequence[dict], min_yaw_deg: float, index: int = 0
) -> float | None:
    """Best finite NDT fitness among refined candidates turned ``min_yaw_deg`` from ``index``.

    The turned part of refined_alternative_registration_fitness: the room seen the
    other way round, wherever it lies.
    """
    return refined_alternative_registration_fitness(
        candidates, math.inf, min_yaw_deg, index
    )


def registration_distinctiveness_judged(
    params: StartupParams,
    top_fitness: float | None,
    alternative_fitness: float | None,
) -> bool:
    """Whether NDT fitness can tell the top candidate from the best one elsewhere.

    The 2D score margin is then not needed: in a small room the BBS scores of
    many candidates saturate near 1, and the top two are often the same place
    in two headings, so the margin rejected fixes whose NDT fitness was 10-20
    times better than anywhere else (Unitree Go2, JEPLO capture room).
    """
    return (
        params.max_registration_fitness_ratio > 0.0
        and top_fitness is not None
        and alternative_fitness is not None
        and math.isfinite(top_fitness)
        and math.isfinite(alternative_fitness)
    )


def registration_ambiguous(
    params: StartupParams,
    top_fitness: float | None,
    alternative_fitness: float | None,
) -> bool:
    """True when the top candidate does not register clearly better than elsewhere."""
    ratio = params.max_registration_fitness_ratio
    if ratio <= 0.0 or top_fitness is None or alternative_fitness is None:
        return False
    if not math.isfinite(top_fitness) or not math.isfinite(alternative_fitness):
        return False
    return top_fitness > ratio * alternative_fitness


def distinct_near_answer(
    candidates: Sequence[dict], params: StartupParams, max_fitness: float
) -> dict | None:
    """The top of a search around a prior, if it registers well and only there."""
    if max_fitness <= 0.0 or not candidates:
        return None
    top = candidates[0]
    fitness = top.get("registration_fitness")
    if fitness is None or not float(fitness) <= max_fitness:
        return None
    alternative = alternative_registration_fitness(
        candidates, params.registration_alternative_min_separation_m
    )
    return None if registration_ambiguous(params, float(fitness), alternative) else top


def closer_answer(
    closer: Sequence[dict],
    others: Sequence[dict],
    params: StartupParams,
    max_fitness: float,
) -> list[dict]:
    """The candidates of a smaller search, if its top stands alone among all of them.

    The smaller search cannot see a similar place outside its area, so its top must
    also register clearly better than everything the wider searches found.
    """
    if distinct_near_answer([*closer, *others], params, max_fitness) is None:
        return []
    return list(closer)


def consensus_bounds(params: StartupParams, refined: bool) -> tuple[float, float]:
    """Translation (m, before the per-metre term) and yaw (deg) two fixes must meet."""
    translation = params.global_consensus_translation_m
    yaw = params.global_consensus_yaw_deg
    if refined:
        if params.global_consensus_refined_translation_m >= 0.0:
            translation = min(
                translation, params.global_consensus_refined_translation_m
            )
        if params.global_consensus_refined_yaw_deg >= 0.0:
            yaw = min(yaw, params.global_consensus_refined_yaw_deg)
    return translation, yaw


def _consensus_consistent(
    params: StartupParams,
    pose: tuple[float, float, float],
    reference: tuple[float, float, float],
    travelled_m: float = 0.0,
    refined: bool = False,
) -> bool:
    translation, yaw = consensus_bounds(params, refined)
    return (
        math.hypot(pose[0] - reference[0], pose[1] - reference[1])
        <= translation + params.global_consensus_translation_per_odom_m * travelled_m
        and math.degrees(_angle_error_rad(pose[2], reference[2])) <= yaw
    )


def _odom_fix_usable(params: StartupParams, obs: StartupObservation) -> bool:
    return (
        bool(obs.query_candidate_scores)
        and params.global_consensus_samples > 1
        and obs.query_odom_pose is not None
        and obs.query_top_pose is not None
        and obs.query_scan_stamp_sec is not None
        and obs.query_candidate_age_sec is not None
        and math.isfinite(obs.query_candidate_age_sec)
        and obs.query_candidate_age_sec <= params.max_candidate_age_sec
    )


def _odom_agreements(
    params: StartupParams,
    state: StartupState,
    obs: StartupObservation,
    gated_only: bool,
    near_alias_too: bool = False,
    refined_only: bool = False,
) -> int:
    """Earlier fixes (from other scans) that, moved by odometry, match this fix.

    With gated_only, only gated fixes count, and near-alias fixes as well with
    near_alias_too. With refined_only, only fixes held to the refined bounds count:
    the wide bound can hold this fix and its alternative 1-2 m away alike.
    """
    return sum(
        anchor.scan_stamp_sec < obs.query_scan_stamp_sec - 1.0e-9
        and (anchor.gated or not gated_only or (near_alias_too and anchor.near_alias))
        and (not refined_only or (anchor.refined and obs.query_top_refined))
        and _consensus_consistent(
            params,
            obs.query_top_pose,
            apply_planar_motion(anchor.map_from_odom, obs.query_odom_pose),
            math.hypot(
                obs.query_odom_pose[0] - anchor.odom_pose[0],
                obs.query_odom_pose[1] - anchor.odom_pose[1],
            ),
            refined=anchor.refined and obs.query_top_refined,
        )
        for anchor in state.consensus_odom_anchors
    )


def _remember_odom_fix(
    params: StartupParams,
    state: StartupState,
    obs: StartupObservation,
    gated: bool,
    near_alias: bool = False,
) -> StartupState:
    if any(
        anchor.scan_stamp_sec >= obs.query_scan_stamp_sec - 1.0e-9
        for anchor in state.consensus_odom_anchors
    ):
        return state
    anchor = OdomAnchor(
        map_from_odom=apply_planar_motion(
            obs.query_top_pose,
            planar_motion_between(obs.query_odom_pose, (0.0, 0.0, 0.0)),
        ),
        odom_pose=obs.query_odom_pose,
        scan_stamp_sec=obs.query_scan_stamp_sec,
        gated=gated,
        refined=obs.query_top_refined,
        near_alias=near_alias,
    )
    return replace(
        state,
        consensus_odom_anchors=(*state.consensus_odom_anchors, anchor)[
            -params.global_consensus_history :
        ],
    )


def _refund_attempt_after_travel(
    params: StartupParams, state: StartupState, obs: StartupObservation
) -> StartupState:
    odom = obs.query_odom_pose
    if odom is None:
        return state
    previous = state.last_answer_odom_pose
    refund = (
        previous is not None
        and math.hypot(odom[0] - previous[0], odom[1] - previous[1])
        >= params.global_attempt_refund_travel_m
    )
    return replace(
        state,
        global_attempts=max(0, state.global_attempts - 1)
        if refund
        else state.global_attempts,
        last_answer_odom_pose=odom,
    )


def _publish_confirmed_fix(
    params: StartupParams, state: StartupState, obs: StartupObservation
) -> StartupDecision:
    verifying = replace(
        state,
        name=STATE_VERIFYING,
        source="global",
        deadline_sec=obs.now_sec + params.verification_timeout_sec,
        confirmation_samples=0,
    )
    return StartupDecision(
        ACTION_PUBLISH_GLOBAL, "global_candidate_accepted", verifying
    )


def decide_startup(
    params: StartupParams, state: StartupState, obs: StartupObservation
) -> StartupDecision:
    if state.name == STATE_ACTIVE:
        return StartupDecision(ACTION_ACTIVE, "tracking", state)
    if state.name == STATE_NEEDS_OPERATOR:
        confirmations = state.confirmation_samples
        if obs.diagnostic_fresh:
            good = verification_sample_good(
                obs.tracking_good, obs.fitness, obs.inlier_ratio, params
            )
            confirmations = confirmations + 1 if good else 0
            state = replace(state, confirmation_samples=confirmations)
            if confirmations >= params.verification_samples:
                active = replace(
                    state, name=STATE_ACTIVE, source="manual", deadline_sec=None
                )
                return StartupDecision(ACTION_ACTIVE, "manual_pose_verified", active)
        return StartupDecision(ACTION_NEEDS_OPERATOR, "manual_pose_required", state)

    if state.name == STATE_WAITING_FOR_SCAN:
        if not obs.scan_ready:
            return StartupDecision(ACTION_WAIT, "waiting_for_scan", state)
        if obs.preconfigured_pose_available:
            next_state = replace(
                state,
                name=STATE_VERIFYING,
                source="explicit",
                deadline_sec=obs.now_sec + params.verification_timeout_sec,
                confirmation_samples=0,
            )
            return StartupDecision(ACTION_WAIT, "verifying_explicit_pose", next_state)
        if obs.saved_pose_available and not state.saved_attempted:
            next_state = replace(
                state,
                name=STATE_VERIFYING,
                source="saved",
                deadline_sec=obs.now_sec + params.verification_timeout_sec,
                saved_attempted=True,
                confirmation_samples=0,
            )
            return StartupDecision(
                ACTION_PUBLISH_SAVED, "saved_pose_available", next_state
            )
        if obs.global_available:
            return _query(params, state, obs.now_sec, "query_global_startup")
        return _operator(state, "no_safe_automatic_source")

    if state.name == STATE_QUERYING_GLOBAL:
        if obs.query_candidate_scores is None:
            if state.deadline_sec is not None and obs.now_sec > state.deadline_sec:
                if obs.query_in_flight:
                    return _operator(state, "global_query_timeout")
                return _query(params, state, obs.now_sec, "query_timeout_retry")
            return StartupDecision(ACTION_WAIT, "awaiting_global_query", state)
        scores = obs.query_candidate_scores
        state = _refund_attempt_after_travel(params, state, obs)
        odom_fix = _odom_fix_usable(params, obs)
        ambiguous_nearby = registration_ambiguous(
            params,
            obs.query_top_registration_fitness,
            obs.query_refined_alternative_registration_fitness,
        )
        if (
            odom_fix
            and _odom_agreements(
                params, state, obs, gated_only=True, refined_only=ambiguous_nearby
            )
            + 1
            >= params.global_consensus_samples
        ):
            # Matching where an earlier gated fix has moved to is stronger evidence
            # than this scan's own score or distinctiveness.
            return _publish_confirmed_fix(params, state, obs)
        # A fix that fails the gates below may still confirm a later gated one.
        retry_state = (
            _remember_odom_fix(params, state, obs, gated=False) if odom_fix else state
        )
        if (
            not scores
            or not math.isfinite(scores[0])
            or scores[0] < params.min_candidate_score
        ):
            return _query(params, retry_state, obs.now_sec, "weak_candidate_retry")
        high_confidence = registration_high_confidence(
            params, obs.query_top_registration_fitness
        )
        if (
            not high_confidence
            and not registration_distinctiveness_judged(
                params,
                obs.query_top_registration_fitness,
                obs.query_alternative_registration_fitness,
            )
            and len(scores) > 1
            and math.isfinite(scores[1])
            and scores[0] - scores[1] < params.min_score_margin
        ):
            return _query(params, retry_state, obs.now_sec, "ambiguous_candidate_retry")
        ambiguous_elsewhere = registration_ambiguous(
            params,
            obs.query_top_registration_fitness,
            obs.query_alternative_registration_fitness,
        )
        if not high_confidence and (ambiguous_elsewhere or ambiguous_nearby):
            if (
                odom_fix
                and params.global_consensus_near_alias_samples > 1
                and obs.query_top_refined
                and not ambiguous_elsewhere
                and not registration_ambiguous(
                    params,
                    obs.query_top_registration_fitness,
                    obs.query_refined_turned_alternative_registration_fitness,
                )
            ):
                # Only an alternative along the room at the same heading: let
                # repeated views of it decide.
                agreeing = _odom_agreements(
                    params,
                    state,
                    obs,
                    gated_only=True,
                    near_alias_too=True,
                    refined_only=True,
                )
                if agreeing + 1 >= params.global_consensus_near_alias_samples:
                    return _publish_confirmed_fix(params, state, obs)
                retry_state = _remember_odom_fix(
                    params, state, obs, gated=False, near_alias=True
                )
            return _query(
                params, retry_state, obs.now_sec, "ambiguous_registration_retry"
            )
        if (
            obs.query_candidate_age_sec is None
            or not math.isfinite(obs.query_candidate_age_sec)
            or obs.query_candidate_age_sec > params.max_candidate_age_sec
        ):
            return _query(params, state, obs.now_sec, "stale_candidate_retry")
        if obs.query_top_pose is None or obs.query_scan_stamp_sec is None:
            return _query(params, state, obs.now_sec, "candidate_pose_or_stamp_missing")
        if high_confidence:
            next_state = replace(
                state,
                name=STATE_VERIFYING,
                source="global",
                deadline_sec=obs.now_sec + params.verification_timeout_sec,
                confirmation_samples=0,
            )
            return StartupDecision(
                ACTION_PUBLISH_GLOBAL,
                "global_registration_high_confidence",
                next_state,
            )
        if odom_fix:
            agreeing = _odom_agreements(params, state, obs, gated_only=False)
            remembered = _remember_odom_fix(params, state, obs, gated=True)
            if agreeing + 1 >= params.global_consensus_samples:
                return _publish_confirmed_fix(params, remembered, obs)
            reason = (
                "global_consensus_mismatch_retry"
                if state.consensus_odom_anchors
                else "global_consensus_primed"
            )
            return _query(params, remembered, obs.now_sec, reason)
        if state.consensus_samples == 0 or state.consensus_pose is None:
            primed = replace(
                state,
                consensus_samples=1,
                consensus_pose=obs.query_top_pose,
                consensus_scan_stamp_sec=obs.query_scan_stamp_sec,
                consensus_refined=obs.query_top_refined,
            )
            if params.global_consensus_samples > 1:
                return _query(params, primed, obs.now_sec, "global_consensus_primed")
        else:
            if (
                state.consensus_scan_stamp_sec is None
                or obs.query_scan_stamp_sec <= state.consensus_scan_stamp_sec + 1.0e-9
            ):
                return StartupDecision(ACTION_WAIT, "awaiting_fresh_global_scan", state)
            if not _consensus_consistent(
                params,
                obs.query_top_pose,
                state.consensus_pose,
                refined=state.consensus_refined and obs.query_top_refined,
            ):
                restarted = replace(
                    state,
                    consensus_samples=1,
                    consensus_pose=obs.query_top_pose,
                    consensus_scan_stamp_sec=obs.query_scan_stamp_sec,
                    consensus_refined=obs.query_top_refined,
                )
                return _query(
                    params, restarted, obs.now_sec, "global_consensus_mismatch_retry"
                )
            agreed = replace(
                state,
                consensus_samples=state.consensus_samples + 1,
                consensus_pose=obs.query_top_pose,
                consensus_scan_stamp_sec=obs.query_scan_stamp_sec,
                consensus_refined=obs.query_top_refined,
            )
            if agreed.consensus_samples < params.global_consensus_samples:
                return _query(params, agreed, obs.now_sec, "global_consensus_pending")
            state = agreed
        next_state = replace(
            state,
            name=STATE_VERIFYING,
            source="global",
            deadline_sec=obs.now_sec + params.verification_timeout_sec,
            confirmation_samples=0,
        )
        return StartupDecision(
            ACTION_PUBLISH_GLOBAL, "global_candidate_accepted", next_state
        )

    if state.name == STATE_VERIFYING:
        confirmations = state.confirmation_samples
        if obs.diagnostic_fresh:
            good = verification_sample_good(
                obs.tracking_good, obs.fitness, obs.inlier_ratio, params
            )
            confirmations = confirmations + 1 if good else 0
            state = replace(state, confirmation_samples=confirmations)
            if confirmations >= params.verification_samples:
                active = replace(state, name=STATE_ACTIVE, deadline_sec=None)
                return StartupDecision(
                    ACTION_ACTIVE, f"{state.source}_pose_verified", active
                )
        if state.deadline_sec is not None and obs.now_sec > state.deadline_sec:
            if obs.global_available:
                return _query(
                    params, state, obs.now_sec, f"{state.source}_verification_failed"
                )
            return _operator(state, f"{state.source}_verification_failed")
        return StartupDecision(ACTION_WAIT, "verifying_pose", state)

    return _operator(state, "invalid_state")
