#!/usr/bin/env python3
"""ROS-free global localization query logic for the G2 runtime service.

Wraps the BBS_2D engine from make_bbs_relocalization_attempts with occupancy
map loading, scan preparation, and candidate-to-world-pose conversion, so the
runtime node and offline tooling share one code path and the logic stays unit
testable without rclpy.

When ``candidate_source=route_crop`` (opt-in, WP3), candidates come from a
reference trajectory window around the query scan stamp instead of a map-wide
BBS search. Registration scoring ranks the route-local hypotheses.

When ``global_search_engine=bbs3d`` (opt-in), the map-wide search runs as a 3D
branch-and-bound over the voxel maps of 3D-BBS (bbs3d_cpp, built from
src/bbs3d_pybind.cpp and third_party/bbs3d) instead of on the 2D occupancy grid:
its k best poses, at least bbs3d_min_separation_m apart, are NDT-refined and
ranked like the 2D candidates. The default, bbs2d, is unchanged.
"""

from __future__ import annotations

import concurrent.futures
import dataclasses
import math
import os
import sys
import threading
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import g2_candidate_registration_rank_policy as g2_rank
import make_bbs_relocalization_attempts as bbs_engine
import make_route_grid_relocalization_attempts as route_grid

CANDIDATE_SOURCE_BBS = "bbs"
CANDIDATE_SOURCE_ROUTE_CROP = "route_crop"
SUPPORTED_CANDIDATE_SOURCES = frozenset(
    {
        CANDIDATE_SOURCE_BBS,
        CANDIDATE_SOURCE_ROUTE_CROP,
    }
)

GLOBAL_SEARCH_ENGINE_BBS2D = "bbs2d"
GLOBAL_SEARCH_ENGINE_BBS3D = "bbs3d"
SUPPORTED_GLOBAL_SEARCH_ENGINES = frozenset(
    {GLOBAL_SEARCH_ENGINE_BBS2D, GLOBAL_SEARCH_ENGINE_BBS3D}
)


def _candidate_module_dirs(module_name: str) -> list[Path]:
    """Return likely directories for an optional installed pybind11 module."""
    dirs = [
        Path(__file__).resolve().parent,
        Path(sys.argv[0]).absolute().parent,
    ]
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if prefix:
            dirs.append(Path(prefix) / "lib" / "lidar_localization_ros2")
    return dirs


def _append_module_dirs(module_name: str) -> None:
    for directory in _candidate_module_dirs(module_name):
        if directory.is_dir():
            text = str(directory)
            if text not in sys.path:
                sys.path.insert(0, text)


@dataclass(frozen=True)
class GlobalLocalizationConfig:
    z_min_m: float = 0.5
    z_max_m: float = 5.0
    min_range_m: float = 1.0
    # Opt-in (0 = off): the 2D search uses only scan points within this range (m).
    # Points beyond where the map was built match nothing at the right place too, and
    # with them the search takes far longer. ndt_scan_max_range is the registration's.
    max_range_m: float = 0.0
    max_scan_points: int = 512
    angular_resolution_rad: float = math.radians(5.0)
    pyramid_depth: int = 4
    max_candidates: int = 16
    nms_radius_m: float = 2.0
    dilate_cells: int = 1
    seed_z_m: float = 0.0
    registration_seed_z_m: float = 0.0
    # Score a candidate without a height of its own at the map's ground under it
    # plus this sensor height; a negative value uses registration_seed_z_m.
    registration_sensor_height_m: float = -1.0
    # Opt-in: register a candidate also from the tilt of the map's ground there, not
    # only from level, and keep the better fit. Only for a scan that was not levelled
    # (scan_levelled).
    registration_seed_slope: bool = False
    # Opt-in: use the compiled C++ branch-and-bound backend (bbs_cpp) when it is
    # importable. Defaults to False so a stock checkout runs pure Python; if the
    # module is missing the engine logs once and silently falls back to Python.
    use_cpp_backend: bool = False
    # Threads of the C++ BBS search (bbs_cpp); same candidates at any count.
    bbs_num_threads: int = 1
    # Opt-in (0 = off): also search the square of this half-width (m) around the last
    # trusted pose, for a consumer that cannot use the map-wide answer. The grid is cut
    # there: it needs the way the robot can have moved plus what the scan sees.
    near_search_radius_m: float = 0.0
    near_search_retry_radius_m: float = 0.0
    # Finer than the map-wide search, which the small area affords: at 10 deg and 256
    # points the right place was found but often not distinct.
    near_search_angular_resolution_rad: float = math.radians(3.0)
    near_search_max_scan_points: int = 1024
    # Opt-in: register the top candidate again from starts around where it
    # ended (RESTART_*) and report the best fitting one as its refined pose. The fitness
    # it is judged by stays the first one, so no answer is accepted for its restarts.
    registration_restarts: bool = False
    # Opt-in: re-rank BBS candidates by NDT registration fitness against map_path.
    enable_registration_scoring: bool = False
    # Opt-in: report the NDT-refined pose of a converged candidate instead of the raw
    # BBS cell pose. Helps when candidates are coarse (a converged candidate can be
    # metres off while its refinement is exact), but on high-aliasing maps refinement
    # also snaps *wrong* hypotheses to locally-perfect alignments and collapses nearby
    # walk candidates onto one pose — keep it off unless the scenario shows it helps.
    registration_refine_candidates: bool = False
    # Opt-in (0 = off): a scan with fewer points than this in the height band (2D
    # cells at the grid resolution, before the max_scan_points cap) is searched
    # again from the sensor plane up (SPARSE_BAND_*). A sensor mounted low
    # or upside down sees little above it; its few band points match the inflated
    # grid perfectly at many places, and the answers come back metres off.
    sparse_band_min_points: int = 0
    map_path: str | None = None
    registration_score_gate: float = 6.0
    ndt_resolution: float = 1.0
    ndt_step_size: float = 0.1
    ndt_transform_epsilon: float = 0.01
    ndt_max_iterations: int = 30
    ndt_num_threads: int = 1
    # pclomp neighbor search method used by the G2 NDT scorer. "direct7" is the
    # runtime default; "kdtree" is the WP1 A/B baseline. Accepted: kdtree,
    # direct7, direct26, direct1.
    ndt_search_method: str = "direct7"
    ndt_scan_voxel_leaf_size: float = 1.0
    ndt_target_voxel_leaf_size: float = 0.2
    # A radius <= 0 scores every candidate against the whole map, whose NDT target
    # is then prepared once at startup instead of a crop per candidate and query.
    ndt_local_map_radius: float = 150.0
    ndt_min_target_points: int = 100
    # Opt-in (0 = off): score only scan points within this range (m) of the base
    # frame. Returns from beyond where the map was built have no map point near
    # them, and their squared distances outweigh the rest of the fitness score.
    ndt_scan_max_range: float = 0.0
    # Opt-in (0 = off): when no candidate fits clearly best, register them again with
    # only the scan points within this shorter range (m), and use that ranking if one
    # does then. Near points are enough where the map ends close by; elsewhere the
    # far ones tell places apart, so they are tried first.
    ndt_scan_retry_range: float = 0.0
    # Opt-in (WP3): seed candidates from a reference trajectory near the query
    # stamp instead of map-wide BBS. Requires reference_csv and scan_stamp_sec
    # on each query; pair with registration scoring for ranking.
    candidate_source: str = CANDIDATE_SOURCE_BBS
    reference_csv: str | None = None
    route_time_radius_sec: float = 20.0
    route_min_spacing_m: float = 8.0
    route_max_poses: int = 32
    route_yaw_offsets_deg: str = "-15,0,15"
    route_lateral_offsets_m: str = "-2,0,2"
    route_longitudinal_offsets_m: str = "-1,0,1"
    # Map-wide search engine: "bbs2d" (branch-and-bound on the 2D occupancy grid,
    # the default) or "bbs3d" (3D branch-and-bound over the 3D-BBS voxel maps of
    # map_path, for multi-level maps; docs/global_localization.md). bbs3d needs
    # map_path and the bbs3d_cpp module; without them the engine records why and
    # keeps the 2D search.
    global_search_engine: str = GLOBAL_SEARCH_ENGINE_BBS2D
    # Finest voxel edge and number of coarser levels (each twice the size).
    bbs3d_min_level_res_m: float = 0.5
    bbs3d_max_level: int = 6
    # The map is thinned to voxel centroids of this edge before the voxel maps are
    # built (once per map load); the scan likewise, after the range filter.
    bbs3d_map_leaf_m: float = 0.1
    bbs3d_scan_leaf_m: float = 0.5
    bbs3d_scan_min_range_m: float = 1.0
    bbs3d_scan_max_range_m: float = 30.0
    # Roll and pitch searched within +-this (the scan is levelled already).
    bbs3d_max_tilt_rad: float = 0.02
    # Answers per query, each at least bbs3d_min_separation_m (3D) from every
    # better one, so the startup's nearby-alternative checks have candidates.
    bbs3d_top_k: int = 8
    bbs3d_min_separation_m: float = 3.0
    # Absolute score floor (share of scan points in occupied voxels) and, once
    # the best answer is found, the share of its score the others need.
    bbs3d_min_score_ratio: float = 0.0
    bbs3d_relative_score_floor: float = 0.9
    # Refuse the search's answers when fewer scan points than this remain after
    # the range crop and bbs3d_scan_leaf_m (0 = off). A scan of few points (facing
    # a wall, open ground, mostly blocked) fits many places with a high score.
    bbs3d_min_scan_points: int = 0
    # Hard limits of one search: wall time and open nodes (32 bytes each). A
    # search that hits one returns the answers found so far, possibly none.
    bbs3d_timeout_sec: float = 10.0
    bbs3d_max_queue_nodes: int = 4000000
    bbs3d_num_threads: int = 4


# The sparse-band search: the band starts at the sensor plane, with more scan
# points and candidates, and NDT-refined poses (experiments/go2_wide_map_global_init).
SPARSE_BAND_Z_MIN_M = 0.0
SPARSE_BAND_MAX_SCAN_POINTS = 1024
SPARSE_BAND_MAX_CANDIDATES = 32


# pclomp::NeighborSearchMethod values used by g2_ndt_score.MapNdtScorer.
PCLOMP_SEARCH_METHOD_VALUES = {
    "kdtree": 0,
    "direct26": 1,
    "direct7": 2,
    "direct1": 3,
}


def quaternion_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(norm) or norm < 1.0e-9:
        return np.eye(3)
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def level_attitude(rotation: np.ndarray) -> tuple[float, float, np.ndarray]:
    """Roll and pitch (ZYX) of a frame whose orientation in a gravity-aligned frame
    is rotation, and Ry(pitch) @ Rx(roll), which levels points of that frame while
    keeping its heading. The 2D global search needs level scans: an upside-down
    LiDAR (Unitree Go2) otherwise yields a mirrored scan.
    """
    pitch = math.asin(max(-1.0, min(1.0, -float(rotation[2, 0]))))
    roll = math.atan2(float(rotation[2, 1]), float(rotation[2, 2]))
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    return roll, pitch, ry @ rx


# A registration is clear when it fits this well (mean squared distance, m^2) and at
# most half as badly as every candidate of another place.
CLEAR_MAX_FITNESS = 1.5
RETRY_MAX_FITNESS = 0.5
CLEAR_FITNESS_RATIO = 0.5
CLEAR_MIN_SEPARATION_M = 5.0


def fits_clearly_best(ranked, max_fitness: float) -> bool:
    """Whether the first of the registered candidates names one place."""

    def fitness(candidate) -> float:
        value = candidate.registration_fitness
        return math.inf if value is None or not math.isfinite(value) else value

    if not ranked or fitness(ranked[0]) > max_fitness:
        return False
    best = ranked[0]
    return all(
        fitness(best) <= CLEAR_FITNESS_RATIO * fitness(other)
        for other in ranked[1:]
        if math.hypot(other.x_m - best.x_m, other.y_m - best.y_m)
        > CLEAR_MIN_SEPARATION_M
    )


def registration_scan_points(points_xyz, max_range_m: float):
    """Scan points the registration scores: those within max_range_m, if positive."""
    if max_range_m <= 0.0 or not math.isfinite(max_range_m) or not len(points_xyz):
        return points_xyz
    points = np.asarray(points_xyz, dtype=np.float64)
    return points[np.einsum("ij,ij->i", points, points) <= max_range_m * max_range_m]


def normalize_candidate_source(value: str) -> str:
    key = str(value).strip().lower()
    if key not in SUPPORTED_CANDIDATE_SOURCES:
        raise ValueError(
            "candidate_source must be one of "
            + ", ".join(sorted(SUPPORTED_CANDIDATE_SOURCES))
            + "; got "
            + key
        )
    return key


def normalize_global_search_engine(value: str) -> str:
    key = str(value).strip().lower()
    if key not in SUPPORTED_GLOBAL_SEARCH_ENGINES:
        raise ValueError(
            "global_search_engine must be one of "
            + ", ".join(sorted(SUPPORTED_GLOBAL_SEARCH_ENGINES))
            + "; got "
            + key
        )
    return key


def bbs3d_scorer_error(registration_scoring_error) -> str:
    """Why a bbs3d query is refused when no registration scorer is loaded."""
    reason = registration_scoring_error or "enable_registration_scoring is false"
    return (
        "global_search_engine=bbs3d needs NDT refinement: set "
        "enable_registration_scoring true and build g2_ndt_score "
        f"({reason})"
    )


def validate_bbs3d_config(config) -> None:
    """Raise ValueError for bbs3d settings that cannot bound or run a search."""
    problems = []
    if not (config.bbs3d_min_level_res_m > 0.0):
        problems.append("bbs3d_min_level_res_m must be > 0")
    if not 0 <= config.bbs3d_max_level <= 16:
        problems.append("bbs3d_max_level must be 0-16")
    if config.bbs3d_top_k < 1:
        problems.append("bbs3d_top_k must be >= 1")
    if not (config.bbs3d_min_separation_m >= 0.0):
        problems.append("bbs3d_min_separation_m must be >= 0")
    if not (0.0 <= config.bbs3d_relative_score_floor <= 1.0):
        problems.append("bbs3d_relative_score_floor must be 0-1")
    if not (0.0 <= config.bbs3d_min_score_ratio <= 1.0):
        problems.append("bbs3d_min_score_ratio must be 0-1")
    if config.bbs3d_min_scan_points < 0:
        problems.append("bbs3d_min_scan_points must be >= 0")
    if not (config.bbs3d_timeout_sec > 0.0 and math.isfinite(config.bbs3d_timeout_sec)):
        problems.append("bbs3d_timeout_sec must be a finite time > 0")
    if config.bbs3d_max_queue_nodes < 1:
        problems.append("bbs3d_max_queue_nodes must be >= 1")
    if config.bbs3d_num_threads < 1:
        problems.append("bbs3d_num_threads must be >= 1")
    if not (config.bbs3d_scan_max_range_m > config.bbs3d_scan_min_range_m >= 0.0):
        problems.append(
            "bbs3d_scan_max_range_m must exceed bbs3d_scan_min_range_m >= 0"
        )
    if problems:
        raise ValueError("; ".join(problems))


MAX_SEARCH_NICE = 19


def lower_thread_priority(nice: int) -> str | None:
    """Raise the nice value of the calling thread to NICE; None, or why it failed.

    On Linux a nice value belongs to a thread, not a process, and a thread the
    calling thread starts afterwards (the OpenMP team of a scoring alignment or of
    the 3D search) inherits it. Raising it needs no privilege; undoing it does.
    """
    if nice <= 0:
        return None
    try:
        os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), nice)
    except (AttributeError, OSError) as exc:
        return str(exc)
    return None


class SearchRunner:
    """Runs the blocking G2 search on a thread of its own, below the other nodes.

    A query is a few seconds of compute that the odometry and the localizer, on
    the same few cores, would rather have: with ``nice`` > 0 it runs on one
    dedicated thread at that nice value (the service callback waits for it),
    so it takes the cores they leave idle and gives way when they ask. With 0 the
    callable runs on the calling thread, as before.
    """

    def __init__(self, nice: int = 0) -> None:
        if not 0 <= nice <= MAX_SEARCH_NICE:
            raise ValueError(f"search_nice must be 0-{MAX_SEARCH_NICE}")
        self.nice = int(nice)
        self.error: str | None = None
        self._executor = None
        if self.nice > 0:
            self._executor = concurrent.futures.ThreadPoolExecutor(
                max_workers=1,
                thread_name_prefix="g2_search",
                initializer=self._lower_priority,
            )

    def _lower_priority(self) -> None:
        self.error = lower_thread_priority(self.nice)

    def run(self, function, *args, **kwargs):
        if self._executor is None:
            return function(*args, **kwargs)
        return self._executor.submit(function, *args, **kwargs).result()

    def shutdown(self) -> None:
        if self._executor is not None:
            self._executor.shutdown(wait=False)


def resident_set_mb() -> float | None:
    """Current resident set size of this process (VmRSS), MB, or None."""
    try:
        with open("/proc/self/status", encoding="ascii") as stream:
            for line in stream:
                if line.startswith("VmRSS:"):
                    return float(line.split()[1]) / 1024.0
    except (OSError, ValueError, IndexError):
        pass
    return None


def parse_float_list(raw: str) -> list[float]:
    return route_grid._parse_float_list(raw)


def resolve_pclomp_search_method(value: str) -> int:
    key = str(value).strip().lower()
    try:
        return PCLOMP_SEARCH_METHOD_VALUES[key]
    except KeyError:
        raise ValueError(
            "ndt_search_method must be one of "
            + ", ".join(sorted(PCLOMP_SEARCH_METHOD_VALUES))
            + "; got "
            + key
        ) from None


@dataclass(frozen=True)
class GlobalLocalizationCandidate:
    x_m: float
    y_m: float
    z_m: float
    yaw_rad: float
    score: float
    hit_count: int
    point_count: int
    bbs_score: float
    registration_fitness: float | None = None
    registration_converged: bool | None = None
    # Whether the pose is the NDT-refined one rather than the BBS cell's.
    registration_refined: bool = False
    # Where NDT converged from this candidate: x, y, z, roll, pitch, yaw (ZYX, of the
    # levelled scan). The fitness is this pose's; None if it did not converge.
    refined_pose: tuple[float, float, float, float, float, float] | None = None
    # Fitness of refined_pose where registration_restarts found a better one.
    refined_fitness: float | None = None


@dataclass(frozen=True)
class GlobalLocalizationResult:
    candidates: list[GlobalLocalizationCandidate]
    scan_point_count: int
    registration_scoring_enabled: bool = False
    registration_scoring_backend: str | None = None
    registration_scoring_error: str | None = None
    candidate_source: str = CANDIDATE_SOURCE_BBS
    route_crop_error: str | None = None
    # True when the height band was sparse and the sparse-band search answered.
    sparse_band_search: bool = False
    # The engine that answered the map-wide search, its limits as they played
    # out (bbs3d: timed_out, queue_capped, elapsed_ms, ...), and why it did not
    # answer (e.g. busy).
    global_search_engine: str = GLOBAL_SEARCH_ENGINE_BBS2D
    search_info: dict | None = None
    search_error: str | None = None


@dataclass(frozen=True)
class GridArea:
    """A part of the occupancy grid that one BBS search covers."""

    occupancy_map: object
    matching_grid: np.ndarray
    # The C++ search with this grid's pyramid built once; None for a cut-out.
    map_searcher: object = None


class TrustedPose:
    """The last pose of a localizer that registered well on the map for a while.

    A pose counts after `samples` accepted scans in a row, each with at least
    `min_inlier_ratio` of its points on the map. A lost localizer does not move it.
    Nor does one that was reset, until the reset is verified (hold, release): it can
    track a place that only looks alike just as well.
    """

    def __init__(self, min_inlier_ratio: float = 0.5, samples: int = 10) -> None:
        self.min_inlier_ratio = min_inlier_ratio
        self.samples = samples
        self.pose = None  # (stamp, x, y)
        self._held = False
        self._trusted = deque(maxlen=200)  # The last values of pose.
        self._good = 0
        self._recent = deque(maxlen=50)

    def observe_alignment(
        self, stamp_sec: float, accepted: bool, inlier_ratio: float
    ) -> None:
        good = accepted and inlier_ratio >= self.min_inlier_ratio
        self._good = self._good + 1 if good else 0
        if self._good < self.samples or self._held:
            return
        # Not a newer pose: a wrong /initialpose can arrive before the last good scan.
        # Nor the last to arrive: a reset is answered with the stamp of an older scan.
        poses = [pose for pose in self._recent if pose[0] <= stamp_sec + 1.0e-3]
        if poses:
            self.pose = max(poses, key=lambda pose: pose[0])
            self._trusted.append(self.pose)

    def observe_pose(self, stamp_sec: float, x: float, y: float) -> None:
        self._recent.append((stamp_sec, x, y))

    def hold(self, last_stamp_sec: float | None) -> None:
        """Keep the pose, or go back to the one trusted at LAST_STAMP_SEC.

        The word of a reset can arrive after scans that were matched from it.
        """
        self._held = True
        if last_stamp_sec is None:
            return
        while self._trusted and self._trusted[-1][0] > last_stamp_sec + 1.0e-3:
            self._trusted.pop()
        self.pose = self._trusted[-1] if self._trusted else None

    def release(self) -> None:
        self._held = False


# One stretch of road that looks alike can fill the list of the search around a place, and
# the right one, which only the registration tells apart, is left out. So the search looks
# for NEAR_CANDIDATE_POOL times as many and adds up to half as many again from there, each
# with fewer than NEAR_CANDIDATES_PER_STRETCH better ones within NEAR_STRETCH_M. None is
# dropped for them: the ones close by tell that an answer is not distinct.
NEAR_CANDIDATE_POOL = 2
NEAR_CANDIDATES_PER_STRETCH = 4
NEAR_STRETCH_M = 20.0


def add_places_apart(candidates, count: int, per_stretch: int, stretch_m: float):
    """The best COUNT of CANDIDATES (best first), and up to COUNT / 2 from elsewhere."""
    kept = list(candidates[:count])
    for candidate in candidates[count:]:
        if len(kept) >= count + count // 2:
            break
        close = sum(
            math.hypot(candidate.x_m - other.x_m, candidate.y_m - other.y_m) < stretch_m
            for other in kept
        )
        if close < per_stretch:
            kept.append(candidate)
    return kept


# A ground more level than this (rad) needs no second start.
MIN_SEED_TILT_RAD = 0.02
# Starts of registration_restarts: along the heading (m), above the ground (m), pitch (rad).
RESTART_ALONG_M = (-1.5, 0.0, 1.5)
RESTART_HEIGHT_M = (-0.5, 0.0, 0.5)
RESTART_PITCH_RAD = (-0.035, 0.0, 0.035)
# A restart that ends farther than this from the candidate's cell is another place.
RESTART_MAX_SHIFT_M = 3.0
# An answer that fits this close to as well elsewhere names no place (the supervisor's and
# the startup's default max_registration_fitness_ratio): its pose is not worth refining.
RESTART_MAX_FITNESS_RATIO = 0.5
RESTART_MIN_SEPARATION_M = 5.0


def _fitness_or_inf(result) -> float:
    """Fitness of a registration result, infinite where it did not converge."""
    if result.converged and math.isfinite(result.fitness):
        return float(result.fitness)
    return float("inf")


def _refined_pose(result):
    pose = (
        float(result.refined_x),
        float(result.refined_y),
        float(result.refined_z),
        # Absent from modules built before these were reported.
        float(getattr(result, "refined_roll", 0.0)),
        float(getattr(result, "refined_pitch", 0.0)),
        float(result.refined_yaw),
    )
    return pose if all(map(math.isfinite, pose)) else None


def rotation_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def base_pose_of_levelled(pose, level_roll: float, level_pitch: float):
    """The base frame's x, y, z, roll, pitch, yaw, from the pose of its scan levelled
    with LEVEL_ROLL and LEVEL_PITCH."""
    x, y, z, roll, pitch, yaw = pose
    rotation = rotation_from_rpy(roll, pitch, yaw) @ rotation_from_rpy(
        level_roll, level_pitch, 0.0
    )
    roll, pitch, _ = level_attitude(rotation)
    return x, y, z, roll, pitch, math.atan2(rotation[1, 0], rotation[0, 0])


def _candidate_from_ranked(
    ranked: g2_rank.RankedG2Candidate,
) -> GlobalLocalizationCandidate:
    return GlobalLocalizationCandidate(
        x_m=ranked.x_m,
        y_m=ranked.y_m,
        z_m=ranked.z_m,
        yaw_rad=ranked.yaw_rad,
        score=ranked.score,
        hit_count=ranked.hit_count,
        point_count=ranked.point_count,
        bbs_score=ranked.bbs_score,
        registration_fitness=ranked.registration_fitness,
        registration_converged=ranked.registration_converged,
        registration_refined=ranked.registration_refined,
        refined_pose=ranked.refined_pose,
    )


def bbs3d_candidates(search_result) -> list[GlobalLocalizationCandidate]:
    """GlobalLocalizationCandidates from a bbs3d_cpp MapSearcher.search() result.

    The pose is map <- levelled base; its yaw is the heading, its z the height
    the 3D search found (registration then starts from it). The score is the
    share of scan points in occupied voxels.
    """
    scan_points = int(search_result.get("scan_points", 0))
    candidates = []
    for item in search_result.get("candidates", []):
        pose = np.asarray(item["pose"], dtype=np.float64)
        score = float(item["score_ratio"])
        candidates.append(
            GlobalLocalizationCandidate(
                x_m=float(pose[0, 3]),
                y_m=float(pose[1, 3]),
                z_m=float(pose[2, 3]),
                yaw_rad=math.atan2(float(pose[1, 0]), float(pose[0, 0])),
                score=score,
                hit_count=int(item["score"]),
                point_count=scan_points,
                bbs_score=score,
            )
        )
    return candidates


class GlobalLocalizationEngine:
    """Loads map assets once and answers repeated scan queries."""

    def __init__(self, config, occupancy_yaml=None, second_occupancy_yaml=None):
        self.config = config
        # Another grid of the same map (say, of another height band): each search
        # looks in both, and registration ranks the candidates together.
        self.second_grid = None
        self.candidate_source = normalize_candidate_source(config.candidate_source)
        self.occupancy_map = None
        self.matching_grid = None
        self.reference_rows = None
        self.route_yaw_offsets_deg = parse_float_list(config.route_yaw_offsets_deg)
        self.route_lateral_offsets_m = parse_float_list(config.route_lateral_offsets_m)
        self.route_longitudinal_offsets_m = parse_float_list(
            config.route_longitudinal_offsets_m
        )

        self.global_search_engine = GLOBAL_SEARCH_ENGINE_BBS2D
        self.global_search_engine_error = None
        self.bbs3d_searcher = None
        self.bbs3d_info = None
        self._bbs3d_lock = threading.Lock()
        requested_engine = normalize_global_search_engine(config.global_search_engine)
        if requested_engine == GLOBAL_SEARCH_ENGINE_BBS3D:
            validate_bbs3d_config(config)

        if self.candidate_source == CANDIDATE_SOURCE_ROUTE_CROP:
            if not config.reference_csv:
                raise ValueError(
                    "reference_csv is required when candidate_source=route_crop"
                )
            self.reference_rows = route_grid.load_reference_rows(
                Path(config.reference_csv)
            )
            self.backend = CANDIDATE_SOURCE_ROUTE_CROP
            self.backend_error = None
            self._search = None
            # A grid supplied alongside the route answers scans from outside the
            # recorded session, which route-crop cannot place.
            if occupancy_yaml is not None:
                self._load_bbs(config, occupancy_yaml)
        else:
            if occupancy_yaml is None:
                raise ValueError("occupancy_yaml is required when candidate_source=bbs")
            self._load_bbs(config, occupancy_yaml)
            self.backend = self._bbs_backend
        if second_occupancy_yaml is not None:
            if self.occupancy_map is None:
                raise ValueError("second_occupancy_yaml needs occupancy_yaml")
            self.second_grid = self._load_grid(config, second_occupancy_yaml)
            if not math.isclose(
                self.second_grid.occupancy_map.resolution_m,
                self.occupancy_map.resolution_m,
            ):
                raise ValueError("the two occupancy grids differ in resolution")
        if config.near_search_radius_m > 0.0 and self.occupancy_map is None:
            raise ValueError("near_search_radius_m needs an occupancy grid")
        if (
            config.near_search_retry_radius_m > 0.0
            and not config.near_search_retry_radius_m < config.near_search_radius_m
        ):
            raise ValueError(
                "near_search_retry_radius_m must be below near_search_radius_m"
            )
        if config.ndt_scan_retry_range > 0.0 and not (
            config.ndt_scan_max_range <= 0.0
            or config.ndt_scan_retry_range < config.ndt_scan_max_range
        ):
            raise ValueError("ndt_scan_retry_range must be below ndt_scan_max_range")
        if requested_engine == GLOBAL_SEARCH_ENGINE_BBS3D:
            self._load_bbs3d(config)
        self._init_registration_scorer(config)

    def _load_bbs3d(self, config):
        """Build the 3D voxel maps of map_path once; on failure keep the 2D search."""
        if self.occupancy_map is None:
            self.global_search_engine_error = (
                "global_search_engine=bbs3d answers the map-wide search, which needs "
                "an occupancy grid here as well (fallback)"
            )
            return
        if not config.map_path:
            self.global_search_engine_error = (
                "global_search_engine=bbs3d needs map_path (the 3D map)"
            )
            return
        try:
            _append_module_dirs("bbs3d_cpp")
            import bbs3d_cpp
        except ImportError as exc:  # pragma: no cover - depends on build
            self.global_search_engine_error = (
                f"bbs3d_cpp is not built or not importable ({exc})"
            )
            return
        rss_before = resident_set_mb()
        try:
            searcher = bbs3d_cpp.MapSearcher(
                str(config.map_path),
                config.bbs3d_map_leaf_m,
                config.bbs3d_min_level_res_m,
                config.bbs3d_max_level,
            )
        except (RuntimeError, ValueError) as exc:
            self.global_search_engine_error = f"bbs3d voxel maps not built ({exc})"
            return
        rss_after = resident_set_mb()
        # Plain values (the bounding box comes back as arrays), so it serializes.
        info = {
            key: value.tolist() if hasattr(value, "tolist") else value
            for key, value in dict(searcher.info()).items()
        }
        info["rss_before_mb"] = rss_before
        info["rss_after_mb"] = rss_after
        self.bbs3d_searcher = searcher
        self.bbs3d_info = info
        self.global_search_engine = GLOBAL_SEARCH_ENGINE_BBS3D
        self.backend = GLOBAL_SEARCH_ENGINE_BBS3D

    def _load_bbs(self, config, occupancy_yaml):
        # Resolve the search backend once. The C++ module (bbs_cpp) is bit-exact
        # to bbs_engine.branch_and_bound_candidates and exposes the same call
        # signature and candidate attributes, so query() is backend-agnostic.
        self._bbs_backend = "python"
        self.backend_error = None
        self._search = bbs_engine.branch_and_bound_candidates
        self._bbs_map_searcher_type = None
        if config.use_cpp_backend:
            try:
                _append_module_dirs("bbs_cpp")
                import bbs_cpp

                self._search = bbs_cpp.branch_and_bound_candidates
                self._bbs_backend = "cpp"
                # A bbs_cpp built before BbsMapSearcher still answers, slower.
                self._bbs_map_searcher_type = getattr(bbs_cpp, "BbsMapSearcher", None)
            except ImportError as exc:  # pragma: no cover - depends on build
                self.backend_error = str(exc)
        grid = self._load_grid(config, occupancy_yaml)
        self.occupancy_map = grid.occupancy_map
        self.matching_grid = grid.matching_grid
        self._bbs_map_searcher = grid.map_searcher

    def _load_grid(self, config, occupancy_yaml) -> GridArea:
        occupancy_map = bbs_engine.load_occupancy_map(Path(occupancy_yaml))
        matching_grid = occupancy_map.occupied
        for _ in range(max(0, config.dilate_cells)):
            matching_grid = bbs_engine._dilate_one_cell(matching_grid)
        make_searcher = self._bbs_map_searcher_type
        return GridArea(
            occupancy_map,
            matching_grid,
            make_searcher(matching_grid, config.pyramid_depth)
            if make_searcher
            else None,
        )

    def _init_registration_scorer(self, config):
        self.registration_scorer = None
        self.registration_scoring_error = None
        self._registration_seed_z_m = config.registration_seed_z_m
        # Set by the caller when the scan was levelled with a gravity-aligned attitude.
        self.scan_levelled = False
        if config.enable_registration_scoring:
            if not config.map_path:
                self.registration_scoring_error = (
                    "map_path required for registration scoring"
                )
            else:
                try:
                    _append_module_dirs("g2_ndt_score")
                    import g2_ndt_score

                    scorer_args = (
                        config.map_path,
                        config.ndt_resolution,
                        config.ndt_step_size,
                        config.ndt_transform_epsilon,
                        config.ndt_max_iterations,
                        config.ndt_num_threads,
                        resolve_pclomp_search_method(config.ndt_search_method),
                        config.ndt_scan_voxel_leaf_size,
                        config.ndt_target_voxel_leaf_size,
                        config.ndt_local_map_radius,
                        config.ndt_min_target_points,
                    )
                    try:
                        self.registration_scorer = g2_ndt_score.MapNdtScorer(
                            *scorer_args
                        )
                    except TypeError:
                        # Older g2_ndt_score builds omit ndt_search_method.
                        self.registration_scorer = g2_ndt_score.MapNdtScorer(
                            config.map_path,
                            config.ndt_resolution,
                            config.ndt_step_size,
                            config.ndt_transform_epsilon,
                            config.ndt_max_iterations,
                            config.ndt_num_threads,
                            config.ndt_scan_voxel_leaf_size,
                            config.ndt_target_voxel_leaf_size,
                            config.ndt_local_map_radius,
                            config.ndt_min_target_points,
                        )
                except ImportError as exc:  # pragma: no cover - depends on build
                    self.registration_scoring_error = str(exc)
                except TypeError as exc:
                    self.registration_scoring_error = str(exc)

    def _registration_seed_z(self, candidate: GlobalLocalizationCandidate) -> float:
        """Height to register a candidate from.

        A candidate's own height wins; a 2D one is seeded at the ground under it
        plus the sensor height, so a map with hills or ramps needs no seed height.
        """
        if math.isfinite(candidate.z_m) and abs(candidate.z_m) > 1.0e-6:
            return candidate.z_m
        sensor_height = self.config.registration_sensor_height_m
        ground_z = getattr(self.registration_scorer, "ground_z", None)
        if sensor_height >= 0.0 and ground_z is not None:
            ground = ground_z(candidate.x_m, candidate.y_m)
            if math.isfinite(ground):
                return ground + sensor_height
        return self._registration_seed_z_m

    def _registration_seed_tilt(self, candidate: GlobalLocalizationCandidate) -> tuple:
        """(roll, pitch) to register a candidate from, or () for level."""
        ground_tilt = getattr(self.registration_scorer, "ground_tilt", None)
        if (
            not self.config.registration_seed_slope
            or self.scan_levelled
            or ground_tilt is None
        ):
            return ()
        return tuple(ground_tilt(candidate.x_m, candidate.y_m, candidate.yaw_rad))

    def _worth_restarting(self, candidates) -> bool:
        """Whether the top candidate can name a place, so that its pose may be used.

        Restarts move only the end of the top's registration, up to RESTART_MAX_SHIFT_M
        from its cell. Another candidate that ends about there may turn out to be the
        same answer, so it does not count against the top here.
        """
        top = candidates[0] if candidates else None
        if top is None or top.registration_fitness is None:
            return False
        if not top.registration_fitness <= self.config.registration_score_gate:
            return False
        for other in candidates[1:]:
            if (
                other.registration_fitness is None
                or top.registration_fitness
                <= RESTART_MAX_FITNESS_RATIO * other.registration_fitness
                or math.hypot(other.x_m - top.x_m, other.y_m - top.y_m)
                < RESTART_MIN_SEPARATION_M
            ):
                continue
            end = other.refined_pose
            if (
                end is None
                or math.hypot(end[0] - top.x_m, end[1] - top.y_m)
                > RESTART_MIN_SEPARATION_M
            ):
                return False
        return True

    def rescore(self, points_xyz, candidates):
        """The candidates of an earlier answer registered with another scan, best first.

        For a scan from the same place: it finds no place the earlier search missed.
        None without registration scoring.
        """
        if self.registration_scorer is None or not candidates:
            return None
        return GlobalLocalizationResult(
            candidates=self._score_with_registration(points_xyz, candidates),
            scan_point_count=len(points_xyz),
            registration_scoring_enabled=True,
            registration_scoring_backend="g2_ndt_score",
            candidate_source=self.candidate_source,
        )

    def _restart_registration(self, points_xyz, result):
        """RESULT with the refined pose of its top candidate from the best restart."""
        if not result.candidates or not hasattr(
            self.registration_scorer, "ground_tilt"
        ):
            return result
        top = result.candidates[0]
        if top.refined_pose is None:
            return result
        x, y, z, _, _, yaw = top.refined_pose
        moved = dataclasses.replace(top, x_m=x, y_m=y, z_m=0.0, yaw_rad=yaw)
        roll, pitch = self._registration_seed_tilt(moved) or (0.0, 0.0)
        if self.config.registration_sensor_height_m >= 0.0:
            z = self._registration_seed_z(moved)
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        ends = self.registration_scorer.score_candidates(
            registration_scan_points(points_xyz, self.config.ndt_scan_max_range),
            [
                (
                    x + cos_yaw * along,
                    y + sin_yaw * along,
                    z + up,
                    yaw,
                    roll,
                    pitch + nose,
                )
                for along in RESTART_ALONG_M
                for up in RESTART_HEIGHT_M
                for nose in RESTART_PITCH_RAD
            ],
        )
        best, best_fitness = None, top.registration_fitness
        for end in ends:
            if (
                _fitness_or_inf(end) < best_fitness
                and math.hypot(end.refined_x - top.x_m, end.refined_y - top.y_m)
                <= RESTART_MAX_SHIFT_M
            ):
                best, best_fitness = end, float(end.fitness)
        if best is None:
            return result
        top = dataclasses.replace(
            top, refined_pose=_refined_pose(best), refined_fitness=best_fitness
        )
        return dataclasses.replace(result, candidates=[top, *result.candidates[1:]])

    def _score_with_registration(
        self,
        points_xyz,
        candidates: list[GlobalLocalizationCandidate],
        refine: bool | None = None,
    ) -> list[GlobalLocalizationCandidate]:
        if self.registration_scorer is None:
            return candidates
        if refine is None:
            refine = self.config.registration_refine_candidates
        ranked = self._register(
            points_xyz, candidates, refine, self.config.ndt_scan_max_range
        )
        retry_range = self.config.ndt_scan_retry_range
        if retry_range <= 0.0 or fits_clearly_best(ranked, CLEAR_MAX_FITNESS):
            return ranked
        near = self._register(points_xyz, candidates, refine, retry_range)
        # With less of the scan a wrong place fits more easily: be stricter.
        return near if fits_clearly_best(near, RETRY_MAX_FITNESS) else ranked

    def _register(
        self,
        points_xyz,
        candidates: list[GlobalLocalizationCandidate],
        refine: bool,
        max_range_m: float,
    ) -> list[GlobalLocalizationCandidate]:
        """CANDIDATES registered with the scan points within max_range_m, best first."""
        score_zs = [self._registration_seed_z(candidate) for candidate in candidates]
        points_xyz = registration_scan_points(points_xyz, max_range_m)
        starts = [
            (candidate.x_m, candidate.y_m, score_z, candidate.yaw_rad)
            for candidate, score_z in zip(candidates, score_zs)
        ]
        tilts = [self._registration_seed_tilt(candidate) for candidate in candidates]
        tilted = [
            i for i, t in enumerate(tilts) if t and math.hypot(*t) >= MIN_SEED_TILT_RAD
        ]
        starts += [(*starts[i], *tilts[i]) for i in tilted]
        # One call, so the scorer can share a map crop among nearby candidates.
        results = list(self.registration_scorer.score_candidates(points_xyz, starts))
        if len(results) != len(starts):
            raise ValueError(
                f"scorer returned {len(results)} results for {len(starts)} starts"
            )
        for i, result in zip(tilted, results[len(candidates) :]):
            if _fitness_or_inf(result) < _fitness_or_inf(results[i]):
                results[i] = result
        ranked = []
        for candidate, score_z, result in zip(candidates, score_zs, results):
            fitness = _fitness_or_inf(result)
            refined = refine and bool(result.converged) and math.isfinite(fitness)
            if refine:
                pose_x, pose_y, pose_z, pose_yaw = (
                    g2_rank.candidate_pose_from_registration(
                        g2_rank.RankedG2Candidate(
                            x_m=candidate.x_m,
                            y_m=candidate.y_m,
                            z_m=candidate.z_m,
                            yaw_rad=candidate.yaw_rad,
                            bbs_score=candidate.bbs_score,
                            registration_fitness=fitness,
                            score=candidate.score,
                            hit_count=candidate.hit_count,
                            point_count=candidate.point_count,
                            registration_converged=bool(result.converged),
                        ),
                        converged=bool(result.converged),
                        fitness=fitness if math.isfinite(fitness) else None,
                        refined_x=float(result.refined_x),
                        refined_y=float(result.refined_y),
                        refined_z=float(result.refined_z),
                        refined_yaw=float(result.refined_yaw),
                    )
                )
            else:
                # Keep the BBS cell and heading, but report the height the
                # candidate was verified at: a 2D candidate has no height of
                # its own, and a reset seeded far from it cannot register.
                pose_x, pose_y, pose_yaw = (
                    candidate.x_m,
                    candidate.y_m,
                    candidate.yaw_rad,
                )
                pose_z = (
                    float(result.refined_z)
                    if math.isfinite(fitness) and math.isfinite(result.refined_z)
                    else score_z
                )
            ranked.append(
                g2_rank.RankedG2Candidate(
                    x_m=pose_x,
                    y_m=pose_y,
                    z_m=pose_z,
                    yaw_rad=pose_yaw,
                    bbs_score=candidate.bbs_score,
                    registration_fitness=fitness,
                    score=candidate.score,
                    hit_count=candidate.hit_count,
                    point_count=candidate.point_count,
                    registration_converged=bool(result.converged),
                    registration_refined=refined,
                    refined_pose=_refined_pose(result)
                    if math.isfinite(fitness)
                    else None,
                )
            )
        reranked = g2_rank.apply_registration_ranking(
            ranked, score_gate=self.config.registration_score_gate
        )
        return [_candidate_from_ranked(item) for item in reranked]

    def _query_route_crop(self, points_xyz, scan_stamp_sec, progress_callback=None):
        config = self.config
        scan_point_count = int(points_xyz.shape[0]) if points_xyz.size else 0
        base_result = {
            "scan_point_count": scan_point_count,
            "registration_scoring_enabled": self.registration_scorer is not None,
            "registration_scoring_backend": (
                "g2_ndt_score" if self.registration_scorer is not None else None
            ),
            "registration_scoring_error": self.registration_scoring_error,
            "candidate_source": self.candidate_source,
        }
        if scan_point_count == 0:
            return GlobalLocalizationResult(candidates=[], **base_result)
        if scan_stamp_sec is None or not math.isfinite(scan_stamp_sec):
            return GlobalLocalizationResult(
                candidates=[],
                route_crop_error="scan_stamp_sec required for route_crop",
                **base_result,
            )

        outside_sec = self._seconds_outside_reference(float(scan_stamp_sec))
        if outside_sec > 0.0:
            # Rows are picked by time, so a scan from another session would only get
            # the nearest end of the route, wherever the robot actually is.
            return GlobalLocalizationResult(
                candidates=[],
                route_crop_error=(
                    f"scan is {outside_sec:.0f} s outside the reference trajectory; "
                    "route-crop only re-localizes within the recorded session, so "
                    "supply an occupancy map for map-wide search"
                ),
                **base_result,
            )

        if progress_callback is not None:
            progress_callback("search", 0, 1)
        route_rows, _nearest = route_grid.select_route_rows(
            self.reference_rows,
            trigger_stamp_sec=float(scan_stamp_sec),
            time_radius_sec=config.route_time_radius_sec,
            min_spacing_m=config.route_min_spacing_m,
            max_route_poses=config.route_max_poses,
        )
        built = route_grid.build_candidates(
            attempt_id="g2_route_crop",
            route_rows=route_rows,
            trigger_stamp_sec=float(scan_stamp_sec),
            source="route_crop",
            longitudinal_offsets_m=self.route_longitudinal_offsets_m,
            lateral_offsets_m=self.route_lateral_offsets_m,
            yaw_offsets_deg=self.route_yaw_offsets_deg,
            max_candidates=config.max_candidates,
        )
        candidates = []
        for row in built:
            candidates.append(
                GlobalLocalizationCandidate(
                    x_m=float(row["pose_x"]),
                    y_m=float(row["pose_y"]),
                    z_m=float(row["pose_z"]),
                    yaw_rad=float(row["yaw_rad"]),
                    score=1.0,
                    hit_count=0,
                    point_count=scan_point_count,
                    bbs_score=1.0,
                )
            )
        if self.registration_scorer is not None:
            if progress_callback is not None:
                progress_callback("scoring", 0, len(candidates))
            candidates = self._score_with_registration(points_xyz, candidates)
        if progress_callback is not None:
            progress_callback("done", 1, 1)
        return GlobalLocalizationResult(candidates=candidates, **base_result)

    def _seconds_outside_reference(self, scan_stamp_sec: float) -> float:
        """How far the scan lies beyond the reference times plus the route radius."""
        first = min(row["stamp_sec"] for row in self.reference_rows)
        last = max(row["stamp_sec"] for row in self.reference_rows)
        radius = self.config.route_time_radius_sec
        return max(0.0, first - radius - scan_stamp_sec, scan_stamp_sec - last - radius)

    def query(self, points_xyz, scan_stamp_sec=None, progress_callback=None):
        if self.candidate_source == CANDIDATE_SOURCE_ROUTE_CROP:
            in_session = (
                self.occupancy_map is None
                or scan_stamp_sec is None
                or not math.isfinite(scan_stamp_sec)
                or self._seconds_outside_reference(float(scan_stamp_sec)) <= 0.0
            )
            if in_session:
                return self._query_route_crop(
                    points_xyz, scan_stamp_sec, progress_callback=progress_callback
                )
            return self._query_bbs(points_xyz, progress_callback)
        return self._query_bbs(points_xyz, progress_callback)

    def grid_area(
        self, x_m: float, y_m: float, radius_m: float, grid: GridArea | None = None
    ) -> GridArea | None:
        """The (first) grid within RADIUS_M of a map position along each grid axis."""
        if grid is None:
            grid = GridArea(self.occupancy_map, self.matching_grid)
        grid_map = grid.occupancy_map
        c, s = math.cos(grid_map.origin_yaw_rad), math.sin(grid_map.origin_yaw_rad)
        dx, dy = x_m - grid_map.origin_x_m, y_m - grid_map.origin_y_m
        center = np.array([c * dx + s * dy, -s * dx + c * dy])
        height, width = grid.matching_grid.shape
        low = np.floor((center - radius_m) / grid_map.resolution_m).astype(int)
        high = np.ceil((center + radius_m) / grid_map.resolution_m).astype(int)
        x0, y0 = np.maximum(low, 0)
        x1, y1 = np.minimum(high, (width, height))
        if x1 <= x0 or y1 <= y0:
            return None
        gx, gy = x0 * grid_map.resolution_m, y0 * grid_map.resolution_m
        window = (slice(y0, y1), slice(x0, x1))
        return GridArea(
            dataclasses.replace(
                grid_map,
                occupied=grid_map.occupied[window],
                origin_x_m=grid_map.origin_x_m + c * gx - s * gy,
                origin_y_m=grid_map.origin_y_m + s * gx + c * gy,
            ),
            np.ascontiguousarray(grid.matching_grid[window]),
        )

    def query_near(self, points_xyz, x_m: float, y_m: float, radius_m=None):
        """Answer the scan from the grid around a map position only, by BBS on the 2D
        grid whatever engine answers the map-wide search. None off the grid."""
        if radius_m is None:
            radius_m = self.config.near_search_radius_m
        area = self.grid_area(x_m, y_m, radius_m)
        if area is None:
            return None
        second = (
            self.grid_area(x_m, y_m, radius_m, self.second_grid)
            if self.second_grid
            else None
        )
        return self._query_bbs2d(points_xyz, area=area, second=second)

    def _query_bbs(self, points_xyz, progress_callback=None):
        if self.global_search_engine == GLOBAL_SEARCH_ENGINE_BBS3D:
            return self._query_bbs3d(points_xyz, progress_callback)
        return self._query_bbs2d(points_xyz, progress_callback, second=self.second_grid)

    def _search_grid(self, scan_xy, grid: GridArea, config, max_candidates, near):
        """The best places of one grid by BBS, not registered yet."""
        occupancy_map = grid.occupancy_map
        resolution_m = occupancy_map.resolution_m
        search_kwargs = {}
        if self._bbs_backend == "cpp" and config.bbs_num_threads > 1:
            search_kwargs["num_threads"] = int(config.bbs_num_threads)
        search_kwargs["nms_radius_cells"] = round(
            max(0.0, config.nms_radius_m) / resolution_m
        )
        if grid.map_searcher is not None:
            grid_candidates = grid.map_searcher.search(
                scan_xy,
                resolution_m,
                config.angular_resolution_rad,
                max_candidates,
                **search_kwargs,
            )
        else:
            grid_candidates = self._search(
                grid.matching_grid,
                scan_xy,
                resolution_m,
                config.angular_resolution_rad,
                config.pyramid_depth,
                max_candidates * (NEAR_CANDIDATE_POOL if near else 1),
                **search_kwargs,
            )

        candidates = []
        for candidate in grid_candidates:
            x_m, y_m = occupancy_map.grid_cell_center_to_world(
                candidate.tx_cell, candidate.ty_cell
            )
            yaw_rad = bbs_engine.normalize_angle_rad(
                occupancy_map.origin_yaw_rad + candidate.yaw_rad
            )
            bbs_score = candidate.score
            candidates.append(
                GlobalLocalizationCandidate(
                    x_m=x_m,
                    y_m=y_m,
                    z_m=config.seed_z_m,
                    yaw_rad=yaw_rad,
                    score=bbs_score,
                    hit_count=candidate.hit_count,
                    point_count=candidate.point_count,
                    bbs_score=bbs_score,
                )
            )
        if near:
            candidates = add_places_apart(
                candidates, max_candidates, NEAR_CANDIDATES_PER_STRETCH, NEAR_STRETCH_M
            )
        return candidates

    def _query_bbs2d(self, points_xyz, progress_callback=None, area=None, second=None):
        config = self.config
        if area is not None:
            config = dataclasses.replace(
                config,
                angular_resolution_rad=config.near_search_angular_resolution_rad,
                max_scan_points=config.near_search_max_scan_points,
            )
        resolution_m = self.occupancy_map.resolution_m
        scan_xy = bbs_engine.prepare_scan_xy(
            points_xyz,
            config.z_min_m,
            config.z_max_m,
            resolution_m,
            config.max_scan_points,
            min_range_m=config.min_range_m,
            max_range_m=config.max_range_m,
        )
        # Counted before the max_scan_points cap: on the Go2 a capped band can
        # still be saturated, while a handheld sensor holds over 1000 points.
        sparse_band = (
            config.sparse_band_min_points > 0
            and bbs_engine.prepare_scan_xy(
                points_xyz,
                config.z_min_m,
                config.z_max_m,
                resolution_m,
                0,
                min_range_m=config.min_range_m,
                max_range_m=config.max_range_m,
            ).shape[0]
            < config.sparse_band_min_points
        )
        max_candidates = config.max_candidates
        if sparse_band:
            scan_xy = bbs_engine.prepare_scan_xy(
                points_xyz,
                SPARSE_BAND_Z_MIN_M,
                config.z_max_m,
                resolution_m,
                max(config.max_scan_points, SPARSE_BAND_MAX_SCAN_POINTS),
                min_range_m=config.min_range_m,
                max_range_m=config.max_range_m,
            )
            max_candidates = max(max_candidates, SPARSE_BAND_MAX_CANDIDATES)
        if scan_xy.shape[0] == 0:
            return GlobalLocalizationResult(
                candidates=[],
                scan_point_count=0,
                registration_scoring_enabled=self.registration_scorer is not None,
                registration_scoring_backend=(
                    "g2_ndt_score" if self.registration_scorer is not None else None
                ),
                registration_scoring_error=self.registration_scoring_error,
                candidate_source=CANDIDATE_SOURCE_BBS,
            )

        if progress_callback is not None:
            progress_callback("search", 0, 1)
        grids = [
            area
            or GridArea(self.occupancy_map, self.matching_grid, self._bbs_map_searcher)
        ]
        # Only registration can rank the candidates of two grids together.
        if second is not None and self.registration_scorer is not None:
            grids.append(second)
        candidates = [
            candidate
            for grid in grids
            for candidate in self._search_grid(
                scan_xy, grid, config, max_candidates, near=area is not None
            )
        ]
        if self.registration_scorer is not None:
            if progress_callback is not None:
                progress_callback("scoring", 0, len(candidates))
            candidates = self._score_with_registration(
                points_xyz, candidates, refine=True if sparse_band else None
            )

        result = GlobalLocalizationResult(
            candidates=candidates,
            scan_point_count=int(scan_xy.shape[0]),
            sparse_band_search=sparse_band,
            registration_scoring_enabled=self.registration_scorer is not None,
            registration_scoring_backend=(
                "g2_ndt_score" if self.registration_scorer is not None else None
            ),
            registration_scoring_error=self.registration_scoring_error,
            candidate_source=CANDIDATE_SOURCE_BBS,
        )
        if config.registration_restarts and self._worth_restarting(result.candidates):
            result = self._restart_registration(points_xyz, result)
        if progress_callback is not None:
            progress_callback("done", 1, 1)
        return result

    def _query_bbs3d(self, points_xyz, progress_callback=None):
        config = self.config
        base_result = {
            "registration_scoring_enabled": self.registration_scorer is not None,
            "registration_scoring_backend": (
                "g2_ndt_score" if self.registration_scorer is not None else None
            ),
            "registration_scoring_error": self.registration_scoring_error,
            "candidate_source": CANDIDATE_SOURCE_BBS,
            "global_search_engine": GLOBAL_SEARCH_ENGINE_BBS3D,
        }
        # Raw lattice poses are worse and tie more often than refined ones, so
        # refuse the query instead of returning them unrefined.
        if self.registration_scorer is None:
            return GlobalLocalizationResult(
                candidates=[],
                scan_point_count=0,
                search_error=bbs3d_scorer_error(self.registration_scoring_error),
                **base_result,
            )
        # One search at a time: a query that arrives while one runs is dropped,
        # not queued, so searches cannot pile up (each is bounded by the time
        # limit and the node cap on its own).
        if not self._bbs3d_lock.acquire(blocking=False):
            return GlobalLocalizationResult(
                candidates=[],
                scan_point_count=0,
                search_error="busy: another bbs3d search is running",
                **base_result,
            )
        try:
            if progress_callback is not None:
                progress_callback("search", 0, 1)
            raw = self.bbs3d_searcher.search(
                np.asarray(points_xyz, dtype=np.float64).reshape(-1, 3),
                config.bbs3d_scan_min_range_m,
                config.bbs3d_scan_max_range_m,
                config.bbs3d_scan_leaf_m,
                config.bbs3d_top_k,
                config.bbs3d_min_separation_m,
                config.bbs3d_min_score_ratio,
                config.bbs3d_relative_score_floor,
                max(1, round(config.bbs3d_timeout_sec * 1000.0)),
                config.bbs3d_max_queue_nodes,
                config.bbs3d_num_threads,
                config.bbs3d_max_tilt_rad,
            )
            candidates = bbs3d_candidates(raw)
            search_info = {
                key: raw[key]
                for key in (
                    "elapsed_ms",
                    "timed_out",
                    "queue_capped",
                    "expanded",
                    "max_queue",
                    "scan_points",
                )
                if key in raw
            }
            search_info["answers"] = len(candidates)
            scan_points = int(raw.get("scan_points", 0))
            search_error = None
            if (
                config.bbs3d_min_scan_points > 0
                and scan_points < config.bbs3d_min_scan_points
            ):
                candidates = []
                search_error = (
                    f"too few scan points: {scan_points} < "
                    f"bbs3d_min_scan_points {config.bbs3d_min_scan_points}"
                )
            # 3D-BBS poses lie on its voxel and angle lattice: always refine.
            if candidates:
                if progress_callback is not None:
                    progress_callback("scoring", 0, len(candidates))
                candidates = self._score_with_registration(
                    points_xyz, candidates, refine=True
                )
        finally:
            self._bbs3d_lock.release()
        if progress_callback is not None:
            progress_callback("done", 1, 1)
        return GlobalLocalizationResult(
            candidates=candidates,
            scan_point_count=scan_points,
            search_info=search_info,
            search_error=search_error,
            **base_result,
        )
