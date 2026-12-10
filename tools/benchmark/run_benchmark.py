#!/usr/bin/env python3
"""Replay a benchmark suite through the quickstart and score it against ground truth.

Each run starts the suite's odometry, plays the bag, starts
``quickstart.py --map <map>`` with a fresh pose state, records the pose
(``/pcl_pose``; ``/localization/pose_with_covariance`` with ``--profile mid360``
or ``nav2``) and scores it with benchmark_eval.py in the map (= ground-truth)
frame.

With odometry, quickstart starts only once the odom TF is on /tf, gets the
odometry settings explicitly (``--odom-tf-prediction --base-frame <child of
odom>``) instead of discovering them, and a run whose configuration still has
odometry off is marked invalid (``invalid.txt``), left out of the scores and
makes the exit code 1.

With ``--inject ARGS`` (or a case's ``inject: [ARGS]``), synthetic dynamic obstacles
are rendered into the cloud (dynamic_obstacles.py, placed from the case's ground
truth): the bag plays the case's ``inject_topic`` (default: its first topic) as
TOPIC_raw and the injector republishes it as TOPIC, which quickstart and global
localization read. Odometry reads TOPIC as well unless its arguments name
TOPIC_raw. The injector's per-scan log is obstacles.csv in the run directory.

With ``--prefilter ARGS`` (or a case's ``prefilter: [ARGS]``) as well as an injection,
dynamic_object_filter.py runs between the injector and the localizer: the injector
publishes TOPIC_injected (and its obstacle points on TOPIC_labels), the filter reads
it with the case's map and publishes TOPIC. Its per-scan log, scored against the
labels, is prefilter.csv in the run directory.

With ``--detector ARGS`` (or a case's ``detector: [ARGS]``) as well as an injection, the
map-difference detector (tools/perception/map_diff_object_detector.py, detection-only)
reads the injector's cloud, the one the localizer gets: the localization is the one
without a filter. The injector publishes its obstacles as ground-truth objects
(``--objects-topic``) and their points; record_perception.py records them and the
detections, and perception_eval.py scores the detector into the run's perception.json
(and results.json, summary.md): object precision and recall, ID switches, centre error,
latency and point precision and recall, next to the localization score and split by
the localization error at the scan (under 0.3 m, 0.3 to 1 m, lost).

With ``--odom-fault ARGS`` (or a case's ``odom_fault: [ARGS]``), the odometry
publishes its TF as ``odom_raw -> odom_raw_base`` (launch arguments ``odom_frame`` and
``base_frame``, so it must give its extrinsics as parameters) and odom_fault.py
republishes it as ``odom -> BASE`` (the case's ``odom_fault_base_frame``, default
livox_frame) with a step or a drift (its ``--at`` counts from the bag's first stamp);
the offset it applied is logged to odom_fault.csv in the run directory.

Before anything starts, the IMU topics a case plays (its ``topics`` of type
sensor_msgs/msg/Imu, or the odometry's ``imu_topic:=``/``imu:=`` argument) are
checked for an acceleration in g (scripts/bag_imu_units.py: mean |a| of the first
100 messages under 3): such a bag fails fast. A case with ``imu_units_check: false``
(an odometry that reads g) or ``--skip-imu-units-check`` skips it.

usage: run_benchmark.py SUITE.yaml --out DIR [--repeats N] [--case NAME ...]
                        [--inject ARGS [--prefilter ARGS | --detector ARGS]]
                        [--odom-fault ARGS]
       run_benchmark.py SUITE.yaml --out DIR --evaluate-only
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import os
import shlex
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))

import bag_imu_units
import benchmark_eval
import perception_eval

TOOL_DIR = Path(__file__).resolve().parent
PERCEPTION_DIR = TOOL_DIR.parent / "perception"

# How long a run waits for the odometry's first odom TF after the bag starts.
ODOMETRY_TF_TIMEOUT_SEC = 30.0
# Quickstart starts this long after the bag (or later, once the odom TF is seen).
QUICKSTART_DELAY_SEC = 3.0
INVALID_FILE = "invalid.txt"
# With an odometry fault, the odometry publishes its TF under these frames.
ODOM_FAULT_INPUT_FRAME = "odom_raw"
ODOM_FAULT_INPUT_CHILD = "odom_raw_base"


def expand(value, suite_dir: Path):
    """Expand ${VAR} and ${SUITE_DIR} in strings, recursively."""
    if isinstance(value, str):
        return os.path.expandvars(value.replace("${SUITE_DIR}", str(suite_dir)))
    if isinstance(value, list):
        return [expand(item, suite_dir) for item in value]
    if isinstance(value, dict):
        return {key: expand(item, suite_dir) for key, item in value.items()}
    return value


def load_suite(path: Path) -> list[dict]:
    """Cases of a suite, each merged over the suite defaults."""
    suite = yaml.safe_load(path.read_text(encoding="utf-8"))
    defaults = suite.get("defaults", {})
    cases = []
    for case in suite["cases"]:
        merged = {**defaults, **case}
        merged["odometry_args"] = list(defaults.get("odometry_args", [])) + list(
            case.get("odometry_args", [])
        )
        merged["quickstart_args"] = list(defaults.get("quickstart_args", [])) + list(
            case.get("quickstart_args", [])
        )
        cases.append(expand(merged, path.resolve().parent))
    return cases


def bag_start_and_duration(bag: Path) -> tuple[float, float]:
    info = yaml.safe_load((bag / "metadata.yaml").read_text(encoding="utf-8"))[
        "rosbag2_bagfile_information"
    ]
    return (
        info["starting_time"]["nanoseconds_since_epoch"] * 1.0e-9,
        info["duration"]["nanoseconds"] * 1.0e-9,
    )


def expects_odometry(case: dict) -> bool:
    """Runs of this case must start with odometry (default: when it launches one)."""
    return bool(case.get("expect_odometry", bool(case.get("odometry_launch"))))


def odometry_quickstart_args(quickstart_args: list[str], base_frame: str) -> list[str]:
    """quickstart_args plus the odometry settings, so they do not depend on discovery.

    Settings the case already gives are kept.
    """
    flags = [arg.split("=", 1)[0] for arg in quickstart_args]
    extra = []
    if not {"--odom-tf-prediction", "--no-odom-tf-prediction"} & set(flags):
        extra.append("--odom-tf-prediction")
    if "--base-frame" not in flags:
        extra.append(f"--base-frame={base_frame}")
    return list(quickstart_args) + extra


def quickstart_profile(quickstart_args: list[str]) -> str:
    """The --profile the quickstart runs with (standalone when not given)."""
    profile = "standalone"
    for index, arg in enumerate(quickstart_args):
        if arg.startswith("--profile="):
            profile = arg.split("=", 1)[1]
        elif arg == "--profile" and index + 1 < len(quickstart_args):
            profile = quickstart_args[index + 1]
    return profile


def pose_topic(case: dict) -> str:
    """The pose topic to record: the case's, else the one of its quickstart profile."""
    if case.get("pose_topic"):
        return str(case["pose_topic"])
    if quickstart_profile(list(case.get("quickstart_args", []))) in {"nav2", "mid360"}:
        return "/localization/pose_with_covariance"
    return "/pcl_pose"


def quickstart_uses_odometry(config_text: str) -> bool | None:
    """use_odom_tf_prediction of a quickstart configuration, None if not there."""
    try:
        params = yaml.safe_load(config_text)
    except yaml.YAMLError:
        return None
    stack = [params]
    while stack:
        item = stack.pop()
        if isinstance(item, dict):
            if "use_odom_tf_prediction" in item:
                return bool(item["use_odom_tf_prediction"])
            stack.extend(item.values())
    return None


def invalid_reason(run_dir: Path) -> str | None:
    path = run_dir / INVALID_FILE
    if not path.exists():
        return None
    return path.read_text(encoding="utf-8").strip() or "invalid"


def start(command: list[str], log: Path, env: dict) -> subprocess.Popen:
    handle = log.open("w", encoding="utf-8")
    return subprocess.Popen(
        command,
        stdout=handle,
        stderr=subprocess.STDOUT,
        env=env,
        start_new_session=True,
    )


def stop(process: subprocess.Popen | None, grace_sec: float = 10.0) -> None:
    """SIGINT the process group, then TERM, then KILL."""
    if process is None or process.poll() is not None:
        return
    for sig, wait_sec in ((signal.SIGINT, grace_sec), (signal.SIGTERM, 5.0)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=wait_sec)
            return
        except subprocess.TimeoutExpired:
            continue
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        return
    process.wait()


def wait_for_odometry_tf(case: dict, env: dict) -> tuple[str | None, str]:
    """(child frame of the first odom TF, or None; the waiter's message)."""
    timeout = float(case.get("odometry_tf_timeout_sec", ODOMETRY_TF_TIMEOUT_SEC))
    try:
        result = subprocess.run(
            [
                sys.executable,
                str(TOOL_DIR / "wait_for_odometry.py"),
                "--odom-frame",
                str(case.get("odom_frame", "odom")),
                "--timeout",
                str(timeout),
            ],
            env=env,
            capture_output=True,
            text=True,
            timeout=timeout + 30.0,
            check=False,
        )
    except subprocess.TimeoutExpired:
        return None, f"odometry TF wait did not return within {timeout + 30.0:g} s"
    frame = result.stdout.strip().splitlines()
    if result.returncode == 0 and frame:
        return frame[-1], ""
    return None, (result.stderr or result.stdout).strip()


def injector_command(
    case: dict,
    run_dir: Path,
    extra: list[str],
    prefiltered: bool = False,
    perceived: bool = False,
) -> list[str] | None:
    """The dynamic_obstacles.py command for CASE, or None without injection.

    PREFILTERED: it publishes TOPIC_injected and its labels for the prefilter.
    PERCEIVED: it also publishes TOPIC_labels and the ground-truth objects
    (TOPIC_objects_gt) for the detector's scoring; TOPIC stays the localizer's."""
    args = [str(arg) for arg in case.get("inject", [])] + list(extra)
    if not args:
        return None
    topic = inject_topic(case)
    output = [topic]
    if prefiltered:
        output = [f"{topic}_injected", "--label-topic", f"{topic}_labels"]
    elif perceived:
        output += [
            "--label-topic",
            f"{topic}_labels",
            "--objects-topic",
            f"{topic}_objects_gt",
        ]
    return [
        sys.executable,
        str(TOOL_DIR / "dynamic_obstacles.py"),
        "--input",
        f"{topic}_raw",
        "--output",
        *output,
        "--gt",
        str(case["gt"]),
        "--log",
        str(run_dir / "obstacles.csv"),
        *args,
    ]


def prefilter_command(
    case: dict, run_dir: Path, extra: list[str] | None
) -> list[str] | None:
    """The dynamic_object_filter.py command for CASE, or None without a prefilter
    (neither EXTRA nor a case's ``prefilter`` list, which may be empty)."""
    if extra is None and case.get("prefilter") is None:
        return None
    args = [str(arg) for arg in case.get("prefilter") or []] + list(extra or [])
    topic = inject_topic(case)
    return [
        sys.executable,
        str(PERCEPTION_DIR / "map_diff_object_detector.py"),
        "--mode",
        "filter",
        "--input",
        f"{topic}_injected",
        "--output",
        topic,
        "--labels",
        f"{topic}_labels",
        "--map",
        str(case["map"]),
        "--log",
        str(run_dir / "prefilter.csv"),
        *args,
    ]


DETECTIONS_TOPIC = "/dynamic_objects"
DETECTED_POINTS_TOPIC = "/dynamic_points"


def detector_command(
    case: dict, run_dir: Path, extra: list[str] | None
) -> list[str] | None:
    """The map_diff_object_detector.py command (detection only) for CASE, or None
    without a detector (neither EXTRA nor a case's ``detector`` list, which may be
    empty)."""
    if extra is None and case.get("detector") is None:
        return None
    args = [str(arg) for arg in case.get("detector") or []] + list(extra or [])
    topic = inject_topic(case)
    return [
        sys.executable,
        str(PERCEPTION_DIR / "map_diff_object_detector.py"),
        "--mode",
        "detect",
        "--input",
        topic,
        # The injector publishes reliably; a best-effort reader loses scans under load.
        "--reliable",
        "--detections-topic",
        DETECTIONS_TOPIC,
        "--points-topic",
        DETECTED_POINTS_TOPIC,
        "--labels",
        f"{topic}_labels",
        "--map",
        str(case["map"]),
        "--log",
        str(run_dir / "detector.csv"),
        *args,
        "--ros-args",
        "-p",
        "use_sim_time:=true",
    ]


def perception_recorder_command(case: dict, run_dir: Path) -> list[str]:
    """The record_perception.py command: detections, ground truth, point labels."""
    topic = inject_topic(case)
    return [
        sys.executable,
        str(TOOL_DIR / "record_perception.py"),
        str(run_dir),
        "--detections",
        DETECTIONS_TOPIC,
        "--objects",
        f"{topic}_objects_gt",
        "--labels",
        f"{topic}_labels",
        "--points",
        DETECTED_POINTS_TOPIC,
        "--use-sim-time",
    ]


def wait_for_text(path: Path, text: str, timeout_sec: float) -> bool:
    """Whether TEXT shows up in the file within TIMEOUT_SEC (a node's startup line)."""
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        try:
            if text in path.read_text(encoding="utf-8", errors="replace"):
                return True
        except OSError:
            pass
        time.sleep(0.5)
    return False


def odom_fault_command(
    case: dict, run_dir: Path, extra: list[str], bag_start: float
) -> list[str] | None:
    """The odom_fault.py command for CASE, or None without an odometry fault."""
    args = [str(arg) for arg in case.get("odom_fault", [])] + list(extra)
    if not args or not case.get("odometry_launch"):
        return None
    return [
        sys.executable,
        str(TOOL_DIR / "odom_fault.py"),
        "--bag-start",
        f"{bag_start:.6f}",
        "--input-frame",
        ODOM_FAULT_INPUT_FRAME,
        "--input-child",
        ODOM_FAULT_INPUT_CHILD,
        "--output-frame",
        str(case.get("odom_frame", "odom")),
        "--output-child",
        str(case.get("odom_fault_base_frame", "livox_frame")),
        "--log",
        str(run_dir / "odom_fault.csv"),
        *args,
    ]


def case_imu_topics(case: dict) -> list[str]:
    """IMU topics a case plays to its odometry: its topics (all of the bag's, without
    a list; the check keeps those of type sensor_msgs/msg/Imu) and the odometry's
    imu_topic:= or imu:= argument. Empty when the case turns the check off."""
    if not case.get("imu_units_check", True):
        return []
    topics = [str(topic) for topic in case.get("topics", [])]
    if not topics:
        topics = bag_imu_units.bag_imu_topics(Path(case["bag"]))
    for argument in case.get("odometry_args", []):
        name, sep, value = str(argument).partition(":=")
        if sep and name in ("imu_topic", "imu") and value not in topics:
            topics.append(value)
    return topics


def check_imu_units(cases: list[dict]) -> str | None:
    """Why a case's bag cannot be played (its IMU looks like it is in g), or None."""
    for case in cases:
        # A missing bag fails in its run, as before.
        if not Path(case["bag"]).exists():
            continue
        try:
            topics = case_imu_topics(case)
            if topics:
                bag_imu_units.check_imu_units(Path(case["bag"]), topics)
        except bag_imu_units.ImuUnitsError as exc:
            return f"{case['name']}: {exc}"
        except ImportError as exc:
            print(
                f"[benchmark] {case['name']}: IMU units not checked ({exc})",
                flush=True,
            )
    return None


def inject_topic(case: dict) -> str:
    return str(case.get("inject_topic", case["topics"][0]))


def run_once(
    case: dict,
    run_dir: Path,
    domain_id: int,
    quickstart_cmd: list[str],
    inject: list[str] | None = None,
    odom_fault: list[str] | None = None,
    prefilter: list[str] | None = None,
    detector: list[str] | None = None,
) -> str | None:
    """Run the case once; return why the run is invalid, or None."""
    run_dir.mkdir(parents=True, exist_ok=True)
    for stale in (
        INVALID_FILE,
        "quickstart.yaml",
        "obstacles.csv",
        "odom_tf.csv",
        "odom_fault.csv",
        "prefilter.csv",
        "detector.csv",
        "perception_events.csv",
        "perception_points.csv",
        "perception.json",
    ):
        (run_dir / stale).unlink(missing_ok=True)
    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = str(domain_id)
    env.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    bag = Path(case["bag"])
    bag_start, duration = bag_start_and_duration(bag)
    offset = float(case.get("start_offset_sec", 0.0))
    rate = float(case.get("rate", 1.0))
    played = played_duration(case, duration)

    recorder = start(
        [
            sys.executable,
            str(TOOL_DIR / "record_pose.py"),
            str(run_dir),
            pose_topic(case),
            str(case.get("odom_frame", "odom")),
        ],
        run_dir / "recorder.log",
        env,
    )
    odometry = None
    fault = odom_fault_command(case, run_dir, list(odom_fault or []), bag_start)
    fault_relay = None
    if case.get("odometry_launch"):
        odometry = start(
            [
                "ros2",
                "launch",
                *shlex.split(case["odometry_launch"]),
                "use_sim_time:=true",
                *case["odometry_args"],
                *(
                    [
                        f"odom_frame:={ODOM_FAULT_INPUT_FRAME}",
                        f"base_frame:={ODOM_FAULT_INPUT_CHILD}",
                    ]
                    if fault
                    else []
                ),
            ],
            run_dir / "odometry.log",
            env,
        )
    if fault:
        fault_relay = start(fault, run_dir / "odom_fault.log", env)
    filtering = prefilter_command(case, run_dir, prefilter)
    detecting = detector_command(case, run_dir, detector)
    injection = injector_command(
        case,
        run_dir,
        list(inject or []),
        prefiltered=bool(filtering),
        perceived=bool(detecting),
    )
    if filtering and not injection:
        raise SystemExit("--prefilter needs an injection (--inject or the case's)")
    if detecting and not injection:
        raise SystemExit("--detector needs an injection (--inject or the case's)")
    if detecting and filtering:
        raise SystemExit("--detector and --prefilter exclude each other")
    injector = None
    prefilter_node = None
    detector_node = None
    perception_recorder = None
    if injection:
        injector = start(injection, run_dir / "injector.log", env)
    if filtering:
        prefilter_node = start(filtering, run_dir / "prefilter.log", env)
    if detecting:
        perception_recorder = start(
            perception_recorder_command(case, run_dir),
            run_dir / "perception_recorder.log",
            env,
        )
        detector_node = start(detecting, run_dir / "detector.log", env)
        # It loads the map first; the bag should not start before it listens.
        wait_for_text(run_dir / "detector.log", "map:", 120.0)
    time.sleep(3.0)
    play_cmd = ["ros2", "bag", "play", str(bag), "--clock", "--rate", str(rate)]
    if offset > 0.0:
        play_cmd += ["--start-offset", str(offset)]
    if played < duration - offset:
        play_cmd += ["--playback-duration", f"{played:g}"]
    play_cmd += ["--topics", *case["topics"]]
    if injection:
        topic = inject_topic(case)
        play_cmd += ["--remap", f"{topic}:={topic}_raw"]
    play = start(play_cmd, run_dir / "play.log", env)
    play_started = time.monotonic()
    quickstart_args = list(case["quickstart_args"])
    expect_odometry = expects_odometry(case)
    invalid = None
    if expect_odometry:
        # Quickstart's own discovery can miss an odometry node DDS has not
        # reported to it yet; the benchmark must not depend on that.
        base_frame, message = wait_for_odometry_tf(case, env)
        if base_frame is None:
            invalid = f"no odometry: {message}"
        else:
            quickstart_args = odometry_quickstart_args(quickstart_args, base_frame)
    quickstart = None
    if invalid is None:
        time.sleep(max(0.0, play_started + QUICKSTART_DELAY_SEC - time.monotonic()))
        quickstart = start(
            [
                *quickstart_cmd,
                "--map",
                case["map"],
                "--no-rviz",
                "--state-file",
                str(run_dir / "pose.json"),
                "--output",
                str(run_dir / "quickstart.yaml"),
                *quickstart_args,
            ],
            run_dir / "quickstart.log",
            env,
        )
        invalid = supervise(
            play,
            quickstart,
            run_dir / "quickstart.yaml",
            expect_odometry,
            played / rate + 120.0,
        )
    if invalid is None:
        time.sleep(5.0)
    for process in (
        play,
        quickstart,
        odometry,
        fault_relay,
        injector,
        prefilter_node,
        detector_node,
        perception_recorder,
        recorder,
    ):
        stop(process)
    if invalid:
        (run_dir / INVALID_FILE).write_text(invalid + "\n", encoding="utf-8")
    return invalid


def supervise(
    play: subprocess.Popen,
    quickstart: subprocess.Popen,
    config: Path,
    expect_odometry: bool,
    timeout_sec: float,
) -> str | None:
    """Wait for the replay to end; stop early (and return why) if the run is invalid."""
    deadline = time.monotonic() + timeout_sec
    checked = not expect_odometry
    while play.poll() is None and time.monotonic() < deadline:
        if not checked and config.exists():
            uses_odometry = quickstart_uses_odometry(config.read_text(encoding="utf-8"))
            if uses_odometry is False:
                return (
                    "no odometry: quickstart configured use_odom_tf_prediction: false"
                )
            checked = uses_odometry is not None
        if not checked and quickstart.poll() is not None:
            return f"quickstart exited with {quickstart.returncode} before configuring"
        time.sleep(0.5)
    if not checked:
        return "no odometry: quickstart wrote no configuration"
    return None


def played_duration(case: dict, duration: float) -> float:
    """Seconds of the bag the case plays from its offset (play_duration_sec caps it)."""
    remaining = duration - float(case.get("start_offset_sec", 0.0))
    cap = float(case.get("play_duration_sec", 0.0) or 0.0)
    return min(remaining, cap) if cap > 0.0 else remaining


def score(case: dict, run_dir: Path) -> benchmark_eval.RunScore:
    bag_start, duration = bag_start_and_duration(Path(case["bag"]))
    start_sec = bag_start + float(case.get("start_offset_sec", 0.0))
    result = benchmark_eval.score_run(
        benchmark_eval.load_tum(run_dir / "est.tum"),
        benchmark_eval.load_tum(case["gt"]),
        start_sec,
        benchmark_eval.load_alignment_levels(run_dir / "alignment.jsonl"),
        end_sec=start_sec + played_duration(case, duration),
    )
    odometry_log = run_dir / "odometry.log"
    if odometry_log.exists():
        result = dataclasses.replace(
            result,
            odometry_worst_loop_sec=benchmark_eval.odometry_worst_loop_sec(
                odometry_log.read_text(errors="replace")
            ),
        )
    (run_dir / "score.json").write_text(json.dumps(result.as_dict(), indent=2) + "\n")
    return result


def score_perception(case: dict, run_dir: Path) -> dict | None:
    """The detector's scores of a run with a detector (perception.json), else None."""
    if not (run_dir / "perception_events.csv").exists():
        return None
    result = perception_eval.score_run_dir(run_dir, case["gt"])
    (run_dir / "perception.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


def _perception_of(perceptions: dict, name: str, index: int) -> dict:
    runs = perceptions.get(name, [])
    return {"perception": runs[index]} if index < len(runs) else {}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("suite", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--repeats", type=int)
    parser.add_argument("--case", action="append", help="run only these cases")
    parser.add_argument("--evaluate-only", action="store_true")
    parser.add_argument(
        "--quickstart",
        default="ros2 run lidar_localization_ros2 quickstart.py",
        help="command that starts the quickstart (e.g. a source checkout's script)",
    )
    parser.add_argument("--domain-id", type=int, default=120)
    parser.add_argument(
        "--quickstart-args",
        default="",
        metavar="ARGS",
        help="more quickstart arguments for every case; pass them with '=', e.g. "
        "--quickstart-args='--map-distance-filter-m=0.5'",
    )
    parser.add_argument(
        "--inject",
        default="",
        metavar="ARGS",
        help="dynamic_obstacles.py arguments for every case, e.g. "
        "'--scenario crowd --fraction 0.25'",
    )
    parser.add_argument(
        "--prefilter",
        metavar="ARGS",
        help="with an injection: run dynamic_object_filter.py between the injector "
        "and the localizer with these arguments (e.g. '--off-map-m 0.2'; '' for "
        "its defaults)",
    )
    parser.add_argument(
        "--detector",
        metavar="ARGS",
        help="with an injection: run map_diff_object_detector.py (detection only) on "
        "the cloud the localizer gets and score its detections against the injected "
        "objects next to the localization (e.g. '--min-track-scans 5'; '' for its "
        "defaults)",
    )
    parser.add_argument(
        "--odom-fault",
        default="",
        metavar="ARGS",
        help="odom_fault.py arguments for every case with odometry, e.g. "
        "'--at 60 --step-x 0.6'",
    )
    parser.add_argument(
        "--play-duration",
        type=float,
        default=0.0,
        metavar="SEC",
        help="play only this many seconds of each bag (e.g. to score startups)",
    )
    parser.add_argument(
        "--skip-imu-units-check",
        action="store_true",
        help="play bags whose IMU acceleration looks like it is in g (mean |a| of "
        "the first 100 messages under 3) instead of failing",
    )
    args = parser.parse_args(argv)

    cases = [
        case
        for case in load_suite(args.suite)
        if not args.case or case["name"] in args.case
    ]
    if not args.evaluate_only and not args.skip_imu_units_check:
        problem = check_imu_units(cases)
        if problem:
            print(
                f"[benchmark] {problem} (--skip-imu-units-check to play it anyway)",
                file=sys.stderr,
            )
            return 2
    for case in cases:
        case["quickstart_args"] = list(case["quickstart_args"]) + shlex.split(
            args.quickstart_args
        )
        if args.play_duration > 0.0:
            case["play_duration_sec"] = args.play_duration
    results: dict[str, list[benchmark_eval.RunScore]] = {}
    perceptions: dict[str, list[dict]] = {}
    invalid: list[str] = []
    for case in cases:
        repeats = args.repeats or int(case.get("repeats", 1))
        scores = []
        for repeat in range(repeats):
            run_dir = args.out / case["name"] / f"run{repeat + 1}"
            if not args.evaluate_only:
                print(
                    f"[benchmark] {case['name']} run {repeat + 1}/{repeats}", flush=True
                )
                run_once(
                    case,
                    run_dir,
                    args.domain_id,
                    shlex.split(args.quickstart),
                    shlex.split(args.inject),
                    shlex.split(args.odom_fault),
                    None if args.prefilter is None else shlex.split(args.prefilter),
                    None if args.detector is None else shlex.split(args.detector),
                )
            reason = invalid_reason(run_dir)
            if reason:
                invalid.append(f"{case['name']} run {repeat + 1}: {reason}")
                print(f"[benchmark] INVALID {invalid[-1]}", flush=True)
                continue
            if (run_dir / "est.tum").exists():
                scores.append(score(case, run_dir))
                perception = score_perception(case, run_dir)
                if perception is not None:
                    perceptions.setdefault(case["name"], []).append(perception)
        results[case["name"]] = scores
        print(
            benchmark_eval.summary_table({case["name"]: scores}).splitlines()[-1],
            flush=True,
        )

    table = (
        benchmark_eval.summary_table(results)
        + "\n\n"
        + benchmark_eval.health_table(results)
    )
    if perceptions:
        table += (
            "\n\nPerception (objects matched within "
            f"{perception_eval.MATCH_RADIUS_M:g} m in x, y; localization split at "
            f"{perception_eval.LOC_THRESHOLD_M:g} m):\n\n"
            + perception_eval.perception_table(perceptions)
        )
    note = benchmark_eval.stalled_odometry_note(results)
    if note:
        table += "\n\n" + note
    if invalid:
        table += "\n\nInvalid runs, not scored (re-run them):\n" + "\n".join(
            f"- {line}" for line in invalid
        )
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "summary.md").write_text(table + "\n", encoding="utf-8")
    (args.out / "results.json").write_text(
        json.dumps(
            {
                name: [
                    {**s.as_dict(), **_perception_of(perceptions, name, i)}
                    for i, s in enumerate(runs)
                ]
                for name, runs in results.items()
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    print(table)
    return 1 if invalid else 0


if __name__ == "__main__":
    sys.exit(main())
