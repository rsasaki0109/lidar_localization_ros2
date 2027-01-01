#!/usr/bin/env python3
"""Check whether an update of a lidar_slam map store is fit to localize on.

lidar_slam's `store assess` tells whether a session added to a long-term map store
should update the map (keep, update, remap, inspect). For an update, this script runs
the localization map check (check_map_for_localization.py) on the map as it was
before the session and on the map with it, along the session's route (its committed
trajectory, in the store frame) with its own scans, and compares them place by place
(docs/map_check.md#check-a-map-store-update).

  check_map_update.py --store STORE --run RUN \\
      (--bag BAG --topic /points | --scans-dir DIR) --out update_check \\
      [--params param/localization.yaml] [--sensor-pose x y z qx qy qz qw]

RUN is the `--out` of `python -m lidarslam live --store STORE --assess-update`: it
holds update_assessment/summary.json and trajectory_committed.tum. The maps are
exported with `python -m lidarslam store export` (--lidarslam-python), or given
with --map-before and --map-after.

In one go, keeping the checks in the store:

  check_map_update.py --store STORE --bag BAG --topic /points --live \
      --live-args "--odometry-params ODOM.yaml --backend-params BACKEND.yaml" \
      [--rollback-on-reject] [--params ...] [--sensor-pose ...]

--live runs `python -m lidarslam live BAG --store STORE --assess-update` first. Without
--out, the check goes to STORE/localization_checks/ID (the live run to its run/), the
earlier sessions' checks there are its --history, and the exported maps and scans are
deleted after it (--keep-maps keeps them).

The verdict:
  keep    the assessment says the session changes nothing the map needs: no check
  reject  the assessment says inspect (the session does not fit the map); or on the
          map before it, the session is off (more than 0.5 m or 3 deg) at half the
          places where that map holds its scans (misplaced or drifted); or a place
          that did not fail on the map before fails on the map with the session
  review  places got worse, none to FAIL (5% of the places, or more than got
          better); or the session is off the map before it at a fifth of those
          places (with --history DIR, the earlier sessions' checks: only places
          where it is off beyond what they were there count)
  adopt   otherwise
A place is compared on how the map holds the scan: its unconstrained_* warnings
(how the surfaces there pin the pose) are listed, not counted.

Exit status: 0 for adopt and keep (and review without --strict), 1 for reject (and
review with --strict), 2 for bad input.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import shlex
import shutil
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import check_map_for_localization as check
from argparse_compat import accept_negative_exponents

STATUS_RANK = check.STATUS_RANK
EXIT = {"adopt": 0, "keep": 0, "review": 0, "reject": 1}
# The session's trajectory against the map before it, where that map holds its scans
# (inlier ratio at least check.Thresholds().warn_inlier_ratio): the share of places
# offset by more than the check's FAIL offset (0.5 m or 3 deg) for review and reject.
REVIEW_OFF_SHARE = 0.2
REJECT_OFF_SHARE = 0.5
MIN_ON_MAP = 10
# Without --out, the checks are kept in the store: STORE/CHECKS_DIR/ID.
CHECKS_DIR = "localization_checks"
# Places that got worse, none to FAIL, ask for review when they are this share of the
# places compared, or more than those that got better: a few places of a long route
# flip between PASS and WARN from one map to the next.
WORSE_REVIEW_SHARE = 0.05
# With --history: the sessions in a store disagree among themselves, and a new one is
# off the map before it as much as they were when they came in. A place counts toward
# review only if the session is off there by more than BASELINE_MARGIN_M beyond the
# BASELINE_PERCENTILE of the offsets the earlier sessions had within BASELINE_RADIUS_M
# (at least BASELINE_MIN_SESSIONS of them); elsewhere every offset place counts.
BASELINE_RADIUS_M = 10.0
BASELINE_MIN_SESSIONS = 2
BASELINE_PERCENTILE = 75.0
BASELINE_MARGIN_M = 0.3


# --- comparing the two checks ---


def read_places(path: Path) -> list[dict]:
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def fit_status(row: dict) -> str:
    """The status of a place from how the map holds the scan: without the
    unconstrained_* warnings, which tell how the place's surfaces pin the pose (its
    geometry: new ground under a scan lowers the share that pins it horizontally)."""
    if row["status"] == "WARN" and all(
        reason.startswith("unconstrained_") for reason in row["reasons"].split()
    ):
        return "PASS"
    return row["status"]


def compare(before: list[dict], after: list[dict]) -> dict:
    """The places of the two checks matched by scan stamp, sorted by what changed in
    how the map holds the scan (fit_status); `less_pinned` lists the places that only
    gained unconstrained_* warnings."""
    by_stamp = {round(float(row["stamp"]), 6): row for row in before}
    places = {
        "worse_to_fail": [],
        "worse": [],
        "better": [],
        "still_fail": [],
        "same": [],
        "less_pinned": [],
    }
    unmatched = 0
    for row in after:
        old = by_stamp.get(round(float(row["stamp"]), 6))
        if old is None:
            unmatched += 1
            continue
        a, b = STATUS_RANK[fit_status(old)], STATUS_RANK[fit_status(row)]
        place = {
            "stamp": float(row["stamp"]),
            "distance_m": float(row["distance_m"]),
            "x": float(row["x"]),
            "y": float(row["y"]),
            "before": old["status"],
            "after": row["status"],
            "reasons_before": old["reasons"],
            "reasons_after": row["reasons"],
        }
        if b > a:
            places["worse_to_fail" if row["status"] == "FAIL" else "worse"].append(
                place
            )
        elif b < a:
            places["better"].append(place)
        elif row["status"] == "FAIL":
            places["still_fail"].append(place)
        else:
            places["same"].append(place)
        if b <= a and STATUS_RANK[row["status"]] > STATUS_RANK[old["status"]]:
            places["less_pinned"].append(place)
    return {"places": places, "unmatched": unmatched}


def on_old_map(before: list[dict], thresholds=None) -> list[dict]:
    """The places where the map before the session holds the scan."""
    thresholds = thresholds or check.Thresholds()
    return [
        row
        for row in before
        if row["converged"] == "1"
        and math.isfinite(float(row["inlier_ratio"] or "nan"))
        and float(row["inlier_ratio"]) >= thresholds.warn_inlier_ratio
    ]


def percentile(values: list[float], q: float) -> float:
    """The q-th percentile, interpolated between the closest ranks."""
    values = sorted(values)
    rank = (len(values) - 1) * q / 100.0
    low = math.floor(rank)
    high = min(low + 1, len(values) - 1)
    return values[low] + (values[high] - values[low]) * (rank - low)


def baseline_offset(x: float, y: float, history: list[list[dict]]) -> float | None:
    """What the earlier sessions were off the map before them near (x, y): the
    BASELINE_PERCENTILE of each one's offset at its nearest place within
    BASELINE_RADIUS_M, or None with fewer than BASELINE_MIN_SESSIONS of them."""
    nearest = []
    for places in history:
        best = None
        for place in places:
            d = math.hypot(place["x"] - x, place["y"] - y)
            if d < BASELINE_RADIUS_M and (best is None or d < best[0]):
                best = (d, place["offset_m"])
        if best is not None:
            nearest.append(best[1])
    if len(nearest) < BASELINE_MIN_SESSIONS:
        return None
    return percentile(nearest, BASELINE_PERCENTILE)


def off_old_map(
    before: list[dict], thresholds=None, history: list[list[dict]] | None = None
) -> dict:
    """How the session's trajectory sits on the map before it: the places where that
    map holds the scan, and those of them where the alignment moved the pose by more
    than the check's FAIL offset. The map with the session holds its scans along its
    own trajectory whatever its placement; the map before it does not.

    With `history` (the on-map places of the earlier sessions' checks, read_history),
    also those of the offset places where the session is off beyond what the earlier
    sessions were there (baseline_offset): `beyond` and `beyond_share`."""
    thresholds = thresholds or check.Thresholds()
    on_map = on_old_map(before, thresholds)
    off = [
        row
        for row in on_map
        if float(row["offset_m"]) > thresholds.fail_offset_m
        or float(row["offset_deg"]) > thresholds.fail_offset_deg
    ]
    offsets = sorted(float(row["offset_m"]) for row in on_map)
    places = []
    for r in off:
        place = {
            "distance_m": float(r["distance_m"]),
            "x": float(r["x"]),
            "y": float(r["y"]),
            "offset_m": float(r["offset_m"]),
            "offset_deg": float(r["offset_deg"]),
        }
        if history is not None:
            base = baseline_offset(place["x"], place["y"], history)
            place["baseline_m"] = base
            place["beyond"] = (
                base is None
                or place["offset_deg"] > thresholds.fail_offset_deg
                or place["offset_m"] > base + BASELINE_MARGIN_M
            )
        places.append(place)
    result = {
        "on_map": len(on_map),
        "off": len(off),
        "share": len(off) / len(on_map) if on_map else math.nan,
        "median_offset_m": offsets[len(offsets) // 2] if offsets else math.nan,
        "places": places,
    }
    if history is not None:
        beyond = sum(1 for p in places if p["beyond"])
        result["history_sessions"] = len(history)
        result["beyond"] = beyond
        result["beyond_share"] = beyond / len(on_map) if on_map else math.nan
    return result


def read_history(
    directory: Path, session: str, order: list[str] | None = None
) -> list[list[dict]]:
    """The on-map places (x, y, offset_m) of the earlier sessions' update checks: every
    DIRECTORY/*/ that holds this script's summary.json and before/places.csv, of a
    session before `session` (in `order`, the store's, or else by ID) that is still in
    the map (not rejected, not rolled back)."""
    rank = {sid: i for i, sid in enumerate(order)} if order else None
    history = []
    for path in sorted(directory.glob("*/summary.json")):
        try:
            summary = json.loads(path.read_text())
        except (OSError, ValueError):
            continue
        other = summary.get("session")
        places_csv = path.parent / "before" / "places.csv"
        if (
            not other
            or other == session
            or summary.get("verdict") == "reject"
            or summary.get("rolled_back")
            or not places_csv.is_file()
        ):
            continue
        if rank is not None:
            if other not in rank or session not in rank or rank[other] > rank[session]:
                continue
        elif other > session:
            continue
        history.append(
            [
                {
                    "x": float(r["x"]),
                    "y": float(r["y"]),
                    "offset_m": float(r["offset_m"]),
                }
                for r in on_old_map(read_places(places_csv))
            ]
        )
    return history


def decide(
    recommendation: str, comparison: dict | None, off: dict | None = None
) -> tuple[str, list[str]]:
    """The verdict and its reasons from the assessment, the session's offset from the
    map before it (off_old_map) and the comparison."""
    if recommendation == "keep":
        return "keep", ["the assessment says the session changes nothing the map needs"]
    if recommendation == "inspect":
        return "reject", [
            "the assessment says the session does not fit the map (inspect): "
            "its changes are not to be trusted"
        ]
    places = comparison["places"]
    counts = {k: len(v) for k, v in places.items()}
    reasons = []
    review_share = None
    if off is not None and off["on_map"] >= MIN_ON_MAP:
        off_share = off["share"]
        review_share = off.get("beyond_share", off_share)
        where = (
            f"the session is off the map before it at {off['off']} of the "
            f"{off['on_map']} places where that map holds its scans ({off_share:.0%}; "
            f"median offset {off['median_offset_m']:.2f} m)"
        )
        if "beyond" in off:
            where += (
                f", at {off['beyond']} ({review_share:.0%}) beyond what the "
                f"{off['history_sessions']} earlier checked sessions were off there"
            )
        if off_share >= REJECT_OFF_SHARE or review_share >= REVIEW_OFF_SHARE:
            reasons.append(
                where
                + ": misplaced or drifted, so adding it doubles the surfaces there"
            )
        elif off_share >= REVIEW_OFF_SHARE:
            reasons.append(where + ": as off as the sessions already in the store")
        if off_share >= REJECT_OFF_SHARE:
            return "reject", reasons
    # A place that passed and now fails is a break the update brings. One that only
    # warned and now fails was in trouble before: it outweighs the update only when
    # failures rise on balance, not when the same update fixes more places that failed.
    from_pass = sum(1 for p in places["worse_to_fail"] if p.get("before") == "PASS")
    fixed = sum(1 for p in places["better"] if p.get("before") == "FAIL")
    if from_pass or counts["worse_to_fail"] > fixed:
        reasons.append(
            f"{counts['worse_to_fail']} places that did not fail on the map before fail "
            f"on the map with the session ({from_pass} of them passed; {fixed} places "
            "that failed no longer fail)"
        )
        return "reject", reasons
    if counts["worse_to_fail"]:
        reasons.append(
            f"{counts['worse_to_fail']} places that only warned on the map before fail on "
            f"the map with the session, fewer than the {fixed} that failed and no longer do"
        )
        verdict = "review"
    elif counts["worse"]:
        compared = sum(
            counts[k]
            for k in ("worse_to_fail", "worse", "better", "still_fail", "same")
        )
        if (
            counts["worse"] >= WORSE_REVIEW_SHARE * compared
            or counts["worse"] > counts["better"]
        ):
            reasons.append(f"{counts['worse']} places got worse, none to FAIL")
            verdict = "review"
        else:
            reasons.append(
                f"{counts['worse']} of the {compared} places got worse, none to FAIL "
                f"(fewer than {WORSE_REVIEW_SHARE:.0%}, and fewer than got better)"
            )
            verdict = "adopt"
    else:
        reasons.append("no place got worse")
        verdict = "adopt"
    if review_share is not None and review_share >= REVIEW_OFF_SHARE:
        verdict = "review"
    if counts["better"]:
        reasons.append(f"{counts['better']} places got better")
    if counts["less_pinned"]:
        reasons.append(
            f"{counts['less_pinned']} places only gained unconstrained_* warnings (how "
            "their surfaces pin the pose, not how the map holds the scan)"
        )
    if counts["still_fail"]:
        reasons.append(
            f"{counts['still_fail']} places fail on both maps (the update does not fix them)"
        )
    return verdict, reasons


# --- the store ---


def store_sessions(store: Path) -> list[str]:
    return [
        entry["id"]
        for entry in json.loads((store / "store.json").read_text())["sessions"]
    ]


def export_map(python: str, store: Path, before: str, out: Path) -> Path:
    """The store's map as it was before session `before`, as a pointcloud_map dir."""
    command = [
        python,
        "-m",
        "lidarslam",
        "store",
        "export",
        str(store),
        "--before",
        before,
        "--out",
        str(out),
    ]
    if subprocess.call(command, stdout=subprocess.DEVNULL) != 0:
        raise RuntimeError("store export failed: " + " ".join(command))
    return out / "pointcloud_map"


def maps(args, session: str) -> tuple[Path, Path]:
    if args.map_before and args.map_after:
        return args.map_before, args.map_after
    ids = store_sessions(args.store)
    if session not in ids:
        raise ValueError(f"session {session} is not in {args.store}")
    index = ids.index(session)
    if index == 0:
        raise ValueError(f"session {session} is the store's first: no map before it")
    before = args.map_before or export_map(
        args.lidarslam_python, args.store, session, args.out / "map_before"
    )
    if args.map_after:
        after = args.map_after
    elif index == len(ids) - 1:
        after = args.store / "export" / "pointcloud_map"
    else:
        after = export_map(
            args.lidarslam_python, args.store, ids[index + 1], args.out / "map_after"
        )
    return before, after


# --- report ---


def write_report(path: Path, summary: dict) -> None:
    lines = [
        "# Map store update check",
        "",
        f"**{summary['verdict'].upper()}** session {summary['session']} "
        f"(assessment: `{summary['recommendation']}`)",
        "",
    ]
    lines += [f"- {reason}" for reason in summary["reasons"]]
    checks = summary.get("checks")
    if checks:
        lines += [
            "",
            "| Map | Verdict | Places | PASS | WARN | FAIL |",
            "| --- | --- | --- | --- | --- | --- |",
        ]
        for name in ("before", "after"):
            c = checks[name]
            n = c["counts"]
            lines.append(
                f"| {name} | {c['verdict']} | {c['samples']} | {n['PASS']} | {n['WARN']} "
                f"| {n['FAIL']} |"
            )
        off = summary.get("off_old_map")
        if off and off["on_map"]:
            lines += [
                "",
                f"On the map before it, the session is off by more than 0.5 m or 3 deg "
                f"at {off['off']} of the {off['on_map']} places where that map holds "
                f"its scans ({off['share']:.0%}; median offset "
                f"{off['median_offset_m']:.2f} m).",
            ]
            if "beyond" in off:
                lines[-1] += (
                    f" At {off['beyond']} of them ({off['beyond_share']:.0%}) it is off "
                    f"by more than {BASELINE_MARGIN_M} m beyond the "
                    f"{BASELINE_PERCENTILE:.0f}th percentile of what the "
                    f"{off['history_sessions']} earlier checked sessions were off within "
                    f"{BASELINE_RADIUS_M:.0f} m (or where fewer than "
                    f"{BASELINE_MIN_SESSIONS} of them were checked)."
                )
        lines += [
            "",
            f"Reports: [before]({checks['before']['report']}), "
            f"[after]({checks['after']['report']}).",
        ]
        for key, title in (
            ("worse_to_fail", "Places that fail with the update"),
            ("worse", "Places that got worse"),
            ("better", "Places that got better"),
            ("less_pinned", "Places with only new unconstrained_* warnings"),
        ):
            rows = summary["places"][key]
            if not rows:
                continue
            lines += [
                "",
                f"## {title}",
                "",
                "| Route m | x | y | Before | After | Reasons before | Reasons after |",
                "| --- | --- | --- | --- | --- | --- | --- |",
            ]
            for row in rows[:50]:
                lines.append(
                    f"| {row['distance_m']:.0f} | {row['x']:.1f} | {row['y']:.1f} "
                    f"| {row['before']} | {row['after']} | {row['reasons_before'] or '-'} "
                    f"| {row['reasons_after'] or '-'} |"
                )
            if len(rows) > 50:
                lines.append(
                    f"| ... {len(rows) - 50} more in summary.json | | | | | | |"
                )
    path.write_text("\n".join(lines) + "\n")


# --- main ---


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description=__doc__.splitlines()[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="\n".join(__doc__.splitlines()[2:]),
    )
    accept_negative_exponents(parser)
    parser.add_argument(
        "--store", required=True, type=Path, help="lidar_slam map store"
    )
    parser.add_argument(
        "--run",
        type=Path,
        help="the live --out of the session (update_assessment/, "
        "trajectory_committed.tum); with --live, where live writes it",
    )
    parser.add_argument(
        "--live",
        action="store_true",
        help="add --bag to the store first: python -m lidarslam live BAG --store STORE "
        "--assess-update",
    )
    parser.add_argument(
        "--live-bag",
        type=Path,
        help="the bag live reads (default: --bag; give it with --scans-dir)",
    )
    parser.add_argument(
        "--live-args",
        default="",
        help="more arguments for live, as one string (odometry and backend params)",
    )
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--bag", type=Path)
    source.add_argument("--scans-dir", type=Path)
    parser.add_argument("--topic", default="/points_raw")
    parser.add_argument(
        "--out",
        type=Path,
        help=f"default: STORE/{CHECKS_DIR}/ID, with the earlier checks there as "
        "--history",
    )
    parser.add_argument("--session", help="the session (default: the assessment's)")
    parser.add_argument(
        "--assessment",
        type=Path,
        help="the assessment's summary.json (default: "
        "RUN/update_assessment/summary.json)",
    )
    parser.add_argument(
        "--trajectory",
        type=Path,
        help="the session in the store frame (default: RUN/trajectory_committed.tum)",
    )
    parser.add_argument("--map-before", type=Path)
    parser.add_argument("--map-after", type=Path)
    parser.add_argument(
        "--lidarslam-python",
        default=sys.executable,
        help="the Python with lidarslam installed, for store export",
    )
    parser.add_argument(
        "--check-anyway",
        action="store_true",
        help="run the check on keep and inspect too",
    )
    parser.add_argument(
        "--rollback-on-reject",
        action="store_true",
        help="take the session off the store on reject (it must be the "
        "latest): python -m lidarslam store rollback",
    )
    parser.add_argument("--strict", action="store_true", help="exit 1 on review too")
    parser.add_argument(
        "--history",
        type=Path,
        help="a directory of earlier sessions' update checks (each its --out, e.g. "
        "--out HISTORY/ID): a place counts toward review only where the session is off "
        "beyond what they were there",
    )
    parser.add_argument(
        "--no-history",
        action="store_true",
        help=f"without --out, do not judge against STORE/{CHECKS_DIR}",
    )
    parser.add_argument(
        "--keep-maps",
        action="store_true",
        help="without --out, keep the exported maps and scans in the check's directory",
    )
    # Passed to check_map_for_localization.py.
    parser.add_argument("--params", type=Path)
    parser.add_argument(
        "--sensor-pose",
        nargs=7,
        type=float,
        metavar=("X", "Y", "Z", "QX", "QY", "QZ", "QW"),
    )
    parser.add_argument("--every-m", type=float, default=5.0)
    parser.add_argument("--threads", type=int, default=0)
    parser.add_argument("--align-batch")
    return parser.parse_args(argv)


def run_check(
    args, map_path: Path, trajectory: Path, out: Path, scans_dir: Path | None
):
    argv = [
        "--map",
        str(map_path),
        "--trajectory",
        str(trajectory),
        "--out",
        str(out),
        "--every-m",
        str(args.every_m),
    ]
    if scans_dir is not None:
        argv += ["--scans-dir", str(scans_dir)]
    else:
        argv += ["--bag", str(args.bag), "--topic", args.topic]
    if args.params:
        argv += ["--params", str(args.params)]
    if args.sensor_pose:
        argv += ["--sensor-pose", *map(str, args.sensor_pose)]
    if args.threads:
        argv += ["--threads", str(args.threads)]
    if args.align_batch:
        argv += ["--align-batch", args.align_batch]
    if check.main(argv) == 2:
        raise RuntimeError(f"the map check on {map_path} failed (see above)")
    summary = json.loads((out / "summary.json").read_text())
    summary["report"] = str((out / "report.md").relative_to(args.out))
    return summary


def run_live(args, run: Path) -> int:
    """Adds the bag to the store: python -m lidarslam live BAG --store STORE --out RUN
    --assess-update, and the --live-args."""
    command = [
        args.lidarslam_python,
        "-m",
        "lidarslam",
        "live",
        str(args.live_bag or args.bag),
        "--store",
        str(args.store),
        "--out",
        str(run),
        "--assess-update",
        *shlex.split(args.live_args),
    ]
    print("running: " + " ".join(shlex.quote(c) for c in command), flush=True)
    return subprocess.call(command)


def main(argv=None) -> int:
    args = parse_args(argv)
    in_store = args.out is None
    moved_run = False
    if args.live:
        if args.bag is None and args.live_bag is None:
            print("error: --live needs --bag or --live-bag", file=sys.stderr)
            return 2
        if args.run is None:
            stamp = time.strftime("%Y%m%dT%H%M%S")
            args.run = args.store / CHECKS_DIR / f"live_{stamp}"
            moved_run = in_store
        args.run.parent.mkdir(parents=True, exist_ok=True)
        if run_live(args, args.run) != 0:
            print("error: lidarslam live failed (see above)", file=sys.stderr)
            return 2
    elif args.run is None:
        print("error: give --run (a live --out) or --live", file=sys.stderr)
        return 2
    assessment_path = args.assessment or args.run / "update_assessment" / "summary.json"
    trajectory = args.trajectory or args.run / "trajectory_committed.tum"
    try:
        assessment = json.loads(assessment_path.read_text())
    except (OSError, ValueError) as error:
        print(
            f"error: no assessment ({error}); run live with --assess-update or "
            "python -m lidarslam store assess",
            file=sys.stderr,
        )
        return 2
    session = args.session or assessment["session"]
    recommendation = assessment["recommendation"]
    if in_store:
        args.out = args.store / CHECKS_DIR / session
        if args.history is None and not args.no_history:
            args.history = args.store / CHECKS_DIR
    args.out.mkdir(parents=True, exist_ok=True)
    if moved_run:
        # The live run of this session next to its check.
        run = args.out / "run"
        shutil.rmtree(run, ignore_errors=True)
        shutil.move(str(args.run), str(run))
        args.run = run
        assessment_path = run / "update_assessment" / "summary.json"
        if args.trajectory is None:
            trajectory = run / "trajectory_committed.tum"
    summary = {
        "session": session,
        "recommendation": recommendation,
        "assessment": str(assessment_path),
    }
    comparison = None
    checked = recommendation in ("update", "remap") or args.check_anyway
    if checked:
        if not trajectory.is_file():
            print(f"error: no trajectory {trajectory}", file=sys.stderr)
            return 2
        try:
            before, after = maps(args, session)
            checks = {
                "before": run_check(
                    args, before, trajectory, args.out / "before", args.scans_dir
                )
            }
            # The second check reads the scans the first took.
            scans = args.scans_dir or args.out / "before" / "scans"
            checks["after"] = run_check(
                args, after, trajectory, args.out / "after", scans
            )
        except (OSError, ValueError, RuntimeError) as error:
            print(f"error: {error}", file=sys.stderr)
            return 2
        comparison = compare(
            read_places(args.out / "before" / "places.csv"),
            read_places(args.out / "after" / "places.csv"),
        )
        summary["checks"] = {
            k: {
                key: v[key]
                for key in (
                    "verdict",
                    "samples",
                    "counts",
                    "reasons",
                    "notes",
                    "report",
                )
            }
            for k, v in checks.items()
        }
        summary["places"] = comparison["places"]
        summary["unmatched_places"] = comparison["unmatched"]
        history = None
        if args.history:
            try:
                order = store_sessions(args.store)
            except (OSError, ValueError, KeyError):
                order = None
            history = read_history(args.history, session, order)
        summary["off_old_map"] = off_old_map(
            read_places(args.out / "before" / "places.csv"), history=history
        )
    if recommendation in ("update", "remap"):
        verdict, reasons = decide(recommendation, comparison, summary["off_old_map"])
    else:
        verdict, reasons = decide(recommendation, None)
    notes = summary["checks"] if checked else None
    if notes and notes["after"]["notes"] and not notes["before"]["notes"]:
        verdict = "reject"
        reasons.insert(
            0,
            "the check on the map with the session: "
            + " ".join(summary["checks"]["after"]["notes"]),
        )
    summary["verdict"], summary["reasons"] = verdict, reasons
    if verdict == "reject" and args.rollback_on_reject:
        if store_sessions(args.store)[-1] != session:
            reasons.append(
                f"not rolled back: session {session} is not the store's latest"
            )
        elif (
            subprocess.call(
                [
                    args.lidarslam_python,
                    "-m",
                    "lidarslam",
                    "store",
                    "rollback",
                    str(args.store),
                ],
                stdout=subprocess.DEVNULL,
            )
            == 0
        ):
            summary["rolled_back"] = True
            reasons.append(f"session {session} taken off the store")
        else:
            reasons.append("store rollback failed")
    summary["assessment"] = str(assessment_path)
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    write_report(args.out / "report.md", summary)
    if in_store and not args.keep_maps:
        for name in ("map_before", "map_after", "before/scans", "after/scans"):
            shutil.rmtree(args.out / name, ignore_errors=True)
    print(
        f"{verdict.upper()}: session {session} ({recommendation}); "
        + "; ".join(reasons)
        + f"; see {args.out / 'report.md'}"
    )
    if verdict == "review" and args.strict:
        return 1
    return EXIT[verdict]


if __name__ == "__main__":
    sys.exit(main())
