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

The verdict:
  keep    the assessment says the session changes nothing the map needs: no check
  reject  the assessment says inspect (the session does not fit the map); or on the
          map before it, the session is off (more than 0.5 m or 3 deg) at half the
          places where that map holds its scans (misplaced or drifted); or a place
          that did not fail on the map before fails on the map with the session
  review  places got worse, none to FAIL; or the session is off the map before it
          at a fifth of those places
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
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import check_map_for_localization as check

STATUS_RANK = check.STATUS_RANK
EXIT = {"adopt": 0, "keep": 0, "review": 0, "reject": 1}
# The session's trajectory against the map before it, where that map holds its scans
# (inlier ratio at least check.Thresholds().warn_inlier_ratio): the share of places
# offset by more than the check's FAIL offset (0.5 m or 3 deg) for review and reject.
REVIEW_OFF_SHARE = 0.2
REJECT_OFF_SHARE = 0.5
MIN_ON_MAP = 10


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


def off_old_map(before: list[dict], thresholds=None) -> dict:
    """How the session's trajectory sits on the map before it: the places where that
    map holds the scan, and those of them where the alignment moved the pose by more
    than the check's FAIL offset. The map with the session holds its scans along its
    own trajectory whatever its placement; the map before it does not."""
    thresholds = thresholds or check.Thresholds()
    on_map = [
        row
        for row in before
        if row["converged"] == "1"
        and math.isfinite(float(row["inlier_ratio"] or "nan"))
        and float(row["inlier_ratio"]) >= thresholds.warn_inlier_ratio
    ]
    off = [
        row
        for row in on_map
        if float(row["offset_m"]) > thresholds.fail_offset_m
        or float(row["offset_deg"]) > thresholds.fail_offset_deg
    ]
    offsets = sorted(float(row["offset_m"]) for row in on_map)
    return {
        "on_map": len(on_map),
        "off": len(off),
        "share": len(off) / len(on_map) if on_map else math.nan,
        "median_offset_m": offsets[len(offsets) // 2] if offsets else math.nan,
        "places": [
            {
                "distance_m": float(r["distance_m"]),
                "x": float(r["x"]),
                "y": float(r["y"]),
                "offset_m": float(r["offset_m"]),
                "offset_deg": float(r["offset_deg"]),
            }
            for r in off
        ],
    }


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
    off_share = None
    if off is not None and off["on_map"] >= MIN_ON_MAP:
        off_share = off["share"]
        if off_share >= REVIEW_OFF_SHARE:
            reasons.append(
                f"the session is off the map before it at {off['off']} of the "
                f"{off['on_map']} places where that map holds its scans ({off_share:.0%}; "
                f"median offset {off['median_offset_m']:.2f} m): misplaced or drifted, so "
                "adding it doubles the surfaces there"
            )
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
        reasons.append(f"{counts['worse']} places got worse, none to FAIL")
        verdict = "review"
    else:
        reasons.append("no place got worse")
        verdict = "adopt"
    if off_share is not None and off_share >= REVIEW_OFF_SHARE:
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
    parser.add_argument(
        "--store", required=True, type=Path, help="lidar_slam map store"
    )
    parser.add_argument(
        "--run",
        required=True,
        type=Path,
        help="the live --out of the session (update_assessment/, "
        "trajectory_committed.tum)",
    )
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--bag", type=Path)
    source.add_argument("--scans-dir", type=Path)
    parser.add_argument("--topic", default="/points_raw")
    parser.add_argument("--out", required=True, type=Path)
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


def main(argv=None) -> int:
    args = parse_args(argv)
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
    args.out.mkdir(parents=True, exist_ok=True)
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
        summary["off_old_map"] = off_old_map(
            read_places(args.out / "before" / "places.csv")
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
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    write_report(args.out / "report.md", summary)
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
