#!/usr/bin/env python3
"""Does a G2 query slow the odometry? Correlate queries with the odom TF delay.

Reads from a benchmark run directory
  quickstart.log  global_localization_node's "query N started" / "query answered"
                  lines (wall clock) give the intervals the search ran
  odom_tf.csv     record_pose.py: wall-clock arrival and header stamp of every
                  odom TF
  alignment.jsonl record_pose.py: the localizer's per-scan alignment time (the
                  localizer's share is read off the same query intervals)

A bag is played in real time, so an odom TF stamped s should arrive at about
s + c. The delay of an arrival is (wall - stamp) minus its 2nd percentile over the run
(c), so it is 0 for an odometry on time and grows when the odometry (or anything
before it) is held up. With --bag (a rosbag2 sqlite3 directory) a dropout is also
counted: consecutive odom TFs with a scan of the bag between their stamps, i.e. scans
the odometry took but published no TF for. Scans the bag itself lacks are not
dropouts; outdoor_hard_02b has 163 input gaps over 0.25 s.

usage: g2_starvation_report.py RUN_DIR [RUN_DIR ...] [--bag BAG_DIR] [--delay SEC]
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import re
import sqlite3
import sys
from pathlib import Path

STARTED = re.compile(
    r"\[(\d+\.\d+)\] \[global_localization_node\]: query (\d+) started"
)
ANSWERED = re.compile(
    r"\[(\d+\.\d+)\] \[global_localization_node\]: query answered: (\{.*)"
)


def read_queries(log: Path) -> list[dict]:
    """The wall-clock interval of every G2 query in a quickstart.log."""
    queries: list[dict] = []
    pending: float | None = None
    if not log.is_file():
        return queries
    for line in log.read_text(encoding="utf-8", errors="replace").splitlines():
        started = STARTED.search(line)
        if started:
            pending = float(started.group(1))
            continue
        answered = ANSWERED.search(line)
        if answered and pending is not None:
            end = float(answered.group(1))
            try:
                runtime = float(json.loads(answered.group(2)).get("runtime_sec", 0.0))
            except json.JSONDecodeError:
                runtime = end - pending
            queries.append({"start": pending, "end": end, "runtime_sec": runtime})
            pending = None
    return queries


def read_arrivals(path: Path) -> list[tuple[float, float]]:
    """(wall, stamp) of every odom TF in odom_tf.csv."""
    if not path.is_file():
        return []
    with path.open(encoding="utf-8") as handle:
        return [
            (float(row["wall_sec"]), float(row["stamp_sec"]))
            for row in csv.DictReader(handle)
        ]


def read_alignment(path: Path) -> list[tuple[float, float]]:
    """(scan stamp, alignment_time_sec) of every localizer scan in alignment.jsonl."""
    scans: list[tuple[float, float]] = []
    if not path.is_file():
        return scans
    for line in path.read_text(encoding="utf-8").splitlines():
        try:
            record = json.loads(line)
            scans.append((float(record["stamp"]), float(record["alignment_time_sec"])))
        except (ValueError, KeyError):
            continue
    return scans


def bag_scan_stamps(bag: Path, topic: str = "/livox/points") -> list[float]:
    """Stamps (bag time, s) of the messages of TOPIC in a sqlite3 rosbag2."""
    stamps: list[float] = []
    for db in sorted(bag.glob("*.db3")):
        con = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
        try:
            row = con.execute(
                "select id from topics where name = ?", (topic,)
            ).fetchone()
            if row:
                stamps += [
                    r[0] * 1.0e-9
                    for r in con.execute(
                        "select timestamp from messages where topic_id = ?", (row[0],)
                    )
                ]
        finally:
            con.close()
    return sorted(stamps)


def percentile(values: list[float], fraction: float) -> float:
    ordered = sorted(values)
    return (
        ordered[min(len(ordered) - 1, int(fraction * len(ordered)))] if ordered else 0.0
    )


def summarize(run_dir: Path, bag_stamps: list[float] | None, delay_sec: float) -> dict:
    queries = read_queries(run_dir / "quickstart.log")
    arrivals = read_arrivals(run_dir / "odom_tf.csv")
    floor = percentile([w - s for w, s in arrivals], 0.02)

    def inside(wall: float) -> bool:
        return any(q["start"] <= wall <= q["end"] for q in queries)

    delays = {True: [], False: []}
    dropouts = {True: 0, False: 0}
    stamp_gap_max = {True: 0.0, False: 0.0}
    bag_tolerance = 0.03  # the TF stamp is within ~15 ms of the scan's
    for (_w0, s0), (w1, s1) in zip(arrivals, arrivals[1:]):
        key = inside(w1)
        delays[key].append(w1 - s1 - floor)
        stamp_gap_max[key] = max(stamp_gap_max[key], s1 - s0)
        if bag_stamps:
            lo = bisect.bisect_right(bag_stamps, s0 + bag_tolerance)
            hi = bisect.bisect_left(bag_stamps, s1 - bag_tolerance)
            if hi > lo:
                dropouts[key] += 1
    query_sec = sum(q["end"] - q["start"] for q in queries)
    total_sec = arrivals[-1][0] - arrivals[0][0] if len(arrivals) > 1 else 0.0
    # Localizer: a scan counts for a query when it was stamped (on the wall clock
    # of the player, floor + stamp) inside it.
    align = {True: [], False: []}
    for stamp, seconds in read_alignment(run_dir / "alignment.jsonl"):
        align[inside(stamp + floor)].append(seconds)

    def block(key: bool) -> dict:
        values = delays[key]
        return {
            "arrivals": len(values),
            "delay_mean_sec": round(sum(values) / len(values), 3) if values else 0.0,
            "delay_p95_sec": round(percentile(values, 0.95), 3),
            "delay_max_sec": round(max(values, default=0.0), 3),
            "late": sum(1 for v in values if v > delay_sec),
            "late_per_min": round(
                60.0
                * sum(1 for v in values if v > delay_sec)
                / max(1.0, query_sec if key else total_sec - query_sec),
                2,
            ),
            "dropouts": dropouts[key],
            "stamp_gap_max_sec": round(stamp_gap_max[key], 2),
        }

    def localizer(key: bool) -> dict:
        values = align[key]
        return {
            "scans": len(values),
            "alignment_mean_sec": round(sum(values) / len(values), 3)
            if values
            else 0.0,
            "alignment_p95_sec": round(percentile(values, 0.95), 3),
        }

    return {
        "run": str(run_dir),
        "queries": len(queries),
        "query_sec_mean": round(query_sec / len(queries), 2) if queries else 0.0,
        "query_sec_max": round(
            max((q["runtime_sec"] for q in queries), default=0.0), 2
        ),
        "query_total_sec": round(query_sec, 1),
        "in_query": block(True),
        "outside_query": block(False),
        "localizer_in_query": localizer(True),
        "localizer_outside_query": localizer(False),
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument(
        "--bag", type=Path, help="rosbag2 sqlite3 directory, to count dropouts"
    )
    parser.add_argument("--topic", default="/livox/points")
    parser.add_argument("--delay", type=float, default=0.5, help="a late TF: seconds")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)
    stamps = bag_scan_stamps(args.bag, args.topic) if args.bag else None
    reports = [summarize(run, stamps, args.delay) for run in args.runs]
    if args.json:
        json.dump(reports, sys.stdout, indent=1)
        print()
        return 0
    print(
        f"late = odom TF arriving more than {args.delay:g} s after its stamp's schedule\n"
        "| run | G2 queries | query mean/max (s) | in query: late (per min) / max delay (s) "
        "/ dropouts | outside: late (per min) / max delay (s) / dropouts "
        "| localizer alignment mean (s): in / outside query |\n"
        "|---|---|---|---|---|---|"
    )
    for r in reports:
        i, o = r["in_query"], r["outside_query"]
        print(
            f"| {r['run']} | {r['queries']} | {r['query_sec_mean']}/{r['query_sec_max']} "
            f"| {i['late']} ({i['late_per_min']}) / {i['delay_max_sec']} / {i['dropouts']} "
            f"| {o['late']} ({o['late_per_min']}) / {o['delay_max_sec']} / {o['dropouts']} "
            f"| {r['localizer_in_query']['alignment_mean_sec']} / "
            f"{r['localizer_outside_query']['alignment_mean_sec']} |"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
