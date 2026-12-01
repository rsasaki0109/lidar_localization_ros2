#!/usr/bin/env python3
"""g2_starvation_report.py: G2 queries against the odom TF delay and the localizer."""

from __future__ import annotations

import json
import sqlite3
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools" / "benchmark"))

import g2_starvation_report as report

# Wall clock = stamp + 1000 s, so the player is on time when delay is 0.
OFFSET = 1000.0


def log_line(wall, text):
    return f"[global_localization_node.py-3] [INFO] [{wall:.9f}] [global_localization_node]: {text}\n"


def write_run(directory: Path, delays: dict[float, float], query=(1005.0, 1008.0)):
    """Odom TFs every 0.1 s over stamps 0-10 s, a TF at STAMP late by DELAYS[STAMP]."""
    lines = ["wall_sec,stamp_sec\n"]
    for index in range(101):
        stamp = index / 10
        wall = stamp + OFFSET + delays.get(stamp, 0.0)
        lines.append(f"{wall:.3f},{stamp:.3f}\n")
    (directory / "odom_tf.csv").write_text("".join(lines), encoding="utf-8")
    (directory / "quickstart.log").write_text(
        log_line(query[0], "query 1 started: points=1 source=bbs backend=cpp")
        + log_line(query[1], 'query answered: {"runtime_sec": 3.0}'),
        encoding="utf-8",
    )
    records = [
        {
            "stamp": index / 2,
            "alignment_time_sec": 0.2 if 5.0 <= index / 2 <= 8.0 else 0.1,
        }
        for index in range(20)
    ]
    (directory / "alignment.jsonl").write_text(
        "".join(json.dumps(r) + "\n" for r in records), encoding="utf-8"
    )


class StarvationReportTest(unittest.TestCase):
    def test_reads_the_query_interval_and_runtime(self):
        with tempfile.TemporaryDirectory() as directory:
            write_run(Path(directory), {})
            queries = report.read_queries(Path(directory) / "quickstart.log")
        self.assertEqual(
            queries, [{"start": 1005.0, "end": 1008.0, "runtime_sec": 3.0}]
        )

    def test_a_late_tf_counts_inside_or_outside_the_query(self):
        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory)
            write_run(run, {6.0: 0.8, 2.0: 0.6})
            result = report.summarize(run, None, 0.5)
        self.assertEqual(result["queries"], 1)
        self.assertEqual(result["in_query"]["late"], 1)
        self.assertAlmostEqual(result["in_query"]["delay_max_sec"], 0.8, places=2)
        self.assertEqual(result["outside_query"]["late"], 1)
        self.assertAlmostEqual(result["outside_query"]["delay_max_sec"], 0.6, places=2)

    def test_the_localizer_alignment_time_is_split_by_the_query(self):
        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory)
            write_run(run, {})
            result = report.summarize(run, None, 0.5)
        self.assertAlmostEqual(result["localizer_in_query"]["alignment_mean_sec"], 0.2)
        self.assertAlmostEqual(
            result["localizer_outside_query"]["alignment_mean_sec"], 0.1
        )

    def test_a_bag_scan_without_a_tf_is_a_dropout_one_the_bag_lacks_is_not(self):
        with tempfile.TemporaryDirectory() as directory:
            run = Path(directory)
            write_run(run, {})
            # Remove the TF at 6.0 s: the bag scan there now has none.
            lines = (run / "odom_tf.csv").read_text(encoding="utf-8").splitlines(True)
            (run / "odom_tf.csv").write_text(
                "".join(line for line in lines if not line.endswith(",6.000\n")),
                encoding="utf-8",
            )
            scans = [index / 10 + 0.001 for index in range(101)]
            result = report.summarize(run, scans, 0.5)
            self.assertEqual(result["in_query"]["dropouts"], 1)
            self.assertEqual(result["outside_query"]["dropouts"], 0)
            # The bag has no scan at 6.0 s either: the same gap is its own.
            result = report.summarize(
                run, [s for s in scans if abs(s - 6.001) > 1e-6], 0.5
            )
            self.assertEqual(result["in_query"]["dropouts"], 0)

    def test_bag_scan_stamps_come_from_the_sqlite_bag(self):
        with tempfile.TemporaryDirectory() as directory:
            db = Path(directory) / "bag_0.db3"
            con = sqlite3.connect(db)
            con.execute("create table topics (id integer, name text)")
            con.execute("create table messages (topic_id integer, timestamp integer)")
            con.execute("insert into topics values (1, '/livox/points'), (2, '/other')")
            con.executemany(
                "insert into messages values (?, ?)",
                [(1, 2_000_000_000), (2, 1), (1, 1_000_000_000)],
            )
            con.commit()
            con.close()
            stamps = report.bag_scan_stamps(Path(directory))
        self.assertEqual(stamps, [1.0, 2.0])


if __name__ == "__main__":
    sys.exit(unittest.main())
