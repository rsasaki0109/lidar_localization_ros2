#!/usr/bin/env python3
"""scripts/check_map_update.py: comparing the map check before and after a store
update, the session's offset from the map before it, and the verdict."""

from __future__ import annotations

import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import check_map_update as update


def place(
    stamp,
    status="PASS",
    reasons="",
    offset_m=0.05,
    offset_deg=0.2,
    inlier_ratio=0.95,
    converged="1",
):
    """A row of places.csv as csv.DictReader reads it."""
    return {
        "sample": str(stamp),
        "stamp": f"{stamp:.6f}",
        "distance_m": str(5.0 * stamp),
        "x": str(5.0 * stamp),
        "y": "0.0",
        "status": status,
        "reasons": reasons,
        "offset_m": str(offset_m),
        "offset_deg": str(offset_deg),
        "inlier_ratio": str(inlier_ratio),
        "converged": converged,
    }


class CompareTest(unittest.TestCase):
    def test_places_sorted_by_what_changed(self):
        before = [
            place(0),
            place(1, "FAIL", "scan_off_map"),
            place(2),
            place(3, "FAIL", "no_map_here"),
            place(4, "WARN", "pose_offset"),
        ]
        after = [
            place(0, "FAIL", "pose_offset"),
            place(1),
            place(2, "WARN", "no_return_left"),
            place(3, "FAIL", "no_map_here"),
            place(4, "WARN", "pose_offset"),
        ]
        places = update.compare(before, after)["places"]
        self.assertEqual([p["stamp"] for p in places["worse_to_fail"]], [0.0])
        self.assertEqual([p["stamp"] for p in places["worse"]], [2.0])
        self.assertEqual([p["stamp"] for p in places["better"]], [1.0])
        self.assertEqual([p["stamp"] for p in places["still_fail"]], [3.0])
        self.assertEqual([p["stamp"] for p in places["same"]], [4.0])

    def test_how_the_surfaces_pin_the_pose_is_not_a_regression(self):
        # New ground under a scan lowers the share of it that pins the pose
        # horizontally: listed, not counted as worse.
        before = [place(0), place(1, "WARN", "unconstrained_along")]
        after = [
            place(0, "WARN", "unconstrained_across"),
            place(1, "WARN", "unconstrained_along no_return_left"),
        ]
        places = update.compare(before, after)["places"]
        self.assertEqual([p["stamp"] for p in places["less_pinned"]], [0.0])
        self.assertEqual([p["stamp"] for p in places["same"]], [0.0])
        self.assertEqual([p["stamp"] for p in places["worse"]], [1.0])


class OffOldMapTest(unittest.TestCase):
    def test_counts_only_where_the_old_map_holds_the_scan(self):
        rows = [place(i) for i in range(6)]
        rows += [place(6, offset_m=0.9), place(7, offset_deg=4.0)]
        rows += [place(8, offset_m=2.0, inlier_ratio=0.3), place(9, converged="0")]
        off = update.off_old_map(rows)
        self.assertEqual((off["on_map"], off["off"]), (8, 2))
        self.assertAlmostEqual(off["share"], 0.25)


class HistoryTest(unittest.TestCase):
    """--history: a place counts toward review only where the session is off beyond
    what the earlier sessions were off there."""

    def earlier(self, offset_m, xs=range(10)):
        return [{"x": 5.0 * i, "y": 0.0, "offset_m": offset_m} for i in xs]

    def test_percentile(self):
        self.assertAlmostEqual(update.percentile([0.1, 0.2, 0.3, 0.4, 0.5], 75), 0.4)
        self.assertAlmostEqual(update.percentile([0.0, 1.0], 75), 0.75)

    def test_baseline_needs_two_earlier_sessions_nearby(self):
        self.assertIsNone(update.baseline_offset(0.0, 0.0, [self.earlier(0.4)]))
        far = [{"x": 100.0, "y": 0.0, "offset_m": 0.4}]
        self.assertIsNone(update.baseline_offset(0.0, 0.0, [self.earlier(0.4), far]))
        base = update.baseline_offset(
            0.0, 0.0, [self.earlier(0.2), self.earlier(0.4), self.earlier(0.6)]
        )
        self.assertAlmostEqual(base, 0.5)

    def test_off_beyond_what_the_store_was(self):
        # A session 0.6 m off everywhere, on a store whose sessions came in 0.4-0.5 m
        # off at its first five places and 0.1 m off at the rest.
        rows = [place(i, offset_m=0.6) for i in range(10)]
        history = [
            self.earlier(0.4, range(5)) + self.earlier(0.1, range(5, 10)),
            self.earlier(0.5, range(5)) + self.earlier(0.1, range(5, 10)),
        ]
        off = update.off_old_map(rows, history=history)
        self.assertEqual((off["off"], off["beyond"]), (10, 5))
        self.assertAlmostEqual(off["beyond_share"], 0.5)
        self.assertEqual(off["history_sessions"], 2)
        # No history: every offset place counts, as before.
        off = update.off_old_map(rows, history=[])
        self.assertEqual(off["beyond"], 10)
        self.assertNotIn("beyond", update.off_old_map(rows))

    def test_read_history_takes_the_earlier_sessions_still_in_the_map(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            header = "x,y,offset_m,converged,inlier_ratio\n"
            for sid, verdict in (
                ("0001", "adopt"),
                ("0002", "reject"),
                ("0003", "keep"),
                ("0004", "review"),
                ("0005", "adopt"),
            ):
                (tmp / sid / "before").mkdir(parents=True)
                (tmp / sid / "summary.json").write_text(
                    json.dumps({"session": sid, "verdict": verdict})
                )
                (tmp / sid / "before" / "places.csv").write_text(
                    header + "0,0,0.3,1,0.9\n1,0,0.9,1,0.2\n"
                )
            history = update.read_history(tmp, "0004")
            # 0001 and 0003: 0002 was rejected, 0005 comes after; only the place on
            # the map (inlier ratio 0.9).
            self.assertEqual(len(history), 2)
            self.assertEqual(history[0], [{"x": 0.0, "y": 0.0, "offset_m": 0.3}])
            # The store's order wins over the IDs.
            order = ["0005", "0001", "0004"]
            self.assertEqual(len(update.read_history(tmp, "0004", order)), 2)
            self.assertEqual(len(update.read_history(tmp, "0001", order)), 1)


class DecideTest(unittest.TestCase):
    def comparison(self, before=None, **counts):
        """Counts of places by bucket; `before` gives the status the worse_to_fail and
        better places had on the map before (default: WARN)."""
        before = before or {}
        places = {
            k: [{"before": before.get(k, "WARN")}] * counts.get(k, 0)
            for k in (
                "worse_to_fail",
                "worse",
                "better",
                "still_fail",
                "same",
                "less_pinned",
            )
        }
        return {"places": places, "unmatched": 0}

    def off(self, share, on_map=100):
        return {
            "on_map": on_map,
            "off": int(share * on_map),
            "share": share,
            "median_offset_m": 0.3,
        }

    def test_the_assessment_comes_first(self):
        self.assertEqual(update.decide("keep", None)[0], "keep")
        self.assertEqual(update.decide("inspect", None)[0], "reject")

    def test_verdicts(self):
        c = self.comparison
        self.assertEqual(
            update.decide("update", c(better=40), self.off(0.0))[0], "adopt"
        )
        # A few places of a long route that got worse, none to FAIL: listed.
        verdict, reasons = update.decide("update", c(better=40, worse=2), self.off(0.0))
        self.assertEqual(verdict, "adopt")
        self.assertIn("2 of the 42 places got worse", reasons[0])
        # 5% of the places, or more than got better: review.
        self.assertEqual(
            update.decide("update", c(better=40, worse=3), self.off(0.0))[0], "review"
        )
        self.assertEqual(
            update.decide("update", c(better=1, worse=2, same=60), self.off(0.0))[0],
            "review",
        )
        # A place that passed and now fails: rejected whatever got better.
        self.assertEqual(
            update.decide(
                "update",
                c(
                    before={"worse_to_fail": "PASS", "better": "FAIL"},
                    better=40,
                    worse_to_fail=1,
                ),
                self.off(0.0),
            )[0],
            "reject",
        )
        # A place that warned and now fails, while the update fixes many that failed.
        verdict, reasons = update.decide(
            "update",
            c(before={"better": "FAIL"}, better=38, worse_to_fail=1),
            self.off(0.0),
        )
        self.assertEqual(verdict, "review")
        self.assertIn("only warned", reasons[0])
        # ... but failures that rise on balance still reject.
        self.assertEqual(
            update.decide("update", c(better=3, worse_to_fail=2), self.off(0.0))[0],
            "reject",
        )
        # Off the map before it: drifted or misplaced, whatever the map with it says.
        self.assertEqual(
            update.decide("update", c(better=40), self.off(0.3))[0], "review"
        )
        verdict, reasons = update.decide("update", c(better=40), self.off(0.6))
        self.assertEqual(verdict, "reject")
        self.assertIn("off the map before it", reasons[0])
        # With history: review on the places off beyond the earlier sessions, reject
        # still on all the places off.
        beyond = dict(self.off(0.4), beyond=10, beyond_share=0.1, history_sessions=5)
        verdict, reasons = update.decide("update", c(better=40), beyond)
        self.assertEqual(verdict, "adopt")
        self.assertIn("as off as the sessions already in the store", reasons[0])
        beyond = dict(self.off(0.4), beyond=25, beyond_share=0.25, history_sessions=5)
        self.assertEqual(update.decide("update", c(better=40), beyond)[0], "review")
        beyond = dict(self.off(0.6), beyond=0, beyond_share=0.0, history_sessions=5)
        self.assertEqual(update.decide("update", c(better=40), beyond)[0], "reject")
        # Too few places on the old map to judge the offset.
        self.assertEqual(
            update.decide("update", c(better=40), self.off(0.6, on_map=5))[0], "adopt"
        )


class MainTest(unittest.TestCase):
    def test_keep_and_inspect_need_no_check(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            run = tmp / "run"
            (run / "update_assessment").mkdir(parents=True)
            for recommendation, code in (("keep", 0), ("inspect", 1)):
                (run / "update_assessment" / "summary.json").write_text(
                    json.dumps({"session": "0001", "recommendation": recommendation})
                )
                out = tmp / recommendation
                status = update.main(
                    [
                        "--store",
                        str(tmp / "store"),
                        "--run",
                        str(run),
                        "--scans-dir",
                        str(tmp),
                        "--out",
                        str(out),
                    ]
                )
                self.assertEqual(status, code)
                summary = json.loads((out / "summary.json").read_text())
                self.assertNotIn("checks", summary)
                self.assertTrue((out / "report.md").is_file())

    def test_live_into_the_store(self):
        # A stand-in lidarslam whose live writes a keep assessment for session 0003.
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            package = tmp / "fake" / "lidarslam"
            package.mkdir(parents=True)
            (package / "__init__.py").write_text("")
            (package / "__main__.py").write_text(
                "import json, sys\n"
                "from pathlib import Path\n"
                "args = sys.argv[1:]\n"
                "assert args[0] == 'live' and '--assess-update' in args\n"
                "assert '--odometry-params' in args\n"
                "out = Path(args[args.index('--out') + 1]) / 'update_assessment'\n"
                "out.mkdir(parents=True)\n"
                "(out / 'summary.json').write_text(json.dumps("
                "{'session': '0003', 'recommendation': 'keep'}))\n"
            )
            store = tmp / "store"
            store.mkdir()
            env = dict(os.environ)
            os.environ["PYTHONPATH"] = str(tmp / "fake")
            try:
                status = update.main(
                    [
                        "--store",
                        str(store),
                        "--bag",
                        str(tmp / "bag"),
                        "--live",
                        "--live-args",
                        "--odometry-params odom.yaml",
                    ]
                )
            finally:
                os.environ.clear()
                os.environ.update(env)
            self.assertEqual(status, 0)
            checks = store / update.CHECKS_DIR
            summary = json.loads((checks / "0003" / "summary.json").read_text())
            self.assertEqual(summary["verdict"], "keep")
            # The live run sits next to the check; nothing pending is left.
            self.assertTrue(
                (
                    checks / "0003" / "run" / "update_assessment" / "summary.json"
                ).is_file()
            )
            self.assertEqual(sorted(p.name for p in checks.iterdir()), ["0003"])

    def test_live_needs_a_bag(self):
        with tempfile.TemporaryDirectory() as tmp:
            status = update.main(
                ["--store", tmp, "--scans-dir", tmp, "--live", "--out", tmp + "/o"]
            )
            self.assertEqual(status, 2)

    def test_no_assessment_is_bad_input(self):
        with tempfile.TemporaryDirectory() as tmp:
            status = update.main(
                [
                    "--store",
                    tmp,
                    "--run",
                    tmp,
                    "--scans-dir",
                    tmp,
                    "--out",
                    str(Path(tmp) / "out"),
                ]
            )
            self.assertEqual(status, 2)


if __name__ == "__main__":
    unittest.main()
