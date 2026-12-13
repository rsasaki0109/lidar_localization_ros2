#!/usr/bin/env python3
"""scripts/check_map_update.py: comparing the map check before and after a store
update, the session's offset from the map before it, and the verdict."""

from __future__ import annotations

import json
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
        self.assertEqual(
            update.decide("update", c(better=40, worse=2), self.off(0.0))[0], "review"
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
