#!/usr/bin/env python3
"""Score a detector against the simulator's objects, next to the localization.

Reads what record_perception.py wrote into a run directory (``perception_events.csv``,
``perception_points.csv``) and the run's pose (``est.tum``) and ground truth, and
scores per scan, from the first scan that has an injected object on:

- objects: each scan's detections are matched one to one to its ground-truth objects
  (greedy, closest first, centres within ``MATCH_RADIUS_M`` in x, y). Precision,
  recall (also of the objects within ``NEAR_RANGE_M`` of the sensor), the mean and
  median centre error of the matches, and ID switches: a ground-truth object matched
  to a different detection id than the last time it was matched.
- points: of the injected points, how many the detector flagged (recall) and how
  many of the flagged points are injected (precision).
- latency: a detection array's receive time less its stamp.
- before the first object: the detections there are false positives (real movers or
  noise), counted per scan.

Everything is also split by the localization error at that scan: below
``LOC_THRESHOLD_M`` (loc_good), from it up (loc_bad), and scans with no pose within
``POSE_TOLERANCE_SEC`` (loc_none), since the detector works in the map frame with the
localizer's pose. loc_bad is split once more into loc_mid (0.3 to ``LOST_M``) and
loc_far (``LOST_M`` and more: the localizer is lost).

usage: perception_eval.py RUN_DIR --gt GT.tum [--est est.tum]
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import benchmark_eval

MATCH_RADIUS_M = 1.0
NEAR_RANGE_M = 20.0
LOC_THRESHOLD_M = 0.3
# An estimate this close in time to a scan is the scan's pose (the localizer under
# load skips scans; the pose moves little in a quarter of a second).
POSE_TOLERANCE_SEC = 0.25
# loc_bad is also split: off by less than LOST_M (loc_mid) or lost (loc_far).
LOST_M = 1.0
GROUPS = ("overall", "loc_good", "loc_bad", "loc_mid", "loc_far", "loc_none")


def stamp_key(stamp: float) -> int:
    return round(stamp * 1e6)


def load_events(path):
    """({stamp key: [object]} of the ground truth, {stamp key: (recv, [object])} of the
    detector), each object a dict of id, x, y, z, sx, sy, sz, yaw, score."""
    gt: dict[int, list] = {}
    det: dict[int, tuple[float, list]] = {}
    try:
        stream = open(path, newline="", encoding="utf-8")  # noqa: SIM115
    except OSError:
        return gt, det
    with stream:
        for row in csv.DictReader(stream):
            kind, key = row["kind"], stamp_key(float(row["stamp"]))
            side = kind.partition("_")[0]
            target = gt if side == "gt" else det
            if kind.endswith("_scan"):
                if side == "gt":
                    gt.setdefault(key, [])
                else:
                    det.setdefault(key, (float(row["recv"]), []))
                continue
            obj = {
                "id": row["id"],
                "x": float(row["x"]),
                "y": float(row["y"]),
                "z": float(row["z"]),
                "sx": float(row["sx"]),
                "sy": float(row["sy"]),
                "sz": float(row["sz"]),
                "yaw": float(row["yaw"]),
                "score": float(row["score"]) if row["score"] else 0.0,
            }
            if target is gt:
                gt.setdefault(key, []).append(obj)
            else:
                det.setdefault(key, (float(row["recv"]), []))[1].append(obj)
    return gt, det


def load_points(path):
    """{stamp key: (injected, flagged, true positive)}."""
    out = {}
    try:
        with open(path, newline="", encoding="utf-8") as stream:
            for row in csv.DictReader(stream):
                out[stamp_key(float(row["stamp"]))] = (
                    int(row["injected"]),
                    int(row["flagged"]),
                    int(row["true_positive"]),
                )
    except OSError:
        pass
    return out


def match_greedy(gt_xy: np.ndarray, det_xy: np.ndarray, radius: float):
    """Pairs (ground truth index, detection index, distance), closest first, one to
    one, within RADIUS."""
    if not len(gt_xy) or not len(det_xy):
        return []
    d = np.linalg.norm(gt_xy[:, None, :] - det_xy[None, :, :], axis=2)
    pairs, used_g, used_d = [], set(), set()
    for flat in np.argsort(d, axis=None):
        g, k = divmod(int(flat), d.shape[1])
        if d[g, k] > radius:
            break
        if g in used_g or k in used_d:
            continue
        pairs.append((g, k, float(d[g, k])))
        used_g.add(g)
        used_d.add(k)
    return pairs


def localization_errors(estimate: np.ndarray, truth: np.ndarray):
    """(stamps, xy errors, ground-truth xy) of the estimate's poses that have a
    ground-truth pose in time; empty arrays if none."""
    est, gt = benchmark_eval.match_to_ground_truth(estimate, truth)
    if len(est) == 0:
        return np.zeros(0), np.zeros(0), np.zeros((0, 2))
    order = np.argsort(est[:, 0])
    est, gt = est[order], gt[order]
    return est[:, 0], np.hypot(est[:, 1] - gt[:, 1], est[:, 2] - gt[:, 2]), gt[:, 1:3]


def _ratio(a: float, b: float):
    return float(a) / b if b > 0 else None


class _Tally:
    def __init__(self):
        self.scans = self.gt = self.det = self.tp = self.near_gt = self.near_tp = 0
        self.switches = 0
        self.errors: list[float] = []
        self.p_injected = self.p_flagged = self.p_tp = 0

    def as_dict(self) -> dict:
        errors = np.array(self.errors)
        return {
            "scans": self.scans,
            "gt_objects": self.gt,
            "detections": self.det,
            "true_positives": self.tp,
            "precision": _ratio(self.tp, self.det),
            "recall": _ratio(self.tp, self.gt),
            "recall_near": _ratio(self.near_tp, self.near_gt),
            "id_switches": self.switches,
            "id_switches_per_match": _ratio(self.switches, self.tp),
            "mean_center_error_m": float(errors.mean()) if len(errors) else None,
            "median_center_error_m": float(np.median(errors)) if len(errors) else None,
            "points_injected": self.p_injected,
            "points_flagged": self.p_flagged,
            "points_true_positive": self.p_tp,
            "point_precision": _ratio(self.p_tp, self.p_flagged),
            "point_recall": _ratio(self.p_tp, self.p_injected),
        }


def score_perception(
    gt_events: dict,
    det_events: dict,
    points: dict,
    estimate: np.ndarray,
    truth: np.ndarray,
    radius: float = MATCH_RADIUS_M,
    loc_threshold: float = LOC_THRESHOLD_M,
    near_range: float = NEAR_RANGE_M,
) -> dict:
    """The perception metrics of one run (see the module docstring)."""
    stamps = sorted(gt_events)
    est_t, est_err, est_gt_xy = localization_errors(estimate, truth)
    tallies = {name: _Tally() for name in GROUPS}
    pre = {name: [0, 0] for name in GROUPS}  # scans, false positives
    # The detector's scans before the first ground-truth object: false positives only.
    first = next((k for k in stamps if gt_events[k]), None)
    missed = 0
    last_match: dict[str, str] = {}
    for key in stamps:
        t = key * 1e-6
        has_det = key in det_events
        dets = det_events[key][1] if has_det else []
        error, sensor_xy = None, None
        if len(est_t):
            i = int(np.argmin(np.abs(est_t - t)))
            if abs(est_t[i] - t) <= POSE_TOLERANCE_SEC:
                error, sensor_xy = float(est_err[i]), est_gt_xy[i]
        if error is None:
            names = ("overall", "loc_none")
        elif error < loc_threshold:
            names = ("overall", "loc_good")
        else:
            names = ("overall", "loc_bad", "loc_mid" if error < LOST_M else "loc_far")
        if first is None or key < first:
            if has_det:
                for name in names:
                    pre[name][0] += 1
                    pre[name][1] += len(dets)
            continue
        if not has_det:
            missed += 1
        gts = gt_events[key]
        gt_xy = np.array([[o["x"], o["y"]] for o in gts]).reshape(-1, 2)
        det_xy = np.array([[o["x"], o["y"]] for o in dets]).reshape(-1, 2)
        pairs = match_greedy(gt_xy, det_xy, radius)
        near = (
            np.linalg.norm(gt_xy - sensor_xy, axis=1) <= near_range
            if sensor_xy is not None
            else np.zeros(len(gts), dtype=bool)
        )
        matched_near = sum(1 for g, _, _ in pairs if near[g])
        switches = 0
        for g, k, _ in pairs:
            before = last_match.get(gts[g]["id"])
            if before is not None and before != dets[k]["id"]:
                switches += 1
            last_match[gts[g]["id"]] = dets[k]["id"]
        p = points.get(key)
        for name in names:
            t_ = tallies[name]
            t_.scans += 1
            t_.gt += len(gts)
            t_.det += len(dets)
            t_.tp += len(pairs)
            t_.near_gt += int(near.sum())
            t_.near_tp += matched_near
            t_.switches += switches
            t_.errors.extend(d for _, _, d in pairs)
            if p is not None and has_det:
                t_.p_injected += p[0]
                t_.p_flagged += p[1]
                t_.p_tp += p[2]
    latency = np.array([recv - key * 1e-6 for key, (recv, _) in det_events.items()])
    result = {name: tallies[name].as_dict() for name in GROUPS}
    result.update(
        {
            "first_object_stamp": first * 1e-6 if first is not None else None,
            "scans_without_detector_message": missed,
            "pre_injection": {
                name: {
                    "scans": scans,
                    "false_positives": false,
                    "false_positives_per_scan": _ratio(false, scans),
                }
                for name, (scans, false) in pre.items()
            },
            "match_radius_m": radius,
            "near_range_m": near_range,
            "loc_threshold_m": loc_threshold,
            "latency_sec": {
                "mean": float(latency.mean()),
                "median": float(np.median(latency)),
                "p95": float(np.percentile(latency, 95)),
                "max": float(latency.max()),
            }
            if len(latency)
            else None,
        }
    )
    return result


def score_run_dir(run_dir: Path, truth_path, radius: float = MATCH_RADIUS_M) -> dict:
    gt_events, det_events = load_events(run_dir / "perception_events.csv")
    return score_perception(
        gt_events,
        det_events,
        load_points(run_dir / "perception_points.csv"),
        benchmark_eval.load_tum(run_dir / "est.tum"),
        benchmark_eval.load_tum(truth_path),
        radius,
    )


def _fmt(value, digits=2, percent=False) -> str:
    if value is None:
        return "-"
    return f"{100 * value:.0f}%" if percent else f"{value:.{digits}f}"


def perception_table(results: dict[str, list[dict]]) -> str:
    """A Markdown table, one row per run and localization split, of RESULTS (case name
    to the runs' score_perception results)."""
    lines = [
        "| Case | Run | Localization | Scans | Objects P | Objects R | R <20 m | "
        "ID sw | Center err m | Points P | Points R | Latency med s |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    names = {
        "overall": "all",
        "loc_good": f"<{LOC_THRESHOLD_M:g} m",
        "loc_bad": f">={LOC_THRESHOLD_M:g} m",
        "loc_mid": f"  {LOC_THRESHOLD_M:g}-{LOST_M:g} m",
        "loc_far": f"  >={LOST_M:g} m",
        "loc_none": "no pose",
    }
    for case, runs in results.items():
        for number, run in enumerate(runs, 1):
            latency = (run.get("latency_sec") or {}).get("median")
            for name in GROUPS:
                g = run[name]
                if name in ("loc_none", "loc_mid", "loc_far") and not g["scans"]:
                    continue
                lines.append(
                    f"| {case} | {number} | {names[name]} | {g['scans']} | "
                    f"{_fmt(g['precision'], percent=True)} | "
                    f"{_fmt(g['recall'], percent=True)} | "
                    f"{_fmt(g['recall_near'], percent=True)} | {g['id_switches']} | "
                    f"{_fmt(g['mean_center_error_m'])} | "
                    f"{_fmt(g['point_precision'], percent=True)} | "
                    f"{_fmt(g['point_recall'], percent=True)} | "
                    f"{_fmt(latency, 3) if name == 'overall' else ''} |"
                )
    return "\n".join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--gt", type=Path, required=True, help="ground-truth TUM")
    parser.add_argument("--radius", type=float, default=MATCH_RADIUS_M)
    args = parser.parse_args(argv)
    result = score_run_dir(args.run_dir, args.gt, args.radius)
    (args.run_dir / "perception.json").write_text(json.dumps(result, indent=2) + "\n")
    print(perception_table({args.run_dir.name: [result]}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
