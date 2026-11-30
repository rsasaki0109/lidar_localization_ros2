#!/usr/bin/env python3
"""tools/benchmark/perception_eval.py: matching, ID switches, the split by
localization error, the false positives before the first object, and the CSV files
record_perception.py writes."""

from __future__ import annotations

import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "benchmark"))

import perception_eval as pe


def _obj(ident, x, y):
    return {
        "id": str(ident),
        "x": x,
        "y": y,
        "z": 0.9,
        "sx": 0.5,
        "sy": 0.5,
        "sz": 1.7,
        "yaw": 0.0,
        "score": 0.9,
    }


def _tum(stamps, offset=None):
    """Poses at the origin; OFFSET (stamp -> x) moves some of them."""
    rows = np.zeros((len(stamps), 8))
    rows[:, 0] = stamps
    rows[:, 7] = 1.0
    for i, t in enumerate(stamps):
        rows[i, 1] = (offset or {}).get(round(t, 3), 0.0)
    return rows


def _key(t):
    return pe.stamp_key(t)


def test_greedy_matching_is_one_to_one_and_closest_first():
    gt = np.array([[0.0, 0.0], [1.5, 0.0]])
    det = np.array([[0.6, 0.0], [5.0, 5.0]])
    pairs = pe.match_greedy(gt, det, 1.0)
    assert [(g, d) for g, d, _ in pairs] == [(0, 0)]
    assert abs(pairs[0][2] - 0.6) < 1e-9
    # One detection between two objects goes to the nearer one only.
    pairs = pe.match_greedy(
        np.array([[0.0, 0.0], [1.5, 0.0]]), np.array([[0.9, 0]]), 1.0
    )
    assert [(g, d) for g, d, _ in pairs] == [(1, 0)]
    assert pe.match_greedy(np.zeros((0, 2)), det, 1.0) == []


def test_scores_a_perfect_detector_and_counts_false_positives_before_objects():
    stamps = [100.0 + 0.1 * i for i in range(10)]
    gt, det = {}, {}
    for i, t in enumerate(stamps):
        k = _key(t)
        gt[k] = [] if i < 3 else [_obj(1, 5.0, 0.0), _obj(2, -5.0, 1.0)]
        dets = [_obj(7, 5.1, 0.0), _obj(8, -5.0, 1.2)] if i >= 3 else []
        if i == 1:
            dets = [_obj(9, 30.0, 30.0)]  # a real mover before any object
        det[k] = (t + 0.05, dets)
    truth = _tum(stamps)
    result = pe.score_perception(gt, det, {}, truth, truth)
    overall = result["overall"]
    assert overall["scans"] == 7
    assert overall["precision"] == 1.0 and overall["recall"] == 1.0
    assert overall["id_switches"] == 0
    assert abs(overall["mean_center_error_m"] - 0.15) < 1e-6
    assert result["pre_injection"]["overall"]["scans"] == 3
    assert result["pre_injection"]["overall"]["false_positives"] == 1
    assert result["pre_injection"]["loc_good"]["false_positives_per_scan"] == 1 / 3
    assert abs(result["latency_sec"]["median"] - 0.05) < 1e-6
    assert result["loc_good"]["scans"] == 7 and result["loc_bad"]["scans"] == 0


def test_id_switches_misses_and_the_split_by_localization_error():
    stamps = [10.0 + 0.1 * i for i in range(8)]
    gt, det = {}, {}
    for i, t in enumerate(stamps):
        k = _key(t)
        gt[k] = [_obj(1, 4.0, 0.0)]
        if i == 5:
            det[k] = (t, [])  # a miss
        elif i == 7:
            continue  # no message at all
        else:
            # The track id changes at scan 3; the detections drift with a bad pose
            # from scan 4 on.
            det[k] = (t, [_obj(1 if i < 3 else 2, 4.0 + (0.8 if i >= 4 else 0.0), 0.0)])
    # The pose is 0.5 m off from scan 4 on.
    offset = {round(t, 3): 0.5 for t in stamps[4:]}
    result = pe.score_perception(gt, det, {}, _tum(stamps, offset), _tum(stamps))
    assert result["overall"]["id_switches"] == 1
    assert result["overall"]["true_positives"] == 6
    assert result["scans_without_detector_message"] == 1
    good, bad = result["loc_good"], result["loc_bad"]
    assert (good["scans"], bad["scans"]) == (4, 4)
    assert good["recall"] == 1.0
    # 0.5 m off is bad but not lost.
    assert result["loc_mid"]["scans"] == 4 and result["loc_far"]["scans"] == 0
    assert bad["recall"] == 0.5 and bad["precision"] == 1.0
    assert abs(bad["mean_center_error_m"] - 0.8) < 1e-9
    # Scans without a pose are their own group.
    result = pe.score_perception(gt, det, {}, np.empty((0, 8)), _tum(stamps))
    assert result["loc_none"]["scans"] == 8
    assert result["loc_good"]["scans"] == result["loc_bad"]["scans"] == 0


def test_near_recall_and_point_scores():
    t = 50.0
    k = _key(t)
    gt = {k: [_obj(1, 5.0, 0.0), _obj(2, 30.0, 0.0)]}
    det = {k: (t, [_obj(4, 5.0, 0.0)])}
    points = {k: (100, 80, 60)}
    truth = _tum([t])
    result = pe.score_perception(gt, det, points, truth, truth)["overall"]
    assert result["recall"] == 0.5 and result["recall_near"] == 1.0
    assert result["point_precision"] == 0.75 and result["point_recall"] == 0.6


def test_recorder_files_round_trip_into_a_score():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "benchmark"))
    import record_perception as rec

    class Vec:
        def __init__(self, **kw):
            self.__dict__.update(kw)

    def array(stamp_sec, items):
        detections = []
        for ident, x, y in items:
            hypothesis = Vec(class_id="person", score=0.5)
            detections.append(
                Vec(
                    id=str(ident),
                    bbox=Vec(
                        center=Vec(
                            position=Vec(x=x, y=y, z=0.9),
                            orientation=Vec(z=0.0, w=1.0),
                        ),
                        size=Vec(x=0.5, y=0.5, z=1.7),
                    ),
                    results=[Vec(hypothesis=hypothesis)],
                )
            )
        sec = int(stamp_sec)
        stamp = Vec(sec=sec, nanosec=round((stamp_sec - sec) * 1e9))
        return Vec(header=Vec(stamp=stamp), detections=detections)

    import csv

    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "perception_events.csv"
        with path.open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(rec.EVENT_COLUMNS)
            writer.writerows(rec.array_rows("gt", array(7.5, [(3, 1.0, 2.0)]), 7.6))
            writer.writerows(rec.array_rows("det", array(7.5, [(9, 1.2, 2.0)]), 7.7))
        gt, det = pe.load_events(path)
        truth = _tum([7.5])
        result = pe.score_perception(gt, det, {}, truth, truth)["overall"]
    assert result["true_positives"] == 1
    assert abs(result["mean_center_error_m"] - 0.2) < 1e-3
    injected = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [7.0, 8.0, 9.0]])
    flagged = np.vstack([injected[:2], [[0.0, 0.0, 0.0]]])
    assert rec.count_matches(injected, flagged) == 2
    assert rec.count_matches(injected, np.zeros((0, 3))) == 0


def test_table_has_a_row_per_localization_split():
    stamps = [1.0, 1.1]
    gt = {_key(t): [_obj(1, 1.0, 1.0)] for t in stamps}
    det = {_key(t): (t + 0.02, [_obj(1, 1.0, 1.0)]) for t in stamps}
    truth = _tum(stamps)
    table = pe.perception_table(
        {"case": [pe.score_perception(gt, det, {}, truth, truth)]}
    )
    assert len(table.splitlines()) == 2 + 3  # none for the empty groups
    assert "| case | 1 | all | 2 | 100% | 100% |" in table
