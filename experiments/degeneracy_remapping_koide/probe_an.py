"""Scores degeneracy detectors against probe.c's CSV.

    python probe_an.py [--on-map DIR] PROBE.csv [PROBE.csv ...]

A scan counts as weak along a direction when NDT, seeded 0.3 m off along it,
left more than 0.1 m of the offset. For each detector: how many scans it flags,
how many of those are weak (precision), and how many of the weak scans it flags
(recall). Detectors: remapping's trigger (weak_ratio < 0.05, horizontal share
0.7 or more), the score Hessian's xy-block eigenvalue ratio, and the 6x6
Hessian with rotation expressed as arc length at the scan's RMS range.

--on-map keeps only the scans on the map: at least half of the points, placed at the
ground-truth pose, within 0.5 m of a map point. DIR holds extract.py's map.bin,
scans.bin and gt.bin. Needs SciPy.
"""

from __future__ import annotations

import argparse
import struct
from pathlib import Path

import numpy as np


def length_normalised(hessians: np.ndarray, ranges: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Eigenvalue ratio and horizontal share of S H S, S = diag(1, 1, 1, 1/L, 1/L, 1/L)."""
    ratios, shares = [], []
    for h, length in zip(hessians, ranges):
        m = -h if h[0, 0] < 0 else h
        s = np.diag([1, 1, 1, 1 / length, 1 / length, 1 / length])
        m = s @ m @ s
        w, v = np.linalg.eigh((m + m.T) / 2)
        i = np.argmin(np.abs(w))
        ratios.append(abs(w[i]) / np.max(np.abs(w)))
        shares.append(np.hypot(v[0, i], v[1, i]) / np.linalg.norm(v[:, i]))
    return np.array(ratios), np.array(shares)


def report(name: str, flags: np.ndarray, weak: np.ndarray) -> None:
    n = int(flags.sum())
    if n == 0:
        print(f"  {name:44s} flags    0")
        return
    precision = weak[flags].mean() * 100
    recall = (flags & weak).sum() / max(1, weak.sum()) * 100
    print(
        f"  {name:44s} flags {n:4d} ({n / len(flags) * 100:3.0f} %)"
        f"  precision {precision:3.0f} %  recall {recall:3.0f} %"
    )


def on_map(directory: Path, stamps: np.ndarray) -> np.ndarray:
    from scipy.spatial import cKDTree

    truth = np.fromfile(directory / "gt.bin").reshape(-1, 17)
    tree = cKDTree(np.fromfile(directory / "map.bin", "<f4", offset=8).reshape(-1, 3))
    # probe.c writes stamps with 6 decimals.
    wanted = {f"{stamp:.6f}": i for i, stamp in enumerate(stamps)}
    keep = np.zeros(len(stamps), dtype=bool)
    found = 0
    with open(directory / "scans.bin", "rb") as scans:
        for row in truth:
            stamp, n = struct.unpack("<dI", scans.read(12))
            xyz = np.frombuffer(scans.read(12 * n), "<f4").reshape(-1, 3)
            i = wanted.get(f"{stamp:.6f}")
            if i is None:
                continue
            found += 1
            pose = row[1:].reshape(4, 4)
            points = xyz @ pose[:3, :3].T + pose[:3, 3]
            distance, _ = tree.query(points, distance_upper_bound=0.5)
            keep[i] = np.isfinite(distance).mean() >= 0.5
    if found != len(stamps):
        raise SystemExit(f"{directory}: {found} of the {len(stamps)} probed scans found")
    return keep


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--on-map", type=Path, metavar="DIR")
    parser.add_argument("probes", nargs="+")
    args = parser.parse_args()
    for path in args.probes:
        rows = np.loadtxt(path, delimiter=",", ndmin=2)
        if args.on_map:
            rows = rows[on_map(args.on_map, rows[:, 0])]
        fires = rows[:, 3].astype(bool)
        along, xy_ratio, xy_along, ranges = rows[:, 4], rows[:, 6], rows[:, 7], rows[:, 8]
        hessians = rows[:, 9:45].reshape(-1, 6, 6)
        weak = np.abs(along) > 0.1
        weak_xy = np.abs(xy_along) > 0.1
        print(
            f"{path}: {len(rows)} scans; weak along the trigger's direction {weak.mean() * 100:.0f} %,"
            f" along the xy block's {weak_xy.mean() * 100:.0f} %; RMS range p50 {np.median(ranges):.1f} m"
        )
        report("weak_ratio < 0.05 & share >= 0.7 (the trigger)", fires, weak)
        for t in (0.03, 0.05, 0.1, 0.2):
            report(f"xy block ratio < {t}", xy_ratio < t, weak_xy)
        ratios, shares = length_normalised(hessians, ranges)
        for t in (0.02, 0.05, 0.1):
            report(f"length-normalised < {t} & share >= 0.7", (ratios < t) & (shares >= 0.7), weak)


if __name__ == "__main__":
    main()
