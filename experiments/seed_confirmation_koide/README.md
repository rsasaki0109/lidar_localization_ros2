# Seed confirmation on Koide: wrong and right initial poses

Question: when an initial pose is several metres off, how often does NDT lock onto a
nearby place and publish it as tracked, and does `seed_confirmation_min_inlier_ratio`
stop that without refusing right initial poses?

Data: the [Hard Point Cloud Localization Dataset](https://zenodo.org/records/10122133)
(Koide et al., CC BY 4.0), `outdoor_hard_02b` (map `map_outdoor_hard.ply`) and
`outdoor_kidnap_b` (map `map_outdoor_kidnap.ply`), 10 Hz lidar. Scans extracted
with `../degeneracy_remapping_koide/extract.py ... --topic /livox/points`.

## Method

`seedtest.c` runs every trial through `lidarloc_localize` (the node's per-scan flow,
without ROS) in one process: NDT_OMP at 1.0 m, scans to 40 m, a 50 m map crop, the seed
correction guard and the window guard as quickstart sets them with odometry. A trial sets
an initial pose at a scan, offset from the ground truth, and runs the next 80 scans (8 s).
- 6 places per sequence (`trials_*.txt`): `P*` where the sensor is still at that scan,
  `M*` where it moves at about 1.6 m/s.
- Wrong seeds: 2, 3, 7 and 10 m off, 90 and 180 deg off, 3 m and 30 deg off.
- Right seeds: 0.5-1.0 m and 0-10 deg off.
- Seeds for each scan: the tracked pose moved by the ground-truth motion (an exact
  odometry, `MODE 0`), or the core's own prediction (no odometry, `MODE 1`).

A wrong seed counts as **published** when at least one accepted scan was more than 1 m
from the ground truth. A right seed is **good** when it is accepted and no accepted scan
is more than 1 m off.

Places where upstream with odometry did not track at least 3 of the 4 right seeds are left
out: `outdoor_hard_02b` M1500 (inlier ratio at most 0.22, outside the map) and
`outdoor_kidnap_b` P612 (every seed, right or wrong, ends 6-7 m off) and M1400 (inlier
ratio 0, outside the map). `table.py` prints the summary from the `res_*.csv` files.

## Results (63 wrong and 36 right seeds over 9 places)

| Seed source | Variant | Wrong seeds published > 1 m | Right seeds good | Right seeds never accepted |
| --- | --- | --- | --- | --- |
| odometry | upstream | 23 of 63 (up to 29.6 m) | 35 of 36 | 0 |
| odometry | `seed_confirmation_min_inlier_ratio: 0.9` | 1 of 63 (one scan, 3.1 m) | 35 of 36 | 1 (upstream published that one up to 2.3 m off) |
| prediction | upstream | 27 of 63 | 22 of 36 | 8 |
| prediction | 0.9 and `enable_rejected_seed_update` | 3 of 63 | 21 of 36 | 9 |

- With odometry, the right seeds were first accepted within 1 m on the same scan as
  upstream: 1-6 scans after the seed, except moving on `outdoor_hard_02b` (median 41,
  at most 71 scans, the same in both variants; not investigated).
- The one wrong seed that got through (3 m and 30 deg off while moving) had one scan
  with an inlier ratio of 0.917 at 3.1 m off; the next scans were rejected again. A
  confirmation that withheld the pose until several scans fit would also stop this one.
- Without odometry the localizer loses many right seeds on its own while moving; the
  rejected seed update cost one more right seed there (`M900`, 1.0 m and 10 deg off).

## Limits

- One run per trial. The ground-truth odometry is exact; a real odometry drifts.
- 0.9 holds on these sequences. Where the map misses much of the scene, right alignments
  read lower (`../inlier_ratio_gate`: 0.78-0.87 in stretches of `outdoor_hard_01a`), and a
  right seed there would be refused until the scene matches the map better.
