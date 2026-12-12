# Online Koide replay profile

Use this opt-in profile for the public [Hard Point Cloud Localization Dataset](https://zenodo.org/records/10122133) (Koide et al., CC BY 4.0), sequence `outdoor_hard_02b`, with its binary little-endian float32 `map_outdoor_hard.ply`. It runs online RKO-LIO and localization together at 1x.

The localizer uses a 75 m local-map radius, ignores points beyond 60 m, builds the next target in the background once movement reaches 10 m (`local_map_async_rebuild`), rotates each point with the gyro integrated over its sweep (`continuous_time_deskew_mode: imu_pose_history`), and receives `/livox/points` with RELIABLE QoS and depth 10. IMU preintegration and twist prediction in the localizer are disabled; RKO supplies `odom -> livox_frame`, and the localizer estimates `map -> odom`. Pose output includes odometry bridge predictions through rejected map matches. Timer publication is disabled and Path history is capped at 2,000 poses.

The radius is a dataset-specific choice: it changes which map points are available for registration. The conservative Nav2 preset and the offline GIF profile keep their existing radii. With its IMU preintegration disabled, the localizer deskews with the gyro alone (`imu_pose_history`); RKO deskews separately for its odometry.

RKO's profile (`koide_outdoor_hard_02b_online_rko.yaml`, the same registration settings as
lidar_slam's `rko_lio_mid360_handheld_outdoor.yaml`) predicts each scan's attitude from
the integrated gyro samples (`samplewise_gyro_prediction: true`) and lets one
registration change roll and pitch by at most 1 degree (`max_tilt_correction_deg: 1.0`).
The sensor swings at up to 330 deg/s around 110-130 s; when a live run drops a scan or
two there, the mean-rate guess over the 0.6-0.8 s interval is about 20 degrees off, and
without these keys the odometry can keep a tilt of up to 16 degrees or a heading step
of 4-8 degrees for the rest of the run (rko_lio#48). They need the maintained RKO-LIO
fork at `05af44d` or later, as built by lidar_slam (#733 or later): an older fork build,
such as the `7e91814` of the release checks below (v1.14.0 and earlier, whose profile
had neither key), honours only the tilt limit, which then holds the mean-rate guess and
is worse than neither; the upstream rko_lio ignores both. Check with
`ros2 param get /rko_lio_online_node samplewise_gyro_prediction` while it runs
(`/rko_lio` under lidarslam's `rko_lio_odometry.launch.py`): a build without the key
does not declare it. Measurements: [benchmark.md](benchmark.md#rko-lio-attitude-from-the-gyro-samples-2026-12-11).

## One-command check

No robot or RViz is needed. Build and source this package and the `rko_lio` online
node from [lidar_slam_ros2](https://github.com/rsasaki0109/lidar_slam_ros2) in the
same ROS 2 environment. ROS 2 Humble is the environment used for the recorded
measurements below. The localizer package declares the Python/rosbag dependencies;
RKO is an optional dependency needed for this particular demo.

```bash
ros2 run lidar_localization_ros2 run_koide_public_bag.py --download
```

This downloads the official bag, map and GT archives (~1.3 GB), verifies their
published MD5 checksums, extracts them, and converts acceleration from g to SI.
Known acceleration covariances scale by g squared; unknown covariance stays unknown.
PointCloud2 bytes are preserved, and the prepared bag contains only points and IMU.
Verified input and conversion files are cached in `./koide-data` for subsequent runs.
Allow at least 6 GB of free disk space and about five minutes for the 1x replay after
data preparation. It uses the 75 m preset and actual online RKO odometry.

The command activates localization, waits for both RELIABLE point subscriptions,
starts playback, supplies the nearest GT pose once at +4 s, drains pending results,
stops its processes, and writes:

- `summary.json`: map-frame position RMSE, matched pose count, diagnostic coverage,
  and `passed`. Also the RMSE on and off the map (`rmse_on_map_m`, `rmse_off_map_m`),
  described below.
- `estimate.tum`: the observed pose trajectory, including odometry bridge poses.
- `receipt.json`: dataset, replay settings, executable hashes and exit codes.
- `localizer.yaml`, `localizer.log`, `rko.log`, `player.log`, `alignment.jsonl`:
  configuration and diagnostic logs for investigation.

A successful check exits 0 and prints `PASS`. It requires RMSE <= 0.35 m, diagnostic
observations at >= 97% of expected cloud stamps after initialization, and distinct
GT-matched pose timestamps at >= 95% of that cloud count. GT matching uses the same
0.15 s tolerance as the comparison below, without spatial alignment. These are demo
acceptance criteria for this sequence, not a complete release-regression suite.

From 163.3 to 259.0 s after the first expected cloud (`off_map_window_sec`) the
localizer cannot register. From 179 to 232 s the map has no point within 2.4-8.2 m of
the trajectory, and around that span too few points to register. No configuration tested
accepted a scan there, in 27 runs. The odometry carries the pose from the last
accepted scan, so that scan's tilt sets the error over a third of the poses: a 0.47 deg
difference in it made most of a 0.17 m RMSE gap between two configurations
([experiments/koide_backend_comparison](../experiments/koide_backend_comparison/README.md#why-the-carried-pose-drifts-further)).
`summary.json` therefore also reports `rmse_on_map_m`, the RMSE of the poses outside
that window, and `rmse_off_map_m`, inside it; the check prints the first next to the
RMSE. They are not gated. To compare configurations, compare `rmse_on_map_m` as well:
the online profile on `main` scored 0.176-0.183 m there in 11 runs, against 0.222-0.232 m
overall.

Useful options:

```bash
# Check prerequisites and the plan without downloads, files or nodes.
ros2 run lidar_localization_ros2 run_koide_public_bag.py --dry-run

# Reuse cached data and choose a new results directory.
ros2 run lidar_localization_ros2 run_koide_public_bag.py \
  --data-dir /absolute/path/to/koide-data --output /absolute/path/to/new-run

# Freeze only the localizer for 10 s, 30 s after the first scored cloud (repeatable).
ros2 run lidar_localization_ros2 run_koide_public_bag.py --stall 30:10
```

`--stall` writes each stop's score to `summary.json` under `stalls`. Its
`recovered_after_sec` is when the error stays under 0.5 m for the rest of the run, and
this sequence exceeds 0.5 m at 82-86 s and off the map without any stop, so read the
error after the stop from `estimate.tum` instead
([results](global_localization.md#on-koide-with-odometry-after-a-10-s-stop)).

The default ROS domain is 83; an occupied domain is refused to avoid mixing other
publishers into the evaluation. Use `--ros-domain-id 84` if it is in use. An unsourced
RKO workspace produces a dependency hint; an independently installed executable can
be selected with `--rko-executable /absolute/path/to/online_node`. A nonempty output
directory is refused. Ctrl+C stops the replay processes and keeps logs; use a new
output directory when retrying. Corrupt cache files are reported instead of reused.
The measurements below are the separately controlled four-run comparison; results
from this command describe the machine and binaries on which it is run.

## Manual reproduction

Build and source both this workspace and [lidar_slam_ros2](https://github.com/rsasaki0109/lidar_slam_ros2), including the `rko_lio` online executable. Download the sequence, map, and `gt.zip` from the dataset record. Convert its IMU acceleration from g to SI using `lidar_slam_ros2/tools/readme_media/scale_imu_bag.py`, as described in [README media](readme-media.md). Use the scaled standard PointCloud2/IMU bag without adding an odometry TF trajectory.

`run_koide_public_bag.py` and `tools/benchmark/run_benchmark.py` check the IMU topic of
the bag they play: if the mean |linear_acceleration| of its first 100 messages is under 3
(the raw Koide bag reads about 0.99, the scaled one 9.7), they stop with a message that
the IMU looks like it is in g (`--skip-imu-units-check` plays it anyway; a benchmark
case whose odometry reads g sets `imu_units_check: false`, as the JEPLO suites do).

From the localizer checkout, replace the map placeholder:

```bash
sed "s|MAP_OUTDOOR_HARD_PLY|$PWD/map_outdoor_hard.ply|" \
  tools/readme_media/koide_outdoor_hard_02b_online.yaml > koide_online.yaml
```

In separate terminals with the same ROS domain, start RKO, localization, and then playback:

```bash
ros2 run rko_lio online_node --ros-args \
  --params-file "$PWD/tools/readme_media/koide_outdoor_hard_02b_online_rko.yaml"

ros2 launch lidar_localization_ros2 lidar_localization.launch.py \
  localization_param_dir:="$PWD/koide_online.yaml" \
  base_frame_id:=livox_frame lidar_frame_id:=livox_frame publish_lidar_tf:=false \
  cloud_topic:=/livox/points imu_topic:=/livox/imu

ros2 bag play outdoor_hard_02b_scaled --clock --rate 1 \
  --qos-profile-overrides-path tools/readme_media/koide_reliable_points_qos.yaml \
  --topics /livox/points /livox/imu
```

Publish one ground-truth initial pose at 4 s of playback using the command printed by:

```bash
python3 tools/readme_media/initial_pose_from_tum.py \
  traj_lidar_outdoor_hard_02.txt outdoor_hard_02b_scaled --offset 4
```

Ground truth supplies only that initial pose and evaluation; it is not an odometry input. Record `/pcl_pose` and `/alignment_status` before playing the bag. For the 150 m comparison, change only `local_map_radius` in the generated localizer YAML.

## v1.15.0 release verification (2026-12-12)

Two full `outdoor_hard_02b` replays at 1x passed on `release/v1.15.0`: `main` at
`05b38d2` plus the version bump, which is not compiled in. The release commit adds only
docs to the tree that was built and replayed.

- **Build:** both this package and `ndt_omp_ros2` were built as in `AGENTS.md`, without
  a build type, in a release workspace built from scratch. `lidar_localization_node` is
  a new executable, as the localizer changed since v1.14.0 (the opt-in robust release
  agreement and the opt-in odometry seed gap, both off here). `ndt_omp_ros2` was at
  `17ce1e1` on `humble`, as for v1.14.0.
- **Setup:** ROS 2 Jazzy in one 4-vCPU cloud container on a 2.10 GHz Xeon, the CPU
  model of v1.14.0's check. RKO-LIO is a new build: the maintained fork at `c92e6f5`
  (`05af44d`, rko_lio#48, plus a CI change; Release), where v1.6.0 to v1.14.0 used
  `7e91814`.
- **The RKO-LIO profile changed, the localizer's did not.** `localizer.yaml` and the QoS
  file are identical to v1.14.0's; `rko.yaml` adds `samplewise_gyro_prediction: true`
  and `max_tilt_correction_deg: 1.0` (#380), which `ros2 param get` showed the node
  declared and set during run 1.

| Metric | Run 1 | Run 2 | Demo acceptance |
| --- | --- | --- | --- |
| Position RMSE | 0.243 m | 0.240 m | <= 0.35 m |
| on / off the map (163.3-259.0 s) | 0.170 / 0.354 m | 0.169 / 0.349 m | — |
| Diagnostic cloud stamps | 2,209 / 2,209 (100.0%) | 2,209 / 2,209 (100.0%) | >= 97% |
| Distinct GT-matched pose stamps / expected clouds | 2,201 / 2,209 (99.6%) | 2,201 / 2,209 (99.6%) | >= 95% |
| Position error p95 | 0.536 m | 0.530 m | — |
| Maximum output timestamp gap | 0.90 s | 0.90 s | — |
| Alignment median / p95 | 19 / 47 ms | 17 / 41 ms | — |
| Localizer CPU, mean / p95 cores | 0.57 / 0.97 | 0.52 / 0.87 | — |
| Localizer anonymous memory, steady / peak | 208 / 243 MB | 216 / 254 MB | — |
| Command / RKO / localizer / player exit codes | all 0 | all 0 | successful exit |

RKO dropped 20 frames per run for too few ICP keypoints, as before. Against the v1.14.0
check:

- **Accuracy:** 0.240-0.243 m overall and 0.169-0.170 m on the map, against 0.242 m and
  0.170 m in both runs of v1.14.0.
- **Alignment and CPU:** 17-19 ms at the median and 41-47 ms at p95 with 0.52-0.57
  cores, against 18 and 45-47 ms with 0.54-0.56 cores, on the same CPU model.
- **Same-host comparison:** RKO-LIO's build and profile changed, so v1.14.0 (`5373ff8`)
  was built on this host (same flags, on the same `ndt_omp_ros2` source), given this
  release's RKO-LIO profile, so that only the localizer executable differed, and
  replayed twice, interleaved with two more replays of the release build, all on the
  host of the two release runs:

  | Build, same host | RMSE (on the map) | Alignment median / p95 | CPU, mean cores |
  | --- | --- | --- | --- |
  | Pair 1: v1.14.0 / v1.15.0 | 0.247 / 0.247 m (0.170 / 0.170 m) | 18 / 47 vs 18 / 46 ms | 0.57 vs 0.57 |
  | Pair 2: v1.14.0 / v1.15.0 | 0.241 / 0.251 m (0.170 / 0.171 m) | 19 / 49 vs 20 / 50 ms | 0.60 vs 0.61 |

  With the gyro keys the overall RMSE varies from run to run, 0.240-0.251 m over the six
  runs of both builds, against 0.242 m in both runs of v1.14.0's check without them; the
  difference is off the map (0.349-0.370 m), not on it (0.169-0.171 m), and the same for
  both builds. The release takes the same time as v1.14.0.

Machine-readable summaries and receipts of [run 1](validation/v1.15.0-koide-20261212/run1/summary.json)
and [run 2](validation/v1.15.0-koide-20261212/run2/summary.json), and the
[provenance](validation/v1.15.0-koide-20261212/provenance.json) record the result,
configuration, executable hashes and the same-host comparison.
[Download the logs, trajectories, resource samples and receipts of both runs](validation/v1.15.0-koide-20261212/evidence.tar.gz).
Archive SHA-256: `82b0c7dc6c9a3b286b6d15e2e03150cecc4b63e740fc60e4385396ae5434fcf7`. It contains no bag or map files.

## v1.14.0 release verification (2026-12-01)

Two full `outdoor_hard_02b` replays at 1x passed on `release/v1.14.0`: `main` at
`563ccff` plus the version bump, which is not compiled in. The release commit adds only
docs to the tree that was built and replayed.

- **Build:** both this package and `ndt_omp_ros2` were built as in `AGENTS.md`, without
  a build type, in a release workspace built from scratch. `lidar_localization_node` is
  a new executable, as the localizer changed since v1.13.0 (the opt-in degeneracy
  remapping, the odometry jump release, the tilt guard and the opt-in detected-object
  exclusion, all off here). `ndt_omp_ros2` was at `17ce1e1` on `humble`, as for v1.13.0.
- **Setup:** ROS 2 Jazzy in one 4-vCPU cloud container on a 2.10 GHz Xeon, the CPU
  model of v1.13.0's check, and the same RKO-LIO 0.3.2 binary (`7e91814`, Release) as
  for v1.6.0 to v1.13.0.
- **The profile and harness are unchanged.** `localizer.yaml`, RKO's and the QoS file's
  hashes are identical to v1.13.0's, and the receipts differ only in the localizer hash.

| Metric | Run 1 | Run 2 | Demo acceptance |
| --- | --- | --- | --- |
| Position RMSE | 0.242 m | 0.242 m | <= 0.35 m |
| on / off the map (163.3-259.0 s) | 0.170 / 0.352 m | 0.170 / 0.353 m | — |
| Diagnostic cloud stamps | 2,209 / 2,209 (100.0%) | 2,209 / 2,209 (100.0%) | >= 97% |
| Distinct GT-matched pose stamps / expected clouds | 2,201 / 2,209 (99.6%) | 2,201 / 2,209 (99.6%) | >= 95% |
| Position error p95 | 0.533 m | 0.533 m | — |
| Maximum output timestamp gap | 0.90 s | 0.90 s | — |
| Alignment median / p95 | 18 / 47 ms | 18 / 45 ms | — |
| Localizer CPU, mean / p95 cores | 0.56 / 0.93 | 0.54 / 0.86 | — |
| Localizer anonymous memory, steady / peak | 208 / 251 MB | 208 / 244 MB | — |
| Command / RKO / localizer / player exit codes | all 0 | all 0 | successful exit |

RKO dropped 20 frames per run for too few ICP keypoints, as before. Against the v1.13.0
check:

- **Accuracy:** 0.242 m overall and 0.170 m on the map in both, the same as v1.13.0.
- **Alignment and CPU:** 18 ms at the median and 45-47 ms at p95 with 0.54-0.56 cores,
  against 16-17 and 41 ms with 0.51-0.52 cores, on the same CPU model. To separate the
  host from the code, v1.13.0 (`d626aa7`) was built on this host (same flags, on the
  same `ndt_omp_ros2` source) and replayed twice, interleaved with two more replays of
  the release build. The container restarted between the two pairs, so each pair ran on
  its own host:

  | Build, same host | RMSE (on the map) | Alignment median / p95 | CPU, mean cores |
  | --- | --- | --- | --- |
  | Pair 1: v1.13.0 / v1.14.0 | 0.242 / 0.242 m (0.170 / 0.171 m) | 17 / 42 vs 16 / 42 ms | 0.53 vs 0.51 |
  | Pair 2: v1.13.0 / v1.14.0 | 0.242 / 0.242 m (0.170 / 0.170 m) | 15 / 38 vs 14 / 35 ms | 0.46 vs 0.44 |

  So the slower times of the two release runs come from the host, not from the release.

Machine-readable summaries and receipts of [run 1](validation/v1.14.0-koide-20261201/run1/summary.json)
and [run 2](validation/v1.14.0-koide-20261201/run2/summary.json), and the
[provenance](validation/v1.14.0-koide-20261201/provenance.json) record the result,
configuration, executable hashes and the same-host comparison.
[Download the logs, trajectories, resource samples and receipts of both runs](validation/v1.14.0-koide-20261201/evidence.tar.gz).
Archive SHA-256: `5e1c0d5ba155c33c67f1faa7d43e05f8ddc74a5ecbb5cf7e6b075e0b20d19f33`. It contains no bag or map files.

## v1.13.0 release verification (2026-11-28)

Two full `outdoor_hard_02b` replays at 1x passed on `release/v1.13.0`: `main` at
`d771c6f` plus the version bump, which is not compiled in. The release commit adds only
docs to the tree that was built and replayed.

- **Build:** both this package and `ndt_omp_ros2` were built as in `AGENTS.md`, without
  a build type, in the release workspace, rebuilt from scratch.
  `lidar_localization_node` is a new executable, as the localizer changed since v1.12.0
  (the registration, the per-scan tracking and local re-acquisition moved into
  `lidar_localization_core`; the opt-in map-distance prefilter and agreement release,
  both off here). `ndt_omp_ros2` was at `17ce1e1` on `humble`, as for v1.12.0;
  `humble` has since gained `5a207b1`, a PCL 1.15 include fix not used here.
- **Setup:** ROS 2 Jazzy in one 4-vCPU cloud container on a 2.10 GHz Xeon, the CPU
  model of v1.12.0's check, and the same RKO-LIO 0.3.2 binary (`7e91814`, Release) as
  for v1.6.0 to v1.12.0.
- **The profile and harness are unchanged.** `localizer.yaml`, RKO's and the QoS file's
  hashes are identical to v1.12.0's, and the receipts differ only in the localizer hash.

| Metric | Run 1 | Run 2 | Demo acceptance |
| --- | --- | --- | --- |
| Position RMSE | 0.242 m | 0.242 m | <= 0.35 m |
| on / off the map (163.3-259.0 s) | 0.170 / 0.353 m | 0.170 / 0.353 m | — |
| Diagnostic cloud stamps | 2,209 / 2,209 (100.0%) | 2,209 / 2,209 (100.0%) | >= 97% |
| Distinct GT-matched pose stamps / expected clouds | 2,201 / 2,209 (99.6%) | 2,201 / 2,209 (99.6%) | >= 95% |
| Position error p95 | 0.533 m | 0.533 m | — |
| Maximum output timestamp gap | 0.90 s | 0.90 s | — |
| Alignment median / p95 | 17 / 41 ms | 16 / 41 ms | — |
| Localizer CPU, mean / p95 cores | 0.52 / 0.88 | 0.51 / 0.85 | — |
| Localizer anonymous memory, steady / peak | 215 / 255 MB | 214 / 249 MB | — |
| Command / RKO / localizer / player exit codes | all 0 | all 0 | successful exit |

RKO dropped 20 frames per run for too few ICP keypoints, as before. Against the v1.12.0
check:

- **Accuracy:** 0.242 m overall and 0.170 m on the map in both, the same as v1.12.0.
- **Alignment and CPU:** 16-17 ms at the median and 41 ms at p95 with 0.51-0.52 cores,
  against 18 and 44-46 ms with 0.56-0.57 cores, on the same CPU model. To separate the
  host from the code, v1.12.0 (`6f6cf9a`) was rebuilt on this host (same flags, tests
  off, on the same `ndt_omp_ros2` install) and replayed twice, interleaved with two more
  replays of the release build:

  | Build, same host | RMSE (on the map) | Alignment median / p95 | CPU, mean cores |
  | --- | --- | --- | --- |
  | v1.12.0, 2 runs | 0.243-0.244 m (0.170 m) | 16 / 40-42 ms | 0.51 |
  | v1.13.0, 2 runs | 0.241-0.242 m (0.170 m) | 16 / 40-41 ms | 0.50-0.51 |

  So the faster times come from this host, not from the release: moving the
  registration and tracking into `lidar_localization_core` neither cost nor saved time.

Machine-readable summaries and receipts of [run 1](validation/v1.13.0-koide-20261128/run1/summary.json)
and [run 2](validation/v1.13.0-koide-20261128/run2/summary.json), and the
[provenance](validation/v1.13.0-koide-20261128/provenance.json) record the result,
configuration, executable hashes and the same-host comparison.
[Download the logs, trajectories, resource samples and receipts of both runs](validation/v1.13.0-koide-20261128/evidence.tar.gz).
Archive SHA-256: `386ff11624444f32c2b761605c015c27fe75975cf3afe68eeaeeac8a1975da9d`. It contains no bag or map files.

## v1.12.0 release verification (2026-11-23)

Two full `outdoor_hard_02b` replays at 1x passed on `release/v1.12.0`: `main` at
`f500a59` plus the version bump, which is not compiled in. The release commit adds only
docs to the tree that was built and replayed.

- **Build:** both this package and `ndt_omp_ros2` were built as in `AGENTS.md`, without
  a build type, in the release workspace, rebuilt from scratch.
  `lidar_localization_node` is a new executable, as the localizer changed since v1.11.0
  (the opt-in seed correction window guard and release agreement, both off here).
  `ndt_omp_ros2` was at `17ce1e1` on `humble`, as for v1.11.0 and still its head.
- **Setup:** ROS 2 Jazzy in one 4-vCPU cloud container, and the same RKO-LIO 0.3.2
  binary (`7e91814`, Release) as for v1.6.0 to v1.11.0. **The host CPU differs:** a
  2.10 GHz Xeon, the model v1.10.0 ran on, where v1.11.0 ran on a 2.30 GHz one, so the
  alignment times and CPU are not like-for-like with v1.11.0.
- **The profile and harness are unchanged.** `localizer.yaml`, RKO's and the QoS file's
  hashes are identical to v1.11.0's, and the receipts differ only in the localizer hash.

| Metric | Run 1 | Run 2 | Demo acceptance |
| --- | --- | --- | --- |
| Position RMSE | 0.242 m | 0.242 m | <= 0.35 m |
| on / off the map (163.3-259.0 s) | 0.170 / 0.353 m | 0.170 / 0.353 m | — |
| Diagnostic cloud stamps | 2,209 / 2,209 (100.0%) | 2,209 / 2,209 (100.0%) | >= 97% |
| Distinct GT-matched pose stamps / expected clouds | 2,201 / 2,209 (99.6%) | 2,201 / 2,209 (99.6%) | >= 95% |
| Position error p95 | 0.533 m | 0.533 m | — |
| Maximum output timestamp gap | 0.90 s | 0.90 s | — |
| Alignment median / p95 | 18 / 46 ms | 18 / 44 ms | — |
| Localizer CPU, mean / p95 cores | 0.57 / 0.92 | 0.56 / 0.93 | — |
| Localizer anonymous memory, steady / peak | 210 / 234 MB | 207 / 263 MB | — |
| Command / RKO / localizer / player exit codes | all 0 | all 0 | successful exit |

RKO dropped 20 frames per run for too few ICP keypoints, as before. Against the v1.11.0
check:

- **Accuracy:** 0.242 m overall and 0.170 m on the map in both, against 0.238-0.244 m
  and 0.171 m.
- **Alignment and CPU:** 18 ms at the median and 44-46 ms at p95 with 0.56-0.57 cores,
  against 14-15 and 36-37 ms with 0.46-0.47 cores on the 2.30 GHz host. To separate the
  host from the code, v1.11.0 (`6e21b7e`) was rebuilt on this host (same flags, tests
  off) and replayed twice, interleaved with two more replays of the release build:

  | Build, same host | RMSE (on the map) | Alignment median / p95 | CPU, mean cores |
  | --- | --- | --- | --- |
  | v1.11.0, 2 runs | 0.242 m (0.170 m) | 18 / 44-47 ms | 0.56-0.57 |
  | v1.12.0, 2 runs | 0.242 m (0.170 m) | 18 / 46-47 ms | 0.56-0.57 |

  So the slower times come from this host, not from the release; v1.10.0 measured 16 and
  39-41 ms on another host of the same model name.

Machine-readable summaries and receipts of [run 1](validation/v1.12.0-koide-20261123/run1/summary.json)
and [run 2](validation/v1.12.0-koide-20261123/run2/summary.json), and the
[provenance](validation/v1.12.0-koide-20261123/provenance.json) record the result,
configuration, executable hashes and the same-host comparison.
[Download the logs, trajectories, resource samples and receipts of both runs](validation/v1.12.0-koide-20261123/evidence.tar.gz).
Archive SHA-256: `1e963ac7af8cdbcd2b98b55b0013fe840f37ebae91f9964e8c8dda1b4c3f6f92`. It contains no bag or map files.

## v1.11.0 release verification (2026-11-18)

Two full `outdoor_hard_02b` replays at 1x passed on `release/v1.11.0`: `main` at
`190099e` plus the version bump, which is not compiled in. The release commit adds only
docs to the tree that was built and replayed.

- **Build:** both this package and `ndt_omp_ros2` were built as in `AGENTS.md`, without
  a build type, in the release workspace, rebuilt from scratch.
  `lidar_localization_node` is a new executable, as the localizer changed since v1.10.0
  (the compact fitness kd-tree, the block IMU smoother solve, no IMU retry seed when
  odometry seeds). `ndt_omp_ros2` was at `17ce1e1` on `humble`: the 0.2.0 release plus
  its PCL 1.10 (Foxy) build support.
- **Setup:** ROS 2 Jazzy in one 4-vCPU cloud container, and the same RKO-LIO 0.3.2
  binary (`7e91814`, Release) as for v1.6.0 to v1.10.0. **The host CPU differs:** a
  2.30 GHz Xeon, the model v1.9.0 ran on, where v1.10.0 ran on a 2.10 GHz one, so the
  alignment times are not like-for-like with v1.10.0.
- **The profile is unchanged.** `localizer.yaml`, RKO's and the QoS file's hashes are
  identical to v1.10.0's.
- **The harness samples more:** `run_koide_public_bag.py` now records the localizer's
  and RKO's CPU and memory and subscribes its control node to the clouds for the pose
  latency.

| Metric | Run 1 | Run 2 | Demo acceptance |
| --- | --- | --- | --- |
| Position RMSE | 0.244 m | 0.238 m | <= 0.35 m |
| on / off the map (163.3-259.0 s) | 0.171 / 0.356 m | 0.171 / 0.343 m | — |
| Diagnostic cloud stamps | 2,209 / 2,209 (100.0%) | 2,209 / 2,209 (100.0%) | >= 97% |
| Distinct GT-matched pose stamps / expected clouds | 2,201 / 2,209 (99.6%) | 2,201 / 2,209 (99.6%) | >= 95% |
| Position error p95 | 0.542 m | 0.525 m | — |
| Maximum output timestamp gap | 0.90 s | 0.90 s | — |
| Alignment median / p95 | 14 / 36 ms | 15 / 37 ms | — |
| Localizer CPU, mean / p95 cores | 0.46 / 0.80 | 0.47 / 0.81 | — |
| Localizer anonymous memory, steady / peak | 209 / 253 MB | 211 / 239 MB | — |
| Command / RKO / localizer / player exit codes | all 0 | all 0 | successful exit |

RKO dropped 20 frames per run for too few ICP keypoints, as before. Against the v1.10.0
check:

- **Accuracy:** 0.238-0.244 m overall and 0.171 m on the map, against 0.242 m and
  0.170-0.171 m.
- **Alignment:** 14-15 ms at the median and 36-37 ms at p95, against 16 and 39-41 ms on
  a host CPU with a lower clock (2.10 against 2.30 GHz), so the drop is not evidence of
  a faster alignment. On v1.9.0's 2.30 GHz host model the same check measured 13 and
  33-34 ms; this check cannot separate the 1-3 ms between them from host-to-host
  variation, the new executable or the harness's extra sampling.

Machine-readable summaries and receipts of [run 1](validation/v1.11.0-koide-20261118/run1/summary.json)
and [run 2](validation/v1.11.0-koide-20261118/run2/summary.json), and the
[provenance](validation/v1.11.0-koide-20261118/provenance.json) record the result,
configuration and executable hashes.
[Download the logs, trajectories, resource samples and receipts of both runs](validation/v1.11.0-koide-20261118/evidence.tar.gz).
Archive SHA-256: `0e9b71d0755292f907ab1c738cf894cd4fd9cabf51bafb3fc1ce011c55b357cd`. It contains no bag or map files.

## v1.10.0 release verification (2026-11-13)

Two full `outdoor_hard_02b` replays at 1x passed on `release/v1.10.0` at `8d7183e`:
`main` at `f4f5213` plus the version bump, which is not compiled in.

- **Build:** both this package and `ndt_omp_ros2` were built as in `AGENTS.md`, without
  a build type, in the existing release workspace, so the build was incremental.
  `ndt_omp_ros2` was at its 0.2.0 release (`9f5567e`), as for v1.9.0.
  `lidar_localization_node` was not relinked: its SHA-256 is v1.9.0's, as the changes
  since touch only scripts, launch files and the global localization scoring module.
- **Setup:** ROS 2 Jazzy in one 4-vCPU cloud container, and the same RKO-LIO 0.3.2
  binary (`7e91814`, Release) as for v1.6.0 to v1.9.0. **The host CPU differs:** a
  2.10 GHz Xeon, where v1.9.0 ran on a 2.30 GHz one, so the alignment times below are
  not like-for-like.
- **The profile is unchanged.** `localizer.yaml`, RKO's and the QoS file's hashes are
  identical to v1.9.0's.

| Metric | Run 1 | Run 2 | Demo acceptance |
| --- | --- | --- | --- |
| Position RMSE | 0.242 m | 0.242 m | <= 0.35 m |
| on / off the map (163.3-259.0 s) | 0.170 / 0.353 m | 0.171 / 0.353 m | — |
| Diagnostic cloud stamps | 2,209 / 2,209 (100.0%) | 2,209 / 2,209 (100.0%) | >= 97% |
| Distinct GT-matched pose stamps / expected clouds | 2,201 / 2,209 (99.6%) | 2,201 / 2,209 (99.6%) | >= 95% |
| Position error p95 | 0.533 m | 0.533 m | — |
| Maximum output timestamp gap | 0.90 s | 0.90 s | — |
| Alignment median / p95 | 16 / 41 ms | 16 / 39 ms | — |
| Command / RKO / localizer / player exit codes | all 0 | all 0 | successful exit |

RKO dropped 20 frames per run for too few ICP keypoints, as before. Against the v1.9.0
check:

- **Accuracy:** 0.242 m overall in both and 0.170-0.171 m on the map, against
  0.240-0.242 m and 0.170 m.
- **Alignment:** 16 ms at the median and 39-41 ms at p95, against 13 and 33-34 ms, on a
  host CPU with a lower clock (2.10 against 2.30 GHz). The executable and the inputs are
  the same, so the difference comes from the host; it is not a change in the code, and
  this check cannot separate it from the clock.

Machine-readable summaries and receipts of [run 1](validation/v1.10.0-koide-20261113/run1/summary.json)
and [run 2](validation/v1.10.0-koide-20261113/run2/summary.json), and the
[provenance](validation/v1.10.0-koide-20261113/provenance.json) record the result,
configuration and executable hashes.
[Download the logs, trajectories and receipts of both runs](validation/v1.10.0-koide-20261113/evidence.tar.gz).
Archive SHA-256: `e8e1d63b46cf1006c40edc1facc9f3cd7e74993f7749c5dfbee83a6a9979a9f9`. It contains no bag or map files.

## v1.9.0 release verification (2026-11-10)

Two full `outdoor_hard_02b` replays at 1x passed on `release/v1.9.0` at `8dc235f`:
`main` at `028a0e2` plus the version bump, which is not compiled in.

- **Build:** both this package and `ndt_omp_ros2` were built as in `AGENTS.md`, without
  a build type. `ndt_omp_ros2` was at its 0.2.0 release (`9f5567e`), as for v1.8.0.
- **Setup:** ROS 2 Jazzy in one 4-vCPU cloud container with a 2.30 GHz CPU, as for
  v1.8.0, and the same RKO-LIO 0.3.2 binary (`7e91814`, Release) as for v1.6.0 to
  v1.8.0.
- **The profile is unchanged.** `localizer.yaml` differs from v1.8.0's only by the line
  `enable_soft_odom_correction_gate: false`, an option 1.9.0 removed. RKO's and the
  QoS file's hashes are identical.

| Metric | Run 1 | Run 2 | Demo acceptance |
| --- | --- | --- | --- |
| Position RMSE | 0.242 m | 0.240 m | <= 0.35 m |
| on / off the map (163.3-259.0 s) | 0.170 / 0.351 m | 0.170 / 0.347 m | — |
| Diagnostic cloud stamps | 2,209 / 2,209 (100.0%) | 2,209 / 2,209 (100.0%) | >= 97% |
| Distinct GT-matched pose stamps / expected clouds | 2,201 / 2,209 (99.6%) | 2,201 / 2,209 (99.6%) | >= 95% |
| Position error p95 | 0.539 m | 0.531 m | — |
| Maximum output timestamp gap | 0.90 s | 0.90 s | — |
| Alignment median / p95 | 13 / 33 ms | 13 / 34 ms | — |
| Command / RKO / localizer / player exit codes | all 0 | all 0 | successful exit |

RKO dropped 20 frames per run for too few ICP keypoints, as before. Against the v1.8.0
check, on the same CPU model:

- **Accuracy:** 0.240-0.242 m overall and 0.170 m on the map, against 0.242-0.245 m
  and 0.171 m.
- **Alignment:** 13 ms at the median and 33-34 ms at p95, against 12-13 and 32-33 ms.

Machine-readable summaries and receipts of [run 1](validation/v1.9.0-koide-20261110/run1/summary.json)
and [run 2](validation/v1.9.0-koide-20261110/run2/summary.json), and the
[provenance](validation/v1.9.0-koide-20261110/provenance.json) record the result,
configuration and executable hashes.
[Download the logs, trajectories and receipts of both runs](validation/v1.9.0-koide-20261110/evidence.tar.gz).
Archive SHA-256: `93c419c21875ec069396e9879fce44385ec2ad3e55dbb7bc7e42a266e49bc499`. It contains no bag or map files.

## v1.8.0 release verification (2026-11-07)

Two full `outdoor_hard_02b` replays at 1x passed on `release/v1.8.0` at `d853fbd`:
`main` at `64a14db` plus the version bump, which is not compiled in.

- **Build:** both this package and `ndt_omp_ros2` were built as in `AGENTS.md`, without
  a build type. `ndt_omp_ros2` was at its 0.2.0 release (`9f5567e`).
- **Setup:** ROS 2 Jazzy in one 4-vCPU cloud container, with the same RKO-LIO 0.3.2
  binary (`7e91814`, Release) as for v1.6.0 and v1.7.0.
- **The profile changed:** `koide_outdoor_hard_02b_online.yaml` now sets
  `min_inlier_ratio: 0.8` (#299). Its configuration hash differs from v1.7.0's; RKO's
  and the QoS file's are identical.
- **The host CPU changed again:** 2.30 GHz, against 2.10 GHz for v1.7.0.

| Metric | Run 1 | Run 2 | Demo acceptance |
| --- | --- | --- | --- |
| Position RMSE | 0.242 m | 0.245 m | <= 0.35 m |
| on / off the map (163.3-259.0 s) | 0.171 / 0.353 m | 0.171 / 0.357 m | — |
| Diagnostic cloud stamps | 2,209 / 2,209 (100.0%) | 2,209 / 2,209 (100.0%) | >= 97% |
| Distinct GT-matched pose stamps / expected clouds | 2,201 / 2,209 (99.6%) | 2,201 / 2,209 (99.6%) | >= 95% |
| Position error p95 | 0.533 m | 0.537 m | — |
| Maximum output timestamp gap | 0.90 s | 0.90 s | — |
| Alignment median / p95 | 12 / 32 ms | 13 / 33 ms | — |
| Command / RKO / localizer / player exit codes | all 0 | all 0 | successful exit |

RKO dropped 20 frames per run for too few ICP keypoints, as before. Against the v1.7.0
check:

- **On the map:** 0.171 m against 0.181 m, with the inlier gate (#299).
- **Overall:** 0.242-0.245 m against 0.233 m, because off the map the drift is
  0.353-0.357 m against 0.319-0.320 m. The sweep for #299 measured 0.236-0.242 m
  overall and 0.338-0.353 m off the map at 0.8.
- **Alignment:** 12-13 ms at the median and 32-33 ms at p95, against 17 and 45-46 ms,
  on a faster CPU; not a like-for-like comparison.

Machine-readable summaries and receipts of [run 1](validation/v1.8.0-koide-20261107/run1/summary.json)
and [run 2](validation/v1.8.0-koide-20261107/run2/summary.json), and the
[provenance](validation/v1.8.0-koide-20261107/provenance.json) record the result,
configuration and executable hashes.
[Download the logs, trajectories and receipts of both runs](validation/v1.8.0-koide-20261107/evidence.tar.gz).
Archive SHA-256: `cf620a7d02d6481ff41a00ebd9bf2751deaccde901b7db137b2894efaeed8796`. It contains no bag or map files.

## v1.7.0 release verification (2026-11-03)

Two full `outdoor_hard_02b` replays at 1x passed on `main` at `6b1e693`. The release
branch adds only the version bump, which is not compiled in, and these docs.

- **Build:** both this package and `ndt_omp_ros2` were built as in `AGENTS.md`, without
  a build type. `ndt_omp_ros2` was at `24c5df3`, with the NDT and GICP speedups that
  0.2.0 releases.
- **Setup:** the same as for v1.6.0. ROS 2 Jazzy in one 4-vCPU cloud container, the same
  RKO-LIO 0.3.2 binary (`7e91814`, Release), and the same profile
  (`koide_outdoor_hard_02b_online.yaml`), with identical configuration hashes.
- **The host CPU changed:** 2.10 GHz, against 2.80 GHz for v1.6.0, so the alignment
  times below are not a like-for-like comparison.

| Metric | Run 1 | Run 2 | Demo acceptance |
| --- | --- | --- | --- |
| Position RMSE | 0.233 m | 0.233 m | <= 0.35 m |
| on / off the map (163.3-259.0 s) | 0.181 / 0.320 m | 0.181 / 0.319 m | — |
| Diagnostic cloud stamps | 2,209 / 2,209 (100.0%) | 2,209 / 2,209 (100.0%) | >= 97% |
| Distinct GT-matched pose stamps / expected clouds | 2,202 / 2,209 (99.7%) | 2,202 / 2,209 (99.7%) | >= 95% |
| Position error p95 | 0.587 m | 0.584 m | — |
| Maximum output timestamp gap | 0.90 s | 0.90 s | — |
| Alignment median / p95 | 17 / 45 ms | 17 / 46 ms | — |
| Command / RKO / localizer / player exit codes | all 0 | all 0 | successful exit |

RKO dropped 20 frames per run for too few ICP keypoints, as before. Against the v1.6.0
check:

- **Accuracy:** the same, 0.233 m against 0.232 m.
- **Coverage:** every cloud got a diagnostic in both runs, against 99.8-100%.
- **Alignment:** it took half the time at the median and well under half at p95, 17
  and 45-46 ms against 36 and 106-112 ms, on the slower CPU. The NDT_OMP fix
  (ndt_omp_ros2 #15) and the parallel fitness score (#293) account for it.

Machine-readable summaries and receipts of [run 1](validation/v1.7.0-koide-20261103/run1/summary.json)
and [run 2](validation/v1.7.0-koide-20261103/run2/summary.json), and the
[provenance](validation/v1.7.0-koide-20261103/provenance.json) record the result,
configuration and executable hashes.
[Download the logs, trajectories and receipts of both runs](validation/v1.7.0-koide-20261103/evidence.tar.gz).
Archive SHA-256: `43bef1b95a89f80acba06d7b193cc21b2373a0e80025b8194cf7ee5ea86ad6b5`. It contains no bag or map files.

## v1.6.0 release verification (2026-11-03)

Two full `outdoor_hard_02b` replays at 1x passed on the release tree: `release/v1.6.0`
at `a3f0076`, which is `main` at `b1692d5` plus the version bump.

- **Build:** both this package and `ndt_omp_ros2` were built as in `AGENTS.md`, without
  a build type.
- **Setup:** the same as for v1.5.0. ROS 2 Jazzy in one 4-vCPU cloud container, with
  the same RKO-LIO 0.3.2 binary (`7e91814`, Release).
- **Profile:** the current one (`koide_outdoor_hard_02b_online.yaml`). Since v1.5.0 it
  ignores points beyond 60 m, builds the next local map in the background (#262) and
  deskews with the gyro (#263).

```bash
ros2 run lidar_localization_ros2 run_koide_public_bag.py --data-dir koide-data \
  --output koide-runs/run1 --rko-executable "$RKO_WS/install/rko_lio/lib/rko_lio/online_node"
```

| Metric | Run 1 | Run 2 | Demo acceptance |
| --- | --- | --- | --- |
| Position RMSE | 0.232 m | 0.232 m | <= 0.35 m |
| on / off the map (163.3-259.0 s) | 0.178 / 0.321 m | 0.178 / 0.320 m | — |
| Diagnostic cloud stamps | 2,205 / 2,209 (99.8%) | 2,208 / 2,209 (100.0%) | >= 97% |
| Distinct GT-matched pose stamps / expected clouds | 2,198 / 2,209 (99.5%) | 2,201 / 2,209 (99.6%) | >= 95% |
| Position error p95 | 0.602 m | 0.583 m | — |
| Maximum output timestamp gap | 0.90 s | 0.90 s | — |
| Alignment median / p95 | 36 / 112 ms | 36 / 106 ms | — |
| Command / RKO / localizer / player exit codes | all 0 | all 0 | successful exit |

RKO dropped 20 frames per run for too few ICP keypoints, as before. Against the v1.5.0
check on this setup:
- **RMSE:** 0.232 m against 0.254-0.262 m.
- **Diagnostic coverage:** 99.8-100% against 97.6-98.3%, so the 97% gate now has about
  3 points to spare.

The profile changes account for these gains
([experiments/koide_online_coverage](../experiments/koide_online_coverage/README.md),
[experiments/koide_gyro_deskew](../experiments/koide_gyro_deskew/README.md)).

Machine-readable summaries and receipts of [run 1](validation/v1.6.0-koide-20261103/run1/summary.json)
and [run 2](validation/v1.6.0-koide-20261103/run2/summary.json), and the
[provenance](validation/v1.6.0-koide-20261103/provenance.json) record the result,
configuration and executable hashes.
[Download the logs, trajectories and receipts of both runs](validation/v1.6.0-koide-20261103/evidence.tar.gz).
Archive SHA-256: `33d19da80be37aa33dfe19dab740ee50d23ca326ec245923b5572f15fee6218e`. It
contains no bag or map files.

## v1.5.0 release verification (2026-11-01)

Two full `outdoor_hard_02b` replays at 1x with the unchanged 75 m profile passed on
`main` at `eed5098`, the tree of the release. The workspace was built as in
`AGENTS.md`, without a build type, for both this package and `ndt_omp_ros2`. Online
RKO-LIO 0.3.2 was built as Release from the `rko_lio` commit that `lidar_slam_ros2`
pins (`7e91814`). The setup was ROS 2 Jazzy in one 4-vCPU cloud container. It differs
from the v1.3.0 run below (Humble, the RKO image), so compare the two runs with each
other, not with v1.3.0.

```bash
ros2 run lidar_localization_ros2 run_koide_public_bag.py --data-dir koide-data \
  --output koide-runs/run1 --rko-executable "$RKO_WS/install/rko_lio/lib/rko_lio/online_node"
```

| Metric | Run 1 | Run 2 | Demo acceptance |
| --- | --- | --- | --- |
| Position RMSE | 0.262 m | 0.254 m | <= 0.35 m |
| Diagnostic cloud stamps | 2,171 / 2,209 (98.3%) | 2,156 / 2,209 (97.6%) | >= 97% |
| Distinct GT-matched pose stamps / expected clouds | 2,165 / 2,209 (98.0%) | 2,150 / 2,209 (97.3%) | >= 95% |
| Position error p95 | 0.670 m | 0.597 m | — |
| Maximum output timestamp gap | 1.30 s | 1.40 s | — |
| Alignment median / p95 | 44 / 176 ms | 46 / 176 ms | — |
| Command / RKO / localizer / player exit codes | all 0 | all 0 | successful exit |

RKO dropped 20 frames per run for too few ICP keypoints, as in v1.3.0. Diagnostic
coverage is 1.7-2.4 points below v1.3.0's 100%, which leaves less margin over the 97%
gate.

Four more runs of the same build on the same setup, alternated with the v1.3.0 and
profile runs of the experiment linked below, passed twice and failed twice: 96.4% and 95.2% coverage, at 0.252-0.275 m RMSE over all
six runs. On this setup the v1.3.0 tag (with `ndt_omp_ros2` built as Release) gave 97.0%
and 97.9%. The shortfall against v1.3.0's 100% comes from the setup, not from the code
since v1.3.0, and on 4 vCPUs the gate has 1-2 points to spare. Most missed clouds lie
100-132 s into the sequence, where NDT needs 10-31 iterations per scan and the local map
is rebuilt in the scan callback.

After v1.5.0 the profile ignores points beyond 60 m (`scan_max_range`, 0.2% of the
points) and builds the next local map in the background. Five runs on the same setup
passed, at 97.2-99.2% coverage and 0.235-0.239 m RMSE
([experiments/koide_online_coverage](../experiments/koide_online_coverage/README.md)).

The same check, alternated with these runs, failed twice before the component compiled
NDT_OMP itself (`39c9231`, same workspace and RKO). With `ndt_omp_ros2` unoptimized, the
median alignment took 13-18 s instead of 44-46 ms. The localizer aligned only 12-13 of the
2,209 clouds, at 1.8-1.9 m RMSE and 0.5-0.6% diagnostic coverage. Before v1.5.0, this
check therefore needed `ndt_omp_ros2` built with `-DCMAKE_BUILD_TYPE=Release`.

Machine-readable summaries and receipts of [run 1](validation/v1.5.0-koide-20261101/run1/summary.json)
and [run 2](validation/v1.5.0-koide-20261101/run2/summary.json), and the
[provenance](validation/v1.5.0-koide-20261101/provenance.json) record the result,
configuration and executable hashes, and the comparison.
[Download the logs, trajectories and receipts of all four runs](validation/v1.5.0-koide-20261101/evidence.tar.gz).
Archive SHA-256: `833362887d8c361ab8027f78b212de4606373987eed05175deb20faac6a377fc`. It
contains no bag or map files.

## v1.3.0 tag verification (2026-10-09)

One full `outdoor_hard_02b` replay at 1x using the unchanged 75 m profile passed
on release commit `3878a7ad64a5ef4119942b559f05bf8868270477`. The localizer was
rebuilt from the tag in a separate ROS 2 Humble workspace; online RKO-LIO used
the same pinned 0.3.2 image described below. This is one cloud-container public-bag
run, with no physical-robot validation or multi-hour stability claim.

```bash
ros2 run lidar_localization_ros2 run_koide_public_bag.py \
  --data-dir /workspace/v130-data --output /workspace/v130-results/replay
```

Official bag, map and GT MD5 checksums were verified before SI IMU conversion.
PointCloud2 bytes were preserved, no TF was inserted, and GT supplied only one
initial pose at +4 s and the evaluation reference. Errors use map-frame poses,
including odometry bridge predictions, without spatial alignment and with the
same 0.15 s nearest-GT tolerance as the comparison below.

| Metric | Observed | Demo acceptance |
| --- | --- | --- |
| Position RMSE | 0.279573 m | <= 0.35 m |
| Diagnostic cloud stamps | 2,209 / 2,209 (100%) | >= 97% |
| Distinct GT-matched pose stamps / expected clouds | 2,203 / 2,209 (99.73%) | >= 95% |
| GT-matched pose rows | 2,204 | — |
| Position error p95 | 0.799069 m | — |
| Maximum output timestamp gap | 0.901278 s | — |
| Command / RKO / localizer / player exit codes | all 0 | successful exit |

The related public-bag Python tests also passed (10 tests). RKO logged 20 frame
drops for insufficient ICP keypoints; these are retained in the evidence and
are not hidden by the PASS result. Diagnostic coverage does not measure NDT
acceptance or absence of upstream drops. The localizer also warned that a
per-point `t` span was about 0.20 s versus a configured 0.10 s scan period;
this profile disables localizer IMU integration and relative-motion deskew,
while RKO performs its own deskew. The run passes only the sequence-specific
demo gates, not a full release-regression suite. It does not repeat the paired
150 m / 75 m experiment or add new latency/RSS measurements.

Machine-readable [summary](validation/v1.3.0-koide-20261009/summary.json),
[receipt](validation/v1.3.0-koide-20261009/receipt.json), and
[provenance](validation/v1.3.0-koide-20261009/provenance.json) record the result,
configuration/input/executable hashes and source/image revisions. The localizer
SHA-256 was `fa964caebcb6a533065f8bda71ee92d5593be63d11f279d3f5a5cf2032576832`.

[Download the logs, trajectory, configurations and receipts](validation/v1.3.0-koide-20261009/evidence.tar.gz).
Archive SHA-256: `6e743c521245c5d6ae1f93f786e56ab6e0c8b3a58a13ac94b4a6ce673b9e3d71`. The archive includes build and replay logs;
it contains no bag or map files. Local `/workspace` paths in receipts describe
this run and are not prerequisites on another machine.

## Measured comparison

The localizer binary was built from `9f6be5d`. Online RKO-LIO 0.3.2 binaries came from `ghcr.io/rsasaki0109/lidar_slam_ros2@sha256:ebb77154154d569a11d68d143f79112c03367b3c68da59b9f2a1d9afce63aeed` (image source revision `78df89bfda4edec68dd329777de584ff78796974`); both processes ran in the same ROS 2 Humble container. The crop radii were tested in the order 150, 75, 150, 75 m. Each replay lasted about 299 s at 1x. Only the radius changed: NDT used four threads and RKO two, with identical bag, initial pose, reliability, queue depths and observer scripts.

| Local-map radius | Runs | Position RMSE | Diagnostic observations after initialization | Receipt-to-diagnostic p95 lag | Localizer peak RSS |
| --- | --- | --- | --- | --- | --- |
| 150 m | 2 | 0.258–0.260 m | 98.1–98.8% | 1.10–1.20 s | 1,052–1,057 MiB |
| 75 m | 2 | 0.263–0.265 m | 2,209/2,209 (100%) in each run | 0.53–0.61 s | 593–596 MiB |

Paired p95 lag decreased by 44–56% and localizer peak RSS by about 44%. Across the same 2,137 cloud stamps in all four runs, map-frame RMSE was 0.254–0.257 m at 150 m and 0.255–0.258 m at 75 m. Online RKO TF p95 lag also fell from 0.65–0.90 s to 0.48–0.54 s; all runs emitted 2,226 RKO poses. Localizer process CPU medians were 0.70–0.71 cores at 150 m and 0.61–0.64 at 75 m (one core means one CPU-second per wall-second).

Position errors use `/pcl_pose`, including bridge predictions, in the map frame without spatial alignment; nearest GT time tolerance is 0.15 s. Ground truth was supplied only once at 4 s for initialization. Diagnostic coverage counts exact original cloud stamps after that point; it is not the fraction of accepted NDT measurements or direct callback-loss telemetry. Diagnostics were observed with RELIABLE depth 1,000 and Path via its raw serialized header/count; native process PIDs supplied CPU and RSS. Lag is the approximate replay-clock elapsed time from the original bag receive timestamp to diagnostic reception, extrapolated by wall time at rate 1 through the final drain; it includes transport and observer delay. No future-delivered TF was used.

These results cover one public sequence and do not establish real-robot or multi-hour moving stability. The individual costs of crop construction and search-tree rebuilding were not instrumented separately.
