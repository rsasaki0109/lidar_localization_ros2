# Troubleshooting

This guide covers the most common bringup failures reported in open issues
[#70](https://github.com/rsasaki0109/lidar_localization_ros2/issues/70),
[#35](https://github.com/rsasaki0109/lidar_localization_ros2/issues/35),
[#43](https://github.com/rsasaki0109/lidar_localization_ros2/issues/43), and
[#48](https://github.com/rsasaki0109/lidar_localization_ros2/issues/48).

For frame-tree and TF questions, see [frame_contract.md](frame_contract.md).
For open-issue triage, see [reliability_roadmap.md](dev/reliability_roadmap.md).

## Reading the Status Line

Quickstart prints one `[localization_status]` line whenever tracking health changes,
and shows the same status above the robot in RViz. Each line says what to do; this
table adds where to look next.

| Line starts with | RViz label | Cause (`failure_category`) | Next |
| --- | --- | --- | --- |
| `Tracking.` / `Tracking again` | Tracking (green) | `healthy` | nothing |
| `No initial pose yet` | Set pose: 2D Pose Estimate (P) (red) | `missing_initial_pose` | in RViz press **P** (2D Pose Estimate), click the robot's position and drag along its heading |
| `Waiting for the map` | Waiting for the map (blue) | `missing_map` | [Map Not Visible in RViz](#symptom-map-not-visible-in-rviz-43-48) |
| `No usable scan points` | Weak: no scan points (yellow) | `message` `filtered_scan_empty` / `filtered_scan_too_sparse` | sensor covered or blocked, `min_scan_range` / `max_scan_range` |
| `Tracking is weak: only N scan points` | Weak: few scan points (yellow) | `weak_overlap` | sensor view, scan range filters, robot outside the map |
| `Scans do not match the map well` | Weak: poor match (yellow) | `bad_match` | re-seed the pose; from the start: LiDAR TF and [map alignment](map_alignment.md) |
| `Alignment is falling behind` | Weak: CPU overload (yellow) | `overload` | [Pose Rate Drops](#symptom-pose-rate-drops-or-tracking-is-lost-on-dense-maps) |
| `No scan has matched the map ...; the pose follows odometry only` | Odometry only: check pose (orange) | as below, while an external `odom ->` TF still arrives (gap <= 2 s) | the pose may still be right; compare the scan with the map in RViz and set the pose only if it is off |
| `Tracking lost` | Lost: set 2D Pose Estimate (red) | `stale_prediction`, `reinitialization_requested`, or no accepted scan for 5 s (also while the scans are empty), without live odometry | wait for automatic recovery when global search is on, else set the pose |
| `No scan processed for N s` | No scans arriving (red) | no `/alignment_status` | `ros2 topic hz <cloud_topic>`; with `use_sim_time`, check that `/clock` runs (`ros2 bag play --clock`) |
| `imu input: ...` / `odom input: ...` / `twist input: ...` / `odom tf: ...` | unchanged | the watchdog on `/diagnostics` | the input stopped or never arrived: driver, topic remap, `odom -> base` TF; [runtime health watchdog](runtime.md#runtime-health-watchdog-diagnostics) |
| `processing: a scan callback has been running for N s` | unchanged | the watchdog on `/diagnostics` | a stuck or extremely slow callback: CPU load, map size; restart the localizer if it does not end |
| `time: the ROS clock jumped back` / `scan stamps jumped back` | unchanged | the watchdog on `/diagnostics` | a restarted or looped bag or a rebooted sensor: check the pose and set it again if wrong |

While the startup search runs, its own lines (`Searching the map for the robot ...`)
are printed by `startup_initialization` instead; see
[quickstart](quickstart.md#initialization-order). The status is diagnostics only and
never changes what the localizer accepts. Outside quickstart, run it next to any
launch:

```bash
ros2 run lidar_localization_ros2 localization_status_node.py \
  --ros-args -p pose_topic:=/pcl_pose
```

On the public Koide replays (`outdoor_hard_02b`, `outdoor_kidnap_a`, RKO-LIO
odometry), poses shown as Tracking had a median error of 0.05-0.06 m. Through 70 s of
rejected scans in `outdoor_hard_02b` RKO-LIO kept the pose within 0.31 m, which is why
that reads as odometry only rather than lost; when the sensor was covered and carried
in `outdoor_kidnap_a`, the odometry stopped as well and the status read lost while the
pose was 55-72 m off. Odometry only cannot tell a good bridged pose from a wrong reset:
in the same `outdoor_hard_02b` run a recovery reset 8-23 m off also read odometry only.

For every field of every scan, use `watch_alignment.py` or the sections below.

## Symptom: Node Starts But Pose Never Updates

This is the most common "it launches but does not localize" pattern.

### Minimum Bringup Checklist

Work through these in order:

1. **Map loaded**
   - `use_pcd_map:=true` with a valid `map_path`, or a `/map` publisher is running
   - log should show `Map Size <N>` with `N > 0`
2. **Initial pose set**
   - publish `/initialpose` with `header.frame_id = map`
   - RViz **2D Pose Estimate** is the usual path; see [frame_contract.md](frame_contract.md)
   - publish it with reliable QoS (the default of publishers): a best-effort one does not reach the node
3. **LiDAR cloud arriving**
   - `ros2 topic hz <cloud_topic>` shows a steady rate
   - point cloud has `x`, `y`, `z` fields (`PointCloud2`)
4. **Frames consistent**
   - `base_frame_id` matches your robot TF
   - lidar frame is reachable from `base_link` if TF is used

Quick smoke:

```bash
source scripts/setup_local_env.sh
ros2 launch lidar_localization_ros2 nav2_lidar_localization.launch.py \
  map_path:=/absolute/path/to/map.ply \
  cloud_topic:=/your/points

# other terminal
ros2 topic echo /alignment_status --once
ros2 topic echo /localization/pose_with_covariance --once
ros2 run tf2_ros tf2_echo map base_link
```

It needs an initial pose (RViz "2D Pose Estimate" on `/initialpose`) and an
`odom -> base_link` TF. If the pose never updates, inspect `/alignment_status` next.

`/alignment_status` stays silent while no scan is processed; the runtime health
watchdog says which input is missing or whether a callback is stuck:

```bash
ros2 topic echo /diagnostics --once   # or: ros2 run rqt_robot_monitor rqt_robot_monitor
```

For a combined input, TF and output check:

```bash
ros2 run lidar_localization_ros2 check_lidar_localization_bringup.py \
  --profile standalone --cloud-topic /your/points --require-localization-output
```

Missing inputs, TF and pose output include `check:` commands using your configured
topics and frames. Run the command under the relevant failure first. Diagnostic
`echo --once` waits for a message; use Ctrl-C if none arrives. The MID-360 checker
uses the same report format. Commands are suggestions and are not run automatically.

The checker also reads the localizer's runtime watchdog on `/diagnostics`
(`--health-topic`; empty to skip). Its tasks that are OK make one line
(`[OK] runtime health OK: cloud input, imu input, ...`); a WARN task is a WARN with a
hint, an ERROR or STALE task fails the check (`[FAIL] health [lidar_localization: cloud
input] ERROR: point cloud stopped: none for 7.1 s`), and a task that went bad and came
back during the check is a WARN naming what happened. This catches what
`/alignment_status` cannot: it is published per scan, so after the LiDAR stops it still
shows its last `ok`. No watchdog status is a WARN (the node is inactive, has
`health_diagnostics_period_sec: 0`, or predates the watchdog); `--require-health` makes
it a failure. Other publishers' statuses on `/diagnostics` are ignored.

## Reading `/alignment_status`

Topic: `/alignment_status` (`diagnostic_msgs/msg/DiagnosticArray`)

Each update publishes one status named `lidar_localization_ros2/alignment`.
The `message` field is the primary reject reason. Key-value pairs carry context.

### Startup flags (check first)

| Key | Meaning when `false` |
| --- | --- |
| `map_received` | map not loaded yet; wait for `map_path` load or `/map` |
| `initialpose_received` | no valid `/initialpose` in `map` frame yet |

### IMU preintegration state

When `use_imu_preintegration` is enabled, these keys explain why the IMU seed is
or is not being used:

| Key | Meaning |
| --- | --- |
| `imu_preintegration_status` | one of `imu_preintegration_prediction_active`, `imu_preintegration_waiting_for_imu`, `imu_preintegration_waiting_for_smoother_initialization`, `imu_preintegration_transform_unavailable`, `imu_preintegration_non_finite_sample`, `imu_preintegration_invalid_delta_time`, `imu_preintegration_waiting_for_new_imu`, `imu_preintegration_stale_imu`, `imu_preintegration_prediction_non_finite`, or `imu_preintegration_fallback_mode` |
| `imu_received_sample_count` / `imu_integrated_sample_count` | IMU samples seen vs samples actually integrated for the current scan interval |
| `registration_seed_source` | registration seed source for the scan, such as `imu_preintegration`, `twist_prediction`, `previous_delta`, `current_pose`, or `not_selected` |
| `imu_skipped_sample_count` | samples skipped before integration |
| `imu_transform_failure_count` | samples skipped because `base_frame <- imu_frame` TF was unavailable |
| `imu_invalid_dt_count` / `imu_last_dt_sec` | samples skipped because timestamps were duplicated, reversed, or too far apart |
| `imu_last_sample_age_sec` | scan stamp minus latest IMU stamp; large values mean the IMU stream is late or stopped |
| `imu_integration_window_sec` | IMU time available since the previous scan update |
| `imu_preintegration_fallback_mode` | `true` after the correction guard disables IMU preintegration for the run |

If the status is `imu_preintegration_waiting_for_imu`, check `/imu` remapping and
the bringup doctor's `--require-imu` check. If it is
`imu_preintegration_stale_imu`, check timestamp synchronization before tuning
NDT or IMU noise. If `imu_received_sample_count` is nonzero but
`imu_integrated_sample_count` is zero, inspect the skip counters before tuning
noise values.

For `--imu-mode preintegration`, successful scan updates should normally report
`registration_seed_source=imu_preintegration`. If IMU counters are healthy but
the seed source is `previous_delta` or `twist_prediction`, check whether the IMU
smoother is initialized, whether new IMU samples arrived after the previous
scan, and whether `imu_preintegration_status` is active.

### Per-point scan time state

These keys show whether the incoming `PointCloud2` stream has usable per-point
timing for future continuous-time / deskew work. They are diagnostics only; the
default registration path remains scan-to-map NDT/GICP.

| Key | Meaning |
| --- | --- |
| `scan_time_status` | one of `scan_time_range_ready`, `scan_time_field_missing`, `scan_time_field_invalid`, or `scan_time_range_too_large` |
| `scan_time_field` | field selected from `time`, `t`, `timestamp`, or `offset_time`; integer `t` / `offset_time` / `timestamp` are nanoseconds, floating-point time fields are seconds (absolute or relative) |
| `scan_time_duration_sec` | observed scan span after normalizing per-point times |
| `scan_time_valid_point_count` / `scan_time_invalid_point_count` | points with readable vs unreadable timing |
| `deskew_ready` | `true` only when scan timing and IMU preintegration are both ready for a future deskew stage |
| `deskew_readiness_status` | first blocker for continuous-time deskew inputs, such as `deskew_scan_time_field_missing`, `deskew_imu_transform_unavailable`, or `deskew_ready` |
| `continuous_time_deskew_enabled` / `continuous_time_deskew_applied` | whether the experimental runtime hook is enabled and used on the latest scan |
| `continuous_time_deskew_status` | applied/skip reason, such as `continuous_time_deskew_applied`, `continuous_time_deskew_scan_time_not_ready`, `continuous_time_deskew_waiting_for_new_imu`, or `continuous_time_deskew_nothing_integrated` (normal right after an accepted scan, see [IMU and deskew](imu_estimation.md)) |
| `continuous_time_deskew_point_count` | points deskewed before optional voxel filtering |
| `continuous_time_deskew_skipped_invalid_time_count` / `continuous_time_deskew_clamped_time_count` | invalid or out-of-range per-point times kept safe by the hook |

Run the bringup doctor with `--require-cloud-time-field` when you want this to
be a hard gate. `create_lidar_localization_config.py` enables deskew by default for
profiles that use IMU preintegration and prints a doctor command that requires IMU
data plus per-point cloud timing. Use `--no-enable-continuous-time-deskew` to opt out.
LiDAR-only profiles keep running without deskew, and the doctor reports invalid or
oversized timing as a warning.

During bag replay, check the same keys in `/alignment_status`:
`registration_seed_source=imu_preintegration` confirms that IMU preintegration is
actually seeding registration. When generating a bag replay launch command with
`create_lidar_localization_config.py`, add `--use-sim-time` so localization
uses `/clock`.

### Failure category (one-key triage)

The `failure_category` key classifies the current state into a single dominant
cause so you do not have to reverse-engineer the message:

| Category | Meaning | First thing to check |
| --- | --- | --- |
| `healthy` | alignment accepted and timely | nothing |
| `missing_map` | no map loaded | `map_path` / `/map` topic |
| `missing_initial_pose` | no valid `/initialpose` yet | send `/initialpose` in `map` frame |
| `weak_overlap` | too few points to constrain the match (scan side or `local_map_crop_too_small`) | scan filters, FOV, initial pose vs map crop |
| `bad_match` | registration did not converge or score is over the effective threshold | initial pose, map alignment, sensor frame |
| `stale_prediction` | no measurement accepted for a while; pose is coasting on prediction | upstream cause of rejects; consider re-sending `/initialpose` |
| `overload` | alignment is slower than the configured budget | CPU load, `ndt_num_threads`, voxel sizes |

Categories are prioritized in the order above; the companion boolean keys
`weak_overlap_active`, `bad_match_active`, `stale_prediction_active`, and
`overload_active` stay `true` for every condition that holds, so co-occurring
causes remain visible. Thresholds are parameters:
`diagnostics_weak_overlap_min_filtered_points` (default `100`),
`diagnostics_stale_prediction_min_gap_sec` (default `2.0`),
`diagnostics_overload_alignment_time_sec` (default `0.3`, `<= 0` disables).
These keys are diagnostics only — they never change acceptance behavior.

### Common `message` values

| Message | Likely cause | What to try |
| --- | --- | --- |
| `ok` | last alignment accepted | localization is running |
| `scan_missing_xyz_field` | cloud is not `PointCloud2` with x/y/z | fix driver conversion (common with custom lidar bridges) |
| `filtered_scan_empty` | crop/range filter removed all points | check `min_scan_range` / `max_scan_range`, sensor FOV |
| `filtered_scan_too_sparse` | fewer points than `min_registration_points` after filtering (opt-in) | expected while the sensor is covered or blinded; prediction continues |
| `local_map_crop_too_small` | predicted pose is outside local map crop | wrong initial pose or map frame offset; re-send `/initialpose` |
| `registration_not_converged` | NDT/GICP did not converge | initial pose too far from truth; try closer seed |
| `fitness_score_over_threshold_rejected` | match quality too poor | fix initial pose, map alignment, or sensor frame |
| `seed_correction_window_guard_rejected` | the corrections accepted within `seed_correction_window_guard_sec`, plus this scan's, would move the pose more than `seed_correction_window_guard_translation_m` from the odometry (opt-in) | expected while degraded scans pull the track along a weak axis; persistent streaks mean the odometry itself drifted |
| `seed_correction_guard_release_disagreed` | the guards' rejection streak reached `seed_correction_guard_release_rejections`, but this scan's correction disagrees with the last `seed_correction_guard_release_agreement_scans` rejected ones (all of them, or `_min_scans` of them; opt-in). It is reported before the fitness gate, so it can hide a fitness over the threshold | expected while NDT flickers onto an alias during a long streak; persistent streaks mean the odometry itself drifted or the answers never settle |
| `seed_confirmation_rejected` | after an initial pose (or a local reacquisition), this scan's `inlier_ratio` is below `seed_confirmation_min_inlier_ratio` and fewer than `seed_confirmation_accepts` scans have been accepted since (opt-in) | a streak means the seed does not fit where it was put: send a better `/initialpose` or let global localization reinitialize |
| `seed_correction_guard_rejected` | result jumped more than `seed_correction_guard_translation_m` / `_yaw_deg` from the seed (opt-in guard) | expected while an aliased match is suppressed; persistent streaks mean the seed itself drifted |
| `seed_correction_tilt_guard_rejected` | with an odometry seed, the result would tilt `map -> odom` more than `seed_correction_guard_tilt_deg` from where it was once the guards first warmed up (0 = off; quickstart sets 5 with odometry prediction) | expected now and then while the sensor turns fast (smeared scans); a long streak means the odometry's own vertical changed (it gives way at the guards' release), or the odometry has no real roll and pitch (a planar wheel odometry: set it to 0) |
| `seed_correction_guard_agreement_released` | accepted although the seed correction guard would reject it: the last `seed_correction_guard_agreement_release_scans` rejected corrections agreed with it and it takes the pose back to the odometry (quickstart: 4 with odometry prediction) | expected now and then after accepted scans slid the pose; frequent releases on a static robot mean the odometry and the map disagree |
| `seed_correction_guard_odometry_jump_released` | accepted although the seed correction guard would reject it: the last `seed_correction_guard_agreement_release_scans` rejected corrections agreed with it and it undoes a jump of the odometry of at least `seed_correction_guard_odometry_jump_release_m` (0 = off; quickstart sets 0.3 with odometry prediction and the agreement release) | the odometry jumped (a re-anchoring front end, a glitch); frequent releases mean the odometry jumps often, check its own logs |
| `recovery_retry_from_last_pose_recovered` | retry from last good pose succeeded | transient glitch; usually OK |
| `gtsam_update_rejected` | backend smoother rejected the update | often follows repeated measurement rejects |

### Useful numeric keys

| Key | How to use it |
| --- | --- |
| `fitness_score` | lower is better; compare to `effective_score_threshold`. With `min_inlier_ratio` it is the inlier ratio on the same scale (see below) |
| `registration_fitness_score` | the backend's own fitness, the mean squared distance from each scan point to the map |
| `inlier_ratio` | the share of scan points within `inlier_ratio_distance_m` of the map, reported whether or not `min_inlier_ratio` is set |
| `consecutive_rejected_updates` | high streak means seed or map is wrong |
| `seed_translation_since_accept_m` | large drift since last accept → open-loop problem |
| `filtered_point_count` | very low → scan preprocessing or crop issue |
| `alignment_time_sec` | wall time of the registration call; at or above `diagnostics_overload_alignment_time_sec` the scan reads as `overload` |
| `registration_iterations` | iterations of that call (`NDT`, `NDT_OMP`, `SMALL_GICP`, `SMALL_VGICP`; `-1` for the other backends); at or above `ndt_max_iterations` it ran to the cap instead of converging |
| `reinitialization_requested` | `true` means node wants a new `/initialpose` |

Watch live:

```bash
ros2 topic echo /alignment_status
```

To analyze diagnostics later, record them with `ros2 bag record /alignment_status`.

## Symptom: A Wrong Initial Pose Is Tracked As If It Were Right

From an initial pose a few metres off, NDT can settle on a nearby place that looks
alike and score under `score_threshold`; the status then reads `ok` while the pose is
wrong. Such a lock fits worse than a right one: fewer scan points lie near the map.
`seed_confirmation_min_inlier_ratio` (default 0, off) asks the first
`seed_confirmation_accepts` (default 5) accepted scans after each pose reset to have
an `inlier_ratio` of at least that value; a scan below it is rejected
(`seed_confirmation_rejected`) and the pose stays at the seed, moved by the prediction.
With `enable_rejected_seed_update` the rejected answer, when it passes that feature's
limits, seeds the next scan instead (`seed_confirmation_rejected_seeded`), so NDT can
still pull a seed in over several scans without publishing the pose on the way.
It does not release: a seed that never fits stays unconfirmed, and the rejections drive
the usual recovery (`reinitialization_request`, local reacquisition when enabled).
On Koide `outdoor_hard_02b` and `outdoor_kidnap_b` with an odometry seed, 0.9 cut the
wrong seeds (2-10 m or 90-180 deg off) that were published more than 1 m off from 23 of
63 to 1 of 63 and kept 35 of 36 right ones, accepted on the same scan as before
(experiments/seed_confirmation_koide). Check the `inlier_ratio` your right seeds reach
before choosing the value: where the map
misses much of what the sensor sees, a right seed can stay below it and is then refused.

To stop the robot on such a lock without changing which scans tracking accepts, set
`health_localization_min_inlier_ratio`, and `health_localization_max_fitness` where a wrong
pose still covers most points (docs/runtime.md, "Stopping sooner").

## Symptom: Good Alignments Rejected Where the Map Misses Structure

The fitness score is a mean squared distance, so points that see something the map
lacks (vegetation, parked cars, new walls) dominate it. Where the map is incomplete, an
alignment within 0.1 m of the truth can score 10-24 and be rejected, while one several
metres off scores lower. On Koide `outdoor_hard_01a`, from 125 s on, every alignment
from the ground truth scored above 6.

`min_inlier_ratio` gates on the share of scan points within `inlier_ratio_distance_m`
(default 0.5 m) of the map instead. The score becomes that ratio on the fitness scale:
0 when every point is an inlier, `score_threshold` at `min_inlier_ratio`. The gate, the
covariance and the recovery then all read it. Scans of fewer than
`inlier_ratio_min_points` (default 200) points get a ratio of 0.

```yaml
min_inlier_ratio: 0.8
```

On Koide `outdoor_hard_01a` with odometry it took the on-map RMSE from 0.66 m to 0.27 m.
On `outdoor_hard_02b` the on-map RMSE went from 0.18 m to 0.17 m, and the Boreas preset
did not change
([experiments/inlier_ratio_gate](../experiments/inlier_ratio_gate/README.md)). It stays
off by default.

Before you set it, read `inlier_ratio` in `/alignment_status` on a stretch where the
localizer tracks well. The ratio depends on how close the map's points lie to each
other, so `inlier_ratio_distance_m` must suit the map:
- **Koide, 0.5 m:** alignments from the ground truth have a median of 0.78-0.96 on the
  map.
- **Istanbul, 0.5 m:** good alignments have 0.58-0.93 (5th to 95th percentile), so a
  preset that rejects above the threshold would drop a third of them at 0.8. At 1.0 m
  they have 0.93-1.00.
- **Koide `indoor_hard_01` (an Azure Kinect in corridors and rooms), 0.2 m:** a dense
  indoor map takes a tighter distance. From 35 to 39 s the camera sees what the map does
  not hold: placed at the ground truth, only 8-19 % of those clouds' points lie within
  0.1 m of the map, yet NDT converged on each of them under the score threshold and the
  gate accepted poses up to 1.4 m off. Every configuration tracked without the inlier
  gate lost the sequence there. With `inlier_ratio_distance_m: 0.2` and
  `min_inlier_ratio: 0.6` they are rejected, the odometry carries the pose over them,
  and every configuration held it to the end (0.20 m RMSE without solution remapping,
  0.08 m with it). With `min_inlier_ratio: 0.5` the run without remapping lost it again
  ([experiments/degeneracy_remapping_koide](../experiments/degeneracy_remapping_koide/RE
  ADME.md#tracking)).

The GTSAM backend weights a measurement by the same score, against
`gtsam_fitness_nominal` (1.0). Both scales are 0 for a perfect
scan and `score_threshold` at the acceptance limit; in between, the gate's score rises
linearly with the share of outliers. The Istanbul preset does not reject above the
threshold, so there the gate only reweights the smoother. At 0.5 m its three windows
scored 0.35-0.38, 0.89-0.90 and 0.55 m 3D RMSE, against 0.45-0.47, 0.93-0.97 and
0.56-0.57 m without the gate
([experiments/inlier_ratio_gate](../experiments/inlier_ratio_gate/README.md#boreas-and-istanbul)).

## Symptom: Tracking Is Lost Among People and Vehicles (Dynamic Obstacles)

People, cars and trucks that are not in the map reach the localizer in these ways
([benchmark: dynamic obstacles](benchmark.md#dynamic-obstacles)):

- **The inlier-ratio gate rejects good alignments.** With `min_inlier_ratio`, the
  points on obstacles count as outliers, so a scan with more obstacle points than
  `1 - min_inlier_ratio` cannot pass even when it is aligned exactly. On Boreas the
  real traffic already takes the ratio of the preset (0.8) down to 0.83 on some
  scans. Without odometry the rejected scans are not replaced: the pose stops, and
  the localizer requests reinitialization.
- **NDT is dragged.** Without that gate, the obstacle points pull the alignment: the
  error grows, and with enough of them it converges somewhere else.
- **Global localization cannot tell places apart.** The startup scores candidates by
  the mean squared distance of the scan to the map, which the obstacle points dominate
  at every candidate alike, so the true place no longer stands out and every view is
  ambiguous. This depends on what the sensor sees above the obstacles: the 2D search
  uses only the points 0.5-5 m above the sensor (`--global-z-min`, `--global-z-max`),
  so a handheld or vehicle sensor with walls and trees around started among crowds on
  13-43% of the points (Koide, 11 of 12 runs), while the Go2's upside-down MID-360 in
  a small room, which searches from its own plane up (`--global-z-min 0`) and sees
  almost nothing above people, started in 1 of 6 runs at 11-15% and none above
  ([benchmark](benchmark.md#g2-startup-among-obstacles)).
- **A slow scan disarmed the seed guards (fixed).** With odometry, a scan among people
  can take 1-2 s to align. The node used to count the scans it dropped meanwhile as an
  odometry gap and restart the guards' warmup; the dragged alignments after it then
  went through. On Koide 02b with a crowd on 29% of the points this lost every run. A
  gap the localizer makes itself no longer counts
  ([below](#symptom-pose-jumps-along-a-corridor-like-axis)).

**What helps while tracking: the map-distance prefilter.** It aligns only the scan
points within `map_distance_filter_m` of the map at the predicted pose, so the
obstacles drop out of the alignment, the fitness and the inlier ratio:

```yaml
map_distance_filter_m: 0.5            # 0: off (the default)
map_distance_filter_growth_m_per_s: 1.0
map_distance_filter_max_m: 3.0
map_distance_filter_warmup_accepts: 5
map_distance_filter_min_kept_ratio: 0.3
```

or `quickstart.py ... --map-distance-filter-m 0.5`. The prediction must be within about
that distance of the truth, otherwise the filter would drop the map points that should
correct it. So:

- The distance grows by `map_distance_filter_growth_m_per_s` with every second since the
  last accepted scan (beyond one scan period); past `map_distance_filter_max_m` the scan
  is aligned whole.
- It starts only after `map_distance_filter_warmup_accepts` accepted scans after an
  initial pose (a global fix, `/initialpose`, a reset). Set 0 only when the initial pose
  is exact (a known start); the first scan then trusts it.
- A scan that would keep less than `map_distance_filter_min_kept_ratio` of its points
  (a prediction far off, or a sensor almost covered) is aligned whole, as are retries
  from other seeds.
- Choose the distance like `inlier_ratio_distance_m`: points of a correctly aligned
  scan must lie within it. Read `inlier_ratio` on a clean stretch first; where good
  alignments have many points beyond 0.5 m of the map (a sparse map), use 1.0 m.
  Smaller distances remove more of each obstacle: what stays is its part within the
  distance of the ground or a wall.
- It can hold on to a pose that is already off. Once the pose is 0.4-0.8 m off (after
  a stretch the guards held on odometry, or small accepted corrections where the scene
  differs from the map), the filter keeps the points that agree with it, the
  alignments stay there, and the seed guard rejects the larger corrections back. On
  clean Go2 cross-session data this slid the pose 0.7-1.2 m in 2 of 45 runs for
  3-8 s at a time, where the guards alone did not, which is why quickstart does not turn it on
  with odometry prediction
  ([why it is not a default](benchmark.md#why-it-is-not-a-quickstart-default)). It
  shows as streaks of `seed_correction_guard_rejected` while
  `map_distance_filter_status` is `applied`. Widening the filter after the guard rejects
  a correction, or also keeping the map's points at the rejected pose, removed these
  slides on the two Go2 cases where they happened (0 of 6 runs, against 2 of 6), but
  lost runs that tracked without them (the Koide crowd, clean Koide 02b), so neither
  is in ([what was tried](benchmark.md#letting-go-of-an-offset-the-seed-guard-defends)).
  The guards' agreement release (on by default with quickstart's odometry prediction)
  takes back such an offset when accepted scans made it; with the filter it released
  twice in 18 runs, both right, and neither earlier slide recurred in 9 runs, so
  whether it removes them is not shown
  ([measured](benchmark.md#releasing-toward-the-odometry-the-agreement-release)).
  Turn the filter on where people or vehicles the map lacks are expected.

`/alignment_status` reports `map_distance_filter_status` (`applied`, `warming_up`,
`gap_too_long`, `too_few_kept`, `no_accepted_pose`, `no_target_tree`, `retry_seed`,
`disabled`), `map_distance_filter_m`, `map_distance_filter_kept_ratio` and
`map_distance_filter_time_sec`. A kept ratio well below 1 on a good track is the share
of the scan the map does not explain.

What it does not do:

- **It does not help the startup.** Global localization has no pose to filter at. In a
  crowd, give the start pose (`/initialpose`, `--initial-pose`, or the saved pose
  quickstart restores), or start before the crowd gathers. Using only the scan points
  2 m or more above the ground, removing compact clusters, or trimming the fitness did
  not help the Go2's startups either: it sees almost nothing that high, and people next
  to walls merge with them ([what was tried](benchmark.md#g2-startup-among-obstacles)).
- **It cannot fix a scan the obstacles fill.** Measured on Boreas, trucks around the car
  on 40% of the scan's voxels stopped the localizer with or without it.
- **The NDT_OMP and GICP_OMP backends only.** small_gicp has no target search tree to
  filter with (`no_target_tree`).

**When a detector already finds them: exclude its boxes.** With
`dynamic_objects_topic` set to a `vision_msgs/Detection3DArray` topic, the scan points
inside the boxes (grown by `dynamic_objects_margin_m`, default 0.3) are left out of the
registration, for every backend, before the map-distance prefilter
([how](dynamic_obstacles.md#excluding-detected-objects)). Detections further than
`dynamic_objects_max_age_sec` (0.5) from the scan are ignored, and a scan that would
lose more than `dynamic_objects_max_excluded_ratio` (0.5) of its points is aligned whole.
`/alignment_status` reports `dynamic_objects_status`, `dynamic_objects_boxes`,
`dynamic_objects_excluded_points` and `dynamic_objects_age_sec`. It is off by default
([measured](benchmark.md#excluding-detected-objects-from-registration-2026-11-30)).

## Symptom: Tracking Is Lost on a Fast Turn With Twist Prediction

With `use_twist_prediction`, the seed moves the last pose by the twist's linear
velocity. With `twist_prediction_use_angular_velocity: false` it keeps the old heading,
so on a fast turn every seed lags by the yaw rate times the scan period. NDT corrects a
few degrees per scan, but the lag builds up until a scan is rejected, and the later
seeds start ever further off.

On the Istanbul 2820 s window the vehicle turns about 145° left at up to 37°/s, so the
seed lags 3.7° per scan. With angular velocity off, `nav2_ndt_urban.yaml` lost the track
34.8 s in and published nothing for the remaining 115 s. With it on, it tracks the
whole window (0.97 m 3D RMSE, against 0.94 m for `istanbul_gtsam_smoother.yaml`).

```yaml
twist_prediction_use_angular_velocity: true
```

`nav2_ndt_urban.yaml` and the node default use `true`. The twist's angular velocity must
be in the base frame. The rotation also applies its roll and pitch rates, so a twist
whose `angular.x` and `angular.y` are noise should have them zeroed. On the 0 s window,
where the twist reads about 1°/s at 42-48 s, the 3D RMSE went from 0.50 to 0.62 m: the
small change in the seed sends NDT to a different solution at a hard stretch.

## Symptom: Direct Positioning Got Stuck (#35)

"Stuck" usually means repeated rejects, not a hung process.

1. echo `/alignment_status` and note `message` + `consecutive_rejected_updates`
2. if `fitness_score_over_threshold_rejected`:
   - re-check initial pose in RViz (roughly correct position and yaw)
   - confirm map and trajectory are in the same coordinate convention
3. if `local_map_crop_too_small`:
   - initial pose is far from where scans actually are
   - or `local_map_radius` is too small for your map scale
4. if `registration_not_converged`:
   - move initial pose closer manually, then let scan matching refine

Do not expect automatic relocalization in v1.1 runtime; use a new `/initialpose`
when `reinitialization_requested` stays true.

## Symptom: Pose Rate Drops or Tracking Is Lost on Dense Maps

First rule out an unoptimized build: `alignment_time_sec` far above the scan period
while `registration_iterations` stays low (under about 10). `ndt_omp_ros2` sets no
`CMAKE_BUILD_TYPE`, so a `colcon build` without `--cmake-args -DCMAKE_BUILD_TYPE=Release`
compiled its NDT and GICP code without optimization, and the localizer ran that code:
on the Istanbul bag NDT_OMP took 220-260 ms per 1500-point scan instead of 11-12 ms
(1.5-3.1 instead of 9-10 Hz). The localizer now compiles that code itself with its own
flags; with an older version, rebuild `ndt_omp_ros2` with
`-DCMAKE_BUILD_TYPE=Release`. The NDT_OMP and GICP_OMP timings below come from
optimized builds unless marked as measured before v1.5.0.

With `enable_local_map_crop: true` (and always for GICP/small_gicp backends) the
target is cropped and handed to the registration backend on every scan, which rebuilds
its search structure. GICP-family backends get the crop voxel-filtered with
`voxel_leaf_size`; NDT gets it unfiltered, like the full map without a crop. For
NDT_OMP (4 threads) a new target, crop included, takes 0.16-0.24 s for a 150 m crop of
the Istanbul map and 0.3 s for an 80 m crop of the dense Koide outdoor map (750k
points). Paid on every scan, that drops scans with `cloud_queue_depth: 1`, and fast turns
lose track.

- set `local_map_update_distance` (m, default `0` = re-crop every scan) to reuse the
  target until the crop center has moved that far, e.g. `5.0` for a `30`-`80` m radius.
  `nav2_ndt_urban.yaml` uses `10.0` with its `150` m radius; on the Koide
  `outdoor_hard_02b` README setup with live RKO-LIO at 1.0x it raised the pose rate
  from ~1 Hz to ~6.5 Hz before v1.5.0 (see `docs/readme-media.md`; the build type of
  those runs is not recorded). With external odometry as the
  seed (`use_odom_tf_prediction`), the odometry must keep its motion across dropped
  scans: an odometry that loses it makes every later seed miss, and at the higher rate
  the localization then follows the error instead of recovering between updates
  Each rebuild costs CPU: on Istanbul (150 m radius, 100 m scans, built in the
  background) 20 m instead of 10 m took a scan from 34-39 to 28-32 ms on three stretches,
  with the same RMSE to the millimetre
- set `local_map_async_rebuild: true` (any backend) to build the next target in the
  background while scans keep aligning against the cached one. The cached target is used
  until the crop center has moved `local_map_radius - scan_max_range` (at least
  `local_map_update_distance`); only past that does a scan wait for a target around
  itself, so it helps only while `local_map_radius - scan_max_range` is larger than
  `local_map_update_distance`. On the Istanbul map a 150 m crop takes 0.07-0.15 s to
  build for NDT_OMP after the crop. At 21 m/s the Istanbul preset aligned 88% of the
  scans without it (8.8 Hz) and all of them with it, at the same accuracy. For the GICP
  backends, which compute the target covariances in the first alignment, it took 0.2 s
  (SMALL_GICP), 0.3 s (SMALL_VGICP) and 0.25-0.44 s (GICP_OMP) after the crop. On the
  dense Koide outdoor map an 80 m NDT_OMP target takes 0.3 s
  ([experiments/istanbul_ndt_tracking](../experiments/istanbul_ndt_tracking/README.md#search-tree-alongside-the-voxel-grid)).
  It is off by default; `nav2_ndt_urban.yaml`, the Boreas and Istanbul presets and the
  online Koide profile turn it on. With `nav2_ndt_urban.yaml` on Koide
  `outdoor_hard_01a` without odometry, rebuilding in the callback left 10% of the
  clouds without a diagnostic (90.3% coverage, 99.8-99.9% with it). Turn it on for
  dense maps and fast motion
- or, when the full map fits in memory and its NDT voxel grid can be indexed (next
  section), disable the crop for NDT backends

## Symptom: The Node Is Killed for Memory

With `enable_local_map_crop` the node holds the full map at 12 bytes a point (32 before
2026-12-23), and the registration target: the crop,
the backend's search structure (the NDT voxel grid, about 30 bytes per target point at
`ndt_resolution: 1.0`) and the fitness and inlier-ratio search tree (about 7 bytes per
target point; PCL's FLANN tree took about 50 before 2026-11-18). Without a crop the
target is the full map: the 2.0M-point Koide outdoor map runs in a 224 MB memory cgroup
with `mid360_legged_low_resource.yaml`.
With `local_map_async_rebuild` it holds a second target while the next one is built.
On the Boreas fixture (3.1 million points at a 0.3 m leaf, 60 m scans) the node peaked
at 800 MiB with a 100 m crop. Under a memory limit of 768 MB it was killed in the
dense stretch; under 1 GB it ran an hour, 890 MiB at most
([benchmark](benchmark.md#under-a-memory-limit)).

- **Size `local_map_radius` to the scans.** A target grows with the crop's area. Keep
  `local_map_radius - scan_max_range` above `local_map_update_distance`: otherwise
  the background build never starts, and a scan past the update distance builds its
  target in the callback. On Boreas, with `scan_max_range: 60` and
  `local_map_update_distance: 10`, one lap with `use_imu_preintegration: true`:

  | `local_map_radius` | Peak resident memory | RMSE | Pose latency p95 / max |
  | --- | --- | --- | --- |
  | 100 m | 797-803 MiB | 0.127 m | 57 / 293 ms |
  | 80 m (the preset) | 642-671 MiB | 0.127 m | 54 / 189 ms |
  | 70 m | 495-499 MiB | 0.127 m | **205 / 408 ms**: built in the callback |
  | 70 m, `local_map_update_distance: 5` | 613 MiB | 0.127 m | 66 / 288 ms |

  At 60 m (428 MiB) 13 scans were rejected: the crop no longer covered them.

- **`viz_downsample: true`** publishes `/initial_map` at `viz_voxel_leaf_size` (0.5 m).
  The publisher keeps the last map for late subscribers, so the full map is held a
  second time: 62 MiB less on Boreas.
  `pcl::VoxelGrid` cannot index a map whose box holds more than 2^31 voxels and publishes
  it unfiltered, with a warning on the console: a city needs a leaf of metres.
- **`publish_initial_map: false`** leaves `/initial_map` out, for a vehicle nobody watches
  in RViz.
- **The Istanbul city map** (18.7 million points, `istanbul_gtsam_smoother.yaml` with
  `use_gtsam_smoother: false` and the twist prediction, 150 m crops, 4 vCPUs), 45-60 s
  replays, one run each:

  | | CPU per scan | anonymous memory, steady | peak resident |
  | --- | --- | --- | --- |
  | full map at 32 bytes a point, every crop reads all of it (before 2026-12-23) | 69-82 ms | 916-927 MB | 1208 MB |
  | full map in tiles, 12 bytes a point | 34-39 ms | 560-574 MB | 1208 MB |
  | and `publish_initial_map: false`, `local_map_update_distance: 20` | 35 ms | 289 MB | 923 MB |

  A crop took 2.3 ms instead of 199 ms, and alignments to the two crops at 24 places of
  the map gave bit-identical poses. Sorting the map into tiles adds 1-2 s to loading it.
- **A coarser map costs accuracy.** At a 0.5 m leaf (1.07 million points) the peak fell
  to 452 MiB, but the RMSE rose from 0.127 to 0.187 m. At 0.8 m (415 000 points) the
  preset's score threshold rejected most scans and tracking stopped.
- **A component loaded into another container needs `MALLOC_ARENA_MAX=2`** in that
  container's environment; `lidar_localization_node` sets the limit itself.
- **The node frees a replaced target before it builds the next one** and returns the
  freed memory to the OS, so the table's peaks are from before that: with it the 80 m
  crop peaks at 525-539 MiB (613-652 MiB without, alternated in one session). Before it,
  the lowest resident memory of each lap also rose by 50-100 MB an hour; now it stays
  flat.

## Running on small computers

For a Jetson Orin Nano/NX or any small computer shared with perception and
navigation, on a legged robot (Unitree Go2/G1), a wheeled robot or a
vehicle. The knobs below are not specific to a platform, but where they hold is. Each
row is one change to a working configuration; CPU is CPU seconds per second of data,
with the localizer on two cores of a 4-vCPU Xeon (2.3 GHz). The Orin's cores are
slower for this code, so read the figures as a lower bound. Replays at 1x, each
alone; run-to-run noise is about 5% in CPU and 2% in RMSE
([benchmark.md](benchmark.md#low-resource-budget-go2-mid-360)).

| knob | legged, Go2 + MID-360, EIL_Stairs, with odometry | handheld MID-360, Koide, with odometry | vehicle, Velodyne HDL-32E, Boreas, no odometry |
| --- | --- | --- | --- |
| `voxel_leaf_size` coarser (0.25 to 0.5 m; 1.5 to 2.0 m) | 24.5 to 16.4 ms/scan, same RMSE (0.066 m); the largest saving | not measured alone | 83-87 to 67-79 ms/scan, p95 latency 85 to 55-73 ms, RMSE 0.132 to 0.135 m. Finer (1.0 m) costs 109 ms/scan and no accuracy |
| `ndt_num_threads` down to the cores it gets | no saving (24.5 to 26.7 ms/scan), same RMSE | not measured alone | no saving, latency worse: p95 85 to 105-120 ms (the preset's 8 threads on two cores did better than 2 or 1) |
| `ndt_max_iterations` 30 to 15 | 23.7 ms/scan, same RMSE; caps the slow scans | not measured alone | no saving (it converges well before 25), same RMSE |
| odometry seeding (`use_odom_tf_prediction`, `publish_bridge_pose_when_lost`) | what makes the coarse scan safe | what makes the coarse scan safe | not measured: no wheel odometry in the dataset |
| no pose timer (`enable_timer_publishing: false`) | 25.1 to 24.5 ms/scan | not measured alone | 77 against 83-87 ms/scan, but with the timer on and no odometry the poses between scans are extrapolated: RMSE 0.55 m |
| all of the preset's knobs together | 0.21 to 0.145 cores | 0.59 to 0.40 cores, RMSE 0.238 to 0.227 m | not applicable: see below |

What to take from it:

- **The scan voxel is the knob that scales.** CPU follows the number of points
  aligned. Start there, and stop when the score threshold begins to reject scans or
  the RMSE moves by more than about 10%: on Boreas 2.0 m held (0.135 m against
  0.132 m); `ndt_resolution` is a different knob and must not follow it (`2.0` took
  EIL_Stairs from 0.066 to 0.293 m).
- **Threads and iterations saved little on two cores.** On the legged and the vehicle
  replays neither cut the CPU per scan measurably, and on Boreas fewer threads raised
  the latency (1 thread: p95 148 ms; 2: 105-120 ms; the preset's 8: 84-88 ms). Their
  value in the Go2 preset is a cap on the slow scans and no more threads than cores;
  on a heavy-scan platform leave the preset's values and cut the voxel first.
- **Odometry is what makes a coarse scan safe**, on any robot. With a wheel, legged
  or LiDAR-inertial odometry (`use_odom_tf_prediction`, `publish_bridge_pose_when_lost`)
  every scan starts a few centimetres from its answer, and the NDT has little to
  decide. The seed needs only an `odom -> base_link` TF with its motion
  held across dropped scans; a wheeled robot's wheel odometry has not been tested
  here.
- **It is unsafe without odometry.** The localizer then seeds from its own motion
  model and the coarse scan locks onto structure that repeats: the 0.5 m scan took
  EIL_Stairs 1.5 m up to the wrong stair level for seconds with a good fitness, and
  two threads, 15 iterations and a 20-scan IMU window lost the robot 13 m off
  ([benchmark.md](benchmark.md#eil_stairs-without-odometry)). Without odometry keep
  the unreduced preset, or accept only the Boreas-style cut (a moderately coarser
  voxel on a platform with plenty of structure per scan).
- **The pose timer** (`enable_timer_publishing`) publishes `map -> odom` between
  scans at `pose_publish_frequency`. It costs little (0.6 ms/scan), but without
  odometry it extrapolates the pose, and a fast vehicle's error rises with it. Leave it
  off when odometry carries the pose between scans, as in the preset.
  If you keep it on with `enable_map_odom_tf` (Nav2 wants `map -> odom` at a steady
  rate), set `map_odom_tf_timer_only: true` so the timer is the edge's only writer
  ([frame_contract.md](frame_contract.md#mode-b-map---odom-with-external-odom---base_link)).
  If Nav2's controller then waits on the `map -> odom` lookup each cycle (missed control
  rates while the pose barely changes), add `map_odom_tf_lead_s` of one timer period.
- **Check the IMU unit** (`imu_accel_scale`) before judging any of this:
  `livox_ros_driver2` publishes the acceleration in g (`9.80665`), most other drivers
  in m/s^2 (`1.0`). A wrong value costs more than any knob saves
  ([benchmark.md](benchmark.md#imu-acceleration-units)).
- **Memory** is set by the map, not by these knobs: see the previous section. A coarser
  map costs accuracy.

For a road vehicle with a twist, [`vehicle_edge.launch.py`](edge_vehicle.md) collects the
settings of this and the previous section together with the recovery.
`param/mid360_legged_low_resource.yaml` collects the knobs for a Go2-class robot with
odometry ([measured](mid360_legged_jetson.md#low-resource-preset)); for another
platform copy its parameter file and change only the rows above that held for you,
one at a time, against a replay with ground truth
([benchmark.md](benchmark.md#boreas-with-the-small-computer-knobs) has the Boreas
commands).

## Symptom: NDT Does Not Correct the Pose on a Large Map

Without a crop, the NDT voxel grid spans the bounding box of the whole map, and NDT
indexes it with int32. A city-scale map needs more cells than that: the Autoware
Istanbul map (15.2 x 12.7 km, 284 m of height) needs 5.5e10 at `ndt_resolution: 1.0`.
The target is then left empty (PCL prints `Leaf size is too small for the input
dataset. Integer indices would overflow.`), and NDT returns its initial guess: the
pose follows only the twist or odometry seed, `correction_translation_m` in
`/alignment_status` stays near zero, and the error grows with the distance driven.
The localizer logs an error with the map's extent when it builds such a grid; the
NDT initializer of the GICP backends, which takes the full map, is checked too.

- set `enable_local_map_crop: true` with a `local_map_update_distance` (previous
  section); the crop's grid covers only the radius
- a coarser `ndt_resolution` needs fewer cells (Istanbul fits from 3 m) but matches
  less precisely

## Symptom: Pose Jumps Along a Corridor-Like Axis

In scenes that constrain one horizontal axis weakly (long rooms, corridors) a scan with
unmapped structure can make NDT slide by meters in one update while the fitness still
looks good; previous-delta prediction then extrapolates the jump.

- feed a motion prior (`use_twist_prediction` with wheel/leg odometry twist)
- enable `enable_seed_correction_guard` to reject results that land more than
  `seed_correction_guard_translation_m` (default `0.5`) / `seed_correction_guard_yaw_deg`
  (default `15`) from the seed. The guard is inactive for the first
  `seed_correction_guard_warmup_accepts` (default `5`) accepts after an initial pose and
  releases after `seed_correction_guard_release_rejections` (default `10`) consecutive
  rejects so a drifted seed can re-lock. Only use it with a seed you trust per scan.
  `seed_correction_guard_exact_start_translation_m` (default `0`, off; quickstart
  configs `0.1`) ends that warmup at once when the first accept after an initial pose
  corrected it by at most this much, so a known-good initial pose is held from the next scan
  ([experiments/post_init_jump](../experiments/post_init_jump/README.md)).
- if a right global fix is pulled metres away by the first scans after it (a legged
  robot stepping down or turning hard right after the fix, so those scans register
  badly), set `seed_correction_guard_trusted_start_position_std_m` (default `0`, off;
  quickstart: `--trusted-global-start-std-m 0.1`, only with odometry prediction, which
  also makes the startup publish each NDT-refined global fix that odometry moved from
  its scan to now with that position standard deviation, `global_pose_position_std_m`).
  An `/initialpose` whose covariance claims at most that horizontal standard deviation
  is trusted: when the first scan after it is seeded from odometry, the guards hold
  from that scan instead of waiting for the warmup. RViz's 2D Pose Estimate (0.5 m),
  the recovery supervisor's resets, saved poses (the localizer's covariance floor is
  0.2 m) and fixes the startup could not move by odometry are not trusted and keep the
  warmup. The startup moves the fix to now with the odometry's roll and pitch, so a
  sensor that tilted since the query scan does not start tilted. A trusted fix that is in fact off is corrected only at
  the guards' release (30 rejections, about 3 s at 10 Hz)
  ([benchmark.md](benchmark.md#eil_stairs--eil_box-a-right-start-pulled-onto-the-turned-room-and-the-fix)).
- with odometry prediction, the warmup also starts over when two scans seeded by the
  odometry are more than 1 s apart: the odometry may have stalled or jumped in between.
  The node then logs `odometry seed gap of ... s (the localizer waited ... s for this
  scan): the seed correction guards warm up again`. A gap the localizer makes itself
  does not count. When one scan takes it 1-2 s to align (among people or vehicles the
  map lacks), it drops the scans that come in meanwhile and takes the next one at once;
  the odometry has no gap there. Only a wait of more than 1 s for the scan, or a scan in
  between without an odometry seed, restarts the warmup. Before this, a slow scan in a
  crowd disarmed the guards, and the dragged alignments after it (0.4-2.7 m each) kept
  them disarmed until the track was lost
  ([benchmark.md](benchmark.md#re-measured-with-the-quickstart-defaults-of-2026-11-29)).
  If the scans themselves stall for 1-2 s while a lidar-inertial odometry carries on
  (a handheld sensor swung fast among people, an overloaded machine) and the log shows
  such restarts followed by large accepted corrections, the opt-in
  `seed_correction_guard_odometry_gap_sec` (default 1; quickstart
  `--seed-correction-odometry-gap-sec 2.5`) raises both limits: the guards hold through
  shorter gaps, and an odometry that jumps within one is corrected only at their release
  ([benchmark.md](benchmark.md#crowd-losses-in-the-swing-the-guards-warmup-after-a-stall-2026-12-12)).
- with external odometry, also enable `enable_seed_correction_window_guard` (quickstart:
  `--seed-correction-window-sec 2`) when the slide happens over several scans, each one
  within the guard: it rejects a scan when the corrections accepted within
  `seed_correction_window_guard_sec` plus its own move the pose more than
  `seed_correction_window_guard_translation_m` (horizontally) away from the prediction.
  It shares the guard's warmup and release and reports
  `seed_correction_window_guard_rejected`
  ([benchmark.md](benchmark.md#why-tracking-slid-along-the-room-and-the-fix)).
- if the pose jumps metres right after a long run of guard rejections (the release took
  an aliased answer), set `seed_correction_guard_release_agreement_scans` (quickstart:
  comes with `--seed-correction-window-sec`, 10): the release then accepts only an answer
  whose correction agrees with each of that many recent rejected ones
  (`seed_correction_guard_release_agreement_translation_m`, `_yaw_deg`) and otherwise
  keeps holding the odometry, reporting `seed_correction_guard_release_disagreed`
  ([benchmark.md](benchmark.md#why-a-release-locked-onto-an-aliased-answer-and-the-fix)).
  If that hold lasts while the answers are right but scatter (among people: tenths of a
  metre, a few degrees, the odd one 7-10 degrees off), or while `map -> odom` is turned
  so the right corrections grow with the distance walked, the opt-in
  `seed_correction_guard_release_agreement_min_scans` (e.g. 8: a majority of the 10) and
  `seed_correction_guard_release_agreement_rigid` (compare them as rigid corrections
  moved to the current seed) let it go (quickstart:
  `--seed-correction-release-agreement-min-scans 8 --seed-correction-release-agreement-rigid`;
  [benchmark.md](benchmark.md#a-robust-release-agreement-2026-12-10)). A hold whose
  scans also fit badly (fitness over the threshold) is a lost track, not a
  disagreement: no agreement rule releases it.
- with a sparse scan (a LIO front end's voxel-thinned cloud) and `NDT_OMP`, try
  `ndt_neighbor_search_method: KDTREE` before the guards. The default `DIRECT7` scores a
  point only against its own voxel and the 6 next to it, so with few points per voxel
  the walls barely pull and the pose can drift along the corridor; `KDTREE` searches all
  voxel centroids within the resolution. In one replay of a sparse cloud `DIRECT7` slid to
  51.7 m of error and `KDTREE` stayed under 0.6 m, at an alignment p50 of 6 ms.
  `KDTREE` gives the same result on one thread or several (test `ndt_neighbor_search`).
  `DIRECT1` (own voxel only) is the cheapest but needs a close seed: from 0.3 m off it
  ended 1 m away in that test.
- in a long corridor or a tunnel, where the walls pin nothing along it and the pose
  slides along it in small steps every guard lets through, set
  `enable_degeneracy_remapping` (NDT_OMP only, default off): when the Hessian is weakest
  along a horizontal translation, with less than `degeneracy_remapping_weak_ratio` (0.05)
  of its strongest eigenvalue, the correction along that direction is dropped and the
  pose keeps the prediction's position along the corridor. The prediction (odometry, the
  IMU or the previous motion) then carries the pose along it until the walls end.
  The trigger can also fire where the scan does pin that direction: the ratio mixes
  translation and rotation eigenvalues, so far points make it small. A user's replay of
  Koide (#412) found it firing on 40 % of `indoor_hard_01`'s scans (NDT 0.5 m) and 81 % of
  `outdoor_hard_01a`'s (NDT 1.0 m; 36 % at 0.5 m), counting only scans on the map, and
  most of those outdoor scans corrected a 0.3 m offset along the dropped direction. With
  an exact odometry seed this costs little, but an odometry that reads a few percent long
  then carries its error along the dropped direction: on `outdoor_hard_01a` (inlier gate
  0.2 m / 0.6), 5 % long went from 0.12 to 4.92 m RMSE and 10 % long from 0.19 to 9.82 m,
  over the 188 s before the drive leaves the map. Turn it on only with an odometry whose
  scale you trust.
  `degeneracy_remapping_min_horizontal_constraint` (e.g. `0.02`) does the same by the
  map's surfaces under the scan, along every horizontal direction fewer than that share
  of the scan's points face: also on open ground (a field, a car park), where NDT's
  cells pin a scan of bare ground to their lattice and the Hessian looks well
  constrained.

- if the pose stays 0.3-0.8 m off for seconds after a run of degraded scans while
  `seed_correction_guard_rejected` keeps rejecting corrections of about that size back,
  set `seed_correction_guard_agreement_release_scans` (quickstart: 4 by default with
  odometry prediction; `--seed-correction-agreement-release-scans 0` turns it off): the
  guard then accepts a correction whose horizontal part is beyond its limit when it
  agrees with each of the last N - 1 rejected ones
  (`seed_correction_guard_agreement_release_translation_m` 0.15 m, `_yaw_deg` 2 degrees,
  none older than `_window_sec` 1 s) and, added to the corrections accepted within
  `_drift_sec` (5 s), leaves at most `_drift_tolerance_m` (0.25 m): it undoes what the
  accepted scans slid. It reports `seed_correction_guard_agreement_released`. It does
  not release toward an offset the odometry made (a jump, or drift while the guards
  held), which looks like an alias from inside the gate; those still wait for the
  guards' release
  ([benchmark.md](benchmark.md#releasing-toward-the-odometry-the-agreement-release)).
- if the pose stays off by about the size of a jump of the odometry (the odometry's own
  pose stepped 0.3 m or more between two scans) while `seed_correction_guard_rejected`
  keeps rejecting the corrections back, check
  `seed_correction_guard_odometry_jump_release_m`: quickstart sets 0.3 with odometry
  prediction and the agreement release (`--seed-correction-odometry-jump-release-m 0`
  turns it off), and the node parameter is 0 otherwise (it needs the agreement release
  on). Re-run live with its detector as committed, every release was right. But Koide 02b went more than 2 m off at 120-155 s
  more often with it (6 of 20 clean runs against 1 of 24). It never acted in those
  runs; those losses came from tilted registrations (next item). The odometry-seeded scans are then watched for a
  jump: the seed's motion since the previous scan differs from what the velocity of the
  scans before predicts by at least that much (half of it on one scan and the rest on
  the next counts too). A correction beyond the guard is accepted when it agrees with
  each of the last N - 1 rejected ones (the agreement release's test) and, added to the
  jumps within `_window_sec` (5 s) and the corrections accepted since, leaves at most
  `_tolerance_m` (0.2 m). It reports `seed_correction_guard_odometry_jump_released`. A
  drift of the odometry, or a jump spread over more than two of its updates, is not a
  jump; those still wait for the guards' release
  ([benchmark.md](benchmark.md#releasing-toward-an-odometry-jump-the-odometry-jump-release)).
- if the published height drifts away (metres) while the odometry carries the pose
  and `seed_correction_guard_rejected` / `_release_disagreed` reject corrections that
  grow as the robot moves, an accepted registration probably tilted `map -> odom`
  (a fast-turning sensor without deskew, a smeared scan): the tilt turns the distance
  travelled into a height error. `seed_correction_guard_tilt_deg` (quickstart: 5 with
  odometry prediction, `--seed-correction-tilt-deg 0` turns it off; node default 0)
  keeps the vertical of `map -> odom` within that many degrees of where it was when the
  guards first warmed up, through odometry seed gaps; it reports
  `seed_correction_tilt_guard_rejected` and gives way at the guards' release
  ([benchmark.md](benchmark.md#the-115-130-s-rejection-streak-on-outdoor_hard_02b-2026-11-30)).

## Symptom: Tracking Does Not Recover After Leaving the Map With External Odometry

With `enable_map_odom_tf: true` and `use_odom_tf_prediction: true`, an external
LiDAR-inertial odometry carries the pose while scans do not match the map, for example
outside the mapped area. The bridged pose drifts with that odometry. If the drift exceeds
the NDT convergence basin (a few metres) by the time the sensor is back in mapped space,
every scan keeps being rejected, and `/alignment_status` stays at `bad_match`.

Enable the opt-in local re-acquisition:

```yaml
enable_local_reacquisition: true
local_reacquisition_occupancy_yaml: /path/to/map.yaml   # 2D occupancy grid of the same map (see below)
# optional
local_reacquisition_min_rejections: 10          # rejected scans before searching
local_reacquisition_attempt_interval_scans: 10  # scans between searches
local_reacquisition_search_radius_m: 15.0       # square window around the bridged pose
local_reacquisition_yaw_window_deg: 20.0        # heading tolerance around the bridged pose
local_reacquisition_max_candidates: 6           # candidates refined with NDT per search
```

How it works:
1. A search runs only while the seed comes from the odometry bridge.
2. 2D branch-and-bound searches the occupancy grid inside the window around the bridged pose, only over headings within the yaw window of the bridged heading.
3. The best candidates are refined with the normal registration, against the local map already cropped around the bridged pose.
4. The best one is proposed only if it is below `score_threshold` and no candidate that refined to a different place (more than 2 m away) fits within 1.2× of it.
5. The proposal only seeds the next scan. It becomes the new `map -> odom` only if that scan passes the normal measurement gate. Otherwise it is discarded.

Searches run inside the scan callback, so they run only during rejection streaks. On the Koide `outdoor_hard_02b` replay before v1.5.0 (build type not recorded; the candidates are refined with the registration backend) a search took 1.2 s on average (2.1 s at most), and the longest output gap while lost was 1.8 s (1.2–1.5 s with the feature off). The occupancy YAML must use an unrotated origin and a binary PGM image. Without an occupancy map or odometry bridge, the feature stays disabled and logs a warning.

Build the grid from the same 3D map:

```bash
ros2 run lidar_localization_ros2 generate_occupancy_map_from_pcd \
  --pcd /path/to/map.pcd --output-dir maps --map-name site
# optional: --reference-csv route.csv crops around a driven route (position_x/y/z columns)
# and classifies cells relative to its median height, which keeps canopy out of the grid
```

For a road vehicle and a city map, [build it from 2 to 5 m above the ground](edge_vehicle.md#what-it-needs).

### Height drifts while bridging on odometry

`map -> odom` is frozen from the last accepted registration. If that registration was
tilted, every bridged pose inherits the tilt, and the height error grows with the
distance travelled outside the map. On the held-out Koide `outdoor_hard_01a`, a roll
error of up to 16 deg at the last accepts produced a 9.5 m height error over a 165 s
bridge. The horizontal error stayed below 1.1 m.

When the odometry is a gravity-aligned inertial front end, set `level_map_to_odom: true`.
`map -> odom` then keeps only its yaw, and bridged roll/pitch come from the odometry.
Measured on Koide with RKO-LIO odometry from the handheld MID-360 profile (0.5x
deterministic replay):

| Sequence | Off | On |
| --- | --- | --- |
| `outdoor_hard_01a` | 3.72 m RMSE (max 9.87 m) | 0.67 m (max 1.84 m) |
| `outdoor_hard_02b` | 0.26 m (p95 0.66 m) | 0.35 m (p95 0.97 m) |

Leave it off when the odometry's own roll/pitch drifts. With the older outdoor RKO-LIO
settings, which have no gravity alignment, it raised `outdoor_hard_02b` from 0.37 m to
1.46 m.

With a planar odometry (a 2D EKF on wheels and IMU yaw, roll = pitch = 0 in
`odom -> base_link`), the levelled `map -> odom` seeds every scan level, even on a ramp.
Set `level_map_to_odom_tf_only: true` together with `level_map_to_odom: true`: only the
`map -> odom` sent to `/tf` is levelled; the anchor used for the odometry seed,
`odom_bridge_pose`, the bridged `/pcl_pose` and local re-acquisition keeps the
registered roll/pitch. Without `level_map_to_odom` it has no effect. For such an odometry
also leave `seed_correction_guard_tilt_deg` at 0 (see `seed_correction_tilt_guard_rejected`).

A user replayed an 80-minute outdoor drive of their robot (real lidar, IMU and wheel
odometry, a planar `robot_localization` EKF; NDT_OMP, `use_odom_tf_prediction`, a
20 Hz timer with `map_odom_tf_timer_only`) twice on main, each scan classed by the
tilt of its registered pose (kerbs, cross-slopes and short grades up to 9-11 deg). The
seed tilt error is the roll/pitch difference between the seed and the registered pose
(#385; a private recording, one replay per setting):

| registered tilt | setting | scans | rejected | seed tilt error p50 / p90 / max | alignment p50 / p99 | iterations p50 / p90 |
| --- | --- | --- | --- | --- | --- | --- |
| < 1 deg | `level_map_to_odom` | 31451 | 30 | 0.56 / 0.90 / 1.00 deg | 13.6 / 45.6 ms | 2 / 4 |
| < 1 deg | + `level_map_to_odom_tf_only` | 24882 | 0 | 0.00 / 0.01 / 1.56 deg | 11.3 / 34.3 ms | 2 / 2 |
| > 3 deg | `level_map_to_odom` | 928 | 4 | 3.93 / 7.54 / 11.22 deg | 43.6 / 188.3 ms | 9 / 23 |
| > 3 deg | + `level_map_to_odom_tf_only` | 1365 | 0 | 0.01 / 0.08 / 2.99 deg | 11.8 / 136.7 ms | 2 / 6 |

With the full levelling the seed carries the terrain's tilt into registration, which
then needs about 4x the iterations and time on tilted ground; with `tf_only` tilted
scans cost about what flat ones do, although the p99 on tilted ground stays higher. The
class sizes differ because each run is classed by its own registered poses.

### The pose stays wrong after the odometry front end restarted

With `enable_map_odom_tf` and odometry seeding, `map -> base_link` is the frozen
accepted `map -> odom` times the live `odom -> base_link`. When the front end restarts
(a LIO node crash and respawn), `odom -> base_link` starts again near identity at a new
origin, so the bridged pose is where the robot was when the front end last started. NDT
cannot converge from a seed metres away, the anchor is never replaced, and the wrong
pose persists with fresh stamps (#384).
`seed_correction_guard_odometry_jump_release_m` does not cover this: it releases a
correction once a registration finds it.

Set `odom_discontinuity_min_jump_m` (default 0, off; 0.5 is a reasonable value). When
`odom -> base_link` moves by more than that between two samples, faster than
`odom_discontinuity_max_speed_mps` (default 3.0) can explain, the node logs

```text
odom -> base_link jumped by 41.98 m in 2.00 s (...): the odometry restarted? Dropping the
frozen map -> odom anchor; the next registration re-anchors
```

and drops the frozen anchor: `odom_bridge_pose` and the bridged `/pcl_pose` stop instead
of reporting a confident wrong pose, and the next scan is seeded from the previous
accepted pose (plus the previous delta or twist, as configured) instead of the odometry.
The next accepted registration re-anchors, and the seed correction guards warm up again.
A restart that leaves the robot within `max_speed_mps` x the restart time of the old
origin is not detected; raise `max_speed_mps` only as far as the platform cannot move.

Such a restart near the old origin is caught by where the odometry comes back instead.
Set `odom_restart_min_gap_s` (default 0, off) to enable a second trigger with the same
action: after more than `odom_restart_min_gap_s` without a new `odom -> base_link`
sample, the next sample is within `odom_restart_origin_radius_m` (default 2.0) and
`odom_restart_origin_yaw_deg` (default 45) of the identity, and it differs from the
last sample before the gap by more than `odom_restart_min_jump_m` (default 1.0, in x/y)
or `odom_restart_min_jump_yaw_deg` (default 20). The node then logs "came back near the
identity ... after ... s without samples" and drops the anchor. The yaw check matters:
a restart in place changes the heading at ordinary turning rates, so no rate limit can
separate it from a real turn.

Starting values from private recordings (one robot, a planar `robot_localization` EKF
for `odom -> base_link`; the EKF process killed and started again 1 s later, so the
localizer saw a gap of 2.4-4.9 s). The node was replayed with each setting; "back" means
within 0.3 m and 3 deg of the same replay without restarts:

| | restart near the old origin, outdoor (2.5 m, 159 deg) | restart near the old origin, indoor (0.4-1.1 m, 31-56 deg) | replays without restarts (380 s indoor, 80 min outdoor) |
|---|---|---|---|
| without the trigger (jump check on or off) | not detected; 35 m / 158 deg off, never back | not detected; 2 of 4 replays never back | no fire |
| near-identity trigger (`odom_restart_min_gap_s: 1.0`) | detected in 2 of 2; back after 4.1-4.4 s | detected in 9 of 10; of those, 5 back within 7 s, 3 after about 27 s, 1 never | no fire |

The first sample after the gap was within 0.9 m of the identity every time, but up to 36
deg from it in yaw: when the odometry restarts during a turn, it has integrated part of
the turn by the time its first transform is published. Hence the default of 45 deg (the
one miss above was with 10 deg). Indoors, in a corridor that constrains the position
poorly along its length, the registration after the anchor drop sometimes converged on
a wrong pose; the trigger makes the restart visible and lets the localizer re-anchor, it
cannot make that registration right.

The trigger judges only the newest `odom -> base_link` sample: a lookup at a scan stamp
inside the gap interpolates between the old and the new origin and hides both.

The false-positive case is an odometry that stalls for longer than
`odom_restart_min_gap_s` and then resumes near its own origin, more than
`odom_restart_min_jump_m` or `odom_restart_min_jump_yaw_deg` away from where it stopped:
that fires too and drops a good anchor. A node replay of the indoor drive froze the EKF
that owns `odom -> base_link` (SIGSTOP, then SIGCONT) at 91 s, as the robot left its
odometry origin at about 0.1 m/s:

| freeze | jump when it resumed | trigger |
|---|---|---|
| 3 s | 0.29 m | no fire |
| 5 s | 0.48 m | no fire |
| 8 s | 0.78 m | no fire |
| 12 s | 1.14 m, 1.3 m from the origin | fired |

The false fire cost one re-anchor. Against the same run with the trigger off, the pose
was back within 0.3 m and 3 deg 0.2 s after the odometry resumed (largest difference
0.93 m), and no sample was off by more than 1 m or 10 deg. A stall long enough to fire
leaves the robot dead-reckoning on a frozen `odom -> base_link` for that long anyway,
which the runtime health watchdog reports (`odom tf`, `odom input`).

### Pose jumps while the sensor is covered

A handheld sensor covered by a hand or the body still delivers a few dozen points. NDT can
converge on them with a low fitness, yet on almost no geometry. On Koide
`outdoor_kidnap_b`, scans with 6-56 points after filtering were accepted with corrections
of up to 2 m and 21 deg, and left a 9 m error. Set `min_registration_points` (default 0,
off) to skip such scans like empty ones (`filtered_scan_too_sparse`); prediction or the
odometry bridge carries the pose instead.

| Sequence (0.5x replay, RKO-LIO odometry) | Off | `min_registration_points: 100` |
| --- | --- | --- |
| `outdoor_kidnap_b`, 30-35 s | 9 m median error | 0 m |
| `outdoor_kidnap_b`, whole run | 117 m median | 107 m (the odometry drifts 30 m while covered) |
| `outdoor_hard_02b` | 0.254 m RMSE | 0.260 m (3 scans skipped) |

### A recovery reset lands far away after the odometry stalled

The reinitialization supervisor resets on one G2 answer, without waiting for a second
that agrees after odometry, when the odom TF had a gap of more than 2 s in the last
120 s: a sensor carried while covered must be able to recover. A LIO front end that is
starved of CPU (for example while G2 searches) also stops for a few seconds, and then
an aliased answer could reset a pose that the odometry held right. The supervisor now
waives the second answer only for an answer the gaps can explain: within
`odometry_dropout_max_speed_mps` (5 m/s) over the gaps, plus the bridged motion
between and after them, plus 2 m, of the bridged pose before the first gap. A farther
one logs

```text
odometry dropped out within 120 s, but the answer is 83 m from the bridged pose before
the gap, beyond the 52 m the gaps (at 5.0 m/s) and the bridged motion since can explain;
waiting for a second G2 answer
```

and waits for a second answer. On a platform faster than 5 m/s through long gaps
(a vehicle), raise it on the supervisor node; 0 restores the unbounded waiver. When
the localizer anchors a reset through the odom TF at the answer's scan stamp, the
supervisor no longer also extrapolates it by its seed motion compensation, which
counted that motion twice
([benchmark](benchmark.md#a-reinitialization-reset-to-a-candidate-28-m-away-2026-11-30)).

## Symptom: Map Not Visible in RViz (#43, #48)

Two different map paths exist:

| Source | Topic / param | When it appears |
| --- | --- | --- |
| PCD/PLY file | `map_path` + `use_pcd_map:=true` | after node loads file; also publishes `/initial_map` |
| External map server | `/map` subscription | when another node publishes the map |

RViz tips:

- set **Fixed Frame** to `map`
- add **PointCloud2** display on `/initial_map` or `/map` depending on your launch
- live localization cloud is separate from the static map topic

If the map displays but localization fails, the issue is usually initial pose or
scan frame mismatch, not map publishing.

## Maps Far From the Origin (MGRS, UTM) (#68)

Map points and poses are float32, so precision depends on how far the map is from
the origin:

| Map coordinates | float32 spacing | Effect on the pose |
| --- | --- | --- |
| up to 100 km (an Autoware MGRS grid map) | 7.8 mm or less | at most 7.8 mm; use the map as it is |
| millions of m (UTM easting/northing) | 0.25-0.5 m | up to 0.18 m; the map file already rounds points to this spacing |

The numbers come from a synthetic check that shifts one scene and its scans and
compares the NDT results
([experiments/large_map_coordinates](../experiments/large_map_coordinates/README.md)).
The localizer logs a warning when a loaded map reaches 131 km (2^17 m) from the
origin.

- **MGRS maps**: no change is needed. RViz starts its view at the origin, so the
  map is out of sight: move the view to the map (**Views** panel, *Focal Point*),
  or publish a static TF from `map` to a frame at the map's center and set the
  view's *Target Frame* to it.
- **UTM or other large coordinates**: shift the map near the origin when exporting it
  (subtract a fixed offset, for example the first pose or a rounded map center), and
  keep the offset to convert `/pcl_pose` back. Shifting the float32 file afterwards
  does not restore the precision it lost when it was written.

## Symptom: Pose Looks Offset From Reality (#44, #75)

See the full map-alignment guide in [map_alignment.md](map_alignment.md).

Separate these cases:

1. **Consistent offset** (always wrong by ~same translation/rotation)
   - map build frame vs localization frame mismatch
   - initial pose yaw error
   - check map origin and `/initialpose` seed
2. **Drift over time**
   - tuning / environment issue; see public benchmark limits in [benchmarking.md](dev/benchmarking.md)
   - Istanbul public replay can show late-run drift even when early error is `< 0.1 m`
   - public preset enables `recovery_retry_from_last_pose` (`r3`, `gap<=1 s`, `seed<=15 m`); inspect
     `recovery_retry_from_last_pose_recovered` and late-run `seed_translation_since_accept_m`
3. **Jumps after rejects**
   - inspect `/alignment_status` reject streak before the jump

Collect before filing an issue:

- map format and `map_path`
- `/initialpose` used
- 3–5 `/alignment_status` samples around failure
- `ros2 run tf2_ros tf2_echo map base_link`

## Pose Covariance Questions (#72)

`/pcl_pose` publishes `geometry_msgs/msg/PoseWithCovarianceStamped`. Semantics
are documented in [pose_covariance.md](pose_covariance.md).

Short version:

- the default `error_floor` mode is calibrated against ground truth on public
  datasets (per-axis 2σ coverage ≥ 96 % on the calibration runs) and is usable
  for EKF fusion, with documented limits
- it still cannot bound systematically biased degenerate matches; gate fusion
  inputs with `/alignment_status` `failure_category` as well
- the legacy v1.1 heuristic remains available as
  `pose_covariance_mode: fitness_scaled`

## Sensor-Specific Notes

| Sensor / setup | Check |
| --- | --- |
| Livox MID-360 | [mid360_legged_jetson.md](mid360_legged_jetson.md), `check_lidar_localization_bringup.py --profile mid360` |
| Depth camera indoors (Azure Kinect) | narrow field of view, short range: a cloud that sees one wall or what the map lacks still converges. Turn on the inlier gate with a distance that suits the dense map (`inlier_ratio_distance_m: 0.2`, `min_inlier_ratio: 0.6` on Koide `indoor_hard_01`), and in corridors solution remapping ([Pose Jumps Along a Corridor-Like Axis](#symptom-pose-jumps-along-a-corridor-like-axis)) |
| Ouster / Velodyne / RoboSense | set `cloud_topic` and lidar `frame_id` in launch YAML |
| Nav2 full stack | need 3D map + 2D `map_yaml` + `odom -> base_link`; see README Nav2 section |

## Crash / TF Issues (Sprint 1 fixes)

| Symptom | Doc |
| --- | --- |
| RViz "No map frame" / 2D pose crash | [frame_contract.md](frame_contract.md) — TF now published on `/initialpose` |
| `use_odom:=true` crash at startup | set `/initialpose` before odom integrates; use current `main` |
| Strange odom TF tree | pick Mode A (`map->base_link`) or Mode B (`map->odom` + external odom) |

## Still Stuck?

1. reproduce the [README run](readme-media.md) to verify your environment can
   produce a known-good path.

2. open a GitHub issue with:
   - ROS distro
   - launch command
   - `/alignment_status` message and key values
   - whether `map_received` and `initialpose_received` are `true`
