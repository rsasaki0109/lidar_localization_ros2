# Changelog

## Unreleased

**Upgrading:** with an automatic reset, the safety gate now stays shut until the supervisor has verified
it, and after a start until scans matched the map for 1 s. `stop_on_unverified_reset:=false` and
`stop_until_localized:=false` give the earlier behaviour; a robot that must drive through the gate to get
localized needs the second. If the supervisor gives up, set the pose by hand. A publisher of `/initialpose`
must be reliable, as RViz, Nav2 and the default QoS are.

- **The safety gate no longer opens at a wrong pose after the LiDAR was covered.** On the public Koide
  recording `outdoor_kidnap_a` (a handheld LiDAR covered three times and carried on) the gate opened
  several times, for up to 9 s, with the pose more than 50 m off. Four causes:
  - A few scans can pass at a wrong pose, and one ended the `localization` ERROR. It now ends after scans
    were accepted for 1 s without a rejected one (new `health_localization_recover_sec`; 0 = as before).
  - While every scan failed, the ERROR turned into a WARN after `health_localization_warn_sec`. It stays.
  - A reset the supervisor had not verified opened the gate unless `hold_until_reset_verified` was set.
    The new `stop_on_unverified_reset` (default true) stops the robot whenever a supervisor reports one.
  - After an odometry dropout the localizer could match scans at a wrong place before the supervisor had
    published any reset, and nothing checked that. The supervisor now checks it like a reset. It also
    searches again when the sensor is covered right after a confirmed recovery; it used to wait.
- **A distant look-alike no longer wins because the right place is missing from the G2 answer.** With
  `near_search_radius_m`, a map-wide answer outside the area around the last trusted pose is compared
  with what fits there. In one Boreas replay a place 1.3 km off had been used although the right one,
  near the trusted pose, fitted better.
- **quickstart finds the place again on that recording.** Three replays with the defaults of `quickstart.py`,
  RKO-LIO and the gate: two recovered from all three covers, with the gate open again 17-26 s after
  uncovering. The third recovered from the first cover, was right again 27 s after the second, too late for
  the gate to open before the next cover, and did not find the place after that. The gate was never open
  with the pose more than 2 m off. Before, the pose did not come back after the second and third cover. The
  new defaults:
  - The generated grid was 93 % occupied under the trees, so any scan matched anywhere. Above 80 % the
    search now also looks in a grid of the points 2-5 m above the ground, if fewer cells are occupied there
    (new `g2_second_occupancy_yaml`; docs/quickstart.md). Such a search takes about twice as long. Cached
    grids are generated again.
  - New G2 option `ndt_scan_retry_range` (`g2_ndt_scan_retry_range`; quickstart 30 m, elsewhere off):
    when no candidate fits clearly best, only the scan points within this range count. A map that ends closer than
    the LiDAR sees made the right place fit badly.
  - The search also looks within 100 m of the last trusted pose (`g2_near_search_radius_m`).
- **The safety gate waits for the first match with the map.** It opened right after the start although
  no scan had matched yet: with no initial pose at all, and for 1.5 s with one 3.5 m off (Istanbul, with
  `vehicle_edge.yaml`; up to 5 s with the default times). It now stays shut until scans matched the map for
  `health_localization_recover_sec` (1 s) once (new gate parameter `stop_until_localized`, default true). The
  localizer reports it as `confirmed_since_start` in its `localization` diagnostics.
  Replayed once each, it opened 2.1 s after the first scan at three places started right (0.1-0.3 s before).
- **An initial pose no longer gets lost on the way.** The localizer subscribed to `/initialpose` with the
  system default QoS, which is best effort in Fast DDS, so next to large clouds on a busy machine a pose set
  by RViz or an operator could vanish without a message. It is reliable now. With 1.3 MB clouds and a busy
  CPU 13 of 25 poses got lost before and 0 of 50 after; a resent one took up to 3 s. In recorded Boreas
  replays 23 of 373 wrong poses had not arrived; docs/edge_vehicle.md corrects the counts of 1.16.0.
- **quickstart starts at a wrong place less often.** The global search answers with the pose NDT registered
  instead of the raw search cell, which can be 1-2 m off (`--no-refine-global-candidates` for the earlier
  behaviour). Computed from every scan with the ground truth as odometry, starts more than 1 m off fell from
  42 to 0 of 561 indoors (Go2) and from 35 to 0 of 217 outdoors (Koide `outdoor_hard_02b`), together with the
  second grid (docs/benchmark.md). Also, a view with a similar place 1-2 m away is no longer confirmed by an
  earlier view that agrees only within 2 m.
- **`quickstart.launch.py` takes the search settings it silently ignored**, such as `g2_near_search_radius_m`,
  `g2_max_range_m`, `g2_ndt_scan_max_range`, the thread counts and `supervisor_seed_refined_pose`, and warns
  about any `g2_` or `supervisor_` argument it does not have.
- **quickstart deskews with the gyro** when the cloud has point times and TF links the IMU to the base
  (`continuous_time_deskew_mode: imu_pose_history`; `--no-gyro-deskew` for the earlier behaviour). The
  `mid360` profile keeps its IMU preintegration and deskew.
- **`relative_motion` deskew uses the motion of one sweep.** It applied everything the IMU had integrated
  since the last accepted scan, so after rejected scans a sweep was bent by several sweeps of motion. Right
  after an accepted scan, the dual queue (the default) has nothing integrated: the scan was left as it was
  but reported as deskewed. The status is now `continuous_time_deskew_nothing_integrated`, a warning in the
  bringup check. Use `imu_pose_history` to deskew scans in normal tracking (docs/imu_estimation.md).
- New `continuous_time_deskew_use_twist` (default false): `imu_pose_history` also shifts each point by the
  speed on `/twist`. Without a sample newer than `max_twist_prediction_dt` only the turn is used.
- **Poses with a number like `-8.7e-05` work on the command line**, for example in `quickstart.py
  --initial-pose`, as copied from a topic. They were refused ("expected 7 arguments").
- `map_diff_object_detector.py` finds more people in a crowd and reports fewer false movers.
  People side by side get a box each, a track counts as moving only when its speed is well over
  its standard error, places the map does not cover no longer turn into movers, and fast vehicles
  are tracked whole. Live on Koide with 150 simulated people: recall 61-64 % to 64-70 %, id switches
  15 % to 10-11 % of the matches; the detection latency's p95 went from 0.7-0.8 s to 0.8-1.5 s
  (docs/benchmark.md). **Changed defaults:** `merge_gap_m` is 0 (was 0.4), and
  `dynamic_displacement_m` no longer makes a track dynamic by itself (docs/perception.md).

- `dynamic_obstacles.py`: natural motion for the injected people and vehicles, opt-in.
  `--people-motion smooth` turns people gradually, slows them down before structure and
  turns them back at ledges; the default (`stepped`) turns them on the spot and lifts them
  over steps at once. The new `--scenario traffic` is a two-way road whose vehicles keep
  their distance, brake for the sensor and drive from one end to the other; in `crossing`
  they may overlap and drop out of single scans. The existing scenarios and defaults give
  the same obstacles as before, so the published benchmarks stand
  (docs/dynamic_obstacles.md).
- **IMU preintegration: bias Jacobians and covariance use the rotation at the start of each step**,
  as the preintegrated position and velocity do. They used the one at its end, which is off by about
  turn rate times IMU period: 2 % at 2 rad/s and 100 Hz. Over a 0.1 s scan the effect on the pose is
  far below a millimetre.
- **Maps with float64 coordinates work** (Open3D writes such PLY files by default). PCL reads only float32
  ones, so every point of such a map ended up at the origin. The node reads them now, from `map_path` and
  `/map`, and so do the published map (also with `viz_downsample`), the 3D-BBS search, the NDT scoring of
  relocalization candidates, `lidarloc_align_batch` and `generate_occupancy_map_from_pcd`.
- **A very sparse map no longer ends the process with `registration_method: NDT`** on Foxy and Humble. When
  no NDT cell had the 6 points it needs, their PCL searched a tree it had not built. Now an error says so
  and no scan is aligned, as on Jazzy. `NDT_OMP` did not crash on such a map, but reported every initial
  guess as converged; it now does the same as `NDT`.
- **An empty cloud on the `map` topic no longer replaces the map.** It is ignored with a warning, also when
  none of its points is finite. Before, the map was given up while the node still reported it as loaded.
- **The 2D global search no longer misses the best place when walls lie at the low x or y edge of the grid**,
  within `2^pyramid_depth` cells (16 by default). Grids with the generator's default padding were not affected.
- C API: points that are not finite are left out of maps and scans, and a guess, pose or seed that is not
  finite is refused. One such point ended the process with `NDT`, `GICP` and `GICP_OMP`.
- Shutting the node down while it published a health report could crash it; it now waits for the report.

### Validation

- With the settings of `vehicle_edge.launch.py`, a wrong pose 6-100 m off, one replay per place:
  - 18 Istanbul places: the gate shut after 1.6 s (median), and 17 vehicles moved again after 16.8 s (median;
    at most 25.9 s), all at the right place. In 1.16.1 it was 17 after 19.4 s, at most 34.9 s. The one left has
    no answer near it, as in 1.16.1.
  - 40 Boreas places: the wrong pose arrived at 36. One vehicle slid back to the right pose within a second,
    the other 35 stopped and moved again after 35.5 s (median; at most 58.1 s), all at the right place.
  - The Istanbul reset 4.8 m off its reference, called doubtful in 1.16.1, was right: the reference leaves the
    map there (docs/edge_vehicle.md).
- Registering again with the near points, on scans of standing vehicles at 34 Istanbul and 28 Boreas places,
  map-wide and near the place: the same clear answers as before, none wrong.

## 1.16.1 - 2026-12-30

**Upgrading:** nothing to change. One fix, for those who use G2's `near_search_radius_m`, which
`vehicle_edge.launch.py` turns on. Everything else is as in 1.16.0.

- **Fewer vehicles that stay stopped at the right place.** The G2 search around the last trusted pose
  (`near_search_radius_m`; on in `vehicle_edge.launch.py`) also registers candidates apart from a
  stretch of road that looks alike and filled its list. In 1.16.0 the check of a right reset could
  miss the place that way, and the vehicle waited for an operator: 2 runs of 4 at one of 18
  Istanbul places, now 0 of 4. The search takes 15-25 % longer (docs/global_localization.md).

### Validation

- The 18 Istanbul places with the settings of `vehicle_edge.launch.py`, a wrong pose 10-100 m off, one
  replay each on the same 4-vCPU machine:

  | | 1.16.0 | 1.16.1 |
  | --- | --- | --- |
  | moved again on its own | 16 of 18 | 17 of 18 |
  | after (median, at most) | 19.4 s, 34.4 s | 19.4 s, 34.9 s |
  | gate shut after (median) | 1.6 s | 1.6 s |

  The one left has no answer near it, in either version. At one of the 17 the reference is doubtful: the
  reset was 4.8 m off it. In the 1.16.1 runs one vehicle lost its place again 30 s after it had moved on,
  stopped, and recovered on its own.
- The localizer did not change since 1.16.0, so its tracking comparison was not repeated. The Boreas
  recovery replays were not re-run; the search itself was compared on scans of both drives.

## 1.16.0 - 2026-12-28

**Upgrading:** the tracking itself keeps its 1.15.0 defaults, and most of the new settings are off
unless asked for. These things change without being asked for:

- **The localizer publishes a health status on `/diagnostics`** every second
  (`health_diagnostics_period_sec`; 0 = off). It changes nothing about acceptance, but
  `check_lidar_localization_bringup.py` and `check_mid360_legged_bringup.py` now fail when one of its
  tasks is at ERROR, and the reinitialization supervisor waits while the cloud input or the
  processing is.
- **The reinitialization supervisor confirms fewer resets.** A cross-check that got no answer, or
  one that names no place, no longer confirms a reset. The supervisor then checks or searches again,
  until a check agrees or someone sends an `/initialpose`. It also publishes a
  `reset verification` status on `/diagnostics`.
- **A scan stamped up to 1 s before the last one, or at the same time, is dropped**
  (`scan_stamp_rewind_reset_sec`; 0 = off).
- **A lost pose that left the map raises `/reinitialization_requested`** after 100 failed local map
  crops in a row (with `enable_local_map_crop`).
- **With `use_gtsam_smoother`, scans the measurement gate rejects no longer reach the smoother**, so
  a lost pose is no longer published as an accepted one.
- **`nav2_lidar_localization.launch.py` keeps the values of the parameter YAML** where it used to put
  its own defaults for the frames, `use_sim_time`, the deskew and
  `imu_preintegration_use_base_frame_transform`. Check those keys in your YAML, or pass the arguments.
- **`publish_odom_from_localization.py` publishes the velocity in the base frame**, no longer in the
  odom frame.
- **`global_search_engine: bbs3d` needs `enable_registration_scoring: true`**; without it, queries
  return an error instead of unrefined poses.
- **An invalid `registration_method` fails the configure transition** instead of ending the process,
  and `generate_occupancy_map_from_pcd` refuses unknown options.
- **A map on the `map` topic replaces one from a file**; with
  `enable_local_map_crop` or a GICP backend it was ignored.
- **A deactivated node is silent**: it no longer registers scans or broadcasts `map -> odom`.
- **C API: rebuild programs that use it.** `lidarloc_config` and `lidarloc_tracking` have new members.
- `package.xml` depends on `std_srvs`: run `rosdep install` again when building from source.

The release is about noticing a lost pose, stopping the robot and getting it going again: a health
watchdog in the localizer, a safety gate for `cmd_vel`, stricter checks of automatic resets, and
`vehicle_edge.launch.py`, which sets all of it up for a road vehicle. The numbers below come from
replays of public datasets; `vehicle_edge.launch.py` has not been run on a vehicle yet.

### Stopping and recovering a lost robot

- **`vehicle_edge.launch.py` and `param/vehicle_edge.yaml`**: the settings that save CPU and
  memory and that recover a lost pose, in one launch for a road vehicle (docs/edge_vehicle.md).
  On the Istanbul map the localizer takes 302 instead of 586 MB while driving and 0.33 instead
  of 0.40 cores, with the same error and the same 17 of 18 recoveries. No default changed.
  - `scan_max_range:=` limits the localizer and G2 to the range the map covers, and
    `cloud_reliable:=true` keeps large clouds from getting lost. On a whole Boreas drive (8 km),
    with a map that ends 80 m from the road, both together give a pose for 9936 of 9967 scans
    instead of 6612 and no gap instead of 14.
  - G2 registers on 4 threads and searches a grid of what stands 2 to 5 m above the ground:
    after a wrong pose, and with that range, 11 of 12 Boreas vehicles moved on instead of 2, and
    the Istanbul ones after 17 s instead of 20 s (median).
- **A cross-check without an answer no longer confirms a reset.** When G2 failed or timed out
  (`query_timeout_sec`) while it checked a reset, the supervisor took the reset as confirmed, and with
  `hold_until_reset_verified` the safety gate opened on an unchecked pose. The check is now repeated
  until G2 answers; if G2 stays silent the robot stays stopped (docs/runtime.md). The same holds for a
  reset that was still unconfirmed when the supervisor gave up (`max_attempts`) or waited for its next
  query, and the request then cleared: a check that agrees, or an `/initialpose`, ends it.
- **A cross-check that names no place no longer confirms a reset.** If several places fitted alike, the
  answer was refused for a new reset, but it still confirmed the last one when its top candidate was
  near it. New `light_cross_check_max_fitness` (default 0.5): the short check of a standing vehicle
  tries only the places of the last answer, so a worse fit than this is left to the full search.
- **After a refused reset G2 searches around the right place again.** The pose that
  `near_search_radius_m` searches around moved to where a reset had put the localizer before it was
  verified; after a wrong one the search stayed there and the robot stayed stopped. It now waits for
  the supervisor's `reset verification` status (G2's new `reset_verification_topic`, `supervisor_name`).
- **Wrong poses along the road stop the vehicle sooner.** `health_localization_max_fitness` and
  `reinitialization_trigger_max_fitness` (both default 0, off; 0.5 in `param/vehicle_edge.yaml`):
  accepted scans with a higher registration fitness do not count as localized, and count towards
  a reinitialization request. 10 m off along a street, vehicles had driven on for up to 72 s; with
  the limit the gate shut within 1.7 s, at 16 places not used to choose it too
  (docs/edge_vehicle.md, which also corrects earlier, too short times on a wrong pose).
- New runtime health watchdog: the localizer publishes standard
  `diagnostic_msgs/DiagnosticArray` on `/diagnostics` every
  `health_diagnostics_period_sec` (1 s; 0 = off) from a wall timer in its own callback
  group, so it still reports when no scan arrives or a scan callback hangs. Tasks:
  `cloud input`, `imu input`, `odom input`, `twist input` (rate, age; a stream that
  stopped is an ERROR; odom or twist turned on but never received is a WARN, an IMU
  never received is OK as preintegration runs without one), `odom tf`
  (scans without an `odom -> base` transform), `processing` (mean/max time, overload,
  a callback stuck for `health_processing_stuck_sec`), `time` (ROS clock or scan stamps
  jumping back, out-of-order scans) and `localization` (map, initial pose, time since
  the last accepted scan, latest alignment level). Scan stamp latency above
  `health_max_scan_latency_sec` (1 s) warns of `use_sim_time` off with a bag or an
  unsynchronized sensor clock. Each level change is logged once, and the quickstart
  status line prints the input, odometry TF, processing and time changes. Reporting
  only; nothing it reports changes acceptance. See docs/runtime.md, "Runtime health
  watchdog".
  - `localization` turns ERROR once alignment statuses have been ERROR in a row for
    `health_alignment_error_sec` (1.0 s; 0 = at once); a single scan that is empty or too sparse
    after filtering, or whose registration failed, is a WARN. It also turns ERROR after
    `health_localization_error_sec` (5 s) without an accepted scan, such as through long off-map
    stretches (about 70 s on Koide `outdoor_hard_02b`); docs/runtime.md, "Stopping the robot when
    localization fails", says how to tune that.
  - A pose set while `localization` is ERROR for no accepted scan does not end the ERROR; it
    holds (`reset_while_lost: true`) until a scan matches.
  - It publishes at once when a task reaches or leaves ERROR, checked every
    `health_error_check_period_sec` (0.1 s; 0 = off): a LiDAR stop is reported 1.0 s after the
    last scan, and dropouts of 1.1-1.9 s are not missed (35 of 35 on the synthetic E2E map).
- **Lost clouds are reported.** The `cloud input` health task is a WARN when more than
  `health_max_missing_scan_ratio` (default 0.2, 0 = off) of the scans of the last 10 s are missing,
  estimated from the gaps between their stamps. It never stops the robot by itself.
  `istanbul_dropout_replay.py --cloud-reliable` relays the bag's clouds without losing them.
- New `localization_safety_gate.py` (`launch/localization_safety_gate.launch.py`):
  sits between the velocity source and the base, forwards `cmd_vel_in` to
  `cmd_vel_out` while the localizer's runtime watchdog is healthy, and sends zero
  velocity before the first watchdog status, after `health_timeout_sec` (3 s) without
  one, and while `localization`, `cloud input`, `processing` or `time` is ERROR.
  Resumes after `resume_hold_sec` (2 s) healthy, or after `~/reset` with `latch`;
  optional `warn_speed_scale`; `~/allowed` and a `safety gate` status on
  `/diagnostics`. Checked against the running localizer: commands stop 1.0 s after
  the LiDAR stops and 3.0 s after the localizer is killed. See docs/runtime.md,
  "Stopping the robot when localization fails". `package.xml` now declares
  `std_srvs`, which the gate and `global_localization_node.py` use.
- New `launch/localization_safety_stack.launch.py`: the localizer and the safety gate
  in one launch, with every argument of both; `auto_reinit:=true` starts
  `global_localization_recovery.launch.py` (localizer, G2, reinitialization
  supervisor) instead of the plain localizer, `start_gate:=false` leaves the gate
  out. See docs/runtime.md, "Stopping the robot when localization fails".
- New opt-in safety gate argument `hold_until_reset_verified` (default false): after an
  automatic reset the robot stays stopped until the supervisor's cross-check confirmed
  the pose. The supervisor publishes `reinitialization_supervisor_node: reset
  verification` on `/diagnostics` (`reset_verification_topic`). It covers a reset that
  tracks a few metres off along a road with good fitness, which passed commands for
  31.4 s in one earlier replay. Its cost in the 18 kidnaps: driving resumed a median of
  18.1 s after tracking was back instead of 2.1 s, once 63.9 s, and in four late cases
  not before the replay ended.
- Field operations runbook (docs/field_operations.md): for each fault (LiDAR stopped
  or dropping out, tracking lost, localizer hung or dead, gate dead, clock jump, other
  inputs stopped, slow startup), what the watchdog, the safety gate and the
  reinitialization supervisor do and what the operator does.
- `reinitialization_supervisor_node.py` holds through a localizer input fault: while
  the runtime watchdog reports `cloud input` or `processing` at ERROR, or has been
  silent for `health_timeout_sec` (3 s), it issues no G2 query and freezes the settle
  clock (reason `inputs_unhealthy_hold`). Before, a LiDAR dropout ran out
  `settle_timeout_sec`, spent `max_attempts` and gave up while the LiDAR was simply
  off, and queried a stale scan meanwhile. New parameters `health_topic`
  (`/diagnostics`, `""` turns it off), `health_localizer_name`, `health_hold_tasks`,
  `health_timeout_sec`; without watchdog statuses the supervisor behaves as before.
  See docs/global_localization.md, "Holding through an input fault".
- **Fewer vehicles that stay stopped.** G2 `near_search_retry_radius_m` (default 0, off; launch
  argument `g2_near_search_retry_radius_m`) searches once more, closer to the last trusted pose, when
  no answer names a place. `vehicle_edge.launch.py` sets it to 40 m and searches the map in 5 instead of
  10 deg steps: 39 of 40 Boreas vehicles were moving 72 s after a wrong pose, 35 with 10 deg steps.
  On Istanbul, 39 of 41, they moved on some 5 to 8 s later than with 10 deg steps
  (docs/edge_vehicle.md, which also corrects why one Boreas vehicle had stayed stopped, and says
  when large clouds need `cloud_reliable:=true`).
- **A standing vehicle's reset is confirmed sooner.** `light_cross_check` of the supervisor (default
  false; launch argument `supervisor_light_cross_check`, on in `vehicle_edge.launch.py`) registers the
  last answer's candidates with a new scan (G2's new `~/recheck` service) instead of searching the map
  again, if the vehicle has stood since. At the same places vehicles moved on 8 to 13 s sooner
  on Boreas and 3 to 7 s on Istanbul. G2 also skips refining an answer that names no place, which
  does not change the answer (docs/edge_vehicle.md).
- New opt-in settings for a robot that stops after losing its place and so asks G2 about the
  same scene every time (docs/runtime.md, "When the robot really stops"). With all three, 18 of
  18 Istanbul kidnaps of a vehicle that stops with the gate recovered instead of 7;
  at 18 other places of the drive, not used for tuning, 16 moved again instead of 9, and 13 were
  still moving at the end instead of 8:
  - G2 `near_search_radius_m` (default 0, off; launch argument `g2_near_search_radius_m`) also
    searches around the last trusted pose when the map-wide answer names no place. The
    supervisor uses that answer only then, up to a registration fitness of
    `near_answer_max_fitness` (3.0). A map-wide answer that registers worse than
    `near_search_sharpen_fitness` (0.5) is searched again, finer, around its own place.
  - `reinitialization_trigger_min_inlier_ratio` (default 0, off): scans accepted with a
    smaller share of their points on the map also count towards a reinitialization request.
  - Supervisor `seed_refined_pose` (default false; launch argument
    `supervisor_seed_refined_pose`): a reset starts where G2's registration converged, with
    its roll and pitch, instead of level at the search cell.
- New opt-in supervisor parameter `standdown_rearm_sec` (default 0, off; launch argument
  `supervisor_standdown_rearm_sec`): a reinitialization request raised again while a reset was
  being checked no longer leaves the supervisor waiting for it to clear and the stopped robot
  waiting for the gate.
- New opt-in supervisor parameter `cross_check_ambiguous_retries` (default 0, off; launch
  argument `supervisor_cross_check_ambiguous_retries`): a cross-check after a reset whose
  answer names no place is repeated instead of dropping the reset and searching again. With
  3 repeats and `hold_until_reset_verified`, the robot moved again at most 52.9 s after 18
  Istanbul kidnaps instead of 71.4 s; the median (42.6 against 42.5 s) did not change
  (docs/runtime.md, "Recovering sooner").
- New opt-in supervisor parameter `max_walk_answer_age_sec` (default 0, off; launch
  `supervisor_max_walk_answer_age_sec`): after a settle timeout, an answer older than
  this is queried again instead of publishing its next candidate, which would be too old
  for the replay.
- New opt-in watchdog parameter `health_localization_min_inlier_ratio` (default 0, off): an
  accepted scan with a smaller share of its points on the map does not count as localized
  for `health_localization_warn_sec` and `health_localization_error_sec`. A wrong pose can
  keep passing `score_threshold`, which held the ERROR back. Tracking does not change.
  With it at 0.5 and `health_localization_error_sec: 1.5`, the safety gate stopped 1.6 s
  (median, at most 1.7 s) after 18 kidnaps on the Istanbul drive instead of 5.1 s (at most
  13.2 s), at the price of more stops (docs/runtime.md, "Stopping sooner").
- New opt-in `pose consistency` task in the runtime health watchdog (#411):
  `health_pose_consistency_window_sec` (default 0, off) sums the accepted scans'
  corrections (registered pose minus its seed, in the map frame) over that window and
  reports WARN when they add up to more than `health_pose_consistency_warn_m` (1.0) or
  `health_pose_consistency_warn_yaw_deg` (10.0): a slide or a wrong lock that keeps a
  good fitness. Reporting only (never ERROR, not in the safety gate's default
  `stop_tasks`); the thresholds are site-specific.
- Fixed: a lost pose that left the map could never be recovered. After 100 failed local map
  crops in a row (10 s at 10 Hz) the crop failure guard drops every scan until a new initial
  pose, but by default the reinitialization request comes later than that, so nothing asked
  for one. The guard now raises `/reinitialization_requested` itself (reason
  `crop_failure_guard_reinit_requested`).
- Fix: `reinitialization_supervisor_node.py` no longer gives up after the localizer
  has already recovered. When the request cleared during the last attempt's G2
  query or the cooldown after it, the cooldown checked the attempt ceiling before
  the request and logged `reinitialization gave up (attempts_exhausted) ...
  operator intervention needed` on a localizer that was tracking again (9 of 12
  crowd replays of outdoor_hard_02b). The cooldown now checks the request first and
  returns to idle (`request_cleared`), and a G2 reply that arrives after the
  request cleared is neither published over the tracking localizer nor charged to
  `max_attempts` (`request_cleared`, or `request_cleared_during_query` and the
  usual self-clear cross-check when a reset of the episode is still unconfirmed).
  A request that stays raised gives up as before.

### Localizer

- **Behaviour change:** a scan stamped at or before the last processed scan, by less
  than `scan_stamp_rewind_reset_sec` (new, 1.0 s; 0 = off), is dropped as a duplicate
  or reordered message instead of moving the estimate back in time. A larger step back
  (a looped bag, a rebooted sensor) is processed but logged as an error and reported on
  `/diagnostics`. Fix: after such a restart every scan used to be dropped as older than
  the last initial pose until the new clock caught up with it, and tracking silently
  stopped; the old clock's initial-pose stamp is now dropped instead.
  On the Istanbul preset replay (`istanbul_compare.py`, windows A/B/C, 3 runs each)
  the watchdog and the ordering check changed nothing measurable: horizontal RMSE
  0.225 / 0.747 / 0.460 m against 0.225 / 0.750 / 0.456 m, the same pose rate and
  alignment times, and no health warning or dropped scan while tracking (only before
  the bag started and after it ended).
- Local map cropping (`enable_local_map_crop`) keeps the full map in 20 m tiles at 12 bytes
  a point instead of 32, and a crop reads the tiles it touches instead of every point of
  the map. The points of a crop and their order within a voxel do not change: alignments
  at 24 places of the Istanbul map (18.7 million points) were bit-identical. There the
  node's CPU fell from 69-82 to 34-39 ms per scan and its steady anonymous memory from
  about 925 to 570 MB, 289 MB with the parameter below off (docs/troubleshooting.md).
- New parameter `publish_initial_map` (default true): false leaves `/initial_map` out, which
  the publisher holds for late subscribers.
- Twist smoother (`use_gtsam_smoother`), all opt-in: `gtsam_initial_sigma_xy` and
  `gtsam_initial_sigma_yaw` let the scans correct the pose it starts from (and count the scans
  of a standing vehicle as one); `gtsam_z_gain` and `gtsam_roll_pitch_gain` filter z, roll and
  pitch against the prediction. With the weights of docs/runtime.md, "Keeping the pose after a
  recovery", the pose was more than 2 m off for 11.3 s instead of 36.6 s and missing for 9.6 s
  instead of 175.7 s, on 13 stretches of 100 s of the Istanbul drive not used for tuning.
- GTSAM smoother backend (`use_gtsam_smoother`): an alignment the measurement gate
  rejects no longer reaches the smoother, and one the smoother refuses is a rejected
  scan (not published, prediction advanced, counted toward the reinitialization
  request) instead of an accepted scan with a warning. After a kidnap on the
  Istanbul bag the gate now stops after 5.2 s and reinitialization is requested after
  20.1 s, instead of 81 s and 80 s; tracking without a kidnap is unchanged (0.368 m
  against 0.366 m RMSE). The Istanbul presets now say to set
  `reject_above_score_threshold: true` with the safety gate.
- Stale-reset replay (`enable_stale_reset_replay`): scans the crop failure guard refuses
  (a lost pose that left the map) are now prepared and kept for the replay. Before, the
  replay met a gap of seconds before the reset and lost track there. In 18 Istanbul
  kidnaps (10-100 m, up to 90 deg, one run each, interleaved with main, 4 vCPUs)
  tracking came back within the 120 s window in 18 of 18 cases instead of 14; the four
  gained are the ones where main's guard was active. The fix side also ran the two
  options below; where both recovered, the times are the same (median 42.1 s against
  41.5 s).
- The stale-reset replay (`enable_stale_reset_replay`) seeds each step with the twist
  of its scan when `use_twist_prediction` is on, instead of the motion tracked since
  the reset (zero at first), and the localizer keeps about 80 s of twist (8192
  samples, 1024 before). On the Istanbul bag at 18 m/s, a supervisor reset 27 s old
  was tracked 414 m through 124 scans and the kidnap recovered (0.61 m RMSE after
  it, with `twist_prediction_use_angular_velocity: true`); before, the replay lost
  track in 6 scans.
- New opt-in `seed_confirmation_min_inlier_ratio` (default 0, off) with
  `seed_confirmation_accepts` (default 5): after an initial pose or a local
  reacquisition, scans are accepted only with an `inlier_ratio` of at least that value
  until that many have been accepted; others are rejected as
  `seed_confirmation_rejected`. It keeps a wrong seed from locking onto a look-alike
  place with a passing fitness. See docs/troubleshooting.md, "A Wrong Initial Pose Is
  Tracked As If It Were Right".
- New `ndt_neighbor_search_method` (`KDTREE`, `DIRECT26`, `DIRECT7`, `DIRECT1`;
  default `DIRECT7`, what NDT_OMP used before, so behaviour is unchanged) for the
  `NDT_OMP` backend, set on the spare object of `local_map_async_rebuild` too. An
  unknown name fails `configure()` like an unknown `registration_method`. New test
  `ndt_neighbor_search`.
- New opt-in `level_map_to_odom_tf_only` (default false; #385): with `level_map_to_odom`,
  only the `map -> odom` sent to `/tf` is levelled, while the anchor used for the odometry
  seed, `odom_bridge_pose`, the bridged `/pcl_pose` and local re-acquisition keeps the
  registered roll/pitch. For a planar odometry (roll = pitch = 0 in `odom -> base_link`),
  whose levelled anchor seeded every scan level on ramps. Unit-tested
  (`composeMapToOdomEdges`); not replayed here. See docs/troubleshooting.md, "Height
  drifts while bridging on odometry".
- New opt-in `odom_discontinuity_min_jump_m` (default 0, off) and
  `odom_discontinuity_max_speed_mps` (default 3.0; #384): when `odom -> base_link` jumps
  by more than the first, faster than the second can explain (an odometry front end
  restart), the frozen `map -> odom` anchor is dropped, so the node stops bridging a
  wrong pose and seeds the next scan from the previous accepted pose; the next accepted
  registration re-anchors and the seed correction guards warm up again. Unit-tested
  (`checkOdomContinuity`); not replayed here. See docs/troubleshooting.md, "The pose
  stays wrong after the odometry front end restarted".
- New opt-in `odom_restart_min_gap_s` (default 0, off) with `odom_restart_origin_radius_m`,
  `odom_restart_origin_yaw_deg`, `odom_restart_min_jump_m` and
  `odom_restart_min_jump_yaw_deg` (#384): a second odometry-restart trigger next to
  `odom_discontinuity_min_jump_m`, with the same action. It fires when `odom -> base_link`
  comes back near the identity after a gap and far from its last sample, which catches a
  restart whose new origin is close to the old one. It judges only the newest
  `odom -> base_link` sample. Unit-tested (`checkOdomContinuity`); in node replays of
  private recordings it detected 11 of 12 such restarts (the miss with a 10 deg yaw
  tolerance, now 45) and never fired on 380 s indoor and 80 min outdoor without restarts.
  See docs/troubleshooting.md, "The pose stays wrong after the odometry front end
  restarted".
- New opt-in `map_odom_tf_timer_only` (default false): with `enable_timer_publishing`
  and `enable_map_odom_tf`, the pose timer is the only writer of `map -> odom` on
  `/tf` and re-stamps the last accepted edge, as the odom-bridge mode already does. By
  default the timer composes the last scan's pose with odom at `now()`, which undoes
  the motion since that scan (`map -> base_link` stands still between scans), and scan
  callbacks write the same edge with the scan stamp, so its stamps can run backwards.
  New test `map_odom_tf_timer_only`.
- New opt-in `map_odom_tf_lead_s` (default 0, at most 1 s): with `map_odom_tf_timer_only`,
  the pose timer stamps `map -> odom` this far ahead of `now()`, so a TF lookup at the
  newest odom stamp is answered at once instead of waiting for the next tick
  (docs/frame_contract.md). Without timer-only mode it has no effect.
- `/alignment_status` adds `correction_along_m`, `correction_across_m` and
  `correction_yaw_signed_deg` (#411): the registration's correction from the seed, signed
  and in the seed's base frame (x forward, y left, yaw counter-clockwise). The magnitude
  keys `correction_translation_m` and `correction_yaw_deg` are unchanged. A slide along a
  corridor shows as a run of corrections of one sign along x, which the magnitudes hide.
- `/alignment_status` adds `transform_probability` (#411): NDT_OMP's transform
  probability of the registration (its score divided by the number of source points),
  NaN for the other backends.
- `/alignment_status` adds `initial_pose_generation`: the number of pose resets since the
  node started, by an accepted `/initialpose` or a local reacquisition. A refused
  `/initialpose` does not count. `initialpose_received` stays true after the first one,
  so a monitor that keeps a history of the status could not see a later reset.
- A map received on the `map` topic after a map from a file (`map_path`, `/map_switch`)
  now replaces it. With `enable_local_map_crop`, and always with the GICP backends, the
  next scan cropped the file's map again and the topic's map was never used.
- A clock that goes back (a looped bag, a clock corrected while the node runs) no longer
  blocks the inputs until it has caught up: `min_scan_interval_sec` dropped every scan,
  `use_odom` dropped every odometry message, and the twist history kept the samples of
  the old clock. Scan stamps were already handled (`scan_stamp_rewind_reset_sec`).
- Fixed: a deactivated node kept registering scans, accepting `/initialpose` and
  broadcasting `map -> odom`. The scan and `/initialpose` subscriptions and the pose
  timer are created in `on_configure`, and their callbacks checked only
  `shutting_down_`, so after `on_deactivate` only the managed publishers went silent.
  They now also check the lifecycle state. New test `deactivated_node_quiet`.
- Fixed: on Jazzy a node destroyed within milliseconds of its construction could hang
  forever in `~TransformListener` (the join of tf2_ros's spin thread). rclcpp 28's
  `spin()` drops a `cancel()` issued before the thread enters it (ros2/rclcpp#3172,
  fixed in Rolling only). The listener in `transform_listener_compat.hpp`, built on Foxy
  only until now, checks a stop flag before every `spin_once`; it is now used on every
  distro, and its internal node gets a local `__node` remap (as tf2_ros's does), so a
  launch's `name=` no longer gives it the localizer's name. New test
  `transform_listener_teardown`.
- **Behaviour change:** an invalid `registration_method` or `ndt_neighbor_search_method`
  (or a small_gicp method without small_gicp) makes the configure transition fail, as
  other rejected settings do, instead of ending the process. The error is logged, the
  node stays unconfigured, and configure works again after the parameter is corrected.
  In a component container the other nodes keep running.
- `param/localization.yaml` starts from a valid quaternion (`initial_pose_qw: 1.0`); all
  zeros gave an invalid first `/pcl_pose` and TF. The command in docs/site_setup.md uses
  the converter's real options.
- The "Input cloud does not contain intensity" warning is logged once (and again
  only after the field came and went) instead of every 5 s: on a LiDAR without an
  intensity field it was more than half of the localizer's log in a 1 h 50 min
  soak (1001 of 1853 lines).

### Global localization (G2) and startup

- **G2 answers on a busy computer.** With `bbs_num_threads: 4` and two of four cores taken by
  other programs, waiting OpenMP threads spun and no search finished within the supervisor's
  45 s: the robot never recovered. The node now sets `OMP_WAIT_POLICY=passive` unless the
  environment sets it, and the same searches take 9-10 s (docs/global_localization.md).
- The C++ G2 map search (`use_cpp_backend`) is about three times faster and returns the same
  candidates: median 1.9 s instead of 6.2 s for 16 scans on the Istanbul grid with
  `bbs_num_threads: 4`. After 18 Istanbul kidnaps the robot moved again after 19.7 s (median,
  at most 30.0 s) instead of 44.6 s (at most 54.4 s), with the opt-in settings of
  docs/runtime.md, "Recovering sooner". `bbs_cpp` has a new class `BbsMapSearcher` that keeps
  the map's pyramid between searches.
- G2 C++ BBS search (`bbs_cpp`): a FIFO queue per hit count replaces the binary heap
  (same pop order), and the new `bbs_num_threads` (launch `g2_bbs_num_threads`, default
  1) gathers the bounds of the seeds and of each batch of popped nodes in parallel. The
  candidates are identical at any thread count: the golden fixtures pass at 1 and 4
  threads, and so do four Istanbul scans. A query on the Istanbul grid (4 vCPUs) went
  from 18-50 s to 5.4-13.2 s with 4 threads; in the Istanbul kidnap replay tracking was
  back 33.1 s after the kidnap instead of 48.7 s.
  `tools/benchmark/istanbul_dropout_replay.py --g2-set KEY=VALUE` sets G2 parameters.
- G2 keeps the map for registration at 12 bytes a point instead of 32 and crops it from tiles, as
  the localizer does: 582 instead of 936 MB of anonymous memory after loading the Istanbul map
  (18.7 million points), with the same answers. Only with `ndt_local_map_radius` above 0.
- New opt-in G2 settings for a better registration, both for a scan that is not levelled:
  `registration_seed_slope` (default false; launch argument `g2_registration_seed_slope`) starts
  each candidate also at the slope of the map's ground, and `registration_restarts` (default
  false; launch argument `g2_registration_restarts`) refines the best answer from 27 starts for
  `supervisor_seed_refined_pose`. With them 17 of the 18 places above moved again and kept
  moving, instead of 16 and 15, about 3 s later (docs/runtime.md, "A better registration in
  G2"). `g2_ndt_score` takes poses with roll and pitch and has a new method `ground_tilt`.
- G2 `max_range_m` (default 0, off; launch argument `g2_max_range_m`): the 2D search drops scan
  points beyond this range.
- Two G2 candidates that registered to the same pose no longer count as an ambiguous answer, which
  had made the supervisor and the quickstart startup refuse a right one.
- **Behaviour change:** `global_search_engine: bbs3d` now needs a registration scorer
  (`enable_registration_scoring: true` and the `g2_ndt_score` module). Without one the
  node logs an error at startup and every query answers no candidates and a
  `search_error` naming both, instead of returning unrefined lattice poses (#401). The
  node's default for `enable_registration_scoring` is false, so running the node
  directly with bbs3d needs `-p enable_registration_scoring:=true`; the quickstart and
  the launch files already turn it on, and quickstart refuses `--global-search-engine
  bbs3d --no-global-registration-scoring` (docs/global_localization.md).
- New opt-in `bbs3d_min_scan_points` (default 0, off) for the bbs3d G2 engine: when fewer
  scan points than this remain after the range crop and `bbs3d_scan_leaf_m`, the query
  returns no candidates and `search_error: too few scan points ...` instead of the
  search's answers (docs/global_localization.md).
- New opt-in `verification_min_inlier_ratio` (`--verification-min-inlier-ratio`,
  default 0, off) for the startup verification: a sample also needs `inlier_ratio` in
  `/alignment_status` at least this high, besides the fitness threshold. The same check
  decides when the pose is saved (docs/quickstart.md).

### Launch files, helper nodes and the core library

- **Behaviour change:** `nav2_lidar_localization.launch.py` no longer overwrites the
  parameter YAML with the defaults of its frame, `use_sim_time`, deskew and
  `imu_preintegration_use_base_frame_transform` arguments, as the two other localization
  launch files since #144. It takes `map_path`, which the troubleshooting guide already
  passed and the node never got. Its `enable_map_odom_tf` (true) and
  `use_imu_preintegration` (false) still override the YAML unless given (docs/runtime.md).
- `lidar_localization_core` is installed and exported by the ROS 2 package as well:
  `find_package(lidar_localization_ros2)` and link
  `lidar_localization_ros2::lidar_localization_core` (headers under
  `include/lidar_localization`). The C API's `lidarloc_config` gains
  `local_map_async_rebuild` (default 0, as the node's parameter): with the local map
  crop, the next crop is built in the background instead of inside the alignment that
  needs it. On the Istanbul map (18.7 M points) a synchronous rebuild cost two scans
  every 10 m of driving.
- `publish_odom_from_localization.py` (`publish_localizer_pose_odom` in
  `nav2_navigation.launch.py`) publishes `twist.linear` in the base frame, as
  nav_msgs/Odometry defines it. It was in the odom frame: a robot driving straight ahead
  after a 90 degree left turn read as `linear.x` 0 and `linear.y` 1.
- `generate_occupancy_map_from_pcd` refuses an option it does not know (exit code 2 and
  the usage) instead of ignoring it: `--inflate-radius 0.2` for `--inflate-radius-m 0.2`
  wrote a map with the default radius.
- `publish_cmd_vel_odom.py`: a clock that goes back no longer keeps the last `cmd_vel`
  alive. Its age was negative until the clock caught up, so `cmd_vel_timeout_sec` never
  ended it and the simulated odometry kept driving.
- `republish_initialpose_on_reinit.py`: a clock that goes back no longer keeps it from
  answering a reinitialization request. The last publish was "in the future", so
  `republish_cooldown_sec` ended only after the clock had caught up and passed it.
- `check_lidar_localization_bringup.py` and `check_mid360_legged_bringup.py` read the
  runtime watchdog on `/diagnostics` (`--health-topic`, `--require-health`): an
  ERROR or STALE task fails the check, a WARN task or one that went bad during the
  check warns, each with a hint per task; the OK tasks make one line. A stopped LiDAR
  now fails the check even though `/alignment_status` still holds its last `ok`.
- **ARM (aarch64).** CI also builds and tests the package on an ARM machine (Humble). The
  C++ 2D search (`bbs_cpp`) now counts scan points at cell borders as the Python search does on
  ARM too; the compiler's fused multiply-adds had moved a few to the next cell. Building takes up
  to 4 GB of memory per compiler process (docs/mid360_legged_jetson.md, "Building on the Jetson").

### Maps

- New `check_map_for_localization.py` checks whether a point cloud map, such as one a
  SLAM run made, will hold the localizer along a route (docs/map_check.md). Every few
  metres it aligns a scan to the map with the node's registration, from the
  trajectory's pose and from six guesses 0.5 m / 5 degrees off it, and reports where the
  alignment leaves the pose, where the scan is off the map, where the node's
  `score_threshold` would reject it, where the guesses do not come back and where the
  surfaces do not pin the pose (corridors, open ground). It writes a PASS / WARN / FAIL
  verdict, the stretches that need attention, and a coloured PLY of the checked places,
  and names a frame mismatch between map and trajectory as such. It runs on a new
  executable, `lidarloc_align_batch` (built in the ROS 2 and the core-only builds), and
  a new C API call, `lidarloc_last_horizontal_constraint`. Thresholds are set on
  synthetic maps only so far.
- `check_map_for_localization.py`: the guesses off the pose come back to the alignment
  with a clearly better fit (fitness under 0.8 of the one from the pose) when the one
  from the pose stopped short of it, instead of failing them all.
- `check_map_for_localization.py`: along/across and the forward, backward, left and
  right guesses follow the body's heading, not the scan frame's x axis. With a LiDAR
  mounted turned by 90 degrees the names were swapped, even with the right
  `--sensor-pose` (#432).
- New `check_map_update.py` checks an update of a lidar_slam map store for localization
  (docs/map_check.md#check-a-map-store-update): after lidar_slam's `store assess`, it runs
  the map check on the map before the session and with it, along the session's route
  with its scans, and says `adopt`, `review` or `reject` (or `keep` when the assessment
  does). A session off the map before it at half the places where that map holds its
  scans is rejected: on six NCLT pairs this rejected the update 1.6 m off ground truth
  that `store assess` then passed, and flagged the one 1.1 m off for review (lidar_slam's
  `store assess` now calls both `inspect`). A place that only warned before and fails
  with the session rejects it only when more places come to fail than stop failing
  (otherwise `review`); on lidar_slam's 20-session NCLT lifelong store this rejects only
  the session lidar_slam also calls `inspect`.
- `check_map_update.py --live`: adds the bag to the lidar_slam store (`python -m lidarslam
  live --assess-update`, `--live-args`) and checks the session in one command. Without
  `--out`, the check is kept in `STORE/localization_checks/ID` (the live run in its `run/`),
  the earlier checks there are its `--history`, and the exported maps and scans are deleted
  after it (`--keep-maps`). `--run` is no longer required with `--live`; `--live-bag` names
  the bag for live when the check reads `--scans-dir`.
- `check_map_update.py --history DIR` (the earlier sessions' checks): on a long-term
  store, a place counts toward `review` only where the session is off the map before it
  by more than 0.3 m beyond what the earlier sessions were there; `reject` still counts
  every place off. Places that got worse, none to FAIL, ask for `review` only at 5% of
  the places or more than got better. On lidar_slam's 20-session NCLT lifelong store,
  the sessions as off as those already there (ground truth) are now `adopt` instead of
  `review` (docs/map_check.md#check-a-map-store-update).
- New `map_change_detector.py` (`launch/map_change_detector.launch.py`): a monitoring
  node that finds where the place no longer matches the map, using only the scans the
  localizer accepted (`/alignment_status` by stamp) at their `map -> sensor` pose.
  Structure added (off-map voxels that persist across scans and seconds) and removed
  (map voxels the rays pass through and no longer hit) is grouped into regions and
  published as markers, voxel clouds, a `map consistency` task on `/diagnostics` and a
  JSON report, for deciding which part of the map to rebuild. A passer-by is not
  reported. It never changes the localizer. A ray counts as passing through the map
  only where it crosses a 0.1 m cell holding map points (`ray_cell_m`), a removed
  voxel may be hit in at most 2% of the scans (`removed_min_ratio`), and the ground
  for it is the lowest within 2 columns, so a platform that hid its floor is found.
  Checked offline on JEPLO (Go2, two days of one room with props moved): the moved
  platforms are found removed and added in both directions; the own-map controls
  report at most 1 m3. See docs/perception.md, "Where the map no longer matches".

### Replay tools, experiments and docs

- `tools/benchmark/istanbul_dropout_replay.py`: replays a window of the public Autoware
  Istanbul bag with LiDAR dropouts through the localizer and the safety gate. On window
  C (about 18 m/s), dropouts of 1.2-5.0 s were reported 1.07 s after the last scan, the
  gate stopped 1.1 s after it and passed again 2.0-2.3 s after the scans returned, and
  the error after each dropout matched the run without it (docs/runtime.md).
- `istanbul_dropout_replay.py --kidnap AT:DX:DY:DYAW --recovery GRID_YAML`: a wrong
  `/initialpose` with G2 and the reinitialization supervisor running. On the Istanbul
  bag at 18 m/s the gate stopped 5.1 s after the kidnap, but the supervisor's reset,
  correct at its scan, was 338 m stale after the 19.6 s search, and with the
  experimental GTSAM smoother backend the kidnap was never detected
  (docs/runtime.md, "A kidnap on a public dataset").
- `tools/benchmark/istanbul_dropout_replay.py`: `--supervisor-set KEY=VALUE`,
  `--gate-set KEY:=VALUE`, and `gate_resumed_after_kidnap_sec` in the report.
- `istanbul_dropout_replay.py --obey-gate` replays a vehicle that brakes, stands and drives
  again as the safety gate says.
- experiments/easynav_localizer: an EasyNav localizer plugin on the core
  (`easynav_lidar_localization/LidarLocalizer`), with replay tools for the Istanbul
  windows. Its tracking matches the node's on the same inputs (window A/B/C horizontal
  RMSE 0.46/0.84/0.47 m against 0.46/0.80/0.48 m, median of three runs). A Jazzy CI job builds it against the
  exported core and runs its tests.
- experiments/degeneracy_remapping_koide: `probe.c` and `probe_an.py` check per scan
  whether NDT can correct a seed along the direction remapping drops, and score
  detectors against that (#412; `--on-map` leaves out clouds off the map); `replay.c`
  takes `NDT_RES`. troubleshooting.md now
  states the NDT resolution of the 40 % / 81 % trigger rates (81 % is at 1.0 m; 36 % at
  0.5 m).
- docs/troubleshooting.md: the `enable_degeneracy_remapping` trigger also fires on scans
  that pin the dropped direction (on Koide 40 % of `indoor_hard_01`'s scans on the map
  and 81 % of `outdoor_hard_01a`'s, #412), and with an odometry reading 5-10 % long it
  raised `outdoor_hard_01a`'s RMSE from 0.1-0.2 m to 5-10 m before the drive leaves the
  map: turn it on only with an odometry whose scale you trust.
- docs/troubleshooting.md: the odometry-restart trigger's false-positive case (#384) is
  now measured: an odometry stall of 12 s near the origin fired it, 3-8 s did not, and
  the false fire cost one re-anchor (back within 0.3 m 0.2 s after the odometry resumed).
- docs/troubleshooting.md: a user's 80-minute replay of a planar-odometry robot with
  `level_map_to_odom_tf_only` (#385): on scans registered more than 3 deg tilted, the
  seed tilt error p50 fell from 3.93 to 0.01 deg and the alignment p50 from 43.6 to
  11.8 ms.
- docs/runtime.md, "Recovering sooner": with `reinitialization_trigger_gap_scale_sec: 5.0`
  and `reinitialization_trigger_reject_streak_scale: 30.0`, tracking was back 20.2 s
  (median) after 18 Istanbul kidnaps instead of 42.0 s. The defaults do not change.
- Docs: `docs/benchmark.md` records a negative result for the crowd drift after accepted
  swing corrections (tilt steps of 2-8 degrees pass the guards): a per-correction
  rotation limit and the release agreement of #379 did not beat
  `seed_correction_guard_odometry_gap_sec` 2.5 alone over 15 seeds. Nothing merged,
  defaults unchanged.

### Validation

- Tracking against v1.15.0, both built as Release and replayed alternately on one 4-vCPU machine, on
  the three Istanbul windows of `tools/benchmark/istanbul_compare.py`
  (`param/istanbul_gtsam_smoother.yaml`), two runs each. The range covers both runs:

  | Window | Horizontal RMSE, v1.15.0 / 1.16.0 | Alignment median, v1.15.0 / 1.16.0 |
  | --- | --- | --- |
  | A, start (60 s) | 0.221-0.253 / 0.225-0.226 m | 5.0-5.3 / 4.7-5.2 ms |
  | B, grades (150 s) | 0.751-0.781 / 0.744-0.753 m | 4.9-5.5 / 5.0-5.0 ms |
  | C, fast climb (120 s) | 0.456-0.457 / 0.456-0.458 m | 5.5-6.1 / 5.4-5.8 ms |

- Koide `outdoor_hard_02b`, the release check up to v1.15.0, was not re-run, nor was the Boreas
  preset (`param/boreas_ndt_velodyne.yaml`).
- The stop and recovery numbers above were measured when each change was made, on the public
  Istanbul and Boreas drives, mostly one run per case; they were not re-run for the release.

## 1.15.0 - 2026-12-12

**Upgrading:** nothing changes by default in the node, `quickstart.py`, the config
generator, `param/mid360_legged.yaml` or the launch files. Every new setting keeps the
1.14.0 behaviour unless it is asked for: `search_nice` (launch `g2_search_nice`,
quickstart `--global-search-nice`; 0, the search on the service thread, #378),
`seed_correction_guard_release_agreement_min_scans` and `_rigid` (0 and off: all of the
last scans must agree, as offsets, #379) and `seed_correction_guard_odometry_gap_sec`
(1.0 s, the gap of 1.14.0, #382). Two changes reach the replay tools:

- `run_koide_public_bag.py` and `tools/benchmark/run_benchmark.py` stop before playing a
  bag whose IMU looks like it is in g (mean |a| of its first 100 messages under 3)
  (#379). Play the scaled bag, or pass `--skip-imu-units-check`; a suite case whose
  odometry reads g sets `imu_units_check: false`, as the JEPLO suites and the JEPLO case
  of `dynamic_obstacles.yaml` now do.
- The online Koide RKO-LIO profile (`koide_outdoor_hard_02b_online_rko.yaml`, used by
  `run_koide_public_bag.py`) sets `samplewise_gyro_prediction: true` and
  `max_tilt_correction_deg: 1.0` (#380). **Both need the maintained RKO-LIO fork at
  `05af44d` or later** (lidar_slam #733 or later builds it): rebuild RKO-LIO before the
  replay. An older fork build, such as the `7e91814` of the release checks up to
  v1.14.0, honours only the tilt limit, which then holds the mean-rate attitude guess
  and is worse than neither; the upstream rko_lio ignores both. While it runs,
  `ros2 param get /rko_lio_online_node samplewise_gyro_prediction` tells: a build
  without the key does not declare it.

The release adds three opt-in settings from the Koide `outdoor_hard_02b` crowd
benchmark, each left off because one run per seed does not show a gain to make it a
default: a nice value for the G2 search thread (#378; a G2 query was measured not to
starve the odometry), a robust release agreement for the seed correction guards (#379)
and a longer odometry seed gap before the guards warm up again (#382). It also adds the
IMU-unit check to the replay entry points (#379) and RKO-LIO's attitude prediction from
the integrated gyro samples to the online Koide profile, which ended the odometry breaks
of 3 of 15 live crowd runs (#380, #381).

- New opt-in `seed_correction_guard_odometry_gap_sec` (quickstart and config generator
  `--seed-correction-odometry-gap-sec`; default 1.0 s, as before): how long two
  odometry seeds (and the localizer's wait for the scan) must be apart before the seed
  correction guards warm up again. On Koide `outdoor_hard_02b` among people the scans
  stall for 1.0-2.0 s during the fast swing while RKO-LIO carries on; the warmup restart
  then left the per-scan and window guards off for 6-26 s and let alignments turn
  `map -> odom` by several degrees, which is how 4 of the 6 crowd losses of 2026-12-11/12
  with an intact odometry began. Live, 15 crowd seeds each: off lost 4 (each after such a
  restart), 2.5 s lost 1 (seed 12, by an accepted turn with the guards armed) and had no
  warmup restart in the swing; clean runs unchanged. One run per seed, so not a default:
  an odometry that jumps within such a gap is now held until the guards' release. See
  docs/benchmark.md, "Crowd losses in the swing: the guards' warmup after a stall".

- The online Koide RKO-LIO profile
  (`tools/readme_media/koide_outdoor_hard_02b_online_rko.yaml`, used by
  `run_koide_public_bag.py`) sets `samplewise_gyro_prediction: true` and
  `max_tilt_correction_deg: 1.0`, as lidar_slam's MID-360 profiles do since its #733:
  when a live run drops a scan or two during the fast swing of `outdoor_hard_02b`, RKO-LIO
  no longer keeps a tilt or heading step from its mean-rate attitude guess (rko_lio#48).
  **Needs the maintained RKO-LIO fork at `05af44d` or later**; an older fork build (such
  as the `7e91814` of the release checks up to v1.14.0) honours only the tilt limit, which
  is worse than neither. The `dynamic_obstacles.yaml` and `koide_outdoor.yaml` Koide cases
  take lidarslam's `rko_lio_mid360.yaml` and get the same keys with lidar_slam #733 or
  later. Live on the `dynamic_obstacles.yaml` Koide case (same RKO-LIO build, keys off /
  on, crowd seeds 1-15): 3 of 15 crowd runs broke without the keys (a tilt or heading
  step kept to the end, up to 30.7 m max error) and none of 15 with them; the localizer
  lost 3 of 15 on each side without an odometry break, which the keys do not change.
  Clean runs and two `run_koide_public_bag.py`
  replays each (RMSE 0.237-0.240 / 0.239-0.247 m, all passed) are unchanged. See
  docs/benchmark.md, "RKO-LIO attitude from the gyro samples".
- New opt-in robust release agreement for the seed correction guards:
  `seed_correction_guard_release_agreement_min_scans` (quickstart
  `--seed-correction-release-agreement-min-scans`, default 0 = all of the last
  `_scans` must agree, as before) releases toward an answer that only that many of
  them agree with, and `seed_correction_guard_release_agreement_rigid` (quickstart
  `--seed-correction-release-agreement-rigid`, default off) compares them as rigid
  corrections moved to the current seed, so a turned `map -> odom` gives agreeing
  answers while the sensor walks. In replay on Koide `outdoor_hard_02b`, 8 of 10 and
  rigid ended holds that `main` kept for 30 s or to the end (max 10.6 -> 3.0 m and
  4.3 -> 1.5 m with a synthetic heading jump) and added no wrong release with shifted
  odometry; live, no crowd seed or clean run got worse, but the one live crowd loss
  of `main` (seed 2) is not caused by the hold (its scans no longer fit) and did not
  recur in two `main` reruns, so it stays off. See docs/benchmark.md, "A robust
  release agreement".
- `tools/benchmark/run_benchmark.py` and `run_koide_public_bag.py` fail fast when the
  bag's IMU looks like it is in g (mean |a| of the first 100 messages under 3), with a
  pointer to the scaled bag (`--skip-imu-units-check` to play it anyway; suite cases
  can set `imu_units_check: false`, as the JEPLO suites, whose bags keep the driver's
  g, now do). New helper `scripts/bag_imu_units.py` reads sqlite3 bags directly and
  mcap bags through rosbag2_py.
- New opt-in `search_nice` (launch `g2_search_nice`, quickstart `--global-search-nice`,
  0-19, default 0 = unchanged): the G2 search runs on a thread of its own at that nice
  value. A search of 3-8 s on the 4-vCPU Koide crowd benchmark did not hold RKO-LIO's odom
  TF up by more than 0.65 s (0.34 s outside queries); the 3.7 s odometry gap of #376
  was not reproduced as starvation (the odom TF stops for up to 2 s at the same bag
  seconds with no query, where the bag itself lacks scans). The
  localizer's alignment time rose 22-29% during a query, and nice 19 did not clearly
  lower that, so it stays off. See docs/benchmark.md, "Does a G2 query starve the
  odometry?".
- `tools/benchmark/record_pose.py` also records every odom TF (`odom_tf.csv`) and
  `tools/benchmark/g2_starvation_report.py` correlates them, and the localizer's
  alignment time, with the G2 queries of a run.

### Validation

- The release check: two full Koide `outdoor_hard_02b` replays at 1x passed on
  `release/v1.15.0` (`main` at `05b38d2` plus the version bump), built without a build
  type, with ndt_omp_ros2 at `17ce1e1`, as for v1.14.0, and RKO-LIO from the maintained
  fork at `c92e6f5` (`05af44d` plus a CI change, Release; v1.14.0's check used
  `7e91814`), whose profile now sets the gyro keys of #380.
  - **Accuracy:** 0.243 and 0.240 m RMSE (0.170 and 0.169 m on the map), against
    0.242 m in both runs of v1.14.0 (0.170 m on the map).
  - **Coverage:** 100.0% diagnostic coverage in both.
  - **Alignment:** 17-19 ms at the median and 41-47 ms at p95, against 18 and 45-47 ms,
    on the same CPU model (2.10 GHz). v1.14.0 built and replayed on the same host with
    this release's RKO-LIO build and profile, so that only the localizer differed,
    interleaved with two more release runs, scored 0.247 and 0.241 m (0.170 m on the
    map) in 18 / 47 and 19 / 49 ms against 0.247 and 0.251 m (0.170 and 0.171 m) in
    18 / 46 and 20 / 50 ms for the release. With the gyro keys the overall RMSE varies
    from run to run, 0.240-0.251 m over the six runs, for both builds alike and off the
    map (0.169-0.171 m on it), and the release takes the same time as v1.14.0
    ([docs/koide-online-replay.md](docs/koide-online-replay.md#v1150-release-verification-2026-12-12),
    `docs/validation/v1.15.0-koide-20261212`).
  - **Resources:** the localizer used 0.52-0.57 cores on average (v1.14.0 on the same
    host: 0.57-0.60, the release 0.57-0.61) and held 208-216 MB anonymous memory in
    steady state.
- Boreas was not re-run: the fixture is not on the machine of the release check. The
  localizer profile it uses (`param/boreas_ndt_velodyne.yaml`) and every default of the
  node are unchanged since 1.14.0, which scored 0.132 m over the first 120 s, 0.127 m
  with `use_imu_preintegration: true`.
- The release check runs the localizer without quickstart and without the
  reinitialization supervisor, so the opt-in settings of this release (#378, #379, #382)
  are off in it; their results are the Koide crowd replays cited above, not re-run for
  the release. The IMU-unit check of #379 ran (and passed) in each replay.

## 1.14.0 - 2026-12-01

**Upgrading:** two behaviours change by default, both only for `quickstart.py` with
odometry prediction on (the odom TF discovered, or `--odom-tf-prediction`), under every
profile, and both can be turned off; two fixes change behaviour for everyone.
Without odometry prediction, and for the node, the config generator,
`param/mid360_legged.yaml` and `quickstart.launch.py` called directly, every setting
keeps its 1.13.0 default except those fixes, and every new setting defaults to off.

- Quickstart sets `seed_correction_guard_tilt_deg: 5.0` (#373): a scan whose
  registration would tilt `map -> odom` more than 5 degrees from where it was once the
  guards warmed up is rejected. It assumes the odometry carries the vertical; with a
  planar (wheel) odometry on ramps, restore with `--seed-correction-tilt-deg 0`.
- Quickstart sets `seed_correction_guard_odometry_jump_release_m: 0.3` (#366), with the
  agreement release on (its default of 4 with odometry prediction). To restore:
  `--seed-correction-odometry-jump-release-m 0`.
- The reinitialization supervisor's dropout waiver is bounded (#376): after an odom TF
  gap it releases an answer only within `odometry_dropout_max_speed_mps` (new, 5 m/s;
  0 = the unbounded waiver of 1.13.0) over the gap, plus the bridged motion, plus 2 m;
  a farther answer waits for a second one that agrees. A sensor carried faster than
  that through a gap needs a higher value.
- A global fix published at startup now takes the roll and pitch of the odometry at
  publication, not those of its scan (#368), and the seed guards' warmup no longer
  restarts for a gap the node made itself while aligning a slow scan (#369).
- The package depends on `vision_msgs` (#375, #374): `Detection3DArray` carries
  `dynamic_objects_topic` and the new detector's output. The build still works without
  it (the node then warns that the topic is ignored); install
  `ros-$ROS_DISTRO-vision-msgs` (rosdep does) to use them. CI builds the node on Foxy,
  Humble and Jazzy (Foxy's vision_msgs 2.x layout is handled at compile time); the
  detector needs vision_msgs 4 (Humble, Jazzy).
- **C API callers must rebuild:** `lidarloc_tracking` gained fields at its end (the
  degeneracy remapping's three in #360, the odometry jump release's three in #363, and
  `seed_correction_guard_tilt_deg` in #373) and `lidarloc_result` gained
  `degeneracy_remapped`, `degeneracy_dropped_m` and `horizontal_constraint`. Take the new
  fields from `lidarloc_default_tracking`, which leaves each off.

The release adds the opt-in solution remapping of degenerate alignments (#360), the
odometry jump release (#363, a quickstart default since #366), the tilt guard that
fixes the Koide `outdoor_hard_02b` 115-160 s loss (#373), exclusion of detected objects
from registration (#375) with a map-difference object detector (#374), dynamic
obstacle tools for your own bags and a walking crowd (#370, #371), the negative result of
tracking-based prefiltering (#372), and fixes to
the startup roll and pitch (#368), the guards' warmup (#369) and the reinitialization
dropout waiver (#376).

**Fixed: a reinitialization reset onto a wrong G2 answer after a short odometry
stall.** After an odom TF gap of more than 2 s in the last 120 s, the reinitialization
supervisor reset on a single G2 answer without the second, agreeing one it otherwise
waits for (the dropout waiver, kept for a sensor carried while covered). On a Koide
`outdoor_hard_02b` crowd run, RKO-LIO stopped for 3.7 s while G2 searched; 18 s later,
with the bridged pose 0.1 m from the ground truth, an answer 63 m off (score 0.33,
registration fitness 4.05) passed every other gate and was published. Seed motion
compensation then moved it 61 m on a "velocity" from two answers 100 m apart (the
earlier one withheld as aliased), although the reset was stamped with its scan and the
localizer carries such a reset to the present by odometry: the run was lost, 64 m at
most. Now:

- the waiver releases an answer only within reach of the bridged pose before the first
  gap: `odometry_dropout_max_speed_mps` (new supervisor parameter, default 5 m/s; 0 =
  the unbounded waiver) over each gap, plus the bridged motion between and after the
  gaps, plus 2 m. A farther answer waits for a second one that agrees after odometry,
  as without a dropout, and the log says so (`... but the answer is N m from the bridged
  pose before the gap ...`). A carried sensor (Koide `outdoor_kidnap`: up to 2.5 m/s)
  stays within it;
- with an odom bridge pose at the answer's scan stamp, seed motion compensation is
  skipped (`the localizer carries the reset from its scan stamp by odometry`); without
  odometry it is unchanged.

A replay of the run's logged supervisor inputs (G2 answers, odom TF gap, bridged pose)
reproduces the published reset to the centimetre on the old code and withholds it now
(`test_dropout_waiver_is_bounded_by_the_motion_the_gap_can_hide`). In the synthetic
comparison ([experiments/odometry_dropout_confirmation](experiments/odometry_dropout_confirmation/README.md#a-reach-bound-on-the-waiver-2026-11-30))
the bounded waiver passes every fixture the old one passed, with the same recovery
times, and both 02b fixtures where the answer after a gap was wrong. Not measured on
`outdoor_kidnap_b` (not on this machine)
([measured](docs/benchmark.md#a-reinitialization-reset-to-a-candidate-28-m-away-2026-11-30)).

**New: exclude detected objects from registration (`dynamic_objects_topic`, off by
default).** Given a `vision_msgs/Detection3DArray` topic (stamped with the scan the
detections came from; boxes in the map frame or any frame with TF), the node leaves
the scan points inside the boxes, grown by `dynamic_objects_margin_m` (0.3), out of
every alignment attempt of a scan, the NDT initializer and the local reacquisition,
after deskew and the voxel filter and before the map-distance prefilter. Boxes in the
map frame are moved into the scan by the scan's seed; other frames go through TF (from
the detection's stamp to the scan's, across the odometry frame). A scan uses the array
stamped nearest to it within `dynamic_objects_max_age_sec` (0.5); detections scored
below `dynamic_objects_min_score` (0) are dropped; a scan that would lose more than
`dynamic_objects_max_excluded_ratio` (0.5) of its points, or keep fewer than
`min_registration_points`, is aligned whole. The subscription has its own callback
group. `/alignment_status` gains `dynamic_objects_status`, `dynamic_objects_boxes`,
`dynamic_objects_excluded_points` and `dynamic_objects_age_sec` (also kept by
`tools/benchmark/record_pose.py`); `quickstart.py` and
`create_lidar_localization_config.py` gain `--dynamic-objects-topic`. The box test is a
header without ROS types (`dynamic_object_exclusion.hpp`, unit-tested). The package now
depends on `vision_msgs` (Foxy's 2.x message layout is handled at compile time;
built and tested on Jazzy only here); a build without it still works and the
node warns that the topic is ignored. Measured on the Koide crowd (150 people, 32% of
the points) with an oracle built from the simulator's obstacle points: perfect boxes
took every run to the clean runs' median (0.08-0.10 m against 0.14-0.15 m, p95
0.30-1.41 m against 0.67-4.6 m, 7 runs each); degraded ones (30% missed, 0.3 m noise,
0.1 s late, in the map frame) gave about half of that, and one of their runs was lost by
a wrong reinitialization in the stretch every arm rejects. The crowd seeds 4 and 5 lost
in the tilt-guard runs tracked here with and without the exclusion (2 runs each), so
whether it prevents that loss is not shown. Quickstart defaults are unchanged
([benchmark](docs/benchmark.md#excluding-detected-objects-from-registration-2026-11-30),
[how](docs/dynamic_obstacles.md#excluding-detected-objects)).

**Upgrading / behaviour change for anyone running `quickstart.py` with an odometry
TF:** with odometry prediction on (discovered or `--odom-tf-prediction`), quickstart
now also sets `seed_correction_guard_tilt_deg: 5.0`, under every profile
(`--seed-correction-tilt-deg`; 0 without odometry prediction). Once the seed correction
guards have warmed up after the initial pose, a scan whose registration would tilt
`map -> odom` more than 5 degrees from where it was then is rejected
(`seed_correction_tilt_guard_rejected`, below). It assumes the odometry carries the
vertical, as a lidar-inertial odometry does; with a planar (wheel) odometry on ramps,
or any odometry without a real roll and pitch, turn it off:

```bash
quickstart.py ... --seed-correction-tilt-deg 0
```

An explicit flag wins; the `Settings:` line and the head of the generated parameter
file show the value and its source. The node parameter defaults to 0 (off), and so do
the config generator (`create_lidar_localization_config.py`, `--seed-correction-tilt-deg`
with `--odom-tf-prediction`), `param/mid360_legged.yaml` and `quickstart.launch.py`
called directly. The benchmark suites that run with odometry get it; add the flag
above to a suite's `quickstart_args` to compare with earlier results.

**Fixed: Koide `outdoor_hard_02b` lost at 115-160 s by a tilted registration (the
"rejection streak while the odometry drifts").** Where the walker swings the handheld
MID-360 by 15-80 degrees at up to 150 degrees per second (106-121 s), single scans
(smeared, no deskew) registered with 10-33 degree roll and pitch errors and good
fitness, and the guards, which check translation and yaw only, accepted them. The tilt
went into `map -> odom`; the odometry, right to 0.1-0.4 m, carried the pose 20 m on,
and the tilt turned that into a vertical error growing 0.15-0.5 m per second (median
height error 9-13 m in the lost runs). The registrations that pointed back were
rejected as corrections beyond 0.3 m, and at the guards' release as disagreeing (they
grow with the distance), until the walker stopped at 136 s: runs whose height error was
then within NDT's reach recovered, the others were lost. RKO-LIO did not drift there in
8 of 9 runs with its TF logged. The new **tilt guard** (`seed_correction_guard_tilt_deg`, 0 = off;
quickstart 5 with odometry prediction) keeps the vertical of `map -> odom`: the map's
z axis turned by the rotations of the corrections accepted since the guards first
warmed up after an initial pose must stay within that many degrees of where it was. An
odometry-seeded scan whose correction would take it further is rejected with
`seed_correction_tilt_guard_rejected` (warn), which counts as a seed correction guard
rejection (the guards' release after 30, with the release agreement of 10 scans, lets
it go, and a scan accepted then is the new reference). Unlike the other guards it is
kept through the warmup after an odometry seed gap: the odometry keeps its vertical
there. Neither early release lets a tilt beyond it through. It lives in `ScanTracker`,
so the node and `lidarloc_localize` share it; `lidarloc_tracking` gained
`seed_correction_guard_tilt_deg` at its end (0 from `lidarloc_default_tracking`), so C
API callers must rebuild. Measured on Koide `outdoor_hard_02b` (RKO-LIO, quickstart
defaults): in a deterministic replay of the inputs of two lost clean runs (the bag's scans
and the runs' logged odometry) the pose tracked with the guard (median 0.09-0.10 m, max
1.4-2.6 m) where it was lost without (3.9-6.8 m median); live, every run kept the
height within 2.5 m at 136 s (up to 7.5 m before) and the three clean runs tracked with
a p95 of 0.27-0.46 m (0.30-0.94 m before). It does not hold the heading: two of five
crowd seeds were still lost, by a heading error that grew while the guards held it,
as on `main` (one drifting, one lost), and where the height no longer hides it that
heading error shows: in two replayed clean inputs the max went from 1.44 m to 2.4-2.5 m
(p95 down from 0.48-0.60 to 0.33-0.38 m). When the odometry's own vertical breaks, the
guard holds the right corrections until the release (one replayed input: 2.3 m max
against 1.45 m). On the Go2 cross-session suite (15 cases) it never let a start go wrong (14 initialized,
1 manual pose) and kept every run within 0.65 m; it rejected about 5% of the scans on
the EIL_Box map, with no streaks and the same or lower errors than `main` there. Unit
tests: `test_measurement_gate_policy`, `test_scan_tracker` (the reference, chains of
small tilts, odometry seed gaps, the release), the quickstart and config tests
([measured](docs/benchmark.md#the-115-130-s-rejection-streak-on-outdoor_hard_02b-2026-11-30)).

**Upgrading / behaviour change for anyone running `quickstart.py` with an odometry
TF:** with odometry prediction on (discovered or `--odom-tf-prediction`) and the
agreement release on (its default of 4 with odometry prediction), quickstart now also
sets `seed_correction_guard_odometry_jump_release_m: 0.3`, under every profile
(`--seed-correction-odometry-jump-release-m`; 0 without odometry prediction or with
`--seed-correction-agreement-release-scans 0`). The seed correction guard then also
accepts an agreeing correction that undoes a jump of the odometry itself (below). To
get the old behaviour back:

```bash
quickstart.py ... --seed-correction-odometry-jump-release-m 0
```

An explicit flag wins; the `Settings:` line and the head of the generated parameter
file show the value and its source. The node parameter defaults to 0 (off), and so do
the config generator (`create_lidar_localization_config.py`),
`param/mid360_legged.yaml` and `quickstart.launch.py` called directly. The benchmark
suites that run with odometry get it; add the flag above to a suite's
`quickstart_args` to compare with earlier results.

**New: a moving-object detector that uses the localizer's pose, and a joint score of
localization and perception.** `map_diff_object_detector.py` (`ros2 run`, or
`ros2 launch lidar_localization_ros2 map_diff_object_detector.launch.py`; needs
`vision_msgs` 4) compares each scan with the localizer's map at the scan's pose
(`map -> sensor` from TF, else the odometry prediction), tracks what is off the map and
publishes the moving objects as a `vision_msgs/Detection3DArray` (`dynamic_objects`, map
frame, one box per track) and their points (`dynamic_points`); `mode:=filter` also
republishes the scan without them. It is the prefilter experiment of docs/benchmark.md
(`dynamic_object_filter.py`), productised and moved to `tools/perception/`. The injector's `--objects-topic` publishes
the injected people as ground-truth boxes, and `run_benchmark.py --detector ARGS` scores
the detector next to the localization (object precision and recall, ID switches, centre
error, latency, point precision and recall, split by whether the localization error is
under 0.3 m). See [docs/perception.md](docs/perception.md) and the measurement in
[docs/benchmark.md](docs/benchmark.md#map-difference-object-detection-with-the-localizers-pose-2026-11-30).

**New: the odometry jump release of the seed correction guards, a quickstart default
with odometry prediction.** The node parameter keeps 0 (off), and so do the config
generator, `param/mid360_legged.yaml` and `quickstart.launch.py`. Quickstart turns it
on with 0.3 when odometry prediction and the agreement release are on; set
`seed_correction_guard_odometry_jump_release_m` on the node to use it elsewhere. It
needs odometry prediction and the agreement release. The agreement release
(1.13.0) lets go of an offset that accepted alignments made; an offset the odometry
made itself (it jumps) looked like an alias to it and waited for the guards' release
after 30 rejections, or longer when an alias took over meanwhile. With
`seed_correction_guard_odometry_jump_release_m` > 0 and the agreement release on, the
odometry-seeded scans are watched for a jump: the seed's horizontal motion since the
previous scan differs from what the velocity of the scans before predicts by at least
that much (a residual of half of it is held and added to the next scan's, since a scan
stamped between two odometry updates sees part of the step). A correction beyond the
per-scan guard is accepted when it agrees with the last K - 1 rejected ones (the
agreement release's test) and, added to the jumps within
`seed_correction_guard_odometry_jump_release_window_sec` (5 s) and the corrections
accepted since, leaves at most `_tolerance_m` (0.2 m). It reports
`seed_correction_guard_odometry_jump_released` (warn), must pass the fitness gate, and
lives in `ScanTracker`, so the node and `lidarloc_localize` (from the seeds the caller
passes) share it. With 0 the gate makes the same decisions as before.
`lidarloc_tracking` gained three fields at its end (0 = off from
`lidarloc_default_tracking`), so C API callers must rebuild.

Measured on replays with injected odometry faults (Go2 JEPLO and Koide
`outdoor_hard_02b`, RKO-LIO, 3 runs per fault, against v1.13.0): it released 17 times,
all right (each put the pose within 0.1 m of the truth). The 0.6 m steps on EIL_Box
came back after 0.4-2.4 s instead of 3.1-8.7 s (twice not within 30 s), the 0.8 m
steps after 0.3 s (Koide) and 0.5-2.8 s (EIL_Stairs) instead of 3.0 and 3.0-3.7 s; on
the Koide 0.6 m and diagonal steps it released in 1 and 2 runs of 3 and recovery was
about as on v1.13.0.
Drifts are not jumps: the Koide drift came back after 4.9-5.1 s against 4.5-4.9 s (no
release there), and two small steps on EIL_Stairs went over 0.3 m in 2 of 3 runs
against 1 and 0. A 1 m step on EIL_Box, from which NDT answers aliases, is mostly not
helped. On the 15 cross-session cases, Koide clean and the obstacle stress runs it
never acted; those differ from v1.13.0 only by run-to-run variation, which on Koide
02b at 120-155 s was large (5 of the 15 runs of that sequence, clean and with faults,
more than 2 m off against 1 of 15, three of the five with no release at all before). Not covered: real (not injected) odometry
jumps, yaw-only jumps, other odometry sources
([docs/benchmark.md](docs/benchmark.md#releasing-toward-an-odometry-jump-the-odometry-jump-release)).
Re-run live with the detector as committed (`a2b98e7`, same harness): it released 21
times, all right. 20 of the releases came after injected faults (0.32-1.05 m to
0.00-0.09 m off). One came at a real RKO-LIO jump of about 0.3 m on Koide 02b, taking
the pose from 0.36 to 0.09 m. The 0.6 m steps on EIL_Box came back after 0.4-2.4 s.
The 0.8 m step on Koide came back after 0.3 s, and the Koide diagonal step after
1.2-2.0 s in all 3 runs. The 1 m step on EIL_Box was released in 2 of 3 runs, and the
small EIL_Stairs steps did not go over 0.3 m within 3 s of the fault. Three EIL_Box drift runs stayed off
for more than 30 s with no release: the drift is injected along the odom x axis, and in
those runs it pointed along the room in the map, where NDT answers aliases. Three more J
runs came back after 2.0-3.9 s, one of them with a right release. It never acted in 12
cross-session, 4 obstacle and 21 clean Koide runs, and an emulation on the per-scan
logs finds its condition nowhere else. It still stays opt-in. On Koide 02b at
120-155 s, 6 of 20 clean runs with it went more than 2 m off, against 1 of 24 runs of
the same build without it, interleaved. The rule never acted in those runs, so the gate
decided as without it. The same failure happens without it: the pose is held off while
NDT's corrections there disagree and the odometry carries it
([docs/benchmark.md](docs/benchmark.md#re-run-live-with-the-detector-as-committed)).
A deterministic replay explains the difference. It fed three new live runs' scans and
logged RKO-LIO odom TF through `lidarloc_localize` with it at 0 and at 0.3, with the
node's gate settings and odometry seeds. It shows that the rule changes nothing unless
it releases: the replays were bit-identical scan by scan in decision, pose, seed and
gate state, and none released. That includes a J off run that went off at 130.7 s,
which the replay reproduced decision for decision and which goes off the same way with
the rule on. The rule adds about 0.05-0.09 µs per scan. What differs between live runs
is their inputs: RKO-LIO's odometry, and the scans the node drops (a gap over 1 s
restarts the guards' warmup)
([docs/benchmark.md](docs/benchmark.md#deterministic-replay-the-same-inputs-with-and-without-j)).

**Fixed: a slow scan among people restarted the seed guards' warmup.** With odometry
prediction the node restarts the guards' warmup when two scans seeded by the odometry
are more than 1 s apart. It counted the scans it dropped itself while it aligned a slow
scan: among people NDT can take 1-1.5 s. The dragged alignments after it then went
through, and each one kept the guards in their warmup. On Koide `outdoor_hard_02b` with
synthetic people or vehicles on 29% of the points, every run on the quickstart defaults
was lost this way (4 of 4). Now the warmup restarts only when the node also waited more
than 1 s for the scan, or a scan in between came without an odometry seed. Each restart
logs `odometry seed gap of ... s (the localizer waited ... s for this scan): the seed
correction guards warm up again`. With the fix, 3 of 4 such runs tracked (0.10-0.11 m
median), and 1 of 3 at 44%. Nothing changes without a gap over 1 s; no Go2 run of the
stress test had one
([docs/benchmark.md](docs/benchmark.md#re-measured-with-the-quickstart-defaults-of-2026-11-29)).

**Experiment (negative result): removing tracked moving objects before registration.**
`tools/benchmark/dynamic_object_filter.py` (`run_benchmark.py --prefilter ARGS`) tracks
what is off the map in each scan and removes the moving objects before the localizer
sees the scan. It finds the people well while the pose is good and makes the alignments
faster, but on Koide `outdoor_hard_02b` with 150 walking people (5 seeds) it tracked 1
run where no filter tracked 4 and the map-distance prefilter 2, and lost a clean run once.
Nothing in the node uses it
([docs/benchmark.md](docs/benchmark.md#removing-tracked-moving-objects-before-registration-2026-11-30)).

**New: dynamic obstacles on your own bag, without ground truth.** The obstacle
injector is installed (`ros2 run lidar_localization_ros2 dynamic_obstacles.py`, and
`launch/dynamic_obstacles.launch.py`) and has a user guide,
[docs/dynamic_obstacles.md](docs/dynamic_obstacles.md). `--reference-frame odom` places
the obstacles from the sensor's pose in TF at each scan, so no ground-truth file is
needed. Online the scenarios do not look ahead along the route: `pedestrians` simulates
each 0.1 s step once the poses reach it and shows people 0.1 s late, `crowd` and
`crossing` start each episode from the pose at its start, and `parked` is refused.
`--save-trajectory` writes the poses used, for a later run with `--gt`. `--sensor`
picks an approximate scan pattern (`mid360`, `velodyne_vlp16`, `velodyne_hdl32`,
`velodyne_vls128`, `ouster_os1_64`, `ouster_os1_128`, `hesai_xt32`). With `--gt` the
clouds are the same as before.

**New: a walking crowd in the dynamic-obstacle stress test.**
`tools/benchmark/dynamic_obstacles.py --scenario pedestrians --people N` simulates N
people who persist for the whole run instead of the `crowd` scenario's people, who are
drawn again every 10 s and chosen scan by scan to reach `--fraction`. They walk at
0.5-1.5 m/s, turn and stop now and then, keep apart and clear of the sensor, turn or
stop at map structure, stand on the map's ground under them, and are moved ahead of the
sensor once far behind it, never within 12 m. All are rendered; `--fraction` is
refused. The simulation runs on a fixed 0.1 s grid from the trajectory's start, so it
does not depend on the scan rate or the replay's start. The other scenarios, `crowd`
included, give the same clouds as before. On Koide 02b with 150 people (31% of the
points) the seed-guard fix above tracked 2 of 3 seeds and `main` none
([docs/benchmark.md](docs/benchmark.md#a-walking-crowd-2026-11-29)).

**New: human-shaped people in the dynamic-obstacle stress test.**
`tools/benchmark/dynamic_obstacles.py --person-shape human` renders a pedestrian as a
body of boxes (legs, torso, shoulders, arms and head, 1.6-1.8 m tall, legs and arms
swinging as it walks) instead of a 0.5 × 0.5 × 1.7 m box. It is cast and sampled like a
box. The default stays `box`, which gives the same clouds as before; vehicles keep their
boxes.

**Fixed: a global fix published after the sensor tilted kept the old roll and pitch.**
The startup moved a global fix from its scan to now by planar odometry and kept the
roll and pitch its scan was levelled with. In the EIL_Box recording the handheld rig
pitches 33 degrees in the 0.57 s between a scan and its fix, so the published pose was
34 degrees tilted. It now takes the roll and pitch from the odometry at publication,
turned by the fix's yaw offset (`quickstart_model.move_pose_by_odometry`); the position
moves as before. Nothing changes when the base did not tilt. This alone does not stop
the slide of that start on the default settings (the guards' warmup accepts it); with
`--trusted-global-start-std-m 0.1` a replay of it now tracks within 0.61 m instead of
ending 4.3 m off. See docs/benchmark.md, "A late fix at the EIL_Box step down".

**New: odometry faults in benchmark replays.** `run_benchmark.py --odom-fault ARGS`
(or a case's `odom_fault:`) relays the odometry's TF through
`tools/benchmark/odom_fault.py`, which adds a step (translation and yaw about the
robot) or a drift from a given time and logs the offset (`odom_fault.csv`)
([docs/benchmark.md](docs/benchmark.md#odometry-faults-in-a-replay)).

**New, opt-in: solution remapping of degenerate alignments.** In a corridor or a tunnel the
walls pin the pose across it but not along it, and NDT's correction along it is noise the
scan cannot confirm; kept scan after scan, it slides the pose along the corridor in steps
below the seed correction guards' limits. With `enable_degeneracy_remapping` (default off),
when NDT_OMP's Hessian is weakest along a horizontal translation with less than
`degeneracy_remapping_weak_ratio` (0.05) of its strongest eigenvalue, the correction's
component along it is dropped and the pose keeps the prediction's position along the
corridor (`degeneracy_remapping_policy.hpp`, in `scoreAlignment`; the C API's
`lidarloc_tracking` fields of the same names, with `degeneracy_remapped` and
`degeneracy_dropped_m` in the result). Found in Robot Native Engine's simulated 300 m road
tunnel, where it took lidar_localization_ros2's tracking from 95 m at worst to 2.9 m; in the
C API test's corridor NDT slid 0.12 m along it from a seed 0.3 m off, and with remapping it
keeps the seed's 0.3 m while correcting the 0.2 m across.
`degeneracy_remapping_min_horizontal_constraint` (default 0, off; any backend) also drops
the correction along every horizontal direction the map's surfaces under the scan pin less
than that: the eigenvalues of the summed horizontal parts of their normals over the scan's
point count (`RegistrationEngine::horizontalConstraint`, `registration_fitness.hpp`). On bare
ground they are both zero, where NDT's cells pin the scan to their lattice and its Hessian
reports it well constrained (Robot Native Engine's fields: NDT stopped 0.5-2.6 m off).

On recorded data (Koide `indoor_hard_01`, an Azure Kinect in corridors;
`experiments/degeneracy_remapping_koide`), seeded 2 cm from the truth, NDT without
remapping moved 398 of 2378 clouds more than 10 cm away; remapping by the Hessian left 314,
and with `degeneracy_remapping_min_horizontal_constraint: 0.02` 227. Tracked with the inlier
gate on (`min_inlier_ratio: 0.6` within 0.2 m; without it every configuration lost the
sequence where its clouds do not fit the map), the position RMSE drops from 0.20 m to 0.08 m.
It stays opt-in: it keeps the seed's position along the directions it drops, which suits an
odometry seed, not a coarse guess.

**Docs:** the troubleshooting guide's inlier ratio section and sensor notes cover an
indoor depth camera (Koide `indoor_hard_01`, an Azure Kinect): clouds of what the map
lacks converge under the score threshold, and only `min_inlier_ratio` (0.6 within
`inlier_ratio_distance_m: 0.2` there) rejects them.

### Validation

- The release check: two full Koide `outdoor_hard_02b` replays at 1x passed on
  `release/v1.14.0` (`main` at `563ccff` plus the version bump), built without a build
  type, with ndt_omp_ros2 at `17ce1e1`, as for v1.13.0.
  - **Accuracy:** 0.242 m RMSE in both (0.170 m on the map), as for v1.13.0.
  - **Coverage:** 100.0% diagnostic coverage in both.
  - **Alignment:** 18 ms at the median and 45-47 ms at p95, against 16-17 and 41 ms, on
    the same CPU model (2.10 GHz). v1.13.0 built and replayed on the same hosts,
    interleaved with two more release runs (two pairs, one per host, as the container
    restarted between them), measured 17 / 42 and 15 / 38 ms against 16 / 42 and
    14 / 35 ms for the release, with the same accuracy, so the difference is the host,
    not the release
    ([docs/koide-online-replay.md](docs/koide-online-replay.md#v1140-release-verification-2026-12-01),
    `docs/validation/v1.14.0-koide-20261201`).
  - **Resources:** the localizer used 0.54-0.56 cores on average (v1.13.0 on the same
    hosts: 0.46-0.53, the release 0.44-0.51) and held 208 MB anonymous memory in steady
    state.
- Boreas, `param/boreas_ndt_velodyne.yaml` on the release build: 0.132 m RMSE over the
  first 120 s, 0.127 m with `use_imu_preintegration: true`, every scan accepted, as on
  1.13.0.
- Both checks run the localizer without quickstart and without the reinitialization
  supervisor, so the new quickstart defaults with odometry prediction (#366, #373), the
  bounded dropout waiver (#376) and the opt-in features (#360, #375) are off in them;
  their results are the Koide, Go2 and synthetic replays cited above, not re-run for
  the release. The C API is covered by its unit tests.

## 1.13.0 - 2026-11-28

**Upgrading:** two behaviours change by default, both only for `quickstart.py` with
odometry prediction on (the odom TF discovered, or `--odom-tf-prediction`), under every
profile. Without odometry prediction, and for the node, the config generator,
`param/mid360_legged.yaml` and `quickstart.launch.py` called directly, every default is
as in 1.12.0, and every other new setting (the map-distance prefilter
`map_distance_filter_m` among them) defaults to off.

- Quickstart turns on the seed correction window guard (`--seed-correction-window-sec
  2.0`, which also sets the release agreement to 10 scans), suppresses G2 candidates
  within 1.5 m instead of 3.0 m (`--global-nms-radius-m`) and turns on the near-alias
  startup rule (`--global-consensus-near-alias-samples 3`) (#350). To restore:
  `--seed-correction-window-sec 0 --global-nms-radius-m 3
  --global-consensus-near-alias-samples 0`.
- Quickstart sets `seed_correction_guard_agreement_release_scans: 4` (#359): the seed
  correction guard accepts a correction it would reject once the last 4 rejected
  corrections agree on it and it takes the pose back to the odometry. To restore:
  `--seed-correction-agreement-release-scans 0`.

Explicit flags win, and the `Settings:` line shows each value's source. The benchmark
suites that run with odometry get both; add the flags above to a suite's
`quickstart_args` to compare with earlier results. The C API (`core_c_api.h`,
`lidar_localization_core`) is new in this release; programs built against it from an
earlier `main` must rebuild, because `lidarloc_tracking` and `lidarloc_result` grew
(the map-distance prefilter, the agreement release and the NDT score Hessian; take the
new fields from `lidarloc_default_tracking`).

**Upgrading / behaviour change for anyone running `quickstart.py` with an odometry
TF:** with odometry prediction on (discovered or `--odom-tf-prediction`), quickstart now
also sets `seed_correction_guard_agreement_release_scans: 4`, under every profile
(`--seed-correction-agreement-release-scans`; 0 without odometry prediction). The
seed correction guard then accepts a correction it would reject once the last 4
rejected corrections agree on it and it takes the pose back to the odometry (below).
To get the old behaviour back:

```bash
quickstart.py ... --seed-correction-agreement-release-scans 0
```

An explicit flag wins; the `Settings:` line and the head of the generated parameter
file show the value and its source. The node parameter defaults to 0 (off), and so do
the config generator (`create_lidar_localization_config.py`),
`param/mid360_legged.yaml` and `quickstart.launch.py` called directly. The benchmark
suites that run with odometry get it; add the flag above to a suite's
`quickstart_args` to compare with earlier results. `lidarloc_tracking` gained its fields
at the end (0 = off from `lidarloc_default_tracking`), so C API callers must rebuild.

**New: the agreement release of the seed correction guards.** Once the pose is 0.3-0.8 m
off, the per-scan guard rejected the corrections back, and a scan accepted near the
wrong pose started its 30-scan release over. With
`seed_correction_guard_agreement_release_scans` K > 0, a scan whose horizontal
correction is beyond the guard is accepted when its map-frame correction agrees with
each of the last K - 1 rejected ones (`_translation_m` 0.15 m, `_yaw_deg` 2 degrees,
none older than `_window_sec` 1 s; corrections move with any scan accepted in between)
and, added to the corrections accepted within `_drift_sec` (5 s), leaves at most
`_drift_tolerance_m` (0.25 m), i.e. it undoes a slide of accepted alignments. It reports
`seed_correction_guard_agreement_released`. It is in `ScanTracker`, so the node and
`lidarloc_localize` share it. Chosen from the logged runs of the map-distance
evaluations: agreement alone takes steady aliases as often as true offsets (on 17
runs logged with directions, 19 right and 18 wrong releases; the EIL_Box scans answer
1.3-2.2 m along the room for seconds in nearly every run), while the drift condition
passes 78 of 117 right per-scan rejections and none of 485 wrong ones. Measured with
RKO-LIO odometry prediction (3 runs or seeds per case, 84 runs): 8 releases, none
wrong (6 took 0.26-0.39 m offsets to 0.01-0.10 m, 2 came in runs already lost);
cross-session 40 / 0 / 5 initialized / wrong / manual against 39 / 0 / 6, stretches
over 0.3 m for more than 1 s 1 against 4; 60 of 66 runs never released and so decided
every scan as before. It does not release toward an offset the odometry made (a jump,
or drift while the guards held). 0.07 µs per scan
([docs/benchmark.md](docs/benchmark.md#releasing-toward-the-odometry-the-agreement-release),
[docs/troubleshooting.md](docs/troubleshooting.md#common-message-values)).

**New: global localization in `lidar_localization_core`.** The G2 engine "bbs3d" search
over the whole map, with each candidate refined by the registration and the decision of
local re-acquisition, is `GlobalLocalizer` (`global_localization.hpp`). The C API runs it as
`lidarloc_global_localize`: the pose of a scan anywhere in the map, with no prior, for a
start or a robot that is lost. The core now builds 3D-BBS's voxel maps (`third_party/bbs3d`,
MIT) and installs their headers and notice. No node parameter, topic or behaviour changed.

**New: local re-acquisition, the NDT Hessian and the map-distance prefilter in the C
API.** The search the node runs after an odometry-bridged outage
(`enable_local_reacquisition`) moved into `lidar_localization_core` as
`proposeLocalReacquisition` (`local_reacquisition.hpp`), which the node now calls. The C
API runs it in `lidarloc_localize` (`lidarloc_set_reacquisition`), on an occupancy grid
generated from the map instead of a map file. `lidarloc_localize` also applies the
map-distance prefilter as the node decides it (new `lidarloc_tracking` fields), which it
skipped before. `lidarloc_result` adds the NDT_OMP score Hessian (`score_hessian`), from
which a caller can estimate the pose covariance
([docs/core.md](docs/core.md)). No node parameter, topic or behaviour changed; the C
structs grew, so C API callers must rebuild.

**Evaluated, not changed: letting the map-distance prefilter go of an offset the seed
guard defends.** Two ways, each tied to the seed guards' rejections and released after
5 accepted scans in a row, were measured against the A/B below (3 runs or seeds per
case): widening the distance to the rejected correction plus `map_distance_filter_m`,
and also keeping the points near the map at the rejected pose. Both removed the slides
on the two Go2 cases where the filter had slid (0 of 6 runs each, against 2 of 6), and
widening kept the 15 Go2 cross-session cases within the filter-off spread at p95 (3
stretches over 0.3 m for more than 1 s, against 4 off and 7 with the filter). But
widening let people back in and lost the Koide crowd on 29% of the points in 3 of 3
runs, and the two poses lost 2 of 3 clean Koide `outdoor_hard_02b` runs where the filter
alone lost none, so neither was merged. Re-runs the same day also showed that the Koide
gains measured below do not repeat reliably: `outdoor_hard_01a` with odometry is
decided by gaps in its data (the filter alone sat 1.3-5.3 m off in 2 of 3 re-runs), and
the 29% crowd tracked in 1 of 3 re-runs. Documented in
[docs/benchmark.md](docs/benchmark.md#letting-go-of-an-offset-the-seed-guard-defends);
no parameter, default or behaviour changed.

**Evaluated, not changed: the map-distance prefilter stays opt-in under quickstart's
odometry defaults.** An A/B of `--map-distance-filter-m 0.5` against off, with
odometry prediction and quickstart's other odometry defaults on (3 runs or seeds per
case, RKO-LIO, MID-360): no wrong start, manual pose or loss it caused; on Koide
`outdoor_hard_02b` p95 0.30-0.32 m instead of 0.41-0.46 m, no repeat of a 2 m loss on
`01a` (1 of 3 runs without it), Koide with a crowd on 29% of the points tracked
instead of lost (3 of 3 without it), and the Go2 crowd at 43% no longer lost once in
three; 4-6 ms per scan at the median on 4 threads. But on the 15 Go2 cross-session
cases it slid 0.7-1.2 m in 2 of 45 runs where no run without it did (stretches over
0.3 m for more than 1 s: 7 against 4, 21.9 s against 7.2 s), once more among parked
cars, and the 44% Koide crowd, lost either way, went farther with it: with the pose
already 0.4-0.8 m off, the filter keeps the points that agree with it while the seed
guard rejects the corrections back. Documented in
[docs/benchmark.md](docs/benchmark.md#why-it-is-not-a-quickstart-default) and
[docs/troubleshooting.md](docs/troubleshooting.md#symptom-tracking-is-lost-among-people-and-vehicles-dynamic-obstacles);
no parameter, default or behaviour changed.

**New: the per-scan tracking in `lidar_localization_core`.** The prediction state and
the measurement gate's state (settled accepts, the windowed seed correction guard, the
release agreement), with the gate's decision, the seed metrics and the scoring of an
alignment, moved out of `PCLLocalization` into `lidar_localization::ScanTracker` and
`scoreAlignment` (`scan_tracker.hpp`). The node runs the same code through them. The C
API adds `lidarloc_localize`: one scan through the node's flow without the IMU (seed,
NDT initializer, alignment, retry from the last accepted pose, measurement gate, update
of the pose and the prediction), with `lidarloc_set_initial_pose` and
`lidarloc_set_tracking` ([docs/core.md](docs/core.md)). No parameter, topic or
behaviour changed.

**Fix (stress test): obstacles stand on the map's ground.** `dynamic_obstacles.py`
estimated the sensor height from the scan, and for the upright handheld MID-360 on Koide
found 0.12 m instead of 1.30 m, so its people floated 1.2 m up, into global
localization's height band. With `--map` (and no `--ground-z` or `--sensor-height`) it
now takes the height from the map under the first pose. Re-measured with 3 seeds, Koide
`outdoor_hard_02b` started among crowds on 13% and 29% of the points in 3 of 3 runs and
on 43% in 2 of 3 (earlier: not at all), with or without a height band at 2 m above the
ground. The Go2 startup failure stands: 1 of 6 runs at 11-15%, 0 of 12 at 26-44%. A
height band above the ground, scoring only those points, removing compact clusters and
trimmed fitness did not help it (its upside-down sensor sees almost nothing above
people); no runtime change. `run_benchmark.py --play-duration SEC` plays only the
start of each bag, and `g2_offline_probe.py --inject ARGS` renders obstacles into its
scans ([docs/benchmark.md](docs/benchmark.md#g2-startup-among-obstacles)).

**New, opt-in: the map-distance prefilter for scans with people and vehicles the map
lacks.** `map_distance_filter_m` (default 0: off; quickstart `--map-distance-filter-m`)
aligns only the scan points within that distance of the map at the predicted pose, so
obstacles neither drag NDT nor fail `min_inlier_ratio`. The distance grows with the time
since the last accepted scan (`map_distance_filter_growth_m_per_s`), the filter stays off
past `map_distance_filter_max_m`, for `map_distance_filter_warmup_accepts` accepted scans
after an initial pose and for retries from other seeds, and a scan that would keep less
than `map_distance_filter_min_kept_ratio` of its points is aligned whole. It lives in
`lidar_localization_core` (`RegistrationEngine::setSourceNearTarget`,
`map_distance_filter.hpp`; `map_distance_filter_m` in the C API's `lidarloc_config`).
`/alignment_status` adds `map_distance_filter_status`, `map_distance_filter_m`,
`map_distance_filter_kept_ratio` and `map_distance_filter_time_sec`. With it off (the
default) the Boreas preset's trajectory is byte-identical.
Measured with the new stress test (one run per cell): on Boreas, trucks alongside on
12% and 28% of the registered voxels, or parked cars on 11%, made the preset reject
every scan by its inlier ratio and stop publishing (6-48% of scans accepted); with
`map_distance_filter_m: 0.5` it tracked all three (98-100%, RMSE 0.20-0.27 m). A crowd on
28% of the points after the start sent Koide `outdoor_hard_02b` 144 m off; with the
filter it stayed within 1.9 m (with the crowd standing on the ground, see the fix below:
17 m median error against 0.17 m). On the Go2 with a crowd on 50% of the points, p95 error
fell from 0.71 to 0.27 m. Clean Boreas, Istanbul, Koide and four Go2 cross-session cases
did not get worse. It does not help global localization (on the Go2 the startup came
through in 1 of 6 runs with 11-15% of the points on obstacles and in none above), nor
scans the obstacles fill (Boreas at 39%, Koide at 43%). See
[docs/troubleshooting.md](docs/troubleshooting.md#symptom-tracking-is-lost-among-people-and-vehicles-dynamic-obstacles).

**New: a dynamic-obstacle stress test.** `tools/benchmark/dynamic_obstacles.py` renders
pedestrians, cars and trucks into replayed scans online, with occlusion and the sensor's
ring or random pattern, in five seeded scenarios (crowd, crossing traffic, a truck
alongside, parked objects, obstacles at the start) and at a chosen share of the scan
(`run_benchmark.py --inject`, `boreas_replay.py --inject`,
`suites/dynamic_obstacles.yaml`; [docs/benchmark.md](docs/benchmark.md#dynamic-obstacles)).

**New: `lidar_localization_core`, the registration without ROS 2.** The node's
registration (backend, map, local-map targets with background rebuilds and the crop
failure guard, NDT initializer, alignment with fitness and localizability) moved out of
`PCLLocalization` into `lidar_localization::RegistrationEngine`
(`registration_engine.hpp`), a library that does not depend on ROS. The node links it,
so it runs the same code as before. A C API (`core_c_api.h`) lets other programs and
languages use it, and `-DLIDAR_LOCALIZATION_CORE_ONLY=ON` builds only it, from PCL, Eigen,
OpenMP and the pclomp headers ([docs/core.md](docs/core.md)). `makeInitialMapMessage`
moved to `initial_map_message.hpp` so that `map_initialization_policy.hpp` stays free of
ROS. No parameter, topic or behaviour changed.

**Upgrading / behaviour change for anyone running `quickstart.py` with an odometry
TF:** when odometry prediction is on (`use_odom_tf_prediction: true`, whether quickstart
discovered the odom TF or you passed `--odom-tf-prediction`), three settings that were
opt-in are now on by default, under every profile (`standalone`, `nav2` and `mid360`
alike): `--seed-correction-window-sec 2.0` (which also sets the release agreement
`seed_correction_guard_release_agreement_scans: 10`), `--global-nms-radius-m 1.5` (3.0
before) and `--global-consensus-near-alias-samples 3` (0 before). Without odometry
prediction all three keep the old defaults (0, 3.0 m, 0). The config generator
(`create_lidar_localization_config.py`), `param/mid360_legged.yaml` and
`quickstart.launch.py` called directly keep the old values too. To get the old
behaviour back with odometry:

```bash
quickstart.py ... --seed-correction-window-sec 0 \
  --global-nms-radius-m 3 --global-consensus-near-alias-samples 0
```

Explicit flags always win. Quickstart prints the resolved values and their source
(`default with odometry prediction`, `default` or `command line`) on a `Settings:` line
and at the top of the generated parameter file. Costs: more starts ask for a manual pose
where every view is ambiguous (3 instead of 1 on the JEPLO Long_Stairs map), and the
release agreement can hold the odometry a few seconds longer before a right correction.
The evidence is from MID-360 sensors with RKO-LIO odometry only; other sensors and
odometry sources with odometry prediction get the same defaults but were not measured.

**Upgrading:** the new settings default to the old behaviour:
`seed_correction_guard_trusted_start_position_std_m` on the localizer (`0` = off), the
startup node's `global_pose_position_std_m` (`0` = `position_std_m`; launch arg of the
same name) and quickstart's `--trusted-global-start-std-m` (`0` = off).

### Changed

- **With odometry prediction, quickstart turns on the window guard, the 1.5 m candidate
  suppression and the near-alias rule** (see Upgrading above). Measured on v1.12.0 with
  the default (standalone) profile and RKO-LIO odometry prediction, the three settings
  against the old defaults (JEPLO Go2 and Koide replays, both a Livox MID-360): on the
  16 cross-session cases (32 runs) 29 localized, 1 of them wrong, and 3 asked for a
  manual pose, against 31, 3 and 1; the wrong one was the post-initialization pull the
  trusted global start addresses, none was a wrong G2 answer. The first pose came after
  a median 9.1 s instead of 10.8 s, and slides along the room fell from a p95 of
  0.6-1.8 m to 0.12-0.27 m. The Go2 EIL suite stayed 8 of 8 right (first pose 8.9 s
  instead of 11.4 s) and Koide outdoor_hard 4 of 4; on 01a the old defaults lost the
  pose at about 113 s, the new ones did not. The 1.5 m radius was evaluated only
  together with odometry, so without it the radius stays 3.0 m.
  `--global-search-engine bbs3d` and `--trusted-global-start-std-m` stay opt-in (bbs3d's
  first pose came after a median 16.6 s)
  ([benchmark.md](docs/benchmark.md#defaults-with-odometry-prediction)). The Go2
  quickstart page's commands run with odometry and now get these settings by default.
- The benchmark suites that run with odometry (all Go2 suites and `koide_outdoor.yaml`)
  now get these defaults, so their results are not directly comparable with earlier
  ones; add the three flags above to a suite's `quickstart_args` to compare with them.
  `go2_jeplo_cross_session.yaml` drops its now redundant `--global-nms-radius-m 1.5` and
  `--global-consensus-near-alias-samples 3` flags (it gains the window guard).
  `tools/benchmark/run_benchmark.py` records `/localization/pose_with_covariance` when a
  suite runs quickstart with `--profile mid360` or `nav2`, which publish the pose there
  instead of `/pcl_pose` (`pose_topic:` overrides).

### Added

- **Opt-in trusted global start** (`seed_correction_guard_trusted_start_position_std_m`
  on the localizer; quickstart `--trusted-global-start-std-m`, only with odometry
  prediction, which also sets the startup node's `global_pose_position_std_m`). On the
  JEPLO EIL_Stairs map with EIL_Box's scans, a G2 fix 0.05 m from the ground truth was
  pulled 0.6 m and then 1.9 m by the first two scans and the track locked onto the room
  turned around, 4.6 m off. The fix came as the Go2 stepped down (pitch 10 to 45
  degrees, 0.5 m lower, within 0.5 s): those scans registered 0.4-2.1 m off, with
  fitness down to 0.02, while the odometry stayed within 0.2 m, and the seed correction
  guards were still in their warmup, which the first 0.5 m correction restarted.
  Started from the ground truth the localizer was pulled 1.2 m as well, so neither the
  fix nor its seed was wrong. With the option the startup publishes an NDT-refined fix
  that odometry moved from its scan to now with that position standard deviation, and
  the localizer trusts an `/initialpose` claiming at most it: when the first scan after
  it is seeded from odometry, the guards hold from that scan. Replayed with the fix at
  the same moment: 2 of 6 runs ended 4.6 m off before, 0 of 4 after (max 0.26-0.35 m).
  RViz's 2D Pose Estimate (0.5 m), unrefined fixes, fixes odometry could not move and
  saved poses keep the warmup. A trusted fix that is off stays off until the guards'
  release, 30 scans later. Live, on the 14 cross-session cases with the window guard
  (two runs each): 27 starts, 1 wrong, 1 manual pose (25, 0, 3 before); the wrong start
  and the manual pose were G2's (the room turned around; no unambiguous view), and one
  fix G2 placed 0.7 m along the room was held for 3 s (p95 0.73 m in that run;
  elsewhere p95 at most 0.31 m, max 0.68 m). Off by default because of that cost.
  ([benchmark.md](docs/benchmark.md#eil_stairs--eil_box-a-right-start-pulled-onto-the-turned-room-and-the-fix),
  [troubleshooting.md](docs/troubleshooting.md#symptom-pose-jumps-along-a-corridor-like-axis)).

### Validation

- The release check: two full Koide `outdoor_hard_02b` replays at 1x passed on
  `release/v1.13.0` (`main` at `d771c6f` plus the version bump), built without a build
  type, with ndt_omp_ros2 at `17ce1e1`, as for v1.12.0.
  - **Accuracy:** 0.242 m RMSE in both (0.170 m on the map), as for v1.12.0.
  - **Coverage:** 100.0% diagnostic coverage in both.
  - **Alignment:** 16-17 ms at the median and 41 ms at p95, against 18 and 44-46 ms, on
    the same CPU model (2.10 GHz). v1.12.0 rebuilt and replayed twice on this host,
    interleaved with two more release runs, measured 16 and 40-42 ms (0.243-0.244 m,
    0.170 m on the map) against 16 and 40-41 ms, so the difference is the host, not the
    release: moving the registration and tracking into `lidar_localization_core` neither
    cost nor saved time
    ([docs/koide-online-replay.md](docs/koide-online-replay.md#v1130-release-verification-2026-11-28),
    `docs/validation/v1.13.0-koide-20261128`).
  - **Resources:** the localizer used 0.51-0.52 cores on average (v1.12.0 on this host:
    0.51) and held 214-215 MB anonymous memory in steady state.
- Boreas, `param/boreas_ndt_velodyne.yaml` on the release build: 0.132 m RMSE over the
  first 120 s, 0.127 m with `use_imu_preintegration: true`, every scan accepted, as on
  1.12.0.
- Both checks run the localizer without quickstart, so quickstart's new defaults with
  odometry prediction (#350, #359) and the opt-in map-distance prefilter are off in
  them; their results are the Go2/JEPLO and Koide replays cited above, not re-run for the
  release. The C API is covered by its unit tests, in the ROS build and the core-only
  build.

## 1.12.0 - 2026-11-23

**Upgrading:** every new setting defaults to the old behaviour:
`enable_seed_correction_window_guard` (`false`; `seed_correction_window_guard_sec` 1.0,
`seed_correction_window_guard_translation_m` 0.3; quickstart
`--seed-correction-window-sec` 0 = off), `seed_correction_guard_release_agreement_scans`
(`0`, release as before; quickstart sets 10 only together with
`--seed-correction-window-sec` and odometry prediction), `global_search_engine` on the
G2 node (`bbs2d`; launch `g2_global_search_engine`, quickstart
`--global-search-engine`) and the startup node's `global_consensus_near_alias_samples`
(`0` = off). `global_search_engine: bbs3d` uses the new `bbs3d_cpp` module, built from a
vendored subset of 3D-BBS (MIT, `third_party/bbs3d`, declared in `package.xml`) whenever
pybind11 and the Boost hash headers are found; no new dependency. Four behaviours
change by default:

- `param/mid360_legged.yaml` and the `mid360` quickstart profile set
  `imu_accel_scale: 9.80665`. If your MID-360 driver publishes acceleration in m/s^2
  instead of g (`livox_ros_driver2` publishes g), set it back to `1.0`: the localizer
  does not detect the unit.
- Global initialization with NDT-refined answers (`--refine-global-candidates` or the
  sparse-band search) accepts two of them only within 0.5 m and 10 degrees of each
  other, and rejects a refined top answer that registers less than twice as well as a
  refined candidate 1 m away or turned 20 degrees. A start may need one or two more
  queries. The second check turns off with a negative
  `registration_refined_alternative_min_separation_m` or `_min_yaw_deg` on the startup
  node; the 0.5 m and 10 degree bounds are startup-model defaults that the node does
  not expose as parameters.
- Quickstart keeps looking for an odometry node for up to 3 s after the cloud and IMU
  appear, so a start without odometry takes up to 3 s longer; `--base-frame` with
  `--odom-tf-prediction` or `--no-odom-tf-prediction` skips the wait.
- `tools/benchmark/run_benchmark.py` waits up to 30 s for the odom TF of a suite that
  launches odometry, and marks a run that still configured no odometry invalid (left
  out of the scores, benchmark exit code 1); `expect_odometry: false` turns this off.

### Changed

- **Global initialization rejects aliased NDT-refined answers.** With
  `--refine-global-candidates` or the sparse-band search (Unitree Go2), two answers must
  agree within 0.5 m and 10 degrees instead of 2 m and 20
  (`global_consensus_refined_translation_m`, `global_consensus_refined_yaw_deg`:
  defaults of the startup model, not declared as node parameters), and
  the top must register at most half as well as the best refined candidate 1 m away or
  turned 20 degrees, not only one 5 m away
  (`registration_refined_alternative_min_separation_m`, `_min_yaw_deg`). G2 answers mark
  such candidates `registration_refined`. On the Go2 cross-session replays this took
  wrong starts from 4 of 28 runs to 0, with 24 right starts instead of 20, the same 4
  manual poses, and the first pose after a median 11.0 s instead of 10.3 s; replaying
  G2 answers from 889 start points, wrong starts fell from 154 to 41 and manual poses
  rose from 29 to 98 ([benchmark.md](docs/benchmark.md#why-the-wrong-starts-passed-and-the-fix)).
  Unrefined answers are checked as before; negative values turn either check off
  (on the node, only the alternative check's two parameters can be set).

### Added

- **Opt-in near-alias startup rule and settings for a map from another session**
  (`global_consensus_near_alias_samples` on the startup node, default 0 = off;
  quickstart `--global-consensus-near-alias-samples`). On the JEPLO EIL_Stairs map with
  EIL_Box's scans, 4 of 8 live starts were wrong (two of them 1.8 m along the room).
  The G2 search keeps only the best pose within `nms_radius_m` on the 2D grid, before
  NDT refinement (quickstart: 3 m); in the capture room a place 1-2 m along the room
  often scores higher on the grid, so the right pose was never refined although it
  registered 4.5 times better (42 of 120 scans). `--global-nms-radius-m 1.5` keeps it:
  over the 15 cross-session pairs the top was right for 72% of the scans instead of
  64%, queries took 0.46 s instead of 1.16 s (median), and the replayed startup had 5
  wrong starts instead of 52 of 995, but 186 manual poses instead of 108, because the
  nearby-alternative check now sees the place along the room next to right answers.
  The new rule accepts a refined fix rejected only by an alternative at the same
  heading once three such or gated fixes agree through odometry (the room turned
  around, or a place 5 m away, still rejects): 5 wrong, 833 right (835), 157 manual.
  Live, EIL_Stairs → EIL_Box: 7 of 8 runs right, none wrong (4 of 8 wrong before); the
  other 14 cross-session cases: 25 of 28 right, none wrong, 3 manual poses, as before,
  first pose after a median 9.3 s instead of 11.6 s
  ([benchmark.md](docs/benchmark.md#eil_stairs--eil_box-why-starts-were-wrong-and-the-fix)).
  The Go2 docs recommend both for a map from another session
  ([go2_mid360_quickstart.md](docs/go2_mid360_quickstart.md#a-map-from-another-session));
  the cross-session suite uses them and has the EIL_Stairs → EIL_Box case. Defaults
  are unchanged.

- **Opt-in 3D global search for multi-level maps** (`global_search_engine: bbs3d` on
  the G2 node, default `bbs2d`; launch arg `g2_global_search_engine`; quickstart
  `--global-search-engine bbs3d`). The map-wide search runs as a 3D branch-and-bound
  over the voxel maps of [3D-BBS](https://github.com/KOKIAOKI/3d_bbs) (MIT, a small
  CPU subset vendored in `third_party/bbs3d` with its licence) instead of on the 2D
  occupancy grid, so a scan on the stairs or in the hall below a floor is not placed
  on another level. It returns the 8 best poses at least 3 m apart
  (`bbs3d_top_k`, `bbs3d_min_separation_m`), which the existing NDT refinement,
  ranking and startup alternative checks then use; each search stops after 10 s
  (`bbs3d_timeout_sec`) or 4 M open nodes (`bbs3d_max_queue_nodes`), and a query that
  arrives while one runs is dropped. The voxel maps are built once per map load
  (0.1 s and a few MB for the JEPLO maps; the node logs the build time and RSS). It
  costs CPU (median 2-10 s per query on 4 threads against about 1-3 s for bbs2d) and
  does not help with rooms aliased by 180 degrees. Built as the `bbs3d_cpp` module
  whenever pybind11 is found (no new dependency); when the module or `map_path` is
  missing the node logs an error and answers with bbs2d. Results and costs:
  [global_localization.md](docs/global_localization.md#using-3d-bbs-global_search_engine-bbs3d).
- **Opt-in windowed seed correction guard** (`enable_seed_correction_window_guard`,
  `seed_correction_window_guard_sec`, `seed_correction_window_guard_translation_m`;
  quickstart `--seed-correction-window-sec`, only with odometry prediction). It rejects
  a scan when the corrections accepted within the window plus its own would move the
  pose more than 0.3 m (horizontally) away from the odometry, reporting
  `seed_correction_window_guard_rejected`; it shares the seed correction guard's warmup
  and release. On the Go2 cross-session replays a run of degraded scans, each within
  the per-scan guard, slid the pose 1-2.7 m along the room's weak axis, after which the
  per-scan guard rejected the way back. From the true pose, with a 2 s window, the
  maximum error on the Long_Stairs map fell from 1.8-2.7 m to 0.40 m (EIL_Box) and from
  1.3-2.2 m to 0.55-0.90 m (EIL_Stairs); live, every slide over 1 m was gone except one
  EIL_Box → EIL_Stairs run of four, where an odometry jump and the per-scan guard's
  release still ended 3.1 m off. Off by default
  ([benchmark.md](docs/benchmark.md#why-tracking-slid-along-the-room-and-the-fix)).
- **Opt-in release agreement for the seed correction guards**
  (`seed_correction_guard_release_agreement_scans`, `_translation_m`, `_yaw_deg`;
  quickstart: 10 scans, 0.3 m, 5 degrees with `--seed-correction-window-sec`). After 30
  rejections in a row the guards accepted whatever the registration returned on that
  scan; on the EIL_Box map an EIL_Stairs scan sequence aliases 2.4 m away for about a
  second, and the release that fell inside it ended 3.1 m off. Now a released answer is
  accepted only when its correction agrees with each of the last N rejected ones;
  otherwise the guards keep the odometry and report
  `seed_correction_guard_release_disagreed`. With forced 0.7 m odometry jumps the
  release fell on an aliased answer in three runs; it held all three, two then released
  onto the right pose (0.01 m off) and the third lost the pose when RKO-LIO itself
  diverged. Holds of right answers cost 0.1-1.8 s. On the live cross-session suite the
  hold engaged in two runs only, so it is otherwise unchanged (EIL_Box → EIL_Stairs never
  reached a release in 4 new runs). 0 (the default) releases as before
  ([benchmark.md](docs/benchmark.md#why-a-release-locked-onto-an-aliased-answer-and-the-fix)).

### Fixed

- **Benchmark runs no longer start without the odometry they launch.** Quickstart's
  discovery decided on the ROS graph as soon as the bag's cloud and IMU appeared; DDS
  reported the already running RKO-LIO to it up to a second later, so 7 of 66 Go2
  cross-session runs of the #345/#346 replays (all 3 "manual" starts of #345) started
  with `Discovery: odometry=none` and scored the no-odometry mode (search on the raw,
  upside-down MID-360 scan). `run_benchmark.py` now waits for the odom TF on /tf before
  it starts quickstart (`tools/benchmark/wait_for_odometry.py`, 30 s,
  `odometry_tf_timeout_sec`; this also covers a bag that starts late from a cold disk),
  passes `--odom-tf-prediction --base-frame <child of odom>` unless the case sets them,
  and marks a run that still configured no odometry invalid (`invalid.txt`): it is
  stopped, left out of the scores, listed in `summary.md`, and the benchmark exits
  with 1. `expect_odometry: false` in a suite turns this off. 30 of 30 cross-session
  starts (the first 40 s of each case, twice) then ran with odometry: 28 right, 0
  wrong, 2 manual (ambiguous Long_Stairs pairs).
- **Quickstart keeps looking for an odometry node for up to 3 s** after the cloud and IMU
  appear, instead of a single second look, so odometry started together with or just
  before quickstart is found. Replaying the benchmark's start-up 24 times, 3 starts
  missed a running RKO-LIO before (a fourth started before a cold bag played, which only
  the benchmark's TF wait covers) and none after. Without odometry the start takes up
  to 3 s longer; passing `--base-frame` with `--odom-tf-prediction` or
  `--no-odom-tf-prediction` skips the wait ([quickstart.md](docs/quickstart.md)).
- **`mid360_legged.yaml` and the `mid360` quickstart profile read the MID-360 IMU as
  m/s^2**: `livox_ros_driver2` publishes g, and only `mid360_legged_low_resource.yaml`
  converted it. On EIL_Stairs (RKO-LIO running) the RMSE fell from 0.20-0.27 to
  0.12-0.14 m; a bag already in m/s^2 (Koide) needs `1.0`
  ([benchmark.md](docs/benchmark.md#imu-acceleration-units)).

### Documentation

- **Running on small computers** ([troubleshooting.md](docs/troubleshooting.md#running-on-small-computers)):
  the low-resource knobs as a platform-neutral list with their measured effect on a
  Go2, a handheld MID-360 and a Velodyne vehicle, and when they are unsafe. On Boreas
  (no odometry) only a coarser scan voxel saved CPU (2.0 m: 10-20% for 2% RMSE); fewer
  threads and iterations saved none, and the pose timer raised the RMSE to 0.55 m
  ([benchmark.md](docs/benchmark.md#boreas-with-the-small-computer-knobs)).

### Validation

- The release check: two full Koide `outdoor_hard_02b` replays at 1x passed on
  `release/v1.12.0` (`main` at `f500a59` plus the version bump), built without a build
  type, with ndt_omp_ros2 at `17ce1e1`, as for v1.11.0.
  - **Accuracy:** 0.242 m RMSE in both (0.170 m on the map), against 0.238-0.244 m
    (0.171 m) for v1.11.0.
  - **Coverage:** 100.0% diagnostic coverage in both.
  - **Alignment:** 18 ms at the median and 44-46 ms at p95, against 14-15 and 36-37 ms,
    **on a host CPU at 2.10 GHz where v1.11.0's was 2.30 GHz**. v1.11.0 rebuilt and
    replayed twice on this host measured 18 and 44-47 ms (0.242 m), so the difference is
    the host, not the release
    ([docs/koide-online-replay.md](docs/koide-online-replay.md#v1120-release-verification-2026-11-23),
    `docs/validation/v1.12.0-koide-20261123`).
  - **Resources:** the localizer used 0.56-0.57 cores on average (v1.11.0 on this host:
    the same) and held 207-210 MB anonymous memory in steady state.
- Boreas, `param/boreas_ndt_velodyne.yaml` on the release build: 0.132 m RMSE over the
  first 120 s, 0.127 m with `use_imu_preintegration: true`, every scan accepted, as on
  1.11.0.
- The opt-in features of this release (G2 `bbs3d`, the window guard, release agreement,
  the near-alias rule) are off in both checks; their results are the Go2/JEPLO replays
  cited above, not re-run for the release.

## 1.11.0 - 2026-11-18

**Upgrading:** no configuration needs changing on Humble or Jazzy, and every new
setting defaults to the old behaviour: `cloud_reliable_qos` (`false`; Foxy only,
ignored with a warning elsewhere), `enable_stale_reset_replay` (`false`) and
`imu_smoother_window_size` (`50`). `param/mid360_legged_low_resource.yaml` is a new
preset and needs odometry. ROS 2 Foxy is now a best-effort target that builds from
`main` (ndt_omp_ros2 needs its `humble` branch at rsasaki0109/ndt_omp_ros2#18 or later
for PCL 1.10). The fitness score's compact kd-tree gives the same scores with less
memory. One behaviour differs: a scan seeded from the odometry TF is no longer aligned
again from the IMU prediction after a rejection; scans without an odometry seed keep
that retry. The `foxy`, `humble` and `jazzy` branches are gone: build every
distribution from `main`, or check out the tags `archive/foxy`, `archive/humble` and
`archive/jazzy` for their last commits.

### Added

- **Cross-session results on the Go2 (JEPLO)**: the map from one recording, the scans
  from another, no initial pose ([benchmark.md](docs/benchmark.md#cross-session-go2-jeplo),
  `tools/benchmark/suites/go2_jeplo_cross_session.yaml`). Long_Stairs and Outdoor2
  (same route, 1.5 h apart) localized each other in all 4 runs, 0.02 m off. In the
  capture room the EIL_Mix map localized four other runs in all 8 tries; the EIL_Box
  map started 4 of 6 runs 1-5.5 m off, and the Long_Stairs map let tracking slide up to
  2.5 m where the props had moved. The README GIF now uses the Long_Stairs map with
  the Outdoor2 scans instead of a map from the same recording.
  `jeplo_to_pc2_bag.py --duration` keeps the first seconds of a bag.
- **`param/mid360_legged_low_resource.yaml`**, for a Jetson Orin Nano/NX on a
  Unitree Go2 or G1-class robot with a MID-360: `mid360_legged.yaml` with a 0.5 m
  scan voxel, two NDT threads, 15 iterations, odometry TF seeds, no pose timer and
  the MID-360's acceleration in g. It needs odometry. With the localizer pinned to two
  x86 cores and RKO-LIO beside it, on JEPLO EIL_Stairs (Go2, motion capture) it took
  about 0.2 cores instead of 0.27 at the same error (0.067 m against 0.077 m), and on
  Koide outdoor_hard_02b 0.45-0.50 cores instead of 0.70 (0.23 m against 0.25 m).
  Without odometry the coarse scan locked onto the wrong stair level, so keep
  `mid360_legged.yaml` there
  ([mid360_legged_jetson.md](docs/mid360_legged_jetson.md#low-resource-preset),
  [benchmark.md](docs/benchmark.md#low-resource-budget-go2-mid-360)).
- **`imu_smoother_window_size`** (default `50`, as before): the scans the IMU smoother
  re-optimizes on every update, a quarter of the node's CPU with a 0.5 m scan. 20
  saved 18% of the CPU on the Go2 bag, but 20 and 30 lost the pose for 40 s or more
  on the Koide outdoor bag, so no preset lowers it.
- **The replay harnesses report CPU and memory**: `boreas_replay.py`,
  `soak_replay.py` and `run_koide_public_bag.py` sample the localizer's CPU time
  from `/proc` next to its memory, and `summary.json` gives the cores in use (mean
  and p95), CPU per second of data and per scan, peak and steady resident and
  anonymous memory, pose latency, and the scans processed and accepted.
  `boreas_replay.py` replays any fixture of the same layout (`--points-topic`,
  `--imu-topic`, `--base-frame`), runs the localizer under `--wrap COMMAND` (e.g.
  `taskset` or a cgroup) and starts `--companion` nodes such as an odometry, whose
  resources it samples too; `run_koide_public_bag.py` takes `--preset`, `--set` and
  `--wrap`.

- **ROS 2 Foxy builds, passes its tests and runs**, as a best-effort target (Foxy is
  end-of-life); CI builds and tests it. Humble and Jazzy build and behave as before.
  On Foxy:
  - ndt_omp_ros2 builds with Foxy's PCL 1.10 from its `humble` branch since
    rsasaki0109/ndt_omp_ros2#18.
  - The cloud subscription keeps the best-effort sensor QoS by default: Foxy has no
    `qos_overrides.<topic>.subscription.reliability` parameter. The ~1 MB clouds of the
    Boreas replay then lose fragments in transport, and only about 970 of 1158 scans
    reach the node. Set the new `cloud_reliable_qos: true` to subscribe reliably there
    (all 1158 scans arrive, same RMSE). Humble and Jazzy ignore the parameter, with a
    warning, and keep using `qos_overrides`.
  - The node uses a small TF listener of its own in place of Foxy's, which can crash
    or hang when the node is destroyed.
  - `run_koide_public_bag.py` and the other helpers that read bags need `rosbag2_py`,
    which Foxy does not have. The `tools/benchmark` replays use
    `ros2 bag play --clock`, which Foxy's rosbag2 lacks, and Foxy cannot read the
    metadata of bags written by newer rosbag2 releases.

- **A reset older than the scan it is applied to is tracked up to that scan**, opt-in
  with the localizer parameter `enable_stale_reset_replay` (default `false`; also
  `stale_reset_replay_min_age_sec`, `0.5`, and `stale_reset_replay_max_age_sec`,
  `20.0`). A global localization answer reaches the localizer seconds after its scan,
  metres behind a moving vehicle, which restarted there with no velocity and rejected
  every later scan. The localizer now keeps its recent scans, tracks from the reset
  through them as in normal tracking, and moves the reset to the newest scan with the
  velocity tracked on the way; a replay that loses track leaves the reset as it was.
  On the Boreas closed loop with the fast settings, 5 of 10 stops of 10 s recovered,
  against none before, with no wrong pose accepted
  ([global_localization.md](docs/global_localization.md)).

### Changed

- **The fitness score's search tree no longer copies the map.** The fitness and the
  inlier ratio were scored on PCL's FLANN kd-tree over the registration target, which
  holds two copies of its coordinates and an index mapping: about 100 MB for the
  2.0M-point Koide outdoor map. `CompactKdTree` indexes the target in place (13 MB
  there) and returns the same squared distances, so the scores, the gate and the
  trajectories do not change. Map loading also frees the file as read before the target
  is built and no longer copies it for `/initial_map` or converts an xyz map through a
  temporary cloud. With the localizer pinned to two cores
  ([benchmark](docs/benchmark.md#memory-and-cpu-in-code)): on Koide outdoor_hard_02b the
  node holds 218 instead of 300 MB anonymous (272 instead of 356 MB resident) and runs
  in a 224 MB memory cgroup, where it was killed at 256 MB before; on JEPLO EIL_Stairs
  (a 580k-point map) 44 instead of 77 MB; on the Boreas fixture (local map crops) 272
  instead of 389 MB anonymous after the start.
- **The IMU smoother solves its window about four times faster**: by blocks along the
  chain of poses with a Schur complement for the biases, instead of a general sparse
  LDLT, with each IMU factor's information computed once. The poses and biases are the
  same to rounding. For `mid360_legged_low_resource.yaml` on EIL_Stairs the node
  needs 0.145 instead of 0.20-0.22 cores, on Koide outdoor_hard_02b 0.40 instead of
  0.51 (with the change above).
- The `foxy`, `humble` and `jazzy` branches are removed: every supported
  distribution builds from `main`. Their last commits are kept as the tags
  `archive/foxy`, `archive/humble` and `archive/jazzy`. The frozen `dashing`
  branch stays for ROS 2 Dashing.

### Fixed

- **A scan seeded from the odometry TF no longer retries from the IMU prediction.**
  After a rejected alignment the node aligned the scan again from the IMU state
  dead-reckoned since the last accepted scan, up to 10 s back. On Koide
  outdoor_hard_02b, 9.9 s into a rejection streak whose odometry seeds were 0.2-0.3 m
  off, that retry came 10-35 m off with a fitness under the threshold and was accepted
  in 8 of 13 runs of the MID-360 presets; the pose then stayed metres off for 20 s or
  more. This, not the window, was why a shorter `imu_smoother_window_size` "lost the
  pose" there: with the retry gone 20 scans held too. Scans without an odometry seed
  keep the retry.

### Validation

- The release check: two full Koide `outdoor_hard_02b` replays at 1x passed on
  `release/v1.11.0` (`main` at `190099e` plus the version bump), built without a build
  type, with ndt_omp_ros2 at `17ce1e1` (its 0.2.0 release plus PCL 1.10 support).
  - **Accuracy:** 0.244 and 0.238 m RMSE (0.171 m on the map in both), against 0.242 m
    (0.170-0.171 m) for v1.10.0.
  - **Coverage:** 100.0% diagnostic coverage in both.
  - **Alignment:** 14-15 ms at the median and 36-37 ms at p95, against 16 and 39-41 ms,
    **on a host CPU at 2.30 GHz where v1.10.0's was 2.10 GHz**, so the times are not
    like-for-like; v1.9.0 measured 13 and 33-34 ms on this CPU model
    ([docs/koide-online-replay.md](docs/koide-online-replay.md#v1110-release-verification-2026-11-18),
    `docs/validation/v1.11.0-koide-20261118`).
  - **Resources:** the localizer used 0.46-0.47 cores on average and held 209-211 MB
    anonymous memory in steady state.
- Boreas, `param/boreas_ndt_velodyne.yaml` on the release build: 0.132 m RMSE over the
  first 120 s, 0.127 m with `use_imu_preintegration: true`, every scan accepted, as on
  1.10.0.

## 1.10.0 - 2026-11-13

**Upgrading:** no configuration needs changing, and every new setting defaults to the
old behaviour. One behaviour differs for a deployment that runs the reinitialization
supervisor (`global_localization_recovery.launch.py`): it now ends its episode on an
`/initialpose` that it did not publish, so a reset by an operator or another node
stops a pending recovery instead of being followed by the supervisor's own reset.

### Added

- **Three settings answer a global localization query in 2 s instead of 19 s** on the
  Boreas fixture: `g2_ndt_local_map_radius:=0.0`, `g2_ndt_num_threads:=4` and
  `g2_ndt_scan_max_range:=80.0` on `global_localization_recovery.launch.py` (node
  parameters `ndt_local_map_radius`, `ndt_num_threads` and the new
  `ndt_scan_max_range`). The defaults are unchanged.
  - **Radius 0** prepares the whole map's scoring target once at startup instead of a
    crop per candidate on every query, which took 13-14 of the 19 s. The node holds
    about 240 MiB more on Boreas.
  - **The range cap** scores only scan points within it. With every point the true
    pose's fitness was 300-770, so no answer was ever published; within 80 m it is
    0.05-0.21.
  - **Over 16 scans with no prior**, with `g2_registration_refine_candidates:=true`: 8
    right answers, none wrong and 8 not published, where the defaults published none.
    The map-wide search still misses the right pose for those 8
    (`docs/global_localization.md`).
  - The fitness score of the default crop path is unchanged, and it is now threaded
    too.
  - **In the closed loop they do not recover a 10 s stop on Boreas,** 0 of 10: every
    published answer was right for its scan and 12.6-134 m behind the vehicle when
    applied. They stay opt-in.
- **`run_koide_public_bag.py --stall START_SEC:DURATION_SEC`** freezes only the
  localizer for DURATION_SEC, while RKO-LIO and the player run, and scores the stop
  into `summary.json` as `tools/benchmark/soak_replay.py` scores a stall.
  - **With odometry a 10 s stop recovers.** On `outdoor_hard_02b`, the first scan is
    accepted 0.2-1.0 s after a 10 s stop, in a turn and on a straight, seeded from the
    odometry transform 13-18 m from the last accepted pose. No run requested
    reinitialization, and no pose was more than 0.54 m off
    (`docs/global_localization.md`).
  - A replay that ends while a process is frozen now resumes it before stopping it.

### Fixed

- **The reinitialization supervisor no longer resets a localizer that is tracking**
  after someone else's `/initialpose`. It ends its episode on an `/initialpose` it did
  not publish (reason `external_reset` in the event log), as the localizer already
  treats that reset as authoritative.
  - **What happened:** on the looped Boreas fixture, a check query answered on a scan
    from before an operator's reset set `alias_confirmed`. The episode kept querying
    with no request raised, and 28 s later reset a localizer tracking at 96% inliers
    to a pose 12.6 m behind it; the track was lost for the rest of the lap.
  - A request still raised after the operator's reset starts a new, debounced episode
    with a fresh attempt count.
- **`tools/benchmark/soak_replay.py` scores a fault only on the poses of aligned
  scans.** The pose the localizer republishes on `/initialpose` counted as tracking,
  so five stops after which no scan was accepted scored as recovered in 21-50 s. The
  fault scores in `docs/benchmark.md` do not change: 24 saved runs re-score the same.

### Validation

- The release check: two full Koide `outdoor_hard_02b` replays at 1x passed on
  `release/v1.10.0` at `8d7183e` (`main` at `f4f5213` plus the version bump), built
  without a build type, with ndt_omp_ros2 at its 0.2.0 release. The localizer
  executable is byte-identical to 1.9.0's.
  - **Accuracy:** 0.242 m RMSE in both (0.170-0.171 m on the map), against 0.240-0.242 m
    (0.170 m) for v1.9.0.
  - **Coverage:** 100.0% diagnostic coverage in both.
  - **Alignment:** 16 ms at the median and 39-41 ms at p95, against 13 and 33-34 ms,
    **on a host CPU at 2.10 GHz where v1.9.0's was 2.30 GHz**, so the times are not
    like-for-like
    ([docs/koide-online-replay.md](docs/koide-online-replay.md#v1100-release-verification-2026-11-13),
    `docs/validation/v1.10.0-koide-20261113`).
- Boreas, `param/boreas_ndt_velodyne.yaml` on the release build: 0.132 m RMSE over the
  first 120 s, 0.127 m with `use_imu_preintegration: true`, every scan accepted, as on
  1.9.0.

## 1.9.0 - 2026-11-10

**Upgrading:** 1.9.0 removes ten features that no preset turned on, among them the
twist EKF (see Removed). Their switches stay declared, and configuring one of them
`true` now fails with a message that names it; their thresholds are no longer
declared, and ROS ignores them. A configuration that left them off is unaffected.
`lidar_localization_node` now limits glibc to two malloc arenas unless
`MALLOC_ARENA_MAX` is set; a component loaded into another container needs it set in
that container's environment.

### Changed

- **`global_localization_recovery.launch.py start_localization:=false`** starts only the
  global localization node and the supervisor, beside a localizer already running.
  `tools/benchmark/soak_replay.py --companion COMMAND` starts such a command once the
  soaked localizer is active, in its ROS domain. On the Boreas fixture, after a 10 s
  stop, the recovery nodes did not recover the track: their map-wide search missed and
  each answer took 18-21 s (`docs/global_localization.md`).
- **The node frees a replaced registration target before it builds the next one, and
  returns freed memory to the OS.** On the Boreas fixture with the preset (80 m crop,
  `use_imu_preintegration: true`):
  - **Peak:** 525-539 MiB instead of 613-652 MiB in one lap, alternated with the build
    before, at the same RMSE and alignment time. Pose latency at p95 is 58-59 ms
    instead of 55-57 ms.
  - **An hour under 800 MB:** 576 MiB at most instead of 765 MiB. The lowest memory of
    each lap stays at 329-339 MB, where it rose by 84 MB an hour.
  - **Why:**
    - During a background rebuild three crops were alive: the one in use, the replaced
      one with its search tree, still held by the spare registration objects, and the
      new one. The next target is now built on fresh objects, and the replaced one is
      freed first.
    - glibc returned only the top of its heaps. `malloc_trim` now runs once a target
      change freed memory, at the end of that scan's callback (1.4 ms at the median).
- **`param/boreas_ndt_velodyne.yaml` crops the map at 80 m instead of 100 m.** The node
  peaks 75-160 MiB lower (642-707 MiB against 782-803 MiB in one lap) at the same RMSE,
  0.132 m, or 0.127 m with `use_imu_preintegration: true`, and the same pose latency.
  The 20 m between the crop and the 60 m scans still lets the next crop be built in the
  background. With the 80 m crop the node ran an hour under an 800 MB memory limit;
  with the 100 m one it needed more than 768 MB.
- **`docs/troubleshooting.md` has a section for a node killed for memory:** the crop
  radius against the scan range, `viz_downsample`, a coarser map and `MALLOC_ARENA_MAX`,
  measured on Boreas.
- **`tools/benchmark/soak_replay.py` reports each lap's pose latency**, from publishing a
  cloud to receiving its pose, and the poses later than 200 ms.
- **The node holds 0.6-0.8 GB instead of 1.5-2.2 GB** on the looped Boreas fixture
  (`tools/benchmark/soak_replay.py`, with `use_imu_preintegration: true`), at the same
  alignment times. Nothing leaked before; the memory was kept.
  - **No older registration targets are kept alive**
    (`registration_target_cloud_keep_alive_count` defaults to 0, from 8). The
    registration objects hold their targets through shared pointers. Under
    AddressSanitizer, three laps with a re-initialization while moving and a LiDAR gap
    reported nothing, and the node shut down cleanly.
  - **The local-map crop is sized to its points.** Grown point by point, a crop of up
    to 1.4 million points kept 2.5 million points' worth of memory (79 MB).
  - With both, the heap in use peaks at 0.69 GB instead of 1.34 GB.
  - **`lidar_localization_node` limits glibc to two malloc arenas** unless
    `MALLOC_ARENA_MAX` is set. With one arena per thread, about 40 threads kept up to
    2.2 GB resident whatever the heap held. A component loaded into another container
    needs `MALLOC_ARENA_MAX=2` in that container's environment.
- `param/boreas_ndt_velodyne.yaml` sets `min_inlier_ratio: 0.8`.
  - **Why:** after LiDAR gaps of 2 s and stops of 10 s injected with
    `tools/benchmark/soak_replay.py`, the preset accepted poses 8.6-117 m off. They
    passed `score_threshold: 6` with only 50-74% of the points within 0.5 m of the map,
    against 96% at the median when tracking (85% at the 1st percentile). With the gate
    the node rejects them and requests reinitialization 15-21 s later.
  - **Tracking is unchanged:** over the 120 s fixture the trajectory is byte-identical.
    With `use_imu_preintegration: true` the smoother weighs scans by the gate's score,
    and the poses move by 3 cm at most (RMSE 0.127 m either way).

### Fixed

- **A node stopped for 2 s recovers** with `use_imu_preintegration`. On the looped
  Boreas fixture it published no pose for the rest of the lap; now it is back within
  0.06 s and 0.27 m, in a turn and on a straight.
  - **Why:** the IMU samples queued for a stopped node overflow, and the gap stayed in
    every window from the last accepted scan, so the IMU prediction was never made
    again. For the retry from the IMU, the sample before a gap is now held across it
    (up to the retry's 10 s).
  - Held across a tightening turn, that prediction was 8-14 deg short in yaw and
    rejected. A rejected bridged retry is aligned again turned by +-6 and +-12 deg,
    within 3 s of the last accepted scan, and the best that passes the gate is taken.
    Turned the wrong way, no fit passed 63% inliers against the 80% the gate needs.
  - After a 10 s stop the node still requests reinitialization.
- **A rejected scan past the IMU window is aligned again from the IMU prediction.**
  With `use_imu_preintegration`, a scan more than 1 s after the last accepted one is
  seeded from the previous scan's motion, which advances at most 1 s. When that
  alignment is rejected and the IMU covers the window, up to 10 s, the scan is aligned
  once more from the IMU prediction, before the retry from the last pose.
  - **On the looped Boreas fixture** (`tools/benchmark/soak_replay.py`, with
    `min_inlier_ratio: 0.8`), LiDAR gaps of 2 s and 5 s now recover on the first scan
    after them, within 0.36 m, where every later scan was rejected.
  - **The 1 s rule stays for the first alignment.** Seeding from the IMU for up to 10 s
    instead recovered the Boreas gaps too, but on Koide `outdoor_hard_01a` without
    odometry, with a handheld MID-360's IMU and the gate, it lost the track at 48.6 s
    instead of 140.7 s: after short rejection streaks its prediction had drifted where
    the previous scan's motion recovers. With the retry the track holds to 148.9 s.

### Removed

- **Three odometry-bridge options that no preset turned on:**
  `constrain_odom_tf_prediction_to_planar`, `constrain_odom_tf_prediction_height_only`
  and `enable_map_odom_anchor_fitness_gate` (with `map_odom_anchor_max_fitness` and
  `map_odom_anchor_max_correction_rotation_deg`). No preset, launch file, script or doc
  set them.
  - The three switches stay declared, so configuring with one of them `true` now fails
    with a message that says so, as `use_imu` does since 1.8.0
    (`include/lidar_localization/removed_parameters.hpp`). The two thresholds are no
    longer declared, and ROS ignores them.
  - `level_map_to_odom` stays: `docs/troubleshooting.md` measures it on Koide.
  - With the defaults nothing changes: the Boreas trajectory is byte-identical.
- **Four measurement-gate options that no preset turned on:**
  - `enable_odom_tf_prediction_correction_guard` (with
    `odom_tf_prediction_correction_guard_translation_m` and `_yaw_deg`): rejected a scan
    whose correction from the odometry seed was too large.
  - `enable_odom_tf_prediction_recovery_correction_guard` (with
    `odom_tf_prediction_recovery_min_rejections`, `_max_fitness`,
    `_guard_translation_m` and `_guard_yaw_deg`): widened that guard after a rejection
    streak.
  - `enable_soft_odom_correction_gate`: blended a scan that guard rejected with the
    odometry prediction. `docs/imu_estimation.md` called it experimental and untested
    on real data.
  - `enable_consistency_recovery_gate` (with `consistency_recovery_min_rejections`,
    `_score_margin`, `_max_translation_m` and `_max_yaw_deg`): accepted a scan over the
    score threshold after a rejection streak when its correction was small.
  - Their switches are refused when `true`, like the three above. `/alignment_status`
    no longer reports `soft_odom_correction_gate_enabled`.
  - `enable_seed_correction_guard` stays: the quickstart turns it on with odometry
    prediction.
- **The twist EKF** (`use_twist_ekf`, with the seven `ekf_sigma_*` and three
  `ekf_fitness_*` parameters): a constant-velocity EKF on the twist that seeded NDT and
  set the published covariance.
  - **Why:** the docs called it experimental. On the graded and fast Istanbul windows
    it lost track in three of six runs, where `use_gtsam_smoother` kept all of them, and
    they recommended the smoother instead. No preset turned it on; four set it to
    `false`.
  - It took its 369-line filter, a seed source, a pose backend and a covariance mode with
    it. `use_twist_ekf: true` is refused at configure.
- **Two more gates that no preset turned on:**
  - `enable_localizability_guard` (with `localizability_min_xy_eigen_ratio`): dropped the
    previous-delta seed when the scan's XY spread was narrow. The docs called it an
    experimental proxy. `horizontal_localizability_eigenvalue_ratio` stays in
    `/alignment_status`; `localizability_guard_enabled`, `localizability_guard_active`
    and the `localizability_guard_current_pose` seed source go.
  - `enable_open_loop_strict_score_threshold` (with
    `open_loop_strict_min_accepted_gap_sec`, `_min_seed_translation_m` and
    `_score_threshold`): lowered the score threshold once no scan had been accepted for a
    while and the seed had moved far. No doc mentioned it. `/alignment_status` no longer
    reports `open_loop_strict_score_threshold_active`, and
    `create_lidar_localization_config.py` drops its four `--open-loop-strict-*` flags.
  - Both switches are refused when `true`.
  - `enable_registration_localizability_diagnostics` stays: it only reports, and
    `tools/benchmark/record_pose.py` records its output. `enable_local_reacquisition`
    stays: `docs/troubleshooting.md` gives it as the fix for a lost odometry-bridged
    pose and measures it on Koide.

### Validation

- The release check: two full Koide `outdoor_hard_02b` replays at 1x passed on
  `release/v1.9.0` at `8dc235f` (`main` at `028a0e2` plus the version bump), built
  without a build type, with ndt_omp_ros2 at its 0.2.0 release.
  - **Accuracy:** 0.242 and 0.240 m RMSE (0.170 m on the map), against 0.242-0.245 m
    (0.171 m) for v1.8.0.
  - **Coverage:** 100.0% diagnostic coverage in both.
  - **Alignment:** 13 ms at the median and 33-34 ms at p95, against 12-13 and 32-33 ms,
    on the same CPU model
    ([docs/koide-online-replay.md](docs/koide-online-replay.md#v190-release-verification-2026-11-10),
    `docs/validation/v1.9.0-koide-20261110`).
- Boreas, `param/boreas_ndt_velodyne.yaml` on the release build: 0.132 m RMSE over the
  first 120 s, 0.127 m with `use_imu_preintegration: true`, every scan accepted, as on
  1.8.0.

## 1.8.0 - 2026-11-07

### Added

- `min_inlier_ratio` (off at 0) gates on the share of scan points within
  `inlier_ratio_distance_m` (0.5 m) of a map point, instead of the fitness score.
  - **Why:** where the map misses structure the sensor sees, a few points metres from
    any map point dominate the fitness score's mean of squared distances. On Koide
    `outdoor_hard_01a`, alignments within 0.1-0.2 m of the ground truth score 10-24
    against a threshold of 6, and wrong poses score lower than right ones.
  - **The score:** `score_threshold * (1 - inlier_ratio) / (1 - min_inlier_ratio)`: 0
    for a perfect scan and `score_threshold` at `min_inlier_ratio`, so the measurement
    gate keeps its threshold. The pose covariance, the recovery and the EKF and GTSAM
    noise models read the same score; the reinitialization trigger's fitness explosion
    test reads the backend's own fitness. A scan of fewer than
    `inlier_ratio_min_points` (200) points gets a ratio of 0.
  - **`/alignment_status`** adds `registration_fitness_score`, the backend's own
    fitness, and `inlier_ratio`, also with the gate off. `fitness_score` stays what
    the gate reads.
  - **The distance must suit the map.** On Istanbul at 0.5 m, good alignments have
    inlier ratios of 0.58-0.93, so a preset that rejects above the threshold would drop
    a third of them at 0.8. The Istanbul preset does not reject: its GTSAM smoother
    weights the scans by the same score, and its three windows scored 0.35-0.38,
    0.89-0.90 and 0.55 m 3D RMSE, against 0.45-0.47, 0.93-0.97 and 0.56-0.57 m without
    the gate. Boreas does not change.
  - **The online Koide profile** (`tools/readme_media/koide_outdoor_hard_02b_online.yaml`)
    sets 0.8. With RKO-LIO odometry, `outdoor_hard_01a` goes from 3.64 m to 0.43 m
    RMSE, and `outdoor_hard_02b`, the release check's sequence, stays within 0.01 m
    ([experiments/inlier_ratio_gate](experiments/inlier_ratio_gate/README.md)).
  - **Without odometry**, 01a holds within 1 m to 140.2 s at 0.8 (106.4 s without the
    gate) and to 147-152 s at 0.7. There even alignments from the ground truth have
    inlier ratios of 0.48-0.76 and land up to 1 m off.

- `tools/benchmark/istanbul_replay.py` adds `last_pose_sec` and `longest_pose_gap_sec`
  to `score.json`, and `istanbul_compare.py` prints the longest gap. The errors cover
  only the published poses: `nav2_ndt_urban.yaml` scored 0.42 m 3D RMSE on the 2820 s
  window while publishing nothing after 34.7 s, a 115 s gap.

### Changed

- `param/nav2_ndt_urban.yaml` rotates the twist seed with the twist's angular velocity
  (`twist_prediction_use_angular_velocity: true`, the node default). Without it the
  seed keeps the old heading.
  - **Istanbul 2820 s:** on a 145° turn at up to 37°/s, the seed lagged 3.7° per scan.
    The preset lost the track 34.8 s in and published nothing for 115 s. It now tracks
    the whole window, at 0.974 m 3D RMSE.
  - **Istanbul 2300 s:** 0.595 m against 0.591 m.
  - **Istanbul 0 s:** 0.623 m against 0.504 m, the same in three runs. All of it is at
    42-48 s, on a straight where the seed changes by 0.1° per scan, and NDT settles
    elsewhere at a hard stretch.
  - The other presets that use twist prediction keep `false`; they were tuned on their
    own robots and data.
- `param/nav2_ndt_urban.yaml` rebuilds the local map in the background
  (`local_map_async_rebuild: true`), as the Boreas and Istanbul presets and the online
  Koide profile already do.
  - **Koide `outdoor_hard_01a`, without odometry:** rebuilding the 150 m crop in the
    callback left 10% of the clouds without a diagnostic. Coverage is now 99.8-99.9%.
    With `min_inlier_ratio` 0.8, the track holds within 1 m to 140.2 s, against 105.9 s.
    Without the gate it ends at 106.4 s either way.
  - **Koide `outdoor_hard_02b`, without odometry:** within 1 m until 28.7 s instead of
    13.1 s. The preset loses this sequence without odometry either way.
  - **Istanbul with this preset:** the 0 s and 2300 s windows score 0.504 and 0.591 m
    3D RMSE, against 0.507 and 0.586 m, with every aligned scan accepted. The preset
    loses the 2820 s window at 34.8 s either way: 345-348 of its 1500 scans are
    accepted, where `istanbul_gtsam_smoother.yaml` accepts 1499.
- `experiments/koide_imu_ab/replay.py` rebuilds the local map in the background
  (`local_map_async_rebuild`), as the online profile does. Rebuilt in the callback, the
  150 m crop of the Koide map dropped 10% of the clouds; a gap over 1 s drops the IMU
  prediction and can end the track. `--set local_map_async_rebuild=false` reproduces the
  earlier runs.

### Fixed

- With `min_inlier_ratio`, the reinitialization trigger's fitness explosion test reads
  `registration_fitness_score`. The gate's score tops out at
  `score_threshold / (1 - min_inlier_ratio)`, 30 at the defaults, so the test's 1000
  could never fire. Without the gate the two scores are the same.
- `tools/benchmark/istanbul_replay.py` delays playback by 2 s and records
  `alignment.first_scan_sec`. `ros2 bag play` published before discovery matched the
  localizer, so a run could start 0.65-1.15 s into the window from the window start's
  pose: up to 18 m behind on the 2820 s window. Three Istanbul runs diverged that way,
  one of them the "0.5 m loses the 2300 s window" of the inlier gate's first record.

### Removed

- The legacy `use_imu` deskew, deprecated in 1.6.0. It integrated the accelerometer
  without removing gravity: on Boreas it scored 1.7 m RMSE with 6% of the scans
  accepted, against 0.127 m with the IMU preintegration.
  - **`use_imu` is still declared,** so that `use_imu: true` is not silently ignored:
    the node now fails to configure with a message. `use_imu: false`, or leaving it
    out, works as before.
  - **Migration:** use `use_imu_preintegration`, with `use_continuous_time_deskew` for
    the deskew ([docs/imu_estimation.md](docs/imu_estimation.md)).
  - **The config generator** refuses `--imu-mode legacy`, and no longer writes
    `use_imu`. `--imu-mode both` and `--enable-imu` still mean the preintegration.
  - **Gone with it:** `include/lidar_localization/lidar_undistortion.hpp`, its two
    tests, the IMU callback's legacy path and its lock, and `use_imu: false` in the
    presets under `param/`.
  - **Test:** `test_imu_callback_group` checks that `use_imu: true` fails to configure.

### Validation

- The release check: two full Koide `outdoor_hard_02b` replays at 1x passed on
  `release/v1.8.0` at `d853fbd` (`main` at `64a14db` plus the version bump), built
  without a build type, with ndt_omp_ros2 at its 0.2.0 release.
  - **Accuracy:** 0.242 and 0.245 m RMSE (0.171 m on the map), against 0.233 m
    (0.181 m) for v1.7.0. The online profile now sets `min_inlier_ratio: 0.8`; off the
    map the drift is 0.353-0.357 m against 0.319-0.320 m.
  - **Coverage:** 100.0% diagnostic coverage in both.
  - **Alignment:** 12-13 ms at the median and 32-33 ms at p95, against 17 and 45-46 ms,
    on a faster host CPU (2.30 GHz against 2.10 GHz)
    ([docs/koide-online-replay.md](docs/koide-online-replay.md#v180-release-verification-2026-11-07),
    `docs/validation/v1.8.0-koide-20261107`).
- Istanbul, `param/istanbul_gtsam_smoother.yaml`: 0.24-0.27, 0.74-0.77 and 0.45-0.47 m
  horizontal RMSE on the three windows, three runs each with clean starts, as for
  v1.5.0 (0.23, 0.75 and 0.46 m).

## 1.7.0 - 2026-11-03

### Added

- `/alignment_status` reports the IMU preintegration smoother's state after each
  scan's update. The new keys are `imu_gyro_bias_{x,y,z}_rad_s`,
  `imu_accel_bias_{x,y,z}_m_s2` and `imu_velocity_{x,y,z}_m_s`, and they read `nan`
  while the smoother is off or uninitialized.
  - **Koide `outdoor_hard_01a`:** they show that the IMU runs are lost by resets, not
    by the biases (0.7-1.0°/s gyro, 0.07 m/s²).
  - **The resets:** from 107 s on, NDT accepts poses on degraded scans that are up to
    16° off. The divergence guard takes them as right and resets the smoother to them,
    zeroing the biases and giving it 3.8 m/s where the ground truth moves at 1.1 m/s.
  - **Boreas** never trips that guard
    ([experiments/koide_imu_ab](experiments/koide_imu_ab/README.md#the-smoother-is-reset-to-wrong-measurements)).


### Changed

- NDT_OMP aligns about a third faster in the node, with the same result
  ([ndt_omp_ros2 #15](https://github.com/rsasaki0109/ndt_omp_ros2/pull/15), released in
  ndt_omp_ros2 0.2.0). CI and the Docker image build ndt_omp_ros2's `humble` branch, so
  they get it; a workspace with its own checkout needs to pull it, and a binary install
  needs 0.2.0. With an older ndt_omp_ros2 the node works as before, only slower.
  - **What was slow:** in every derivative pass, each thread added its sums into its own
    entry of shared vectors, for every point. Those entries share cache lines, so the
    threads kept invalidating each other's caches. The voxel lookups also went through a
    `std::map`.
  - **Boreas 120 s preset**, two pairs of runs back to back: `alignment_time_sec`
    averages 12.2-12.4 ms instead of 18.1-19.1 ms, with a p90 of 21-23 ms instead of
    32-34 ms. The trajectory is byte-identical.
  - **Under load**, with two cores kept busy and the IMU preintegration on, the pose lags
    `/clock` by 0.12-0.16 s at p95 instead of 0.58-0.77 s, and by 0.34-0.41 s at most
    instead of 0.90-1.16 s. That was two pairs of runs back to back; none of the four
    dropped a scan
    ([docs/benchmark.md](docs/benchmark.md#boreas-vehicle-preset-replay)).
  - **On its own**, on 154 dense Boreas scans, `align()` takes 14 ms instead of 27.5 ms
    on 8 threads, and 12 ms instead of 33.6 ms on 4
    ([experiments/ndt_alignment_cost](experiments/ndt_alignment_cost/README.md#inside-align-false-sharing)).
- GICP_OMP (`registration_method: GICP_OMP`) aligns faster, with the same result
  ([ndt_omp_ros2 #16](https://github.com/rsasaki0109/ndt_omp_ros2/pull/16), in 0.2.0).
  Its cost and gradient had the same false sharing, and its correspondence search
  took slots from a shared atomic counter. On 154 dense Boreas scans against a 100 m
  crop thinned to 0.5 m, an alignment takes 10.9-11.6 ms instead of 17.9-19.5 ms on
  4 threads, with bit-identical transforms. No preset uses it.
- The fitness score of every registration attempt is computed on the registration
  threads (`include/lidar_localization/registration_fitness.hpp`).
  - **Why:** PCL's `getFitnessScore()` runs one nearest-neighbour search per scan
    point, one after another, after `align()` and outside `alignment_time_sec`. On
    Boreas that took 6.5-7 ms a scan, a fifth of the alignment again.
  - **Now:** it takes 2 ms on 4-8 threads. The searches are the same, and they are
    summed in point order as in PCL, so the score is bit-identical. None of 154
    Boreas scans differ, and the Boreas preset's 120 s trajectory is byte-identical.
  - **Cheaper NDT settings:** DIRECT1 neighbours and a looser epsilon cut the
    alignment by half or more, but converge less. From a seed 0.5 m off they end up
    to 0.6 m off, where the preset ends up to 0.3 m off. They are not adopted
    ([experiments/ndt_alignment_cost](experiments/ndt_alignment_cost/README.md)).
  - **Test:** `test_registration_fitness`
- `param/boreas_ndt_velodyne.yaml` sets `use_continuous_time_deskew: false`.
  - **What it saved:** with `use_imu_preintegration` on, the default `relative_motion`
    deskew ran on about 45 000 points a scan. That was the 3-4 ms longer scan
    preparation measured with the IMU.
  - **What it bought:** nothing. With it off the preintegration scores the same
    0.127 m; the gain comes from the IMU seed.
  - **Without the IMU:** the deskew never ran, and the trajectory is byte-identical.
  - **Fixture timing:** the Boreas fixture plays each cloud at its mid-sweep stamp,
    about 52 ms before a driver would. The gyro `imu_pose_history` deskew therefore
    cannot run on it. Timings on the same container drift between sessions
    ([docs/benchmark.md](docs/benchmark.md#boreas-vehicle-preset-replay)).

### Fixed

- The IMU preintegration smoother converges.
  - **The bug:** the prior that holds the first pose of its window had its weight on
    the diagonal but no residual. The other factors moved that pose a little every
    Gauss-Newton iteration, so the step never fell below the stopping limit, and most
    updates on Boreas ran all ten iterations.
  - **The fix:** the anchor now pulls the first pose back to where the update found
    it. Updates stop after about three iterations, and take 5 ms on Boreas instead
    of 9 ms (12-14 ms in the dense stretches).
  - **Boreas:** the RMSE is unchanged at 0.127 m. The node's lag behind real time is
    0.25-0.59 s at p95 and 0.56-0.83 s at most in three runs, against 0.46-0.70 and
    0.75-0.92 s before: about as much as it varies from run to run.
  - **Test:** `test_smoother_converges_in_a_few_iterations_with_a_full_window`
    ([experiments/imu_smoother_solve](experiments/imu_smoother_solve/README.md#the-anchor-never-let-it-converge)).

### Validation

- The release check: two full Koide `outdoor_hard_02b` replays at 1x passed on `main`
  at `6b1e693`, built without a build type, with ndt_omp_ros2 at `24c5df3`.
  - **Accuracy:** 0.233 m RMSE in both (0.181 m on the map), against 0.232 m for
    v1.6.0.
  - **Coverage:** 100.0% diagnostic coverage in both.
  - **Alignment:** 17 ms at the median and 45-46 ms at p95, against 36 and 106-112 ms.
    This ran on a slower host CPU (2.10 GHz against 2.80 GHz) in the same 4-vCPU
    container type
    ([docs/koide-online-replay.md](docs/koide-online-replay.md#v170-release-verification-2026-11-03),
    `docs/validation/v1.7.0-koide-20261103`).
- Koide `outdoor_hard_01a` online with RKO-LIO odometry, as the 02b check runs
  (`experiments/koide_imu_ab/online.py`, two runs each).
  - **Odometry carries the sequence:** both arms hold 0.17 m for the first 105 s, where
    the localizer alone lost the track at 35-111 s.
  - **Recovery:** they get through the hard stretch, and return to 0.12-0.36 m after
    the path leaves the map at 185-305 s.
  - **The preintegration:** with odometry it lowers only the hard stretch at
    105-185 s, from 0.88-0.95 to 0.71 m. The on-map RMSE goes from 0.64-0.67 to
    0.57 m, with the same acceptance and coverage.
- `ndt_num_threads: 8` stays in the Boreas preset. With 4 threads on 4 vCPUs the
  alignment takes 1-2 ms longer. With two cores kept busy, 36-43 more of the 1158
  scans drop
  ([docs/benchmark.md](docs/benchmark.md#boreas-vehicle-preset-replay)).
- Two changes to the IMU smoother's divergence guard were tried on Koide
  `outdoor_hard_01a` and are not kept.
  - **Keeping the smoother's velocity and biases on a reset:** the track is lost at
    107.0 s and 110.8 s, as before.
  - **Rejecting a measurement 2 m or 10° from the IMU prediction:** the track is lost
    earlier, and the error reaches 14-52 m. The scans that follow fail the score
    threshold too, and after a second a wrong pose is accepted.
  - **Boreas** trips neither guard
    ([experiments/koide_imu_ab](experiments/koide_imu_ab/README.md#neither-guard-change-saves-the-track)).

## 1.6.0 - 2026-11-03

### Added

- Boreas is a usable `LiDAR + IMU + GT` benchmark
  ([docs/benchmark.md](docs/benchmark.md#boreas-vehicle-preset-replay)).
  `tools/benchmark/boreas_prepare.py` builds a fixture from `s3://boreas`: a window of
  one sequence as a bag of lidar and raw IMU in the lidar frame, a map of another
  day's scans at their ground-truth poses, and the reference.
  `tools/benchmark/boreas_replay.py` replays it through a preset and scores it. On the
  first 120 s of `boreas-2021-09-02-11-42`, `param/boreas_ndt_velodyne.yaml` scores
  0.132 m RMSE, max 0.41 m, with every scan accepted (three identical runs). As it was,
  the preset scored 53 m with 1% of the scans accepted.
  - The old runs failed for three reasons outside the localizer. The removed converter
    used the wrong ground-truth rotation convention. The ~1 MB clouds dropped on the
    best-effort sensor QoS. A 300 m local map was rebuilt on every scan.
  - The preset now subscribes to `/velodyne_points` as reliable. It reuses a 100 m
    crop for 10 m and builds the next one in the background, uses a 60 m scan range
    and a queue of 10, and takes no twist (the old one was post-processed ground
    truth).
- The online Koide check (`run_koide_public_bag.py`) reports the RMSE on and off the
  map in `summary.json` (`rmse_on_map_m`, `rmse_off_map_m`, `off_map_window_sec`) and
  prints the first next to the RMSE. From 163.3 to 259.0 s after the first expected
  cloud no configuration registers: the map has no point within 2.4-8.2 m of the
  trajectory from 179 to 232 s. There the error follows the tilt of the last accepted
  scan, so the overall RMSE does not compare configurations well. The gate is unchanged.
  The online profile on `main` scored 0.176-0.183 m on the map in 11 runs, against
  0.222-0.232 m overall.

### Changed

- NDT and NDT_OMP targets are ready sooner. `pcl::Registration` builds a search tree
  over the target points in the first `align()` after `setInputTarget()`. NDT aligns
  with its voxel grid and uses that tree only for `getFitnessScore()`, but the two
  builds ran one after the other. The localizer now builds the tree on another thread
  while `setInputTarget()` builds the voxel grid. This covers every NDT target: the
  local map crop, the background rebuild, the full map at load, the map topic. The
  alignment and the fitness score do not change. A new target plus its first alignment
  takes 300 instead of 518 ms for an 80 m crop of the dense Koide outdoor map, and
  65-152 instead of 91-190 ms for 150 m Istanbul crops. With
  `local_map_async_rebuild: false`, the alignment p95 fell from 34-50 to 21-23 ms on
  Istanbul (8.4-8.9 instead of 8.2-8.6 Hz). It fell from 144 to 114 ms on the online
  Koide check (99.7% against 99.2% coverage)
  ([experiments/istanbul_ndt_tracking](experiments/istanbul_ndt_tracking/README.md#search-tree-alongside-the-voxel-grid)).
- `continuous_time_deskew_mode: imu_pose_history` runs without `use_imu_preintegration`.
  It only rotates points with a gyro-integrated history, but it used to wait for IMU
  preintegration, which also moves the published pose to the IMU smoother backend. The
  IMU callback now keeps that history on its own (in its own callback group), and the
  seed and the published pose stay as they are. Other modes are unchanged.
- The online Koide profile uses it. 100-132 s into `outdoor_hard_02b` the sensor
  turns at 83 deg/s (median); undeskewed, a cloud taken at 150 deg/s or more needed 14
  NDT iterations and ended 0.30 m off, gyro-deskewed 4 and 0.08 m (offline). Six online
  runs scored 99.5-100% diagnostic coverage, 0.222-0.232 m RMSE and 112-127 ms
  alignment p95, against 99.0-99.3%, 0.233-0.240 m and 139-156 ms for three runs
  without it ([experiments/koide_gyro_deskew](experiments/koide_gyro_deskew/README.md)).
- The online Koide profile (`tools/readme_media/koide_outdoor_hard_02b_online.yaml`, used
  by `run_koide_public_bag.py`) ignores points beyond 60 m (`scan_max_range`, was 100 m;
  0.2% of the points) and builds the next local map in the background
  (`local_map_async_rebuild`). On a 4-vCPU Jazzy container, five runs passed at
  0.235-0.239 m RMSE and 97.2-99.2% diagnostic coverage. With the old profile, six runs
  gave 0.252-0.275 m and 95.2-99.1%, and two fell below the 97% gate
  ([experiments/koide_online_coverage](experiments/koide_online_coverage/README.md)).
  The v1.5.0 verification in `docs/koide-online-replay.md` now lists those six runs and
  the v1.3.0 tag on the same setup (97.0% and 97.9%), not only the first two.
- Three misspelled members are renamed: `corrent_pose_with_cov_stamped_ptr_`,
  `map_recieved_` and `initialpose_recieved_` are now `current_…` and `…_received_`.
  No topic, parameter or diagnostic key changes.

### Deprecated

- The legacy `use_imu` deskew is deprecated. It integrates the accelerometer without
  removing gravity, times each point from its azimuth relative to the first point of
  the cloud, and needs an IMU orientation; on the first 120 s of Boreas it scored 1.7 m
  with 6% of the scans accepted, where the preset scores 0.132 m. The node warns when
  `use_imu` is on. The config generator's `--enable-imu` and `--imu-mode both` now
  enable only the IMU preintegration and print a note; they used to add the legacy
  deskew. `--imu-mode legacy` still writes `use_imu: true`, with a warning. No preset
  turned it on.

### Removed

- Eight experiment-only parameter sets are removed and no longer installed:
  - the six `param/nav2_ndt_urban_*` derivatives (`borderline_only`,
    `recovery_retry_from_last_pose`, its `_r3` and `_r3_gap1_seed15` variants,
    `rejected_seed_update` and its `_r1` variant);
  - `param/odometry/`, the FAST-LIO, KISS-ICP and GLIM configurations for Koide
    outdoor.

  Nothing in the package read them; the scripts that did went in 6825f05. Each
  derivative is `nav2_ndt_urban.yaml` with three to six overrides, and the recovery
  retry that won their comparison is in `param/public_istanbul_60s_benchmark.yaml`.
  `git checkout 7af1287` has all eight. A launch that passes one of them by path
  needs `nav2_ndt_urban.yaml` and the overrides instead.
- `param/benchmark/` is removed and no longer installed. Its 123 run manifests and
  comparison specs were inputs to the offline runners removed in 6825f05, and nothing
  has read them since; `git checkout 6825f05^` has both. The route-crop recovery
  example from one of them is now in
  [docs/global_localization.md](docs/global_localization.md#route-crop-candidates-opt-in-wp3).

### Fixed

- An IMU gap no longer holds the last sample through every scan of it.
  - **The bug:** `planCausalImuIntervals` compared its 0.5 s hold limit with the scan
    window instead of the age of the held sample, so each 0.1 s window looked covered.
  - **Koide `outdoor_hard_01a`:** the bag's 0.65 s without IMU at 104.6 s seeded six
    scans from one sample. After the next cloud gap the prediction was 0.99 m and 4.9°
    off; with the fix it is 0.61 m and 1.3° off.
  - **The track:** it now holds up to the blocked sensor at 110.2 s, and is still lost
    there.
  - **Boreas:** its IMU has no gap, and its run is unchanged.
- With `use_imu` and `use_imu_preintegration` both on (what the config generator's
  `--imu-mode both` and `--enable-imu` used to write), the IMU callback now has its own callback
  group, as it has with the preintegration alone. It used to share the cloud
  callback's, so the samples waited behind each registration and arrived in bursts
  after the scan had used a stale window. On the first 120 s of Boreas, one run got a
  median of 0 new samples per scan and another reported too long an integration
  window on 374 of 466 scans; a scan now gets 22-23 samples (median). The legacy
  deskew state takes a new lock (`test/test_imu_callback_group.cpp`). The run still
  fails, because of the legacy deskew:
  `use_imu` alone scores 1.7 m with 6% of the scans accepted, where the preset scores
  0.132 m. It integrates the accelerometer without removing gravity. The
  preintegration alone scores 0.120-0.122 m with 81-82% of the scans processed
  ([docs/imu_estimation.md](docs/imu_estimation.md#validation-state-honest-limits)).
- The IMU preintegration smoother solves its normal equations sparsely. The matrix is
  block tridiagonal over the window plus the bias rows; it was factored densely, up to
  10 times per accepted scan. Once the 50-pose window was full an update took 87-96 ms
  (synthetic drive, one core), so with an NDT alignment on top a 10 Hz node skipped
  scans: 18-19% of the first 120 s of Boreas. Assembled sparse, with the ordering
  computed once per update, it takes 13 ms and gives the same final pose to 1e-9 m. Boreas
  with `use_imu_preintegration` now processes every scan and scores 0.127 m (two
  runs; 0.132 m without the IMU)
  ([experiments/imu_smoother_solve](experiments/imu_smoother_solve/README.md)).
- The previous-delta seed is scaled to the time since the last pose, at most
  `previous_delta_max_extrapolation_sec` (new, default 1.0 s; 0 restores one delta per
  scan). It used to advance the last pose by one inter-scan motion whatever time had
  passed. So it lagged after dropped scans: on Boreas a 0.6 s gap at 9.5 m/s left it
  5 m behind, and NDT locked 4 m back along the road. It also overshot on the scan
  after a gap. On the first 120 s of Boreas with 0.6 s dropped every 10 s, the preset
  scores 0.132 m RMSE (max 0.41 m), as without gaps, against 0.8-6.3 m (max 7-60 m).
  With an 80 m scan range, where scans wait for the local map, it scores 0.139 m
  against 0.93 m. Without gaps nothing changes. The first motion after a reset, from an
  initial pose to the first scan, is applied once and not rescaled
  ([experiments/previous_delta_time_scaling](experiments/previous_delta_time_scaling/README.md)).

### Validation

- Why Boreas with `use_imu_preintegration` skipped 0.7-1.2% of its scans over 600 s.
  The cloud queue dropped them: those runs shared the CPU with a download, and in
  the dense stretches the preintegration puts the node up to 0.9 s behind real time
  even without one, against 0.23 s without the IMU, on 4 vCPUs (`cloud_queue_depth` is
  10 scans).
- The IMU preintegration on a second dataset: Koide `outdoor_hard_01a`, the localizer
  alone without odometry (`experiments/koide_imu_ab/replay.py`, the A/B prepared
  before 6825f05). Without it the localizer loses the track at 35-49 s; with it, it
  tracks to 111 s in both runs (766-774 poses of 2860 clouds against 228-321), at the
  same 0.07 m RMSE where both track. Neither covers the 380 s sequence.
  `koide_public_bag.prepare_si_bag` now converts any Koide sequence, not only
  `outdoor_hard_02b`.
- Boreas over the first 600 s (4.3 km): the preset scores 0.105 m RMSE in two runs
  (max 0.41 m, every scan accepted), and with `use_imu_preintegration` 0.098-0.099 m
  (max 0.39 m, 98.8-99.3% of the scans processed). `boreas_prepare.py` now retries a
  download cut off mid-body, and merges the map 100 scans at a time: the 600 s
  preparation was killed at 14 GB before, the map is byte-identical
  ([docs/benchmark.md](docs/benchmark.md#boreas-vehicle-preset-replay)).
- Re-measured the target build times quoted in `docs/troubleshooting.md` and
  `param/istanbul_gtsam_smoother.yaml`, which came from the unoptimized NDT_OMP before
  v1.5.0. A new NDT_OMP target takes 0.08-0.19 s for a 150 m Istanbul crop after the
  crop (0.6-0.8 s was quoted) and 0.5 s for an 80 m Koide crop (4.6-4.9 s); GICP_OMP
  takes 0.25-0.44 s (1-2 s). Without `local_map_async_rebuild` the Istanbul preset
  keeps 8.3-8.7 Hz (0.9-2.9 Hz was quoted), with it 8.9-10 Hz, at the same accuracy
  ([experiments/istanbul_ndt_tracking](experiments/istanbul_ndt_tracking/README.md#re-measured-with-the-optimized-build),
  `target_build_bench.cpp`).
- Compared `NDT_OMP` and `SMALL_GICP` on the online Koide `outdoor_hard_02b` check, the
  second public dataset after Istanbul. SMALL_GICP failed all five runs (88-93%
  diagnostic coverage, 0.32-0.41 m RMSE), NDT_OMP passed all four (99.6-100%,
  0.227-0.232 m). On the map SMALL_GICP aligned faster (22 against 38 ms median). Off the
  map it slowed down (its slowest scans took 1-8 s) and missed clouds. `NDT_OMP` stays
  the default
  ([experiments/koide_backend_comparison](experiments/koide_backend_comparison/README.md)).
- The RMSE of the online Koide check rests largely on one scan. From 163 to 259 s the
  sensor is off the map and the odometry carries the pose from the last accepted scan,
  so the tilt of that scan sets the error there. `anchor_difference.py` finds that the
  SMALL_GICP runs carry the NDT_OMP trajectory under an anchor tilted 0.47 deg further
  (0.05 m residual), and SMALL_GICP's anchor is not the worse one. Outside the stretch
  the backends score 0.192 and 0.177 m. Re-scored that way, the gyro deskew scores
  0.177 against 0.193 m. The 10 ms end gap tolerance, dropped for its RMSE, lost only in
  the stretch and ties in the map (0.175 m). Deskewing the remaining 31% of the
  clouds is not pursued
  ([experiments/koide_gyro_deskew](experiments/koide_gyro_deskew/README.md#re-scored-outside-the-off-map-stretch)).

## 1.5.0 - 2026-11-01

### Added

- `/alignment_status` reports `registration_iterations`: the iteration count of the
  selected registration attempt for `NDT`, `NDT_OMP`, `SMALL_GICP` and `SMALL_VGICP`
  (`-1` for the other backends), next to `alignment_time_sec`. A scan at or above
  `ndt_max_iterations` ran to the cap instead of converging.
- `tools/benchmark/istanbul_replay.py` scores the alignment cost into `score.json`
  (`alignment`): the share of the window's scans that were aligned, the alignment time
  (median, p95, max) and the iterations (median, p95, max, share at the cap).
  `istanbul_compare.py` prints them in a second table, and `record_pose.py` keeps
  `alignment_time_sec` and `registration_iterations` in `alignment.jsonl`.
- Add `local_map_async_rebuild` (default `false`, every registration backend): with the
  local map crop, the next target is built on a twin registration object in the
  background while scans keep aligning against the cached one, which covers every scan
  point until the pose has moved `local_map_radius - scan_max_range`. On the Istanbul map
  a 150 m crop took 0.6-0.8 s to build in the scan callback; with this the NDT_OMP pose
  rate at 21 m/s went from 0.9 to 5.2 Hz. `param/istanbul_gtsam_smoother.yaml` enables it
  ([experiments/istanbul_ndt_tracking](experiments/istanbul_ndt_tracking/README.md)).
  For the GICP backends the background task also voxel-filters the crop and aligns about
  100 of its points once, so the target covariances (small_gicp VGICP: the voxel map) and
  the search tree, which the backends build in the first `align()`, are ready when the
  scan callback swaps the target in. On the same preset with SMALL_GICP the pose rate went
  from 7.1-7.9 to 8.0-9.5 Hz (10 Hz scans) at unchanged accuracy.
- Add `param/istanbul_small_gicp.yaml`: `istanbul_gtsam_smoother.yaml` with
  `registration_method: SMALL_GICP`. On the three Istanbul windows it gave 0.26, 0.76 and
  0.45 m horizontal RMSE at 8.0-9.5 Hz, against 0.26, 0.91 and 0.54 m at 1.3-3.1 Hz for the
  NDT_OMP preset in the same session (`docs/benchmark.md`). That NDT_OMP ran unoptimized
  (first entry); optimized, it gave 0.23, 0.75 and 0.46 m at 8.9-10 Hz.
- CMake also looks for `small_gicp_vendor`, so on Jazzy `ros-jazzy-small-gicp-vendor`
  from apt enables the `SMALL_GICP` and `SMALL_VGICP` backends without a local
  small_gicp install (Humble has no such package); the configure log says when
  small_gicp support is enabled.

### Changed

- `-O2 -g` is now added only when `CMAKE_BUILD_TYPE` is unset, so `Release` builds no
  longer carry debug info. This lowers compiler memory use and binary size on small
  boards. Builds without a build type are unchanged.
- The Autoware Istanbul replay tools moved from `experiments/twist_smoother_slope` to
  `tools/benchmark/istanbul_{prepare,replay,compare}.py`, and `docs/benchmark.md` now
  describes the Istanbul benchmark (windows, GNSS reference and its pitfalls, latest
  results). `docs/imu_estimation.md` marks the twist EKF experimental and recommends the
  twist GTSAM smoother. `test/test_istanbul_benchmark_tools.py` covers them without ROS:
  the GNSS reference cleanup, the window start in the header-stamp time base, the
  initial pose and overrides, the scores and the comparison runs and summary.
- The Jazzy CI job installs `ros-jazzy-small-gicp-vendor`, so it builds, tests and
  lints the `SMALL_GICP` and `SMALL_VGICP` code (`test_local_map_async_rebuild` covers
  them); the Humble job still builds without small_gicp.

### Fixed

- Fix `NDT_OMP` and `GICP_OMP` running unoptimized: `ndt_omp_ros2` sets no
  `CMAKE_BUILD_TYPE`, so a plain `colcon build` (as in `AGENTS.md` and CI) compiled its
  NDT and GICP code without optimization, and the localizer ran that code. The
  component now compiles the `pcl::PointXYZI` instantiations itself
  (`src/ndt_omp_instantiation.cpp`) with this package's flags, whatever build type
  `ndt_omp_ros2` has. On the Istanbul windows with `param/istanbul_gtsam_smoother.yaml`,
  NDT_OMP went from 3.1, 3.0 and 1.5 Hz to 8.9, 10.0 and 10.0 Hz (10 Hz scans; median
  alignment 223-262 ms to 11-12 ms), and horizontal RMSE from 0.37, 0.88 and 0.47 m to
  0.23, 0.75 and 0.46 m (median of three runs, 4 cores). Building `ndt_omp_ros2` with
  `-DCMAKE_BUILD_TYPE=Release` gave the same result
  ([experiments/istanbul_ndt_tracking](experiments/istanbul_ndt_tracking/README.md#unoptimized-ndt_omp)).
  The Istanbul NDT_OMP pose rates in the entries below match such a build. On Koide
  `outdoor_hard_02b`, `run_koide_public_bag.py` failed with that build (12-13 of 2,209
  clouds aligned) and now passes (0.254 and 0.262 m RMSE;
  [docs/koide-online-replay.md](docs/koide-online-replay.md#v150-release-verification-2026-11-01)).
- Log an error at map load when the full-map NDT voxel grid needs more cells than int32
  indexes: the target is then empty and NDT does not register (troubleshooting, *NDT
  Does Not Correct the Pose on a Large Map*). `param/istanbul_gtsam_smoother.yaml` now
  crops the map. On three windows of the Autoware Istanbul bag the preset went from
  5.9, 20.1 and 51.1 m to 0.26, 1.11 and 0.51 m horizontal RMSE (median of three runs)
  ([experiments/istanbul_ndt_tracking](experiments/istanbul_ndt_tracking/README.md)).
- Fix the twist GTSAM smoother (`use_gtsam_smoother`) dropping motion at every NDT
  update: it put the NDT pose, a measurement at the scan stamp, on a node built from all
  twist received until the scan was processed, so each update lost speed x processing
  delay and the next NDT seed started behind. It now splits the twist at the scan stamp
  and seeds NDT at the scan stamp. The twist subscription queues 1000 messages (was 5),
  so twist received while a scan holds the state lock (a local map crop) is no longer
  dropped.
- The twist GTSAM smoother's NDT seed follows the slope: `predict()` takes the last NDT
  roll and pitch, only `cos(pitch)` of the forward speed is planar odometry, the rest
  moves the seed's z, and the yaw rate turns the heading at `cos(roll) / cos(pitch)`. On
  the graded Istanbul windows z no longer falls behind while NDT is rejected (worst z RMSE
  of three runs 19.4 m to 2.0 m and 28.1 m to 0.47 m); the first measurement, made while
  NDT did not register, had rejected it
  ([experiments/twist_smoother_slope](experiments/twist_smoother_slope/README.md)). The
  experiment keeps a replay harness for the bag, and `docs/dev/benchmarking.md` again has
  working Istanbul download steps.
- Fix the twist EKF (`use_twist_ekf`) pulling the state back at every NDT update: it
  compared the NDT result, the pose at the scan stamp, with the state predicted up to
  the latest twist. It now carries the result along its predicted trajectory from the
  scan stamp to the state's time, and seeds NDT and publishes with the pose at the scan
  stamp. On the Istanbul windows A and C the EKF went from 19 and 270 m to 0.25 and
  0.54 m horizontal RMSE; window B still fails in z
  ([experiments/istanbul_ndt_tracking](experiments/istanbul_ndt_tracking/README.md)).

## 1.4.0 - 2026-10-27

### Added

- Maps far from the origin (#68): the localizer warns at load when map coordinates
  reach 131 km, where float32 points and poses are 1.6 cm or more apart. A synthetic
  check found Autoware MGRS maps (up to 100 km) usable as they are (the pose moved by
  at most 7.8 mm), while UTM coordinates moved it by up to 0.18 m and need shifting
  near the origin. See
  [troubleshooting](docs/troubleshooting.md#maps-far-from-the-origin-mgrs-utm-68)
  and [experiments/large_map_coordinates](experiments/large_map_coordinates/README.md).
- Add `/map_switch` (`std_msgs/String` holding a `.pcd` or `.ply` path): replaces the
  map at runtime and keeps the current pose. A map that fails to load or has no points
  leaves the current one. If the new map has a different origin, publish `/initialpose`
  right after the switch; the global localization node keeps the map it was started
  with.
- Add `publish_tf` (default `true`). `false` turns off every TF the localizer
  broadcasts, for setups where another node (for example `robot_localization` fusing
  `/pcl_pose`) owns `map -> odom`; `/pcl_pose` and the other topics are still
  published. See [Mode C in the frame contract](docs/frame_contract.md).
- Quickstart reports tracking health after startup. `localization_status_node.py`
  prints one line when tracking starts, weakens (few or no scan points, poor match,
  CPU overload), is lost, stops receiving scans, or comes back, each with what to do,
  and RViz shows the same status as a colored label above the robot (**Localization
  Status** display). A change is reported once it has held for 2 s. No accepted scan
  for 5 s reads as lost, or as "the pose follows odometry only" (orange) while an
  external `odom ->` TF still arrives: on the Koide outdoor_hard_02b replay RKO-LIO
  kept the pose within 0.31 m through 70 s of rejected scans, while on
  outdoor_kidnap_a, with the odometry stopped too, the pose was 55-72 m off. Odometry
  only cannot tell a good bridged pose from a wrong reset. Diagnostics only;
  `--no-status` (launch arg `show_status:=false`) turns it off. Topics:
  `/localization_status/status` (JSON: `phase`, `cause`, `label`) and
  `/localization_status/marker`.
- Add a Docker image (`docker/Dockerfile`, Jazzy by default, `ROS_DISTRO=humble`
  also builds) with ndt_omp_ros2, and `docker/smoke_status.sh`, which runs quickstart
  on a synthetic map and scan stream and checks the status lines; CI runs both. See
  [docs/docker.md](docs/docker.md).
- Add a sparse-band global search: `sparse_band_min_points` (G2 node, default 0 =
  off; launch arg `g2_sparse_band_min_points`; quickstart
  `--global-sparse-band-min-points`, **default 512**). A scan with fewer 2D points than
  this in the height band (counted before the scan-point cap) is searched again from
  the sensor plane up, with 1024 points, 32 candidates and NDT-refined poses, and the
  answer reports `sparse_band_search`. With quickstart defaults the JEPLO Go2 started
  correctly in all 12 capture-room runs (before: 3-5 wrong) and now also on the
  Long_Stairs and Outdoor2 self maps; Outdoor1 stays ambiguous and asks for a manual
  pose. On handheld Koide replays it fired on no query
  ([experiments/go2_wide_map_global_init](experiments/go2_wide_map_global_init/README.md#searching-again-only-when-the-band-is-sparse-round-4)).
- Add `seed_correction_guard_exact_start_translation_m` (node default `0`, off;
  quickstart configs `0.1`): when the first accepted update after an initial pose
  corrects it by at most this much, the seed correction guard's warmup ends at once.
  It stops the EIL_Box jump, where NDT accepted 1.7-2.0 m aliased corrections right
  after a correct initial pose and the track slid 4.5 m: on a controlled ground-truth
  start both runs held, where the previous quickstart settings lost both. On the EIL,
  wide-map and Koide regression replays it fired once, on a correct start
  ([experiments/post_init_jump](experiments/post_init_jump/README.md)).
- Add opt-in quickstart options for global search with a sensor low above the
  ground: `--global-z-min` / `--global-z-max` (the G2 scan height band, launch
  args `g2_z_min_m` / `g2_z_max_m`, defaults 0.5 / 5.0 m as before) and
  `--occupancy-inflate-radius-m` (inflation of the generated grid, default 0.6 m as
  before, cached separately). On the JEPLO Go2 self maps (Long_Stairs, Outdoor1,
  Outdoor2), which never initialized, the recipe in
  [go2_mid360_quickstart.md](docs/go2_mid360_quickstart.md#large-maps) initialized
  all six runs without a wrong start (later: 5 of 6, one Outdoor2 run stayed ambiguous
  and asked for a manual pose), and in the capture room all 12 EIL runs, where
  the defaults started wrongly in 5 of 16 on the same (rebuilt) map. The 2D search saturated: about 100 scan points
  above an upside-down MID-360 matched a 0.6 m inflated grid perfectly at many
  places, so the truth rarely reached NDT
  ([comparison](experiments/go2_wide_map_global_init/README.md)). Defaults are
  unchanged: only Go2 data was compared. The G2 node logs its height band at startup.
- Add `tools/benchmark/jeplo_to_pc2_bag.py` and `build_map_from_odometry.py`: the
  public JEPLO dataset now ships only raw Livox bags, so the Go2 suite's PointCloud2
  bags and self maps are rebuilt from them (docs/benchmark.md).
- Add an experimental opt-in G3 confirmation mode for odometry dropouts
  (`odometry_confirmation_mode:=segment_defer`, quickstart
  `--supervisor-odometry-confirmation-mode`). Answers confirm each other only across
  gapless odometry, and queries wait while odometry is out. The default
  (`window_waiver`) is unchanged; see
  [the synthetic comparison](experiments/odometry_dropout_confirmation/README.md).
  A Koide replay (three runs per mode) did not support promotion: the mode
  regresses `outdoor_kidnap_b` recovery, where RKO-LIO odometry drops out
  throughout.

### Changed

- Quickstart discovery and errors:
  - map errors list the `.pcd`/`.ply` next to a directory or missing file as `--map`
    options, and name wrong extensions and empty files;
  - only published topics count, the localizer's own `/map` and `/initial_map` are
    not scan candidates, and a running localizer (`/alignment_status` published)
    is reported;
  - when a `nav_msgs/Odometry` topic is published, discovery reads the topic list
    again and waits up to 10 s for its `odom ->` TF, and names the topic in a hint
    if the TF never arrives. RKO-LIO publishes the TF only after its first scans
    (7 s after a cold Koide bag started), and DDS can discover it after the bag
    player; Koide replays started with `odometry=none` and failed global
    initialization in both cases.
- `run_benchmark.py` lists runs whose RKO-LIO odometry stalled (registration loop
  over 10 s), and `score.json` keeps the longest loop. Such runs looked like
  localizer failures in the post_init_jump replays.
- Record why the Go2 global search settings stay opt-in
  ([experiments/go2_wide_map_global_init](experiments/go2_wide_map_global_init/README.md#should-these-settings-be-the-defaults-koide-handheld)).
  On handheld Koide replays, a 256-point version initialized later in all 12 runs and
  wrongly in 2; the defaults were right in all 12. On the Go2 data, consecutive
  answers of the defaults' saturated 2D search mostly agree 1-3 m off the robot,
  which the two-view startup consensus then confirms; starting each query's yaw
  sweep at another sample did not change that (not promoted).
- CI runs the C++ tests (`colcon test`) and the whole Python suite (`pytest test/`) on
  Humble and Jazzy (#238), with Node 24 actions and a ccache compiler cache (#240).

### Fixed

- `use_twist_ekf` predicts along slopes: the forward speed is split by the last NDT pitch
  into horizontal and vertical motion (z was held constant), and the body yaw rate turns
  the heading at `cos(roll) / cos(pitch)` of its value. On level ground the EKF is
  unchanged (bit-identical state and covariance). The twist GTSAM smoother stays planar.
- `use_odom` prediction applies the `/odom` angular velocity about the body axes
  (composed with the current orientation) instead of adding it to roll, pitch and yaw,
  which turned a tilted robot about the wrong axes. Before #236 a tilted pose was also
  rotated with zero angular velocity: roll and pitch were recomposed in the wrong
  order. On level ground the prediction is unchanged.

## 1.3.0 - 2026-10-09

- Add an opt-in 75 m local-map preset for online Koide replay with RELIABLE points
  and depth 10. Two paired repeats reduce diagnostic p95 lag by 44-56% and localizer
  peak RSS by about 44%, at comparable map-frame position RMSE (~0.26 m); see
  [online replay measurements](docs/koide-online-replay.md) (#212).

- Add `run_koide_public_bag.py`: one command verifies/downloads official Koide data,
  prepares SI IMU input, runs online RKO and localization at 1x, supplies one GT seed,
  and saves a map-frame accuracy/diagnostic coverage report with logs and provenance.
- Quickstart lists ambiguous sensor-topic candidates and the option to select one,
  explains missing inputs, and reports configuration-write errors with a suggested
  `--output` option instead of a Python traceback.
- Bound visualization path history to 2000 poses by default (`path_max_poses`),
  including lifecycle initialization, and report its size in diagnostics (#134).
- Infer FLOAT64 timestamp units once per cloud; support explicit seconds/ns
  overrides while preserving floating-point `t` seconds (#208).
- Add an opt-in soft odom correction gate that preserves independent measurement
  rejections, with regression tests for poor fitness and timestamp boundaries (#208).

### Added

- `min_registration_points` (default 0, off): a scan with fewer points than this after
  filtering is skipped like an empty one (`filtered_scan_too_sparse`) instead of being
  registered on almost no geometry. On Koide `outdoor_kidnap_b`, scans with 6-56 points,
  taken while the sensor was covered, had been accepted with 2 m / 21 deg corrections.

- Opt-in `level_map_to_odom`: `map -> odom` keeps only its yaw, so a tilted registration
  does not tilt the poses bridged on a gravity-aligned odometry. On Koide
  `outdoor_hard_01a` (165 s outside the map) RMSE 3.72 -> 0.67 m; on `outdoor_hard_02b`
  0.26 -> 0.35 m. See troubleshooting before enabling it.
- The point cloud subscription accepts the standard ROS reliability override
  (`qos_overrides.<topic>.subscription.reliability`).
- Opt-in local re-acquisition after an odometry-bridged outage
  (`enable_local_reacquisition`, `local_reacquisition_occupancy_yaml`, ...). While scans
  are rejected and the pose is carried by external odometry, a branch-and-bound search
  restricted to the bridged heading window proposes candidates around the bridged pose,
  refines them with the normal registration against the target already cropped there,
  and seeds the next scan from an unambiguous fit; the normal measurement gate on that
  scan decides whether it becomes the new `map -> odom`.
- `local_map_update_distance` reuses the cropped local-map registration target until
  the crop center has moved that far (default `0` re-crops whenever the center moves).
- Opt-in seed-agnostic jump guard: `enable_seed_correction_guard`,
  `seed_correction_guard_translation_m`, `seed_correction_guard_yaw_deg`,
  `seed_correction_guard_release_rejections`, `seed_correction_guard_warmup_accepts`.
  Rejections report `seed_correction_guard_rejected` and count as rejected measurements
  for recovery/reinitialization.

- Added `quickstart.py` and `quickstart.launch.py` for one-command configuration,
  sensor-topic discovery, localization, RViz, and actionable bringup output.
- Added map-content-bound pose persistence and guarded startup initialization. A saved
  pose must pass pre-publication NDT scoring, while a BBS_2D candidate requires active
  3D NDT scoring and distinct-scan consensus. Stale, weak, ambiguous, inconsistent, or
  exhausted candidates fall back to RViz without publishing an identity pose.
- Added `rviz/localization_mid360.rviz` for MID-360 profiles (`/livox/points`) and a
  `Global Candidates` PoseArray display (`/global_localization_node/candidates`) in both
  RViz configs; `quickstart.launch.py` now selects the RViz config by profile.
- Added `watch_alignment.py` for colored one-line `/alignment_status` monitoring with
  next-action hints and optional CSV recording (diagnostics only).
- Added `watch_startup.py` for one-line `/startup_initialization/status` progress
  (saved pose → global search → verify → RViz fallback).
- `quickstart.py` now prints an actionable `Next:` line (verify pose output, keep the
  robot stationary for guarded search, or set 2D Pose Estimate in RViz), including in
  `--dry-run`.
- Bringup doctor failures now point at the right docs (`troubleshooting.md`,
  `map_alignment.md`, `frame_contract.md`, `site_setup.md`, `global_localization.md`).
- G2 `global_localization_node.py` publishes JSON query progress on `~/status`
  (`started`/`search`/`scoring`/`done`) so 10–20 s queries are observable while they run.
- The public validation dashboard now includes an engineering-evidence table (WP1/WP2/
  Koide rows, labeled not-a-claim) with artifact links and the GIF gallery pointer.

### Changed

- `param/nav2_ndt_urban.yaml` sets `local_map_update_distance: 10.0` again (it was
  reverted in #153). With RKO-LIO keeping its motion across scan gaps (rko_lio#16), live
  1.0x replays of the Koide `outdoor_hard_02b` README setup publish ~6.5 instead of
  ~1.1 poses/s, at RMSE 0.33-0.36 m in 4 of 4 runs (0.31-0.98 m without it).
- `param/mid360_legged.yaml` registers against the full map (`enable_local_map_crop:
  false`). The 80 m crop was rebuilt on every scan, which on JEPLO (Go2, MID-360)
  processed 20% of the Long_Stairs scans and lost Outdoor1 (20.8 m ATE). Reusing it for
  20 m restores the accuracy, but in live replays with the online RKO-LIO front end each
  re-crop of the dense outdoor map still stalled the output for 1.8-2.0 s; without the
  crop the accuracy is the same and the longest gap is 0.1 s. The crop settings
  (`local_map_radius: 80.0`, `local_map_update_distance: 20.0`) stay for maps too large
  to register against whole.
- Continuous-time deskew now defaults on in the component, launch files, and shipped
  presets. Readiness guards preserve the original scan when point timing or motion data
  is unavailable; `use_continuous_time_deskew:=false` remains the rollback switch.
- Quickstart global initialization now defaults on when a matching occupancy map is
  supplied. It remains inactive without that required asset and can be disabled with
  `--no-auto-initialize`.
- Public rosbag regression launches now use simulated time and explicitly preserve the
  HDL no-IMU/IMU comparison conditions instead of inheriting launch defaults.

### Fixed

- Global re-initialization seeds its reset at the height G2 verified the candidate at
  (NDT's converged z, else the scoring z) instead of the last localizer pose's z. After a
  kidnap that pose had been bridged on drifting odometry and was 12.5 m above the ground
  on Koide `outdoor_kidnap_b`, so resets within ~1 m in xy could not register.
- The TF buffer keeps 120 s instead of 10 s. An initial pose is anchored to `map -> odom`
  through `odom -> base` at its own stamp, and global re-initialization stamps its reset
  with the scan it searched; with a 13.6 s search the odom TF was already gone, so every
  reset was dropped ("extrapolation into the past") on a real-time Koide
  `outdoor_kidnap_b` replay (7 of 7; 0 of 8 after the change).
- `generate_occupancy_map_from_pcd` is back, as a C++ executable. The Python tool was
  removed with the offline tooling, but `nav2_navigation.launch.py`
  (`generate_map_from_pcd:=true`), local re-acquisition and global localization still need
  an occupancy grid of the 3D map, and the launch failed when asked to generate one. The
  output matches the removed tool (Koide `outdoor_kidnap` map: 9 of 893k cells differ) and
  loads with the same reader as local re-acquisition.
- The standalone, Nav2 and MID-360 launch files activate the localizer through bounded
  `GetState`/`ChangeState` calls (`start_lifecycle_node.py`) instead of chained transition
  events, which could miss a transition and leave the node inactive. Activation failure,
  an unexpected state or a 60 s deadline now fails the helper visibly; a slow but valid
  reply is still accepted.
- Registration results with NaN or infinite fitness are rejected as
  `registration_fitness_non_finite`, even when score-threshold rejection is disabled; they
  cannot update the rejected seed or pass consistency recovery, and diagnostics classify
  them as `bad_match`. Non-finite registration poses are rejected before they reach the
  pose backend.
- Rejected updates are counted when motion prediction is disabled, so the recovery retry
  from the last pose still triggers.
- After a rejected-update streak, deskew keeps the held relative motion paired with its
  own duration instead of the whole interval since the last accepted scan, which
  understated the motion rate.
- Accepting an initial pose invalidates the previous `map -> odom` anchor and odometry
  bridge history, even when the odometry TF for the new stamp is not available yet.
- PointCloud2 point and time readers honour row padding (`row_step` larger than
  `width * point_step`) instead of reading padding bytes as points.
- Legacy IMU deskew initializes its history before the first update and looks up
  interpolation samples in the right direction.
- The measurement-gate warning reports the actual rejection reason, fitness, threshold and
  correction instead of always claiming the fitness exceeded the threshold.
- `scripts/setup_local_env.sh` resolves the local workspace root across the supported
  layouts.
- NDT no longer registers against a thinned map when `enable_local_map_crop` is on. The
  full-map path hands NDT the unfiltered map, but the crop path voxel-filtered the crop
  with the scan `voxel_leaf_size`, so enabling the crop changed the target density. On
  JEPLO Outdoor1 (crop radius 80 m, `local_map_update_distance: 5.0`) that locked onto a
  wrong place (ATE 22.9 m, 99.6% accepted); the unfiltered crop gives 0.03 m, as without
  a crop. GICP-family backends keep the filtered crop.
- `lidar_localization.launch.py` and `mid360_legged_localization.launch.py` no longer
  overwrite the parameter YAML with launch-argument defaults. Unset arguments keep the
  YAML value (or the previous default when the YAML omits it); explicit arguments still
  win, and the static TF publishers use the resolved `base_frame_id`. Previously, e.g. a
  generated config with `use_continuous_time_deskew: false` or a YAML `base_frame_id`
  was silently replaced by the launch default. `mid360_legged.yaml` now carries the
  former launch default `map_path: /map/map.pcd`.
- Direct twist reception no longer waits for the localization state lock, so twists
  keep arriving while a scan is being registered. Each admitted scan uses the latest
  finite twist at or before its source stamp (bounded 1024-sample history) for both
  its registration seed and rejected-scan advancement, instead of whichever message
  arrived last. Non-finite twists are ignored. EKF/GTSAM twist routes still update
  under the state lock, and callbacks from a cleaned-up configuration are discarded.
- Twist prediction no longer extrapolates an unstamped initial pose by the maximum
  prediction interval before the first simulated clock. Rejected-scan prediction
  uses the same time validation as registration seeds.
- Twist prediction no longer counts the inter-scan motion twice: after an accepted
  update the stored prediction was already extrapolated by the previous delta, and the
  twist seed then integrated the same motion again on top of it. The stored pose
  now consistently refers to its timestamp, including when twist becomes available
  after previous-delta fallback; previous-delta extrapolation happens at seed selection.
- The first scan after map load no longer stalls for ~1 s: `pcl::Registration` builds
  its target search tree lazily in the first `align()` (even for NDT, which does not use
  it). The full-map target is now warmed up at map load, so the scans that follow are
  not dropped while the robot keeps moving.
- Floating-point per-point time fields named `t` / `offset_time` / `timestamp` are now
  read as seconds; only integer ones are nanoseconds. An absolute float64 `t` (e.g.
  converted Livox clouds) was scaled by 1e-9, collapsing the scan duration to ~0.

## 1.2.0 - 2026-07-22

Tightly coupled GLIL, exact point-cloud downsampling, and guarded kidnapped-pose
recovery. Release boundary: PR #128 merged at `04bc8c7`; Humble and Jazzy CI passed,
the Python suite reported 314 tests plus 140 subtests passed, and the pinned GLIL
container passed its embedded CTest suite.

### Tightly Coupled GLIL

- Combined IMU preintegration, exact-coreset scan-to-scan GICP, and exact-coreset
  scan-to-prior-map GICP in one GLIM fixed-lag factor graph, following the estimator
  structure of Koide et al. ICRA 2024 and deferred exact downsampling of Koide et al.
  ICRA 2025.
- Added continuous `odom -> base_link` output through map loss and one bounded
  `map -> odom` authority; map-factor loss, rejected candidates, and recovery never
  reset raw odometry or introduce a second TF parent.
- Added verified map-state epochs, time-aligned 32-candidate BBS/GLIL re-ranking, and
  three-frame full-resolution consensus for kidnapped-pose recovery.
- Recovery loss now checks both overlap fraction and the absolute map-factor inlier
  floor, closing the misleading 12/12-style sparse-overlap case while ignoring empty
  transport frames.
- Published reproducible 01a/01b/02a/02b and outdoor-kidnap A/B runners, measurements,
  and six GLIL-only replay GIFs in `docs/koide_gif_gallery.md`.

### Validation Boundary

- Full 01a, 01b, and 02a runs passed accuracy, continuity, real-time playback, queue,
  and TF/reset gates. The final 02b run passed accuracy and TF gates; its CPU-contended
  playback result is explicitly labeled rather than claimed as clean throughput.
- Outdoor kidnap A and B both ended `recovered_true`, at 0.074 m and 0.041 m final
  error respectively, with zero TF jumps, zero unauthorized resets, and drained final
  queues.
- The tightly coupled GLIL path is the measured main configuration; NDT is not launched
  alongside it. Legacy split prior-map localization remains available for comparison.

### Added

- `failure_category` key on `/alignment_status` distinguishing
  `missing_map` / `missing_initial_pose` / `weak_overlap` / `bad_match` /
  `stale_prediction` / `overload` / `healthy`, with `*_active` companion flags
  and three `diagnostics_*` tuning parameters (docs: `troubleshooting.md`)
- `scripts/analyze_pose_covariance_calibration.py` to calibrate `/pcl_pose`
  covariance against ground-truth replays
- G2 runtime global localization service: `scripts/global_localization_node.py`
  answers `std_srvs/Trigger` queries on `~/query` with map-wide BBS_2D
  candidates on `~/candidates` (opt-in node; default launch unchanged), with
  ROS-free query logic in `scripts/global_localization_query.py`
- `scripts/render_global_localization_demo_gif.py` renders the
  kidnapped-start -> global localization -> tracking-resume demo GIF
- `scripts/diagnose_local_map_crop_coverage.py` decides offline whether a Boreas
  `local_map_crop_too_small` cliff is a map-coverage problem or prediction-driven
  divergence, by counting map points within `local_map_radius` of every
  ground-truth pose (no ROS / no localizer); core unit-tested in
  `test/test_local_map_crop_coverage.py`
- G3 guarded automatic reinitialization: `scripts/reinitialization_supervisor_node.py`
  connects `/reinitialization_requested` to the G2 query service and republishes
  `/initialpose` only when explicit safety guards pass (opt-in node; default
  launch unchanged). The decision logic is the ROS-free state machine in
  `scripts/reinitialization_supervisor_policy.py` -- candidate-score floor, minimum
  reset spacing, post-reset recovery evidence, and a non-self-resetting attempt
  ceiling -- regression-tested against unsafe-publication and false-acceptance
  sequences in `test/test_reinitialization_supervisor_policy.py`
- `docs/global_localization.md`: operations guide for running the G2 service and
  the G3 supervisor (commands, parameters, and the supervisor's safety guards)

### Changed

- `make_bbs_relocalization_attempts.py` branch-and-bound search is ~8x faster
  (precomputed per-yaw/level integer offset tables + adaptive FFT hit maps)
  with exactly identical candidate output
- `/pcl_pose` covariance default model is now `error_floor`, calibrated against
  ground truth on Koide outdoor_hard_01a and Autoware Istanbul (per-axis 2σ
  coverage ≥ 96 % on the calibration runs); the v1.1 heuristic remains
  available as `pose_covariance_mode: fitness_scaled` (docs:
  `pose_covariance.md`, issue #72)
- Documented the single-threaded-executor invariant that serializes the node's
  shared pose state without locks, so a future executor change cannot silently
  introduce a data race (issue #54)

## 1.1.0 - 2026-06-11

Reliability sprint, Jazzy support, and the artifact-first relocalization /
global-localization foundation. Release boundary:
`run_release_regression_suite.sh` `overall_pass=true` on a Jazzy build
(2026-06-11, commit `64da698`); see `docs/dev/public_validation_log.md`.

### Added

- `scripts/run_public_demo.sh` for the 30-minute Autoware Istanbul public demo path
- `scripts/run_public_validation_dashboard.sh` for Markdown/HTML public validation dashboards
- `param/benchmark/v1_1_boreas_dry_run_endpoint.example.yaml` for the v1.1 MVP dry-run endpoint chain
- `scripts/run_v1_1_relocalization_smoke.sh` to guard the v1.1 claim boundary
- `docs/dev/global_localization_roadmap.md` defining the G1/G2/G3 global localization phases
- `docs/dev/development_plan.md` dated execution plan linked from README and the roadmap
- `scripts/make_map_grid_relocalization_attempts.py` map-wide candidate baseline that needs no route prior
- `scripts/make_bbs_relocalization_attempts.py` BBS_2D branch-and-bound candidate generator over the occupancy-grid pyramid

### Reliability / Claim Boundary

- add `docs/frame_contract.md` for `map` / `odom` / `base_link` expectations and issue #58 / #27 guidance
- publish TF immediately on `/initialpose` and add explicit frame/map diagnostics for issue #47
- add `docs/troubleshooting.md` for bringup failures and `/alignment_status` interpretation (issues #70, #35, #43, #48)
- add `docs/map_alignment.md` for map frame / initial pose alignment (issues #75, #44)
- add `docs/pose_covariance.md` for `/pcl_pose` covariance semantics (issue #72)
- document Istanbul public demo RMSE run variance; identical seed/map can yield ~`1.2 m` or late-run drift outliers
- tune public Istanbul 60 s preset with `local_map_crop` and `recovery_retry_from_last_pose` (`r3`, `gap<=1 s`, `seed<=15 m`)
- reconfirm public regression suite after drift tuning; Istanbul gate `1.00 m` and HDL IMU checks pass (2026-06-10)
- enable `recovery_retry_from_last_pose` on Koide outdoor manifests; `180 s` acceptance rises from `71` to `473+` ok rows
- reconfirm Koide outdoor manifests after recovery tuning; acceptance holds on `180 s` reconfirm (`486/753 ok_rows`) with run-to-run RMSE variance
- fix `boreas_localization_120s.yaml` dataset paths; baseline smoke shows `37/961 ok_rows` with `local_map_crop_too_small` bottleneck
- add `param/boreas_ndt_velodyne.yaml` and Boreas cliff sweeps; first `12 s` tracks (~`0.04 m`) before fitness reject streaks, `local_map_radius=300` improves 60 s RMSE to `39.5 m`
- tune Boreas preset throughput (`voxel 1.5`, `ndt threads 8`, `cloud_queue_depth 1`); 120 s matched rises to `45` with align median `0.018 s`
- add Boreas seed-management sweep; `post_reject_strict` + `rejected_seed_update` + `max_twist_prediction_dt=0.1` improves 60 s matched to `49` / RMSE `45.7 m`; 120 s confirm matched `52` / RMSE `47.8 m`
- guard `use_odom` integration until initial pose is valid and keep pose finite for NDT init guess
- ignore non-finite `/initialpose` payloads and stop eager scan replay during pose reset
- v1.1 relocalization is documented as a validated dry-run `/initialpose` command artifact only
- guarded reset publication and post-reset observation remain experimental and outside the public MVP endpoint
- automatic runtime recovery and production-grade global relocalization are explicitly out of scope

### ROS 2 Distro Support

- README badges and support matrix now show **Jazzy-first / Humble-compatible**
- GitHub Actions workflow updated to `actions/checkout@v4` and `push` on `main`
- Jazzy CI still builds against `ndt_omp_ros2` `humble` branch until a dedicated Jazzy branch exists upstream
- `scripts/setup_local_env.sh` resolves the ROS distro (`LIDAR_LOCALIZATION_ROS_DISTRO`, `ROS_DISTRO`, humble, jazzy) instead of hardcoding Humble
- HDL sample fetch patches rosbag2 `offered_qos_profiles` metadata per distro so `ros2 bag play` works on Jazzy
- public regression suite passes on a Jazzy build (2026-06-11): Istanbul `0.673 m` translation RMSE, HDL medians `468.5 / 459.0` pose rows
- Nav2 plugin type names switched from the Humble lookup form (`nav2_navfn_planner/NavfnPlanner`, `nav2_behaviors/*`) to the `::` type form required by Iron+ and accepted by Humble
- `param/nav2_humble_pointcloud.yaml` works with Jazzy bringup: explicit `plugin_lib_names` removed (double registration crashes Jazzy `bt_navigator`), `collision_monitor` and minimal `docking_server` sections added for the Iron+ lifecycle set
- Nav2 reinit supervisor regression prints route-bounded occupancy-map bootstrap commands when the map artifact is missing on a fresh workspace

## 1.0.0 - 2026-03-30

Initial repo-ready Nav2-focused release.

- added Nav2-oriented launch flows with `nav2_lidar_localization.launch.py` and `nav2_navigation.launch.py`
- added smoke and replay helpers including `run_nav2_demo_smoke`, `run_nav2_replay_smoke`, and `send_nav2_goal.py`
- added occupancy map generation from PCD with `generate_occupancy_map_from_pcd.py`
- added benchmarking and comparison helpers for rosbag-based localization evaluation
- added local-map crop, twist-based prediction, borderline seed rejection gate, diagnostics, and replay-oriented utilities
- fixed `NDT_OMP` runtime keep-alive issues seen in replay and fixed the shutdown-only `SIGINT` crash path
- set the recommended Nav2 preset to `param/nav2_ndt_urban.yaml`

Known limitation at this release:

- long-duration urban replay robustness is improved enough for smoke and controlled validation, but not yet solved well enough to claim fully stable long-horizon operation in all cases
