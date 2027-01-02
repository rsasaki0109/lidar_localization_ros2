# Runtime Details

Behavior that matters once the localizer runs, moved out of the README.

## Parameter precedence

With `lidar_localization.launch.py`, `mid360_legged_localization.launch.py` and
`nav2_lidar_localization.launch.py`, the parameter YAML (`localization_param_dir:=...`)
is the source of truth. Frame, IMU and deskew launch arguments, `map_path` (the last
two files) and the initial-pose arguments (MID-360 only) override it only when you pass
them. The static TF publishers use the same resolved `base_frame_id` as the node.

`nav2_lidar_localization.launch.py` has two exceptions that override the YAML unless you
pass another value: `enable_map_odom_tf` (`true`, Nav2 needs `map -> odom`) and
`use_imu_preintegration` (`false`).
`nav2_navigation.launch.py` also sets the frames and `use_sim_time`, for the whole stack.

## Deskew

Continuous-time deskew is on by default. Until point timing and motion data are
ready, it leaves scans unchanged. To turn it off, launch with
`use_continuous_time_deskew:=false`.

Livox FLOAT64 `timestamp` fields can hold nanoseconds. `point_timestamp_unit: auto`
(the default) picks one unit for the whole cloud, including points near the scan
start. Set `seconds` or `nanoseconds` explicitly for ambiguous data. Floating
`t`/`offset_time` fields are always seconds and integer time fields are always
nanoseconds. See [IMU and deskew](imu_estimation.md).

## Quickstart initialization options

- `--no-auto-initialize` disables saved-pose restoration and global initialization.
- Global search scores candidates at the map's ground under them plus 1.0 m. If the
  sensor sits much higher or lower, pass its height above the ground with
  `--sensor-height`, or one fixed map-frame z with `--global-seed-z`.
- To build the occupancy grid yourself:
  `ros2 run lidar_localization_ros2 generate_occupancy_map_from_pcd --pcd map.pcd --output-dir maps`,
  then pass it with `--occupancy-map maps/map.yaml`.
- If no safe candidate is found, quickstart asks for **2D Pose Estimate** in RViz. It
  never falls back to the map origin.

Details: [quickstart and automatic initialization](quickstart.md).

## Runtime health watchdog (`/diagnostics`)

`/alignment_status` is published once per scan, so it goes silent exactly when the
LiDAR stops, a callback hangs or the clock is wrong. The localizer therefore also
runs a watchdog on a wall timer of its own (its own callback group, never the state
lock a scan holds) and publishes it as standard `diagnostic_msgs/DiagnosticArray` on
`/diagnostics`, where `diagnostic_aggregator` and `rqt_robot_monitor` read it. Every
second it reports these tasks, named `<node name>: <task>`:

| Task | OK | WARN | ERROR |
| --- | --- | --- | --- |
| `cloud input` | scans arrive | mean stamp latency above `health_max_scan_latency_sec` (or ahead of the clock by as much): `use_sim_time` off with a bag, an unsynchronized sensor clock. Or more than `health_max_missing_scan_ratio` of the scans missing | no scan after `health_cloud_timeout_sec`, or none for that long after some arrived |
| `imu input`, `odom input`, `twist input` | arriving, or `not used` by the configuration; an IMU never received (IMU preintegration is on by default and runs without one) | odom or twist configured but never received | received, then none for `health_imu_timeout_sec` / `health_odom_timeout_sec` |
| `odom tf` (with `use_odom_tf_prediction`) | every scan of the last second had an `odom -> base` TF | some scans had none, or none ever had | the TF existed before and no scan of the last second had it |
| `processing` | | mean scan processing above `scan_period` (scans are dropped) | a scan callback has run longer than `health_processing_stuck_sec` (stuck) |
| `time` | | out-of-order or duplicate scans were dropped (10 s) | the ROS clock or the scan stamps jumped back (10 s): a restarted or looped bag, a rebooted sensor |
| `localization` | tracking | waiting for an initial pose; no accepted scan for `health_localization_warn_sec`; the latest alignment status is WARN, or ERROR for less than `health_alignment_error_sec` in a row | no map; no accepted scan for `health_localization_error_sec` (and, once lost, until scans are accepted again for `health_localization_recover_sec`); alignment statuses ERROR (scan empty or too sparse after filtering, registration failed) in a row for `health_alignment_error_sec` |
| `pose consistency` (opt-in, with `health_pose_consistency_window_sec` > 0) | `off`, or the corrections cancel | the accepted scans' corrections (registered pose minus its seed, map frame) of the last window add up to more than `health_pose_consistency_warn_m` or `health_pose_consistency_warn_yaw_deg`: a slide along a corridor, or a lock onto the wrong place | never: it only reports |

Each task carries its numbers (rates, ages, counts, processing mean/max) as
key/values. The node logs one line per level change of a task
(`health [imu input]: IMU message stopped: none for 1.2 s`, then `recovered`), and the
quickstart status line prints the same for the inputs, odometry TF, processing and
time tasks.

A single failed scan is not a lost localization: one `filtered_scan_empty` among
accepted scans is a WARN (`alignment: filtered_scan_empty`). Alignment statuses that
stay at ERROR for `health_alignment_error_sec` (1 s) make it an ERROR
(`alignment: filtered_scan_empty (every scan for 1.1 s)`), and scans that keep being
rejected reach it through `health_localization_error_sec` too.
`alignment_error_run_sec` gives the length of the current run of ERROR statuses.

The time without an accepted scan counts from the first scan, so a pose set before the
LiDAR starts does not read as lost (`cloud input` reports the missing scans then).
A stream that never arrived is a configuration question (WARN for an odometry input
you turned on, OK for the IMU); one that arrived and stopped is a fault (ERROR).
A pose set while `localization` is ERROR for no accepted scan (an operator's or a
recovery's) does not end the ERROR: it holds, with `reset_while_lost: true`, until
the first accepted scan. Before, each reset restarted the clock, so the task read OK
and WARN for 5 s and the safety gate let commands through while the pose was still
an unconfirmed guess (9.2 s in total after three failed resets on the Istanbul bag,
below). A pose set while tracking restarts the clock as before. The ages use the steady clock, so a
paused `/clock` does not hide a dead sensor.

The report goes out every `health_diagnostics_period_sec`, and also at once when a
task reaches or leaves ERROR in between: the watchdog looks every
`health_error_check_period_sec` (0.1 s) without starting a new rate window. Without
that check a LiDAR stop was reported 1.0-2.0 s after the last scan and a dropout under
about 2 s could fall between two reports. On the synthetic E2E map (not a benchmark),
with 20 Hz scans, the real localizer, and its `/diagnostics` read by a client:

| | 1 s reports only | with the 0.1 s check |
| --- | --- | --- |
| dropouts of 1.1-1.9 s reported | 7 of 20 (none under 1.4 s) | 35 of 35 |
| 3 s stop: ERROR after the last scan | 1.07-1.94 s, mean 1.49 s | 0.95-1.05 s, mean 1.00 s |

`odom tf` judges its whole window and keeps to the period. The first report still
comes one period after activation: before it every task is "waiting", which a
consumer such as the safety gate must not read as healthy.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `health_diagnostics_period_sec` | 1.0 | evaluation and publish period; 0 turns the watchdog off |
| `health_error_check_period_sec` | 0.1 | between two reports, how often to look for an ERROR that appeared or cleared and publish at once; 0 (or not below the period) = only every period |
| `health_diagnostics_topic` | `/diagnostics` | output topic |
| `health_cloud_timeout_sec` | 1.0 | cloud silence that is an ERROR |
| `health_imu_timeout_sec` | 0.5 | IMU silence that is an ERROR |
| `health_odom_timeout_sec` | 1.0 | odom / twist silence that is an ERROR |
| `health_processing_stuck_sec` | 5.0 | a running scan callback this long is stuck; 0 = off |
| `health_localization_warn_sec` | 2.0 | no accepted scan this long is a WARN; 0 = off |
| `health_localization_error_sec` | 5.0 | no accepted scan this long is an ERROR; 0 = off. With external odometry bridging long rejections, raise it |
| `health_localization_recover_sec` | 1.0 | after that ERROR, scans must be accepted this long, without a rejected scan or a gap of 1 s between them, to end it: a few scans can pass at a wrong pose. 0 = the first accepted scan ends it |
| `health_localization_min_inlier_ratio` | 0.0 | an accepted scan whose `inlier_ratio` (share of its points within `inlier_ratio_distance_m` of the map) is below this, or unknown, does not count as localized for the two times above; 0 = every accepted scan counts |
| `health_localization_max_fitness` | 0.0 | an accepted scan whose registration fitness (mean squared distance to the map, m²) is above this, or unknown, does not count as localized either; 0 = off |
| `health_alignment_error_sec` | 1.0 | alignment statuses at ERROR in a row this long are an ERROR, a shorter run a WARN; 0 = every ERROR status at once (the earlier behaviour) |
| `health_max_scan_latency_sec` | 1.0 | mean scan stamp latency that is a WARN; 0 = off |
| `health_max_missing_scan_ratio` | 0.2 | share of the scans missing over the last 10 s that is a WARN; 0 = off. Estimated from the gaps between the header stamps (`missing_scan_ratio` and `scan_period_sec` of `cloud input`); `nan` when the stamps have no fixed period. It cannot see that every second scan is missing without exception |
| `health_pose_consistency_window_sec` | 0.0 | the window the `pose consistency` task sums corrections over; 0 = off |
| `health_pose_consistency_warn_m` | 1.0 | net translation of the corrections in the window that is a WARN; 0 = no translation check |
| `health_pose_consistency_warn_yaw_deg` | 10.0 | net yaw of the corrections in the window that is a WARN; 0 = no yaw check |

The `pose consistency` task (#411) answers a question the other tasks cannot: whether
the pose agrees with the prediction it was seeded from. A healthy localizer makes small
corrections that cancel; a slide along a corridor or a lock onto the wrong place keeps
correcting the same way, while the fitness stays good and `localization` stays OK. It
compares against the seed, so it means something only with a prediction that holds
over the window (odometry, twist or the odometry TF); with the constant-velocity model
alone it reports the model's error. A new `/initialpose` clears the window.

A WARN means the odometry and the map disagree, not that the pose is wrong: when the
localizer absorbs an odometry fault the pose stays right and the task still warns.
It cannot see drift slower than about `warn_m` / `window_sec` (0.1 m/s at 1.0 m and
10 s), and it sees nothing while the seed guards reject the corrections, so a
fault they reject shows up only once scans are accepted again. Measured on Koide with
RKO-LIO odometry and a 10 s window (one run per case):

| case | result |
|---|---|
| healthy `outdoor_hard_02b`, largest net over the whole run | 0.81 m, 10.4 deg |
| 1-2 m odometry steps at 60 s | WARN after 1.5-2.5 s |
| 1-2 m ramps over 10 s | WARN after 8-12 s |
| steps or ramps of 0.5 m or less, 1 m over 30 s | not seen |
| `outdoor_kidnap_b`, 5 wrong-place episodes (26-134 m off) | all 5 within 0-1 s, often before `localization` |

The thresholds are site-specific: take them from a healthy run of your own (the
largest net correction over the whole run, not only its start). Handheld data turns
more than a wheeled robot; the 10 deg default covers it, a robot can use less.
It is not in the safety gate's default `stop_tasks` and never reaches ERROR, so it
stops nothing; added to `stop_tasks`, its WARN slows the robot by `warn_speed_scale`.

The watchdog only reports: it never changes what the localizer accepts.
`check_lidar_localization_bringup.py` and `check_mid360_legged_bringup.py` read it and
fail on an ERROR task (docs/troubleshooting.md, the bringup check), and
`localization_safety_gate.py` stops the robot on it (below). The reinitialization
supervisor holds its queries while `cloud input` or `processing` is ERROR
(docs/global_localization.md, "Holding through an input fault").

### Scan stamp ordering

A scan stamped at or before the last processed scan would move the estimate back in
time. It is dropped (`out-of-order or duplicate`, a throttled log line and the `time`
task) when it is less than `scan_stamp_rewind_reset_sec` (default 1.0 s) older; this
catches two publishers on the cloud topic or a driver that reorders scans. A scan
that far or farther back is a restarted clock (a looped bag, a rebooted sensor): it is
processed as before, so tracking does not stop until the new clock catches up, but it
is logged as an error and held as an ERROR on the `time` task for 10 s, because the
pose may be wrong until it is set again. The stamp of the last initial pose belongs
to the old clock then and no longer drops the scans before it; before this, every
scan after such a restart was dropped as older than the initial pose until the new
clock caught up, and tracking silently stopped. An accepted initial pose restarts the
ordering. `scan_stamp_rewind_reset_sec: 0` turns the check off (and keeps the old
initial-pose behaviour).

## Stopping the robot when localization fails

The watchdog only reports. `localization_safety_gate.py` acts on it: put it between
the velocity source and the base, and it forwards the commands while the localizer is
healthy and sends zero velocity when it is not.

```bash
ros2 launch lidar_localization_ros2 localization_safety_gate.launch.py \
  cmd_vel_in:=/cmd_vel_nav cmd_vel_out:=/cmd_vel
```

To start the localizer and the gate together, use the stack launch. It takes every
argument of `lidar_localization.launch.py` and of the gate launch; with
`auto_reinit:=true` it starts `global_localization_recovery.launch.py` (the
localizer, G2 and the reinitialization supervisor, which needs `occupancy_yaml`)
instead of the plain localizer:

```bash
ros2 launch lidar_localization_ros2 localization_safety_stack.launch.py \
  localization_param_dir:=/path/to/localization.yaml \
  cmd_vel_in:=/cmd_vel_nav cmd_vel_out:=/cmd_vel
# with automatic reinitialization
ros2 launch lidar_localization_ros2 localization_safety_stack.launch.py \
  auto_reinit:=true occupancy_yaml:=/path/to/occupancy.yaml
```

`start_gate:=false` leaves the gate out. On the synthetic E2E map (not a benchmark),
the stack started the localizer and the gate. Commands passed 0.6 s after the first
scans, stopped 1.0 s after the LiDAR did (the 1 s cloud timeout; the watchdog
reports a new ERROR within 0.1 s), and passed again 2.1 s after it came back (2 s of
it the resume hold).

With Nav2, remap the last stage of its velocity chain (the controller, velocity
smoother or collision monitor) to publish on `cmd_vel_in`, and keep the base on
`cmd_vel_out`. Set `stamped:=true` with Nav2's `enable_stamped_cmd_vel`.

It stops the robot:

| when | reason shown |
| --- | --- |
| before the localizer's first watchdog status (the localizer is not up or not active) | `waiting for the localizer's health on /diagnostics` |
| no watchdog status for `health_timeout_sec` (3 s): the localizer died or hangs as a whole, or its watchdog is off | `no localizer health for 3.1 s` |
| until scans matched the map for `health_localization_recover_sec` (1 s) once since the localizer started (`stop_until_localized`, default `true`): before that there is no pose, or only the one that was given | `no scans matched the map since the localizer started (waiting for an initial pose ...)` |
| a task of `stop_tasks` at `stop_level` (ERROR) or worse: `localization` (lost: no accepted scan for 5 s, no map), `cloud input` (LiDAR stopped), `processing` (a stuck scan callback), `time` (clock or stamps jumped back) | `cloud input ERROR: point cloud stopped: none for 1.0 s` |

A single failed scan does not stop it: `localization` reports one empty or sparse
scan as a WARN and turns ERROR only after `health_alignment_error_sec` (1 s) of them
in a row (with `warn_speed_scale` below 1 the commands slow down for that report).

It also holds through a long stretch where scans are rejected, for example off the
map, even while external odometry carries the pose: `localization` is ERROR after
`health_localization_error_sec` (5 s) without an accepted scan and stays ERROR until
scans are accepted again for `health_localization_recover_sec` (1 s) without a rejected one
between them. On Koide outdoor_hard_02b, which leaves the map for about
70 s (181-250 s), the gate held the robot stopped for those ~70 s. That is the
watchdog reporting correctly that localization against the map is degraded. Where
the odometry is trusted to bridge such stretches, either raise
`health_localization_error_sec` on the localizer (it still reports the WARN after
`health_localization_warn_sec`), or leave `localization` out of the gate's tasks and
stop only on input faults, e.g. `stop_tasks:="cloud input, processing, time"`, or
creep on WARN with `warn_speed_scale`. Without `localization` in the tasks the gate does not
wait for the first match either. If the robot has to drive through the gate to get localized at
all, set `stop_until_localized:=false`.

It resumes once every stop task stayed below `stop_level` for `resume_hold_sec` (2 s),
or with `latch:=true` only after `ros2 service call /localization_safety_gate/reset
std_srvs/srv/Trigger` once healthy (refused while still unhealthy). A wait at startup
never latches. `warn_speed_scale` (1.0) scales the commands while a stop task is at
WARN, e.g. 0.3 to creep while the localizer reports no accepted scan for 2 s.

While stopped it publishes zero velocity at `stop_publish_rate_hz` (10 Hz), also with
no input, so a base that keeps its last command stops too. `~/allowed`
(`std_msgs/Bool`, transient local) says whether commands pass, and
`localization_safety_gate: safety gate` on `/diagnostics` gives the state (ERROR while
stopped) and reason. It reads only the statuses of `localizer_name`
(`lidar_localization`, the name the launch files give the localizer; `""` takes any
node's, so another node's `<name>: localization` status would stop the robot too).

With the automatic reinitialization the robot also stays stopped after a reset the
supervisor published until it verified it (`stop_on_unverified_reset`, default `true`;
without a supervisor nothing is waited for). A reset can put the localizer on a pose a few metres off along a road
that it then tracks with good fitness: the watchdog is healthy, and only the
supervisor's cross-check (`confirm_cross_check`, a second G2 query compared with the
tracked pose) tells it apart. The supervisor publishes
`reinitialization_supervisor_node: reset verification` on `/diagnostics` every tick
(`reset_verification_topic`, `""` for none): ERROR from its first reset in an episode
until a check confirms it or an operator sets an `/initialpose`; a request that clears, also
after a give-up, does not end it (with `confirm_cross_check: false` it does). The gate reads only `supervisor_name`'s status.
With `hold_until_reset_verified:=true` (default `false`) it also stops while that status is
missing or older than `health_timeout_sec`. A cross-check that times out or fails without an answer does
not release the hold: it is repeated until G2 answers, so the robot stays stopped if G2 died.
Restart G2, or set the pose by hand.

Checked against the running localizer, a 0.5 m/s command on `cmd_vel_in` at 20 Hz:

| phase | `cmd_vel_out` |
| --- | --- |
| node inactive (3 s) | zero throughout |
| configured and active, tracking | zero until the first watchdog status (1.0 s), then 0.5 |
| LiDAR stopped | 0.5 for 1.0 s (the cloud timeout), then zero |
| LiDAR back | zero for 2.1 s (the 2 s hold; the cleared ERROR is published at once), then 0.5 |
| localizer killed (`kill -9`) | zero after 3.0 s without a status |

The gate is a process of its own: if it dies, nothing reaches the base, so keep the
base's command timeout on. It is not a safety-rated stop.

### LiDAR dropouts on a public dataset

`tools/benchmark/istanbul_dropout_replay.py` replays a window of the public Autoware
Istanbul localization bag (docs/benchmark.md, "Autoware Istanbul") through the localizer and
the gate and drops the scans of chosen stretches between the bag and the localizer;
the twist keeps coming. On window `C_climb_2300` (90 s, 1.6 km at about 18 m/s, preset
`istanbul_gtsam_smoother.yaml`, 10 Hz scans), five dropouts, against the same window
without them, on 2026-12-13:

| dropout | distance driven | `cloud input` ERROR after the last scan | gate zero | gate passes after the first scan back | 3D error, 10 s after (RMSE / max) | without the dropout |
| --- | --- | --- | --- | --- | --- | --- |
| 3.0 s | 52 m | 1.07 s | 1.12 s | 2.12 s | 0.58 / 1.16 m | 0.56 / 1.12 m |
| 1.2 s | 26 m | 1.08 s | 1.12 s | 2.02 s | 0.45 / 1.02 m | 0.45 / 0.83 m |
| 1.5 s | 32 m | 1.07 s | 1.11 s | 2.11 s | 0.40 / 0.74 m | 0.40 / 0.67 m |
| 1.9 s | 31 m | 1.07 s | 1.11 s | 2.11 s | 0.33 / 0.63 m | 0.34 / 0.86 m |
| 5.0 s | 73 m | 1.07 s | 1.12 s | 2.32 s | 0.46 / 0.76 m | 0.46 / 0.79 m |

Every dropout was reported and stopped the commands (the 1 s cloud timeout plus one
scan period, as the bag's scans are 10 Hz), and the 5 s one also raised `localization`
ERROR. The localizer published no pose during a dropout and took the first scan back
on the twist prediction: the error after it is the error without the dropout, and the
whole window scored 0.52 m 3D RMSE against 0.50 m. The reinitialization supervisor was
not part of this run (it needs G2 and an occupancy grid of the Istanbul map). The
errors are against the bag's GNSS pose, which is not survey-grade ground truth.

```bash
python3 tools/benchmark/istanbul_dropout_replay.py --ws WS --fixture FIXTURE \
  --bag BAG --map pointcloud_map.pcd --start 2300 --duration 90 --out /tmp/drop \
  --dropout 20:3 --dropout 38:1.2 --dropout 50:1.5 --dropout 62:1.9 --dropout 75:5
```

### A kidnap on a public dataset

`istanbul_dropout_replay.py --kidnap AT:DX:DY:DYAW --recovery GRID_YAML` publishes a
wrong `/initialpose` during the window and runs G2 and the reinitialization
supervisor (with the launch defaults) next to the localizer and the gate. On window
`C_climb_2300` (about 18 m/s), a pose 29.7 m and 20 deg off at 30 s, a G2 grid of the
1.2 x 2 km around the window (`generate_occupancy_map_from_pcd --x-min 68700 --x-max
69850 --y-min 49150 --y-max 51100`), 4 vCPUs, on 2026-12-13:

| | `istanbul_gtsam_smoother.yaml` | the same, with `use_gtsam_smoother: false`, `use_twist_prediction: true`, `reject_above_score_threshold: true` |
| --- | --- | --- |
| `localization` after the kidnap | WARN (`gtsam_update_rejected`) for 80 s, then ERROR off the local map | ERROR after 5.1 s |
| gate | **passed full speed for 80 s** while the pose drifted up to 365 m off | stopped after 5.1 s, and stayed stopped (it passed 9.2 s after the resets before the fix above) |
| reinitialization requested | never | after 20.1 s (201 rejected scans) |
| G2 answer | | after 19.6 s; the best candidate 0.36 m and 4.9 deg from GNSS **at its scan** |
| reset | | stamped at that scan, published 42 s after the kidnap, when the car was 338 m further on: no scan matched it, nor the next two candidates, and the window ended unrecovered |

Two limits showed here. The experimental GTSAM smoother backend took every alignment
into the smoother whatever its score, and reported one the smoother refused as an
accepted scan with a warning, so neither the score gate, the watchdog nor the
recovery saw the kidnap. Now an alignment the measurement gate rejects never reaches
the smoother, and one the smoother refuses is a rejected scan (not published, the
prediction advances, `gtsam_update_rejected` counts toward the reinitialization
request). Normal tracking does not change: the smoother refused none of the 899
scans of the window without a kidnap (0.368 m horizontal RMSE against 0.366 m
before). With the same kidnap:

| `istanbul_gtsam_smoother.yaml` | before | now | now, with `reject_above_score_threshold: true` |
| --- | --- | --- | --- |
| gate stopped | after 81 s | after 5.2 s | after 5.1 s |
| reinitialization requested | after 80 s (off the local map) | after 20.1 s | after 20.1 s |
| gate passed after stopping, pose wrong | | **41 s**: after the stale resets the preset accepted 253 scans over `score_threshold` | 0 s |

The preset turns `reject_above_score_threshold` off, so a scan over `score_threshold`
is accepted with a warning and counts as localized: after a wrong reset the gate
lets commands through. Set it to `true` with the safety gate; on this window it
changed nothing without a kidnap (900 of 900 scans accepted, 0.368 m RMSE). And a reset is stamped at
the scan G2 located; the localizer carries it to the present only with an odometry
TF (`use_odom_tf_prediction`). With the twist alone, on a vehicle that moves while G2
searches (19.6 s here), the reset is stale. The supervisor did not recover this
kidnap; the gate kept the vehicle stopped throughout.

The stale-reset replay (`enable_stale_reset_replay`, docs/global_localization.md)
tracks such a reset through the kept scans up to the present. It now seeds each
step with the twist of its scan when `use_twist_prediction` is on; before, it seeded
from the motion tracked since the reset, zero at first, 1.8 m per scan behind at
18 m/s. The same kidnap, with the production-like settings above plus the replay:

| | replay (seeded by motion tracked so far) | replay seeded by twist | and `twist_prediction_use_angular_velocity: true` |
| --- | --- | --- | --- |
| replay of the 0.36 m reset | lost track (2 of 6 scans) | 118 of 118 scans, 398 m in 4.7 s | 124 of 124 scans, 414 m in 5.3 s |
| after it | no match | tracked at 0.2-1.3 m, but heading drifted 6-24 deg off in 3 s on a curve, and lost | **tracked to the end of the window: 0.61 m horizontal RMSE (p95 0.97 m), 2.1 deg yaw RMSE (the GNSS heading is about 2 deg off), 10 poses/s** |
| resets published | 3 | 3 | 1 |
| within 2 m for 10 s | never | never | 48.7 s after the kidnap |
| gate passed while the pose was wrong | 0 s | 5.5 s (the scans it accepted at fitness under 6 while the heading drifted) | 0 s |

`stale_reset_replay_max_age_sec` was 30 s (default 20 s): the reset was 25-27 s
older than the scan it was applied to, the G2 search plus the settling of the
supervisor. A second kidnap, 49.5 m and -30 deg off at 15 s, was not recovered: G2
answered twice (15 and 39 s) with no distinct candidate (registration fitness 8.7
against 8.8 elsewhere), the supervisor withheld both as aliased, and no reset was
published; the gate stayed stopped. These are two runs of one window, not a
recovery rate.

Eighteen kidnaps of the same window (at 25, 45 and 65 s; 10 m and 0 or 30 deg, 30 m and
20 or -60 deg, 50 m and -30 deg, 100 m and 90 deg off, in varying directions), one run
each, main and the changed version alternating on the same 4 vCPUs, both with the
settings above and G2 on 4 threads. The changed version keeps the scans the crop
failure guard refuses and sets `max_walk_answer_age_sec: 25.0` and
`hold_until_reset_verified:=true`:

| | main | changed |
| --- | --- | --- |
| gate stopped | 18 of 18, median 5.1 s, at most 13.2 s | the same |
| within 2 m for 10 s before the window ended | 14 of 18 | **18 of 18** |
| the four cases whose crop failure guard was active on main | 0 of 4 | 4 of 4 |
| time to that, over the 14 cases both recovered | median 41.5 s | median 42.1 s |
| gate passed after stopping, pose more than 2 m off | 0 s | 0 s |
| gate resumed after tracking was back | median 2.1 s (13 cases) | median 18.1 s, at most 63.9 s (14 cases; the window ended first in 4) |

So keeping the scans is what recovers more, and the hold is a price paid for a case these
runs did not contain: in an earlier sweep one reset tracked 6-10 m off along the road
with good fitness, and the gate without the hold passed commands for 31.4 s. The robot
still drives on a wrong pose until the first stop. One window of one drive, one run per
case: not a general recovery rate.

### Stopping sooner

With the defaults the robot drives about 5 s on a wrong pose. A shorter
`health_localization_error_sec` alone does not fix every case: a wrong pose near the
right one can keep passing `score_threshold`, and each accepted scan restarts the clock.
`health_localization_min_inlier_ratio` keeps such scans from counting. On this map,
2.5 % of the accepted scans within 2 m of the GNSS had a ratio below 0.4 and 4.2 % one
below 0.5, against 70 % and 80 % of those more than 2 m off.

The same 18 kidnaps, one run each, with these settings:

```yaml
health_localization_warn_sec: 0.75
health_localization_error_sec: 1.5
health_localization_min_inlier_ratio: 0.5
```

| | defaults | these settings |
| --- | --- | --- |
| kidnap to gate stop | median 5.1 s, at most 13.2 s | **median 1.6 s, at most 1.7 s** |

The price is more stops. Computed from the recorded scans of 12 stretches of the same
drive without a kidnap (29,080 scans, about 48 min; some overlap, and six more were left
out because the GNSS pose they started from was wrong or no pose was tracked), with
commands passing again 2 s after a scan counts:

| `error_sec` / `min_inlier_ratio` | stops | of them, never more than 2 m off | stopped while within 2 m (of 2199 s) | driving while more than 2 m off (of 153 s) |
| --- | --- | --- | --- | --- |
| 5 / 0 (defaults) | 6 | 0 | 0 s | 152 s |
| 1.5 / 0 | 9 | 0 | 0 s | 147 s |
| 1 / 0.4 | 33 | 2 | 52 s | 57 s |
| 2 / 0.5 | 22 | 1 | 42 s | 60 s |
| **1.5 / 0.5** | 31 | 2 | 54 s | 46 s |
| 1 / 0.5 | 39 | 5 | 72 s | 39 s |

Run for real with the gate, three of the stretches (286 s each) stopped 7, 4 and 0 times
before the bag ended. The settings change when the robot stops, not how it recovers: three
of the kidnaps run with G2, defaults and these settings alternating, were back within 2 m
after 46 and 50 s, 66 and 64 s, and in neither run of the third before the window ended.

On a dense map a wrong pose can pass the ratio as well: in a street, 10 m farther on, up to
0.78 of the points still lie near the map. `health_localization_max_fitness` also stops
counting accepted scans whose fitness is too high; the ratio counts how many points fit, the
fitness how far off the others are. [`param/vehicle_edge.yaml`](../param/vehicle_edge.yaml)
sets it to 0.5, with [replays on two maps](edge_vehicle.md#measured).

The defaults stay as they are, because both depend on the map and the sensor. Record
`/alignment_status` on a drive that tracks well and choose a value below nearly all of its
`inlier_ratio`; a map that lacks much of what the sensor sees needs a lower one. The
settings were chosen on the drive they were measured on.

### Recovering sooner

With the defaults the localizer asks for a new pose after 30 s without an accepted scan
and 200 rejected ones in a row, or after 20 s when the registration fitness has exploded.
That wait is most of a recovery's time, and a vehicle that moves meanwhile also leaves
the replay of the reset more scans to catch up. Two existing parameters shorten it (for a
10 Hz sensor):

```yaml
reinitialization_trigger_gap_scale_sec: 5.0        # default 30
reinitialization_trigger_reject_streak_scale: 30.0 # default 200
```

The same 18 kidnaps with the settings of "Stopping sooner", one run each, defaults and
these settings alternating on 4 vCPUs:

| | defaults | these settings |
| --- | --- | --- |
| request after the kidnap | median 20.1 s, at most 38.1 s (17 cases; never in one) | **median 5.1 s, at most 13.1 s** |
| within 2 m for 10 s | 17 of 18, median 42.0 s (26.0-52.2 s) | **18 of 18, median 20.2 s (13.4-31.8 s)** |
| the same, kidnapped at 25 s / 45 s / 65 s (medians) | 27.8 / 49.5 / 45.0 s | 28.4 / 14.5 / 20.3 s |
| gate resumed before the window ended | 13 of 18 | 18 of 18 |
| time to that, over the 13 cases both resumed | median 69.0 s | median 66.0 s |
| gate passed after stopping, pose more than 2 m off | 0 s | 0 s |
| G2 searches answered, 18 runs | 38 | 56 |

- At 25 s nothing was gained: G2's first answers there were withheld as aliased, and the
  search that found the place started at about the same time in both.
- The pose is back sooner, but with `hold_until_reset_verified` the robot does not always
  move sooner: at 45 s the cross-check after the reset did not confirm it (its answer was
  withheld as aliased), which costs another search, reset and check. Repeating only
  the check is cheaper, see below.
- The case without a request met a defect, fixed since: the lost pose left the map, and
  after 100 failed crops (10 s) the crop failure guard dropped every scan until a new
  initial pose, before the request was due. The guard now raises the request itself:
  the same case, with the defaults, asked after 19.1 s and was back after 30.8 s.
- Computed from the recorded scans of the 12 stretches above without a kidnap (48 min), the
  requests rise from 5 to 6, all with the pose more than 2 m off. A vehicle that loses the
  map for a few seconds and finds it again on its own would search more often.

`supervisor_cross_check_ambiguous_retries:=3` (default 0, `global_localization_recovery.launch.py`)
keeps the reset when the cross-check's answer names no place, and repeats only the check.
The 18 kidnaps with the settings above, with and without it alternating (three of the runs
with it were made just before):

| | without | with 3 repeats |
| --- | --- | --- |
| gate resumed | 18 of 18, median 42.5 s, at most 71.4 s | 18 of 18, median 42.6 s, **at most 52.9 s** |
| first check ambiguous | 1 of 18, resumed after 71.4 s | 3 of 18, resumed after 49.9-52.9 s |
| gate passed after stopping, pose more than 2 m off | 0 s | 0 s |

- It shortens the bad case, not the usual one. How often the first check is ambiguous varies
  from run to run: in the 18 runs of the first table it was 7, resumed after 66.0-74.8 s.
- In all three cases one repeat confirmed the pose. No reset here was wrong while its
  checks were ambiguous; such a reset is dropped later than without the repeats.
- Use it with `hold_until_reset_verified`: without that the robot drives while the checks
  repeat.

Since then the map search itself is faster, with the same answers
([`bbs_num_threads`](global_localization.md#g2-on-demand-relocalization-service)). The 18 kidnaps with the settings and
the 3 repeats above, G2 on 4 threads, one run each:

| | before | faster search |
| --- | --- | --- |
| gate resumed | 18 of 18, median 44.6 s (32.4-54.4 s) | 18 of 18, **median 19.7 s (14.9-30.0 s)** |
| within 2 m for 10 s | 18 of 18, median 18.1 s | 18 of 18, median 10.9 s |
| one search for the pose / for the check (medians) | 7.4 / 13.5 s | 1.7 / 2.7 s |
| gate passed after stopping, pose more than 2 m off | 0 s | 0 s |

- Every case resumed sooner, by 14.6-32.1 s. Besides the shorter searches, no check had to be
  repeated with the faster search; before, 8 of the 18 needed one repeat.
- The two sides ran one after the other, not alternating. Six cases repeated with the faster
  search among the runs of the old one resumed within 3.5 s of its first runs.
- Of the 19.7 s, about 5 s are the wait for the request. The cases at 25 s take longest
  (28.5-30.0 s): their first answers are withheld as aliased, and each costs a 5 s cooldown.

The supervisor's `min_seconds_between_attempts` (default 5) is that cooldown. Shorter ones gain
little and spend the attempts. The six cases at 25 s, one run each, order rotating:

| | 5 s | 2 s | 1 s |
| --- | --- | --- | --- |
| gate resumed | median 29.1 s (28.3-30.0 s) | median 26.2 s (24.5-28.4 s) | median 26.4 s (24.3-28.5 s) |
| searches until one was accepted | 3 | 3-4 | 4-5 |

- Answers before 18.4 s were all withheld, whatever the cooldown: the vehicle had not yet
  reached a place that G2 can tell apart. The other 12 kidnaps do not wait for the
  cooldown, and with 1 s they resumed as before (medians 14.9 s at 45 s, 18.9 s at 65 s).
- These replays allow 5 attempts, the default of `global_localization_recovery.launch.py`:
  with 1 s one case used them all. With 3, the supervisor node's own default, every one of
  the six would have given up before the search that found the place, with 2 s three.
- So 5 s stays the default. A replayed vehicle drives on while the gate is shut; a real one
  stands still, see below.

It is one window of one drive again. The defaults stay as they are: on a slow robot that
passes a feature-poor stretch, waiting may be better than searching.

#### When the robot really stops

In all the replays above the recorded vehicle drives on while the gate holds the commands,
and shows G2 new places. `istanbul_dropout_replay.py --obey-gate` replays a vehicle that
does as the gate says: it brakes at 3 m/s2, stands (6.7-8.8 s after the kidnap), and drives
again when the gate opens. A standing robot asks G2 about the same place every time and gets
the same answer. Three opt-in settings help it:

```yaml
reinitialization_trigger_min_inlier_ratio: 0.5     # localizer, default 0 (off)
```

```bash
ros2 launch lidar_localization_ros2 global_localization_recovery.launch.py ... \
    g2_near_search_radius_m:=150.0 \
    supervisor_seed_refined_pose:=true
# defaults: 0 (off) and false
```

- `reinitialization_trigger_min_inlier_ratio`: a standing robot can hold a wrong pose that
  still registers under `score_threshold`; every scan is accepted, so nothing asks for a
  search, while `health_localization_min_inlier_ratio` keeps the gate shut. With this,
  accepted scans with a smaller share of their points on the map, and the rejected ones
  between them, ask for one after `reinitialization_trigger_gap_scale_sec` and
  `reinitialization_trigger_reject_streak_scale` scans (reason
  `low_inlier_ratio_reinit_requested`). Use the same value as for the watchdog.
  `reinitialization_trigger_max_fitness` (default 0, off) does the same for accepted scans
  with a higher fitness (reason `high_fitness_reinit_requested`); set it whenever
  `health_localization_max_fitness` is set, or the robot stops and nothing asks for a search.
- `g2_near_search_radius_m`: G2 also searches around the last trusted pose when the map-wide
  answer names no place or a place outside that area, and finer around a map-wide answer that
  registers poorly
  ([details](global_localization.md#g2-on-demand-relocalization-service)).
  `g2_near_search_retry_radius_m` (default 0, off) searches once more, closer to that pose, when
  the near answer names no place either
  ([measured](edge_vehicle.md#a-search-that-finds-more-places)).
- `supervisor_seed_refined_pose`: a reset starts where G2's registration converged, with its
  roll and pitch, instead of level at the search cell.

The 18 kidnaps with the settings of "Recovering sooner", the faster search and the 3 repeats,
one run each, 75 s after the kidnap. "Two settings" is the ratio and the near search as they
were before the finer search around a poor map-wide answer:

| kidnapped at | without | two settings, no finer search | all three |
| --- | --- | --- | --- |
| 25 s | 0 of 6 resumed | 6 of 6, after 14.9-19.0 s | 6 of 6, after 15.9-21.0 s |
| 45 s | 6 of 6, after 13.5-15.0 s | 6 of 6, after 13.4-15.0 s | 6 of 6, after 13.8-15.5 s |
| 65 s | 1 of 6, after 16.3 s | 4 of 6, after 15.3-24.5 s | **6 of 6**, after 17.9-21.5 s |
| all | **7 of 18** | **16 of 18** | **18 of 18** |

- In none of these runs did the robot move while its pose was more than 2 m off. After
  resuming the pose was at most 1.5 m off, 0.4 m on average.
- At 25 s the true place is not among the map-wide candidates; the near search finds it.
- At 65 s G2's place was right, but its coarse search left the registration a metre and some
  degrees off, and the reset was level on a road banked by about 3 deg. Two of six settled
  there with 27-32% of the points on the map, were not confirmed and stayed.
- **The finer search did most of this**: with it but without `supervisor_seed_refined_pose`,
  6 of 6 resumed at 65 s too, after 19.0-21.8 s, from resets 2.1-2.3 m off instead of
  0.1-0.5 m. A second run of the six with all three settings gave 6 of 6 after 16.3-22.3 s.
  `supervisor_seed_refined_pose` alone, without the finer search, gave 4 of 6.
- The cases were found and the fix was tuned on these same 18 kidnaps. See below for places
  it was not tuned on.
- When the vehicle drives on instead, the settings do no harm: 18 of 18 resumed, median
  18.3 s, at most 32.5 s (19.7 and 30.0 s in earlier runs without them), none with the pose
  more than 2 m off.
- Computed from the recorded scans of the 12 stretches without a kidnap (48 min), a ratio of
  0.5 raises the requests from 6 to 12, all with the pose more than 2 m off.
- The six kidnaps at one time stop at about one place, so these are three places, not
  eighteen, on one drive. The clouds of a standing vehicle have no new noise and no passing
  traffic. The vehicle was not carried away: only its pose was changed, and the search
  near the last trusted pose relies on that. A robot really carried off is left to the
  map-wide search (see the 63 scans in the G2 section).

**At 18 places not used for tuning**, spread over the whole drive by a rule fixed before the
runs (over 5 m/s, no GNSS outage, 150 m or more from each other and from the stretch above,
one of the six offset sizes each in a random direction, a G2 grid of the same 1.15 x 1.95 km
around each), one run each on 2026-12-24, the result was weaker:

| | without | all three |
| --- | --- | --- |
| moved again | 9 of 18, median 16.5 s | **16 of 18**, median 17.7 s, at most 26.4 s |
| and still moving 71-74 s after the kidnap | 8 of 18 | **13 of 18** |

- The first reset of 15 of the 16 was 0.1-1.1 m from the reference. The other was 4.8 m to
  the side, at a place where the reference itself is in doubt: the scan fits the map (mostly
  60-90% of its points) while the offset shrinks smoothly to nothing in 35 s of driving.
- Two never moved. At one, the near search found the place (1.1 m off) but its registration
  fitness of 3.35 is above `near_answer_max_fitness` (3.0), three runs of three;
  [two settings](#a-better-registration-in-g2) solve that. At the
  other, no answer was near the place; there tracking had already been lost without a kidnap.
- Three moved and then stopped for good, two after about 4 s and one after 40 s. The same
  recorded stretches without a kidnap show tracking that is weak (two) or lost (one) as well.
- **Recovering is not the end of the risk.** Not counting the place with the doubtful
  reference, the gate was open for 0.3-7.2 s with the pose more than 2 m off (at most 10 m) at
  5 of the other 15, 10 s or more after the first reset (without the settings: 0.2-2.4 s at 3 of 9).
  At three of the five the replay without a kidnap is as far off at the same place, and at a
  fourth it is off by less. At the fifth it is not (0.9 m at most), while three runs of three after a
  recovery were more than 2 m off there, for 0.3-3.4 s. The cause is the tracking, not the
  recovery: see [Keeping the pose after a recovery](#keeping-the-pose-after-a-recovery).
- One drive and one vehicle still, and one run per place.

##### Keeping the pose after a recovery

In these replays each scan was seeded with the last NDT pose moved on by the twist
(`use_twist_prediction`). NDT jumps 0.4-1.3 m along the road from scan to scan where the scene
says little about it, the jumps add up, and the pose is metres off while each scan still
registers. The twist smoother averages them out, with other weights than its defaults:

```yaml
use_gtsam_smoother: true
gtsam_odom_sigma_x: 0.01          # default 0.05
gtsam_ndt_sigma_x: 0.5            # default 0.1
gtsam_ndt_sigma_y: 0.3            # default 0.1
gtsam_fitness_nominal: 0.2        # default 1.0
gtsam_initial_sigma_xy: 1.0       # default 0 (off): a reset is not exact
gtsam_initial_sigma_yaw: 0.1      # default 0 (off)
gtsam_z_gain: 0.4                 # default 1 (NDT as it is)
gtsam_roll_pitch_gain: 0.4        # default 1
```

```bash
supervisor_standdown_rearm_sec:=5.0   # default 0 (off), global_localization_recovery.launch.py
```

The weights were tuned on six stretches, five of them among the 18 places above. 100 s from
each of the 18 places **without a kidnap**, one run each:

| | without the smoother | smoother |
| --- | --- | --- |
| more than 2 m off, 13 places not used for tuning | 36.6 s | **11.3 s**, 11.0 of them at the place with the doubtful reference |
| no pose, the same 13 | 175.7 s | **9.6 s** |
| horizontal RMSE, median of the 13 | 0.52 m | **0.33 m** |
| more than 2 m off / no pose, all 18 | 107.4 / 189.5 s | 11.3 / 10.7 s |

With the smoother's default weights the 13 were more than 2 m off for 103.9 s.

**With the kidnaps and all three settings** above, one run each:

| | without the smoother | smoother and `standdown_rearm_sec` |
| --- | --- | --- |
| moved again | 16 of 18, median 17.7 s, at most 26.4 s | 16 of 18, median 19.8 s, at most 35.5 s |
| and still moving at the end | 13 | **15** |
| of these, at the 13 places not used for tuning | 11 moved, 10 still moving | 11 moved, 11 still moving |
| gate open, pose more than 2 m off (without the place with the doubtful reference) | 17.7 s at 5 places | **0 s** |

- With the same settings the 18 kidnaps of the tuned stretch above all moved again, after
  19.9 s (median, at most 37.5 s), none with the pose more than 2 m off.
- `supervisor_standdown_rearm_sec` ends a deadlock that is older than the smoother. A request
  raised again while the check of a reset runs was taken for the old one: the supervisor waited
  for it to clear, the vehicle for the gate. Two of the three vehicles above that moved and
  stopped for good without the smoother were stuck there. One of the 18 with it needed the new
  search and moved after 35.5 s.
- The result varies from run to run. In the 18 runs before the last change to the smoother 15
  moved again, and one drove 11 s with the pose 2.5 m off: a reset 2.7 m off, held by the same
  scan seen 60 times at a standstill. Scans of a standing vehicle count as one now. No later
  run had so bad a reset, so only a unit test shows that this works. In one of four runs at
  that place all five answers were withheld as aliased and the supervisor gave up; the
  vehicle stayed where it was.
- `/localization` and the gate judge NDT's fitness and inlier ratio, not how far the smoothed
  pose is from NDT's.
- The smoother takes about 2.5 ms per scan with its 50 pose window (release build).
- `param/istanbul_gtsam_smoother.yaml` keeps its weights. These were tried on this one drive,
  with a twist from the vehicle; one from wheels that slip needs a larger `gtsam_odom_sigma_x`.

##### A better registration in G2

The place whose near answer had a fitness of 3.35 is on a road of about 7 deg. G2 registered
every candidate from a level pose and stopped short of the slope. Two settings, for a G2 that
gets no levelled scan and for `supervisor_seed_refined_pose`
([details](global_localization.md#g2-on-demand-relocalization-service)):

```bash
g2_registration_seed_slope:=true     # default false: also start at the slope of the map
g2_registration_restarts:=true       # default false: refine the best answer from 27 starts
```

The same kidnaps with all the settings of the two sections above, one run each:

| | without the two | with the two |
| --- | --- | --- |
| 18 places over the drive: moved again | 16 of 18, median 19.8 s, at most 35.5 s | **17 of 18**, median 22.4 s, at most 31.0 s |
| and still moving at the end | 15 | **17** |
| 18 kidnaps of the tuned stretch: moved again | 18 of 18, median 19.9 s, at most 37.5 s | 18 of 18, median 23.2 s, at most 27.3 s |
| gate open, pose more than 2 m off (without the place with the doubtful reference) | 0 s | 0 s |
| time of a G2 query, median (18 places / tuned stretch) | 4.5 / 4.0 s | 6.2 / 5.6 s |

- The place on the slope moved again in three runs of three, after 24.8-25.9 s, and in none of
  the runs without the settings. The one left has no answer near it.
- **It costs about 3 s** until the vehicle moves (medians), more than the searches it saves.
- They were developed on some of these places. Starting from the slope only, instead of from
  both, gave 15 of 18: one place registered into a poorer optimum and one was withheld as
  aliased.
- A search in the wrong place is still refused, with less to spare: 108 scans over the drive,
  105 of them also searched for more than 400 m away, gave no usable answer there with or
  without the slope, but the best fitness there was 3.65 instead of 4.36; the limit is 3.0. The
  restarts do not change the fitness an answer is judged by.

An earlier version of the section above said 6 of 18 without the settings, and that no robot moved
with a wrong pose. Both came from a replay that repeated a recorded cloud until the vehicle
reached the next one, so the scene of a crawling vehicle jumped by up to 2 m. In 1 of those
18 the gate was open for 2.0 s with the pose more than 2 m off, and in 3 of 16 later ones for
4-10 s; the first was overlooked. The clouds are now moved by the way between, and it no
longer happens.

For what to do when it stops the robot, fault by fault, see the
[field operations runbook](field_operations.md).


`/path` keeps the latest 2000 poses. `path_max_poses: 0` keeps the whole history
(memory and publish cost grow with runtime); negative values fall back to 2000.
Diagnostics report `path_max_poses` and `path_pose_count`.

## Lifecycle startup

The standalone, Nav2 localization and MID-360 launch files activate the localizer
through the `GetState`/`ChangeState` services, without relying on transition events.
The helper exits once the node is active and does not watch or restart it afterward.
A callback failure, an unexpected state, or a 60 s wall-clock deadline is reported as
an error with a nonzero exit. A node that is already active is left as is.

To use the helper directly:

```bash
ros2 run lidar_localization_ros2 start_lifecycle_node.py <node_name> --timeout <seconds>
```

`<node_name>` may be relative to the helper's ROS namespace.

While the node is inactive (configured, or deactivated by a lifecycle manager such as
Nav2's `PAUSE`), it ignores scans and `/initialpose` and broadcasts no TF: the pose
timer and the subscriptions keep running but return at once. Activating it again picks
up where it left off with the last accepted pose.
