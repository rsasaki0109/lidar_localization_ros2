# Quickstart and Automatic Initialization

`quickstart.py` is the user-facing entry point for first bringup. It generates a normal
package parameter file and launches the existing localizer; the localization algorithm
and topic/frame contracts are unchanged.

## Start

With a known pose, pass it explicitly:

```bash
ros2 run lidar_localization_ros2 quickstart.py \
  --profile standalone \
  --map /absolute/path/to/map.pcd \
  --initial-pose X Y Z QX QY QZ QW
```

Without a known pose, quickstart searches the whole map. It generates the 2D occupancy
grid that the G2 BBS_2D engine needs from the point cloud map (points from 0.4 m to
2.0 m above the ground are obstacles, so ceilings and tree canopy are not). Where that leaves
more than 80 % of the seen cells occupied, as among trees and bushes, any scan matches
anywhere; if points from 2 m to 5 m leave fewer, the search looks in a grid of those as well
(`<name>_high.yaml` beside the first) and registration ranks the places of both. It is cached
under `~/.cache/lidar_localization_ros2/occupancy/` by map contents:

```bash
ros2 run lidar_localization_ros2 quickstart.py \
  --profile mid360 \
  --map /absolute/path/to/map.pcd
```

Pass `--occupancy-map /absolute/path/to/map.yaml` to use your own grid, or
`--no-auto-occupancy-map` to start from RViz instead.

Replays of a recorded mapping run (route-crop needs the run's timestamps; see below):

```bash
ros2 run lidar_localization_ros2 quickstart.py \
  --profile mid360 \
  --map /absolute/path/to/map.pcd \
  --reference-csv /absolute/path/to/mapping_run/reference.csv
```

Route-crop picks reference poses by the scan's timestamp, so it only re-localizes
within the recorded session (replays and benchmarks of the mapping run). A live robot
on a later day is outside that time span: route-crop then reports
`scan is ... s outside the reference trajectory`. Supply `--occupancy-map` as well and
G2 uses route-crop inside the session and map-wide BBS outside it.

For a full repeat-route workflow (mapping CSV → one-command bringup → status checks),
see [site_setup.md](site_setup.md).

`quickstart.py --help` lists the options a bringup needs; `--help-all` adds the global
search and recovery tuning options, which keep their defaults unless replay evidence
says otherwise. Use `--dry-run` to generate the configuration and inspect both the launch
and bringup check commands without starting ROS nodes. A five-second topic/TF check runs after
launch by default; disable it with `--no-bringup-check`. Use `--no-rviz` on a headless
robot.

ROS time follows `/clock` when quickstart sees one, as during `ros2 bag play --clock`
or in a simulator, and the wall clock otherwise; the choice is printed as
`clock=sim` or `clock=wall`. Start the bag before quickstart, or pass `--use-sim-time`
(`--no-use-sim-time` forces the wall clock).

When exactly one live `sensor_msgs/msg/PointCloud2` or `sensor_msgs/msg/Imu` topic is
visible, quickstart selects it. If several exist and the profile default is not among
them, it keeps that default and lists the candidates with the option to select one:

```text
Input hint:    Several PointCloud2 topics found: /front/points, /rear/points; keeping /velodyne_points. Select one with --cloud-topic TOPIC.
```

Restart with, for example, `--cloud-topic /front/points`. When no input is detected,
the hint asks you to start the sensor driver or bag; IMU input is optional when IMU
integration is disabled. Explicit topic options take precedence over discovery.
If a selected topic is missing or advertises a different message type, discovery
prints `ros2 topic info -v TOPIC` and any available inputs of the required type.
It keeps your selection so a driver started later can still provide it.
With `--no-discover-topics`, these live-graph hints are skipped.
If the generated configuration cannot be written, quickstart reports the path and
asks for a writable `--output PATH`, then exits with status 2.
An invalid map path exits before discovery and configuration writing; pass the
actual `.pcd` or `.ply` file, rather than its containing directory.

The LiDAR frame is the `frame_id` of one received cloud (the profile default
when none arrives). quickstart publishes an identity `base -> LiDAR` TF only when the two
frames differ and nothing in TF links them yet, since a second publisher of a TF the
robot already provides makes it flip. Every choice can be overridden with
`--lidar-frame`, `--imu-frame`, `--base-frame`, `--odom-frame`, `--global-frame`, and
`--[no-]publish-lidar-tf`.

Quickstart prints a `TF hint:` when it will publish an identity `base -> LiDAR`
transform. This is appropriate only when those frames coincide physically; otherwise
provide the calibrated transform through the robot's TF setup and pass
`--no-publish-lidar-tf`. The hint includes a `ros2 run tf2_ros tf2_echo BASE LIDAR`
command to inspect the connection. Discovery also warns when TF is missing with
automatic publication disabled, or when `--publish-lidar-tf` would duplicate an
observed connection. A connection may include intermediate frames. These hints
do not change your settings, and missing-link detection is skipped when discovery
is disabled.

### Other LiDAR drivers

For Ouster, Hesai or another driver publishing `sensor_msgs/msg/PointCloud2` with
numeric `x`, `y`, `z` fields, select its actual topic directly. A relay node is not
needed just to rename the topic:

```bash
ros2 run lidar_localization_ros2 quickstart.py \
  --map /absolute/path/to/map.pcd --cloud-topic /ouster/points
```

For Hesai, replace `/ouster/points` with the driver's PointCloud2 topic. Use the
cloud's `header.frame_id` as the LiDAR frame and provide the measured transform
between that frame and the robot base. Use `--no-publish-lidar-tf` when the robot
supplies that transform; an identity transform is not a substitute for calibration.
When that cloud has per-point times and TF links the IMU to the base, quickstart turns
each point back by the gyro's rotation during the sweep and prints `deskew=gyro`;
otherwise `deskew=off (reason)`. `--[no-]gyro-deskew` decides it by hand, for example to
turn it off for a cloud that is already deskewed but still has its point times; see
[IMU and deskew](imu_estimation.md). This configuration guidance is not a claim
that every sensor model has been validated.

If the robot already runs odometry that publishes `odom -> base_frame` (a LIO front end
such as RKO-LIO, or wheel or leg odometry), quickstart sees that TF and turns on odometry
prediction (`--odom-tf-prediction`); the choice is printed as `odometry=odom->...`.
With it, three startup settings default differently
([defaults with odometry prediction](#defaults-with-odometry-prediction)).
Without `--base-frame`, a single child of `odom` (RKO-LIO's `livox_frame`, for example)
becomes the base frame, and `base_link` is kept otherwise. Start odometry before
quickstart, or pass `--odom-tf-prediction` (`--no-odom-tf-prediction` turns it off).
A LIO front end advertises its `nav_msgs/Odometry` topic at startup but publishes the
TF only after its first scans (RKO-LIO on a cold Koide replay: 7 s after the bag
started), so while an Odometry topic is published without that TF, quickstart waits up
to 10 s more for it. If it still does not arrive, an `Input hint:` names the topic and
quickstart starts without odometry prediction. DDS reports each running process to
quickstart separately, so after the cloud and IMU appear it keeps looking up to 3 s for
an odometry node (an Odometry topic or the odom TF) before deciding there is none; a
robot without odometry starts up to 3 s later. Passing `--base-frame` together with
`--odom-tf-prediction` or `--no-odom-tf-prediction` skips that wait.
Scan matching is then seeded from that odometry, `map -> odom` is published, and the
odometry-bridged pose keeps flowing while scans are rejected. Handheld or other fast motion needs it: on the
Koide `outdoor_hard_02b` handheld sequence at 1x, seeded at the true start pose, the
standalone configuration lost track after 23 s without it and stayed within 1.4 m (median
0.07 m) for the whole 298 s with it.

Odometry prediction also enables the seed correction guard: once tracking has settled,
a scan match that moves the pose more than 0.3 m or 15 degrees from the odometry
prediction is rejected, since with good odometry such a jump is a local minimum, not
motion. On a Unitree Go2 indoor aisle (JEPLO `EIL_Box`), objects missing from the map
made NDT jump 1-2 m along the aisle with excellent fitness; the guard took the median
error from 0.71 m to 0.11 m on a lidar_slam_ros2 map. It waits for five accepted scans
in a row within those limits after any reset or odometry gap (more than 1 s between
odometry seeds), so it neither holds an imprecise global-search pose nor blocks the
correction after the robot was carried. It gives way after 30 rejections in a row, and
earlier to a correction that 4 rejected scans in a row agree on when it takes the pose
back to the odometry after accepted scans slid it away (the agreement release,
`--seed-correction-agreement-release-scans`). The odometry jump release
(`--seed-correction-odometry-jump-release-m`, 0.3 by default with odometry prediction)
also lets it give way when the correction undoes a jump of the odometry itself
([below](#defaults-with-odometry-prediction)). The tilt guard
(`--seed-correction-tilt-deg`, 5 by default with odometry prediction) keeps the
odometry's vertical: once tracking has settled, a scan match that would tilt
`map -> odom` more than 5 degrees from where it was then is rejected.

## Localizing on a lidar_slam_ros2 map

For a step-by-step walk-through on a robot, see
[Unitree Go2 / MID-360 in five minutes](go2_mid360_quickstart.md).

A map built with [lidar_slam_ros2](https://github.com/rsasaki0109/lidar_slam_ros2)
(`lidarslam-map start <bag>`) can be used directly. Its frame starts at the first
mapping pose, so a robot that starts where mapping started is near `(0, 0, 0)`, and
the same package's RKO-LIO front end provides the odometry. For a Livox MID-360:

```bash
# 1. Odometry: RKO-LIO from lidar_slam_ros2, publishing odom -> livox_frame
ros2 launch lidarslam rko_lio_odometry.launch.py

# 2. Localization with automatic global initialization, once odometry runs
ros2 run lidar_localization_ros2 quickstart.py --map /path/to/output/my_map/map.pcd
```

The launch's defaults fit a MID-360 without a robot TF tree: `/livox/lidar`,
`/livox/imu`, identity extrinsics, and an odom frame levelled with gravity at startup
(`lidar_topic`, `imu_topic`, `base_frame`, and `rko_param_file` override them).
quickstart detects the topics, the `odom -> livox_frame` TF (which sets the base frame
and turns on odometry prediction), the cloud's `livox_frame` (the same frame, so no
LiDAR TF is published), and `/clock`, and prints them on the `Discovery:` line. Global
candidates are scored at the map's ground under them plus 1.0 m (`Seed height:`; see
below). With a known start pose, use `--initial-pose 0 0 0 0 0 0 1` instead of global
search. For a bag,
add `use_sim_time:=true` to the odometry launch; quickstart picks up `/clock` itself
once the bag plays.

Measured on the lidar_slam_ros2 MID-360 demo bag (a 1 km drive at up to 6 m/s), with a
map built from the same bag and its SLAM trajectory as the reference:

| setup | result |
| --- | --- |
| above, global initialization | initialized from 2 G2 answers, tracking 12 s into the bag; within 1.0 m (median 0.30 m) to the end; the same with every option given explicitly |
| `--initial-pose` without odometry | lost when the car reached 6 m/s, after 100-125 s |

## Initialization order

The startup manager uses this fixed order:

1. an explicit `--initial-pose`, when supplied;
2. the last verified pose saved for the exact same pointcloud map contents;
3. guarded global search over an occupancy grid (`--occupancy-map`, or one generated
   from the map), or guarded route-crop search when `--reference-csv` is supplied;
4. an operator pose from RViz **2D Pose Estimate**.

There is no implicit `(0, 0, 0)` fallback. An explicit pose disables both saved-pose
publication and global search for that start; the startup manager monitors localizer
diagnostics without publishing the explicit pose a second time.

The saved state defaults to
`~/.local/state/lidar_localization_ros2/<map-name>.json`. Its map identity is the full
SHA-256 and byte size of the `.pcd` or `.ply`; renaming an unchanged map is safe, while
changing any map content rejects the old pose. Before publication, the current scan must
also converge from the stored pose under the NDT score gate. If the optional scorer is
unavailable, quickstart skips automatic restore instead of trusting the pose. Writes are
atomic. A pose is saved only after fresh diagnostics report stable tracking and acceptable
fitness for the configured number of consecutive samples. `--no-restore-saved-pose`
disables restore without disabling future verified saves, and
`--saved-pose-max-age-sec` can impose an age limit.

## Global-search safety gates

Global initialization reuses `global_localization_node.py`; it does not duplicate the
BBS implementation. When `--reference-csv` is supplied (or `--occupancy-map` for BBS),
quickstart also launches the guarded G3 `reinitialization_supervisor_node` by default
(`--g3-recovery`, disable with `--no-g3-recovery`) so lost tracking can re-query G2 and
re-seed `/initialpose` after startup.

The startup-only state machine is separate from the G3 lost-tracking
supervisor because cold start has no previously trusted tracking episode.

The G3 supervisor applies the startup distinctiveness gate to its G2 answers
(`max_registration_fitness_ratio`), including the reply that verifies a reset: a
verify reply that disagrees with the reset reseeds from its own candidates only when
they pass. While `odom_bridge_pose` is available (for example
with `--odom-tf-prediction`), it also does not reset the bridged pose on one answer: an
answer must match an earlier one, from another scan within
`odometry_confirmation_window_sec` (120 s), moved forward by the bridged motion
(`require_odometry_confirmation`). On the Koide `outdoor_hard_02b` replay this stopped
resets onto aliased places 160-260 m away during a stretch where NDT fails but odometry
holds the pose.

Odometry that stops for more than `odometry_max_gap_sec` (2 s; for example a LIO front
end blinded while the sensor is covered) cannot vouch for motion across the gap, and a
robot carried meanwhile keeps a pose that is metres off. For
`odometry_confirmation_window_sec` after such a dropout, the supervisor:

- accepts a single gated answer without odometry confirmation, if the gaps can explain
  how far it is: from the bridged pose before the first gap, at most
  `odometry_dropout_max_speed_mps` (5 m/s) over each gap plus the bridged motion between
  and after the gaps, plus 2 m. A farther answer needs a second one, as without a
  dropout (`... but the answer is N m from the bridged pose before the gap ...; waiting
  for a second G2 answer`). 0 removes the bound;
- queries G2 on its own once scans have failed for `query_after_odometry_dropout_sec`
  (5 s; 0 disables). The localizer's own request needs 30 s without an accepted scan,
  and one accepted scan at the wrong pose restarts that wait. If this episode gives
  up, the dropout requests no more queries, and the localizer's request takes over;
- checks a localizer that recovers on its own in such an episode with another G2 query, as it
  does after a reset. Until the check agrees it reports `reset verification` as ERROR, which
  keeps the safety gate shut. An answer that arrives just as the localizer recovers on its own
  is used all the same, and a dropout right after a confirmed recovery starts a new episode.

On the Koide `outdoor_kidnap_b` replay (sensor covered and carried several times), this
raised the share of time within 3 m after the first carry from 0.11-0.34 to 0.57-0.62,
with every reset within 2 m.

The same waiver let one answer reset the pose 128 m away on an `outdoor_hard_02b`
benchmark run, after RKO-LIO dropped frames for a few seconds, and on a crowd run of
2026-11-30 one answer 63 m off, 18 s after a 3.7 s stall of RKO-LIO; the bound above stops
both kinds
([benchmark](benchmark.md#a-reinitialization-reset-to-a-candidate-28-m-away-2026-11-30)). An experimental opt-in,
`--supervisor-odometry-confirmation-mode segment_defer`
(`odometry_confirmation_mode` on the node), replaces the waiver:

- two answers confirm each other only when odom TF has no gap between them;
- an answer whose scan falls inside a dropout is withheld;
- G2 queries wait while odometry is out, so they do not spend attempts;
- after `odometry_confirmation_window_sec` without odometry, one gated answer is
  enough again.

It has only been compared on synthetic timelines
([experiments/odometry_dropout_confirmation](../experiments/odometry_dropout_confirmation/README.md)),
not on a public replay. The default stays `window_waiver`.

A candidate is published only when:

- G2 confirms that 3D NDT registration scoring is active (required by default);
- the G2 score is at least `--min-candidate-score`;
- the score lead over candidate 2 is at least `--min-score-margin`;
- `candidate_age_sec` is present and no greater than `--max-candidate-age-sec`;
- at least `--global-consensus-samples` results from distinct scan timestamps agree
  within the configured translation and yaw bounds (with odometry, after moving each
  earlier result to the new scan time; see below). Two results whose poses NDT refined
  (the default; off with `--no-refine-global-candidates`) must agree within 0.5 m and
  10 degrees instead of 2 m and 20 degrees. Only that close bound counts for a result
  with a similar place 1-2 m away, as the wide one can hold both;
- a refined top candidate also registers at most half as well as the best refined
  candidate 1 m or more away, or turned 20 degrees or more (see
  `ambiguous_registration_retry` below);
- the localizer subsequently reports acceptable fitness and stable tracking for
  `--verification-samples` fresh diagnostic messages.
  With `--verification-min-inlier-ratio` above 0 (default 0, off), each of those
  messages also needs `inlier_ratio` in `/alignment_status` at least this high. A wrong
  pose can still reach a low fitness score; the field report in
  [docs/dev/g3_live_closed_loop.md](dev/g3_live_closed_loop.md) needed fitness and the
  inlier ratio together to refuse most wrong seeds. With the localizer's
  `min_inlier_ratio` on, the fitness score is already the inlier ratio on the fitness
  scale, so this adds little there. Set it from the `inlier_ratio` of good tracking on
  your own sensor and map; the ratio's distance is `inlier_ratio_distance_m`.

Failed saved poses fall through to global search. Weak, ambiguous, stale, inconsistent,
timed-out, or unverified global candidates consume a bounded query attempt; after
`--max-global-attempts`, the node publishes nothing and requests RViz input.

The terminal shows one line per step, for example:

```text
Waiting for the first LiDAR scan.
Searching the map for the robot (try 1 of 6).
Searching the map for the robot (try 2 of 6): found a candidate; confirming it from another view.
Checking the found pose against the next scans.
Localized from a map search.
```

or, when the robot cannot be found:

```text
Searching the map for the robot (try 6 of 6): the view matches more than one place; trying again.
Could not localize automatically: no unambiguous match was found. Set 2D Pose Estimate in RViz, or restart with --initial-pose.
```

The machine-readable status, with the reason names listed under Troubleshooting, is
published as JSON on `/startup_initialization/status` (and logged at debug level).

Once it is localized, `localization_status` keeps reporting, one line per change of
tracking health. A single rejected scan is not reported; a change is printed after it
has held for 2 s:

```text
[localization_status]: Tracking.
[localization_status]: Scans do not match the map well (fitness 4.50 > 2.00). If this lasts, set 2D Pose Estimate in RViz; if it happens from the start, check the LiDAR transform and the map frame.
[localization_status]: Tracking again after 6 s.
```

RViz shows the same status as a colored label above the robot (**Localization
Status** display): blue while starting, green while tracking, yellow when weak, orange
while scans keep failing but external odometry still carries the pose, red when lost
or waiting for a pose. `--no-status` turns both off. The current status is
also published as JSON on `/localization_status/status`. What each line means:
[troubleshooting](troubleshooting.md#reading-the-status-line).

The compiled G2 backend and 3D scoring are enabled by default. If scorer loading or
scoring fails, quickstart rejects the 2D-only result instead of weakening the policy.
Global candidates have no height of their own, and NDT scores them at a seed height:
the lowest map points under each candidate plus `--sensor-height` (default 1.0 m), so it
holds on maps with hills or ramps and on maps whose origin is not at sensor height.
`--global-seed-z` fixes one map-frame z for the whole map instead. Measured sensor
heights were 0.51 m (Unitree Go2), 1.33 m (handheld) and 1.66 m (car), and the default
initialized all of them: on the lidar_slam_ros2 MID-360 demo map, whose drive spans 12 m
of height, global initialization started 125 s into the bag (11 m below the map origin)
took 29 s and 12 retries with a fixed seed z of 0 and the first query with the ground
seed; on Koide `outdoor_hard_02b` it replaces `--global-seed-z -11.4` with the same
result (median 0.09 m); on the Go2 `EIL_Box` and `EIL_Stairs` sequences it matched the
fixed z of 0. Quickstart answers with the pose NDT registered, not with the raw search cell
it started from, which can be 1-2 m off and then agrees with a similar place next to it
(`--no-refine-global-candidates` for the raw cell, the default up to v1.16.1;
[measured](benchmark.md#starts-from-every-scan-the-registered-pose-against-the-raw-cell)). The candidate age
and query timeout defaults are 30 seconds, and an over-time in-flight query falls back
directly to the operator instead of issuing duplicate work. Quickstart uses 256 scan
points, 5-degree yaw sampling, eight candidates, and 3 m BBS non-maximum suppression to keep the guarded query bounded;
all are available as `--global-*` overrides for measured site tuning. The scan
height band of the 2D search is 0.5-5.0 m above the base frame (`--global-z-min`,
`--global-z-max`), and the generated grid inflates occupied cells by 0.6 m
(`--occupancy-inflate-radius-m`, cached per value). A sensor low above the ground,
such as an upside-down MID-360 on a Unitree Go2, leaves too few points in that band
for large maps; see [Large maps](go2_mid360_quickstart.md#large-maps).
Quickstart searches such a scan again from the sensor plane up, with more points and
candidates and NDT-refined poses, when its band holds fewer than 512 2D points
(`--global-sparse-band-min-points`, 0 turns it off; a handheld MID-360 holds over 1000).
On the Go2 capture-room replays this took wrong starts from 3-5 of 12 runs to none. The
`--no-require-global-registration-scoring` escape hatch is intended only for replay
experiments, not unattended startup.

The occupancy grid must represent the same physical map as the 3D map. The package does
not infer this relationship and cannot make a mismatched pair safe. Create a grid with
`generate_occupancy_map_from_pcd` when its route-crop behavior fits the site, then
inspect the result before use.

When you generate a grid yourself indoors, pass `--max-obstacle-height-m` (for example
`1.5`; quickstart's own grids use 2.0). Without it a cell is occupied when its points
span 0.4 m in height, and floor plus ceiling does that
everywhere, so the whole room becomes occupied and global search has no free space to
match. On a Unitree Go2 map of an indoor aisle (lidar_slam_ros2, JEPLO `EIL_Mix`), 1.5 m
left the walls as outlines with free floor inside. Global initialization on another
session then succeeded where the default grid failed (`ambiguous_candidate_retry`).

### Starting while moving

A G2 answer describes the scan it was computed from, which is 10-20 s old when it
arrives. Without odometry, keep the robot stationary during cold-start search. When an
`odom_frame_id -> base_frame_id` TF is available (the `mid360` profile requires one),
the startup node uses it automatically:

- each result is remembered as the map -> odom transform it implies (the last
  `global_consensus_history`, default 5), including results that failed the score,
  margin, or distinctiveness gates;
- a result is confirmed when it matches an earlier result from another scan, moved to
  the new scan time by odometry, and at least one of the two passed all gates. The
  match allows 2 m plus `global_consensus_translation_per_odom_m` (5%) of the distance
  travelled, for the 5-degree heading quantization of each result. Two NDT-refined
  results are not quantized and must match within 0.5 m (plus the same 5%) and 10
  degrees (startup-model defaults `global_consensus_refined_translation_m` and
  `global_consensus_refined_yaw_deg`; the startup node does not expose them as
  parameters): on the Go2 cross-session replays the wide
  bounds confirmed fixes 1.6-1.8 m apart along the room, and the published one was
  the wrong one;
- the published `/initialpose` is moved from the queried scan to the latest odometry,
  and the log reports how far (`moved the global candidate by odometry ...`).
- a result whose scan is at least `global_attempt_refund_travel_m` (5 m) of odometry
  away from the previous result's gives its attempt back: a moving robot keeps
  searching new places, while a stationary one still stops after
  `--max-global-attempts`. `max_global_queries` (30) bounds the total.
- a retry waits for a view the previous result did not have: 0.5 m of travel or 15
  degrees of turn by odometry, or 2 s. A Unitree Go2 that starts lying down otherwise
  spent all six attempts on the same view in 1.5 s while standing up (2 of 3 replays of
  `EIL_Box`); with the wait, 3 of 3 initialized within 0.11 m.

The node logs `odometry at the queried scan` or `no odometry at the queried scan` for
every result. It waits up to 2 s of scans for odometry before the first query, so a
fix is not lost to a TF listener that started after the scan. Disable all of this with
the startup node's `enable_odom_motion_compensation:=false`.

On the Koide `outdoor_hard_02b` handheld sequence (about 1 m/s), only 9 of 37 G2
answers 8 s apart had a correct top candidate. Replaying those answers, odometry let 12
of 37 start points initialize within six answers (0 without odometry) and 35 of 37
with an unlimited budget, with no accepted pose more than 3 m wrong.

## Profiles

| Profile | Default cloud | Default IMU | Pose output | TF expectation |
| --- | --- | --- | --- | --- |
| `standalone` | `/velodyne_points` | `/imu` | `/pcl_pose` | localizer publishes `map -> base_link` |
| `nav2` | `/velodyne_points` | `/imu/data` | `/localization/pose_with_covariance` | external `odom -> base_link` required |
| `mid360` | `/livox/points` | `/livox/imu` | `/localization/pose_with_covariance` | external `odom -> base_link` required |

### Defaults with odometry prediction

Four quickstart settings default by whether odometry prediction is on
(`use_odom_tf_prediction: true`, discovered from the odom TF or set by
`--odom-tf-prediction`), the same under every profile. An explicit flag always wins,
including the old value; quickstart prints the resolved values on its `Settings:` line,
with where each came from (`default with odometry prediction`, `default` or
`command line`), and writes the same at the top of the generated parameter file.

| Flag | with odometry prediction | without |
| --- | --- | --- |
| `--seed-correction-window-sec` | 2.0 (also sets the release agreement to 10 scans) | 0 (off) |
| `--global-nms-radius-m` | 1.5 | 3.0 |
| `--global-consensus-near-alias-samples` | 3 | 0 (off) |
| `--seed-correction-agreement-release-scans` | 4 | 0 (off) |
| `--seed-correction-odometry-jump-release-m` | 0.3 (with the agreement release) | 0 (off) |
| `--seed-correction-tilt-deg` | 5 | 0 (off) |

Without odometry prediction the window guard, the near-alias rule and the agreement
release could not act, and the 1.5 m radius was only evaluated together with them, so all
four keep the values of v1.12.0. The agreement release lets the seed correction guard
accept a correction it rejects once 4 scans in a row agree on it and it takes the pose
back to the odometry, undoing a slide of accepted alignments; it released 6 times in 66
replays, never wrongly, and left every other run as before
([measured](benchmark.md#releasing-toward-the-odometry-the-agreement-release)).
`--global-search-engine bbs3d` and `--trusted-global-start-std-m` stay opt-in, and so does `--map-distance-filter-m`: it keeps tracking among people and vehicles the
map lacks, but it let the pose slide 0.7-1.2 m off in 2 of 45 clean Go2 cross-session
runs and 1 of 3 among parked cars, where the guards alone did not
([why it is not a default](benchmark.md#why-it-is-not-a-quickstart-default)).
The odometry jump release (`--seed-correction-odometry-jump-release-m`) is on by
default too, with 0.3, when odometry prediction and the agreement release are on (0
turns it off; without odometry prediction it is 0). The seed correction guard then also
accepts an agreeing correction that undoes a jump of the odometry itself (the seed
moving that much or more between two scans beyond what the scans before predict). Re-run live
with its detector as committed, it released 21 times on injected and real odometry
jumps, all right. It took 0.6-0.8 m steps back after 0.3-3.1 s where v1.13.0 took
3-30 s (not on every step, and not on drifts), and it never acted on the clean,
cross-session or obstacle replays
([measured](benchmark.md#re-run-live-with-the-detector-as-committed)). It is not a
default because more of its clean Koide 02b runs went more than 2 m off at 120-155 s
than runs without it (6 of 20 against 1 of 24). The rule never acted in those runs;
those losses came from tilted registrations, which the tilt guard below now rejects
([why](benchmark.md#the-115-130-s-rejection-streak-on-outdoor_hard_02b-2026-11-30)).
The tilt guard (`--seed-correction-tilt-deg`) is on by default too, with 5, when
odometry prediction is on (0 turns it off; without odometry prediction it is 0). Once
the seed correction guards have warmed up after the initial pose, a scan whose
registration would tilt `map -> odom` more than 5 degrees from where it was then is
rejected: the odometry carries the vertical. On Koide 02b, where the handheld sensor
swings by up to 80 degrees, single scans registered 10-33 degrees tilted, and once
accepted that tilt turned the distance walked into a height error until the track was
lost. With the guard the height stayed within 2.5 m in every live run (up to 7.5 m
without), the three clean runs tracked (p95 0.27-0.46 m against 0.30-0.94 m), and two
replayed inputs that were lost tracked; two crowd runs were still lost, by a heading
error the guard does not hold
([measured](benchmark.md#the-115-130-s-rejection-streak-on-outdoor_hard_02b-2026-11-30)). It assumes an odometry with a real roll and pitch
(lidar-inertial, visual-inertial); with a planar wheel odometry on ramps turn it off.
Why, and what it costs: [the A/B evaluation](benchmark.md#defaults-with-odometry-prediction).
It was measured with the default (standalone) profile on Livox MID-360 sensors (a Go2
and a handheld rig) with RKO-LIO odometry; other sensors and odometry sources get the
same defaults but were not measured. For the old behaviour with odometry pass
`--seed-correction-window-sec 0 --global-nms-radius-m 3
--global-consensus-near-alias-samples 0 --seed-correction-agreement-release-scans 0`.
The config generator (`create_lidar_localization_config.py`), `param/mid360_legged.yaml` and
`quickstart.launch.py` called directly do not apply these defaults: they keep the
values they had (`quickstart.launch.py` is quickstart's launch target and gets every
value from it).

Do not enable quickstart's static TF publishers when `robot_state_publisher`, the sensor
driver, or a bag already owns the same edge. quickstart leaves its LiDAR TF off when it
sees such a TF at startup; if that publisher starts later, pass `--no-publish-lidar-tf`.
Leave IMU TF publication off as appropriate.

## Troubleshooting

- `no_safe_automatic_source`: no matching saved pose and no occupancy map or reference
  CSV (for example `--no-auto-occupancy-map`, or the grid could not be generated); use
  RViz or restart with `--occupancy-map` / `--reference-csv`.
- `map_mismatch`: the stored pose belongs to different map contents and was ignored.
- `ambiguous_candidate_retry`: similar places are not distinguishable at the configured
  margin; do not loosen the margin without replay evidence. With `--reference-csv` and
  3D registration scoring, a top `registration_fitness` at or below **0.5** bypasses this
  gate and publishes after localizer verification instead.
- `ambiguous_registration_retry`: the top candidate's `registration_fitness` is not at
  most half of the best fitness at another place (>= 5 m away). A candidate that registered to
  the same pose as the top (within 1 m and 10 degrees) is not another place. Aliased areas score many
  similar, mediocre poses; on the Koide outdoor map they scored 0.8–2.0 with a runner-up
  close behind, while the true pose scored 0.04 against 0.82 elsewhere. Tune with the
  startup node's `max_registration_fitness_ratio` (0 disables) and
  `registration_alternative_min_separation_m`. When the top's pose is NDT-refined, the
  best refined candidate 1 m or more away or turned 20 degrees or more counts as
  another place too (`registration_refined_alternative_min_separation_m`,
  `registration_refined_alternative_min_yaw_deg`; negative disables): refined
  candidates converge onto their own optimum, and a near-symmetric room turned by 180
  degrees, or a place 1-2 m along it, registers almost as well as the right pose when
  props have moved. With odometry, `--global-consensus-near-alias-samples N` (startup
  node `global_consensus_near_alias_samples`, default 0 = off; quickstart's default is 3
  with odometry prediction, see
  [defaults with odometry prediction](#defaults-with-odometry-prediction); at least 2
  when on)
  accepts a refined fix that failed only because of an alternative at about its own
  heading (not turned by `registration_refined_alternative_min_yaw_deg`, not 5 m
  away) once N such or gated fixes, itself included, agree through odometry within
  the refined bounds. It is meant for `--global-nms-radius-m 1.5`, where the right
  pose of a room that repeats every 1.5-2 m has such an alternative in every view
  ([Go2, map from another session](go2_mid360_quickstart.md#a-map-from-another-session)).
- `global_attempts_exhausted`: automatic publication stopped; set the pose in RViz.
- no detected sensor topic: start the driver or bag first, or pass the topic explicitly.

Run the printed `check_lidar_localization_bringup.py` command when data or pose output is
missing. See [frame contract](frame_contract.md), [troubleshooting](troubleshooting.md),
[global localization](global_localization.md), and the
[Phase 4 validation record](dev/quickstart_validation.md) for lower-level details and the
measured dataset boundary.
