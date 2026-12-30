# Detecting moving objects with the localizer's pose

`map_diff_object_detector.py` finds the things in a LiDAR scan that are not in the map
and are moving, people and vehicles, and publishes them as boxes. It needs the map the
localizer uses and the localizer's pose, and nothing else: no trained model, no
second sensor. A scan is compared with the map; what is off the map is clustered, the
clusters are cut into single people, tracked in the map frame, and called dynamic once
they move steadily.

It is a research tool, not a safety function. [Limits](#limits) lists what it misses.

## What it publishes

Per scan, on `dynamic_objects` (`--detections-topic`), a `vision_msgs/Detection3DArray`:

| field | value |
|---|---|
| `header.stamp` | the scan's stamp |
| `header.frame_id` | the map frame |
| `detections[i].id` | the track's id as a string; it stays with the object while the track lives |
| `detections[i].bbox.center` | the box centre (x, y, z in the map) and the yaw of its heading |
| `detections[i].bbox.size` | extents along the box's x and y, and its height z |
| `detections[i].results[0].hypothesis` | `class_id: "dynamic"`, `score` in [0, 1) (1 - exp(-N/5) for a track dynamic for N scans) |

An array is published for every scan the detector has a pose for, empty when nothing
dynamic was seen, so a consumer can tell "nothing" from "no message". The points of
the detected objects go on `dynamic_points` (`--points-topic`, `""` for none): a
`PointCloud2` with the scan's header (sensor frame) and fields, only those rows.

`vision_msgs` 4 or later is needed (`sudo apt install ros-$ROS_DISTRO-vision-msgs`;
Humble and Jazzy). The node says so and exits if it is missing.

## Running it

The detector reads the same map as the localizer (binary float32 PLY or PCD, in the localizer's map
frame) and the scans the localizer reads. Start it next to the localizer:

```bash
ros2 launch lidar_localization_ros2 map_diff_object_detector.launch.py \
  input_topic:=/livox/points map:=/path/to/map.ply use_sim_time:=true
```

or without the launch file:

```bash
ros2 run lidar_localization_ros2 map_diff_object_detector.py --input /livox/points \
  --map /path/to/map.ply --ros-args -p use_sim_time:=true
```

Every parameter is a command-line option (`--off-map-m 0.3`) and a ROS parameter
(`-p off_map_m:=0.3`; the parameter wins). `map_diff_object_detector.py --help` lists
them. The ones to know:

| parameter | default | |
|---|---|---|
| `input`, `map_path` (`--map`) | | the scan topic and the map |
| `mode` | `detect` | `detect`: detections only. `filter`: also republish the scan without the dynamic points on `output` |
| `map_frame`, `odom_frame`, `sensor_frame` | `map`, `odom`, the scan's frame | |
| `pose_source` | `auto` | see below |
| `tf_timeout` | 0.2 s | how long to wait for a pose in TF at the scan's stamp |
| `off_map_m` | 0.2 | a point this far from every map point is a candidate |
| `ground_clearance_m`, `max_height_m` | 0.2, 4.0 | candidates between these heights over the map's local ground |
| `min_range_m`, `max_range_m` | 1, 40 | |
| `cluster_cell_m` | 0.3 | clusters are connected cells of this size in x, y |
| `split_saddle_ratio` | 0.7 | a cluster is cut between two density peaks unless the density between them is this share of the lower one (two people side by side are two); 0 cuts nothing |
| `min_track_scans`, `dynamic_speed_mps`, `motion_ratio` | 5, 0.3, 4 | a track is dynamic after 5 scans, at 0.3 m/s or more over the last 2 s (`motion_window_sec`), when that speed is 4 times its standard error: what jumps about without going anywhere is not a mover |
| `dynamic_displacement_m` | 1.0 | a track this far from where it began, moving clearly (twice `motion_ratio`), stays dynamic when it stops; before that it is dropped when its motion fades (`motion_keep_ratio`, 2.5) |
| `background_sec`, `background_share` | 1.5, 0.5 | where the map has no ground within 3 m, a voxel (0.4 m) occupied more than half of about the last 1.5 s is structure; 0 s turns it off |
| `vehicle_min_speed_mps`, `vehicle_extent_m`, `vehicle_cell_m` | 3, 1.5, 1.0 | clusters of 1.5 m or more on 1 m cells that move at 3 m/s or more are tracked and reported whole, as vehicles, unless more than half of their points (`vehicle_walker_share`) are people seen walking |
| `person_top_m`, `canopy_gap_m` | 2.1, 0.4 | in a cluster, points above this height go when a gap this big is under them: branches over a person |
| `merge_gap_m` | 0 (off) | dynamic clusters this close (the gap between their x, y bounds) are one detection; it also joins neighbours in a crowd |

**The pose.** In `detect` mode (`pose_source:=auto`) the detector asks TF for
`map -> sensor` at the scan's stamp and holds the scan (and the ones behind it, so the
tracks see them in order) until it arrives, up to `tf_timeout`: with `quickstart.py`
and odometry, the localizer publishes `map -> odom` for each scan it registers, and
`odom -> sensor` comes from the odometry, so this is the pose of the registered
scan. If it does not arrive in time, the detector falls back to the latest
`map -> odom` composed with `odom -> sensor` at the scan's stamp: the odometry
prediction. The per-scan log (`--log`) says which each scan got (`pose`) and how long
it waited (`wait_ms`). `filter` mode can only use the second, since the localizer waits for the
filtered scan (`pose_source:=stamped` or `composed` forces one). Without a pose the
scan is skipped (`filter`: passed unchanged).

The detector does not read the localizer's pose topic; a localizer that is lost hands
it a wrong `map -> odom`, and the boxes are then wrong by as much. That coupling is
measured below.

**Cost.** The map is loaded and voxelised once at start (a few seconds for a campus
map). A scan takes about 40 ms (70-80 ms at p95) with 150 people in view, on one core
of a 4-vCPU machine shared with the localizer and the odometry (the log's `ms` column).

## Scoring it against the simulator

`dynamic_obstacles.py` ([dynamic_obstacles.md](dynamic_obstacles.md)) renders people
into a bag's scans, and with `--objects-topic` publishes them as ground truth in the
same format: one `Detection3D` per injected person that has at least
`--objects-min-points` (10) of the scan's points, `class_id: "person"`, `id` the
person's index in the crowd, in the frame of the trajectory it was given (`--gt`). Its
`--label-topic` publishes the injected points themselves.

`run_benchmark.py --detector ARGS` runs it all in one: the injector, the localizer on
the injected scan, the detector on the same scan, and a recorder
(`record_perception.py`), then scores both:

```bash
python3 tools/benchmark/run_benchmark.py tools/benchmark/suites/dynamic_obstacles.yaml \
  --out /tmp/perc --case outdoor_hard_02b --domain-id 92 \
  --inject "--scenario pedestrians --people 150 --person-shape human --seed 1 --active 40:" \
  --detector ""
```

The localization goes into `score.json` as before; the perception into
`perception.json` (and under `perception` in `results.json`, and as a table in
`summary.md`). `perception_eval.py RUN_DIR --gt GT.tum` scores a recorded run again.

The scoring, per scan from the first one that has an injected person on:

- **Objects.** Detections and ground-truth boxes are matched one to one, closest first,
  when their centres are within 1 m in x, y. Precision and recall; recall also for the
  people within 20 m of the sensor (the detector sees people far away less well); the
  mean and median centre error of the matches; ID switches (a person matched to a
  different track id than the last time they were matched).
- **Points.** Of the injected points, the share the detector flagged, and of the
  flagged points the share that are injected.
- **Latency.** The detection array's receive time less its stamp (sim time, so replay
  at 1x; the clock topic ticks at 40 Hz).
- **Before the first person**, the detections are false positives from real moving
  things (or noise); they are counted per scan.
- **Split by localization.** All of it is also reported for the scans where the
  localization error (the nearest pose against ground truth, within 0.25 s of the scan)
  is under 0.3 m (`loc_good`), 0.3 m or more (`loc_bad`, itself split into `loc_mid`
  under 1 m and `loc_far`, lost), and for the scans with no pose (`loc_none`). The detector works in the
  map frame with the localizer's pose, so its boxes are as good as the pose is.

## Your own bag

The score needs the simulator. On your own bag without people, the useful number is
how many detections you get per scan: real pedestrians and cars appear as detections,
and the rest (vegetation, a rolling door, a moved parked car) as the false positives
you will have to live with. `rviz2` shows `dynamic_objects` with the vision_msgs
plugin (`ros-$ROS_DISTRO-vision-msgs-rviz-plugins`) beside `dynamic_points`.

## Limits

See the [measurement in benchmark.md](benchmark.md#map-difference-object-detection-with-the-localizers-pose-2026-11-30)
and [its update](benchmark.md#map-difference-detector-people-in-a-crowd-told-apart-2026-12-30)
for numbers (Koide `outdoor_hard_02b`, 150 simulated people): where the localization
is within 0.3 m the detector finds about 70% of the visible people with 83% of its
boxes right (a lower bound: a box on a person with fewer than 10 points counts as
wrong); the boxes get worse as the pose does; track ids change often (10% of the
matches); about half of the fast vehicles are found; and before the injected people
start it reports 3-6 objects per scan, real or not. `vision_msgs` 4 is Humble and Jazzy; Foxy has 2.x and the node
exits there. In short:

- **It needs a map without the objects, and a pose.** A person standing in the map's
  recording is map. A lost localization moves every box.
- **A person has to move first.** A track is dynamic after 5 scans of steady motion at
  0.3 m/s or more; a person who is standing still is not reported (it is static off-map),
  and one who starts walking is reported after about half a second.
- **One person can be several tracks**, and people closer than about half a metre can
  still share a box.
- **A real mover that is not in the ground truth is a false positive**, and anything
  moving that is in the map's volume (a door, a parked car that left) is missed or
  not.
- **Python, numpy only**: it keeps up with a 10 Hz sensor on one core, not with a
  much denser one.

## Where the map no longer matches: `map_change_detector.py`

The moving-object detector above leaves out what is off the map but does not move.
`map_change_detector.py` keeps exactly that, and the opposite: map structure that is no
longer there. It is a monitoring node next to the localizer, for deciding which part of
the map to rebuild; it never changes what the localizer does.

```bash
ros2 launch lidar_localization_ros2 map_change_detector.launch.py \
  input_topic:=/livox/points map:=/path/to/map.ply report:=/tmp/map_changes.json
```

It uses a scan only when the localizer accepted it as healthy: `/alignment_status`
for that scan's stamp has level OK and an accepted `failure_category` (as the status
line counts it). A scan the localizer rejected, or one without a verdict within
`tf_timeout` (0.5 s), is not used, so a lost localizer does not paint changes. The
pose is `map -> sensor` from TF at the scan's stamp.

Per trusted scan, in voxels of `voxel_m` (0.5 m) in the map frame:

| kind | evidence | reported once |
|---|---|---|
| added | the voxel's points lie at least `off_map_m` (0.2 m) from every map point, between `ground_clearance_m` (0.3 m) and `max_height_m` (4 m) above the map's ground, inside the mapped area | off the map in `min_scans` (10) scans spanning `min_persist_sec` (5 s), and in at least `min_ratio` (0.7) of the scans that saw it |
| removed | a map voxel above the ground that the scan's rays pass through, sampled every `ray_step_m` (0.05 m) from the sensor to `ray_margin_m` (1 m) before each end point (at most `max_rays`, 2000, per scan), counted only where a sample falls in a `ray_cell_m` (0.1 m) cell that holds map points. The ground here is the lowest within `removed_ground_radius_cells` (2) columns of `ground_cell_m` | passed through in `min_scans` scans spanning `min_persist_sec`, and passed through (not hit) in at least `removed_min_ratio` (0.98) of the scans that looked at it |

A person walking by stays in a voxel for a fraction of a second and is not reported; a
parked car is, while it stays: the report keeps the first and last time each region
was seen, to tell a parked car from a new wall. A thin pole that rays pass beside is
also hit by them and is not reported as removed, and so is furniture with gaps (chairs,
shelves): it is hit now and then, and a removed voxel may be hit in at most 2% of the
scans. A ray that crosses the empty part of a voxel that a wall only touches is no
evidence, as it crosses none of the map's 0.1 m cells there. The ground is excluded
both ways (rays graze it, and grass and curbs change). A platform whose floor the map
never saw (its top is the lowest map point in its own columns) is measured from the
floor around it, so it can still be found removed. Changed voxels are grouped into regions
(connected in 26 directions) of at least `min_region_voxels` (4).

Outputs:

| | |
|---|---|
| `~/regions` | `visualization_msgs/MarkerArray`: a box per region (red added, blue removed) with its volume |
| `~/added`, `~/removed` | `PointCloud2` in the map frame: the changed voxels' centres, with the scans as intensity |
| `/diagnostics` | `map_change_detector: map consistency`: OK without a region, WARN naming the number of regions and the largest (`2 changed regions (added, removed); largest 4.0 m3 added at (-3.0, -6.0, 1.0)`); trusted, rejected and pose-less scan counts, changed voxels and the last scan's off-map ratio and time as key/values |
| `report` (JSON) | rewritten every `publish_period_sec` (2 s) and at exit: every region with `kind`, `centre`, `min`, `max`, `volume_m3`, `voxels`, `scans`, `first_seen`, `last_seen` (scan stamps) |

Every option is also a ROS parameter (`--min-persist-sec 30` or
`-p min_persist_sec:=30`); `map_change_detector.py --help` lists them. For a site where
cars park, raise `min_persist_sec` above a typical stop, or compare the reports of two
runs on different days.

Checked on a synthetic room (a box added, a box removed, the localizer running on
the scans): both were found where they were put after 5 s, and nothing else; a person
walking through the room in the unit tests is not reported.

**JEPLO (Unitree Go2, upside-down MID-360, capture room), offline.** Two recordings
of the same room on different days with the props moved: in EIL_Mix the robot climbs a
platform about 3 m x 2 m and 0.75 m high (x -4..-1) and passes a low one; in EIL_Box
those are gone and a box platform about 4 m x 2 m (x -1.5..2.5) stands in the middle.
Each map is accumulated from its run's own scans at the motion-capture poses; the
scans of each run are then fed at their motion-capture poses (the localizer's place,
so this checks the detector, not the localizer), with `max_range_m` 15:

| scans → map | reported | |
|---|---|---|
| EIL_Mix → EIL_Mix (control) | 1 removed region, 1.0 m3 | |
| EIL_Box → EIL_Box (control) | 2 removed regions, 0.9 and 0.6 m3, at the floor | |
| EIL_Box → EIL_Mix | the climbed platform **removed** (2.5 x 2.0 m, top at 0.75 m), the box platform **added** (3.5 x 2.5 m) | a 10 m strip along a wall removed; 11 m3 under the ceiling added |
| EIL_Mix → EIL_Box | the box platform **removed** (4.0 x 2.5 m), the climbed platform **added** (2.5 x 2.0 m) | the same wall strip added; 66 m3 under the ceiling added |

The wall strip shows up as removed one way and added the other, but not in the
controls, so it most likely also changed between the days (not confirmed). The
ceiling regions are coverage, not changes: the upside-down sensor saw that part of the
room in one run only (from on top of the platform), and a map holds no record of the
space it saw empty, so what it never saw looks added. The low platform (0.25-0.5 m) is
below `ground_clearance_m` plus a voxel and is not looked at. Before the `ray_cell_m`
test and the 0.98 ratio the controls reported 17-30 m3 removed along furniture and the
walls; before the wider ground the climbed platform was not found removed (4 voxels of
it). It costs about 24 ms per scan for about 12,000 points. Notes for repeating it: the EIL_Mix motion capture flips by 178 degrees for
single samples five times and has gaps of up to 4.7 s, so interpolating it blindly
smears the map into arcs; drop those samples and the clouds over a gap (> 0.05 s).

Limits: it only sees what the sensor sees from where the robot drives, so a removed
wall is found only if something behind it is in range; the map must cover what the
sensor sees from where the robot drives, or the parts the mapping run never saw are
reported as added (map from a run at the same sensor height, or ignore regions where
the map is thin); a change below
`ground_clearance_m` (a curb, a step) or above `max_height_m` is not looked at; and
like the localizer it trusts the map frame, so a map that is off as a whole shows up as
changes everywhere (the localizer would reject those scans first).
