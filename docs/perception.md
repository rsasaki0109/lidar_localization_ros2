# Detecting moving objects with the localizer's pose

`map_diff_object_detector.py` finds the things in a LiDAR scan that are not in the map
and are moving, people and vehicles, and publishes them as boxes. It needs the map the
localizer uses and the localizer's pose, and nothing else: no trained model, no
second sensor. A scan is compared with the map; what is off the map is clustered,
tracked in the map frame, and called dynamic once it has moved.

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
| `min_track_scans`, `dynamic_speed_mps`, `dynamic_displacement_m` | 5, 0.3, 1.0 | a track is dynamic after 5 scans at 0.3 m/s or more, or when it is 1 m from where it began |
| `merge_gap_m` | 0.4 | dynamic clusters this close (the gap between their x, y bounds) are one detection: a person seen as legs, torso and arms |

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
map). A scan takes about 30 ms (90-100 ms at p95) with 150 people in view, on one core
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
for numbers (Koide `outdoor_hard_02b`, 150 simulated people): where the localization
is within 0.3 m the detector finds about 62% of the visible people with 80% of its
boxes right; the boxes get worse as the pose does; track ids change often (15% of
the matches); and in a run without injected people it reports about 10 objects per
scan, real or not. `vision_msgs` 4 is Humble and Jazzy; Foxy has 2.x and the node
exits there. In short:

- **It needs a map without the objects, and a pose.** A person standing in the map's
  recording is map. A lost localization moves every box.
- **A person has to move first.** A track is dynamic after 5 scans and 0.3 m/s or
  1 m of travel; a person who is standing still is not reported (it is static off-map),
  and one who starts walking is reported after about half a second.
- **One person can be several tracks**, and groups merge into one cluster: the box is
  that of the cluster.
- **A real mover that is not in the ground truth is a false positive**, and anything
  moving that is in the map's volume (a door, a parked car that left) is missed or
  not.
- **Python, numpy only**: it keeps up with a 10 Hz sensor on one core, not with a
  much denser one.
