# Dynamic obstacles on your own bag

Stress-test your localization against people and vehicles that are not in the map,
on your own bag and map. `dynamic_obstacles.py` reads a replayed point cloud, renders
synthetic obstacles into each scan and republishes it. Nothing else in the replay
changes, and no rewritten bag is kept.

- **What is added:** pedestrians (0.5 x 0.5 x 1.7 m boxes, or human-shaped bodies with
  `--person-shape human`), cars (4.5 x 1.8 x 1.5 m) and trucks or buses (10 x 2.5 x 3 m).
- **How:** rays are cast from the sensor. A real return behind an obstacle is removed
  (occlusion). The obstacle's surface is sampled with your sensor's scan pattern. A
  synthetic return behind a real one is dropped.
- **Where:** obstacles are placed along a reference trajectory of the sensor. That is
  your odometry (TF), or a TUM file (ground truth, or the poses of a clean run).

The results on the benchmark datasets are in
[benchmark.md](benchmark.md#dynamic-obstacles).

## Quick start

This replays a MID-360 bag with 100 walking people from 20 s on. Odometry reads the
clean cloud, and the localizer reads the cloud with people. No ground truth is needed.
Replace `1.1` with your sensor's height over the ground.

```bash
# 1. Odometry on the clean cloud (any odometry that publishes odom -> sensor TF).
ros2 launch lidarslam rko_lio_odometry.launch.py use_sim_time:=true \
  lidar_topic:=/livox/points_raw imu_topic:=/livox/imu

# 2. The injector: /livox/points_raw in, /livox/points (with people) out.
ros2 run lidar_localization_ros2 dynamic_obstacles.py \
  --input /livox/points_raw --output /livox/points \
  --reference-frame odom --scenario pedestrians --people 100 --sensor mid360 \
  --sensor-height 1.1 --active 20: --seed 1 --log obstacles.csv \
  --ros-args -p use_sim_time:=true

# 3. The bag, with the cloud renamed so that only the injector publishes /livox/points.
ros2 bag play MY_BAG --clock --remap /livox/points:=/livox/points_raw

# 4. Localization on the cloud with people.
ros2 run lidar_localization_ros2 quickstart.py --map MY_MAP.pcd \
  --cloud-topic /livox/points --odom-tf-prediction --base-frame livox_frame
```

The same injector as a launch file (the arguments are listed by
`ros2 launch lidar_localization_ros2 dynamic_obstacles.launch.py --show-args`):

```bash
ros2 launch lidar_localization_ros2 dynamic_obstacles.launch.py \
  input_topic:=/livox/points_raw output_topic:=/livox/points \
  scenario:=pedestrians people:=100 sensor:=mid360 reference_frame:=odom seed:=1 \
  sensor_height:=1.1 extra_args:="--active 20: --log obstacles.csv"
```

Start the odometry and the injector before the bag. The injector prints nothing per
scan. Use `--log obstacles.csv` to see what it does (below).

## Wiring

- **Remap the bag.** Play the cloud under another name, for example
  `--remap /points:=/points_raw`. The injector reads `/points_raw` and publishes
  `/points`. Your stack keeps its topic names.
- **Give the odometry the clean cloud** (`/points_raw`). A LiDAR odometry that sees the
  people drifts with them, and that is a different test. If you want it, point the
  odometry at the output instead.
- **QoS.** The injector subscribes best effort (`--reliable` for reliable) and publishes
  reliable.
- **Time.** Use `--clock` on the bag and `use_sim_time:=true` on the nodes.

## The reference trajectory

The injector needs the sensor's pose at each scan to place obstacles in the world.

### From TF: `--reference-frame odom` (no ground truth)

At each scan it looks up the sensor's pose in the given frame at the scan's stamp.
The sensor frame is the cloud's `header.frame_id` (`--sensor-frame` to change it).
Odometry often stamps its pose a little before the cloud's header, so the latest pose
is taken when it is within `--tf-tolerance` (0.05 s) of the scan. If there is no pose
within `--tf-timeout` (0.3 s), the scan passes unchanged. Until a pose comes again,
later scans wait only 0.05 s, so a stalled odometry does not hold every scan back.

- **Use the odometry frame (`odom`).** It is independent of the localizer. Obstacles
  are fixed in `odom`, so standing people drift with the odometry's drift. That does
  not matter for a moving crowd.
- **The map frame (`map`) works, but feeds the localizer's output back.** A
  localization error then moves the obstacles too. The localizer publishes
  `map -> odom` only after it has the scan, so also pass `--fixed-frame odom`: the
  pose is then the latest `map -> odom` and the odometry's motion to the scan.
- **`--map` must be in the reference frame.** It keeps obstacles out of walls and
  stands people on the map's ground. Your map is in `map`, not in `odom`, so leave it
  out with `--reference-frame odom`. People then stand on a level ground under the
  first pose. Give the sensor's height over the ground there with
  `--sensor-height H`. Without it, `pedestrians` assumes 1.5 m, and the other
  scenarios guess from the first scan (unreliable for a MID-360, which sees little
  ground nearby).

Online, the injector knows the route only up to the current scan. So:

- `pedestrians` and `traffic` simulate each 0.1 s step once the trajectory reaches it,
  and show it 0.1 s late.
- `crowd` and `crossing` place each episode from the sensor's pose at its start.
- `parked` needs the whole route and is refused. Use a TUM file (next).

### From a file: `--gt TRAJ.tum`

A TUM file (`t x y z qx qy qz qw`) of the sensor's pose, in the frame of `--map`. This
is ground truth, if you have it. Otherwise record one from a clean run:

```bash
# Run 1, clean: the injector adds nothing and writes the localizer's sensor poses.
ros2 run lidar_localization_ros2 dynamic_obstacles.py \
  --input /livox/points_raw --output /livox/points \
  --reference-frame map --fixed-frame odom --scenario crowd --fraction 0 \
  --save-trajectory reference.tum --ros-args -p use_sim_time:=true
# Run 2: obstacles from that trajectory, kept out of the map's walls.
ros2 run lidar_localization_ros2 dynamic_obstacles.py \
  --input /livox/points_raw --output /livox/points \
  --gt reference.tum --map MY_MAP.pcd --scenario parked --sensor mid360 \
  --ros-args -p use_sim_time:=true
```

With a file, every scenario is available, `--map` works, and there is no feedback.
Scans outside the file's time span pass unchanged.

## Choosing the sensor

`--sensor` picks the scan pattern used to sample the obstacles. These are
approximations: uniform rings over the datasheet's vertical field of view, at 10 Hz.

| `--sensor` | pattern | vertical FOV | rings |
|---|---|---|---|
| `mid360` | `random:-7:52` | -7 to +52 deg | non-repeating |
| `velodyne_vlp16` | `rings:-15:15:16:0.2` | +-15 deg | 16 |
| `velodyne_hdl32` | `rings:-30.67:10.67:32:0.16` | -30.67 to +10.67 deg | 32 |
| `velodyne_vls128` | `rings:-25:15:128:0.2` | -25 to +15 deg | 128 |
| `ouster_os1_64` | `rings:-22.5:22.5:64:0.35` | +-22.5 deg | 64 |
| `ouster_os1_128` | `rings:-22.5:22.5:128:0.35` | +-22.5 deg | 128 |
| `hesai_xt32` | `rings:-16:15:32:0.18` | -16 to +15 deg | 32 |

For another sensor, give `--pattern` directly:

- `rings:EL_MIN:EL_MAX:RINGS:AZ_STEP_DEG` for a spinning LiDAR.
- `random:EL_MIN:EL_MAX[:COUNT]` for a non-repeating one. COUNT defaults to the
  scan's point count.

Angles are in the sensor frame, in degrees. A sensor mounted upside down or tilted
needs the pattern in its own frame. Without `--sensor` or `--pattern`, the default is
`velodyne_vls128`. If your bag is voxel-thinned, add `--obstacle-leaf` with the same
leaf size.

## Choosing the scenario

| `--scenario` | what | TF reference |
|---|---|---|
| `pedestrians` | `--people N` people walking around the route for the whole run: they avoid each other and the sensor, and nobody appears within 12 m | yes |
| `traffic` | a two-way road ahead of the sensor: cars and trucks that keep their distance, brake for the sensor and drive from one end to the other | yes |
| `crowd` | pedestrians 1.5-10 m around the sensor, re-drawn every 10 s | yes |
| `crossing` | platoons of cars and trucks crossing 5-25 m ahead at 6-12 m/s, re-drawn every 4 s: a load test, they may overlap and come and go | yes |
| `alongside` | trucks and cars moving with the sensor (static relative to it) | yes |
| `startup` | cars and people fixed around the first pose (tests global localization) | yes |
| `parked` | cars, trucks and standing people along the route, fixed in the map | file only |

- **Load.** `pedestrians` and `traffic` show everything in range; the share of points
  follows from the scene (and N). The others take `--fraction F`: obstacles are added until F of the
  points lie on them. Without it, all are shown.
- **Timing.** `--active A:B` shows obstacles only from A to B seconds after the first
  scan that has a reference pose. For example, `--active 20:` lets the localizer
  initialize first.
- **Natural motion.** For a video, a tracker or a detector, use `--people-motion smooth`
  and `traffic`. With `smooth`, people turn gradually (at most 120 deg/s), slow down
  before structure and turn back at a ledge. The default, `stepped`, turns them on the
  spot and lifts them to the next ground height at once. It stays the default because
  the published [benchmarks](benchmark.md) used it: the two give different crowds, so do
  not compare their numbers. In `traffic` vehicles do not overlap. With `--map` a lane
  is the stretch clear of structure, and vehicles appear and vanish where it ends. A
  vehicle is left out of a scan only if the sensor itself has walked into it. If no road
  fits near the sensor, no vehicle is shown until one does.
- **Bodies.** `--person-shape human` makes people out of legs, torso, arms and head,
  swinging as they walk. It costs more time per scan than `box`.

## Reproducibility

The obstacles depend only on `--seed`, the scenario options and the reference poses.
The scan rate and the start time do not change them. The same bag, odometry and seed
give the same obstacles. Change `--seed` to get another crowd.

With TF, the reference poses come from your odometry run. A dropped scan or a missed
TF lookup can change the later steps of `pedestrians` and `traffic` slightly. For identical inputs
across runs, save the poses once (`--save-trajectory`) and replay them with `--gt`.

## Evaluating

`--log obstacles.csv` writes one row per scan: points in and out, obstacle points, the
share of the points on obstacles (`point_fraction`), obstacles shown, and the time it
took (`ms`). Check that the share is what you want, and that `ms` stays below your scan
period.

`--label-topic TOPIC` also publishes each scan's obstacle points alone on TOPIC, just
before the scan. They are the last rows of the output cloud, so a filter downstream can
be scored point by point against them (as `tools/perception/map_diff_object_detector.py
--labels` does).

`--objects-topic TOPIC` publishes the obstacles themselves as ground truth for an object
detector: a `vision_msgs/Detection3DArray` per scan (`header.stamp` the scan's,
`header.frame_id` `--objects-frame`, default `map`, which must be the frame of your
`--gt` or `--reference-frame` poses), one `Detection3D` for each obstacle that has at
least `--objects-min-points` (10) of the scan's injected points. `bbox.center` is the
footprint's centre at half the height, with the obstacle's yaw; `bbox.size` its length,
width and height (a `--person-shape human` is as tall as its stature); `id` is the
person's index in the crowd, a `traffic` vehicle's own number (for the other scenarios, the obstacle's place in the
scenario's fixed order, which is not stable across their episodes), `class_id` is
`person`, `car` or `truck`. An empty array is published for every scan that gets no
obstacle. `--objects-all-topic` publishes every obstacle in range, seen or not. Needs
`vision_msgs` 4. [perception.md](perception.md) scores a detector against it.

Then compare the localization with and without obstacles:

1. Record `/pcl_pose` in a clean run (`--people 0`, or `--fraction 0`) and in a run with
   obstacles. From a source checkout, `python3 tools/benchmark/record_pose.py OUT_DIR`
   writes `OUT_DIR/est.tum`. `ros2 bag record /pcl_pose` works too.
2. Compare the two, or each with ground truth, without alignment, for example with
   [evo](https://github.com/MichaelGrupp/evo): `evo_ape tum clean.tum obstacles.tum`.
3. Look at the status too (`/localization_status`, the `alignment.jsonl` from
   `record_pose.py`): rejected scans and recoveries show stress before the error does.

Keep the clean run's plumbing the same (the injector in the loop with zero obstacles),
so that the only difference is the obstacles.

## Example: Koide outdoor_hard_02b without ground truth

This is the quick start above on the public Koide `outdoor_hard_02b` bag (handheld
MID-360, campus). The first 90 s, `--people 100 --sensor-height 1.1 --active 20: --seed 1`,
RKO-LIO odometry, quickstart with its defaults, Jazzy on 4 vCPUs at 1x. Measured
2026-11-29. Ground truth was used only to score. The clean run is the same with
`--people 0`.

| run | scans with people | share of points (median / p95) | injector ms (median / p95) | first pose | error after 20 s (median / p95 / max, m) |
|---|---|---|---|---|---|
| 100 people | 404 of 635 | 0.19 / 0.30 | 24 / 69 | 18.3 s | 0.070 / 0.55 / 1.45 |
| clean | 0 | 0 | 4 / 59 | 8.6 s | 0.059 / 0.91 / 1.44 |

- The first ~3 s of scans came before the odometry's first pose and passed unchanged.
  `--active` counts from the first scan with a pose, so people appeared at 22.9 s.
- All 100 people were shown in every scan with people.
- Neither run lost the track. One run each: Koide's p95 and first-pose time vary
  from run to run even when clean
  ([benchmark](benchmark.md#re-measured-with-the-quickstart-defaults-of-2026-11-29)),
  so the differences here are not an effect of the people.
- A second injector in the same run, as a recorder only (`--reference-frame map
  --fixed-frame odom --fraction 0 --save-trajectory`), wrote the localizer's sensor
  poses: 0.077 m from the ground truth at the median (302 poses, after the first
  fix). Read back offline with `--gt` and `--map`, they placed 19-30 `parked`
  obstacles per scan.
- People from the first scan make global localization harder
  ([benchmark](benchmark.md#go2-jeplo-quickstart-with-rko-lio-odometry-eil_box-on-the-eil_mix-map)).
  Give the localizer time to start with `--active`, unless startup is what you test.

## Excluding detected objects

If a perception stack already finds the people and vehicles (a detector, a tracker, a
map-difference detector), the localizer can leave their points out of the registration.
Publish them as `vision_msgs/msg/Detection3DArray` and point the node at the topic:

```yaml
dynamic_objects_topic: dynamic_objects   # "" (the default): off
dynamic_objects_margin_m: 0.3            # every box grows this much on each side
dynamic_objects_max_age_sec: 0.5         # detections further from the scan in time are ignored
dynamic_objects_min_score: 0.0           # detections scored below are ignored
dynamic_objects_max_excluded_ratio: 0.5  # a scan that would lose more is aligned whole
```

or `quickstart.py ... --dynamic-objects-topic /dynamic_objects`.

- **The message.** `header.stamp` is the stamp of the scan the detections were made
  from, `header.frame_id` any frame with TF (normally `map`). Each `Detection3D` gives
  an oriented box: `bbox.center` (position and orientation, usually a yaw) and
  `bbox.size` (full extents). With `dynamic_objects_min_score` above 0, a detection
  whose best `results[].hypothesis.score` is below it is dropped (one without results
  is kept).
- **Which detections a scan uses.** The array stamped nearest to the scan, within
  `dynamic_objects_max_age_sec` either way; the last 20 arrays are kept, so a detector
  a scan or two behind still matches.
- **Where the boxes go.** Boxes in the map frame (`global_frame_id`) are moved into the
  scan by the seed the scan is about to be aligned from (the predicted `map -> base`
  pose). A box is then only as well placed as the prediction: a seed 1 m off puts the
  box 1 m off the object, which the margin has to cover. Boxes in any other frame (the
  sensor's, `odom`) go through TF, from the detection's stamp to the scan's across
  `odom_frame_id` when the odometry seeds the scan, so a detection made in the sensor
  frame one scan earlier still lands on the object (up to its own motion).
- **Where it runs.** After the scan is cropped, deskewed and voxel-filtered, before the
  NDT initializer and every alignment attempt of the scan (retries from other seeds
  and the local reacquisition use the same reduced scan), and before the map-distance
  prefilter, which then works on what is left. The stale-reset replay keeps whole scans.
  Global localization does not use it.
- **The cap.** A scan that would lose more than `dynamic_objects_max_excluded_ratio` of
  its points, or keep fewer than `min_registration_points`, is aligned whole
  (`too_many_excluded`): a detector that boxes a wall, or boxes at a wrong pose, must not
  starve the alignment.
- **Status.** `/alignment_status` reports `dynamic_objects_status` (`applied`,
  `nothing_inside`, `no_boxes`, `no_detections`, `stale`, `no_transform`,
  `too_many_excluded`, `not_run`, `disabled`), `dynamic_objects_boxes`,
  `dynamic_objects_excluded_points` (removed when `applied`) and
  `dynamic_objects_age_sec` (scan stamp minus the detection's).
- **Builds without vision_msgs.** The package depends on `vision_msgs`; a build without
  it still works, and the node warns that the topic is ignored.

What it did on the Koide crowd with perfect and with degraded detections (drawn from the
simulator's own obstacle points) is in
[benchmark.md](benchmark.md#excluding-detected-objects-from-registration-2026-11-30).

## Limitations

- **Boxes only.** Obstacles are boxes or bodies made of boxes, with no material or
  intensity model. The added points copy the other fields (time, ring, intensity) of the
  nearest real point in azimuth.
- **No motion distortion.** Each obstacle is rendered at the scan's stamp, not at each
  point's time.
- **Flat ground without a map.** Without `--map` in the reference frame, people stand on
  a level plane under the first pose (slopes and stairs put them in the air or the
  ground). Obstacles are also not kept out of walls.
- **Odometry drift.** With `--reference-frame odom`, obstacles fixed in the world drift
  with the odometry.
- **No look-ahead online.** With TF, `parked` is refused and `crowd`, `crossing`,
  `traffic` and `pedestrians` place obstacles from the poses so far (above).
- **CPU.** The injector is Python. It took 24 ms per MID-360 scan at the median
  (69 ms at p95) with 100 people as boxes above. Expect more with
  `--person-shape human` or with 60k-point scans. A scan that is late is
  late for the localizer too. Play the bag slower (`--rate 0.5`) if `ms` in the log
  comes near your scan period.
- **One cloud topic.** Multi-LiDAR setups need one injector per cloud, with the same
  seed. They do not share obstacles.
