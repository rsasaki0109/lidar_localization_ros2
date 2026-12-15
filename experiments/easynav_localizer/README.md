# EasyNav localizer plugin (`easynav_lidar_localization`)

`easynav_lidar_localization/LidarLocalizer` is an [EasyNav](https://github.com/EasyNavigation/EasyNavigation)
localizer plugin (base class `easynav::LocalizerMethodBase`). It runs this repository's
scan-to-map registration on a 3D point-cloud map.

EasyNav's own 3D localizer (`easynav_navmap_localizer`) is a particle filter on a Bonxai map.
This plugin adds scan matching against a PCD/PLY map, with the node's measurement gate
(NDT_OMP, GICP_OMP, PCL NDT or GICP). It also adds a global search for the initial pose
(3D-BBS).

It is an experiment: a separate ament package. It links `lidar_localization_core`
([docs/core.md](../../docs/core.md)) and calls its C API. Each scan runs the same flow as
`lidarloc_localize`.

## How it fits EasyNav

| EasyNav | The plugin |
| --- | --- |
| `update()` (non real time, `<plugin>.freq`) | The newest `PointPerception` is moved into the robot frame and goes through `lidarloc_localize`: the odometry seed, the registration, the measurement gate, and the retry from the last pose. An accepted scan moves `map -> odom`. |
| `update_rt()` (real time, `<plugin>.rt_freq`) | Between scans, `map -> odom` composed with the latest `odom -> footprint`. This is written to NavState `robot_pose`, and `map -> odom` is broadcast stamped `transform_tolerance` ahead. |
| `robot_pose` | `nav_msgs/Odometry` in the map frame, with child frame `robot_footprint_frame` (as EasyNav's AMCL writes it) or `base_frame`. The covariance is fixed (`pose_covariance_diagonal`). |
| Map | The plugin loads `map_path` itself: EasyNav has no point-cloud maps manager. The planner keeps its own map (costmap, NavMap, ...) from a maps manager. |
| Initial pose | Any of: `set_initial_pose` / `initial_pose_*`, `/initialpose` (map frame), `on_last_known_pose` after a reconfiguration, or the global search (`global_localization.enable`). |
| Frames | From `RTTFBuffer`'s TF info (`map`, `odom`, `base_footprint`); `base_frame` overrides the robot frame. |

It also publishes:
- `<node>/<plugin>/pose` (`PoseWithCovarianceStamped`), while that topic has a subscriber.
- `/alignment_status` (`DiagnosticArray`) for each scan, with the node's keys:
  `fitness_score`, `inlier_ratio`, `alignment_time_sec`, `registration_iterations`, and
  so on.

The parameter names follow the node's: `registration_method`, `ndt_resolution`,
`score_threshold`, `reject_above_score_threshold`, `enable_local_map_crop`,
`local_map_async_rebuild`, and so on. See
[config/lidar_localizer.example.yaml](config/lidar_localizer.example.yaml) for the full list.

### Global localization

While there is no pose, `global_localization.enable: true` searches the whole map for the
newest scan with `lidarloc_global_localize`. That is 3D-BBS, with each candidate refined
by the registration. The search runs on its own thread, so EasyNav's non-real-time cycle
keeps running.
- A failed search is retried on a newer scan after `global_localization.retry_interval_sec`.
- An `/initialpose` that arrives meanwhile wins.
- The pose found is anchored to the odometry at its scan's time, so the robot may move
  during the search.

## Build

The package sits inside the `lidar_localization_ros2` package directory, and colcon does
not look inside a package. Add it to a workspace with a symlink.

How it gets the core:
- When `lidar_localization_ros2` is installed with its exported core, the plugin links it.
- Otherwise it compiles the core from the repository's sources, through the symlink.

```bash
# ROS 2 Jazzy, EasyNav from apt
sudo apt install ros-jazzy-easynav ros-jazzy-easynav-sensors
cd ~/easynav_ws/src
git clone -b humble https://github.com/rsasaki0109/ndt_omp_ros2.git
ln -s /path/to/lidar_localization_ros2 lidar_localization_ros2
ln -s /path/to/lidar_localization_ros2/experiments/easynav_localizer easynav_lidar_localization
cd .. && colcon build --symlink-install --packages-up-to easynav_lidar_localization \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select easynav_lidar_localization && colcon test-result --verbose
```

Then point an EasyNav system at it (only the sensors and localizer sections are shown):

```yaml
localizer_node:
  ros__parameters:
    localizer_types: [lidarloc]
    lidarloc:
      plugin: easynav_lidar_localization/LidarLocalizer
      rt_freq: 50.0
      freq: 20.0
      map_path: /path/to/map.ply
      sensor: lidar      # the sensors_node sensor id (NavState key)
      ndt_num_threads: 2 # leave cores to EasyNav's threads (see below)
```

### Things to know in EasyNav

- **Thread count.** EasyNav runs all its nodes in one process, including a real-time
  thread. On 4 vCPUs, `ndt_num_threads: 4` together with the background crop rebuild
  oversubscribed the CPU: alignment p95 rose to 81 ms (max 276 ms) around each rebuild.
  `ndt_num_threads: 2` gave the node's timing (p95 10.4 ms). Leave about two cores free.
- **`local_map_async_rebuild: true` with the crop on large maps.** Synchronous, each
  rebuild on the 18.7 M point Istanbul map took two scans: one every 10 m of driving.
- **QoS.** EasyNav's sensors node subscribes RELIABLE. A best-effort publisher (a bag
  recorded from a sensor driver, many lidar drivers) reaches it with nothing, silently.
  `ros2 bag play` needs `--qos-profile-overrides-path` (see
  `tools/istanbul_easynav_replay.py`).
- **Odometry.** As with the node, scan matching at 10 m/s needs a motion seed. Without one
  (`use_odom: false`), the plugin and the node both lost track 35 s into Istanbul window A,
  when the car reached 9-10 m/s. On an EasyNav robot the seed is `odom -> base`.

## Validation

All runs on 2026-12-15: ROS 2 Jazzy, EasyNav 0.5.1 from apt, 4 vCPUs.

### Autoware Istanbul, node against plugin on the same inputs

The [Autoware Istanbul localization bag](https://docs.autoware.org/main/simulation-evaluation/components_evaluation/localization_evaluation/urban-environment-evaluation/)
is a car at up to 21 m/s, on grades. The windows are those of
[docs/benchmark.md](../../docs/benchmark.md#autoware-istanbul-vehicle-preset-replay).
Every run:
- starts from the GNSS pose at the window start;
- is scored against the bag's GNSS pose, with no alignment;
- uses the preset `param/istanbul_gtsam_smoother.yaml`, whose registration parameters are
  shared.

The bag has a twist but no odometry, so the two get the same motion in two forms:

- **Node**: `use_gtsam_smoother: false`, `use_twist_prediction: true` (each scan seeded
  from the twist).
- **Plugin**: through EasyNav's `system_main`. `tools/twist_to_odom.py` dead-reckons the
  same twist into `odom -> base_link`, as a robot's odometry would give it. Also
  `ndt_num_threads: 2` and `local_map_async_rebuild: true`.
- **Node, official preset** (GTSAM smoother): the reference. It reproduces the documented
  0.23 / 0.75 / 0.46 m.

| Window | | Poses/s | Horizontal RMSE m (range) | Median m | p95 m | z RMSE m | Align p95 ms |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| A: parked, then to 10 m/s (0-60 s) | node, twist | 8.93 | 0.461 (0.461-0.461) | 0.241 | 0.982 | 0.319 | 9.8 |
| | **plugin, odometry** | 8.92 | **0.460** (0.414-0.460) | 0.243 | 0.942 | 0.322 | 12.3 |
| | node, official | 8.93 | 0.233 | 0.191 | 0.393 | 0.375 | 10.2 |
| B: 6-10 % grades (2820-2970 s) | node, twist | 9.99 | 0.796 (0.796-0.796) | 0.447 | 1.672 | 0.563 | 10.6 |
| | **plugin, odometry** | 9.98 | **0.835** (0.835-0.835) | 0.449 | 1.880 | 0.561 | 11.6 |
| | node, official | 9.99 | 0.758 | 0.410 | 1.608 | 0.556 | 10.0 |
| C: up to 21 m/s (2300-2420 s) | node, twist | 9.99 | 0.479 (0.479-0.481) | 0.373 | 0.872 | 0.342 | 12.0 |
| | **plugin, odometry** | 9.98 | **0.473** (0.473-0.473) | 0.375 | 0.860 | 0.330 | 12.3 |
| | node, official | 9.99 | 0.457 | 0.352 | 0.835 | 0.331 | 12.8 |

The node and plugin rows are the median of three runs per column, with the range of the
three horizontal RMSEs; the official preset rows are one run.
- **Plugin against the node on the same inputs:** the plugin tracks as the node does.
  RMSE is equal on window A (0.460 against 0.461 m), 0.04 m higher on B and 0.006 m lower
  on C; medians agree within 3 mm.
- **Repeatability:** the node's runs are identical or within 2 mm. The plugin's are
  identical on B and C; on A one run of three scored 0.414 m and two 0.460 m (not investigated;
  probably which scans fall in which of EasyNav's update cycles).
- **Against the official preset:** the GTSAM smoother is still better on window A
  (0.23 m). The plugin has no smoother.

```bash
python3 experiments/easynav_localizer/tools/istanbul_easynav_replay.py --ws WS \
  --fixture /tmp/istanbul_fixture --bag "$ISTANBUL/localization_bag" \
  --map "$ISTANBUL/map/pointcloud_map.pcd" --start 0 --duration 60 --out /tmp/a_plugin \
  --odom-from-twist --set ndt_num_threads=2
# the node on the same inputs
python3 tools/benchmark/istanbul_replay.py --ws WS ... --start 0 --duration 60 \
  --out /tmp/a_node --set use_gtsam_smoother=false --set use_twist_prediction=true
```

### Global localization on Istanbul: not found

- **Default resolution:** with the voxel maps at their default 0.1 m leaf, the 18.7 M point
  map ran the machine out of memory.
- **At 0.5 m / 1.0 m:** building them took 78 s and the process peaked at 5 GB. The search
  then found no candidate in 10 s (the default timeout), nor in 60 s with a 60 m scan range.
  Each scan was Autoware's downsampled cloud of 600-1400 points.

That fits [docs/benchmark.md](../../docs/benchmark.md#global-initialization-on-a-1-km-square-map):
a full-map search on a 1 km map takes about 60 s there, and the node's quickstart searches
an occupancy grid near a prior instead. On maps of that size, give an initial pose (GNSS,
an operator, the last known pose).

### Tests

- `test/test_lidar_localizer.cpp` (gtest, 5 tests, all pass). The plugin is initialized on a
  lifecycle node as `LocalizerNode` does, and scans are put in NavState as `SensorsNode`
  does. The map is a synthetic 30 x 20 m hall.
  - It converges from a 0.5 m / 3 degree offset initial pose to within 2 cm.
  - It tracks 20 scans with odometry that reports 90% of the motion.
  - The global search finds the pose with no initial pose, in 0.5 s, within 5 cm and
    0.02 rad.
  - An `/initialpose` in the wrong frame is ignored.
- CI (`.github/workflows/main.yml`, job "EasyNav plugin (experiments, Jazzy)") installs
  EasyNav with rosdep, builds the plugin against `lidar_localization_ros2`'s exported core
  (the job fails if the plugin falls back to compiling the core from sources) and runs these
  tests on every pull request.
- A smoke test with `system_main`, on the synthetic hall at 0.2 m/s: pluginlib loads the
  plugin, the error is at most 0.6 cm over 328 poses, and `map -> odom` is on `/tf`.

A note from writing the tests: a synthetic map whose planes lie exactly on the NDT voxel
boundaries (integer coordinates, `ndt_resolution: 1.0`) gave a consistent ~5 cm bias. The
test map is offset by a fraction of a voxel.

## Not done yet

- **IMU, deskew, and the IMU/GTSAM smoothers.** EasyNav's `PointPerception` carries `PointXYZ`
  only (no per-point time or intensity), so deskew would need a perception plugin of its own.
- **Local re-acquisition, degeneracy remapping, and the agreement release.** These are in
  `lidarloc_tracking` but not exposed as parameters yet.
- **A pose covariance from the NDT Hessian.** The covariance is fixed for now
  ([docs/pose_covariance.md](../../docs/pose_covariance.md)).
- **Several lidars.** Only the newest point perception is used, with no fusion.
- **Humble.** Only Jazzy has been built and tested.

## Graduation

1. ~~`lidar_localization_ros2` exports `lidar_localization_core`.~~ Done: the plugin links
   it when it is installed.
2. ~~The comparison above with three runs per window.~~ Done. Still to do: a dataset
   closer to EasyNav's robots (indoor, wheel odometry).
3. Then it moves out of `experiments/` but stays in this repository, next to the core it
   links, and is listed as an external plugin for EasyNav. It is not upstreamed to
   `easynav_plugins` while the core C API is still changing, because a change there would
   then need two repositories updated together.
