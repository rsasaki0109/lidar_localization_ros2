# EasyNav localizer plugin (`easynav_lidar_localization`)

An [EasyNav](https://github.com/EasyNavigation/EasyNavigation) localizer plugin that runs this
repository's scan-to-map registration on a 3D point-cloud map:
`easynav_lidar_localization/LidarLocalizer` (base class `easynav::LocalizerMethodBase`).

EasyNav's own 3D localizer (`easynav_navmap_localizer`) is a particle filter on a Bonxai map.
This plugin adds scan matching (NDT_OMP, GICP_OMP, PCL NDT or GICP) against a PCD/PLY map,
with the node's measurement gate.

It is an experiment: a separate ament package that changes nothing in `lidar_localization_ros2`.
It compiles `lidar_localization_core` ([docs/core.md](../../docs/core.md)) from this repository's
sources and calls its C API, the same per-scan flow as `lidarloc_localize`.

## How it fits EasyNav

| EasyNav | The plugin |
| --- | --- |
| `update()` (non real time, `<plugin>.freq`) | The newest `PointPerception`, in the footprint frame, goes through `lidarloc_localize`: the odometry seed, the registration, the measurement gate, and the retry from the last pose. An accepted scan moves `map -> odom`. |
| `update_rt()` (real time, `<plugin>.rt_freq`) | Between scans, `map -> odom` composed with the latest `odom -> footprint`. This goes to NavState `robot_pose`, and `map -> odom` is broadcast stamped `transform_tolerance` ahead. |
| `robot_pose` | `nav_msgs/Odometry` in the map frame, child frame `robot_footprint_frame` (as EasyNav's AMCL writes it), with a fixed covariance (`pose_covariance_diagonal`). |
| Map | The plugin loads `map_path` itself: EasyNav has no point-cloud maps manager. The planner keeps its own map (costmap, NavMap, ...) from a maps manager. |
| Initial pose | `set_initial_pose` / `initial_pose_*` parameters, `/initialpose` (map frame), or `on_last_known_pose` after a reconfiguration. |
| Frames | From `RTTFBuffer`'s TF info (`map`, `odom`, `base_footprint`); `base_frame` overrides the robot frame. |

It also publishes `<node>/<plugin>/pose` (`PoseWithCovarianceStamped`), only while that topic
has a subscriber.

The parameter names follow the node's: `registration_method`, `ndt_resolution`,
`score_threshold`, `enable_seed_correction_guard`, and so on. See
[config/lidar_localizer.example.yaml](config/lidar_localizer.example.yaml) for the full list.

## Build

The package sits inside the `lidar_localization_ros2` package directory, and colcon does not
look inside a package. Add it to a workspace with a symlink instead. Its CMake finds the core
sources through the symlink.

```bash
# ROS 2 Jazzy, EasyNav from apt
sudo apt install ros-jazzy-easynav ros-jazzy-easynav-sensors
cd ~/easynav_ws/src
git clone -b humble https://github.com/rsasaki0109/ndt_omp_ros2.git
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
      freq: 10.0
      map_path: /path/to/map.ply
      sensor: lidar      # the sensors_node sensor id (NavState key)
```

## Validation (2026-12-15, Jazzy, EasyNav 0.5.1 from apt)

- Build: the package builds with `-Wall` and no warnings.
- `test/test_lidar_localizer.cpp` (gtest, 4 tests, all pass, 3 runs out of 3). The plugin is
  initialized on a lifecycle node as `LocalizerNode` does, and scans are put in NavState as
  `SensorsNode` does. The map is a synthetic hall.
  - Converges from a 0.5 m / 3 degree offset initial pose to within 2 cm and 0.01 rad, with no
    odometry.
  - Tracks 20 scans with odometry that reports 90% of the motion. Every scan is accepted, and
    the result is within 2 cm. `update_rt` composes `map -> odom` with the odometry.
  - An initial pose on `/initialpose` in the wrong frame is ignored.
- Smoke test with EasyNav's own `system_main`:
  - Setup: a PointCloud2 publisher, a static TF and moving odometry at 0.2 m/s on the
    synthetic hall map.
  - pluginlib loads `easynav_lidar_localization/LidarLocalizer` and the localizer node
    activates.
  - The error against ground truth is at most 0.6 cm over 328 poses.
  - `map -> odom` is published on `/tf`.
- Not done: a replay of a real dataset. No public dataset is in this environment, so the
  shared fixture/rubric comparison against the node is still open.

A note from writing the tests: a synthetic map whose planes lie exactly on the NDT voxel
boundaries (integer coordinates, `ndt_resolution: 1.0`) gives a consistent ~5 cm bias. The
test map is offset by a fraction of a voxel for that reason.

## Not in this MVP

- **Global localization (G2/BBS).** An initial pose is required. `lidarloc_global_localize`
  is in the core and would be the next step.
- **IMU, deskew, and the IMU/GTSAM smoothers.** EasyNav's `PointPerception` carries
  `PointXYZ` only (no per-point time or intensity), so deskew would need a perception
  plugin of its own.
- **Local re-acquisition, degeneracy remapping, the agreement release and the other gate
  options of `lidarloc_tracking`.** Only the parameters above are exposed so far.
- **A pose covariance from the NDT Hessian.** The covariance is fixed for now
  ([docs/pose_covariance.md](../../docs/pose_covariance.md)).
- **Several lidars.** Only the newest point perception is used, with no fusion.
- **Humble.** Only Jazzy has been built and tested.

## Graduation

To move it out of `experiments/`:

1. `lidar_localization_ros2` installs and exports `lidar_localization_core`, so the plugin
   links the core instead of compiling its sources.
2. The plugin wins the shared fixture/rubric comparison on a public dataset against the
   node with the same parameters.
3. Then it goes either into its own repository or upstream to `easynav_plugins`.
