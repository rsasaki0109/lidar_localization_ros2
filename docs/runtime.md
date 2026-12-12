# Runtime Details

Behavior that matters once the localizer runs, moved out of the README.

## Parameter precedence

With `lidar_localization.launch.py` and `mid360_legged_localization.launch.py`, the
parameter YAML (`localization_param_dir:=...`) is the source of truth. Frame, IMU,
deskew, map and initial-pose launch arguments override it only when you pass them.
The static TF publishers use the same resolved `base_frame_id` as the node.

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
| `cloud input` | scans arrive | mean stamp latency above `health_max_scan_latency_sec` (or ahead of the clock by as much): `use_sim_time` off with a bag, an unsynchronized sensor clock | no scan after `health_cloud_timeout_sec`, or none for that long after some arrived |
| `imu input`, `odom input`, `twist input` | arriving, or `not used` by the configuration; an IMU never received (IMU preintegration is on by default and runs without one) | odom or twist configured but never received | received, then none for `health_imu_timeout_sec` / `health_odom_timeout_sec` |
| `odom tf` (with `use_odom_tf_prediction`) | every scan of the last second had an `odom -> base` TF | some scans had none, or none ever had | the TF existed before and no scan of the last second had it |
| `processing` | | mean scan processing above `scan_period` (scans are dropped) | a scan callback has run longer than `health_processing_stuck_sec` (stuck) |
| `time` | | out-of-order or duplicate scans were dropped (10 s) | the ROS clock or the scan stamps jumped back (10 s): a restarted or looped bag, a rebooted sensor |
| `localization` | tracking | waiting for an initial pose; no accepted scan for `health_localization_warn_sec`; the latest alignment status is WARN | no map; no accepted scan for `health_localization_error_sec`; the latest alignment status is ERROR |

Each task carries its numbers (rates, ages, counts, processing mean/max) as
key/values. The node logs one line per level change of a task
(`health [imu input]: IMU message stopped: none for 1.2 s`, then `recovered`), and the
quickstart status line prints the same for the inputs, odometry TF, processing and
time tasks.

The time without an accepted scan counts from the first scan, so a pose set before the
LiDAR starts does not read as lost (`cloud input` reports the missing scans then).
A stream that never arrived is a configuration question (WARN for an odometry input
you turned on, OK for the IMU); one that arrived and stopped is a fault (ERROR). The ages use the steady clock, so a
paused `/clock` does not hide a dead sensor.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `health_diagnostics_period_sec` | 1.0 | evaluation and publish period; 0 turns the watchdog off |
| `health_diagnostics_topic` | `/diagnostics` | output topic |
| `health_cloud_timeout_sec` | 1.0 | cloud silence that is an ERROR |
| `health_imu_timeout_sec` | 0.5 | IMU silence that is an ERROR |
| `health_odom_timeout_sec` | 1.0 | odom / twist silence that is an ERROR |
| `health_processing_stuck_sec` | 5.0 | a running scan callback this long is stuck; 0 = off |
| `health_localization_warn_sec` | 2.0 | no accepted scan this long is a WARN; 0 = off |
| `health_localization_error_sec` | 5.0 | no accepted scan this long is an ERROR; 0 = off. With external odometry bridging long rejections, raise it |
| `health_max_scan_latency_sec` | 1.0 | mean scan stamp latency that is a WARN; 0 = off |

The watchdog only reports: it never changes what the localizer accepts.
`check_lidar_localization_bringup.py` and `check_mid360_legged_bringup.py` read it and
fail on an ERROR task (docs/troubleshooting.md, the bringup check).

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

## `/path` history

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
