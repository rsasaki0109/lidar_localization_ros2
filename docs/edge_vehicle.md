# A road vehicle on a small computer

One launch with the settings that save CPU and memory and that recover a lost pose, for a
vehicle with a prior map of a city. None of them are defaults, because each was tried on
one drive only.

```bash
ros2 launch lidar_localization_ros2 vehicle_edge.launch.py \
  map_path:=/path/to/map.pcd occupancy_yaml:=/path/to/occupancy.yaml \
  cloud_topic:=/points twist_topic:=/twist \
  cmd_vel_in:=/cmd_vel_nav cmd_vel_out:=/cmd_vel
```

It starts the localizer with [`param/vehicle_edge.yaml`](../param/vehicle_edge.yaml), the
map search (G2), the supervisor that resets a lost pose, and the
[safety gate](runtime.md#stopping-the-robot-when-localization-fails) for the velocity
commands. Then give the initial pose on `/initialpose` (RViz: "2D Pose Estimate").

## What it needs

- **A twist** (`geometry_msgs/TwistWithCovarianceStamped`) with speed and yaw rate. It seeds
  every scan and the smoother.
- **An occupancy grid** of the same map for the search:
  [how to build it](troubleshooting.md#symptom-tracking-does-not-recover-after-leaving-the-map-with-external-odometry).
- **`base_link` on the ground.** Otherwise pass its height above the ground:
  `g2_registration_sensor_height_m:=1.8`.
- **The LiDAR's mounting pose**: `publish_lidar_tf:=false` if your robot description
  publishes it; the launch publishes a zero one otherwise.

Without a twist, or on a legged or indoor robot, start from
[Running on small computers](troubleshooting.md#running-on-small-computers) instead.

## Changing it

Every argument of `localization_safety_stack.launch.py` and of the launch files it includes
can be given and wins. For the localizer's parameters copy the parameter file and pass it as
`localization_param_dir:=`. `use_imu_preintegration` and `use_continuous_time_deskew` are off:
the replays below ran without them.

## Measured

Autoware's public Istanbul localization bag, 18.7 million map points, on 4 cores of an x86
server, 2026-12-25. "Before" is `istanbul_gtsam_smoother.yaml` with the same recovery and
smoother settings, so the difference is only what saves CPU and memory: `/initial_map` off, a
new map crop every 20 m instead of 10 m, and the scan voxel at 1.0 instead of 0.2 m.

**Driving without a fault**, 100 s from each of 5 places, medians of one run each:

| | before | `vehicle_edge.yaml` |
| --- | --- | --- |
| CPU of the localizer at 10 Hz | 0.40 cores | 0.33 cores |
| its anonymous memory while driving | 586 MB | 302 MB |
| its peak resident memory (while loading the map) | 1208 MB | 923 MB |
| horizontal RMSE | 0.29 m | 0.29 m |

**After a wrong pose** (10-100 m and 0-90 deg off), at 18 places, with a vehicle that stops
when the gate says so, one run each:

| | before | `vehicle_edge.yaml` |
| --- | --- | --- |
| moved again | 17 of 18 | 17 of 18 |
| after (median, at most) | 22.4 s, 31.0 s | 20.4 s, 32.4 s |
| gate open, pose more than 2 m off, 17 places | 0 s | 0 s |

- The difference in time is within what one run varies.
- The 18th place, left out of the last row, has a doubtful reference: the pose was 4.9 m off it
  before the kidnap already.
- One vehicle stood until the end in both: no search found its place.
- With `vehicle_edge.yaml` another one stopped again 50 s after it had moved on, in a stretch
  where the scans do not fit the map. Without a kidnap that stretch also cost some of the runs
  15-23 s of poses, with either parameter file.
- G2 needs its own memory: 681 MB while it waits, 1.1 GB at the peak (median; at most 1.4 GB).
  Plan for about 1 GB for both while driving and 2.3 GB at the peak.

**What this does not show**: how fast it is on a Jetson, a raw LiDAR scan (these were thinned
already), another vehicle or another city. The CPU and the search times will be higher on
smaller cores.

## Building on the device

A compiler process takes up to 4 GB:
[Building on the Jetson](mid360_legged_jetson.md#building-on-the-jetson).
