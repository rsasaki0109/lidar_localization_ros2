# A road vehicle on a small computer

One launch with the settings that save CPU and memory and that recover a lost pose, for a
vehicle with a prior map of a city. None of them are defaults: they were tried on two drives
in two cities, not on a vehicle.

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
- **An occupancy grid** of the same map for the search, made of what stands 2 to 5 m above the
  ground:

  ```bash
  ros2 run lidar_localization_ros2 generate_occupancy_map_from_pcd \
    --pcd /path/to/map.pcd --output-dir maps --map-name city \
    --obstacle-height-m 2.0 --max-obstacle-height-m 5.0 \
    --min-points-per-cell 1 --inflate-radius-m 0.2
  ```

  The launch compares it with the scan points from 2 m up (`g2_z_min_m`). For a grid made with
  the tool's defaults pass `g2_z_min_m:=0.5`.
- **The range the map covers.** Points past the map's edge fail the fitness checks at the right
  pose. If the map ends 80 m from the road, pass `scan_max_range:=60.0`, which limits the
  localizer and G2 alike. The default is 100 m; do not lower it where the map reaches farther
  ([measured](#measured)).
- **`base_link` on the ground.** Otherwise pass its height above the ground:
  `g2_registration_sensor_height_m:=1.8`.
- **The LiDAR's mounting pose**: `publish_lidar_tf:=false` if your robot description
  publishes it; the launch publishes a zero one otherwise.

Without a twist, or on a legged or indoor robot, start from
[Running on small computers](troubleshooting.md#running-on-small-computers) instead.

## If poses are missing

Compare `ros2 topic hz` of the points and of `/pcl_pose`. Large clouds (1.3 MB each on Boreas
below) get lost on the way under the default best-effort subscription. `cloud_reliable:=true` receives
them reliably. Use it only if the driver publishes reliably (`ros2 topic info -v`): from a
best-effort driver it receives nothing.

## Changing it

Every argument of `localization_safety_stack.launch.py` and of the launch files it includes
can be given and wins. For the localizer's parameters copy the parameter file and pass it as
`localization_param_dir:=`. `use_imu_preintegration` and `use_continuous_time_deskew` are off:
the replays below ran without them.

## Measured

On 4 cores of an x86 server, 2026-12-25 and 26, one run each.

### Istanbul

Autoware's public localization bag, 18.7 million map points. "Before" is `istanbul_gtsam_smoother.yaml` with the same recovery and
smoother settings, so the difference is only what saves CPU and memory: `/initial_map` off, a
new map crop every 20 m instead of 10 m, and the scan voxel at 1.0 instead of 0.2 m.

**Driving without a fault**, 100 s from each of 5 places, medians:

| | before | `vehicle_edge.yaml` |
| --- | --- | --- |
| CPU of the localizer at 10 Hz | 0.40 cores | 0.33 cores |
| its anonymous memory while driving | 586 MB | 302 MB |
| its peak resident memory (while loading the map) | 1208 MB | 923 MB |
| horizontal RMSE | 0.29 m | 0.29 m |

**After a wrong pose** (10-100 m and 0-90 deg off), at 18 places, with a vehicle that stops
when the gate says so. The last column adds what the launch sets now: the 2-5 m grid, 4
threads for G2's registration and the fitness limit
([below](#a-wrong-pose-along-the-road)).

| | before | `vehicle_edge.yaml` | the launch |
| --- | --- | --- | --- |
| moved again | 17 of 18 | 17 of 18 | 17 of 18 |
| after (median, at most) | 22.4 s, 31.0 s | 20.4 s, 32.4 s | 17.4 s, 26.5 s |
| gate open, pose more than 2 m off, later than 2 s after the wrong pose, 17 places | 0 s | 0 s | 0 s |

- With `scan_max_range:=60.0` only 13 of 18 moved again: this map reaches farther, and the
  distant points tell similar places apart.
- The 18th place, left out of the last row, has a doubtful reference: the pose was 4.9 m off it
  before the kidnap already.
- One vehicle stood until the end in all three: no search found its place.
- With `vehicle_edge.yaml` another one stopped again 50 s after it had moved on, in a stretch
  where the scans do not fit the map. Without a kidnap that stretch also cost some of the runs
  15-23 s of poses, with either parameter file.
- G2 needs its own memory: 681 MB while it waits, 1.1 GB at the peak (median; at most 1.6 GB).
  Plan for about 1 GB for both while driving and 2.6 GB at the peak.

### Boreas

The [Boreas dataset](https://www.boreas.utias.utoronto.ca/) (Burnett et al., 2023), Toronto:
all of `boreas-2021-09-02-11-42` (8.0 km, 17 minutes, a 128-beam LiDAR) on a map of
`boreas-2020-11-26-13-58`, nine months older, 20.9 million points up to 80 m from the road. The
speed comes from the wheel encoder and the yaw rate from the raw IMU. The scans were thinned to
0.25 m, 1.3 MB each. The settings are those of
Istanbul; only `scan_max_range:=60.0` was given for this map.

**Driving without a fault**, the whole drive:

| | 100 m, before this change | 60 m | 60 m, `cloud_reliable:=true` |
| --- | --- | --- | --- |
| scans with a pose, of 9967 | 6612 | 7754 | 9936 |
| gaps of more than 1.5 s | 14, up to 7.1 s | none | none |
| horizontal RMSE, max | 0.12 m, 0.47 m | 0.09 m, 0.41 m | 0.09 m, 0.41 m |
| CPU of the localizer | 1.50 cores | 1.05 cores | 1.38 cores |

The localizer peaked at 1.0 GB.

**After a wrong pose** (10-100 m and 0-90 deg off), at 12 places:

| | 100 m, before this change | 60 m, 2-5 m grid, 4 threads, fitness limit |
| --- | --- | --- |
| moving at the end | 2 of 12 | 11 of 12 |
| after (median, at most) | - | 41.1 s, 53.5 s |
| on the wrong pose, gate open, at most | - | 1.6 s, 21 m |

- Before, every map-wide search ran into the supervisor's 45 s.
- The one that stayed stopped: the search found two similar places and the supervisor refused to
  choose. A standing vehicle asks about the same scan every time, so it waits for an
  `/initialpose`. Without the fitness limit it stopped 13 m farther on, and recovered there.
- G2 peaked at 1.2 GB (median; at most 1.3 GB), measured without the fitness limit.

### A wrong pose along the road

The hardest wrong pose has the right heading and lies along the road: a street looks much the
same 10 m farther on, and up to 0.78 of the scan still fits the map. The share of points on the
map (`..._min_inlier_ratio: 0.5`) alone did not stop these vehicles in time.
`vehicle_edge.yaml` therefore also sets `health_localization_max_fitness` and `reinitialization_trigger_max_fitness` to 0.5:

| wrong pose along the road | places | ratio only | ratio and fitness |
| --- | --- | --- | --- |
| Boreas, 10 m: drove on it, median and at most | 10 | 69.7 s, 71.9 s (the end) | 1.5 s, 1.6 s |
| Istanbul, 10 m: drove on it, median and at most | 8 | 1.6 s, 12.4 s | 1.6 s, 1.7 s |
| Boreas, 6, 10 or 15 m, places not used to choose the value | 8 | not run | 1.5 s, 1.6 s |
| Istanbul, 6, 10 or 15 m, places not used to choose the value | 8 | not run | 1.6 s, 1.6 s |

- With the limit, over these and the random wrong poses above, the gate shut within 1.7 s at 63 of
  64 places, after at most 36 m. The 64th is the Istanbul place with the doubtful reference.
- 17 of the 18 Boreas vehicles stopped and moved again after 37 s (median; at most 55 s); one slid
  back to the right pose within a second. On Istanbul 15 of 16 moved again, after 18 s (at most
  30 s), and 14 were moving at the end. The one that did not got its pose back, 0.4 m off, but its
  thin scan (470 points) stayed just past both limits (0.48 of the points, fitness 0.61), so the
  gate stayed shut. With the ratio only it did not recover either.
- **More stops at the right pose**, computed from recorded drives without a wrong pose: 1 of 2 s in
  the 17 minutes of Boreas, and 78 s instead of 68 s in 24 minutes of Istanbul.
- 7 of the 30 Boreas vehicles stopped again after they had moved on, always because no cloud had
  arrived for a second (see [If poses are missing](#if-poses-are-missing)).
- The limit depends on the map and the sensor. At the right pose 99.9 % of the Boreas scans were
  below 0.19 and 95 % of the Istanbul ones below 0.45; wrong ones had a median of 1.65 on Boreas.
  Check `registration_fitness_score` on `/alignment_status` on your own drive.
- 1.6 s are still 20 to 35 m at city speed. Keep an independent obstacle stop.

**What this does not show**: how fast it is on a Jetson, with unthinned scans, or on steep hills (this
drive climbs 11 m). The CPU and the search times will be higher on smaller cores: the denser scans of
Boreas already take 3 to 4 times the CPU of Istanbul's thinned clouds.

## Building on the device

A compiler process takes up to 4 GB:
[Building on the Jetson](mid360_legged_jetson.md#building-on-the-jetson).
