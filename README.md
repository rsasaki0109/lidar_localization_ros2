<div align="center">

<h1>lidar_localization_ros2</h1>

<p><strong>Map-based 3D LiDAR localization for ROS 2 and Nav2.</strong></p>

<p>
  <a href="https://github.com/rsasaki0109/lidar_localization_ros2/actions/workflows/main.yml">
    <img alt="build" src="https://github.com/rsasaki0109/lidar_localization_ros2/actions/workflows/main.yml/badge.svg">
  </a>
  <img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS%202-Jazzy-2563eb">
  <img alt="ROS 2 Humble" src="https://img.shields.io/badge/ROS%202-Humble%20compatible-1f5b99">
  <img alt="ROS 2 Foxy" src="https://img.shields.io/badge/ROS%202-Foxy%20best--effort-64748b">
  <img alt="License BSD 2 Clause" src="https://img.shields.io/badge/license-BSD--2--Clause-6b46c1">
  <a href="https://github.com/sponsors/rsasaki0109"><img alt="Sponsor on GitHub" src="https://img.shields.io/badge/Sponsor-GitHub%20Sponsors-ea4aaa?logo=githubsponsors&logoColor=white"></a>
</p>

<img src="./images/readme/localization_koide_outdoor_hard_02b.gif" alt="Handheld outdoor run tracked on a prior point-cloud map; the estimate follows the ground truth for the whole run" width="720">

<p><em>Handheld Livox MID-360, ~390 m outdoors on a prior map, including stretches where the scans do not match the map and a section outside it. Each scan is matched to the map with NDT; RKO-LIO odometry predicts the motion between scans and carries the pose where matching fails. The error is 0.26 m RMSE for the whole run, in an offline replay started from the ground-truth pose (<a href="https://zenodo.org/records/10122133">Koide Hard Point Cloud Localization Dataset</a> <code>outdoor_hard_02b</code>, CC BY 4.0). <a href="./docs/readme-media.md">How this was made</a> · <a href="./docs/koide_gif_gallery.md">more runs</a></em></p>

<img src="./images/readme/global_localization_jeplo_long_stairs.gif" alt="A Unitree Go2 starts with no pose on a map from another recording; ranked candidates appear all over the map, the best one is accepted, the scan snaps onto the map and the robot is tracked out of the room and down the stairs" width="720">

<p><em>Global localization on a Unitree Go2 (upside-down Livox MID-360), started with no initial pose, on a map from a different recording: the map is built from the run <code>Long_Stairs</code>, the scans come from the run <code>Outdoor2</code>, recorded 1.5 h later along the same route (the room was not rearranged in between). The quickstart searches the whole map: each query returns 32 ranked places (circles sized by score) in 2.6 s, and the answer is accepted when two queries agree after the odometry motion. The first pose came 13.3 s into the run, 6.4 s after the first search, 0.01 m from the motion-capture ground truth. Tracking then follows the robot out of the capture room and down the long staircase, within 0.02 m (median) of the ground truth where it exists (the room). Offline replay at 1× (<a href="https://huggingface.co/datasets/ASIG-Lab/JEPLO-Dataset">JEPLO dataset</a>, GPL-3.0; this GIF is derived from it and shared under the same licence). <a href="./docs/readme-media.md#global-localization-on-a-go2">How this was made</a> · <a href="./docs/benchmark.md#cross-session-go2-jeplo">pairs with moved props, including failures</a></em></p>

</div>

Give it a point cloud map (`.pcd` or `.ply`) and a LiDAR stream; it publishes the
robot pose in the map. It finds the starting pose by itself, uses odometry and IMU when
you have them, and works standalone or as the localization source for Nav2.

## Where to start

| You want to | Go to |
| --- | --- |
| Localize your robot on a map you already have | [Install](#install), then [Quick start](#quick-start) |
| Check that a map (e.g. from SLAM) will hold localization along a route | [Map check](docs/map_check.md) |
| Run it on a Unitree Go2 or another MID-360 robot | [Go2 / MID-360 in five minutes](docs/go2_mid360_quickstart.md) |
| Navigate with Nav2 | [Nav2](#nav2) |
| Try it without a robot | [Run the public dataset](#try-it-without-a-robot) |
| See how accurate it is | [Benchmark](#benchmark) |
| Run it on a road vehicle with a small computer | [One launch for the edge](docs/edge_vehicle.md) |
| Fix a bringup that does not work | [Troubleshooting](docs/troubleshooting.md) |
| Operate it in the field: what each fault does and what to do | [Field operations runbook](docs/field_operations.md) |

## Install

ROS 2 Jazzy is the main target; Humble is supported. Foxy is end-of-life and supported
on a best-effort basis: CI builds and tests it, and its differences are listed in the
[changelog](CHANGELOG.md) under Unreleased.

All of them build from `main`. The old `foxy`, `humble` and `jazzy` branches are no
longer kept; their last commits are the tags `archive/foxy`, `archive/humble` and
`archive/jazzy`. ROS 2 Dashing, which `main` does not support, has the frozen
`dashing` branch.

```bash
mkdir -p ~/lidarloc_ws/src
cd ~/lidarloc_ws/src
git clone https://github.com/rsasaki0109/lidar_localization_ros2.git
cd lidar_localization_ros2
scripts/bootstrap_colcon_workspace.sh --build
source ~/lidarloc_ws/install/setup.bash
```

This builds [ndt_omp_ros2](https://github.com/rsasaki0109/ndt_omp_ros2) and this
package, about 30 minutes on an 8-core machine.
[small_gicp](https://github.com/koide3/small_gicp) is optional (`SMALL_GICP` and
`SMALL_VGICP` backends): on Jazzy, `sudo apt install ros-jazzy-small-gicp-vendor`
before building is enough. For Humble, a manual or no-sudo build, see
[local build](docs/local_build.md).

No ROS install? Build the [Docker image](docs/docker.md) and check it in one command:

```bash
docker build -f docker/Dockerfile -t lidar_localization_ros2 .
docker run --rm lidar_localization_ros2 /ws/src/lidar_localization_ros2/docker/smoke_status.sh
```

## Quick start

1. Start the LiDAR driver, and odometry if you have it.
2. Run quickstart with your map:

   ```bash
   ros2 run lidar_localization_ros2 quickstart.py --map /absolute/path/to/map.pcd
   ```

3. Check that it is tracking:

   ```bash
   ros2 run lidar_localization_ros2 check_lidar_localization_bringup.py --profile standalone
   ```

Quickstart finds the cloud and IMU topics, `/clock`, an `odom -> base` TF and the
LiDAR frame, and prints what it picked on its `Discovery:` line. Then it starts the
localizer and RViz. On the first run it searches the whole map for the robot; next time
it restores the pose saved for the same map. If the search finds no safe match, it asks
you for **2D Pose Estimate** in RViz (press **P**, click the robot, drag along its
heading) instead of guessing.

While it runs, the terminal prints one line whenever tracking starts, weakens, is lost
or comes back, with what to do about it, and RViz shows the same status above the
robot:

```text
[localization_status]: Tracking.
[localization_status]: Tracking lost: no scan has matched the map for 4 s. If it does not recover, set 2D Pose Estimate in RViz.
```

What each line means: [reading the status line](docs/troubleshooting.md#reading-the-status-line).

Useful options:

- `--dry-run` shows what it would start, without starting it.
- `--profile mid360` uses the Livox MID-360 preset.
- With an odometry TF (odometry prediction on), the window guard, 1.5 m candidate
  suppression and near-alias startup rule are on by default, under any profile
  ([defaults with odometry prediction](docs/quickstart.md#defaults-with-odometry-prediction)).
- `--initial-pose X Y Z QX QY QZ QW` skips the search when you know the pose.
- `--no-rviz` for a headless robot; `--no-status` turns the status line off.
- `--help` lists the bringup options; `--help-all` adds the tuning ones.

**Map from [lidar_slam_ros2](https://github.com/rsasaki0109/lidar_slam_ros2) with a
MID-360?** Start its odometry first:

```bash
ros2 launch lidarslam rko_lio_odometry.launch.py
ros2 run lidar_localization_ros2 quickstart.py --map /path/to/output/my_map/map.pcd
```

More: [quickstart and automatic initialization](docs/quickstart.md),
[repeat-route site setup](docs/site_setup.md), [runtime details](docs/runtime.md).

## Nav2

```bash
ros2 launch lidar_localization_ros2 nav2_navigation.launch.py \
  map_yaml:=/absolute/path/to/map.yaml
```

Nav2 also needs a 2D occupancy map and an `odom -> base_link` source. In this mode the
localizer publishes `map -> odom`.

## Launch files

Quickstart covers most setups. To launch directly:

| Launch file | Use |
| --- | --- |
| `nav2_lidar_localization.launch.py` | Localization only |
| `nav2_navigation.launch.py` | Localization plus the Nav2 stack |
| `mid360_legged_localization.launch.py` | Livox MID-360 on a legged robot |
| `lidar_localization.launch.py` | Base launch with every argument exposed |

```bash
ros2 launch lidar_localization_ros2 mid360_legged_localization.launch.py \
  map_path:=/absolute/path/to/map.pcd \
  cloud_topic:=/livox/points imu_topic:=/livox/imu
```

## How it works

Startup finds a first pose; then every scan is matched against the map near the
predicted pose. When matching keeps failing, recovery searches the map again.

```mermaid
flowchart LR
    start(["quickstart.py --map"]) --> explicit{"--initial-pose?"}
    explicit -- yes --> verify
    explicit -- no --> saved{"pose saved for<br/>this map?"}
    saved -- yes --> verify["verify against<br/>the next scans"]
    saved -- "no / fails" --> search["global search<br/>2D candidates + NDT score"]
    search -- "two views agree" --> verify
    search -- ambiguous --> operator["ask for<br/>2D Pose Estimate"]
    operator --> verify
    verify -- ok --> tracking(["tracking"])
    tracking -- "reinitialization request<br/>or odometry dropout" --> recovery["recovery: query the<br/>global search, guarded reset"]
    recovery --> verify
```

Each scan:

```mermaid
flowchart TD
    odom[/"optional: external odometry<br/>e.g. RKO-LIO from lidar_slam_ros2,<br/>wheel or leg odometry"/]
    scan["LiDAR scan"] --> prep["range crop, voxel filter,<br/>deskew"]
    prep --> seed["seed pose: last pose,<br/>moved by odometry or IMU if given"]
    seed --> reg["NDT or GICP against the map<br/>cropped around the seed"]
    reg --> gate{"converged, score under<br/>threshold, guards pass?"}
    gate -- yes --> pub["publish pose and TF,<br/>/alignment_status OK"]
    gate -- no --> bridge["keep the predicted pose<br/>(odometry bridge)"]
    bridge -- "rejected for long" --> reinit["/reinitialization_requested"]
    odom -. "odom -> base TF" .-> seed
    odom -. "carries the pose" .-> bridge
```

Map matching is always NDT (default) or GICP. External odometry is optional: it only
predicts the motion between scans and carries the pose where scans do not match the
map. It helps with fast or handheld motion; quickstart uses it when it sees an
`odom -> base` TF.

`/alignment_status` reports each step, and quickstart's status line turns it into
Tracking / Weak / Odometry only / Lost. Details: [global localization](docs/global_localization.md),
[initialization order](docs/quickstart.md#initialization-order),
[runtime](docs/runtime.md), [reading the status line](docs/troubleshooting.md#reading-the-status-line).

## Topics and frames

Default frames are `map`, `odom` and `base_link`.

| | Topics |
| --- | --- |
| Inputs | `/cloud`, `/initialpose` (in `map`), `/odom`, `/imu`, `/map_switch` |
| Outputs | `/pcl_pose`, `/path`, `/alignment_status`, `/reinitialization_requested` |
| Status (quickstart) | `/localization_status/status` (JSON), `/localization_status/marker` (RViz label) |

- `/initialpose` is subscribed to with reliable QoS, so its publisher must be reliable too (the default).
- Standalone mode publishes `map -> base_link`.
- Nav2 mode publishes `map -> odom` and needs an external `odom -> base_link`.
- `use_odom: true` reads `/odom`; it does not publish odometry TF.
- `publish_tf: false` turns off every TF the localizer broadcasts; use it when another
  node (for example `robot_localization` fusing `/pcl_pose`) owns `map -> odom`.
- Each static LiDAR and IMU transform must have exactly one publisher.

All topic names can be changed. See the [frame contract](docs/frame_contract.md).

`/map_switch` (`std_msgs/String` holding a `.pcd` or `.ply` path) replaces the map at
runtime and keeps the current pose; a map that fails to load leaves the current one.
If the new map has a different origin, publish `/initialpose` right after the switch.
The global localization node keeps the map it was started with.

## Benchmark

Public datasets replayed through the same commands as above (odometry plus
`quickstart.py --map`). Each run starts with no initial pose, so the localizer has to
find the robot itself. Errors are measured in the map frame with no trajectory
alignment, so a wrong start shows up as error.

| Dataset | Runs | Started correctly | Median error | p95 error |
| --- | --- | --- | --- | --- |
| Koide outdoor, handheld MID-360 (4 sequences) | 12 | 12 | 0.08-0.12 m | 0.21-0.91 m |
| Koide outdoor kidnap (sensor carried elsewhere) | 6 | 6 | 0.04-0.12 m | 15.9-60.5 m |
| JEPLO, Unitree Go2, lidar_slam_ros2 map (4 sequences) | 12 | 12 | 0.03 m | 0.09-0.13 m |
| JEPLO, Go2 on wide maps, [low-sensor settings](docs/go2_mid360_quickstart.md#large-maps) (7 sequences) | 18 | 18 | 0.02-0.03 m | - |

Measured 2026-10-06 and 2026-10-11 on Jazzy at 1x. Ranges are over sequences.

What this does not cover:

- In the kidnap runs the error is large while the sensor is carried, until recovery.
- On wide Go2 maps, the default search can stay ambiguous and ask for a manual pose
  (Outdoor1). The low-sensor settings started every run in the table correctly; in six
  later replays, one Outdoor2 run stayed ambiguous and asked for a manual pose.
- No long multi-hour runs and no physical-hardware validation.

Per-sequence tables, how to rerun, and dataset links: [docs/benchmark.md](docs/benchmark.md).

## Try it without a robot

Build this package and `rko_lio` from
[lidar_slam_ros2](https://github.com/rsasaki0109/lidar_slam_ros2), then:

```bash
ros2 run lidar_localization_ros2 run_koide_public_bag.py --download
```

It downloads the Koide data, runs odometry and localization, and reports the error
against the ground truth. Playback takes about five minutes. Data is cached in
`./koide-data` and results go to `./koide-run-*`. See the
[public-bag guide](docs/koide-online-replay.md).

## Documentation

Using it:

- [Quickstart and automatic initialization](docs/quickstart.md)
- [Docker](docs/docker.md): build, smoke test, and running on your data
- [Go2 / MID-360 in five minutes](docs/go2_mid360_quickstart.md) and [MID-360 bringup](docs/mid360_legged_jetson.md)
- [Repeat-route site setup](docs/site_setup.md)
- [Runtime details](docs/runtime.md): parameter precedence, deskew, lifecycle
- [Without ROS 2](docs/core.md): the registration as a library (`lidar_localization_core`) with a C API, for simulators and offline tools
- [Frames](docs/frame_contract.md) and [troubleshooting](docs/troubleshooting.md)
- [Map alignment](docs/map_alignment.md): map frame and pose offsets
- [Map check](docs/map_check.md): whether a map holds the localizer along a route, and where it does not
- [Dynamic obstacles](docs/dynamic_obstacles.md): stress-test your localization with synthetic people and vehicles in your own bag
- [Moving-object detection](docs/perception.md): detect moving objects by comparing scans with the map at the localizer's pose, and score it against the simulator's people
- [Safety gate](docs/runtime.md#stopping-the-robot-when-localization-fails): forward velocity commands only while the localizer's health watchdog is good, zero velocity otherwise (lost, LiDAR stopped, localizer dead); `localization_safety_stack.launch.py` starts it with the localizer (and, with `auto_reinit:=true`, the automatic reinitialization)
- [Field operations runbook](docs/field_operations.md): per fault (LiDAR stopped, tracking lost, localizer hung or dead, clock jump, ...), what the watchdog, the gate and the supervisor do and what the operator does
- [Map change detection](docs/perception.md#where-the-map-no-longer-matches-map_change_detectorpy): find where structure was added to or removed from the place since the map was built, as regions, markers and a JSON report

How it works:

- [Global localization](docs/global_localization.md)
- [IMU and deskew](docs/imu_estimation.md) and [pose covariance](docs/pose_covariance.md)

Results:

- [Benchmark](docs/benchmark.md) and [validated scope](docs/v1_status.md)
- [Koide demo gallery](docs/koide_gif_gallery.md)
- [Release notes](CHANGELOG.md)
- [Development notes](docs/dev/README.md): plans, roadmaps, experiment records

## License

BSD 2-Clause. `third_party/bbs3d` (part of [3D-BBS](https://github.com/KOKIAOKI/3d_bbs), used by the
opt-in 3D global search `global_search_engine: bbs3d`) is MIT; its licence is kept there.
