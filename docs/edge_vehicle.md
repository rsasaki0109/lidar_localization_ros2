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
best-effort driver it receives nothing. With another launch set the parameter
`qos_overrides./<cloud topic>.subscription.reliability: reliable` of the localizer instead
(on Foxy `cloud_reliable_qos: true`).

`/diagnostics` tells: above 20 % `cloud input` is a WARN, `about 53 % of the scans are missing`
([`health_max_missing_scan_ratio`](runtime.md#runtime-health-watchdog-diagnostics)).

With large clouds try it before you rely on the recovery. The safety gate stops the vehicle when no
cloud has arrived for a second. In a Boreas replay on a slower machine, vehicles that had their pose
back within 0.1 m stood until the end for that reason alone: 1 of 2 clouds got lost.

## Changing it

Every argument of `localization_safety_stack.launch.py` and of the launch files it includes
can be given and wins. For the localizer's parameters copy the parameter file and pass it as
`localization_param_dir:=`. `use_imu_preintegration` and `use_continuous_time_deskew` are off:
the replays below ran without them.

## Measured

On 4 cores of an x86 server, 2026-12-25 to 27, one run each.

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
threads for G2's registration, the fitness limit
([below](#a-wrong-pose-along-the-road)), and the finer search
([below](#a-search-that-finds-more-places)).

| | before | `vehicle_edge.yaml` | the launch |
| --- | --- | --- | --- |
| moved again | 17 of 18 | 17 of 18 | 17 of 18 |
| after (median, at most) | 22.4 s, 31.0 s | 20.4 s, 32.4 s | 23.0 s, 65.0 s |
| gate open, pose more than 2 m off, later than 2 s after the wrong pose, 17 places | 0 s | 0 s | 0 s |

- With `scan_max_range:=60.0` only 13 of 18 moved again: this map reaches farther, and the
  distant points tell similar places apart.
- The 18th place, left out of the last row, has a wrong reference. From about 2580 to 2650 s of the bag
  the GNSS reference leaves the map, by up to 4.9 m (and 2 m in height). Registered from every 1.5 m
  around the reference, each scan fits the map at one place only, 0.5-0.6 of its points within 0.3 m (at most
  0.2 near the reference), and that place moves away and back again smoothly; outside the stretch
  it is within 0.5 m of the reference. Against the corrected reference, in replays of 1.16.1 and after it, the
  pose was within 0.5 m once recovered and the gate was open at a wrong one for 1.6 s only.
- One vehicle stood until the end in all three: no search found its place.
- The last column is slower because of the finer search and a slower machine. With 10 deg steps the
  same vehicles moved again after 17.4 s (median; at most 26.5 s).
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

| | 100 m, before this change | 60 m, 2-5 m grid, 4 threads, fitness limit | and the finer search, `cloud_reliable:=true` |
| --- | --- | --- | --- |
| moving at the end | 2 of 12 | 11 of 12 | 12 of 12 |
| after (median, at most) | - | 41.1 s, 53.5 s | 42.2 s, 61.1 s |
| on the wrong pose, gate open, at most | - | 1.6 s, 21 m | 2.2 s, 21 m |

- Before, every map-wide search ran into the supervisor's 45 s.
- The one that stayed stopped: its place was not among the answers at all, and the best of them was
  1.2 km away. The supervisor refused it. A standing vehicle asks about the same scan every time, so
  it waited for an `/initialpose`. The [finer search](#a-search-that-finds-more-places) finds it.
- G2 peaked at 1.2 GB (median; at most 1.3 GB), measured without the fitness limit and
  the finer search.

### A search that finds more places

The launch searches the map in 5 deg steps of the heading (`g2_angular_resolution_deg`; the default is
10), and if no answer names a place, once more within 40 m of the last trusted pose
(`g2_near_search_retry_radius_m`). Tried with a vehicle that obeys the gate, on the places above and
below and on 10 new ones in Boreas and 8 in Istanbul:

| | Boreas, 10 deg and 40 m | Boreas, 5 deg and 40 m | Istanbul, 5 deg and 40 m |
| --- | --- | --- | --- |
| moving at the end, 72 s after the wrong pose | 35 of 40 | 39 of 40 | 39 of 41 |
| moved again after (median, at most) | 47.5 s, 71.5 s | 42.2 s, 69.1 s | 23.9 s, 65.0 s |
| resets to a wrong place | 0 | 0 | 0 |

- **Not every Boreas vehicle had got the wrong pose**, which was only noticed later: in 3 of the 40 replays
  with 10 deg and 4 of those with 5 deg the localizer never received it, as `/initialpose` was subscribed
  to with best effort then. Without them 32 of 37 and 35 of 36 were moving at the end.
- **5 deg steps** put the right place first in 27 of 35 map-wide answers on Boreas, instead of 16 of 40.
  With 10 deg steps one vehicle's right answer (fitness 0.07) was refused because the next one was too
  close (0.13); with 5 deg steps the next one was at 0.81. The others that were not moving had the right
  pose, but the record ended before the check was over, as for the one with 5 deg steps.
- **They cost time where the search is quick anyway**: on Istanbul the same vehicles moved again 4.5 to
  7.6 s later (median). To go back pass `g2_angular_resolution_deg:=10.0`.
- **The 40 m search** ran for 1 of the 40 Boreas and 1 of the 41 Istanbul vehicles. The Boreas one had
  stayed stopped before and moved again after 51 s; the Istanbul one stayed stopped. It needs a trusted pose
  that is less than 40 m off.
- The differences on Boreas are few vehicles in single runs. The two values were chosen on scans of 30
  of the 40 Boreas and 34 of the 41 Istanbul places; at the 10 new Boreas ones 10 were moving with
  5 deg steps, 8 with 10 deg, with or without the 40 m search, which never ran there.
- On Boreas the clouds were received reliably on the whole way. Then no vehicle stopped again after it
  had moved on.
- A 42nd place in Istanbul is left out: the reference that gives the start pose lies 5 to 6 m above the
  map there, so the localizer never started. The vehicle stood.

### A shorter check while the vehicle stands

A reset only opens the gate after a second answer agrees with it. The launch
(`supervisor_light_cross_check`; off elsewhere) does not search the whole map again for it if the
vehicle has stood since the scan of the first answer: it registers that answer's candidates with the
newest scan. 10 of the places above in Boreas and 10 in Istanbul were run again with it, 10 of
them also without it, right after; 6 of those stopped and moved again both ways:

| wrong pose at the same place | full second search | short check |
| --- | --- | --- |
| Boreas, 3 places: moved again after | 48.5, 55.0, 60.5 s | 40.1, 46.0, 48.0 s |
| Istanbul, 3 places: moved again after | 18.1, 28.0, 28.4 s | 15.6, 20.9, 21.5 s |
| Boreas: the second answer took | 18.0 to 28.1 s | 6.3 to 8.5 s (17.0 s once) |
| Istanbul: the second answer took | 3.3 to 8.3 s | 0.5 to 0.8 s |

- 12 of the 15 resets used it, and all 12 were confirmed by it. At the other 3 the vehicle was still
  braking when the first scan was taken, so the search ran again as before.
- No reset went to a wrong place. The short check also never had to refuse one, so these runs do not
  show that it would. With noise added to the scans of 61 places it gave the same verdict as the
  search every time, but there too no first answer was wrong.
- **It cannot find a place that the first search missed.** A replay repeats the same scan while the
  vehicle stands; a real sensor adds noise and traffic.
- **It can repeat the first search's mistake**, since it tries only the same places. With 556 wrong
  resets (10 to 30 m along the road, or at a look-alike) put into saved scans of 62 places, and the
  true place left out of the first answer, its gates agreed with 17, all in Istanbul; at 2 of them
  the fit was good enough to get as far as the check, 0.61 and 0.67. So it now confirms only a fit up to
  `light_cross_check_max_fitness` (0.5). Of 20 earlier short checks, 1 goes to the full search for it
  (0.67, a right one); in a replay of it the vehicle moved on after 20.9 instead of 18.9 s.
- The full search had confirmed 8 of the 556, all where it named no place but the top of the similar
  ones was near the reset. In both Boreas replays of one of them, 474 m off, only the localizer's inlier
  ratio (0.48, limit 0.50) kept the gate shut. Such an answer no longer confirms; both checks refused
  that reset when it was run again. None of 110 recorded confirmations relied on it.
- After a refused reset the vehicle had stayed stopped at 3 of the places: G2 searched around the wrong
  pose. Now that it searches around the pose from before the reset, both Boreas ones (474 and 977 m
  off) were reset to the right place, and with the short check moved on after 67 and 64 s; with the
  full search the replay ended first, on the right pose. The Istanbul one (scans of 16 to 18 points
  above 2 m) moved on with the short check and stayed stopped without it. One run each.
- 17 of the 20 were moving at the end. Two Istanbul vehicles never got a clear answer (at one the
  scans have 14 or 15 points above 2 m). The third moved on and stopped again 39 s later with its pose 0.3 m
  off, on a stretch where few points fit the map; it did so without the short check too.
- The computer was slower during these runs than for the tables above: compare the two columns only
  with each other.

G2 also no longer refines an answer that names no place. On the scans of 61 places this changed no
answer and saved 2.4 to 5.8 s per such search on Boreas and 0.3 to 0.6 s on Istanbul.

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
  64 places, after at most 36 m. The 64th is the Istanbul place with the wrong reference.
- 17 of the 18 Boreas vehicles stopped and moved again after 37 s (median; at most 55 s); one slid
  back to the right pose within a second. On Istanbul 15 of 16 moved again, after 18 s (at most
  30 s), and 14 were moving at the end. The one that did not got its pose back, 0.4 m off, but its
  thin scan (470 points) stayed just past both limits (0.48 of the points, fitness 0.61), so the
  gate stayed shut. With the ratio only it did not recover either.
- **More stops at the right pose**, computed from recorded drives without a wrong pose: 1 of 2 s in
  the 17 minutes of Boreas, and 78 s instead of 68 s in 24 minutes of Istanbul.
- 7 of the 30 Boreas vehicles stopped again after they had moved on, always because no cloud had
  arrived for a second. With reliable clouds none did (see [If poses are missing](#if-poses-are-missing)).
- With the finer search and reliable clouds the gate shut within 2.2 s and 22 m at all 40 Boreas places,
  and within 1.7 s and 36 m at 39 of the 41 in Istanbul. The other two drove through the stretch with
  the wrong reference ([above](#istanbul)).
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
