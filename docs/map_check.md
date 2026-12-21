# Check a Map Before Localizing on It

`check_map_for_localization.py` tells you whether a point cloud map, such as one a
SLAM run just made, will hold the localizer along a route, and where it will not.
It runs the node's own registration (the same code, through
[`lidar_localization_core`](core.md)) on scans taken along the route, so the answer
is about this localizer with your parameters, not about the map in general.

It needs no running ROS graph: a map, a trajectory in the map's frame, and scans
along it.

## Run it

On the output of a lidar_slam run (`pointcloud_map/`, `traj_corrected.tum`) and the
bag it was made from:

```bash
ros2 run lidar_localization_ros2 check_map_for_localization.py \
  --map run/pointcloud_map/ --trajectory run/traj_corrected.tum \
  --bag mapping_bag --topic /points_raw \
  --params param/localization.yaml \
  --sensor-pose 0 0 0.2 0 0 0 1 \
  --out map_check
```

- `--map`: a PCD or PLY file, or a directory of them (an Autoware `pointcloud_map/`).
  Repeat it to check several files as one map.
- `--trajectory`: TUM poses (`t x y z qx qy qz qw`) of a body frame in the map frame.
- `--sensor-pose`: the scan frame's pose in that body frame (identity by default).
  The body's x axis is taken as forward for the directions in the report.
  lidar_slam's trajectory is in its backend's base frame; give the LiDAR's mounting.
  A wrong value shows up as a frame offset (below), not as a bad map.
- `--bag` and `--topic` read `sensor_msgs/PointCloud2` scans with ROS 2 sourced.
  Without ROS 2, give `--scans-dir` instead: binary PCD files named by their stamp
  in seconds (`1700000000.100000.pcd`).
- `--params`: the node's parameter file. The check takes the registration method and
  its settings, `voxel_leaf_size`, `scan_max_range`, the local map crop and
  `score_threshold` from it.

Without a ROS 2 install, build the core with `-DLIDAR_LOCALIZATION_CORE_ONLY=ON`
([core.md](core.md#building-it-without-ros-2)) and pass the `lidarloc_align_batch`
it builds with `--align-batch`.

## What it does at each place

Every `--every-m` metres of the route (5 by default) it takes the scan nearest that
place and aligns it to the map:

1. **From the trajectory's pose.** The alignment should stay there. It reports how
   far it moved (`offset_m`, `offset_deg`), the NDT fitness against the node's
   `score_threshold`, and the share of the scan that lies on the map
   (`inlier_ratio`, within `inlier_ratio_distance_m`).
2. **From six guesses off it**: 0.5 m forward, backward, left and right along the
   heading, and the heading turned by 5 degrees either way (`--offset-m`,
   `--offset-yaw-deg`). Each should come back to where the first alignment ended,
   within 0.2 m and 1 degree. This is the margin the localizer has when its
   prediction or an initial pose is off.
3. **How the surfaces under the scan pin it horizontally**: the horizontal parts of
   the map's surface normals under the scan's points
   (`lidarloc_last_horizontal_constraint`, the measure behind
   `degeneracy_remapping_min_horizontal_constraint`). In a corridor the walls pin
   the pose across it and nothing pins it along; on open ground nothing pins it at
   all. The NDT Hessian does not show this: NDT's cells pin a scan to their lattice.

## Read the result

`--out` gets:

- `report.md`: the verdict, the reasons and the stretches of the route that need
  attention, with their route distance and start position;
- `summary.json`: the same for scripts;
- `places.csv`: every number for every place;
- `places.ply`: the checked places coloured green (PASS), yellow (WARN) and red
  (FAIL). Open it over the map in RViz or CloudCompare;
- `alignments.csv`: every alignment as `lidarloc_align_batch` wrote it.

The verdict is the worst place. The exit status is 1 on FAIL (and on WARN with
`--strict`), 0 otherwise, so it can gate a map release.

| Reason | Level | What it means | What to do |
| --- | --- | --- | --- |
| `pose_offset` | WARN above 0.2 m / 1 deg, FAIL above 0.5 m / 3 deg | The registration moved off the trajectory's pose: the map is distorted or doubled there (a bad loop closure), the trajectory is wrong, or nothing pins the pose (see `unconstrained_*`) | Look at the map there; rerun SLAM with a loop closure or more revisits |
| `scan_off_map` | WARN below 0.7, FAIL below 0.4 | Much of the scan lies off the map: the map lacks that structure, or the place changed | Map the area again, or update the map |
| `score_rejected` | FAIL | The node's `score_threshold` would reject the scan | As above, or revisit `score_threshold` |
| `no_return_<guesses>` | WARN; FAIL when fewer than half come back | Guesses off the pose land elsewhere: a repetitive or ambiguous place, or one the geometry does not pin along the named directions | Expect the localizer to lean on odometry there; add structure (or keep it in the map) |
| `unconstrained_along`, `_across`, `_horizontal` | WARN | Under 0.02 of the scan pins the pose along the route, across it, or at all | A corridor, tunnel, long plain wall or open ground: enable `degeneracy_remapping` and odometry prediction |
| `not_converged`, `no_map_here`, `too_few_scan_points` | FAIL | The registration could not run or finish there | Check the map covers the route and the scan topic |

When the places the surfaces pin are all offset by the same vector, the report says
so first: the map and the trajectory are in different frames, or `--sensor-pose` is
wrong. Fix that before reading the rest.

## Check with the mapping run, then with another run

With the run the map was built from, the scans match the map by construction, so
`scan_off_map` hardly ever shows. The check still finds stretches the geometry does
not pin, ambiguous places, and where the map disagrees with its own trajectory (a
loop closure that doubled a wall pulls the alignment off it).

For the honest answer, check with a run the map was not built from, on the same
route: localize it with the node (for example
[`run_koide_public_bag.py`](koide-online-replay.md) records `estimate.tum`) and give
that as `--trajectory`, or give any trajectory of it in the map frame. Then
`scan_off_map` shows what changed since mapping, and a FAIL is a place the localizer
would lose.

## Check a map store update

lidar_slam keeps a long-term map in a store: each session that comes back to the place
is anchored to the stored map and added to it, and `store assess` tells whether it
should update the map (`keep`, `update`, `remap`, `inspect`). `check_map_update.py`
asks the localizer's side of that question for an update: it runs this check on the
map as it was before the session and on the map with it, along the session's route
with its own scans, and compares them place by place.

```bash
python -m lidarslam live mapping_bag --store STORE --out run --assess-update ...
ros2 run lidar_localization_ros2 check_map_update.py \
  --store STORE --run run --bag mapping_bag --topic /points_raw \
  --params param/localization.yaml --sensor-pose 0 0 0.2 0 0 0 1 \
  --out update_check
```

`run` holds the assessment (`update_assessment/summary.json`) and the session's
trajectory in the store frame as it was committed, after the store's height fits
(`trajectory_committed.tum`). The two maps are exported with `python -m lidarslam store
export STORE --before ID` (`--lidarslam-python` names the Python that has lidarslam),
or given with `--map-before` and `--map-after`. The verdict:

| Verdict | When | Exit |
| --- | --- | --- |
| `keep` | The assessment says the session changes nothing the map needs; nothing is checked | 0 |
| `reject` | The assessment says `inspect`; or, on the map before it, the session is off (by more than 0.5 m or 3 deg) at half the places where that map holds its scans; or a place that passed before fails with the session; or more places come to fail than stop failing | 1 (`--rollback-on-reject` takes the session off the store) |
| `review` | Places got worse, none to FAIL, at 5% of the places or more than got better; or only places that warned before came to fail, fewer than those the session fixes; or the session is off the map before it at a fifth of those places (with `--history`, only where it is off beyond what the earlier sessions were) | 0 (1 with `--strict`) |
| `adopt` | Otherwise | 0 |

Places are compared on how the map holds the scan: a place that only gains
`unconstrained_*` warnings (how its surfaces pin the pose) is listed, not counted; the
new session's ground under a scan lowers the share of it that pins the pose
horizontally.

Why the map before the session: the map with it holds the session's scans along the
session's trajectory wherever the session was placed, since they are its own. The
map before it does not: a session placed or drifted metres off sits off it.

The sessions of a long-term store disagree among themselves: a session comes in off
the map before it about as much as those already there did. Keep each check's `--out`
in one directory (`--out HISTORY/ID`) and pass `--history HISTORY`: a place then counts
toward `review` only where the session is off by more than 0.3 m beyond the 75th
percentile of what the earlier sessions still in the map were off within 10 m (where
at least two of them were checked; elsewhere every offset place counts). `reject` still
counts every place off.

### In one go, with the checks kept in the store

```bash
ros2 run lidar_localization_ros2 check_map_update.py \
  --store STORE --bag mapping_bag --topic /points_raw --live \
  --live-args "--odometry-params ODOM.yaml --backend-params BACKEND.yaml" \
  --params param/localization.yaml --sensor-pose 0 0 0.2 0 0 0 1 \
  --rollback-on-reject
```

`--live` adds the bag to the store first (`python -m lidarslam live BAG --store STORE
--assess-update` and the `--live-args`), then checks the session. Without `--out`, the
check is kept in the store, in `STORE/localization_checks/ID` with the live run in its
`run/`: the checks of the earlier sessions there are its `--history` (`--no-history`
leaves them out), and the exported maps and scans are deleted after it, which leaves
2-3 MB of check per session besides the live run (43 MB for an NCLT session; `--keep-maps`
keeps them). On NCLT, adding 2012-05-26 to the store of 2012-05-11 and checking it took
6 minutes in one command (`adopt`, as checked step by step). lidar_slam ignores the directory, and a session
taken off the store (rolled back, by this script or by `store rollback`) drops out of the
history. `--live-bag` names the bag for `live` when the check reads `--scans-dir`. Sessions
`store assess` keeps are not checked unless `--check-anyway`, so they add nothing to the
history.

On six NCLT pairs from lidar_slam's store benchmark (an update session 1 day to 10
months after the stored one; `--every-m 5`, the node's default NDT parameters, scans
not deskewed):

| Pair | Places | FAIL before → with the session | Off the map before it | Verdict | Update's horizontal error against ground truth (median) |
| --- | --- | --- | --- | --- | --- |
| 2012-02-18 → 06-15 | 129 | 11 → 0 | 0% | `adopt` | 0.28 m |
| 2012-01-15 → 06-15 | 105 | 28 → 0 | 0% | `adopt` (one place now WARN) | 0.29 m |
| 2012-05-11 → 05-26 | 131 | 2 → 0 | 2% | `adopt` (three places now WARN) | 0.59 m |
| 2012-11-16 → 11-17 | 79 | 32 → 2 | 27% | `review` | 0.55 m |
| 2012-01-15 → 11-16 | 155 | 90 → 3 | 35% | `review` | 1.13 m |
| 2012-11-04 → 11-16 | 128 | 80 → 2 | 54% | `reject` | 1.62 m |

The same six sessions moved by 1 m and 3 deg after they were committed are all `inspect`
for `store assess`, and off the map before them at 97-100% of the places. The two
sessions with a horizontal error over a metre were `update` for `store assess` when these
were run; on the map with them every place but two or three passes or warns. `store assess`
has since checked where a session's structure settles on the map's across, and calls them
`inspect`: the update check then rejects them without running. The ground truth error
includes that of the stored session (0.3-0.5 m). The thresholds (a fifth, a half) are
set on these six pairs.

On lidar_slam's 20-session NCLT lifelong store (sessions from 2012-01-22 to 2013-02-23
added in turn to the store built from 2012-01-15, with ground), every session checked
as if it were an update (`--check-anyway`, `--history`), against the ground truth: at
each place, how far the session is off the mean of the earlier sessions there, and how
far those are apart (their spread), the median over the places:

| Session | `store assess` | Off the map before it | Beyond the earlier sessions | Verdict as an update | Ground truth: off / spread |
| --- | --- | --- | --- | --- | --- |
| 2012-01-22 | `update` | 36% | 36% (none checked yet) | `review` | 0.40 / 0 m (one session before) |
| 2012-02-02 | `update` | 16% | 16% | `review` (one place that warned now fails; 38 that failed do not) | 0.19 / 0.14 m |
| 2012-02-05 | `keep` | 13% | 13% | `adopt` | 0.28 / 0.11 m |
| 2012-02-18 | `update` | 26% | 23% | `review` | 0.39 / 0.16 m |
| 2012-03-17 | `keep` | 45% | 29% | `review` | 0.47 / 0.23 m |
| 2012-03-25 | `keep` | 20% | 14% | `adopt` | 0.35 / 0.26 m |
| 2012-03-31 | `inspect` (height) | 69% | 44% | `reject` | 0.76 / 0.34 m |
| 2012-05-11 | `update` | 11% | 1% | `adopt` | 0.28 / 0.30 m |
| 2012-05-26 | `keep` | 41% | 4% | `adopt` | 0.44 / 0.35 m |
| 2012-11-16 | `keep` | 48% | 36% | `review` | 0.52 / 0.29 m |
| 2012-11-17 | `keep` | 36% | 12% | `adopt` | 0.56 / 0.50 m |
| 2012-12-01 | `keep` | 36% | 35% | `review` | 0.15 / 0.32 m; 35% of its places over 0.5 m |
| 2013-02-23 | `update` | 34% | 16% | `adopt` | 0.60 / 0.49 m |
| 6 others (2012-06-15 to 11-04) | `keep` | 0-19% | 0-1% | `adopt` | 0.15-0.30 / 0.25-0.31 m |

Only 2012-03-31 is rejected: still the worst in height (lidar_slam let it in 6 m off
before it compared ground with stored ground only), it is off the map before it at
the most places, above the reject share on its own. The others the check calls
`review` are off the earlier sessions by more than those are apart (0.15-0.4 m more),
except 2012-02-05 (0.17 m more; `adopt`) and 2012-12-01, off at a third of its places
though not at most. Without `--history`, all the sessions off at a fifth of the places
or more were `review`, and so were those with one to six places that got worse, none
to FAIL: every update but none adopted. The check's offsets follow the ground truth
place by place (correlation 0.83 in x and in y). The baseline's settings (75th
percentile, 0.3 m, 10 m, two sessions) and the 5% for places that got worse are set on
this store.

## Limits

- Scans are not deskewed: give a bag whose clouds are deskewed (lidar_slam's backend
  input is) or expect some offset on fast turns.
- The check does not trace rays: a ghost wall in space the scan sees through does
  not lower the inlier ratio. lidar_slam's map quality check (plane thickness)
  measures doubled surfaces in the map itself.
- Each alignment starts afresh, with no prediction and no odometry: the GICP
  backends' NDT initializer is off, so the six guesses test the registration alone.
- The thresholds were set on synthetic maps (a room with pillars, a plain corridor,
  a map moved 1.5 m; see `test/test_check_map_for_localization.py`) and have not yet
  been compared on a public dataset.
