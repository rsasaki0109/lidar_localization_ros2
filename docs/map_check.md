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
