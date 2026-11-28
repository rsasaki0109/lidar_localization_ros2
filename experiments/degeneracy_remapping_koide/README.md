# Solution remapping on Koide `indoor_hard_01`

Question: does solution remapping (`enable_degeneracy_remapping`, added in 1.14 from a
simulated road tunnel) help on recorded data, and should quickstart turn it on?

Data: the [Hard Point Cloud Localization Dataset](https://zenodo.org/records/10122133)
(Koide et al., CC BY 4.0), sequence `indoor_hard_01` (an Azure Kinect carried through
corridors and rooms, "quick sensor motion and point cloud degeneration"), its map
`map_indoor_hard.ply` and its ground truth `traj_lidar_indoor_hard_01.txt`. 2378 clouds
at 15 Hz, each voxel-downsampled to 5 cm (about 9,000 points).

## Tools

- `extract.py BAG_DIR MAP.ply GT.txt OUT_DIR` (needs `rosbags` and `numpy`) writes the map,
  the clouds and the ground-truth pose at each cloud's stamp.
- `replay.c` runs every cloud through `lidarloc_localize` (the C API: the node's per-scan
  tracking, gate and seed correction guards, without ROS) with NDT_OMP at 0.5 m on the
  whole map, the seed correction guard at 0.5 m and the window guard at 0.3 m over 2 s (as
  quickstart turns them on with an odometry seed). Two modes:
  - tracking: each seed is the tracked pose moved by the ground-truth motion since the
    previous cloud, its translation scaled by `SCALE` (an odometry reading long);
  - per scan (`PER_SCAN_OFFSET_M`): each cloud on its own, tracking restarted at the
    previous cloud's ground truth and seeded with this cloud's ground truth moved that far
    horizontally (in a direction that turns by the golden angle from cloud to cloud).

```bash
python extract.py indoor_hard_01 map_indoor_hard.ply traj_lidar_indoor_hard_01.txt out
gcc -O2 -o replay replay.c -I$PREFIX/include $PREFIX/lib/liblidar_localization_core.a \
  -lpcl_registration -lpcl_features -lpcl_filters -lpcl_sample_consensus -lpcl_search \
  -lpcl_kdtree -lpcl_octree -lpcl_common -lflann_cpp -llz4 -lgomp -lstdc++ -lm
# REMAP MIN_HC SCALE: off; by the Hessian; by the Hessian and the map's surfaces
PER_SCAN_OFFSET_M=0.02 ./replay out/map.bin out/scans.bin out/gt.bin 1 0.02 1.0 trace.csv
```

## Per scan: where NDT leaves a good seed

Seeded 2 cm from the truth (an odometry-grade seed), NDT should stay put. Position error
after each cloud (3D, m), over 2378 clouds:

| remapping | median | p90 | p99 | clouds > 0.1 m | clouds > 0.3 m |
|---|---|---|---|---|---|
| off | 0.032 | 0.211 | 1.24 | 398 | 164 |
| by the Hessian (`weak_ratio` 0.05) | 0.027 | 0.166 | 1.02 | 314 | 125 |
| and the map's surfaces (`min_horizontal_constraint` 0.02) | 0.026 | **0.096** | 0.94 | **227** | **94** |

Without remapping NDT moved one cloud in six more than 10 cm away from a seed that was 2
cm off. Remapping by the Hessian kept a fifth of them, and by the map's surfaces too, 43
%. The surfaces under the cloud pinned one horizontal direction by less than 0.02 in 679
clouds (29 %) and both in 13: corridors, not bare floor. What remains is mostly error the
remapping cannot drop: height, tilt and the yaw the 3D error includes, and corrections
across a corridor.

Seeded 0.3 m off instead, remapping keeps the seed's error along the weak direction, by
design: median 0.039 m off, 0.078 by the Hessian, 0.119 with the surfaces; p99 1.24, 1.13,
0.95. It assumes the seed is right along the direction the scan cannot see, so it is for
an odometry seed, not for a guess.

## Tracking

### Without an inlier gate, every configuration lost the sequence

Tracked from the first cloud with the gate's default score threshold alone, the localizer
lost the sequence in every configuration tried, with or without remapping, with an exact
odometry (`SCALE` 1.0) or one 5 % long: RMSE 4-37 m. All of them first went more than 1 m
off 36 s in.

The cause is not the motion (the Azure Kinect is a time-of-flight camera, so a cloud has
no sweep to deskew) but the clouds. From 35 to 39 s they do not fit the map anywhere near
the ground truth: placed at the ground-truth pose, the median distance of their points to
the map is 0.45-0.58 m (0.03 m before and after) and only 8-19 % lie within 0.1 m of it;
ICP from the ground truth finds no pose that fits either (median 0.28-0.49 m), and the
ground truth of the neighbouring clouds fits no better, so it is not a time offset. The
sensor sees what the map does not hold there. NDT still converged on each of those clouds
somewhere, with a fitness under the score threshold, and the gate accepted poses up to
1.4 m off even from a seed 2 cm from the truth (the per-scan run above).

### With one, every configuration held it

`replay.c` takes the gate's inlier settings from the environment: `INLIER_DISTANCE_M`
(`inlier_ratio_distance_m`, 0.5 by default) and `MIN_INLIER_RATIO` (`min_inlier_ratio`,
0 by default: off). With an inlier within 0.2 m and at least 60 % of them, those clouds
are rejected and the odometry carries the pose over them. Position RMSE (max), m:

| remapping | exact odometry | odometry 5 % long |
|---|---|---|
| without the inlier gate, any | 4-37 (lost) | 4-37 (lost) |
| off | 0.201 (1.27) | 0.239 (1.30) |
| by the Hessian (`weak_ratio` 0.05) | 0.085 (0.43) | 0.180 (1.31) |
| and the map's surfaces (`min_horizontal_constraint` 0.02) | **0.080** (0.79) | **0.145** (0.97) |

Every run ends within 5 cm of the truth. The gate's settings matter: at 0.2 m and 50 %
the run without remapping lost the sequence again (2.7 m RMSE, ending 12 m off) while the
one with remapping by the surfaces held (0.124 m); at 0.3 m and 70 % both held (0.200 and
0.081 m).

## Conclusion

On recorded data, remapping does what it did in simulation: it keeps NDT from moving a
good seed along directions the scan does not constrain, and the map's surfaces find more
of those directions than the Hessian alone. Tracking `indoor_hard_01` it more than halves
the error (0.20 to 0.08 m with an exact odometry, 0.24 to 0.15 m with one 5 % long).

What decided whether the sequence could be tracked at all, though, is the inlier gate:
clouds of what the map does not hold converge somewhere under the score threshold, and
only `min_inlier_ratio` tells them apart (see the troubleshooting guide's inlier ratio).
Remapping stays opt-in: it trusts the seed along the directions it drops, which is right
for an odometry seed and wrong for a coarse guess, and one sequence is not enough to
change a default.
