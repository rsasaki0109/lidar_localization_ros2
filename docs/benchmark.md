# Localization Benchmark

`tools/benchmark` replays public datasets through the same two commands a user runs,
odometry plus `quickstart.py --map <map>`, and scores the published pose (`/pcl_pose`,
or `/localization/pose_with_covariance` for a suite that runs `--profile nav2` or
`mid360`) against ground truth.

## What is measured

Every run starts from nothing: no saved pose and no initial pose, so global
initialization has to find the robot. Scores are taken **in the map frame without
any alignment**. The maps are in the ground-truth frame, and aligning the estimate to
the truth first would hide the worst failure: a wrong initialization that is then
tracked consistently. On a Unitree Go2, such runs were 1.8 m off but looked like
0.2 m after alignment.

| column | meaning |
| --- | --- |
| initialized | runs that published a pose |
| wrong init | runs whose first 2 s of poses were more than 1 m from the truth |
| time to first pose | seconds from the start of the replay |
| median / p95 / max xy | horizontal error of the matched poses |
| >1 m | share of poses more than 1 m off (median over runs) |
| tracked | share of the ground-truth time from the first pose to the end of the replay that has a matched pose (median over runs); a localizer that stops publishing loses it |

Runs also record the localizer's per-scan `/alignment_status`. A second table scores it
as a health signal: the share of poses more than 1 m off that it did not report OK
(the higher the better), and of poses within 0.3 m that it did not report OK (false
alarms, the lower the better). A pose with no status in the last second counts as
flagged.

The "lost" columns count only the scans where the localizer requests
reinitialization (or stopped reporting). A scan that NDT rejects while the odometry
bridge carries the pose is WARN, but not lost. The results below were measured
before the "tracked" and "lost" columns existed. See
[experiments/alignment_health](../experiments/alignment_health/README.md) for why
neither column alone separates lost poses from good ones.

## Results

### Summary

| dataset | runs | initialized | wrong init | median xy (m) | p95 xy (m) |
|---|---|---|---|---|---|
| Koide outdoor_hard (01a-02b) | 12 | 12 | 0 | 0.08-0.12 | 0.21-0.91 |
| Koide outdoor_kidnap (a, b) | 6 | 6 | 0 | 0.04-0.12 | 15.85-60.50 |
| JEPLO EIL_*, lidar_slam_ros2 map | 12 | 12 | 0 | 0.03 | 0.09-0.13 |
| JEPLO wide maps and EIL_*, rebuilt inputs, low-sensor settings | 18 | 18 | 0 | 0.02-0.03 | - |
| JEPLO cross-session (map from another run), low-sensor settings | 24 | 23 | 5 | 0.02-0.22 | 0.04-1.81 |

Ranges are over cases. The kidnap p95 comes from the poses while the sensor is
carried, before recovery. The cross-session medians and p95 are over the runs that
started at the right place. The sections below have the per-case tables and what went wrong.

### Per case

Measured 2026-10-06 on `main` (Jazzy, replay at 1x, three runs per case unless noted).

**Handheld MID-360 outdoors (Koide):** every run initialized, none wrongly.

| case | runs | initialized | wrong init | time to first pose (s) | median xy (m) | p95 xy (m) | max xy (m) | >1 m |
|---|---|---|---|---|---|---|---|---|
| outdoor_hard_01a | 3 | 3 | 0 | 15.8 | 0.12 | 0.91 | 1.82 | 0.032 |
| outdoor_hard_01b | 3 | 3 | 0 | 22.2 | 0.08 | 0.21 | 0.87 | 0.000 |
| outdoor_hard_02a | 3 | 3 | 0 | 15.3 | 0.10 | 0.68 | 1.45 | 0.023 |
| outdoor_hard_02b | 3 | 3 | 0 | 12.3 | 0.09 | 0.37 | 128.81 | 0.008 |
| outdoor_kidnap_a | 3 | 3 | 0 | 14.5 | 0.04 | 60.50 | 180.96 | 0.073 |
| outdoor_kidnap_b | 3 | 3 | 0 | 18.6 | 0.12 | 15.85 | 150.50 | 0.328 |

The kidnap cases are far off while the sensor is carried, until recovery. In one
outdoor_hard_02b run the RKO-LIO odometry dropped scans with too few ICP keypoints;
the recovery supervisor then reset on a single unconfirmed answer 128 m away
(the confirmation is waived while odometry is out; since 2026-11-30 only for an answer
the gap can explain, [below](#a-reinitialization-reset-to-a-candidate-28-m-away-2026-11-30)).

How `/alignment_status` tracked the error on the Koide runs (two per case, with #201):

| case | runs with >1 m poses | flagged when >1 m off | flagged when <0.3 m |
|---|---|---|---|
| outdoor_hard_01a | 2 | 0.98 | 0.13 |
| outdoor_hard_01b | 2 | 0.60 | 0.33 |
| outdoor_hard_02a | 2 | 0.93 | 0.41 |
| outdoor_hard_02b | 2 | 0.41 | 0.20 |
| outdoor_kidnap_a | 2 | 0.61 | 0.06 |
| outdoor_kidnap_b | 2 | 0.17 | 0.02 |

It catches slow loss of tracking (01a, 02a), but it reports OK on most poses after a
wrong reset (01b, kidnap_b: a confident match at the wrong place), and it raises
false alarms on 20-41% of good poses in 01b-02b.

**Unitree Go2 (JEPLO), lidar_slam_ros2 map of EIL_Mix:** every run initializes by
itself and none at a wrong place, and tracking stays within 3 cm (median). Before the
NDT score could judge ambiguity on its own (#201), one run in three ran out of global
attempts on ambiguous answers in the symmetric capture room.

| case | runs | initialized | wrong init | time to first pose (s) | median xy (m) | p95 xy (m) | max xy (m) | >1 m |
|---|---|---|---|---|---|---|---|---|
| EIL_Box | 3 | 3 | 0 | 17.1 | 0.03 | 0.09 | 4.61 | 0.001 |
| EIL_Stairs | 3 | 3 | 0 | 10.9 | 0.03 | 0.13 | 0.94 | 0.000 |
| EIL_Mask1 | 3 | 3 | 0 | 9.8 | 0.03 | 0.10 | 0.94 | 0.000 |
| EIL_Mask2 | 3 | 3 | 0 | 9.8 | 0.03 | 0.13 | 1.19 | 0.000 |
| Long_Stairs_self_map | 3 | 0 | 0 | - | - | - | - | - |
| Outdoor1_self_map | 1 | 0 | 0 | - | - | - | - | - |
| Outdoor2_self_map | 1 | 0 | 0 | - | - | - | - | - |

On the large Long_Stairs and Outdoor maps, global search did not find the Go2 with the
2026-10-06 defaults (before the sparse-band search became the quickstart default in #225).
The cause, measured below: the 2D search saturates. An upside-down MID-360 0.45 m
above the ground leaves about 100 points in the default height band. On a grid
inflated by 0.6 m they fit perfectly at many places, and branch-and-bound returns
eight of those places in search order. The 1.7-2.3 m offsets seen then are corners
of that perfect-fit area around the robot.

**Unitree Go2 wide maps, rebuilt inputs (2026-10-11).** The bags and maps were
rebuilt from the raw bags as above. The EIL cases use an EIL_Mix map accumulated the
same way, not the lidar_slam_ros2 map, so they differ from the table above. Runs:
baseline (defaults) and the [Large maps](go2_mid360_quickstart.md#large-maps)
settings (`go2_jeplo_low_sensor.yaml`), one 4-core machine, Jazzy:

| case | defaults: runs / initialized / wrong / lost | low-sensor settings: runs / initialized / wrong / lost | first pose (s) | median xy (m) |
|---|---|---|---|---|
| Long_Stairs_self_map | 1 / 0 / 0 / - | 2 / 2 / 0 / 0 | 12.3-12.6 | 0.02 |
| Outdoor1_self_map | 1 / 0 / 0 / - | 2 / 2 / 0 / 0 | 11.1-12.6 | 0.02 |
| Outdoor2_self_map | 1 / 0 / 0 / - | 2 / 2 / 0 / 0 | 11.1-14.6 | 0.02 |
| EIL_Box | 4 / 4 / 1 / 1 | 3 / 3 / 0 / 0 | 9.1-10.1 | 0.03 |
| EIL_Stairs | 4 / 4 / 0 / 0 | 3 / 3 / 0 / 0 | 9.4 | 0.02 |
| EIL_Mask1 | 4 / 4 / 3 / 2 | 3 / 3 / 0 / 0 | 8.8-10.1 | 0.02 |
| EIL_Mask2 | 4 / 4 / 1 / 1 | 3 / 3 / 0 / 0 | 9.3-9.5 | 0.02 |

"Lost" counts runs whose median error is above 1 m. The first-pose times and medians are
for the low-sensor runs. On this EIL map the defaults started wrongly in 5 of 16 runs,
EIL_Mask1 three times 1.1-2.0 m off, EIL_Mask2 once turned 180 degrees, and EIL_Box once
2 m off, after which tracking settled 4.5 m along the aisle.

See [experiments/go2_wide_map_global_init](../experiments/go2_wide_map_global_init/README.md)
for the diagnosis, the compared settings, and the EIL_Box start that falls on the
Go2 stepping off a box.

### Cross-session (Go2, JEPLO)

Measured 2026-11-18 on `main` at `6303352`, Jazzy, replay at 1x,
two runs per pair, the [Large maps](go2_mid360_quickstart.md#large-maps) settings, no
initial pose ([`go2_jeplo_cross_session.yaml`](../tools/benchmark/suites/go2_jeplo_cross_session.yaml)).
Each map is built from one run only (RKO-LIO offline odometry,
`build_map_from_odometry.py`, `align_map_to_ground_truth.py`, residual 0.034-0.075 m)
and the scans come from another run. Ground truth covers only the capture room.
The table below is v1.11.0; its wrong starts no longer happen since the startup checks
NDT-refined fixes more strictly ([why they passed, and the fix](#why-the-wrong-starts-passed-and-the-fix)).

| map → scans | initialized / wrong / manual pose | first pose (s) | first-pose error (m) | queries | median / p95 / max xy (m) |
|---|---|---|---|---|---|
| Long_Stairs → Outdoor2 (0-165 s) | 2 / 0 / 0 | 13.3, 13.3 | 0.02, 0.02 | 2, 2 | 0.02 / 0.04 / 0.07 |
| Outdoor2 (0-165 s) → Long_Stairs | 2 / 0 / 0 | 12.6, 12.3 | 0.02, 0.02 | 2, 2 | 0.02 / 0.04 / 0.10-0.14 |
| EIL_Mix → EIL_Box | 2 / 0 / 0 | 8.8, 9.6 | 0.01, 0.01 | 2, 2 | 0.03 / 0.09 / 0.65 |
| EIL_Mix → EIL_Stairs | 2 / 0 / 0 | 7.6, 9.4 | 0.01, 0.03 | 2, 2 | 0.02-0.03 / 0.84 / 1.30 |
| EIL_Mix → EIL_Mask1 | 2 / 0 / 0 | 10.0, 8.8 | 0.01, 0.05 | 2, 2 | 0.02 / 0.06 / 0.15-0.20 |
| EIL_Mix → EIL_Mask2 | 2 / 0 / 0 | 9.8, 9.5 | 0.02, 0.02 | 2, 2 | 0.02 / 0.04 / 0.07-0.16 |
| EIL_Box → EIL_Mix | 2 / **2** / 0 | 14.6, 9.3 | **5.50, 1.72** | 6, 2 | 4.22 and 0.03 / 7.37 and 1.50 / 8.36 and 2.05 |
| EIL_Box → EIL_Stairs | 2 / **2** / 0 | 10.4, 10.4 | **1.05, 1.05** | 4, 3 | 1.94 / 3.92 / 5.24 |
| EIL_Box → EIL_Mask1 | 2 / 0 / 0 | 10.0, 10.0 | 0.03, 0.03 | 3, 4 | 0.03 / 0.08-0.10 / 0.28-0.46 |
| Long_Stairs → EIL_Box | 2 / 0 / 0 | 18.1, 11.1 | 0.16, 0.04 | 6, 2 | 0.15-0.19 / 1.54-1.72 / 1.77-2.55 |
| Long_Stairs → EIL_Stairs | 2 / 0 / 0 | 12.1, 12.1 | 0.01, 0.01 | 3, 3 | 0.11-0.22 / 0.75-1.81 / 1.05-2.24 |
| Long_Stairs → EIL_Mask1 | 1 / **1** / **1** | -, 18.0 | -, **1.73** | 6, 5 | 1.77 / 3.11 / 3.30 (run 2) |
| *controls, own map:* EIL_Box → EIL_Box | 1 / 0 / **1** | -, 8.8 | -, 0.02 | 6, 2 | 0.02 / 0.05 / 0.31 |
| EIL_Stairs → EIL_Stairs | 2 / 0 / 0 | 9.4, 9.4 | 0.03, 0.03 | 2, 2 | 0.02 / 0.06 / 0.56 |
| EIL_Mix → EIL_Mix | 2 / 0 / 0 | 7.1, 7.8 | 0.02, 0.02 | 2, 2 | 0.02 / 0.05-0.06 / 0.28 |

"Wrong" is a first pose more than 1 m from the truth; "manual pose" is a run that
used up its six global attempts and asked for a pose (`needs_operator`). Values are
per run (run 1, run 2) or the range over both. Ground truth covers the capture room
only; on the Long_Stairs pair the whole run, corridor and staircase included, was also
compared with the test run's own offline odometry fitted to its ground truth (a
reference, not ground truth): median 0.02-0.03 m, max 0.19-0.22 m.

What differs between the sessions, and what it did:

- **Long_Stairs and Outdoor2** were recorded 1.5 h apart on one day along the same
  route (room, corridor, long staircase). The room was not rearranged: 99-100% of the
  room points of each map lie within 0.1-0.2 m of the other's. Both directions
  localized in every run with the two queries ranked #1 at 0.01-0.08 m, and tracked
  down the staircase. This is the
  [README GIF](readme-media.md#global-localization-on-a-go2).
- **The EIL runs move props** (boxes, a stair module) around the same room, on other
  days (2026-08-23 to 08-26; EIL_Mix has no date). 73-85% of one room map's points lie
  within 0.1-0.2 m of another's. The EIL_Mix map holds two props in the middle of the
  room; the EIL_Box map a box platform about 3.8 m x 1.7 m.
- **EIL_Mask1 and EIL_Mask2 have part of the sensor covered**: in EIL_Mask2 a
  60 degree sector of the scan holds about a third of its usual points, in EIL_Mask1
  the front 60 degrees about four fifths.
- **On the EIL_Mix map** every start was right. EIL_Box jumped 0.65 m for about 1 s
  at 31 s, and EIL_Stairs ran 0.5-1.3 m off along the room for 18 s (111-129 s), in both
  runs. On their own maps neither happened (max 0.31 m and 0.56 m).
- **On the EIL_Box map** the global search was unreliable even for its own run: one of
  the two self-map runs saw top candidates 1.5-9.3 m off in six queries and asked for a
  manual pose. On the other runs it published four wrong first poses (1.05-5.50 m off,
  one of them after six queries) whose two queries had agreed; one EIL_Mix run then
  converged back to 0.03 m (median). In EIL_Mask1 the consensus check rejected the wrong
  answers and both runs started right.
- **On the Long_Stairs map** (a room without the EIL props, plus the corridor and the
  staircase), five of six starts were right, but tracking slid 1-2.5 m along the room's
  long axis (y within 0.1 m) for up to 40 s while the Go2 walked on the floor between
  the props it climbs in these runs, and came back when it was on them. EIL_Mask1 once
  asked for a manual pose after six ambiguous queries (top candidates 3-14 m off) and
  once started 1.73 m off and stayed there.

**Map-change probe** on the EIL_Mix map (edited copies, two runs each): deleting every
map point 0.2-1.6 m high in the room interior (the props, 12,730 of 579,717 points) or
adding a 3 m x 2 m wall across the room that the scans do not see.

| map edit → scans | initialized / wrong / manual pose | first pose (s) | first-pose error (m) | queries | median / p95 / max xy (m) |
|---|---|---|---|---|---|
| props deleted → EIL_Box | 2 / 0 / 0 | 10.1, 9.8 | 0.01, 0.01 | 2, 2 | 0.02 / 0.10 / 0.24-0.26 |
| props deleted → EIL_Stairs | 2 / 0 / 0 | 11.4, 11.4 | 0.02, 0.02 | 4, 4 | 0.02 / 0.60 / 0.81 |
| wall added → EIL_Box | 2 / 0 / 0 | 9.6, 9.8 | 0.01, 0.01 | 2, 2 | 0.03 / 0.09-0.11 / 0.38-0.39 |
| wall added → EIL_Stairs | 2 / 0 / 0 | 9.4, 9.4 | 0.03, 0.03 | 2, 2 | 0.03 / 0.72 / 0.98 |

Neither edit caused a wrong start. Without the EIL_Mix props, EIL_Box and EIL_Stairs
tracked closer than on the unedited map (max 0.26 m and 0.81 m against 0.65 m and
1.30 m), i.e. props that are somewhere else in the test run hurt more than missing ones.
With props deleted, EIL_Stairs needed four queries (one consensus mismatch rejected a
candidate 1.22 m off).

Not verified: two runs per pair, one machine. JEPLO has one Long_Stairs recording and
one other run on its route (Outdoor2, used up to 165 s, converted from the first 1.5 GB
of the bag). The EIL_Box map's failure on its own run suggests that map, not only the
session change, is a weak case; other room maps of the EIL runs were not tried. The
probe edits are synthetic.

#### Why the wrong starts passed, and the fix

Measured 2026-11-19, same suite and settings, with the topics and frames pinned on the
command line (one baseline run lost its sensor topics to a slow bag start; EIL_Box →
EIL_Mix run 1 of the baseline is a rerun). The Long_Stairs scans for
Outdoor2 → Long_Stairs were no longer on disk, so that pair was not rerun.

Every wrong start came from NDT-refined G2 fixes (the Large maps settings refine, and so
does the sparse-band search) that the startup accepted although they disagreed or
were not distinctive:

- **Two queries 1.6-1.8 m apart "agreed".** The agreement bound is 2 m plus 5% of the
  distance travelled, sized for the 5-degree heading steps of unrefined fixes. In EIL_Box
  → EIL_Mix the first fix was 0.07 m off, the second 1.83 m along the room (NDT fitness
  0.085 against 0.096), they matched within the 2 m, and the second, wrong one was
  published. Long_Stairs → EIL_Mask1 did the same (0.01 m, then 1.78 m).
- **The room turned by 180 degrees.** In EIL_Box → EIL_Stairs both fixes were the
  near-symmetric room the other way round, 0.1-1.9 m from the true position, and their
  NDT fitness was as good as or better than the true pose's (the EIL_Box map holds a box
  platform where EIL_Stairs has a stair module). The distinctiveness check compares the
  top only with candidates at least 5 m away, so neither the turned pose at the same
  place nor an aliased place 1-3 m along the room counted. NDT refinement makes such a
  nearby candidate a separate optimum rather than a duplicate.
- Not the occupancy band or the score margin: the truth was often not among the 32
  candidates at all (3 m non-maximum suppression), and when it was, the BBS scores were
  saturated near 1 for both.

Offline, `g2_offline_probe.py` asked G2 about one scan per second of each test run
(14 pairs, 1,057 queries, ground truth as odometry); 365 tops were wrong (> 1 m or
> 20 degrees). A refined candidate 1 m or more away or turned 20 degrees or more with
fitness within 2x of the top's flagged 315 of the wrong tops and 99 of the 692 right
ones; the existing 5 m check flagged 238 and 60. Replaying the answers through
`decide_startup` from every query as a start point:

| startup rule (simulated, 889 start points) | wrong | right | manual pose |
|---|---|---|---|
| before | 154 | 706 | 29 |
| refined fixes agree within 0.5 m and 10 degrees | 67 | 752 | 70 |
| + a refined alternative within 5 m counts (1 m or 20 degrees away) | **41** | **750** | 98 |
| both, with 1.5 m non-maximum suppression (not adopted; 6 of the pairs, 442 start points; both checks alone there: 36 / 329 / 77) | 4 | 278 | 160 |

Both checks are on by default and only tighten the existing ones (for unrefined fixes
nothing changes). The remaining simulated wrong starts are on EIL_Box → EIL_Stairs and
Long_Stairs → EIL_Stairs, where consecutive answers agree tightly on the turned room or
on a place 1.5-2 m along it. A narrower suppression radius removed most of them but
cost a sixth of the right starts.

Live, before → after (28 runs each):

| map → scans | before: initialized / wrong / manual | after | first pose (s), after | first-pose error (m), after | queries, after |
|---|---|---|---|---|---|
| Long_Stairs → Outdoor2 (0-165 s) | 2 / 0 / 0 | 2 / 0 / 0 | 14.3, 13.8 | 0.01, 0.02 | 2, 2 |
| EIL_Mix → EIL_Box | 2 / 0 / 0 | 1 / 0 / **1** | -, 10.3 | -, 0.01 | 6, 2 |
| EIL_Mix → EIL_Stairs | 2 / 0 / 0 | 1 / 0 / **1** | 8.4, - | 0.02, - | 2, 6 |
| EIL_Mix → EIL_Mask1 | 2 / 0 / 0 | 2 / 0 / 0 | 10.5, 10.3 | 0.01, 0.01 | 2, 2 |
| EIL_Mix → EIL_Mask2 | 1 / 0 / **1** | 1 / 0 / **1** | 7.8, - | 0.03, - | 2, 6 |
| EIL_Box → EIL_Mix | 2 / **1** / 0 | 2 / 0 / 0 | 11.3, 10.8 | 0.03, 0.03 | 3, 3 |
| EIL_Box → EIL_Stairs | 2 / **2** / 0 | 2 / 0 / 0 | 13.1, 11.4 | 0.01, 0.02 | 5, 4 |
| EIL_Box → EIL_Mask1 | 2 / 0 / 0 | 2 / 0 / 0 | 11.3, 8.8 | 0.02, 0.02 | 3, 2 |
| Long_Stairs → EIL_Box | 0 / 0 / **2** | 2 / 0 / 0 | 11.3, 12.1 | 0.05, 0.09 | 2, 3 |
| Long_Stairs → EIL_Stairs | 1 / 0 / **1** | 1 / 0 / **1** | 13.9, - | 0.02, - | 4, 6 |
| Long_Stairs → EIL_Mask1 | 2 / **1** / 0 | 2 / 0 / 0 | 15.5, 17.5 | 0.13, 0.07 | 4, 6 |
| *controls:* EIL_Box → EIL_Box | 2 / 0 / 0 | 2 / 0 / 0 | 4.6, 10.8 | 0.02, 0.02 | 2, 3 |
| EIL_Stairs → EIL_Stairs | 2 / 0 / 0 | 2 / 0 / 0 | 10.4, 12.6 | 0.03, 0.01 | 3, 5 |
| EIL_Mix → EIL_Mix | 2 / 0 / 0 | 2 / 0 / 0 | 10.1, 10.1 | 0.03, 0.04 | 2, 2 |
| **total** | 24 / 4 / 4 | 24 / **0** / 4 | | | |

Right starts went from 20 to 24 of 28 and wrong ones from 4 to 0; four runs still asked
for a manual pose (other runs than before). In each of the four the top candidate was
never right in its six queries (EIL_Mix → EIL_Box run 1 saw the room turned by 123-176
degrees, EIL_Mix → EIL_Stairs run 2 and Long_Stairs → EIL_Stairs run 2 places
1.1-2.8 m off), so none rejected a right answer. The first right pose came after a
median 11.0 s (10.3 s before, max 17.5 s against 15.4 s): one or two more queries where
the first answers were aliased. The README GIF pair (Long_Stairs → Outdoor2) localized
in 2 queries both times, as before. Tracking after a right start is unchanged; the
Long_Stairs map still lets EIL_Box and EIL_Stairs slide up to 2-2.4 m along the room,
which the startup cannot see ([why, and the opt-in fix](#why-tracking-slid-along-the-room-and-the-fix)).

#### Why tracking slid along the room, and the fix

Measured 2026-11-21 and 22 on `fix/corridor-slide` (from `60adda3`), same machine and
settings. To separate tracking from the startup, the slide was reproduced from a known
pose: quickstart with `--initial-pose` set to the motion-capture pose 1 s into the bag,
odometry and localizer started before the bag plays from there, and
`enable_registration_localizability_diagnostics` on (it only reports the NDT Hessian).

From the true pose, Long_Stairs → EIL_Box still slid to 1.8 and 2.7 m and
Long_Stairs → EIL_Stairs to 1.3 and 2.2 m, so the startup was not the cause. What the
runs show:

- **The room is weak along its long axis everywhere, not only during the slide.** The
  weakest direction of the NDT Hessian points along the room (x component 0.99 or more)
  in every scan. With the pose right, its eigenvalue is 4-5 times below the next one and
  about 1% of the strongest (median ratio 0.012, p5 0.006); once slid, 0.005. A
  degeneracy threshold on that ratio flags the whole run or nothing, so it cannot tell a
  slide from normal tracking.
- **Degraded scans move the pose a little at a time, each within the guards.** In
  EIL_Stairs at 15-17 s the Go2 walks past the stair module, which the Long_Stairs map
  lacks: the scans fit worse (fitness 0.05-0.09 instead of 0.02, inlier ratio 0.89-0.94
  instead of 0.98, 20-35% fewer NDT correspondences) and every one was accepted, each
  moving the pose 0.03-0.17 m beyond the odometry prediction, all the same way. That is
  under the 0.3 m seed correction guard and far under the fitness gate (6.0), and it
  added up to 0.8 m in 1.2 s and 1.25 m in 2 s. In EIL_Box at 31 s and 50 s a burst of
  scans with half the usual correspondences (23,000-30,000 instead of 52,000-66,000),
  fitness 0.07-0.39 and an inlier ratio of 0.77-0.90 did the same faster.
- **Then the guard holds the wrong pose.** The next well-fitting scans (fitness
  0.005-0.02, inlier ratio 0.98-1.0) asked for the 0.4-0.9 m back, and the seed
  correction guard rejected them as jumps; NDT then settled in a neighbouring optimum
  1.2-1.6 m along the room (fitness 0.04-0.05 instead of 0.01) and stayed there until the
  Go2 climbed a prop. When the slide was short (0.5 m at 31 s in EIL_Box) the guard
  released after 30 rejections and the pose came back.
- **The odometry mostly stayed right.** RKO-LIO's displacement over any 0.5, 1 or 3 s
  window differed from the motion capture by 0.05-0.08 m (median) and 0.2 m (p95), so
  it kept the pose that NDT left (also visible in the runs: while scans were rejected,
  the error stayed where it was). It jumps by itself, though: in EIL_Box it went 0.9 m
  along the room at 50 s, together with NDT, and about 1 m back at 62 s, and on the
  stair module it moves 0.3-0.5 m back and forth now and then.

**The fix** (opt-in): `enable_seed_correction_window_guard` bounds what the corrections
accepted within `seed_correction_window_guard_sec`, plus the current one, add up to
(horizontal norm of the map-frame sum, `seed_correction_window_guard_translation_m`,
0.3 m). A pull back toward the odometry cancels earlier corrections and passes. It
shares the seed correction guard's warmup and its release after 30 rejections in a row,
and the quickstart turns it on with `--seed-correction-window-sec` when it seeds from
odometry. The window length trades the two failure modes: a short one lets a sustained
slide through at 0.3 m per window, a long one keeps NDT from following the odometry's
own jumps.

From the true pose (max / p95 xy, m; two runs, one for 3 s):

| setting | Long_Stairs → EIL_Box | Long_Stairs → EIL_Stairs |
|---|---|---|
| before | 2.71, 1.82 / 1.76, 1.59 | 2.24, 1.31 / 1.68, 0.84 |
| window 1 s | 0.69, 0.40 / 0.22, 0.21 | 1.02, 0.99 / 0.70, 0.65 |
| **window 2 s** | **0.40, 0.40 / 0.21, 0.21** | **0.90, 0.55 / 0.27, 0.27** |
| window 3 s | 0.97 / 0.61 | 0.55 / 0.29 |

At 3 s EIL_Box could not follow the odometry's 1 m jump at 62 s. The remaining errors
with 2 s are odometry jumps the per-scan guard holds for a moment.

Live with global initialization and `--seed-correction-window-sec=2.0`, against the
"after" runs of the previous section (median / p95 / max xy in m per run; "-" is a
run that asked for a manual pose):

| map → scans | before | window 2 s |
|---|---|---|
| Long_Stairs → EIL_Box | 0.09 / 0.70 / 0.94; 1.09 / 1.76 / 2.01 | 0.08 / 0.21 / 0.40; 0.08 / 0.21 / 0.40 |
| Long_Stairs → EIL_Stairs | 0.81 / 1.90 / 2.40; - | -; 0.05 / 0.26 / 0.60 |
| Long_Stairs → EIL_Mask1 | 0.08 / 0.39 / 0.80; 0.05 / 0.39 / 0.78 | 0.07 / 0.18 / 0.34; 0.05 / 0.27 / 0.36 |
| Long_Stairs → Outdoor2 (0-165 s) | 0.02 / 0.04 / 0.07; 0.02 / 0.04 / 0.09 | 0.02 / 0.04 / 0.08; 0.02 / 0.04 / 0.07 |
| EIL_Mix → EIL_Box | -; 0.03 / 0.09 / 0.65 | 0.03 / 0.09 / 0.45; 0.03 / 0.08 / 0.31 |
| EIL_Mix → EIL_Stairs | 0.02 / 0.84 / 1.30; - | 0.02 / 0.12 / 0.54; 0.02 / 0.12 / 0.51 |
| EIL_Mix → EIL_Mask1 | 0.02 / 0.06 / 0.17; 0.02 / 0.06 / 0.17 | 0.02 / 0.07 / 0.17; 0.02 / 0.06 / 0.17 |
| EIL_Mix → EIL_Mask2 | 0.02 / 0.05 / 0.49; - | 0.02 / 0.04 / 0.23; 0.02 / 0.05 / 0.07 |
| EIL_Box → EIL_Mix | 0.03 / 0.15 / 0.49; 0.03 / 0.17 / 0.75 | 0.03 / 0.10 / 0.43; 0.03 / 0.08 / 0.49 |
| EIL_Box → EIL_Stairs | 0.02 / 0.60 / 0.79; 0.02 / 0.14 / 0.75; 0.02 / 0.24 / 0.69; 0.02 / 0.20 / 0.54 | 0.02 / 0.34 / 0.47; 0.03 / 2.87 / 3.12; 0.02 / 0.13 / 0.45; 0.02 / 0.14 / 0.45 |
| EIL_Box → EIL_Mask1 | 0.03 / 0.11 / 0.79; 0.03 / 0.10 / 0.46 | 0.03 / 0.10 / 0.46; 0.03 / 0.08 / 0.17 |
| *controls:* EIL_Box → EIL_Box | 0.02 / 0.05 / 0.20; 0.02 / 0.05 / 0.19 | 0.02 / 0.05 / 0.52; 0.02 / 0.05 / 0.33 |
| EIL_Stairs → EIL_Stairs | 0.02 / 0.06 / 0.59; 0.02 / 0.06 / 0.30 | 0.02 / 0.06 / 0.35; 0.02 / 0.06 / 0.23 |
| EIL_Mix → EIL_Mix | 0.02 / 0.06 / 0.27; 0.02 / 0.06 / 0.28 | 0.02 / 0.06 / 0.28; - |

EIL_Box → EIL_Stairs has two more runs each way, run on the same day as the others. Every
slide over 1 m is gone except one: in EIL_Box → EIL_Stairs run 2 RKO-LIO jumped 0.5 m
at 105 s, the per-scan seed correction guard rejected 30 scans in a row while the
window guard rejected one, and its release then accepted a 2.4 m aliased answer on the
EIL_Box map (box platform where EIL_Stairs has the stair module). The other three runs
of that pair stayed within 0.45-0.47 m (before: 0.54-0.79 m). On the own maps the
window guard rejected no scan of EIL_Box and 16-19 of about 1,260 of EIL_Stairs; the
EIL_Box control's max of 0.33-0.52 m against 0.19-0.20 m is therefore not the guard.
Startups were not affected: 26 of 28 runs initialized, none wrong, two asked for a
manual pose (four before, in other runs).

Not verified: the window was chosen on the two Long_Stairs pairs it is measured on; two
runs per pair, one machine, one robot and one odometry. It is off by default and only
measured with RKO-LIO odometry seeding. The guard does not help when the odometry itself
jumps. The guards' release after 30 rejections in a row accepted an aliased answer in
EIL_Box → EIL_Stairs run 2; [the next section](#why-a-release-locked-onto-an-aliased-answer-and-the-fix)
makes the release check its answer.
To reproduce the live table, add `--seed-correction-window-sec=2.0` to the suite's
`quickstart_args`; the start-from-truth runs used a scratch harness (quickstart
`--dry-run --initial-pose`, then the printed launch command with the bag played from 1 s).

To reproduce, build the maps as in [Rebuilding the JEPLO bags and self maps](#rebuilding-the-jeplo-bags-and-self-maps)
(Outdoor2: `jeplo_to_pc2_bag.py ... bags_pc2_merged/Outdoor2_0-165s --duration 165`,
its map under `maps_loc/Outdoor2_0-165s`; the EIL_Mix, EIL_Box and EIL_Stairs maps from
their own runs), then run
`python3 tools/benchmark/run_benchmark.py tools/benchmark/suites/go2_jeplo_cross_session.yaml --out results/go2_cross`.
Query counts and manual-pose requests are read from each run's `quickstart.log`
(`query answered:` lines) and `status.jsonl` (`needs_operator`).

#### Why a release locked onto an aliased answer, and the fix

Measured 2026-11-22 on `fix/guard-release-alias` (from `0319d70`), same machine and
settings. **What happened in EIL_Box → EIL_Stairs run 2** (window 2 s, live), from its
`/alignment_status`: RKO-LIO jumped 0.6 m at 105.1 s. The next scans asked for
0.35-0.57 m back toward the truth (the pose was 0.34-0.62 m off), and the 0.3 m per-scan
guard rejected them; a few NDT answers near the jumped seed were accepted on the way and
reset the count. Then, at 110.2-110.8 s, NDT answered 1.9-2.5 m the other way, onto the
box platform of the EIL_Box map, five times in six scans. The 30th rejection in a row
fell on one of those (110.8 s): the release accepted it and the pose sat 2.4-3.1 m off
for 19 s, until 130 s. The alias belongs to the place and the map, not to the jump:
in run 1, tracking right, NDT also answered 2.0-2.5 m at 110.9-111.3 s, and the guard
rejected it as designed. The release takes whatever the 30th scan returns, so whether a
run ends 3 m off depends on where the count happens to end.

To reproduce it on demand, a relay published `odom -> odom_raw` under RKO-LIO's
`odom_raw -> livox_frame`, identity until a set time and then a fixed 0.7 m map-frame
offset toward the alias (quickstart `--initial-pose` at the true pose, bag played from
1 s). In the run with the jump at 107.5 s, the 30th rejection came at 115.2 s while NDT
answered 2.0-2.3 m onto the platform (fitness 0.15-0.21, against 0.04-0.07 for the
answers toward the truth): the old release would have taken 2.42 m from a pose 0.75 m
off.

**The fix** (opt-in): with `seed_correction_guard_release_agreement_scans` N > 0, a
released answer is accepted only if its map-frame correction (horizontal offset and yaw
from its seed) lies within `seed_correction_guard_release_agreement_translation_m`
(0.3 m) and `_yaw_deg` (5 degrees) of each of the last N corrections the guards
rejected, i.e. NDT has kept pointing at the same place. Otherwise the guards keep the
odometry pose and report `seed_correction_guard_release_disagreed`, and the next
agreeing answer is released. An odometry jump gives the same correction scan after
scan, so it passes; an alias that flickers in for a second does not. A hold that never
ends leaves the pose on the odometry until the rejection streak raises the
reinitialization request, as before. The quickstart sets N = 10 together with
`--seed-correction-window-sec`; 0 (the default) releases as before. N is the trade:
an alias that persists N scans is still taken, and a hold delays a right release while
the odometry drifts or until an outlier leaves the last N.

What the hold did in every run where it engaged (N = 10, `consecutive_rejected_updates`
at least 30):

| run | answer held at the 30th rejection | outcome |
|---|---|---|
| jump 107.5 s (from the true pose) | 2.42 m onto the platform, pose 0.75 m off | held 27 scans, then released 0.75 m, 0.01 m off |
| jump 111.0 s | 2.24 m onto the platform, pose 0.92 m off | held; released right 12 s later (a small accepted correction near the jump restarted the count) |
| jump 108.0 s, 108.5 s | 0.69, 0.73 m (right; NDT had answered onto the platform until 4 scans earlier) | held 7 scans until those left the last 10, then released, 0.01 m off |
| 3 runs started at 95 s (RKO-LIO initialized while walking) | 1.0-1.1 m (right) twice; 2.65 m onto the platform once | held 9-18 scans while the odometry drifted, then released right; the third ran 7.4 m off once RKO-LIO diverged (4-8 m in seconds) |
| EIL_Mix → EIL_Stairs, live | 1.03 m (right) | held 1 scan |
| EIL_Stairs → EIL_Box, live (wrong start, 1.5-2 m off) | 0.36 m | held 68 scans; neither release fixed the start |

From the true pose with the same jumps, the paired runs without the hold (six jump
times, 107.5-111.0 s) all happened to release on a right answer (max 0.57-1.08 m); with
it, max 0.71-1.08 m (0.85 and 1.08 m in the two that held an alias). In the six runs
started at 95 s (jumps 107.6-108.4 s), two without the hold ended 3.5 m off (a release
onto a wrong answer) and 7.6 m off (RKO-LIO diverged); with it, one, the divergence
above. The hold changes nothing unless a streak reaches 30.

Live with global initialization, window 2 s, against #342's runs (median / p95 / max
xy in m per run; "-" asked for a manual pose):

| map → scans | window 2 s | window 2 s + release agreement |
|---|---|---|
| Long_Stairs → EIL_Box | 0.08 / 0.21 / 0.40; 0.08 / 0.21 / 0.40 | 0.08 / 0.21 / 0.44; 0.08 / 0.23 / 0.68 |
| Long_Stairs → EIL_Stairs | -; 0.05 / 0.26 / 0.60 | 0.06 / 0.46 / 0.78; 0.05 / 0.26 / 0.51 |
| Long_Stairs → EIL_Mask1 | 0.07 / 0.18 / 0.34; 0.05 / 0.27 / 0.36 | 0.09 / 0.25 / 0.33; 0.04 / 0.21 / 0.38 |
| Long_Stairs → Outdoor2 (0-165 s) | 0.02 / 0.04 / 0.08; 0.02 / 0.04 / 0.07 | 0.02 / 0.04 / 0.07; 0.02 / 0.04 / 0.07 |
| EIL_Mix → EIL_Box | 0.03 / 0.09 / 0.45; 0.03 / 0.08 / 0.31 | 0.03 / 0.08 / 0.36; - |
| EIL_Mix → EIL_Stairs | 0.02 / 0.12 / 0.54; 0.02 / 0.12 / 0.51 | 0.02 / 0.47 / 1.40; 0.02 / 0.19 / 0.52 |
| EIL_Mix → EIL_Mask1 | 0.02 / 0.07 / 0.17; 0.02 / 0.06 / 0.17 | 0.02 / 0.06 / 0.17; 0.02 / 0.06 / 0.17 |
| EIL_Mix → EIL_Mask2 | 0.02 / 0.04 / 0.23; 0.02 / 0.05 / 0.07 | 0.02 / 0.05 / 0.24; 0.02 / 0.04 / 0.22 |
| EIL_Box → EIL_Mix | 0.03 / 0.10 / 0.43; 0.03 / 0.08 / 0.49 | -; 0.03 / 0.16 / 0.44 |
| EIL_Box → EIL_Stairs | 0.02 / 0.34 / 0.47; 0.03 / 2.87 / 3.12; 0.02 / 0.13 / 0.45; 0.02 / 0.14 / 0.45 | 0.02 / 0.13 / 0.46; 0.02 / 0.15 / 0.49; 0.02 / 0.13 / 0.38; 0.02 / 0.13 / 0.41 |
| EIL_Box → EIL_Mask1 | 0.03 / 0.10 / 0.46; 0.03 / 0.08 / 0.17 | 0.03 / 0.11 / 0.89; - |
| *controls:* EIL_Box → EIL_Box | 0.02 / 0.05 / 0.52; 0.02 / 0.05 / 0.33 | 0.02 / 0.05 / 0.35; 0.02 / 0.05 / 0.26 |
| EIL_Stairs → EIL_Stairs | 0.02 / 0.06 / 0.35; 0.02 / 0.06 / 0.23 | 0.02 / 0.06 / 0.42; 0.02 / 0.06 / 0.31 |
| EIL_Mix → EIL_Mix | 0.02 / 0.06 / 0.28; - | 0.02 / 0.05 / 0.35; 0.02 / 0.06 / 0.30 |
| EIL_Stairs → EIL_Box | (not run) | 1.75 / 2.84 / 3.13 (wrong start); 0.06 / 2.18 / 2.81 (wrong start); 0.04 / 0.13 / 1.17; 0.04 / 0.17 / 0.31 |

The hold engaged in two live runs (above); elsewhere two streaks reached 30 and their
answers agreed, and no other streak got there, so those runs differ from #342's only by
run-to-run variation. That includes EIL_Box → EIL_Stairs:
its four new runs never had more than 10 rejections in a row, so they say nothing about
the release (the failure was 1 run in 4 before). EIL_Stairs → EIL_Box is new
(the pair the other way round): 2 of 4 runs started wrong with and without the
agreement (4 more runs with it forced off: 5.15 and 4.94 m wrong starts, two right at
0.32-0.49 m), so that is G2 on the EIL_Stairs map, not the release. Startups: 25 of the
28 runs of #342's cases initialized, none wrong, three asked for a manual pose (#342:
26, none wrong, two); the startup does not reach the release.

Not verified: one alias, one map pair and one odometry; N = 10 and 0.3 m were chosen
from the alias seen here (1-2 s long, 2.4 m away), not swept. The jump runs are single
runs per setting and RKO-LIO does not repeat exactly, so the paired runs differ by more
than the release. It does not release earlier: a right correction still waits for 30
rejections (EIL_Mix → EIL_Stairs run 1 rode a 1 m odometry jump for 6 s). To reproduce
the live table, run the suite with `--seed-correction-window-sec=2.0` in
`quickstart_args` (the agreement comes with it).

#### EIL_Stairs → EIL_Box: why starts were wrong, and the fix

Measured 2026-11-22 on `main` at `9973ee4`. The pair is now a case of the suite. The
eight earlier live runs (four with the release agreement, four without) had four wrong
starts, for three different reasons:

| run | what happened |
|---|---|
| with agreement, runs 1 and 2 (1.76, 1.79 m off) | identical answers: query 1 a place 1.6 m along the room (rejected as ambiguous, kept as an unconfirmed fix), query 2 right (fitness 0.027), query 4 the same place 1.8 m along the room as query 1 (fitness 0.15, passed the gates), confirmed by query 1 through odometry and published |
| without agreement, run 4 (4.62 m off) | G2 was right: the published pose was 0.05 m from the ground truth. The localizer's first two scans corrected it by 0.60 m and 1.88 m (fitness 0.13, 0.42) while the robot walked at 0.7 m/s and turned, onto the room turned around 4.6 m away, and the seed correction guard, still in its warm-up after the initial pose, let them through |
| without agreement, run 1 (5.15 m off) | quickstart's discovery missed the odometry, so the search used the raw scan (roll 0 instead of 177 degrees: the MID-360 hangs upside down, so the scan was mirrored) and the startup had no odometry; two answers on the room turned around agreed while the robot walked 1.4 m. Verification rejected the pose 8 s later and the run handed over to the operator, but one wrong pose had been published |

The first two are the G2 search. Offline (`experiments/3d_bbs_eval/eval_global_search.py`, one
scan per 0.5 s over the first 60 s, ground truth for levelling) the top was within 1 m
for 55% of the scans; for 48 of the 120 no candidate was within 1 m of the truth, and in
42 of those the true pose registered better than the returned top (NDT fitness 0.033
against 0.149, median), the top being a place 1-2 m along the room at the same heading.
The G2 search suppresses candidates within `nms_radius_m` (quickstart: 3 m) of a
better one by the 2D grid score, before NDT refinement, so where the aliased place
scores higher on the grid the true pose is never refined. With 1.5 m the top was right
for 89% of the scans and the truth was a candidate for 99%. Agreement over motion does
not help: the alias is the room shifted along itself, so it moves with the robot like
the right answer, and query 1 and 4 above agree through odometry. Neither does a
fitness comparison across views: a startup rule that refused a fix contradicted by an
earlier, clearly better registered fix (query 2 above) still left 19 of the 24
simulated wrong starts of this pair: mostly the truth was never a candidate at all.

All 15 pairs, one scan per second (1,175 scans; `quickstart_model.decide_startup`
replayed from every scan as a start, ground truth as odometry, 995 start points):

| G2 / startup | top right | truth a candidate | query median | wrong | right | manual |
|---|---|---|---|---|---|---|
| quickstart (`nms_radius_m` 3 m) | 64% | 67% | 1.16 s | 52 | 835 | 108 |
| `nms_radius_m` 2 m | 73% | 78% | 0.58 s | 11 | 847 | 137 |
| `nms_radius_m` 1.5 m | 72% | 78% | 0.46 s | **5** | 804 | 186 |
| 1.5 m + `global_consensus_near_alias_samples` 3 | | | | **5** | **833** | 157 |
| 1.5 m + `global_consensus_near_alias_samples` 4 | | | | 5 | 814 | 176 |
| 3 m + `global_consensus_near_alias_samples` 3 | | | | 52 | 835 | 108 |

2 m left 3 wrong starts on EIL_Box → EIL_Mask1, which had none, and 8 on EIL_Box →
EIL_Stairs. With 1.5 m the five left are on the two pairs that had the most (EIL_Box →
EIL_Stairs 2, was 20; Long_Stairs → EIL_Stairs 3, was 16); EIL_Stairs → EIL_Box went
from 9 / 73 / 10 to 0 / 90 / 2. The cost is manual poses where the room repeats: in the
capture room the place about 1.8 m along x registers within 2x of the right one in
many views, and with 1.5 m that alternative is a candidate, so the nearby-alternative
check of #341 rejects the right answer that 3 m let through (Long_Stairs → EIL_Stairs:
right 64 → 22). The near-alias rule accepts such a fix once three views agree through
odometry, if the alternative has the same heading (the room turned around, or an
alternative 5 m away, still rejects): Long_Stairs → EIL_Stairs right 22 → 33, no new
wrong start anywhere. With 3 m it never applies. The opt-in 3D search
(`global_search_engine: bbs3d`) also answers this pair: top right for 79% of the
scans (3 m: 55%, 1.5 m: 86%), replay 0 wrong / 92 right / 0 manual, 1.8 s per query;
it was not run on the other pairs or live here.

Live, the 14 cases of #342 (two runs each; before = #345's runs on `main`, quickstart's
3 m; after = `--global-nms-radius-m=1.5 --global-consensus-near-alias-samples=3` added
to the same suite, `--seed-correction-window-sec=2.0` in both):

| map → scans | before: initialized / wrong / manual | after | after: first-pose error (m): median / p95 / max xy (m) |
|---|---|---|---|
| Long_Stairs → Outdoor2 (0-165 s) | 2 / 0 / 0 | 2 / 0 / 0 | 0.01: 0.02 / 0.04 / 0.07; 0.02: 0.02 / 0.04 / 0.07 |
| EIL_Mix → EIL_Box | 1 / 0 / 1 | 2 / 0 / 0 | 0.01: 0.03 / 0.07 / 0.32; 0.01: 0.03 / 0.07 / 0.28 |
| EIL_Mix → EIL_Stairs | 2 / 0 / 0 | 2 / 0 / 0 | 0.02: 0.02 / 0.12 / 0.39; 0.03: 0.02 / 0.15 / 0.48 |
| EIL_Mix → EIL_Mask1 | 2 / 0 / 0 | 2 / 0 / 0 | 0.04: 0.02 / 0.07 / 0.17; 0.04: 0.02 / 0.07 / 0.16 |
| EIL_Mix → EIL_Mask2 | 2 / 0 / 0 | 2 / 0 / 0 | 0.03: 0.02 / 0.04 / 0.07; 0.06: 0.02 / 0.07 / 0.48 |
| EIL_Box → EIL_Mix | 1 / 0 / 1 | 2 / 0 / 0 | 0.03: 0.03 / 0.08 / 0.38; 0.02: 0.03 / 0.10 / 0.38 |
| EIL_Box → EIL_Stairs | 2 / 0 / 0 | 1 / 0 / **1** | 0.02: 0.02 / 0.12 / 0.38; manual |
| EIL_Box → EIL_Mask1 | 1 / 0 / 1 | 2 / 0 / 0 | 0.09: 0.03 / 0.12 / 0.30; 0.04: 0.03 / 0.09 / 0.16 |
| Long_Stairs → EIL_Box | 2 / 0 / 0 | 2 / 0 / 0 | 0.13: 0.08 / 0.21 / 0.44; 0.06: 0.08 / 0.21 / 0.37 |
| Long_Stairs → EIL_Stairs | 2 / 0 / 0 | 1 / 0 / 1 | manual (no odometry); 0.05: 0.05 / 0.26 / 0.60 |
| Long_Stairs → EIL_Mask1 | 2 / 0 / 0 | 1 / 0 / **1** | 0.17: 0.10 / 0.27 / 0.59; manual |
| *controls:* EIL_Box → EIL_Box | 2 / 0 / 0 | 2 / 0 / 0 | 0.02: 0.02 / 0.05 / 0.52; 0.02: 0.02 / 0.04 / 0.19 |
| EIL_Stairs → EIL_Stairs | 2 / 0 / 0 | 2 / 0 / 0 | 0.02: 0.02 / 0.06 / 0.48; 0.02: 0.02 / 0.10 / 0.97 |
| EIL_Mix → EIL_Mix | 2 / 0 / 0 | 2 / 0 / 0 | 0.04: 0.02 / 0.06 / 0.27; 0.03: 0.02 / 0.06 / 0.27 |
| **total** | 25 / 0 / 3 | 25 / 0 / 3 | |
| EIL_Stairs → EIL_Box (new) | 8 runs: 8 / **4** / 0 | 8 runs: 7 / 0 / 1 | 0.01-0.02 m first-pose error, max 0.31-0.59 m |

The three manual poses before all came from runs that started without odometry: the
benchmark starts quickstart 3 s after the bag, and in some runs its discovery did not
see RKO-LIO yet (it logs `Discovery: odometry=none`), so the localizer ran without
odometry and the search on the raw, upside-down scan. After, one run did (Long_Stairs →
EIL_Stairs run 1); the other two asked for a pose in views that stayed ambiguous:
EIL_Box → EIL_Stairs run 2 saw the room turned around in two views and the place 1.2 m
along it next to the right answer in two more, and Long_Stairs → EIL_Mask1 run 2 (part
of the sensor covered) placed four of six views 5-22 m away. The first right pose came
after a median 9.3 s (11.6 s before, max 13.3 s against 20.1 s), and tracking in the
right runs stayed within p95 0.27 m (0.47 m) and max 0.97 m (1.40 m). EIL_Stairs → EIL_Box
after combines six runs with 1.5 m alone (five right, one without odometry asked for a
pose) and two with both settings. With 1.5 m alone on the 14 cases (28 runs): 21 / 0 / 7,
five of the seven without odometry and both Long_Stairs → EIL_Stairs runs ambiguous in all
six views, which the near-alias rule is for; with it, 3 of the 4 runs of that pair
started right (the fourth had no odometry).

Not verified: one site (the JEPLO capture room and its corridor); the rule's 3 and the
1.5 m were picked from these replays (1.5, 2 and 3 m on all pairs, 1 m only on the first
60 s of EIL_Stairs → EIL_Box: 0 wrong, 100 right, 8 manual of 108); two runs per pair. Not
run: the other suites (the Large maps settings on self maps, Koide, Boreas, HDL), which
keep quickstart's 3 m. The tracking failure of run 4 (a right start pulled 1.9 m onto
the turned room in the first two scans) is addressed in the next section; the odometry
discovery race is fixed since (see [Running it](#running-it)). The tables before this section
used 3 m: add `--global-nms-radius-m=3.0 --global-consensus-near-alias-samples=0` to
the suite to reproduce them.

#### EIL_Stairs → EIL_Box: a right start pulled onto the turned room, and the fix

Measured 2026-11-23 on `main` at `6f6cf9a` (v1.12.0). In live run 4 above (without
the release agreement) G2 published a pose 0.05 m from the ground truth, and the
first two scans moved it by 0.60 m (fitness 0.13) and 1.88 m (0.42); the track
ended on the room turned around, 4.6 m off. Replayed deterministically (bag from the
start, RKO-LIO, the localizer alone, and query 4's answer published on `/initialpose`
at the same bag time, moved by odometry as the startup does; quickstart's settings with
the window guard and the release agreement):

| start at 230.52 s (bag time) | runs | ended 4.6 m off | max xy of the others (m) |
|---|---|---|---|
| G2's answer, as published (`main`) | 6 | **2** | 1.16 (all four) |
| the ground-truth pose (`main`) | 1 | 0 | 1.17 |
| G2's answer, trusted (`seed_correction_guard_trusted_start_position_std_m`) | 4 | **0** | 0.26, 0.31, 0.32, 0.35 |
| the ground truth + 0.5 m, `main` / trusted | 1 / 2 | 1 / 0 | - / 0.58, 0.61 |
| the ground truth + 1.5 m, std 0.5 m (a manual pose): `main` / with the setting | 1 / 1 | 1 / 1 | - |

Why: the fix arrived as the Go2 stepped down: in 0.5 s the ground truth pitched from
10 to 45 degrees and dropped 0.5 m, and was level again 0.7 s later. The scans of
that second register badly against the map (corrections of 0.4-2.1 m, some with a fitness of 0.02), while
RKO-LIO carried the right pose through it within 0.2 m of the ground truth. Started
from the ground truth itself the localizer was pulled 1.2 m too, so it is neither the
G2 pose nor a stale seed: the published pose's pitch was the query scan's (0 degrees
against 15), but taking roll and pitch from the odometry, or the ground truth, gave
similar first corrections. The guards did not help because of their warmup: they
hold only after 5 accepts within 0.3 m, and the first correction (0.5 m) already
restarted the count, so every jump of that second was accepted; whether the track
returned or locked onto the turned room depended on which scans were processed. A
fitness gate cannot tell them apart either: the wrong corrections came with fitness
0.02-0.45, and in the earlier live runs a right first correction of 0.76 m had a
fitness of 0.12 (99 starts, the first six scans after each: 16 corrected the pose by
more than 0.3 m at least once, by 0.3-0.8 m from fixes 0.26-0.59 m off in the right
cases).

The fix trusts the fix the startup has already confirmed: with
`--trusted-global-start-std-m 0.1` (only with odometry prediction) the startup
publishes an NDT-refined global fix that odometry moved from its scan to now with a
0.1 m position standard deviation (`global_pose_position_std_m`), and the localizer
(`seed_correction_guard_trusted_start_position_std_m: 0.1`) treats an `/initialpose`
claiming at most that as trusted: when the first scan after it is seeded from
odometry, the guards hold from that scan. Anything else, including RViz's 2D Pose
Estimate (0.5 m), an unrefined fix, a fix odometry could not move, or a saved pose
(the localizer's covariance floor is 0.2 m), keeps the warmup. The cost is a fix that
is off: it stays off until the guards' release, 30 rejected scans (3 s) later, and is
then corrected toward what the rejected scans agreed on.

Live, the cross-session suite with #346's settings and `--seed-correction-window-sec=2.0`
as in the table above, two runs per case (before = that table's "after" column; after
= the same plus `--trusted-global-start-std-m=0.1`; median / p95 / max xy in m per
run, "-" asked for a manual pose):

| map → scans | before: initialized / wrong / manual | after | after: first-pose error: median / p95 / max |
|---|---|---|---|
| Long_Stairs → Outdoor2 (0-165 s) | 2 / 0 / 0 | 2 / 0 / 0 | 0.02: 0.02 / 0.04 / 0.07; 0.02: 0.02 / 0.04 / 0.07 |
| EIL_Mix → EIL_Box | 2 / 0 / 0 | 2 / 0 / 0 | 0.02: 0.03 / 0.11 / 0.29; 0.01: 0.03 / 0.09 / 0.35 |
| EIL_Mix → EIL_Stairs | 2 / 0 / 0 | 2 / 0 / 0 | 0.03: 0.02 / 0.12 / 0.53; 0.02: 0.02 / 0.11 / 0.44 |
| EIL_Mix → EIL_Mask1 | 2 / 0 / 0 | 2 / 0 / 0 | 0.03: 0.02 / 0.07 / 0.20; 0.03: 0.02 / 0.07 / 0.17 |
| EIL_Mix → EIL_Mask2 | 2 / 0 / 0 | 2 / 0 / 0 | **0.67**: 0.02 / **0.73** / 0.80; 0.02: 0.02 / 0.05 / 0.07 |
| EIL_Box → EIL_Mix | 2 / 0 / 0 | 2 / 0 / 0 | 0.03: 0.03 / 0.11 / 0.36; 0.03: 0.03 / 0.08 / 0.37 |
| EIL_Box → EIL_Stairs | 1 / 0 / 1 | 2 / **1** / 0 | **2.23 (wrong)**; 0.01: 0.02 / 0.12 / 0.38 |
| EIL_Box → EIL_Mask1 | 2 / 0 / 0 | 2 / 0 / 0 | 0.08: 0.03 / 0.13 / 0.33; 0.03: 0.03 / 0.14 / 0.36 |
| Long_Stairs → EIL_Box | 2 / 0 / 0 | 2 / 0 / 0 | 0.09: 0.08 / 0.21 / 0.49; 0.03: 0.08 / 0.21 / 0.36 |
| Long_Stairs → EIL_Stairs | 1 / 0 / 1 | 1 / 0 / 1 | 0.04: 0.05 / 0.31 / 0.62; - |
| Long_Stairs → EIL_Mask1 | 1 / 0 / 1 | 2 / 0 / 0 | 0.09: 0.08 / 0.21 / 0.39; 0.10: 0.08 / 0.20 / 0.33 |
| *controls:* EIL_Box → EIL_Box | 2 / 0 / 0 | 2 / 0 / 0 | 0.02: 0.02 / 0.05 / 0.19; 0.02: 0.02 / 0.05 / 0.19 |
| EIL_Stairs → EIL_Stairs | 2 / 0 / 0 | 2 / 0 / 0 | 0.03: 0.02 / 0.06 / 0.32; 0.02: 0.02 / 0.06 / 0.35 |
| EIL_Mix → EIL_Mix | 2 / 0 / 0 | 2 / 0 / 0 | 0.05: 0.02 / 0.06 / 0.39; 0.03: 0.02 / 0.06 / 0.27 |
| **total** | 25 / 0 / 3 | 27 / 1 / 1 | |
| EIL_Stairs → EIL_Box | 8 runs: 7 / 0 / 1 | 4 runs: 4 / 0 / 0 | 0.02 m first-pose error, p95 0.13-0.26, max 0.37-0.68 |

The wrong start and the two manual poses are G2's, not the localizer's: the manual
poses came from runs in which no view was unambiguous, so no pose was published, and
the wrong one (EIL_Box → EIL_Stairs run 1) published the room turned around, 2.2 m
off, whose first five scans corrected it by 0.03-0.21 m: the guards were in the state
they reach after a warmup either way (in #346's runs this pair saw the room turned
around in two views of one run, which then asked for a manual pose). EIL_Mix →
EIL_Mask2 run 1 is the cost: G2's answer was a place 0.7 m along the room (fitness
0.028), the guards held it for 30 scans and then took the
correction the rejected scans agreed on; tracking was right from 3 s after the fix.
Before, the registration corrected such fixes on the first scans (0.3-0.8 m in the
99 starts above). In the runs that started right, the first pose came after a median
9.1 s (9.3 s before) and tracking stayed within p95 0.31 m and max 0.68 m apart from
that run (before: 0.27 m and 0.97 m). The live EIL_Stairs → EIL_Box runs did not hit
the failure on `main` either (4 more runs: max 0.35-0.49 m): with #346's settings G2
answers earlier, before the step down, so the case is in the replay above.

Two cases were run again after a change: in one run of EIL_Mix → EIL_Mix and one of
EIL_Mix → EIL_Mask2, odometry had not yet covered the queried scan when the fix was
published, so the startup could not move it to the present (it was 0.48 and 0.42 m
off), and the guards held it. The startup now publishes such a fix, and any
unrefined one, with its default 0.5 m, so it is not trusted; the table has the new
runs of both cases (one of their four fixes was published untrusted that way).

`go2_jeplo.yaml` could not run as is here (it needs the lidar_slam_ros2 map of EIL_Mix
and the Long_Stairs, Outdoor1 and Outdoor2 bags). Its four EIL cases ran on the
room-only EIL_Mix map (`maps_loc/EIL_Mix`) with quickstart's defaults (no window
guard), one run each with and without the option and two more of EIL_Box (median /
p95 / max xy in m):

| case | `main` | with `--trusted-global-start-std-m=0.1` |
|---|---|---|
| EIL_Box | 0.03 / 0.09 / 0.35; wrong start (1.58 m); 0.03 / 0.08 / 1.67 | 1.33 / 4.61 / 5.39 (slid at 42 s); 0.03 / 0.25 / 0.48; 0.03 / 0.10 / 0.36 |
| EIL_Stairs | 0.02 / 0.67 / 1.17 | 0.03 / 0.76 / 1.02 |
| EIL_Mask1 | 0.02 / 0.07 / 0.41 | - (no view unambiguous, no pose published) |
| EIL_Mask2 | 0.02 / 0.05 / 0.07 | 0.02 / 0.05 / 0.17 |

The EIL_Box slide is the default settings' slide along the room (see [Why tracking
slid along the room](#why-tracking-slid-along-the-room-and-the-fix)), 42 s after a
start whose first five scans corrected the fix by 0.03-0.16 m, after which the guards
are warm with or without the option; `main` had a wrong start and a 1.67 m excursion
in the same three runs.

Not verified: one site and one robot; one case where the option was needed, and that
one only in the replay (5 and 4 runs). 0.1 m is a value the localizer's own
covariance (floor 0.2 m) and RViz (0.5 m) do not reach, not a measured accuracy of G2:
in the 31 live starts one refined, odometry-moved fix was 0.67 m off (and one 0.43 m
off in a run that was repeated), and such a fix is held for 3 s. Not run: the Large
maps settings (`go2_jeplo_low_sensor.yaml`), Koide, Boreas and HDL, where the option
is off; their defaults do not change. The stale roll and pitch of a published fix were
changed later: [the next section](#a-late-fix-at-the-eil_box-step-down-roll-and-pitch-from-the-odometry).

#### A late fix at the EIL_Box step down: roll and pitch from the odometry

Measured 2026-11-28 from `d0755ed`. One run of the parked-cars stress test (EIL_Mix →
EIL_Box, `--scenario parked --fraction 0.25 --active 20: --seed 1`, quickstart with
RKO-LIO and `--map-distance-filter-m=0`) started 4.6 m off and stayed there (median
4.57 m, max 4.99 m). The parked cars played no part. They appear at 20.6 s (bag time
238.3 s), and the pose was published at 13.1 s. G2 found four views ambiguous or in
disagreement and answered on the fifth (scan at 230.20 s, published at 230.77 s). That
is the step down of the section above: in those 0.57 s the ground truth pitched by 33.5
degrees. Seeds 2 and 3 and the three runs of the arm without the odometry jump release
started at 7.1-9.6 s, before it.

- **The fix was right, its attitude was not.** At its scan G2's answer was 0.17 m and
  1.5 degrees from the ground truth. The published pose was 0.20 m off but 34 degrees
  tilted: the startup moved it by planar odometry (x, y, yaw and the height change) and
  kept the roll and pitch its scan had been levelled with.
- **The warmup let the scans of the step down move it.** The first scan corrected it by
  1.43 m with a fitness of 0.004, and the first ten moved it 4.3 m along the room.
  The guards hold only after 5 accepts.
- **Replayed offline** (`lidarloc_localize` with the node's gate, scans 230-262 s, the
  ground truth as the odometry, started at 230.77 s; error at the end, 31 s later):

| start pose | guards warm up (default) | guards hold from scan 1 (trusted start) |
|---|---|---|
| as published (34 degrees tilted) | 4.29 m (slid on scan 1) | 4.29 m (the tilted map → odom turns the odometry's motion; seeds drift 0.6 m, an alias takes over) |
| fix moved by the odometry in 3D | 4.29 m (the same slide) | **0.03 m** (max 0.61 m; one agreement release, 0.46 → 0.04 m) |
| the ground truth | 4.29 m (the same slide) | 0.03 m (max 0.45 m) |

  Started from the ground truth at 230.0 s instead, the warm guards rejected six scans of
  the step down and the track stayed within 0.45 m.

**The change.** The startup now moves a global fix by the odometry in 3D
(`quickstart_model.move_pose_by_odometry`). Map and odom are taken to differ by a
translation and a yaw, as the global search assumes when it levels a scan with the
odometry. The position moves as before; the orientation is the odometry's at
publication, turned by that yaw. When the base did not tilt between the scan and the
publication, the pose is the same as before. On the default settings this does not
stop the slide: the warmup still accepts it. With `--trusted-global-start-std-m 0.1`
it is what makes the trusted start hold a right fix through a tilt.

**The agreement releases in that run** came at 32.4 s (4.78 → 4.49 m) and 100.5 s
(4.28 → 4.67 m), with fitness 0.050 and 0.151 and inlier ratio 0.945 and 0.880, within the
range of right scans. Both tests of the release are relative to the odometry, and the
odometry carried the wrong pose; nothing in those scans told the wrong place from the
right one. A trusted-start condition would not have stopped them: this start was not
trusted, as no quickstart start is by default. The release was not changed. Its
corrections stayed within 0.4 m in a run that was 4.3-4.8 m off from its first second.

Live, from this branch (one run each): the same parked-cars job started at 18.3 s, after
the step down (median / p95 / max 0.02 / 0.09 / 0.47 m), and with
`--trusted-global-start-std-m=0.1` at 9.1 s, before it (0.02 / 0.14 / 0.56 m); neither
had a release. Three cross-session cases where the release had acted
(`--map-distance-filter-m=0`, one run each) started right at 8.6-10.4 s: EIL_Mix →
EIL_Stairs (p95 0.15 m, max 0.45 m) released once at 112.4 s, 0.32 → 0.00 m; EIL_Box →
EIL_Mask1 (0.10 / 0.46 m) once at 25.4 s, 0.46 → 0.03 m; EIL_Stairs → EIL_Box (0.18 /
0.68 m) had none. Errors before a release are those of the pose published at the scan
before.

Not verified: the live start at the step down itself, since G2's retries set when the
fix is published; the replay used the ground truth as the odometry, not RKO-LIO.

### Defaults with odometry prediction

From v1.13.0, quickstart turns on three settings that were opt-in whenever odometry
prediction is on, under every profile
([quickstart](quickstart.md#defaults-with-odometry-prediction)):
`--seed-correction-window-sec 2.0` (it brings the release agreement of 10 scans),
`--global-nms-radius-m 1.5` (3.0 before) and `--global-consensus-near-alias-samples 3`
(0 before). Without odometry prediction all three keep the old values. (A fourth, the
agreement release of the seed guards, followed later:
[releasing toward the odometry](#releasing-toward-the-odometry-the-agreement-release).)
This is the A/B evaluation behind that choice. Every run had odometry prediction on and used the
default (standalone) profile, which is why the defaults follow odometry prediction and
not a profile.

Measured on v1.12.0, Jazzy, replay at 1x, RKO-LIO odometry with odometry prediction on,
two runs per case and configuration, with the suites' default (standalone) profile and
the settings passed as flags. **A** is the old defaults, **B** the three settings; **C** was B with
`--global-search-engine bbs3d`. Cross-session is
[`go2_jeplo_cross_session.yaml`](../tools/benchmark/suites/go2_jeplo_cross_session.yaml)
(the Large maps settings; A used 3.0 m and no near-alias rule), "Go2 EIL" the four EIL
cases of `go2_jeplo.yaml` on the room-only EIL_Mix map with quickstart's defaults, and
Koide `outdoor_hard_01a` and `02b` of `koide_outdoor.yaml`.

| suite | config | runs | initialized / wrong / manual pose | first pose, median (max) |
|---|---|---|---|---|
| cross-session | A | 32 | 31 / 3 / 1 | 10.8 s (19.8 s) |
| cross-session | **B** | 32 | 29 / 1 / 3 | 9.1 s (14.9 s) |
| cross-session | C (B + bbs3d) | 32 | 31 / 1 / 1 | 16.6 s (38.3 s) |
| Go2 EIL | A | 8 | 8 / 0 / 0 | 11.4 s (13.8 s) |
| Go2 EIL | **B** | 8 | 8 / 0 / 0 | 8.9 s (11.6 s) |
| Koide outdoor_hard | A | 4 | 4 / 0 / 0 | 12.9 s (13.3 s) |
| Koide outdoor_hard | **B** | 4 | 4 / 0 / 0 | 12.6 s (14.8 s) |

"Wrong" is a first pose more than 1 m off (counted among the initialized runs),
"manual pose" a run that used up its global attempts. Per case (run 1; run 2),
cross-session and the cases that changed elsewhere:

| case (map → scans) | A initialized / wrong / manual | B initialized / wrong / manual | A first pose (s) | B first pose (s) | A median / p95 / max xy (m) | B median / p95 / max xy (m) |
|---|---|---|---|---|---|---|
| EIL_Box → EIL_Box | 2 / 0 / 0 | 2 / 0 / 0 | 9.8; 9.6 | 8.8; 8.6 | 0.02/0.05/0.26; 0.02/0.05/0.47 | 0.02/0.04/0.49; 0.02/0.05/0.26 |
| EIL_Box → EIL_Mask1 | 2 / 0 / 0 | 2 / 0 / 0 | 8.0; 9.0 | 9.0; 10.3 | 0.03/0.08/0.81; 0.03/0.11/0.38 | 0.03/0.10/0.46; 0.03/0.10/0.19 |
| EIL_Box → EIL_Mix | 2 / **1** / 0 | 2 / **1** / 0 | 8.8; 10.8 | 8.8; 8.3 | 0.03/1.09/2.07; 0.03/0.14/0.48 | 0.03/0.08/0.39; 0.03/1.67/2.15 |
| EIL_Box → EIL_Stairs | 2 / **1** / 0 | 2 / 0 / 0 | 9.4; 11.9 | 12.1; 11.6 | 1.87/3.88/5.55; 0.02/0.20/1.16 | 0.02/0.15/0.48; 0.02/0.14/0.56 |
| EIL_Mix → EIL_Box | 2 / 0 / 0 | 2 / 0 / 0 | 11.6; 9.6 | 9.1; 9.1 | 0.03/0.08/0.31; 0.03/0.09/0.73 | 0.03/0.15/0.65; 0.03/0.12/1.44 |
| EIL_Mix → EIL_Mask1 | 2 / 0 / 0 | 2 / 0 / 0 | 9.0; 9.5 | 8.5; 9.5 | 0.02/0.07/0.17; 0.02/0.07/0.18 | 0.02/0.06/0.17; 0.02/0.06/0.17 |
| EIL_Mix → EIL_Mask2 | 2 / 0 / 0 | 2 / 0 / 0 | 7.8; 9.8 | 10.0; 8.8 | 0.02/0.05/0.49; 0.02/0.05/0.26 | 0.02/0.05/0.14; 0.02/0.05/0.48 |
| EIL_Mix → EIL_Mix | 2 / 0 / 0 | 2 / 0 / 0 | 9.8; 10.3 | 8.3; 8.8 | 0.02/0.05/0.29; 0.02/0.05/0.27 | 0.02/0.06/0.28; 0.02/0.05/0.29 |
| EIL_Mix → EIL_Stairs | 2 / 0 / 0 | 2 / 0 / 0 | 12.1; 11.9 | 10.4; 7.6 | 0.02/0.61/1.02; 0.02/0.76/1.14 | 0.02/0.12/0.66; 0.02/0.12/0.91 |
| EIL_Stairs → EIL_Box | 2 / **1** / 0 | 2 / 0 / 0 | 12.1; 14.6 | 8.8; 8.6 | 0.06/1.74/2.20; 0.04/0.30/0.39 | 0.04/0.12/0.38; 0.04/0.14/0.39 |
| EIL_Stairs → EIL_Stairs | 2 / 0 / 0 | 2 / 0 / 0 | 8.4; 9.9 | 7.4; 6.9 | 0.02/0.06/0.32; 0.02/0.06/0.49 | 0.02/0.06/0.49; 0.02/0.06/0.53 |
| Long_Stairs → EIL_Box | 2 / 0 / 0 | 2 / 0 / 0 | 19.8; 18.3 | 9.6; 10.8 | 0.26/1.66/2.02; 0.10/1.35/1.72 | 0.08/0.21/0.42; 0.08/0.22/0.36 |
| Long_Stairs → EIL_Mask1 | 1 / 0 / **1** | 0 / 0 / **2** | 15.3; - | -; - | 0.36/0.64/0.76 | - |
| Long_Stairs → EIL_Stairs | 2 / 0 / 0 | 1 / 0 / **1** | 12.4; 15.6 | 14.9; - | 0.23/1.79/2.24; 0.25/1.83/2.24 | 0.05/0.27/0.60 |
| Long_Stairs → Outdoor2 (0-165 s) | 2 / 0 / 0 | 2 / 0 / 0 | 15.3; 12.8 | 12.3; 11.3 | 0.02/0.04/0.16; 0.02/0.04/0.07 | 0.02/0.04/0.07; 0.02/0.04/0.07 |
| Outdoor2 (0-165 s), own map | 2 / 0 / 0 | 2 / 0 / 0 | 13.3; 13.1 | 10.8; 11.3 | 0.02/0.04/0.06; 0.02/0.04/0.06 | 0.02/0.04/0.06; 0.02/0.04/0.08 |
| *Go2 EIL:* EIL_Stairs | 2 / 0 / 0 | 2 / 0 / 0 | 12.4; 12.9 | 11.6; 8.9 | 0.02/0.78/1.17; 0.02/0.67/1.14 | 0.02/0.12/0.42; 0.02/0.12/0.53 |
| *Koide:* outdoor_hard_01a | 2 / 0 / 0 | 2 / 0 / 0 | 12.5; 13.3 | 12.0; 13.0 | 5.10/5.61/7.51; 4.43/4.66/5.17 | 0.11/0.92/1.61; 0.61/1.16/1.86 |
| *Koide:* outdoor_hard_02b | 2 / 0 / 0 | 2 / 0 / 0 | 12.8; 13.0 | 14.8; 12.3 | 0.09/0.45/1.75; 0.09/0.43/1.45 | 0.08/0.32/1.45; 0.09/0.56/2.57 |

What changed:

- **Wrong starts: 3 to 1.** A's three were G2 answers 1.6-1.9 m along the room
  (EIL_Box → EIL_Mix, EIL_Box → EIL_Stairs, EIL_Stairs → EIL_Box), which the 1.5 m
  suppression and the near-alias rule fix. B had no wrong G2 answer: its one wrong
  start (EIL_Box → EIL_Mix run 2, 2.0 m) was a right fix pulled away by the first scans
  after it, the case `--trusted-global-start-std-m` addresses
  ([why](#eil_stairs--eil_box-a-right-start-pulled-onto-the-turned-room-and-the-fix)).
- **Slides along the room** stopped: p95 0.6-1.8 m under A (EIL_Mix → EIL_Stairs,
  Long_Stairs → EIL_Box and EIL_Stairs, the Go2 EIL_Stairs case) against 0.12-0.27 m
  under B. On Koide 01a, A lost the pose at about 113 s in both runs (median 4.4-5.1 m
  from then on); B did not.
- **First pose sooner**: median 9.1 s against 10.8 s cross-session, 8.9 s against
  11.4 s on the Go2 EIL cases.
- **Costs.** On the Long_Stairs map, which lacks the EIL props, B asked for a manual
  pose 3 times in 6 runs (A once): with the 1.5 m suppression the startup sees the
  places along the room next to the right answer, and in those runs no three views
  agreed. The release agreement can hold the odometry for seconds where a release
  would have been right: Koide 02b run 2 reached 2.57 m (max) against 1.45-1.75 m
  while releases were held (48 held in that run; 10-509 per Koide run, none on the Go2
  cases). The window guard rejected
  0-11.6 s of scans per run.
- **bbs3d (C)**: 31 / 1 / 1 cross-session (two manual poses fewer than B; its wrong
  start was 3.3 m off), but the first pose came after a median 16.6 s (max 38.3 s), and
  it asked for a manual pose in 1 of 4 Go2 EIL runs and 1 of 2 Koide runs (A and B:
  none). It stays opt-in.

The Go2 suites and `koide_outdoor.yaml` run with odometry prediction and the default
profile, so they now get these defaults; `go2_jeplo_cross_session.yaml` no longer passes
the 1.5 m radius and near-alias flags (and gains the window guard). To compare with
results up to v1.12.0, add `--seed-correction-window-sec=0 --global-nms-radius-m=3
--global-consensus-near-alias-samples=0` to a suite's `quickstart_args` (for the
cross-session suite's earlier results, only `--seed-correction-window-sec=0`).

**Smoke check of the shipped suites** (this change, one run per case plus a rerun of two;
`go2_jeplo_cross_session.yaml` and `koide_outdoor.yaml` as shipped, standalone profile,
RKO-LIO): every run resolved the three settings from odometry prediction (`Settings:`
line and the head of `quickstart.yaml` say `default with odometry prediction`;
`enable_seed_correction_window_guard: true`, `seed_correction_window_guard_sec: 2.0`,
`seed_correction_guard_release_agreement_scans: 10`; launch `g2_nms_radius_m:=1.5`,
`global_consensus_near_alias_samples:=3`).

| case (map → scans) | initialized / wrong / manual | first pose (s) | median / p95 / max xy (m) |
|---|---|---|---|
| EIL_Stairs → EIL_Box | 1 / 0 / 0 | 6.8 | 0.04 / 0.15 / 0.35 |
| EIL_Box → EIL_Stairs | 1 / **1** / 0 | 7.9 | 0.02 / 1.24 / 2.49 |
| EIL_Box → EIL_Stairs, again | 1 / 0 / 0 | 11.1 | 0.02 / 0.14 / 0.40 |
| Long_Stairs → EIL_Box | 0 / 0 / **1** | - | - |
| Long_Stairs → EIL_Box, again | 1 / 0 / 0 | 13.8 | 0.08 / 0.21 / 0.42 |
| Koide outdoor_hard_02b | 1 / 0 / 0 | 13.8 | 0.09 / 0.55 / 1.89 |

The wrong run started 1.8 m off after two ambiguous retries, with an RKO-LIO
registration loop of 17 s in that run (a cold disk after a restart; EIL_Stairs → EIL_Box
had one of 12 s); its rerun without a stall started right. The manual pose on the
Long_Stairs map is the cost the A/B shows there (every view ambiguous, 6 attempts). Two
earlier Koide attempts were invalid (no odom TF within 30 s while the 2.5 GB bag was
read from a cold disk) and are not counted.

What this does not cover:

- **Sensors and odometry**: only Livox MID-360 sensors (a Go2 with the sensor upside
  down and a handheld rig) and RKO-LIO odometry were measured. The defaults apply to any
  setup with odometry prediction (other LiDARs, wheel or leg odometry, other LIO front
  ends), and those were not measured; odometry that drifts more than RKO-LIO did here
  may make the window guard reject more scans.
- **Profiles**: the A/B runs used the standalone profile. `--profile nav2` and
  `mid360` change other localizer settings (`mid360`: IMU preintegration,
  continuous-time deskew, its scan filter and ranges), and with odometry they get the
  same three defaults without an A/B of their own.
- **Without odometry prediction** nothing changes; the 1.5 m radius alone, without the
  near-alias rule and window guard, was not evaluated, which is why it is not a
  default there.
- Two runs per case and configuration, one machine, one site for the cross-session
  pairs.

## Running it

Build lidar_slam_ros2 (for `rko_lio_odometry.launch.py`) and this package, then:

```bash
export JEPLO_ROOT=/data/jeplo                       # Unitree Go2, upside-down MID-360
export KOIDE_ROOT=/data/koide_hard_localization     # handheld MID-360 outdoors
python3 tools/benchmark/run_benchmark.py tools/benchmark/suites/go2_jeplo.yaml --out results/go2
python3 tools/benchmark/run_benchmark.py tools/benchmark/suites/koide_outdoor.yaml --out results/koide
```

The suites run quickstart with the default (standalone) profile and record
`/pcl_pose`; a suite that runs `--profile nav2` or `mid360` records
`/localization/pose_with_covariance`, where those profiles publish the pose (a suite or
case can set `pose_topic:`).
Each case runs three times by default (`--repeats`, `--case` to select). The run
directories keep every log, the recorded trajectory (`est.tum`), the startup status
stream, and `score.json`. `summary.md` and `results.json` collect the cases.
`--evaluate-only` re-scores existing runs, and `--quickstart` runs a source checkout
instead of the installed package. Runs whose RKO-LIO odometry stalled (a registration
loop over 10 s in its exit profile, e.g. on a cold disk after a restart) are listed
under the tables: the startup then lacks odometry, so re-run them before comparing.

When a suite launches odometry, each run waits up to 30 s (`odometry_tf_timeout_sec`)
for its odom TF on /tf before starting quickstart (still 3 s after the bag at the
earliest), and passes `--odom-tf-prediction --base-frame <child of odom>` unless the
case's `quickstart_args` set them, so the run does not depend on quickstart's own
discovery. A run whose quickstart configuration still has `use_odom_tf_prediction: false`,
or whose odometry never published TF, is stopped and marked invalid (`invalid.txt` in
the run directory): it is not scored, `summary.md` lists it, and the command exits
with 1. Set `expect_odometry: false` in a suite or case to measure a launched odometry
without requiring it. Results before this check (up to #346) include runs that started
without odometry in about 1 in 10 runs; the tables above name them.

### Starts from every scan: the registered pose against the raw cell

Which answer should quickstart's global search give: the raw search cell, or the pose NDT registered
from it (`--refine-global-candidates`, the default after v1.16.1)? A few replays cannot tell, as one
startup differs from the next. So the search answered the scans of a recording offline, and the startup
policy was run from every one of them with quickstart's settings and at most 6 answers. This checks the
search and the policy only: the ground truth served as odometry and levelled the scans.

"v1.16.1" is its grid (points 0.4-2 m above the ground), no registration retry and the raw cell; the "high
grid" is of the points 2-5 m above it ([quickstart](quickstart.md)). "Both" is what quickstart does now.

| recording | starts | setting | < 0.5 m | 0.5-1 m | > 1 m off | manual pose |
|---|---|---|---|---|---|---|
| Go2 EIL_Box and EIL_Mix (JEPLO), map built from EIL_Mix | 561 | v1.16.1 | 413 | 38 | 42 | 68 |
| | | high grid, raw cell | 418 | 46 | 36 | 61 |
| | | high grid, registered pose | 461 | 28 | 3 | 69 |
| | | **both grids, registered pose** | 469 | 30 | 0 | 62 |
| Koide `outdoor_hard_02b` | 217 | v1.16.1 | 44 | 32 | 35 | 106 |
| | | high grid, raw cell | 84 | 25 | 20 | 88 |
| | | high grid, registered pose | 121 | 0 | 5 | 91 |
| | | **both grids, registered pose** | 138 | 0 | 0 | 79 |

A raw cell can lie 1-2 m from where its scan registers. Two raw cells had to agree within 2 m only, which
holds the right place and a similar one next to it; registered poses must agree within 0.5 m. Neither grid
finds every place the other does: started live at the head of `outdoor_hard_02b`, the low grid alone found
it in 6 of 6 runs, the high grid alone in 3 of 6 (no wrong start). (Go2 with both grids: computed by
merging the answers of the two.)

Replayed live with both grids and the registered pose:

- 6 starts at the head of `outdoor_hard_02b`: all within 0.11 m; a search took 2.0-2.3 s (1.0-1.7 s with one
  grid).
- 8 starts at four points of the two Go2 recordings: 7 within 0.06 m, one asked for a manual pose.
- 3 full replays of the covered LiDAR (Koide `outdoor_kidnap_a`): the gate was never open with the pose more
  than 2 m off. Two recovered from all three covers, the gate open again 17-26 s after uncovering; the third
  from the first cover only in time. A search while recovering took 8-11 s on 4 vCPUs.

### Odometry faults in a replay

`--odom-fault ARGS` (or a case's `odom_fault: [ARGS]`) injects a fault into the
odometry the localizer reads. The odometry then publishes its TF as
`odom_raw -> odom_raw_base` (the launch arguments `odom_frame` and `base_frame`, so it
must take its extrinsics from parameters, as the RKO-LIO suites do) and
`tools/benchmark/odom_fault.py` republishes each transform as `odom -> livox_frame`
(the case's `odom_fault_base_frame`) moved by the fault, about the robot's position
when the fault starts:

- `--at SEC` (from the bag's first stamp) `--step-x M --step-y M --step-yaw-deg DEG`:
  the odometry jumps and keeps the offset;
- `--drift-speed M_S --drift-heading-deg DEG --drift-yaw-rate-deg DEG_S --duration SEC`:
  the offset grows for that long, then is held.

```bash
python3 tools/benchmark/run_benchmark.py tools/benchmark/suites/koide_outdoor.yaml \
  --out results/koide_step --case outdoor_hard_02b --odom-fault '--at 145 --step-y 0.8'
```

The offset applied at each odometry stamp is in `odom_fault.csv` in the run directory.
Both frames are renamed on purpose: with only the odom frame renamed, the sensor frame
has two parents on /tf (`odom_raw` and `odom`), the localizer's lookups alternate between
them, and the odometry seeds were 2-7 times less accurate on Koide (median error of the
seed's motion between two scans 0.03-0.10 m against 0.014 m). Relayed this way it is
0.015 m, as without the relay.

Datasets:

- JEPLO (Unitree Go2): <https://huggingface.co/datasets/ASIG-Lab/JEPLO-Dataset>
  (formerly `ASIG-X/JEPLO`, which returned 404 on 2026-10-11). The suite uses
  `bags_pc2_merged`, `gt` and, for Long_Stairs and Outdoor*, maps built from the same
  sequence (`maps_loc`). Ground truth covers the 10 m x 4 m capture area. The
  dataset now ships only the raw bags (`bags/`, Livox `CustomMsg` at 20 Hz) and `gt/`;
  rebuild the other two as below.
- Koide et al., hard localization: the outdoor MID-360 sequences with
  `map_outdoor_hard.ply` / `map_outdoor_kidnap.ply`. The kidnap sequences cover the
  sensor and carry it elsewhere.

### Rebuilding the JEPLO bags and self maps

`jeplo_to_pc2_bag.py` writes `PointCloud2` bags at 10 Hz, two sweeps per cloud,
stamped mid-sweep, with absolute per-point times (which `rko_lio_jeplo.yaml`
expects). The self maps accumulate the bag along RKO-LIO's own trajectory and move
it into the ground-truth frame. RKO-LIO's error on returning to the capture room
after 250-700 s is 2-4 cm on these sequences.

```bash
python3 tools/benchmark/jeplo_to_pc2_bag.py $RAW/bags/Long_Stairs $JEPLO_ROOT/bags_pc2_merged/Long_Stairs
# rko_lio_jeplo.yaml plus lidar_topic, imu_topic, base_frame: livox_frame,
# bag_path, dump_results: true, results_dir, under /**: ros__parameters
ros2 run rko_lio offline_node --ros-args --params-file long_stairs_rko.yaml
python3 tools/benchmark/build_map_from_odometry.py --bag $JEPLO_ROOT/bags_pc2_merged/Long_Stairs \
  --trajectory <results_dir>/Long_Stairs_0/Long_Stairs_tum_0.txt --out /tmp/Long_Stairs_odom.pcd
python3 tools/benchmark/align_map_to_ground_truth.py --map /tmp/Long_Stairs_odom.pcd \
  --trajectory <results_dir>/Long_Stairs_0/Long_Stairs_tum_0.txt \
  --ground-truth $JEPLO_ROOT/gt/Long_Stairs.txt --out $JEPLO_ROOT/maps_loc/Long_Stairs/map.pcd
```

These maps are not the ones the 2026-10-06 results above used.

### The Go2 map

The EIL_* cases localize the way a user would: on a lidar_slam_ros2 map of another
run, EIL_Mix, moved into the ground-truth frame by fitting its trajectory to the
ground truth (residual 0.09 m, the SLAM trajectory's own error):

```bash
bash <lidar_slam_ros2>/scripts/run_rko_lio_graph_autoware_dogfood.sh \
  --bag $JEPLO_ROOT/bags_pc2_merged/EIL_Mix --lidar-topic /livox/lidar --imu-topic /livox/imu \
  --lidarslam-param <lidar_slam_ros2>/lidarslam/param/lidarslam_mid360_rko_graph.yaml \
  --rko-param tools/benchmark/suites/rko_lio_jeplo.yaml \
  --output-dir maps/eil_mix --wait-for-offline-completion --skip-viewer --base-frame base_link
python3 tools/benchmark/align_map_to_ground_truth.py --map maps/eil_mix/map.pcd \
  --trajectory maps/eil_mix/traj_raw.tum --ground-truth $JEPLO_ROOT/gt/EIL_Mix.txt \
  --out maps/eil_mix_gt/map.pcd
export JEPLO_LIDARSLAM_MAP=$PWD/maps/eil_mix_gt/map.pcd
```

The dataset's own leave-one-out maps (`maps_loo_*`) are not used: their floor is
smeared over 0.7 m (-0.4 to +0.3 m), so the occupancy grid generated for global
search marks almost the whole room as occupied, and initialization fails or lands on
the wrong pose. A map from lidar_slam_ros2 of the same room has its floor within 0.1 m.

## Autoware Istanbul (vehicle, preset replay)

A second, narrower benchmark for a car at up to 21 m/s on grades: the localization bag
of the [Autoware Istanbul urban
evaluation](https://docs.autoware.org/main/simulation-evaluation/components_evaluation/localization_evaluation/urban-environment-evaluation/)
replayed through `param/istanbul_gtsam_smoother.yaml`, with the bag's twist and no
odometry. Unlike the runs above it does not go through the quickstart and does not
initialize globally: each run starts from the GNSS pose at the window start and is
scored against `/sensing/gnss/pose_with_covariance`, interpolated at each pose stamp.

```bash
gdown 1WPWmFCjV7eQee4kyBpmGNlX7awerCPxc -O "$ISTANBUL/map/"
gdown 1yEB5j74gPLLbkkf87cuCxUgHXTkgSZbn -O "$ISTANBUL/localization_bag/"
ros2 bag reindex "$ISTANBUL/localization_bag" -s sqlite3
python3 tools/benchmark/istanbul_prepare.py "$ISTANBUL/localization_bag" /tmp/istanbul_fixture
# one window through one workspace
python3 tools/benchmark/istanbul_replay.py --ws WS --fixture /tmp/istanbul_fixture \
  --bag "$ISTANBUL/localization_bag" --map "$ISTANBUL/map/pointcloud_map.pcd" \
  --start 2300 --duration 120 --out /tmp/istanbul_run
# a baseline and a candidate workspace, three windows, three runs each
python3 tools/benchmark/istanbul_compare.py --base-ws BASE_WS --cand-ws CAND_WS \
  --fixture /tmp/istanbul_fixture --bag "$ISTANBUL/localization_bag" \
  --map "$ISTANBUL/map/pointcloud_map.pcd" --out /tmp/istanbul_compare
```

`--set KEY=VALUE` overrides a preset parameter (`--cand-set` for the candidate only);
the preset is read from the checkout that holds the tools. Set `ROS2_CLI` and
`ROS_PYTHON` when `python3` is not the interpreter the ROS distro was built for.

| Window | Bag time | Why |
| --- | --- | --- |
| A | 0-60 s | parked for 15 s, then up to 10 m/s |
| B | 2820-2970 s | sustained 6-10 % grades |
| C | 2300-2420 s | the fastest climb, 4-5 % at up to 21 m/s |

Median horizontal RMSE of three runs on 2026-11-01 (4 vCPUs): 0.23, 0.75 and 0.46 m, at
8.9-10 poses/s (the scans arrive at 10 Hz; median alignment 11-12 ms); how they were
reached is in
[experiments/istanbul_ndt_tracking](../experiments/istanbul_ndt_tracking/README.md).
Results before then (0.25, 0.87 and 0.50 m at 1.6-3.6 poses/s on 2026-10-28) ran an
unoptimized NDT_OMP
([Unoptimized ndt_omp](../experiments/istanbul_ndt_tracking/README.md#unoptimized-ndt_omp)).
`score.json` and the `istanbul_compare.py` summary also report the alignment cost: the
share of the window's scans that were aligned, the alignment time and the registration
iterations.

`istanbul_dropout_replay.py` runs a window with LiDAR dropouts through the localizer
and the safety gate and reports detection, stop and resume times and the error after
each dropout ([runtime.md](runtime.md#lidar-dropouts-on-a-public-dataset)); with
`--kidnap` and `--recovery` it also runs G2 and the reinitialization supervisor
([runtime.md](runtime.md#a-kidnap-on-a-public-dataset)).

`param/istanbul_small_gicp.yaml` is the same preset with `registration_method:
SMALL_GICP` (needs small_gicp, e.g. `ros-jazzy-small-gicp-vendor`; pass `--preset
istanbul_small_gicp.yaml`). On 2026-10-28 it gave 0.26, 0.76 and 0.45 m at 8.0-9.5
poses/s, about as the optimized NDT_OMP preset does now; the NDT_OMP preset it was
compared with then (0.26, 0.91 and 0.54 m at 1.3-3.1 poses/s) ran unoptimized. On the
online Koide `outdoor_hard_02b` check, SMALL_GICP failed all five runs (88-93%
coverage, 0.32-0.41 m RMSE) where NDT_OMP passed all four. It slows down off the map
and misses clouds there, so NDT_OMP stays the default. Most of its RMSE gap comes from
the off-map stretch the odometry carries, which says nothing about the backend; outside
it the gap is 0.192 against 0.177 m
([experiments/koide_backend_comparison](../experiments/koide_backend_comparison/README.md)).

What to keep in mind with this bag (`istanbul_prepare.py` and `istanbul_replay.py`
handle the first three):

- **Header stamps are 2,371,531.4 s (27 days) before the bag's receive time.** The bag
  carries its own `/clock` in the header time base: it is played instead of `--clock`,
  and window starts are mapped through the clouds' stamps.
- **The first GNSS message is stamped 6.3 s after the first cloud**, and the first
  messages repeat a stale pose 1.9 m and 146° off the next ones; they are dropped.
- **GNSS drops out during 750-1030 s and 3020-3215 s** (sigma up to 92 m); windows there
  have neither a usable start pose nor a usable reference.
- **The GNSS orientation is about 2° off the direction of travel** (median -2.26° over
  the bag), so yaw RMSE against it carries that bias, and dead reckoning from the GNSS
  initial yaw drifts sideways.
- The localizer reads `/localization/util/downsample/pointcloud` (1500 points,
  `base_link`) and `/localization/twist_estimator/twist_with_covariance`, which matches
  the GNSS-derived speed and yaw rate within 0.05 m/s and 0.002 rad/s. Grades reach
  9.6 % where GNSS is accurate (z from -65 to +177 m over the route).

## Boreas (vehicle, preset replay)

A third preset replay, with LiDAR, IMU and ground truth: the
[Boreas dataset](https://www.boreas.utias.utoronto.ca/) (Burnett et al., 2023), read
from the public bucket `s3://boreas`. A car drives the same Toronto route on many
days. One sequence is the localization run, and the map is built from another day's
scans at their ground-truth poses. Like Istanbul it starts from the ground-truth pose
and does not go through the quickstart. The published `/pcl_pose` is matched to the
ground-truth lidar pose with the same stamp, without alignment.

```bash
# the first 120 s of boreas-2021-09-02-11-42, a map from boreas-2020-11-26-13-58
# (~11 min, 1.7 GB; scans are downloaded and voxel-downsampled on the way)
python3 tools/benchmark/boreas_prepare.py /tmp/boreas_fixture --duration 120
python3 tools/benchmark/boreas_replay.py /tmp/boreas_fixture /tmp/boreas_run --ws WS
```

`boreas_prepare.py` writes the bag, `map.ply` and `reference.tum`:

- **The bag** holds `/velodyne_points`, voxel-downsampled to 0.25 m, and `/imu/data` at
  200 Hz. The IMU comes from `applanix/imu_raw.csv`, which keeps gravity, rotated
  into the lidar frame.
- **The map** holds the other run's scans within 60 m of the window's path, every 2 m,
  at their ground-truth poses, thinned to 0.3 m.
- **The fixture has no twist.** The post-processed ground-truth velocity is not a
  runtime input. The dataset's wheel encoder and raw IMU can give one:
  [the whole drive with a twist](edge_vehicle.md#boreas).

`boreas_replay.py` runs `param/boreas_ndt_velodyne.yaml` with the fixture's map, the
first ground-truth pose, and `base_frame_id: velodyne`. `--set KEY=VALUE` overrides a
preset parameter. It writes `summary.json` with the RMSE, its horizontal and z parts,
p95 and max error, the RMSE per 20 s, and the share of scans aligned and accepted.

The window covers parking-lot maneuvers, including a U-turn of 208° in 10 s, then city
streets at up to 9.7 m/s. On 2026-11-02, with 4 vCPUs:

| Preset | Runs | RMSE m | Horizontal / z RMSE m | p95 / max error m | Scans accepted |
| --- | --- | --- | --- | --- | --- |
| `boreas_ndt_velodyne.yaml` | 3 | **0.132** (all three) | 0.126 / 0.041 | 0.24 / 0.41 | **100%** |
| the same before this change | 1 | 53.2 | 53.2 / 0.65 | 92.9 / 95.9 | 1% |

The RMSE per 20 s stays between 0.07 and 0.17 m. The three runs are identical, because
every scan is aligned.

Over the first 600 s (`--duration 600`: 4.3 km, 5786 scans, a map of 20.9 M points from
3189 scans; 11 GB, about an hour to prepare), on 2026-11-02:

| Setting | Runs | RMSE m | Horizontal / z RMSE m | p95 / max error m | Scans processed |
| --- | --- | --- | --- | --- | --- |
| `boreas_ndt_velodyne.yaml` | 2 | **0.105** (both) | 0.097 / 0.042 | 0.20 / 0.41 | 99.9%, 100% |
| with `use_imu_preintegration: true` | 2 | **0.098**, 0.099 | 0.089-0.090 / 0.042 | 0.18 / 0.39 | 98.8%, 99.3% |

- **The preset holds over the longer window.** The RMSE per 20 s stays between 0.05 and
  0.17 m. The first 120 s, with the parking-lot maneuvers, hold the worst bins
  (0.07-0.17 m); after them no bin exceeds 0.15 m, so the whole scores lower than its
  start.
- **The IMU preintegration helps here too.** It lowers the RMSE in 27 of the 30 bins,
  only horizontally, and seeds all but 6 of the scans.
- **The unprocessed scans were dropped by the cloud queue, under load.** These runs
  overlapped a download.
  - **Where:** the dropped scans fall in the dense stretches, such as 84-96 s and
    104-116 s, where 4600-4900 points remain after filtering against 2700 elsewhere.
  - **Without the IMU** the node keeps up there on 4 vCPUs: over the first 120 s its
    pose lags `/clock` by 0.12 s at p95 and 0.23 s at most.
  - **With it** the lag was 0.46-0.70 s at p95 and 0.75-0.92 s at most, close to the
    10-scan `cloud_queue_depth` (about 1 s). Four such runs lost no scan. Since the
    smoother's anchor carries its residual, an update takes about half the time.
    Three runs since then lag 0.25-0.59 s at p95 and 0.56-0.83 s at most, so from run
    to run the lag varies about as much as the fix changes it
    ([experiments/imu_smoother_solve](../experiments/imu_smoother_solve/README.md#the-anchor-never-let-it-converge)).
  - **`ndt_num_threads: 8` on 4 vCPUs is not a loss.** With 4 threads the alignment
    takes 1-2 ms longer. With two cores kept busy, 36-43 more scans drop (1107
    against 1143 without the IMU, 1048 against 1091 with it), since more threads keep
    a larger share of the CPU.
  - **The deskew is off.** With the preintegration on, the default `relative_motion`
    deskew took the IMU smoother's poses and ran on about 45 000 points a scan. That
    accounted for the 3-4 ms longer scan preparation. It changed nothing: with it off
    the preintegration still scores 0.127 m, so the gain comes from the IMU seed. The
    preset now sets `use_continuous_time_deskew: false`. Without the IMU the deskew
    never ran (`continuous_time_deskew_imu_preintegration_disabled`), and the preset's
    trajectory is byte-identical.
  - **With two cores kept busy** the lag reaches 1.3 s, and the queue drops the oldest
    scans: 74 of 1158 with the IMU, 15 without.
  - **NDT_OMP's fix takes most of that lag away**
    ([ndt_omp_ros2 #15](https://github.com/rsasaki0109/ndt_omp_ros2/pull/15)). Two pairs
    of runs with two cores kept busy were alternated back to back, before and after it,
    on 2026-11-03:

    | Two cores kept busy | Lag p95 | Lag max | `alignment_time_sec` mean | Scans dropped |
    | --- | --- | --- | --- | --- |
    | with the IMU, before #15 | 0.58-0.77 s | 0.90-1.16 s | 35.8-36.2 ms | 0, 0 |
    | with the IMU, with #15 | 0.12-0.16 s | 0.34-0.41 s | 24.1-25.9 ms | 0, 0 |
    | without the IMU, before #15 | 0.17-0.18 s | 0.40 s | 36.9 ms | 0, 7 |
    | without the IMU, with #15 | 0.11-0.12 s | 0.23 s | 26.9-28.5 ms | 0, 0 |

    The RMSE did not change (0.127 m with the IMU, 0.132-0.133 m without). In this
    session even the runs before #15 dropped few scans, so it is the lag that shows the
    difference. The IMU runs no longer approach the 10-scan queue. Without load, the
    IMU run's lag is 0.06 s at p95 with #15 and 0.08 s before it.
  - **Not the transport:** a second subscriber with the same QoS received every cloud.
  - **The preset run that lost 6 scans** lost them the same way; its RMSE is the same.

What to keep in mind with this dataset (`boreas_prepare.py` handles the first three):

- **The ground-truth rotation is `(Rz(heading) Ry(pitch) Rx(roll))^T`.** With the active
  `Rz Ry Rx` of the removed converter, two scans 3 s apart overlap at 0.06 instead of
  0.54, and a map built from them is wrong.
- **The point `time` field is seconds from the scan stamp** (−0.052 to +0.052 s), which
  is mid-sweep, not microseconds.
- **The bag plays each cloud at its stamp, mid-sweep.** A driver publishes it after the
  sweep, about 52 ms later. So at a scan's callback the IMU covers only half its sweep:
  the gyro `imu_pose_history` deskew reports `pose_history_ends_too_early` on every
  scan and never runs.
- **Timings drift between sessions.** On the same 4-vCPU container the preset, with a
  byte-identical trajectory, aligned in 31.1 ms on average in one session and 20.1 ms in
  another. Compare timings only between runs made back to back.
- **NDT_OMP aligns faster since
  [ndt_omp_ros2 #15](https://github.com/rsasaki0109/ndt_omp_ros2/pull/15).** Run back
  to back, the preset aligned in 12.2-12.4 ms on average with it and 18.1-19.1 ms
  without, with a byte-identical trajectory. The runs above predate it
  ([experiments/ndt_alignment_cost](../experiments/ndt_alignment_cost/README.md#inside-align-false-sharing)).
- **`imu.csv` is post-processed and has gravity removed.** `imu_raw.csv` keeps it, in the
  Applanix frame turned by 180° about (1, −1, 0)/√2. In the lidar frame its yaw rate
  follows the ground-truth heading rate with correlation 1.0. Parked, it reads
  (0.094, 0.323, 9.794) m/s² against (0.092, 0.327, 9.801) from the ground-truth
  attitude.
- **The ~1 MB clouds need a reliable subscription.** With the best-effort sensor QoS,
  38 of 97 scans arrived (`qos_overrides` in the preset).
- **Gaps used to cost the most.** The seed advanced the last pose by one scan's
  motion. After a 0.6 s gap at 9.5 m/s it was 5 m behind, and NDT locked 4 m back
  along the road. It is now scaled to the time since the last pose
  (`previous_delta_max_extrapolation_sec`). With 0.6 s dropped every 10 s the window
  scores 0.132 m, as without gaps, against 0.8-6.3 m before
  ([experiments/previous_delta_time_scaling](../experiments/previous_delta_time_scaling/README.md)).
  The preset still reuses each 100 m target for 10 m and builds the next one in the
  background, with a 60 m scan range, so a scan does not wait for one.
- **The IMU preintegration helps a little; the legacy `use_imu` deskew broke the
  run.** With `--set use_imu_preintegration=true` the window scores 0.127 m (twice),
  with every scan processed; before the smoother's solve went sparse it skipped one
  scan in five. With
  `use_imu: true` it scored 1.7 m, with 6% of the scans accepted: that deskew
  integrated gravity, and was removed in 1.8.0. With both, the IMU callback used to wait behind every
  registration; it now has its own callback group
  ([imu_estimation.md](imu_estimation.md#validation-state-honest-limits)).

### Global initialization on a 1 km square map

This ROS 2 Jazzy run used the [Boreas dataset](https://www.boreas.utias.utoronto.ca/).
The map used 521 scans from `boreas-2020-11-26-13-58`, selected at 8 m spacing
along the route. Returns between 2 and 75 m were thinned to 0.35 m voxels and
clipped to the local ENU bounds x = −1350 to −350 m, y = 900 to 1900 m. The
binary PLY held 5,499,200 points along the surveyed roads. With the Boreas
preset, the node reached `active` 2.1 s after process start, with a peak RSS of
406 MiB. The 0.2 m occupancy grid was 5000 × 5000 cells.

Query scans came from the separate `boreas-2021-09-02-11-42` run, at 344.402,
368.979, 387.439, 415.854, 445.514, 470.506, and 491.351 s from its first LiDAR
scan. Returns within 80 m were thinned to 0.25 m voxels and levelled using
ground-truth roll and pitch. The local search used a 140 m square occupancy
window centred 10 m east, west, north, or south of the true position, clipped at the map
boundary. BBS used up to 512 points from −0.5 to 4 m in the levelled scan and
searched all headings at 5° steps. NDT refined and ranked 16 candidates with a
60 m scan range, and seeded their height at 1.66 m above the estimated ground.
The direct NDT comparison used the true height and heading with the same four
XY offsets.

Success here means the single-scan result had position error below 2 m and yaw
error below 0.05 rad (2.9°). The BBS rows use the highest-ranked candidate.

| Method | Success | Position error | Median query time |
| --- | ---: | --- | ---: |
| Direct NDT from a 10 m offset | 0/28 | 9.45 m median over all trials | |
| BBS near the 10 m offset, then NDT | 24/28 | 0.11 m median among successes | 8.3 s |
| Full-map BBS with no prior, then NDT | 6/7 | 0.11 m median among successes | 59.4 s |

All four local-search misses came from the same scan at 445.514 s. It was
about 41 m from the map boundary, and about 11% of the points within the 60 m
scoring range lay outside the map. BBS ranked a pose within 0.6 m horizontally
of the truth first for all four offsets. NDT refined that pose to within 3 cm, but its
fitness was about 13.2, so other poses ranked above it. The full-map query
ranked a pose about 810 m away first. At the true pose, removing the points
outside the map reduced the NDT fitness from 13.19 to 0.13. Rerunning the east
offset with the scan capped at 35 m put the correct candidate first with
0.12 m error.

In a separate Quickstart check, the east-offset window at 415.854 s initialized
from two distinct real scans with 0.08 m error. At the boundary site, Quickstart
rejected the candidates and requested manual initialization after six
queries. These checks used held scans and cover initialization. Continuous
tracking after initialization was outside this run.

### Soak and fault injection

`soak_replay.py` runs one localizer for an hour on the 120 s fixture, played lap after
lap at 1x. Each lap's stamps and `/clock` are shifted past the laps before it, and an
`/initialpose` at the ground-truth start pose begins every lap after the first. Every
5 s it samples the node's resident memory, CPU use and threads from `/proc`.
`--fault KIND@LAP:START[+DURATION]` injects a fault into one lap: `lidar` or `imu`
drops those messages, `stall` stops the node (SIGSTOP, then SIGCONT), `reinit` sends
`/initialpose` at the ground-truth pose there, while moving. `--wrap` runs the node
under a profiler such as heaptrack.

```bash
python3 tools/benchmark/soak_replay.py /tmp/boreas_fixture /tmp/boreas_soak --ws WS \
  --minutes 60 --set use_imu_preintegration=true
python3 tools/benchmark/soak_replay.py /tmp/boreas_fixture /tmp/boreas_faults --ws WS \
  --minutes 20.4 --set use_imu_preintegration=true \
  --fault lidar@1:50+1 --fault lidar@2:50+5 --fault stall@5:50+2 --fault reinit@7:60
```

`summary.json` holds each lap's RMSE, max error, accepted scans, alignment time and pose
latency, the memory trend, and per fault the largest error from its start to 10 s after its end, the
time from its end until the error stays under 0.5 m for the rest of the lap, and the
RMSE after that.

An hour with `use_imu_preintegration: true` on v1.8.0, with 4 vCPUs, on 2026-11-07:

- **Tracking does not wear down.** All 29 laps score 0.127 m RMSE, 0.36 m at most, and
  every scan is accepted. The alignment takes 7.8-9.2 ms at the median and 23-31 ms
  at p95 in every lap. CPU use averages 74% of one core, with 43 threads.
- **Resident memory climbs from 1.5 to 1.9 GB, 2.2 GB at most, but nothing leaks.**
  Under heaptrack the heap in use bottoms out at 403-426 MB in every half lap for
  12 minutes, and peaks at 1.1-1.3 GB. glibc keeps what is freed across its malloc
  arenas: with `MALLOC_ARENA_MAX=2` the same hour stays at 0.9-1.1 GB.

Since then the node keeps no older registration targets alive, sizes the local-map crop
to its points, and limits glibc to two malloc arenas. Five laps each, with
`use_imu_preintegration: true`, on 2026-11-07:

| Build | Resident memory, max | Lowest in each lap | Heap in use (heaptrack) | Alignment median / p95 |
| --- | --- | --- | --- | --- |
| v1.8.0 | 2.0 GB | 1.3-1.6 GB | 0.40-1.3 GB | 8.0-9.2 / 24-31 ms |
| now | **0.82 GB** | **0.62-0.66 GB** | 0.28-0.69 GB | 8.1-9.0 / 24-28 ms |

- **The heap peaked with the local-map crops.** Eight older targets were kept alive,
  each a crop of the dense map of up to 1.4 million points in a buffer grown to 2.5
  million (79 MB). Freed, they halve the heap's peak.
- **The resident memory follows the arenas.** The smaller heap alone left it at
  1.5-2.2 GB; two arenas take it down, for 2-6% more of one core (83% against
  85-89% in the same session).
- **`MALLOC_ARENA_MAX` in the environment still wins.** The limit is set in
  `lidar_localization_node`; a component loaded into another container needs
  `MALLOC_ARENA_MAX=2` in that container's environment.

Faults 50 s into a lap, at 5-8 m/s, on v1.8.0 with `use_imu_preintegration: true`:

| Fault | Poses published during it | Largest error | Back under 0.5 m after |
| --- | --- | --- | --- |
| none (laps 0 and 8) | | 0.36 m | |
| LiDAR gap, 1 s | 0 | 0.24 m | 0.02 s |
| LiDAR gap, 2 s | 0 | **8.6 m** | 1.6 s |
| LiDAR gap, 5 s | 0 | no pose for the rest of the lap | never |
| LiDAR gap, 30 s | 0 | no pose for the rest of the lap | never |
| IMU gap, 10 s | 96 | 0.29 m | 0.05 s |
| node stopped, 2 s | 19 | 1.5 m | 0.06 s |
| node stopped, 10 s | 19 | **54 m** | never |
| `/initialpose` while moving | | 0.28 m | 0.05 s |

- **After more than 1 s without an accepted scan the IMU seed is dropped.** Its window
  runs from the last accepted scan, and above 1 s the seed falls back to the previous
  scan's motion, which advances at most 1 s. After the 5 s gap the seed had moved
  6.2 m of the 33.4 m driven, every scan was rejected, and the reinitialization
  request came 19 s later.
- **A wrong alignment can pass `score_threshold: 6`.** The poses more than 1 m off
  were accepted at fitness 0.5-5.9 with 50-74% of the points within 0.5 m of the map,
  against 96% at the median when tracking (85% at the 1st percentile).
  `min_inlier_ratio: 0.8` rejects them, but then the laps with the 2 s and 5 s gaps
  and both stops publish no pose after the fault either.

Since then the preset sets `min_inlier_ratio: 0.8`, and a rejected scan past the IMU
window is aligned once more from the IMU prediction, up to 10 s. On 2026-11-07:

| Fault | Poses published during it | Largest error | Back under 0.5 m after |
| --- | --- | --- | --- |
| LiDAR gap, 2 s | 0 | 0.25 m | 0.06 s |
| LiDAR gap, 5 s | 0 | 0.28 m | 0.07 s |
| LiDAR gap, 30 s | 0 | no pose for the rest of the lap | never |
| node stopped, 2 s | 0 | no pose for the rest of the lap | never |
| node stopped, 10 s | 0 | no pose for the rest of the lap | never |

- **The gaps of 2 and 5 s recover on the first scan after them.** That scan's
  previous-scan seed is rejected, and the retry from the IMU, over a 2.1 and a 5.1 s
  window, is accepted with 98-99% inliers. Both laps score 0.126-0.127 m RMSE, like
  the laps without a fault.
- **No wrong pose is accepted in any lap.** The longer faults end in a
  reinitialization request 14-18 s later.
- **The stops lose IMU samples too.** In the second after the node resumes, 5-15
  samples arrive per scan instead of 21, so the prediction no longer covers the window
  and there is nothing to retry from.

Since then a stop of 2 s recovers too. On 2026-11-08, twice each:

| Fault | Poses published during it | Largest error | Back under 0.5 m after |
| --- | --- | --- | --- |
| node stopped 2 s, 50 s into the lap, in a turn | 17-18 | 0.24 m | 0.06 s |
| node stopped 2 s, 30 s into the lap | 19 | 0.27 m | 0.04 s |
| node stopped 10 s | 0 | no pose for the rest of the lap | never |

- **The IMU gap stayed in every window.** A window starts at the last accepted scan,
  and a gap of more than 0.5 s between IMU samples broke its coverage, so after a stop
  no IMU prediction was made again: `imu_integrated_sample_count` stayed 0 while 18-31
  samples arrived per scan. For the retry, the sample before a gap is now held across
  it, up to the retry's 10 s.
- **Held across a turn, that prediction is short of it.** The 2 s stop at 50 s falls in a
  turn tightening from 5 to 12 deg/s. Its first retry was 8 deg short in yaw and 0.73 m
  off, and aligned with 67% inliers; turned by -4 to -12 deg it aligned with 98%, 3 cm
  from the reference, while turned the other way it never passed 63%. A rejected
  bridged retry is now aligned again turned by -6, 6, -12 and 12 deg, within 3 s of
  the last accepted scan, and the best that passes the gate is taken.
- **After 10 s the prediction is metres and 20 deg off,** beyond that search. The node
  rejects every scan and requests reinitialization, as before. With the global
  localization recovery nodes beside it (`--companion`), it does not recover either:
  their map-wide search misses there and answers in 18-21 s
  ([global localization](global_localization.md#on-the-boreas-fixture-after-a-10-s-stop)).

#### Under a memory limit

With the node alone in a memory cgroup, `--wrap` set to a script that writes its PID
into the cgroup's `cgroup.procs` and runs the node, on 2026-11-08, with
`use_imu_preintegration: true` and the preset's former 100 m crop:

| Memory limit | Result |
| --- | --- |
| 1 GB | an hour, 29 laps at 0.127 m RMSE, every scan accepted; 890 MiB at most, and the limit was never reached |
| 768 MB | killed 105 s into the first lap |
| 640 MB | killed at 95 s |
| 512 MB | killed at 80 s |

- **The peak comes with the dense stretch.** The kills fall where 1.4 million map
  points lie within the crop, as the heap's peak did. With `local_map_async_rebuild`
  the node holds a second target while it builds the next one.
- **The crop radius sets the peak** (troubleshooting:
  [The Node Is Killed for Memory](troubleshooting.md#symptom-the-node-is-killed-for-memory)).
  With the 80 m crop the preset now uses, an hour under 800 MB passed: 29 laps at
  0.127 m, 765 MiB at most, pose latency 57 ms at p95 and 222 ms at most. The cgroup
  reached its limit 4070 times and gave up page cache each time; nothing was killed.
  Without the IMU the 80 m crop scores 0.132 m like the 100 m one and peaks 75 MiB
  lower; the trajectories differ by 1.8 cm at most (3.0 cm with it).
- **The lowest memory of each lap rises over the hour**, by 50-100 MB, from 600-610
  to 660-710 MB with the 100 m crop and from 574 to 609-628 MB with the 80 m one.

Since then the node frees a replaced registration target before it builds the next
one, and returns the freed memory to the OS:

- **Three crops were alive during a rebuild.** heaptrack over one lap with the 80 m crop
  put 110 MB of crops in the 547 MiB peak: the one in use, the replaced one, still held
  by the spare registration objects with its search tree, and the new one. The next
  target is now built on fresh objects, and the replaced one is freed before the crop.
- **glibc kept what was freed.** It returns only the top of each heap, and a target is
  freed in the middle of it. With `malloc_trim` every 5 s (an `LD_PRELOAD` shim) the
  lowest memory of each lap stayed at 378-400 MB for an hour. The node now trims once
  a target change freed memory, at the end of that scan's callback: a trim takes 1.4 ms
  at the median and 15 ms at most.
- **An hour under 800 MB:** 29 laps at 0.127 m, 576 MiB at most (765 MiB before), the
  lowest memory of each lap 329-339 MB (580-632 MB before), and the limit never reached
  (4070 times before).
- **One lap each, alternated with the build before, three times:** 525-539 against
  613-652 MiB at the peak, the same alignment time (9.5-9.8 against 9.4-10.0 ms at the
  median) and RMSE, and pose latency 58-59 against 55-57 ms at p95: once per target
  change, the next scan waits for the trim.

`summary.json` also holds each lap's pose latency: from publishing a cloud to receiving
its pose, at the median, p95 and most, and how many poses came over 200 ms late.


## Dynamic obstacles

People, cars and trucks that are not in the map: how much of the real data they take
up, a stress test that adds them to real scans with ground truth, what fails, and the
map-distance prefilter that fixes the tracking failures
([troubleshooting](troubleshooting.md#symptom-tracking-is-lost-among-people-and-vehicles-dynamic-obstacles)).
Measured 2026-11-26 on `main` at `2ad59eb` and on this change, Jazzy, 4 vCPUs, one run
per cell; the G2 startups [below](#g2-startup-among-obstacles) later that day, 3 seeds
per cell.
Re-measured on 2026-11-29 with the quickstart defaults of then, and a fix for the Koide
crowd losses ([below](#re-measured-with-the-quickstart-defaults-of-2026-11-29)).

The Koide runs of the first measurement placed every obstacle 1.2 m too high: the
injector took the sensor height from the scan, and the upright MID-360 1.3 m up sees no
ground within about 10 m, so it found 0.12 m. Pedestrians stood with their feet near
the sensor and their heads 2.9 m above the real ground. The injector now takes the
height from the map when it has one (1.30 m there). The Koide startups below are
re-measured; the Koide tracking rows are marked where they are not.

### In the real data

The share of scan points farther than 0.5 m and 1 m from the map at the ground-truth
pose (every 5th scan; Koide every 10th):

| data | points | > 0.5 m: median / p95 / max | > 1 m: median / p95 / max | what it does |
|---|---|---|---|---|
| Boreas, 120 s, Toronto traffic, map from another day | 1.5 m voxels, 1-60 m | 0.038 / 0.083 / 0.167 | 0.010 / 0.037 / 0.101 | sets the inlier ratio (correlation +0.99), down to 0.83 against the preset's 0.8; no error (correlation -0.27), no rejection |
| JEPLO EIL_Box on the EIL_Mix map (Go2, boxes not in the map) | raw, 1-40 m | 0.080 / 0.220 / 0.235 | 0.000 / 0.020 / 0.054 | error 0.046 m median on the 10% most affected scans, 0.026 m elsewhere |
| Koide outdoor_hard_02b (handheld, campus) | raw, 1-100 m | 0.037 / 0.860 / 0.921 | 0.016 / 0.844 / 0.889 | the p95 is the stretch off the map (17% of scans over 50%); 17% of scans have 5-50% |

So the real traffic in these recordings is light: it costs the Boreas gate most of its
margin but no accuracy. The stress test below goes further.

### The stress test

To run it on your own bag and map, without ground truth, see
[dynamic_obstacles.md](dynamic_obstacles.md).

[`tools/benchmark/dynamic_obstacles.py`](../tools/benchmark/dynamic_obstacles.py) renders
boxes into the replayed scans online: pedestrians (0.5 x 0.5 x 1.7 m), cars
(4.5 x 1.8 x 1.5 m) and trucks or buses (10 x 2.5 x 3 m). The bag plays the cloud as
`TOPIC_raw`; the injector republishes it as `TOPIC`, so no rewritten bag is kept.
With `--person-shape human` (added 2026-11-29; the default stays `box`, so the numbers
here repeat) a pedestrian is a body of boxes: legs, torso, shoulders, arms and head,
1.6-1.8 m tall, legs and arms swinging as it walks. It is cast and sampled like a box.

- **Placement** comes from the ground truth and depends only on the seed, the scenario and
  the time. With `--map`, obstacles that cut map structure (walls) are skipped.
- **Rendering** casts rays from the sensor. A real return behind an obstacle is removed.
  The obstacle's surface is sampled with the sensor's pattern: Velodyne rings
  (`rings:-25:15:128:0.2`, thinned to the bag's 0.25 m) or MID-360 random rays
  (`random:-7:52`, as many as the scan has points). A synthetic return behind a real one
  is dropped.
- **Scenarios:**
  - `crowd`: pedestrians walking 1.5-10 m around the sensor.
  - `crossing`: platoons of cars (some trucks) crossing 5-25 m ahead at 6-12 m/s.
  - `alongside`: trucks and cars that move with the sensor, static relative to it.
  - `parked`: cars, trucks and people along the route, fixed in the map.
  - `startup`: cars and people fixed around the start pose.
- **Load:** `--fraction F` adds obstacles in a fixed, seeded order until F of the output
  lies on them. The share is counted as the localizer registers it: in its own voxels
  (`--count-leaf 1.5` for the Boreas preset), or in points (the Go2 and Koide quickstart
  has no voxel filter). The tables give the share reached (mean over the scans that show
  obstacles). Some scenarios saturate below the target.

```bash
# Boreas preset, trucks alongside on a quarter of the registered voxels
python3 tools/benchmark/boreas_replay.py /tmp/boreas_fixture OUT --ws WS --rate 0.5 \
  --inject "--scenario alongside --fraction 0.25 --seed 1 --pattern rings:-25:15:128:0.2 \
            --obstacle-leaf 0.25 --count-leaf 1.5 --min-range 1 --max-range 60"
# quickstart with odometry (Go2, Koide); the clean baseline is --fraction 0
python3 tools/benchmark/run_benchmark.py tools/benchmark/suites/dynamic_obstacles.yaml \
  --out OUT --case EIL_Mix_map__EIL_Box --inject "--scenario crowd --fraction 0.25 --seed 1"
```

The Boreas stress runs play at 0.5x: the injector takes 85-250 ms a scan there, up to 400
ms at p95 in the parking lot (Python, 60k points); on the MID-360 bags 40-70 ms.

### Boreas (car, no odometry, preset `boreas_ndt_velodyne.yaml`)

Starts from the ground-truth pose. "fix" is `map_distance_filter_m: 0.5` with
`map_distance_filter_warmup_accepts: 0` (the start pose is exact). Accepted is the share
of scans with an accepted pose; a rejection streak there means no pose at all.

| scenario | share | main: accepted / RMSE / p95 / max (m) | fix: accepted / RMSE / p95 / max (m) |
|---|---|---|---|
| none (0.5x) | 0 | 100% / 0.132 / 0.24 / 0.41 | 100% / 0.130 / 0.24 / 0.43 |
| crossing (all targets) | 0.07 | 98% / 0.148 / 0.25 / 0.44 | 100% / 0.145 / 0.25 / 0.40 |
| parked, 10% | 0.11 | **48%**, then lost / 0.216 / 0.42 / 0.62 | 98% / 0.198 / 0.36 / 0.63 |
| parked, 60% (saturates; 0.3-0.4 in the parking lot) | 0.12 | **12%**, lost / - | **16%**, lost / - |
| alongside, 10% | 0.12 | **9%**, lost / - | 100% / 0.217 / 0.40 / 0.64 |
| alongside, 25% | 0.28 | **6%**, lost / - | 99% / 0.271 / 0.48 / 0.99 |
| alongside, 40% | 0.39 | **0%**, lost from the start | **8%**, lost |
| alongside, 60% (saturates) | 0.43 | **0%** | **0%** |

The crowd scenario reaches only 5-8% of the voxels around a car at speed and was not
run. Without the inlier-ratio gate, main does not stop at 28% but drifts: RMSE 0.345 m,
max 1.64 m, z biased by 0.1-0.4 m. At 43% it converges elsewhere within 10 s and ends
75 m off (`--set min_inlier_ratio=0`).

The two failures the filter cannot fix are the same: the trucks or parked cars hide
almost the whole scene. At 39% of the voxels the scan keeps about 300 of its usual 3000,
and after the filter fewer than `inlier_ratio_min_points` (200): the scan is treated as
blind.

### Go2, JEPLO (quickstart with RKO-LIO odometry, EIL_Box on the EIL_Mix map)

Odometry reads the clean cloud. **Startup:** obstacles from the first scan.

| scenario | share (points) | main: initialized |
|---|---|---|
| none (3 seeds) | 0 | 3 of 3, first pose at 9.3-9.6 s, 0.03 m median |
| crowd, 0.12 (3 seeds) | 0.12 | **1 of 3** (12.8 s); the others: every view ambiguous, manual pose |
| crowd | 0.28, 0.43, 0.50 | **0 of 3** |
| startup (fixed people and cars) | 0.11, 0.27, 0.31 | **0 of 3** |

Global localization ranks candidates by the mean squared distance of the scan to the map.
Clean, the right place scores 0.045 and the next 0.25; with 12% of the points on people
0.45-0.78 against 0.46-0.88. The ratio test then finds every view ambiguous. Trimmed or
inlier-based scores did not separate the places in an offline check either: in the
capture room the aliases differ only in the few points a trimmed score drops.

**Tracking:** the crowd appears 20 s after the start, once the pose is known. "fix" is
quickstart `--map-distance-filter-m 0.5`.

| crowd share (points) | main: median / p95 / max xy (m), tracked | fix: median / p95 / max xy (m), tracked |
|---|---|---|
| 0 | 0.026 / 0.11 / 0.36, 0.97 | 0.026 / 0.09 / 0.23, 0.97 |
| 0.28 | 0.031 / 0.15 / 0.63, 0.94 | 0.028 / 0.09 / 0.54, 0.93 |
| 0.43 (main superseded: [re-measured 2026-11-29](#re-measured-with-the-quickstart-defaults-of-2026-11-29)) | 0.040 / 0.14 / 0.54, 0.91 | 0.038 / 0.11 / 0.26, 0.92 |
| 0.50 (main superseded: [re-measured 2026-11-29](#re-measured-with-the-quickstart-defaults-of-2026-11-29)) | 0.084 / **0.71** / 1.15, 0.80 | 0.054 / 0.27 / 0.44, 0.85 |

With odometry and its guards, the Go2 tracks through crowds up to about 40% without the
filter; at 50% the error triples, and the filter takes it back to 0.27 m at p95.

### Koide outdoor_hard_02b (quickstart with RKO-LIO odometry)

| crowd | main | fix (`--map-distance-filter-m 0.5`) |
|---|---|---|
| none | 0.082 / 0.33 / 1.45 m, >1 m 0.008 | 0.082 / 0.30 / 1.45 m, >1 m 0.007 |
| from the first scan, 0.28 and 0.43, obstacles 1.2 m too high | **not initialized** (ambiguous) | - |
| from the first scan, on the ground (3 seeds) | 0.29: 3 of 3 started; 0.43: 2 of 3 ([below](#g2-startup-among-obstacles)) | - |
| after 40 s, 0.28 (superseded: [re-measured 2026-11-29](#re-measured-with-the-quickstart-defaults-of-2026-11-29)) | **lost: drifts from 105 s, 24 m median, 144 m max, 63% > 1 m** | 0.120 / 1.86 / 1.94 m, 7% > 1 m |
| after 40 s, 0.43 (superseded: [re-measured 2026-11-29](#re-measured-with-the-quickstart-defaults-of-2026-11-29)) | **lost: 19 m median, 96 m max, 63% > 1 m** | **lost: 22 m median, 65 m max, 67% > 1 m** |

(median / p95 / max horizontal error.) On main the crowd dragged the accepted alignments
until the pose had slid off the campus, while the odometry carried the wrong pose on.
The "after 40 s" rows had the obstacles 1.2 m too high. Re-measured at 0.29 with them on
the ground (seed 1): main lost the track again (17 m median, 50 m p95, 53 m max, 68%
> 1 m); the filter at 0.5 m kept it (0.17 / 0.69 / 2.68 m, 3% > 1 m). The 0.43 row was
not re-measured then. Both were re-measured on the ground with 3 seeds on 2026-11-29
([below](#re-measured-with-the-quickstart-defaults-of-2026-11-29)): every `main` run was
lost, and the loss was not drag alone. A slow scan restarted the guards' warmup and let
the dragged alignments through.

### Re-measured with the quickstart defaults of 2026-11-29

Measured 2026-11-29 on `main` at `ab9fa99`, Jazzy, 4 vCPUs, replay at 1x, RKO-LIO
odometry on the clean cloud, `dynamic_obstacles.yaml` with the obstacles on the map's
ground. Quickstart ran with its defaults and no extra flags. With odometry prediction
these are now the agreement release (4 scans), the odometry jump release (0.3 m) and the
startup that moves a global fix to now in 3D. The map-distance prefilter is still off by
default (`--map-distance-filter-m` defaults to 0), so "main" below is the main column of
the tables above. "This change" is the fix [below](#a-slow-scan-restarted-the-guards-warmup)
(branch `fix/dynamic-obstacles-busy-gap`). Obstacles from 20 s (Go2) or 40 s (Koide),
seeds 1-3; the share is the mean over the scans with obstacles. Median / p95 / max
horizontal error in m.

![Tracking in a crowd on 29% of the points, Koide outdoor_hard_02b](../images/readme/localization_crowd_koide_outdoor_hard_02b.gif)

*Koide `outdoor_hard_02b` (CC BY 4.0) with a simulated walking crowd of 150
human-shaped people ([below](#a-walking-crowd-2026-11-29)), 29% of the points in the
clip, 45-55 s of seed 3 on this change, seen from behind the sensor: 0.10 m median
error in the clip, 0.15 / 0.77 / 1.46 m over the run
([how it was made](readme-media.md#tracking-in-a-crowd-imagesreadmelocalization_crowd_koide_outdoor_hard_02bgif)).*

| scenario | share | before | main `ab9fa99` | this change |
|---|---|---|---|---|
| Koide, crowd | 0.29 | 2026-11-27: 3 of 3 lost (A and G) | **3 of 3 lost**: 11-42 m median | 2 of 3 tracked: 0.11 / 0.47-1.04 / 1.49-1.55; seed 2 off (4.6 m median, 15 m max) |
| Koide, crowd | 0.44 | 2026-11-27: 3 of 3 lost | 2 lost (30-92 m median); seed 1 asked for a manual pose before the crowd | 1 of 3 tracked: 0.38 / 1.03 / 1.61; 2 lost |
| Koide, trucks and cars `alongside` (seed 1) | 0.29 | not run | **lost**: 25 m median | 0.10 / 1.31 / 2.00 |
| Koide, `crossing` traffic (seed 1) | 0.22 | not run | 0.14 / 0.96 / 1.44 | 0.15 / 0.91 / 1.44 |
| Koide, clean | 0 | 20 runs of the odometry jump release: p95 0.27-10.9 (median 0.40), max 1.44-12.8 | - | 2 runs: 0.09 / 0.49-0.72 / 1.45-2.01 |
| Go2, crowd | 0.42-0.43 | 2026-11-27: seed 1 lost (3.9 m), p95 0.14-3.48 | 3 of 3 tracked: 0.03-0.04 / 0.11-0.17 / 0.23-0.52 | seed 1: 0.04 / 0.12 / 0.31 |
| Go2, crowd | 0.50 | 2026-11-26 (1 run): 0.084 / 0.71 / 1.15 | 2 of 2 tracked: 0.05-0.06 / 0.20-0.38 / 0.57-0.59 | seed 1: 0.05 / 0.35 / 0.57 |
| Go2, `parked` | 0.11-0.24 | 2026-11-27: 0.07-0.10 p95, max 0.23-0.53; one run of 2026-11-28 started 4.6 m off (before the 3D startup) | 3 of 3: 0.02-0.04 / 0.08-0.09 / 0.22-0.40, first pose 9.1-10.6 s | not run (no gap over 1 s on the Go2, see below) |

Every run initialized and none started wrong, except the Koide seed above that asked for
a manual pose: its first six queries, on scans at 10-23 s, were all ambiguous before any obstacle
appeared. Koide's clean start has done that before.

**Human-shaped people.** The Koide crowd at 29% with `--person-shape human` on this
change (seeds 1-3, the same placement as the boxes): 1 of 3 tracked (seed 2: 0.10 /
0.80 / 1.50 m), against 2 of 3 with boxes. Seed 1 was lost at 113 s by a warmup restart
after the node waited 1.1 s for a scan; seed 3 at 93 s, when the published pose stepped
2.1 m with the odometry while the guards held it. The bodies cost the injector more
(89-92 ms per scan at the median, 161 ms at p95, against 56-66 and 92-99 ms with boxes),
so it dropped more scans, and those gaps restart the warmup (below). The share is the
same, 0.29, with about 60 people shown at a time (about 55 boxes at 60 s of seed 1).

**The Go2 now holds where it did not.** The 43% crowd lost seed 1 on 2026-11-27; on
`main` all three seeds track, and the 50% crowd's p95 fell from 0.71 to 0.20-0.38 m. The
parked cars no longer start off: the startup moves the fix with the odometry's attitude
now (#368).

**Releases among obstacles.** On `main`, three agreement releases, all right: the Go2
crowd at 50% (0.41 → 0.03 m, 0.25 → 0.06 m) and the Koide crossing (0.53 → 0.13 m).
In the runs of this change and an earlier build of it, four more: one right (0.44 →
0.06 m, Koide crowd 29%), two wrong in the 44% crowd (0.34 → 0.52 m at 90 s in a run
lost later at 117 s by a warmup restart, 0.26 → 0.60 m at 286 s in a run that
tracked), and one in a run already 31 m off. The
odometry jump release never fired.

**The worst failure: Koide with people or vehicles on 29% of the points.** Every `main`
run was lost, crowd or trucks alongside, 77-120 s into the bag. It is not drag: the
guards let the dragged alignments through after they had disarmed themselves.

#### A slow scan restarted the guards' warmup

With odometry prediction the node restarts the seed guards' warmup (5 accepts) when two
scans seeded by the odometry are more than 1 s apart: the odometry may have stalled or
jumped (#193). Among the people, NDT is slow: around 112-121 s of 02b a scan took 1.0-1.5
s to align. The node drops the scans that come in meanwhile, so the next scan it aligns
is 1.3-2.0 s after it, and the warmup restarted. The odometry had no gap there.

In the warmup an accept counts only if its correction is within the guard (0.3 m).
Among the people the alignments answered 0.4-2.7 m. Each one was accepted, and each one
kept the count at 0, so the guards stayed off:

| run | gap | alignment of the scan before | accepted corrections after it (m) | error |
|---|---|---|---|---|
| crowd 29%, seed 1 | 112.6 s + 2.0 s | 1.52 s | 0.68, 0.72, 0.63, 0.38, 2.25, 1.57, 1.24 | 0.5 → 2.6 m, then lost |
| crowd 29%, seed 3 | 112.6 s + 1.3 s, 120.0 s + 1.9 s | 1.00 s, 1.47 s | 1.48, 1.34, 0.53 ...; 0.43, 1.05 ... | 0.4 → 7.6 m |
| alongside 29% | 116.2 s + 1.4 s | 1.29 s | 2.70, 2.25, 1.82, 1.47 ... | 0.35 → 4.7 m |

**The fix.** A gap the localizer makes itself no longer counts. The node notes when it
finishes each scan and how long it then waits for the next (node clock). The warmup
restarts only when the scans are more than 1 s apart and either the node waited more
than 1 s, or a scan in between came without an odometry seed (a stalled odometry, a
covered sensor). A node that finishes a slow scan and takes the next one at once has
dropped scans, not missed odometry. Each restart now logs `odometry seed gap of ... s
(the localizer waited ... s for this scan): the seed correction guards warm up again`.
Nothing changes without such a gap: no Go2 run here had one.

A first version subtracted the duration of the slow scan's callback from the gap. It
tracked 2 of 3 seeds at 29% too, but not the 44% crowd: there the scan callback also
started late (other callbacks, the queue), and a 1.1-1.2 s gap after a 0.1-0.3 s
alignment still restarted the warmup.

**What is left.**

- **Gaps in the data still restart the warmup.** The Koide bag has gaps of 0.5-0.9 s,
  and the injector drops scans under load (its output had gaps of up to 1.7 s). With
  a dropped scan on top, 3-9 restarts per Koide run remain, clean or not: 70 in the 10
  Koide runs of this change. In 13 of them a scan in between had no odometry seed. In
  the lost 44% seed 3 the node waited 1.13 s for a scan at 117 s, the
  warmup restarted, and a 3.4 m alias went through.
- **A rejection streak while the odometry drifts.** In seed 2 at 29% the guards
  rejected every alignment from 113 s on (0.45-3.6 m, disagreeing among themselves),
  right to do so, while the pose followed RKO-LIO's drift to 15 m. The
  map-distance prefilter is the tool for this stretch
  ([above](#the-fix-the-map-distance-prefilter)).
- **An odometry jump the crowd keeps uncorrected.** In the lost 44% seed 2 the pose
  jumped 19.6 m in 0.6 s at 76.8 s with no accepted scan: the odometry jumped while the
  guards held it. The scans afterwards were 20 m off and failed the
  fitness gate, and the reinitialization search cannot tell places apart in the crowd.
  The `main` runs at 44% went off at the same moment (77-78 s).

**Checks of the change.** Two clean Koide runs stayed within the range of the 20 earlier
clean runs (above). The Go2 runs had no gap over 1 s, so the change does not act there;
the Go2 cross-session suite was not re-run.

### A walking crowd (2026-11-29)

The `crowd` scenario is a stress load, not a crowd: every 10 s each pedestrian is
drawn again somewhere else, and each scan takes as many from a fixed list as reach
`--fraction`, so people appear and vanish next to the sensor from scan to scan. The
`pedestrians` scenario (`dynamic_obstacles.py --scenario pedestrians --people N`) is a
population instead:

- **N people that persist.** They are placed around the route at the trajectory's
  start and walk for the whole run. Every person in range is rendered in every scan;
  `--fraction` is refused, and the share follows from N and the scene (the log
  reports it).
- **Walking.** 0.5-1.5 m/s each; a new heading every 4-12 s (40 degrees spread); a
  quarter of those turns are 2-8 s stops instead.
- **Avoidance.** A light push between people within 1.5 m and a hard 0.6 m separation
  (three passes per step), 1.4 m from the sensor. A step into map structure
  (`MapOccupancy`, the 0.5 m footprint 0.9-1.7 m up) turns the person left, right or
  back, or stops them.
- **Terrain.** Each person stands on the map's ground at their own place; where the
  map has none within 3 m, on the ground under the trajectory's start.
- **Recycling.** One who falls 20 m behind the sensor, or 26 m away anywhere, is moved
  13-17 m ahead of it (within 75 degrees of its heading), so nobody appears or
  vanishes within 12 m. Seeded on Koide 02b with 150 people: 0 such jumps within 12 m
  in 40-280 s.
- **Reproducible.** The simulation runs on a fixed 0.1 s grid from the trajectory's
  start, from the seed alone, and is interpolated between steps: a person's place
  does not depend on the scan rate or the replay's start. It runs in a background
  thread from the injector's start (about 3-5 ms per step with 150 people). Re-injecting
  a run offline gave the run's person point count in every scan.
- **Bodies.** `--person-shape human` swings the legs with the distance actually walked
  (standing people do not); `box` works as before.

What it does not do: the hard separation can leave pairs closer than 0.6 m in a dense
spot (0.42 m at the least on Koide with 150 people), people do not see each other
coming (no path planning), and the crowd appears all at once when `--active` starts it.

**Results.** Koide 02b, `--people 150 --person-shape human --active 40:`, seeds 1-3,
on `main` at `ab9fa99` and on the fix [above](#a-slow-scan-restarted-the-guards-warmup)
(Jazzy, 4 vCPUs, 1x, RKO-LIO odometry, quickstart defaults). The share is 0.31 on
average (median 0.28-0.29, p95 0.53-0.56 per scan), against 0.29 for the `crowd` runs.
Median / p95 / max horizontal error in m:

| seed | `main` | the fix |
|---|---|---|
| 1 | **lost**: 3.6 / 20.8 / 22.1 | 0.16 / 0.83 / 1.45 |
| 2 | **lost**: 26.9 / 98.1 / 101.6 | **lost**: 2.5 / 11.2 / 12.9 |
| 3 | **lost**: 17.6 / 60.7 / 61.7 | 0.15 / 0.77 / 1.46 |
| tracked | 0 of 3 | 2 of 3 |

- **`main` loses every seed the same way as with the old crowd.** At 116-124 s scans
  took up to 1.0-1.4 s to align, the next aligned scan came 1.0-2.2 s later, the
  guards' warmup restarted, and corrections of 0.3-1.8 m went through.
- **The fix's loss (seed 2) is the remaining one.** At 119-126 s the node waited
  1.0-1.3 s for scans that did not come (the injector takes 67-72 ms per scan at the
  median and 110-121 ms at p95 here, and drops some), so the warmup restarted as it
  should for a gap in the data, and 0.4-1.6 m corrections went through.
- **Against the old human-shaped crowd** (the same fix, `crowd` at 0.29): 1 of 3
  tracked there, 2 of 3 here.
- **Releases.** No agreement release fired in these six runs; one odometry jump release
  fired in a `main` run already 24 m off (24.04 to 23.97 m).
- **A lighter population.** An earlier build of the simulation (the same rules,
  different floating-point rounding, so other walks) with 110 people gave a share of
  0.22-0.24 and the fix tracked all three seeds (0.12-0.16 m median, p95 0.45-0.81 m).
  `main` was not run with it.

The [GIF](readme-media.md#tracking-in-a-crowd-imagesreadmelocalization_crowd_koide_outdoor_hard_02bgif)
now shows seed 3 of the fix with this crowd.

### Removing tracked moving objects before registration (2026-11-30)

An experiment: does it help to take the tracked moving objects out of the scan before
registration, against no filter and against the map-distance prefilter? **No, not on
this benchmark.** The prototype finds the people well while the pose is good, and the
alignments get faster, but the runs are lost where they are lost without people, and
it lost more seeds than no filter did.

**The prototype** was `tools/benchmark/dynamic_object_filter.py` (now
`tools/perception/map_diff_object_detector.py --mode filter`, see
[perception.md](perception.md)), a ROS 2 Python node between the injector and the
localizer (`run_benchmark.py --prefilter ARGS`). Per scan:

1. **Pose.** The localizer's latest `map -> odom` composed with `odom -> sensor` at the
   scan stamp: the odometry prediction, not this scan's registration. Without a
   `map -> odom` yet, the scan passes unchanged.
2. **Off-map candidates.** Points 1-40 m away that are at least 0.2 m from the map
   (voxels of 0.2 m, a point is near when its voxel or one of the 26 around it holds a
   map point, so "near" reaches up to 0.69 m) and 0.2-4 m above the map's ground (the
   lowest map voxel in each 1 m column, searched up to 3 m away).
3. **Clusters.** Connected 0.3 m cells in x, y; 5 points or more, at most 12 m across and
   35 m², person to bus.
4. **Tracks** in the map's x, y: greedy nearest-neighbour association within 1 m, the
   gate widening by 1.5 m/s with the time since a track was last seen (the bag has
   0.5-0.9 s gaps); a constant-velocity Kalman filter per track; a track not seen for
   1.5 s is dropped.
5. **Removal.** A track is dynamic once seen in 5 scans and moving at 0.3 m/s or more
   over 0.5 s (window displacement and filtered velocity both), or 1 m from where it
   appeared; it stays dynamic (a walker who stops is still not map). The candidate
   points of its clusters are removed, and of clusters within 0.5 m of a dynamic
   track's prediction. Static off-map clusters stay. At most 50% of the points go;
   past that, the clusters of the longest-dynamic tracks first.
6. **Log** (`prefilter.csv`): points in, candidates, clusters, tracks, dynamic tracks,
   points removed, the time taken, and with the injector's labels the injected points
   and those removed.

The injector's new `--label-topic` publishes each scan's obstacle points (the last rows
of its output cloud) just before the scan, for scoring. All parameters are options;
the core needs only numpy and has unit tests (`test/test_map_diff_object_detector.py`).

**Setup.** Koide `outdoor_hard_02b`, `--scenario pedestrians --people 150 --person-shape
human --active 40:`, seeds 1-5 (the request was 1-3; 4 and 5 were added when 1-3 did
not separate the arms), one run each, on `main` at `91f42e1` built Release, Jazzy, 4
vCPUs, 1x, RKO-LIO odometry on the clean cloud, quickstart defaults. **A** no filter
(`--map-distance-filter-m=0`), **B** `--map-distance-filter-m=0.5`, **C** the
prototype with its defaults. The crowd is 31-32% of the points (mean over the scans
after 40 s). A was re-run rather than reused from the walking-crowd runs above, to have
its alignment times and the same session; its seed 2 tracked this time (it was lost
there). Median / p95 / max horizontal error in m over the run; "lost" is a median over
1 m or a p95 over 5 m.

| seed | A: no filter | B: map distance 0.5 m | C: tracking prefilter |
|---|---|---|---|
| 1 | 0.17 / 1.70 / 2.10 | 0.13 / 0.47 / 1.45 | **lost**: 2.94 / 17.0 / 18.8 |
| 2 | 0.15 / 0.84 / 2.62 | 0.15 / 0.41 / 1.45 | 0.11 / 0.48 / 2.34 |
| 3 | 0.16 / 0.55 / 1.46 | **lost**: 20.0 / 65.7 / 67.8 | **lost**: 0.14 / 9.25 / 9.38 |
| 4 | 0.63 / 2.14 / 2.41 (drifting) | **lost**: 4.06 / 11.2 / 11.7 | **lost**: 4.97 / 18.9 / 21.2 |
| 5 | **lost**: 2.52 / 9.72 / 11.4 | **lost**: 2.73 / 9.12 / 76.0 | **lost**: 1.10 / 4.79 / 5.75 |
| tracked | 4 of 5 | 2 of 5 | 1 of 5 |
| clean (no people) | 0.08 / 0.30 / 1.78 | 0.08 / 0.32 / 1.44 | **lost**: 1.87 / 7.03 / 8.35; repeat 0.09 / 0.51 / 2.44 |

Controls: the prototype running but removing nothing (`--max-removed-ratio 0`, the
same node, hop and CPU) tracked clean (0.08 / 0.28 / 1.45) and seed 1 (0.14 / 1.21 /
1.59).

**Where the runs were lost.** Not among the people:

- **115-130 s, a seed-guard rejection streak while the odometry drifts** (7 of the 9
  losses, and A's drifting seed 4): from 116-118 s the alignments correct the odometry
  by 0.4-1.6 m and the guards reject them; from 130 s they reject them as
  `seed_correction_guard_release_disagreed` (135-239 times in 130-160 s) and the pose
  follows RKO-LIO's drift to 5-21 m (B seed 5 also has 3 poses at up to 76 m at the
  end). Every run of every arm, clean ones included, had this streak start; the runs
  that tracked had accepted alignments again in 130-160 s (44-239 of them), the lost
  and drifting ones 0-9. The clean C run that was lost had under 1% of its points removed in
  110-130 s. It is the "rejection streak while the odometry drifts"
  [above](#a-slow-scan-restarted-the-guards-warmup), and on this sequence it decides
  most runs, people or not. (A later look found the cause was not the odometry but an
  accepted alignment that tilted `map -> odom`; see
  [below](#the-115-130-s-rejection-streak-on-outdoor_hard_02b-2026-11-30).)
- **B seed 3: a warmup restart.** The node waited 1.1 s for a scan at 115.0 s, the
  guards' warmup restarted, and corrections of 0.5-1.8 m went through at 116-121 s
  with the map-distance filter applied (keeping 73-98% of the points): the filter
  kept the points that agreed with the wrong pose.
- **C seed 3: an odometry jump.** It tracked through 115-130 s. Every tracked run
  rejects most scans on fitness in 160-230 s (200-300 rejections each); there the pose
  stepped 10.4 m in one scan at 233.7 s (ground truth 1.0 m), with no scan accepted,
  and the 2.5-3.7 m corrections afterwards were rejected as disagreeing.

**Warmup restarts and data gaps** are still there in every arm: 4-13 per run ("the
localizer waited 1.0-2.7 s for this scan"), from the bag's own gaps and the scans the
injector drops (69-78 ms per scan at the median, 106-124 ms at p95). The prototype
does not change that. It drops scans itself: it received 88-92% of the injector's
scans in the crowd runs and 97-98% clean (it waits up to 0.1 s for the odometry's TF of
the scan); the localizer aligned about as many scans after 40 s as in A (1223-1408
against 1118-1389).

**Precision and recall** (point by point, against the injector's labels; 2-3% of the
crowd scans came without labels and are left out):

| | precision | recall | removed, no people |
|---|---|---|---|
| C, 40-115 s (every run still tracking) | 0.96-0.97 | 0.70-0.72 | |
| C, 115 s to the end, tracked runs (seeds 2, 3) | 0.83-0.88 | 0.63-0.76 | |
| C, 115 s to the end, lost runs (seeds 1, 4, 5) | 0.73-0.75 | 0.05-0.19 | |
| C, whole run | 0.83-0.90 | 0.20-0.75 (0.65-0.75 in seeds 2-3) | 1.0-1.7% of the points (0.6-1.1% before the people come) |
| B, whole run, tracked seeds 1-2 | 0.76-0.85 | 0.36-0.45 of the injected points in the aligned scans; 0.55-0.67 in the scans it was applied to | 4.9% |
| B, lost seeds 3-5 | 0.41-0.83 | 0.17-0.21; 0.41-0.57 | |

- C misses about 30% of the person points while tracking: legs and feet within the
  0.2 m voxel's reach of the ground voxels (`--expand-removal`, which also takes the
  other points in a removed cluster's cells, raised recall from 0.80 to 0.84 and cut
  precision from 0.97 to 0.95 offline; not run online), people next to map structure,
  and each person's first 0.5-1 s (5 scans and the speed window).
- C depends on the localizer's pose: once it drifts, the people no longer move
  consistently in the map frame and recall falls to 0.05-0.19. It cannot rescue a run
  that is already off. B is the same, and worse, at a wrong pose (seed 3: precision
  0.41, it removed real structure).
- B scored offline: the run's crowd re-injected from its seed and first stamp, every
  scan whose `/alignment_status` says `applied`, the points 1-100 m away (the
  localizer's crop; no scan voxel filter in this setup) farther than
  `0.5 m + 1 m/s x (accepted gap - 0.1 s)` from the map at the published pose. B was
  applied on 30-77% of the aligned scans (the rest `gap_too_long`, `too_few_kept` or
  `warming_up`), hence its low recall over the aligned scans.
- Offline, with the ground-truth pose (seed 1, 40-80 s re-injected): C precision 0.97,
  recall 0.80; clean 40-140 s, 0.6% of the points removed.

**Time.**

- The prototype: 17-19 ms per scan at the median, 44-88 ms at p95, 141-346 ms at the
  most in the crowd runs (12-13 / 57-60 ms clean), including the wait for the
  odometry's TF; offline (computation alone, numpy) 15 ms median and 34 ms p95. The map
  index (1.95 M voxels for Koide's 2 M-point map) takes about 6 s at start.
- The localizer's alignment time after 40 s, pooled over seeds 1-5 (median / p95):
  A 52 / 208 ms, B 53 / 198 ms, C 35 / 157 ms; in 40-115 s, while every run tracked,
  A 45 / 183 ms, B 43 / 148 ms, C 41 / 124 ms. Taking out 12-13% of the points makes
  NDT faster among the people.
- Accuracy while every run tracked (40-115 s, seeds 1-5 pooled, median / p95):
  A 0.088 / 0.72 m, B 0.092 / 0.73 m, C 0.081 / 0.82 m. No gain beyond the noise.

**Limitations.** One run per seed and arm, and the arms are not separable at that
count: A's seed 2 was lost in the walking-crowd runs above and tracked here, and C's
clean run was lost once and tracked once. One sequence (Koide 02b), one obstacle type
(simulated walkers; no cars, no real people), one parameter set online. The prototype
is a separate Python node: an extra hop, its own scan drops and its own CPU, which
the controls above did not show to matter. The labels score injected points only;
real moving objects in the bag count as false positives.

**Verdict.** Not worth productising now, neither in C++ nor as an option. The people
are not what loses these runs: the same 115-130 s rejection streak loses clean runs,
and neither filter changes it. A tracking prefilter could be re-measured once that
failure is fixed, on a sequence whose losses come from the crowd; the faster
alignments are the one gain seen here.

### The 115-130 s rejection streak on outdoor_hard_02b (2026-11-30)

In the runs of the tracking-prefilter experiment (PR #372), 7 of 9 losses on Koide
`outdoor_hard_02b` began the same way, clean runs included: from about 115 s the seed
correction guards rejected 0.4-1.6 m corrections, from 130 s as
`seed_correction_guard_release_disagreed`, and the pose followed the odometry 5-21 m
away. It looked like RKO-LIO drifting while the guards held. **It is not the odometry.
An accepted registration tilted `map -> odom` by 10-33 degrees**, and the odometry,
right, carried the pose on through that tilt.

Data: the 22 runs of that experiment, 3 earlier clean runs with the odometry's TF
logged (2026-11-28, `eval/odometry-jump-deterministic`), and 11 new runs with it logged
(below). Ground truth gives the attitude as well as the position, so the published
pose's tilt (the angle between its vertical and the truth's) and height error can be
read for every run.

**What the odometry does at 110-135 s.** Fitted to the ground truth at 104-110 s, RKO-LIO
was 0.4-0.5 m off horizontally and 0.1-0.4 m vertically at 136 s, after 35 m, in 8 of
the 9 runs with its TF logged; its roll and pitch held. In one (the lost clean run of
2026-11-28) its attitude broke at about 127 s, 10-15 degrees, and it was 1.9 m and
2.6 m (height) off at 136 s. So the drift is not deterministic, and it is small where
the streak starts.

**What the sensor does.** At 106-135 s the walker carries the handheld MID-360 along a
street at 1.5 m/s and swings it: 15-78 degrees from vertical, turning at up to 150-175
degrees per second (ground truth). Without deskew such a scan is smeared over 10-15
degrees. At 136-146 s the walker stops.

**What goes wrong.** Registrations of those scans came back tilted 10-33 degrees with a
good fitness (replay of the lost clean run: the scan accepted at 120.0 s was 33 degrees
off in tilt, fitness 0.53, inlier ratio 0.82, a 0.26 m correction). The guards check
the correction's translation (0.3 m) and its yaw (15 degrees), not its roll and pitch,
and passed them. The tilt goes into `map -> odom`; as the odometry carries the pose on,
the tilt turns the distance walked into a height error: 0.15-0.5 m per second here. The
lost runs ended with a median height error of 9-13 m against 2-5 m horizontally.
Published pose, tilt error (degrees) / height error (m):

| run | 113 s | 119 s | 124 s | 130 s | 136 s | result |
|---|---|---|---|---|---|---|
| clean, 2026-11-28, lost | 2 / +0.1 | 5 / +0.1 | 33 / -2.5 | 26 / -6.0 | 32 / -7.4 | lost: 6.8 m median |
| clean, prefilter arm, lost | 2 / +0.1 | 5 / +0.1 | 19 / +2.9 | 18 / +5.7 | 18 / +7.7 | lost: 1.9 m median |
| crowd seed 5, no filter, lost | 10 / +0.5 | 11 / +1.6 | 10 / +2.3 | 16 / +4.7 | 18 / +7.5 | lost: 2.5 m median |
| crowd seed 3, no filter | 8 / +0.3 | 7 / +1.4 | 11 / +1.6 | 10 / +2.6 | 11 / +3.0 | tracked |
| clean, `main` (this session) | 10 / +0.6 | 10 / +1.6 | 10 / +2.5 | 15 / +4.1 | 15 / +4.8 | tracked (p95 0.94 m) |
| clean, this change | 5 / -0.3 | 1 / +0.0 | 1 / -0.0 | 2 / -0.2 | 1 / -0.0 | tracked (p95 0.28 m) |

**Why the corrections back are rejected.** The registrations that point back are
corrections beyond 0.3 m (mostly height). The agreement release lets go only of an
offset that accepted horizontal corrections made, and the odometry jump release of a
jump; this offset is a rotation. At the guards' release after 30 rejections the release
agreement asks the last 10 rejected corrections to agree within 0.3 m and 5 degrees,
but a correction from a rotated `map -> odom` grows with the distance from where it was
accepted, so they disagree as long as the walker walks. In the replay of a tracked clean
run, every correction rejected at 121.6-136.0 s put the pose 0.02-0.5 m from the truth
while the seed was 0.4-1.1 m off horizontally and 0.1-2.0 m vertically: they were right.
At 136.0 s, with the walker stopped, 10 agreed and the release took the pose from 1.1 m
to 0.08 m. In the lost run the seed was 33 degrees tilted and the registrations from it
were wrong (1-3 m off): there the guards were right to reject them.

**What differs in the runs that recovered** is how far the height had gone when the
walker stopped. At 133 s, just before the stop, the runs that recovered in 136-160 s
were 1.0-4.6 m off in height (published tilt 6-15 degrees at 130 s); the lost ones
5.1-7.0 m (14-26 degrees), out of NDT's reach once they stood still. The three lost runs
of the map-distance arm differ: one by a warmup restart (documented there), two by a
horizontal offset with the height within 1.4 m.

**The fix: the tilt guard** (`seed_correction_guard_tilt_deg`, quickstart 5 with
odometry prediction, `--seed-correction-tilt-deg`). A lidar-inertial odometry knows the
vertical from gravity; a single registration of a fast-turning scan does not. Once the
guards have warmed up after an initial pose, the guard keeps the vertical of
`map -> odom` within 5 degrees of where it was then: the map's z axis, turned by the
rotations of the corrections accepted since, must stay within 5 degrees of vertical, and
an odometry-seeded scan whose correction would take it further is rejected
(`seed_correction_tilt_guard_rejected`). It bounds the sum, not each correction: with a
per-scan limit of 5 degrees, a chain of 1-4 degree tilts built 11 degrees in one replay. Unlike the
other guards it holds through the warmup after an odometry seed gap (the odometry keeps
its vertical there; a gap restarted the warmup at 116-117 s in the lost replay and let
the tilt in). It gives way at the guards' release like the others, and a scan accepted
then is the new reference; neither early release lets a tilt beyond it through.
Accepted tilt corrections are 0.3 degrees at the median and 2.2 at p90 in a whole run,
so 5 leaves room for the odometry's own slow change of the vertical (2 degrees over the
run against the ground truth).

**Deterministic replay** (the core's `lidarloc_localize` fed the bag's scans and a run's
logged odometry, the same gate configuration as live; `live` replays the scans the run
processed and its warmup restarts, `all` every scan; median / p95 / max horizontal error
in m, height error at 136 s):

| input (odometry of) | mode | `main` | tilt guard (5 degrees) |
|---|---|---|---|
| clean, 2026-11-28, lost live | live | **lost**: 6.75 / 34.2 / 37.8, -7.4 m | 0.10 / 1.45 / 2.59, +3.5 m |
| clean, 2026-11-28, tracked live | live | **lost**: 3.92 / 21.2 / 26.4, -9.5 m | 0.09 / 0.38 / 1.44, -0.0 m |
| clean, 2026-11-28, tracked live | live | 0.09 / 0.63 / 1.96, -0.0 m (+1.3 m at 130 s) | 0.09 / 0.40 / 1.45, -0.0 m |
| clean, `main` (this session) 1 | live | 0.08 / 0.38 / 1.45, -0.0 m | the same |
| clean, `main` (this session) 2 | live | 0.08 / 0.60 / 1.44, +4.7 m | 0.08 / 0.33 / 2.50, +0.3 m |
| clean, this change 1 | live | 0.08 / 0.27 / 1.45, -0.0 m | the same |
| clean, this change 2 | live | 0.08 / 0.48 / 1.44, +2.8 m | 0.08 / 0.38 / 2.36, +0.4 m |
| the 3 runs of 2026-11-28, this change 1, `main` 1 | all | 0.09 / 0.38-0.44 / 1.44-1.45 | the same, except the lost one: 0.10 / 1.37 / 2.28 |

(The 2026-11-28 runs were on an older build; replayed on this core they track or are
lost by the same mechanism, which is why one tracked live and is lost here. One stray
pose at 195 s, 32.9 m off in both arms of one input, is left out of its max. A
3-degree guard did about as well: 0.09 / 0.98 / 2.22 m on the first input, 0.09 / 0.38
/ 1.44 m on the second.)

What the replay shows: the two lost inputs track with the guard, and the height stays
within 0.4 m at 136 s wherever the odometry's own vertical holds. Where the height no
longer swallows it, the heading error the same swings leave in `map -> odom` shows:
in two inputs the horizontal error grew to 2.4-2.5 m at 130-137 s (against 1.44 m
without the guard, where the height error was the larger one) until the walker
stopped and the release took it back. With every scan aligned (no scan dropped, no
warmup restart) no input was lost without the guard either; the one input whose
odometry broke its own vertical at 127 s went to 2.3 m with the guard, until its
release (below).

**Live** (Jazzy, 4 vCPUs, 1x, RKO-LIO on the clean cloud, quickstart defaults, injector
in the loop; `main` is `91f42e1`, the crowd `--scenario pedestrians --people 150
--person-shape human --active 40:`; the `main` crowd runs are arm A of the prefilter
experiment, the same build and setup, run the same day):

| run | `main`: median / p95 / max (m), height error at 136 s | this change |
|---|---|---|
| clean 1 | 0.08 / 0.30 / 1.78, -0.0 m | 0.08 / 0.28 / 1.45, -0.0 m |
| clean 2 | 0.09 / 0.94 / 1.45, +4.8 m | 0.08 / 0.46 / 2.57, +0.4 m |
| clean 3 | 0.08 / 0.60 / 1.44, +4.7 m | 0.08 / 0.27 / 1.45, -0.0 m |
| crowd, seed 1 | 0.17 / 1.70 / 2.10, +2.8 m | 0.17 / 0.87 / 1.45, -2.5 m |
| crowd, seed 2 | 0.15 / 0.84 / 2.62, -1.0 m | 0.15 / 0.81 / 1.45, -0.2 m |
| crowd, seed 3 | 0.16 / 0.55 / 1.46, +3.0 m | 0.14 / 0.70 / 1.63, -1.5 m |
| crowd, seed 4 | 0.63 / 2.14 / 2.41 (drifting), +4.1 m | **lost**: 1.27 / 8.04 / 8.43, -1.5 m |
| crowd, seed 5 | **lost**: 2.52 / 9.72 / 11.4, +7.5 m | **lost**: 2.26 / 11.6 / 12.2, -1.1 m |

`main` clean 1 and the crowd are arm A of the prefilter experiment; `main` clean 2-3
were run in this session with the odometry logged. Seed 2 of this change was run twice:
the first run asked for a manual pose at 18 s (six ambiguous global queries before the
people came, as Koide's start has done before) and is not counted. Every run of this
change kept the height within 2.5 m at 136 s (`main`: up to 7.5 m), and every clean
run tracked with a p95 of 0.27-0.46 m (`main` 0.30-0.94 m). The crowd seeds 4 and 5,
the ones `main` drifted on and lost, were lost with this change too, by the heading
(below): with one run per seed that is not separable from `main`'s outcome.

**Go2 cross-session** (`go2_jeplo_cross_session.yaml`, 15 of its 16 cases: the
Long_Stairs bag is not on this machine; one run each, this change): 14 initialized, none
wrong, one (Long_Stairs map → EIL_Stairs) asked for a manual pose (all six global
queries ambiguous; that case did so before, see
[above](#defaults-with-odometry-prediction)); median 0.02-0.07 m, p95 0.04-0.21 m,
max 0.07-0.65 m. The guard did reject scans there: 0-10 per run on most cases, 32-58
on the EIL_Box map (EIL_Mask1, EIL_Mix, EIL_Stairs), scattered (about 5% of the scans,
no streaks; the Go2 pitches as it steps). Those four cases on `main`, the same session:

| case (map → scans) | `main` | this change | tilt rejections |
|---|---|---|---|
| EIL_Box → EIL_Mask1 | 0.03 / 0.10 / 0.38 | 0.03 / 0.08 / 0.17 | 34 |
| EIL_Box → EIL_Mix | 0.03 / 0.08 / 0.51 | 0.03 / 0.08 / 0.35 | 32 |
| EIL_Box → EIL_Stairs | 0.02 / 0.12 / 0.45 | 0.02 / 0.13 / 0.43 | 58 |
| EIL_Mix → EIL_Stairs | 0.02 / 0.12 / 0.53 | 0.02 / 0.12 / 0.30 | 10 |

The guard only acts after the startup (its reference is set once the warmup completes
after the initial pose), so it does not touch the global starts.

**What is left.**

- **Heading.** The same swing also turns `map -> odom` in yaw (one clean run of this
  change: 7 degrees at 127 s, the horizontal error grew to 2.6 m until the walker
  stopped). The guard does not hold yaw (an odometry's heading drifts; `map -> odom`
  must follow it). In the crowd, seeds 4 and 5 were lost this way: the tilt held (height
  1.1-1.5 m off at 136 s, against 4.1 and 7.5 m on `main`), but a horizontal offset of
  1-2 m grew, and among the people the corrections back (inlier ratio 0.65-0.7) never
  agreed within 0.3 m, so the guards held it for 10-30 s at a time while it grew. On
  `main` seed 4 drifted (0.63 m median, 2.4 m max) and seed 5 was lost (2.5 m median).
- **Within the band** a tilt of up to 5 degrees still turns distance into height (crowd
  seed 1: 2.5 m at 136 s, recovered).
- **When the odometry's own vertical breaks** (the 2026-11-28 run at 127 s), the guard
  rejects the right corrections until the release: replayed with every scan, that input
  tracked on `main` (max 1.45 m) and went to 2.3 m with the guard before the release.
- **Odometry without a real roll and pitch.** The guard assumes one. With a planar wheel
  odometry on a ramp `map -> odom` must tilt; turn it off there
  (`--seed-correction-tilt-deg 0`).
- One sequence; one run per seed live; the crowd runs are not replayed deterministically
  (the replay has the bag's clean scans only).

### Excluding detected objects from registration (2026-11-30)

Does it help the localizer to be told where the people are? The node now takes the
boxes of a perception stack (`dynamic_objects_topic`, a `vision_msgs/Detection3DArray`;
[how](dynamic_obstacles.md#excluding-detected-objects)) and leaves the scan points
inside them (grown by 0.3 m) out of the registration. Measured with an oracle detector
built from the simulator's own obstacle points, perfect and degraded. **With perfect
boxes the crowd runs track as clean runs do** (median 0.08-0.10 m in all 7 runs, p95 0.30-0.36 m in 5 of them, against
0.14-0.15 m and 0.67-4.6 m in all 7 without); **the degraded detector gives about half
of that** and one of its runs was lost, by a wrong recovery in a stretch every arm
rejects. No arm lost seeds 4 or 5 this time. Off by
default.

**Setup.** Koide `outdoor_hard_02b`, `--scenario pedestrians --people 150
--person-shape human --active 40:` (the people are 32% of the points after 40 s, the
median scan 29%, p95 55%), seeds 1-5, on `fix/koide-rejection-streak` (the tilt guard,
quickstart 5) plus this change, Release, Jazzy, 4 vCPUs, 1x, RKO-LIO odometry on the
clean cloud, quickstart defaults. The detector is a scratch relay (not in the
repository): the injector's `--label-topic` points of each scan, clustered on 0.25 m
cells (8-connected, at least 3 points), one box per cluster (yaw from the XY principal
axis, extents along it, z from the points), stamped with the scan.

- **A** no exclusion (the relay runs, the localizer does not subscribe).
- **B** oracle: the boxes in the sensor frame, published before the scan (91-94 boxes
  per scan with people). They held 98% of the people points that reached the
  localizer (median over scans with people).
- **C** degraded: 30% of the boxes dropped, 0.3 m (radial RMS) of horizontal noise on
  the rest, published 0.1 s later and in the map frame (moved by the localizer's own
  latest `map -> odom` and the odometry), so the node moves them into the scan by its
  seed. 64-66 boxes per scan, 56% of the people points removed.

Median / p95 / max horizontal error in m; "lost" is a median over 1 m or a p95 over
5 m. Seeds 4 and 5 (lost in the tilt-guard runs above) were run twice in A and B.

| seed | A: no exclusion | B: oracle | C: degraded |
|---|---|---|---|
| 1 | 0.14 / 4.60 / 4.87 | 0.08 / 0.32 / 1.44 (\*) | 0.10 / 0.46 / 1.45 |
| 2 | 0.14 / 0.83 / 2.61 | 0.10 / 1.41 / 7.17 | 0.11 / 0.46 / 1.56 |
| 3 | 0.14 / 0.67 / 1.45 | 0.09 / 1.22 / 2.43 | 0.10 / 35.99 / 64.23 **lost** (†); re-run 0.11 / 0.43 / 1.46 |
| 4 | 0.14 / 0.95 / 1.91; 0.14 / 0.95 / 2.16 | 0.09 / 0.30 / 1.96; 0.08 / 0.34 / 1.97 | 0.11 / 0.57 / 2.06 |
| 5 | 0.15 / 0.81 / 1.46; 0.14 / 0.82 / 1.92 | 0.09 / 0.36 / 1.44; 0.09 / 0.32 / 1.44 | 0.13 / 2.06 / 3.52 |

(\*) The first B seed-1 run never started: global localization gave up before the
people appeared (six ambiguous queries; the feature is not used there). The same
happened to a seed-2 run of the tilt-guard measurement above.
(†) See below.

No-op control, clean (`--fraction 0`): the feature off 0.08 / 0.34 / 1.45; on, with an
empty array per scan, 0.09 / 0.39 / 1.44 (`dynamic_objects_status` `no_boxes`, nothing
excluded). With nothing to exclude the node aligns the very same cloud (the source is
only replaced when points were removed), so the difference is the run-to-run
variation of a live Koide run.

What the numbers say:

- **The drag goes.** Every A run settles 0.14-0.15 m off at the median, B runs at
  0.08-0.10 m, which is the clean runs' 0.08-0.09 m. After the 115-135 s swing (the
  heading error it causes is there in every arm, clean runs too), A seeds 4 and 5 sat 0.4-0.8 m
  off from 150 to 190 s, with a median inlier ratio of 0.79-0.80 and 36-75 seed guard
  rejections in 135-165 s; B seeds 4 and 5 came back to 0.1-0.3 m, with 0.97 and 18-25
  rejections. A seed 1 kept a 2-4.4 degree heading error and drifted to 4.4 m by 220 s
  (p95 4.6 m, just inside "tracking"); B seed 1 did not.
- **Seeds 4 and 5 were not lost in this session, with or without exclusion** (A 4 of
  4 runs, B 4 of 4). The tilt-guard runs that lost them were single runs; their loss
  is a heading offset after the swing that the guards hold among the people, and it
  does not happen every time. So whether exclusion prevents it cannot be told from
  these runs; what it does is take the offset back within about 10 s (B seed 2: 2.7 m
  and -8.6 degrees at 140 s, 0.3 m at 150 s).
- **The oracle does not make the swing go away.** B seeds 2 and 3 still had a p95 of
  1.2-1.4 m: most of their poses over 1 m were at 120-160 s (up to 2.4-2.7 m), the
  smeared scans of the swing, where the clean runs also reach 1.0-1.45 m. B seed 2's
  max of 7.2 m came at the very end of the bag (280-300 s), inside the stretch every
  arm mostly rejects (below), after 1.7 m at 240-260 s.
- **The cap fires on an oracle.** 3-6% of the scans of a B run (38-77) would have lost
  more than half their points (people crowding the sensor; the p95 scan is 55%
  people), and were aligned whole (`too_many_excluded`). A degraded detector removing
  less hit it on 2-6 scans.
- **Degraded detections are half the gain.** C runs settle at 0.10-0.13 m. C seed 5
  kept the swing's offset (2-2.7 m, -5 to -8 degrees) for 20 s, with 69 release
  disagreements and an inlier ratio of 0.45 in 135-165 s: with 44% of the people left
  in the scan the corrections back did not agree. 6-8% of the scans of a C run found no
  detection within 0.5 s (`stale`, B 2-3%): latency on top of a localizer that lags
  the bag.
- **(†) C seed 3 was lost by the recovery, not by the exclusion.** Its pose was within
  1.3 m until 265 s. From 165 s to the end of the bag every arm rejects most scans
  (`fitness_score_over_threshold_rejected`, 76-85% of them in the three seed-3 runs;
  the odometry carries the pose). In that run only, RKO-LIO stalled for 3.7 s while G2
  searched, so the reinitialization supervisor did not wait for a second G2 answer, and
  reset onto an answer 63 m off, motion-compensated across 7.2 s at 8.6 m/s; the error
  reached 28 m at 270 s. Global localization does not use the exclusion. The re-run
  tracked (0.11 / 0.43 / 1.46). Analysed and fixed
  [below](#a-reinitialization-reset-to-a-candidate-28-m-away-2026-11-30).

**Limits.**

- One sequence, a simulated crowd, one or two runs per seed; Koide's live runs vary
  (A's seeds 4 and 5 tracked here and were lost before).
- The oracle is ideal in the ways that matter most: boxes from the very points injected,
  in the sensor frame at the scan's stamp. A real detector also misses people next to
  walls, boxes static things (removing map points), and lags; C approximates some of
  it. A map-difference detector working from the localizer's pose cannot see a
  person the pose puts on a wall, and boxes in the map frame move with the seed: a
  seed 1 m off puts every box 1 m off.
- The startup is unchanged: global localization does not take the boxes, and people at
  the start still make it harder ([below](#g2-startup-among-obstacles)).
- Not measured: the map-distance prefilter together with the exclusion, other
  backends than NDT_OMP, vehicles.

So it stays opt-in. It pays where a detector already runs; it is not a reason to add
one for localization alone, and the quickstart defaults are unchanged.

### A reinitialization reset to a candidate 28 m away (2026-11-30)

The lost C seed-3 run above ([excluding detected objects](#excluding-detected-objects-from-registration-2026-11-30))
was lost by the reinitialization supervisor (`reinitialization_supervisor_node.py`), not
by the localizer. From its log (bag seconds; the bag starts at 1694534018.26):

| time | what happened |
|---|---|
| 165-254 s | 76-85% of the scans rejected on fitness; RKO-LIO's odometry carries the pose, 0.1 m from the ground truth at 254 s |
| 220, 232, 243 s | G2 answers 1-3 of the episode, each withheld as aliased (top fitness 3.98, 17.1, 11.8) |
| 231.7-236.8 s | G2 searches for 5.1 s; RKO-LIO's odom TF stops from 232.6 to 236.3 s (`odom -> livox_frame lookup failed ... latest data at 1694534250.60`, `odometry seed gap of 3.70 s`) |
| 254.0 s | the scan of answer 4: top (-42.9, -74.4, 90 deg), score 0.33, fitness 4.05 (the best candidate more than 5 m away: 11.3, so it passes the aliasing gate), 63 m from the ground truth (-105.8, -79.1) and 52 deg off in yaw |
| 262 s | `odometry dropped out within 120 s; not waiting for a second G2 answer`, then `published /initialpose reset to (-103.61, -86.65, ...) (motion-compensated from -42.90, -74.36; sim fix-to-fix 8.60m/s, staleness 7.20s)` |
| 262-300 s | the error grows from 17.6 m (262 s) to 28 m (270 s) and 64 m (max) |

Three things lined up:

- **The dropout was real, but short and self-inflicted.** The supervisor calls any odom TF
  gap over `odometry_max_gap_sec` (2 s) in the last 120 s a dropout, and then waives
  the second, agreeing G2 answer it otherwise waits for. The odometry kept publishing
  for 18 s after the gap, and before it; it stopped for 3.7 s while G2's query ran
  (BBS and NDT scoring for 5.1 s on 4 vCPUs, beside a localizer rejecting scans). In
  the no-op control run (`ctl_empty`) the waiver fired the same way, in a 2.3 s gap
  during a 4.6 s query, and its answers were withheld as aliased.
- **The waiver is for a different case.** It came with `outdoor_kidnap_b` (sensor
  covered 14-34 s and carried; [quickstart](quickstart.md)), where the bridged pose
  is off by the carried distance and one gated answer must be enough. It was not
  bounded by that distance: after a 3.7 s gap it accepted an answer 83 m from the
  bridged pose before the gap, as it accepted one 128 m away on a clean
  `outdoor_hard_02b` run before ([results](#results)).
- **The compensation counted the motion twice, at a velocity from wrong answers.**
  The fix-to-fix velocity paired the top of answer 3 (54.9, -54.6), withheld as
  aliased, with answer 4's, 100 m apart in 11.6 s: 8.6 m/s, below the 30 m/s limit.
  The reset is stamped with its scan (254.0 s), and the localizer anchors `map -> odom`
  there through the odom TF, so the odometry moves it on to the present; moving it 7.2 s
  ahead as well pushed it on twice (13 m of odometry after the reset, at 262 s). By
  chance the compensated x landed 0.6 m from the truth; y was 20 m off and yaw 52 deg.

**The fix** (supervisor only):

- The waiver releases an answer only within reach of the bridged pose before the first
  gap in the window: `odometry_dropout_max_speed_mps` (5 m/s, twice the fastest carry
  in the `outdoor_kidnap` ground truth) over each gap, plus the length of the bridged
  motion between and after the gaps (a yaw missed in a gap turns it, but keeps its
  length), plus 2 m. A farther answer goes through the ordinary confirmation. Here:
  2 + 5 x 5.3 s (bridged poses at 232.0 and 237.2 s) + 23.4 m = 52 m, against 83 m.
  It is a triangle inequality, so it never withholds an answer the gaps could explain
  at that speed; without bridged poses at the gap's edges, an open gap or a speed of 0,
  the waiver is unchanged.
- With an odom bridge pose at the answer's scan stamp, the seed motion compensation is
  skipped: the localizer carries the reset from that stamp by odometry. Without
  odometry nothing changes.

**Replay of the logged inputs.** The supervisor's inputs from the run (G2 answers 1-4
with all candidates, the odom TF gap, and the published pose as the bridged pose) fed
through `_on_query_response` and `_compensate_seed` of the real node
(`test_dropout_waiver_is_bounded_by_the_motion_the_gap_can_hide`):

| | answer 4 | the reset it would publish |
|---|---|---|
| `main` (e883ea6) | released, score 0.33 | (-103.61, -86.65), "sim fix-to-fix 8.60m/s, staleness 7.20s": the logged reset |
| fix | withheld (83 m > 52 m), waits for a second answer | none; if released, (-42.9, -74.36) uncompensated |

In the synthetic comparison of
[experiments/odometry_dropout_confirmation](../experiments/odometry_dropout_confirmation/README.md#a-reach-bound-on-the-waiver-2026-11-30)
(a fixture of this timeline added) the bounded waiver passes 8 of 11 fixtures against 6:
the same outcome and recovery time on every fixture the old waiver passed (the covered
carry, answers during the cover, intermittent odometry, odometry lost for good, no
odometry), and both 02b fixtures with a wrong answer after a gap.

**Live, with the fix** (Koide `outdoor_hard_02b`, RKO-LIO, quickstart defaults,
4 vCPUs; median / p95 / max xy in m):

| run | result | supervisor |
|---|---|---|
| C seed 3 (pedestrians, degraded exclusion; the lost configuration), 2 runs | 0.11 / 0.42 / 2.50; 0.11 / 0.46 / 1.46 | 5 queries each, all withheld as aliased; no reset |
| clean, 2 runs | 0.09 / 0.38 / 1.45; 0.09 / 0.38 / 1.45 | 6 queries each, withheld; no reset |
| pedestrians seed 1, 2 | 0.17 / 0.83 / 1.45; 0.14 / 0.85 / 1.45 | 4 and 6 queries, withheld; no reset |
| pedestrians seed 3, 2 runs | 1.38 / 7.54 / 7.80 **lost**; 3.61 / 20.05 / 22.63 **lost** (‡) | 7 and 6 queries, withheld; gave up; no reset |
| control: pedestrians seed 3 with `main`'s supervisor, 2 runs | 0.14 / 0.54 / 1.45; 0.14 / 0.82 / 1.46 | 5 queries each, withheld; no reset |

(‡) Lost by the localizer, before the supervisor did anything. A heading error from the
swing (-6 and -21 deg at 130 s, then -3 and -8 deg) carried the pose up to 7.8 m and
22.6 m;
the supervisor's first action (arming a query) came at 203 and 222 s, and it never
published a pose. Until then its code path is the same as `main`'s (the changed code
runs only on a G2 answer after a dropout, and on a reset), so the two lost runs against
two tracked `main` runs are the run-to-run variation of the crowd heading loss that the
tilt guard does not hold ([above](#the-115-130-s-rejection-streak-on-outdoor_hard_02b-2026-11-30)),
not the change. The control swapped only the supervisor script, in the same build.

The waiver did not fire in any of these runs; it fired in 2 of the 21 runs
of the exclusion measurement, so whether a live run reaches the changed code is chance.
The live runs show only that nothing else moved.

**Can it happen without people?** Yes. It needs an odom TF gap over 2 s, scans failing
long enough to query G2, and a wrong answer that passes the score and aliasing gates.
RKO-LIO gaps happen on clean runs on this machine (the waiver fired in 2 of 3
`window_waiver` runs of the 2026-10-11 replay, and in the clean control above), and a
clean `outdoor_hard_02b` run of 2026-10-06 reset 128 m away this way ([results](#results)).
People make the third condition likelier: more rejected scans, more queries, weaker
answers.

**Limits.**

- Not run: `outdoor_kidnap_b` (not on this machine), the case the waiver exists for. The
  bound passes the synthetic covered-carry fixtures and the existing unit case (46 m
  after a 20 s gap); a carry faster than 5 m/s, or a pose already off before the gap,
  now needs a second answer, one query cycle later.
- Not run: the Boreas 10 s stop with the recovery nodes (`soak_replay.py --companion`)
  and the localizer stalls of `run_koide_public_bag.py --stall`. The first has no
  odometry, so neither change applies there; the second runs no supervisor.
- Still open: an answer from a scan inside the gap (no bridged pose, released as before),
  and aliases close enough to be reachable.
- The speed is platform-specific: a vehicle above 5 m/s through a gap waits for a
  second answer.

### Does a G2 query starve the odometry? (2026-12-01)

[The reset above](#a-reinitialization-reset-to-a-candidate-28-m-away-2026-11-30) came
after RKO-LIO's odom TF stopped for 3.7 s inside a 5.1 s G2 query, and a no-op control run
showed 2.3 s in 4.6 s. The question was whether the search takes the CPU the
odometry needs on 4 vCPUs. On a fresh 4-vCPU machine (Koide `outdoor_hard_02b`,
RKO-LIO, quickstart defaults, the crowd of [the injector](dynamic_obstacles.md)) **it
does not, in a way these runs can see**. This section is what was measured, and the one
change it leaves in the repository, which is opt-in.

**Caveat: these runs played the unscaled bag.** The machine's `KOIDE_ROOT` pointed
`sequences/outdoor_hard_02b` at the download as is, whose IMU acceleration is in g, not at
the scaled bag that [the Koide replay](koide-online-replay.md) prescribes. The scans, their
stamps and gaps, and the CPU and TF timing below do not depend on the IMU scale. The
accuracy table and the seed 1 spread do: with the IMU in g RKO-LIO's own attitude can go
off, which is what made the first check run lose track. Do not compare those numbers with
the other sections.

**What the search is.** `global_localization_node` answered queries of 3-8 s (mean 3.6 s;
`g2_candidate_source:=bbs`, 8 candidates scored by `g2_ndt_score` on one thread:
`ndt_num_threads` 1, and the 2D search has no OpenMP). Per-thread CPU of the node
(`/proc/<pid>/task`, 1 s windows): one Python thread at 58-83% of a core, a second at up
to 34% once, the other 14 idle; no TBB, no OpenMP team. In one run the rest of the
pipeline took 70% of a core for the injector, 108% for the localizer (4 OpenMP threads at
10-26% each) and 19% for RKO-LIO: about 2.3 of 4 cores busy without a query and 2.8
with one. A search adds one runnable thread; it does not oversubscribe the machine.

**The odom TF.** `record_pose.py` now logs the arrival time and stamp of every odom TF
(`odom_tf.csv`), and `tools/benchmark/g2_starvation_report.py` splits them by the
intervals of the queries in `quickstart.log`. A TF's delay is how much later than its
stamp it arrived, less the run's own floor (the player publishes in real time).
RKO-LIO alone (no localizer, no injector, no G2) has a delay of at most 41 ms; with the
injector, 72 ms. Over 8 full runs (4 on `main`, 4 with a nice-19 search; 63 queries of
3-8 s) the largest delay of a TF arriving during a query was **0.65 s** (one run, two
TFs over 0.5 s), against 0.34 s outside queries (one TF over 0.5 s, 0.98 s, in another
run):

| | odom TF delay, max in / outside a query (s) | TFs over 0.5 s late, in / outside | max odom TF stamp gap, in / outside (s) |
|---|---|---|---|
| 4 runs, `main` (35 queries) | 0.65 / 0.34 | 2 / 0 | 1.9 / 1.8 |
| 4 runs, search at nice 19 (28 queries) | 0.25 / 0.98 | 0 / 1 | 2.1 / 1.7 |
| queries forced every ~4 s (half of the run), `main`, clean and seed 2 (76 queries) | 0.35 / 0.33 | 0 / 0 | 1.3 / 1.4 |
| the same at nice 19 (66 queries) | 0.34 / 0.34 | 0 / 0 | 1.6 / 1.5 |

**The gaps are in the data.** `outdoor_hard_02b`'s `/livox/points` has 163 gaps over
0.25 s: 60 of the bag's 298 s have no scan (7.5 scans/s; the longest gap is 1.0 s).
RKO-LIO drops the scan after a 1 s gap and re-anchors (`LiDAR scan gap of ... exceeds
max_scan_delta_sec`), so its TF stops for 1.5-2 s there. The longest stamp gaps recur
at the same bag seconds in every run, with a query or without (44.5, 78.5, 187.5 and
233-239 s, 1.1-2.1 s; RKO-LIO alone: 1.2 s at 78.6 s). A query in the supervisor's
window, 220-254 s, only has to coincide with them. The 3.7 s gap of the reset above was
not reproduced (the longest here is 2.1 s); I could not tell whether it was starvation
on that machine or the same patch of the bag.

**What a query does cost: the localizer.** Its alignment time (`alignment_time_sec`) was
higher while a query ran: 0.100 s against 0.081 s over the four `main` runs (+23%; per
run +48-67% with the crowd, -7% clean). That comparison is partly confounded: the
supervisor queries when scans are rejected, and those align slower anyway. With the
queries forced every 4 s on a tracking localizer, where it is not, the localizer took
0.072 s against 0.058 s (+24%; clean +22%, seed 2 +29%).

**The change** (opt-in, default off): `search_nice` (launch `g2_search_nice`, quickstart
`--global-search-nice`, 0-19) runs the search on a thread of its own at that nice value;
the service callback waits for it. On Linux a nice value belongs to the thread, and the
OpenMP team a search starts inherits it. The search then takes the idle cores and gives
way when the odometry or the localizer ask. It cost query time and bought little here:

| | queries | mean / max query (s) | localizer alignment, in / outside a query (s) |
|---|---|---|---|
| forced, `main` | 76 | 3.4 / 7.0 | 0.072 / 0.058 |
| forced, nice 19 | 66 | 4.1 / 8.0 | 0.067 / 0.059 |
| natural, `main` | 35 | 3.6 / 7.6 | 0.100 / 0.081 |
| natural, nice 19 | 28 | 3.9 / 5.8 | 0.089 / 0.064 |

In the forced runs the localizer's inflation went from +22% to +5% clean, and from
+29% to +25% with the crowd; in the natural runs (confounded) from +23% to +39%. One
run per cell, so within the noise of this machine, and the queries take 8-19% longer. It
is therefore not a default: the quickstart and the launch files keep the node's
own priority, and nothing about the reinitialization changes. On a small computer where
the localizer's time matters more than the search's (the Go2 class of
[low-resource](#low-resource-budget-go2-mid-360) budgets) it is the first thing to try; it
was not measured there.

**Localizer accuracy** (median / p95 / max xy in m, one run per cell, on the unscaled
bag, see the caveat above; `main`'s seed 1 varied between runs: medians of 1.63, 0.18 and
2.81 m in three):

| run | `main` | search at nice 19 |
|---|---|---|
| pedestrians seed 1 | 2.81 / 33.5 / 43.0 (lost); earlier runs 1.63 / 3.85 / 9.11 and 0.18 / 3.47 / 4.77 | 0.17 / 0.90 / 1.45 |
| pedestrians seed 2 | 0.15 / 0.90 / 1.45 | 0.13 / 0.89 / 2.48 (pilot: 0.15 / 0.73 / 1.45) |
| pedestrians seed 3 | 0.13 / 0.55 / 1.58 (earlier run 0.16 / 0.63 / 2.78) | 0.16 / 0.90 / 3.52 |
| clean | 0.09 / 0.43 / 1.45 | 0.08 / 0.36 / 1.45 |

**The first check run.** The seed 1 run that gave a median of 10.9 m and `Odometry
stalled (registration loop over 10 s)` is not explained by G2 here; it too played the
unscaled bag. Of 14 later runs, 3
(all with the crowd, `main` or nice 19) also ended with a worst RKO-LIO `ROS Registration
Loop` of 14 s (the others 3.4-5.9 s), and the odom TF of those runs has no stamp gap
over 2.1 s; the profile has no time for the loop, so it is not tied to a query. The
stall warning (`benchmark_eval.ODOMETRY_STALL_SEC`) fired on those 3 runs too, which
otherwise tracked at 0.13-0.15 m median.

**Not shown:** that a search never delays RKO-LIO on another machine; the cause of the
3.7 s gap; that nice 19 helps the localizer (one run per cell); the 3D engine
(`--global-search-engine bbs3d`, 4 OpenMP threads by default, which would take cores; not
run); live supervisor runs with `search_nice` set.

### A robust release agreement (2026-12-10)

An earlier look at the crowd losses on Koide `outdoor_hard_02b` (pedestrian injector,
`--people 150 --person-shape human --active 40:`) found `map -> odom` turned by 4-8
degrees during the 110-130 s swing, and then a hold that never ended: at the guards'
release all of the last 10 rejected corrections must lie within 0.3 m and 5 degrees of
the released one, and among people they scatter by tenths of a metre and a few degrees
with the odd one 7-10 degrees off, so the release reported
`seed_correction_guard_release_disagreed` scan after scan (387 times in the lost run).
With a turned `map -> odom` the right corrections back also differ by the turn times the
distance walked (0.1 m per metre at 6 degrees), even when every one is right.

**Two opt-in changes** to the release agreement (both off by default, so nothing changes
unless set):

- `seed_correction_guard_release_agreement_min_scans` M (quickstart
  `--seed-correction-release-agreement-min-scans`): the released answer needs to agree
  with only M of the last N = `_scans` rejected ones (0, or M >= N: all N, as before).
  With M > N / 2 it is the answer of a majority: two answers that each agree with a
  majority share one, so they lie within twice the tolerance of each other; an alias
  that flickers in every other scan agrees with only half and is still held.
- `seed_correction_guard_release_agreement_rigid` (quickstart
  `--seed-correction-release-agreement-rigid`): each held correction is compared as the
  rigid correction it is (a turn by its yaw about its own seed plus its offset), moved
  to the current seed: it then corrects the current seed by its offset plus the turn
  of the seed's displacement. A turned `map -> odom` gives agreeing corrections while
  the sensor walks.

**Replay.** The deterministic replay of the earlier investigation (bag scans with the
crowd rendered offline, the logged RKO-LIO odometry of each base run, the scans and
odometry-gap restarts the live node processed, quickstart gate settings) on the core
`lidarloc_localize`. With both off it reproduces the replay of `main` exactly. Median /
p95 / max xy (m) and the number of `seed_correction_guard_release_disagreed`:

| input | main (all 10) | 8 of 10 | rigid, all 10 | rigid, 8 of 10 |
|---|---|---|---|---|
| crowd seed 1 | 0.16 / 0.87 / 1.45 (26) | same (21) | same (26) | same (22) |
| crowd seed 2 | 0.15 / 1.18 / 4.33 (83) | same (50) | same (80) | same (48) |
| crowd seed 3 | 0.14 / 0.63 / 1.45 (25) | same (23) | same (25) | same (23) |
| crowd seed 4 | 0.15 / 1.40 / 3.00 (42) | same (41) | same (42) | same (41) |
| crowd seed 5 | 0.16 / 0.86 / 1.98 (88) | same (63) | same (83) | same (54) |
| clean 1 | 0.08 / 0.57 / 1.45 (101) | 0.08 / 0.30 / 1.45 (43) | 0.08 / 0.57 / 1.45 (116) | 0.08 / 0.31 / 1.45 (48) |
| clean 2 | 0.08 / 0.32 / 1.45 (10) | same (10) | same (10) | same (10) |

None of these replays loses track with `main`, so they show only that nothing gets
worse. To make the hold happen on demand, the odometry fed to the replay was turned
about its position at a set time (a heading jump; the localizer must correct it) or
shifted (an odometry jump):

| input | main (all 10) | 8 of 10 | rigid, all 10 | rigid, 8 of 10 |
|---|---|---|---|---|
| seed 4, -7 deg at 150 s | 1.29 / 9.22 / 10.59 (239) | 0.15 / 1.40 / 3.00 (50) | 0.15 / 1.40 / 3.00 (46) | 0.15 / 1.40 / 3.00 (40) |
| clean 1, -6 deg at 120 s | 0.08 / 2.55 / 4.25 (174) | 0.08 / 1.46 / 4.25 (120) | 0.08 / 0.70 / 1.45 (116) | 0.08 / 0.45 / 1.45 (46) |
| seed 2, +7 deg at 60 s | 4.85 / 17.96 / 19.70 (372) | same (372) | same (372) | same (372) |
| seed 2, 0.7 m at 108 s | 4.85 / 17.96 / 19.70 (382) | same (382) | same (382) | same (382) |
| 8 other jump / input pairs | as `main` or better (p95) | | | |

In the first two the hold of `main` lasted to the end or for 30 s; both changes ended
it, and together they ended it soonest. The two seed 2 runs are the live loss of
seed 2 replayed (the same 17.96 / 19.70 m): there the pose had already gone 4-6 m off
at 130-150 s through accepted alignments that turned `map -> odom`, and the scans of the
hold fit at 18-30 (threshold 6). No agreement rule helps then: an agreed answer is
still rejected by the fitness gate, and the answers are local minima within a metre of
the seed, not the 6 m back. `seed_correction_guard_release_disagreed` is reported
before the fitness gate, so it hides that: in the lost live run of seed 2, from 170 s
on, 0-14% of the disagreeing scans would have passed the fitness gate.

**Safety: a wrong seed.** Releases (an accepted scan after at least 30 rejections) were
counted as bad when they took the pose more than 0.1 m farther from the truth than the
seed was, and over 0.5 m from it. Over 115 replays (the tables above, M = 6 and 7 as
well, and 18 more with the odometry shifted by 2.5 m at 108 s, 3 m at 60 s and 2.5 m at
200 s, off the map, on clean 1 and seeds 1 and 3, `main` against both changes): one bad
release (0.83 m, seed 4 with the 0.7 m shift) in every configuration including `main`,
and one of `main` alone while it was already 9 m off (seed 4, -7 degrees); none added
by either change. The maxima of the
shifted runs are the same in all (2.7-3.4 m: the shift itself, before the pose comes
back). The unit tests hold an alias that answers every other scan at 6 of 10, and an
outlier answer agrees with nobody but itself.

**Live** (`run_benchmark.py tools/benchmark/suites/dynamic_obstacles.yaml --case
outdoor_hard_02b --repeats 1`, crowd seeds as above, clean with `--scenario crowd
--fraction 0`; `main` from the earlier investigation, plus the reruns marked *):

| run | main | 8 of 10, rigid |
|---|---|---|
| clean 1 | 0.08 / 0.54 / 1.45; 0.09 / 0.38 / 1.45 * | 0.09 / 0.40 / 1.44 |
| clean 2 | 0.08 / 0.32 / 1.45 | 0.09 / 0.39 / 1.45 |
| seed 1 | 0.15 / 0.90 / 1.45; 0.16 / 0.52 / 1.45 * | 0.17 / 0.85 / 1.45 |
| seed 2 | LOST 4.62 / 17.96 / 19.70; 0.17 / 0.93 / 1.45 *; 0.16 / 0.91 / 2.07 * | 0.14 / 0.76 / 1.44; 0.16 / 0.90 / 1.45 |
| seed 3 | 0.14 / 0.63 / 1.46 | 0.16 / 0.78 / 1.46 |
| seed 4 | 0.14 / 1.40 / 3.00 | 0.15 / 0.97 / 1.46 |
| seed 5 | 0.16 / 0.87 / 2.12 | 0.16 / 0.69 / 1.45 |

No run with the change was lost and clean did not get worse, but the one loss of `main`
did not come back in two reruns either, so these runs cannot show that the change
prevents it; the replay above says it would not have.

**Not a default.** The change helps where the hold is the problem (a right answer that
scatters, or a turned `map -> odom` while the scans still fit), and does no harm in any
run here, but the crowd loss it was meant for starts earlier, in what the guards
accept while tracking, and is not fixed by it. Not shown: the EIL_Box platform alias
that motivated the agreement (no JEPLO data on this machine); more than one live run per
cell.

### RKO-LIO attitude from the gyro samples (2026-12-11)

The heading turn of 4-8 degrees in [the section above](#a-robust-release-agreement-2026-12-10)
and the 10-15 degree attitude break of [the rejection streak](#the-115-130-s-rejection-streak-on-outdoor_hard_02b-2026-11-30)
come from RKO-LIO, not the localizer. The handheld MID-360 swings at up to 330 deg/s
around 110-130 s; when the live odometry misses a scan or two there, it registers a
0.4-0.8 s interval from an attitude guess that rotates the last pose by the interval's
mean angular velocity, which is about 20 degrees off, and ICP settles near it. RKO-LIO
fork #48 adds `samplewise_gyro_prediction` (the guess takes its attitude from the
integrated gyro samples, as the deskew does); with `max_tilt_correction_deg: 1.0` it
removed every break in offline replays of 26 recorded live runs (lidar_slam #733,
which sets both in `rko_lio_mid360.yaml` and `rko_lio_mid360_handheld_outdoor.yaml`).

**This repository:** the online Koide RKO profile
(`tools/readme_media/koide_outdoor_hard_02b_online_rko.yaml`, `run_koide_public_bag.py`)
sets both keys. The `outdoor_hard_02b` case of `dynamic_obstacles.yaml` (and
`koide_outdoor.yaml`) passes no `rko_param_file`, so `rko_lio_odometry.launch.py` loads
the installed lidarslam's `param/rko_lio_mid360.yaml`: these cases get the keys from
lidar_slam #733 or later, and not from this repository. Both keys need the RKO-LIO fork
at `05af44d` or later; a fork build before it honours only the tilt limit, which then
holds the mean-rate guess (worse than neither, in the replays of #48).

**Live check.** RKO-LIO fork `c92e6f5` (Release) for every run, so before and after differ
only in the two keys; `ros2 param get` on the running node read `true` / `1.0` after and
`false` / `0.0` before. Jazzy, 4 vCPUs, one run at a time, quickstart and localizer as in
v1.14.0 (`main`'s later localizer changes are opt-in and off). Benchmark: `run_benchmark.py
tools/benchmark/suites/dynamic_obstacles.yaml --case outdoor_hard_02b --repeats 1`, clean
`--scenario crowd --fraction 0`, crowd `--scenario pedestrians --people 150 --person-shape
human --active 40: --seed N`; before with lidarslam `33e7cad`'s `rko_lio_mid360.yaml`
(neither key), after with #733's (both). A break is a change of `map -> odom` (from the
odometry's TF and the ground truth) of over 3 degrees in tilt or 2 in heading between 100
and 140 s. Median / p95 / max horizontal error (m), share over 1 m:

| run | before | after |
|---|---|---|
| clean 1 | 0.09 / 0.38 / 1.45, 0.006 | 0.09 / 0.41 / 1.45, 0.005 |
| clean 2 | 0.09 / 0.38 / 1.45, 0.006 | 0.09 / 0.35 / 1.45, 0.007 |
| clean 3 | 0.09 / 0.38 / 1.45, 0.005 | 0.09 / 0.39 / 1.45, 0.008 |
| crowd seed 1 | 0.15 / 1.03 / 1.45, 0.068 | 0.16 / 0.86 / 1.45, 0.008 |
| crowd seed 2 | **RKO break at 127 s (tilt +11.5, heading +6.0 deg): 2.12 / 10.92 / 11.82, 0.574** | 0.15 / 0.85 / 1.45, 0.008 |
| crowd seed 3 | 0.18 / 5.35 / 5.53, 0.400 (off from 87 s, before the swing; RKO intact) | 0.15 / 0.78 / 1.46, 0.008 |
| crowd seed 4 | 0.15 / 1.32 / 1.79, 0.094 | 0.15 / 0.92 / 1.45, 0.023 |
| crowd seed 5 | 0.15 / 0.90 / 1.45, 0.013 | 0.17 / 0.65 / 1.45, 0.008 (RKO tilt +1.8 deg, below a break) |

The break of seed 2 is the one #48 describes: RKO-LIO's odometry TF went from 126.7
to 127.1 s, and from there `map -> odom` kept 13 degrees of tilt to the end. Every run,
clean or not, before or after, has gaps of 0.3-0.5 s in its odometry at 105-135 s (the
odometry skips scans during the swing); which scans it misses decides how far the
mean-rate guess is off, so a break is rare and does not repeat. Of these first 5 crowd
seeds (one run each) one broke without the keys and none with them (none of 3 clean); seeds
6-15 below extend this to 15. One after run (seed 5) kept
about 1.5 degrees more tilt than the others from the swing on (3.4 against 2.0-2.2 at
140 s), below a break and without effect on its error. The clean runs are the same
before and after, and the after runs registered as many scans (2184-2208 against 2175-2210).

**Seeds 6-15 (2026-12-12).** The same benchmark and break test, with lidarslam `739882e`
(#733) installed: after is the unmodified suite (the default `rko_lio_mid360.yaml`, keys
on), before passes that file with the two keys removed as `rko_param_file`. Before and
after alternate per seed, one run each; `ros2 param get` read `false` / `0.0` and `true` /
`1.0` (seed 6's first pair missed the node and was repeated with the check: both ran clean,
0.15 / 0.64 / 1.47 before and 0.17 / 1.31 / 1.67 after). A clean run of the unmodified
suite gave 0.09 / 0.37 / 1.44 m, no break. This session ran slower than the first
(2085-2153 RKO registrations against 2175-2208), on both sides alike.

| run | before | after |
|---|---|---|
| crowd seed 6 | 0.17 / 0.70 / 3.16, 0.046 | 2.10 / 14.08 / 14.69, 0.532 (localizer lost, RKO intact) |
| crowd seed 7 | 5.36 / 22.33 / 24.25, 0.616 (localizer lost, RKO intact) | 0.15 / 0.72 / 1.45, 0.028 |
| crowd seed 8 | 0.15 / 1.15 / 2.49, 0.067 | 0.14 / 0.81 / 1.77, 0.018 |
| crowd seed 9 | 0.16 / 0.94 / 1.84, 0.036 | 0.16 / 0.70 / 1.45, 0.010 |
| crowd seed 10 | 0.16 / 0.89 / 1.47, 0.016 | 3.95 / 13.66 / 14.88, 0.610 (localizer lost, RKO intact) |
| crowd seed 11 | **RKO break at 118 s (tilt +2.4, heading -3.3 deg): 8.20 / 29.82 / 30.74, 0.603** | 2.01 / 6.59 / 7.23, 0.604 (localizer lost, RKO intact) |
| crowd seed 12 | 0.17 / 0.65 / 2.14, 0.009 | 0.18 / 0.77 / 1.88, 0.022 |
| crowd seed 13 | 0.46 / 4.62 / 5.72, 0.485 (localizer lost, RKO intact) | 0.19 / 1.50 / 1.73, 0.077 |
| crowd seed 14 | **RKO break at 127 s (tilt +9.9, heading +7.0 deg): 1.76 / 21.90 / 23.46, 0.563** | 0.17 / 0.78 / 3.99, 0.014 |
| crowd seed 15 | 0.17 / 0.71 / 1.67, 0.016 | 0.16 / 0.69 / 1.45, 0.009 |

Over the 15 seeds:

| | breaks | median of p95 (m) | worst max (m) | localizer lost without a break |
|---|---|---|---|---|
| before | 3 of 15 (seeds 2, 11, 14) | 1.15 | 30.74 | 3 (seeds 3, 7, 13) |
| after | **0 of 15** | 0.81 | 14.88 | 3 (seeds 6, 10, 11) |

With the keys RKO-LIO did not break in any of 15 crowd runs; without them it broke in 3
(20 %), each keeping a tilt or heading step to the end. The localizer's own losses are
another failure and the keys do not change them: in those six runs (seed 3 before and the
five marked "localizer lost") the true `map -> odom` (ground truth against RKO-LIO's TF)
stays within 1 degree of its value at 100 s through the swing, while the localizer's
`map -> odom` leaves it, at 87 s in seed 3 and at 120-175 s in the others, in the crowd
during the swing (the [rejection streak](#the-115-130-s-rejection-streak-on-outdoor_hard_02b-2026-11-30)).
They happen as often before as after (3 of 15 each) and do not repeat by seed (seed 6
after ran clean the second time).

`run_koide_public_bag.py` (1x, the online profile before and after this change), RMSE /
on / off the map / p95 (m), all passed, no break:

| run | before | after |
|---|---|---|
| 1 | 0.237 / 0.170 / 0.341 / 0.525 | 0.247 / 0.170 / 0.363 / 0.555 |
| 2 | 0.240 / 0.170 / 0.347 / 0.538 | 0.239 / 0.171 / 0.345 / 0.538 |

The same as the v1.14.0 check (0.242 / 0.170 m) within the run-to-run spread. These
runs, too, have odometry gaps of up to 0.5 s in the swing, and none broke before or
after: four runs cannot show the fix here, only that it costs nothing.

### Crowd losses in the swing: the guards' warmup after a stall (2026-12-12)

In the 30 crowd runs of [the section above](#rko-lio-attitude-from-the-gyro-samples-2026-12-11)
the localizer was lost six times while RKO-LIO's odometry stayed right (the true
`map -> odom` within 1 degree through the swing). The node's own log and the published
pose against the ground truth (`map -> odom` of the localizer against the true one) say
how:

- **Four of six (seeds 6, 10 after; 7, 13 before): a warmup restart.** At 113-121 s the
  localizer waited 1.0-1.3 s for a scan (`odometry seed gap of 1.1-1.5 s ... the seed
  correction guards warm up again`). Nothing jumped: the scans stall in the crowd
  pipeline during the swing (the localizer processes 3-4 scans per second there against
  6 clean), while RKO-LIO carries on. The restart turns off the per-scan and window
  guards (the tilt guard stays) until 5 accepted corrections in a row are within 0.3 m
  and 15 degrees. Among people, in the swing, the alignments answer 0.5-2 m, each is
  accepted and keeps the count at 0, so the guards stayed off for 11-26 s and let
  `map -> odom` turn by 3-15 degrees in heading (seed 10 after: +13 degrees in 1.3 s at
  130 s, accepted steps of 3-6 degrees) and slide 1-5 m. When the walker stops at 136 s
  the corrections back are beyond the 0.3 m guard, the release after 30 rejections finds
  no 10 that agree, and the heading error walks the pose off (5-25 m). This is the
  [slow-scan warmup restart](#a-slow-scan-restarted-the-guards-warmup) of 2026-11-29,
  its "gaps in the data still restart the warmup" item.
- **Two of six (seed 11 after, seed 3 before): a drift the armed guards let through.**
  No long warmup; accepted corrections under the guards' limits left `map -> odom`
  tilted by 4.5 degrees (inside the 5-degree tilt guard) or turned by 3 degrees, the
  height error grew 2-5 m while walking, and the corrections back were held. Not
  addressed here.

Across those 32 runs (seed 6 after twice), a warmup restart in 95-140 s that left the
guards off for over 10 s happened in 10, and 5 of them were lost (one with an RKO-LIO
break as well); of the other 22, 2 were lost without a break (and 2 by a break).

**The change** (opt-in): `seed_correction_guard_odometry_gap_sec` (default 1.0, as
before; quickstart and the config generator `--seed-correction-odometry-gap-sec`, 0 =
the default). The guards warm up again only when two odometry seeds are more than this
far apart and the localizer waited as long (or a scan in between had no odometry
seed). With 2.5 s, the 1.0-2.0 s stalls of the swing keep the guards; a longer stall of
the odometry (the 3.7 s of a G2 query, [above](#a-reinitialization-reset-to-a-candidate-28-m-away-2026-11-30))
still restarts the warmup. An odometry that does jump within a shorter gap is then
corrected only at the guards' release (30 rejections, with the agreement), not by NDT
in the warmup.

**Live** (Jazzy, 4 vCPUs, one run at a time; this build from the branch for both
sides, off = nothing passed, on = `--quickstart-args=--seed-correction-odometry-gap-sec=2.5`;
RKO-LIO fork `c92e6f5`, lidarslam `739882e`, keys on; `run_benchmark.py
tools/benchmark/suites/dynamic_obstacles.yaml --case outdoor_hard_02b --repeats 1`,
crowd `--scenario pedestrians --people 150 --person-shape human --active 40: --seed N`,
clean `--scenario crowd --fraction 0`; off and on alternate per seed). Median / p95 / max
horizontal error (m), share over 1 m; bold: p95 over 1.5 m; warmup restarts in 95-140 s
(the longest span with the per-scan and window guards off):

| run | off: median / p95 / max (m), >1 m | restarts 95-140 s (longest unguarded) | on: median / p95 / max (m), >1 m | restarts |
|---|---|---|---|---|
| crowd seed 1 | 0.17 / 0.84 / 1.45, 0.008 | 1 (4 s) | 0.18 / 0.80 / 1.45, 0.009 | 0 |
| crowd seed 2 | 0.15 / 0.85 / 1.45, 0.008 | 1 (4 s) | 0.15 / 0.84 / 1.45, 0.008 | 0 |
| crowd seed 3 | 0.14 / 0.57 / 1.45, 0.009 | 1 (3 s) | 0.14 / 1.01 / 1.46, 0.057 | 0 |
| crowd seed 4 | 0.15 / 0.76 / 1.46, 0.008 | 0 | 0.14 / 0.92 / 1.46, 0.024 | 0 |
| crowd seed 5 | 0.15 / 0.80 / 1.45, 0.006 | 0 | 0.16 / 0.83 / 1.45, 0.009 | 0 |
| crowd seed 6 | **3.79 / 10.44 / 10.82, 0.573** | 2 (10 s) | 0.15 / 0.64 / 1.47, 0.009 | 0 |
| crowd seed 7 | 0.15 / 0.57 / 2.48, 0.022 | 1 (16 s) | 0.15 / 0.50 / 1.44, 0.008 | 0 |
| crowd seed 8 | **2.56 / 10.27 / 10.95, 0.573** | 1 (6 s) | 0.17 / 0.66 / 1.46, 0.009 | 0 |
| crowd seed 9 | 0.16 / 0.72 / 1.76, 0.009 | 1 (8 s) | 0.17 / 0.77 / 1.45, 0.009 | 0 |
| crowd seed 10 | 0.15 / 0.56 / 1.45, 0.007 | 1 (3 s) | 0.16 / 0.63 / 1.45, 0.008 | 0 |
| crowd seed 11 | **0.17 / 1.60 / 3.16, 0.108** | 2 (16 s) | 0.16 / 0.59 / 1.45, 0.009 | 0 |
| crowd seed 12 | 0.16 / 0.68 / 1.44, 0.010 | 0 | **1.46 / 8.36 / 9.77, 0.564** | 0 |
| crowd seed 13 | **0.19 / 2.90 / 4.93, 0.142** | 2 (20 s) | 0.16 / 0.67 / 1.47, 0.011 | 0 |
| crowd seed 14 | 0.15 / 0.79 / 1.44, 0.007 | 0 | 0.16 / 0.65 / 1.45, 0.010 | 0 |
| crowd seed 15 | 0.18 / 0.70 / 1.45, 0.011 | 0 | 0.16 / 0.64 / 1.45, 0.009 | 0 |
| clean (on: 3 runs) | 0.08 / 0.28 / 1.45, 0.006 | 0 | 0.09 / 0.40 / 1.45, 0.007; 0.08 / 0.31 / 1.45, 0.007; 0.09 / 0.42 / 1.45, 0.008 | 0; 0; 0 |

| | lost (p95 > 1.5 m) | median of p95 (m) | worst max (m) | warmup restarts in 95-140 s |
|---|---|---|---|---|
| off | 4 of 15 (seeds 6, 8, 11, 13) | 0.79 | 10.95 | 13 in 10 runs |
| on (2.5 s) | 1 of 15 (seed 12) | 0.67 | 9.77 | 0 |

Every off loss followed a warmup restart in the swing (at 117-126 s, guards off for 6-20
s, 2.3-4.9 m and 6-11 degrees of heading error by the time they were back). No on run
restarted the warmup in the swing (one restart in all 15 on runs, a 2.5 s gap with an
unseeded scan; the off runs had 5-13 each, most of them 1.0-2.0 s gaps). The on loss (seed 12)
is the other mechanism: the guards stayed armed, an accepted alignment at 134 s turned
`map -> odom` by 3.5 degrees, the corrections back (1.0-1.7 m) were held and disagreed at
the release, and the pose walked off from 150 s; seed 12 off tracked. Clean runs are
unchanged (p95 0.31-0.42 m on, 0.28 off; the 2026-12-11 clean runs 0.35-0.41). Two runs
(clean on 3, seed 6 on) carry the runner's "odometry stalled" warning (a 14-20 s RKO-LIO
registration loop); both tracked, and the odometry TF had no gap over 1.5 s.

With one run per cell, 4 of 15 against 1 of 15 is not significant on its own (Fisher
p = 0.33) and these losses do not repeat by seed (seed 6 was lost here off, and lost once in three
runs on 2026-12-12; seed 10, lost there, tracked here on both sides). What the runs do show is
the mechanism: the on runs never opened the 10-25 s unguarded window the off losses all
went through. **Not a default yet**: the cost is that an odometry that jumps within a
1-2.5 s gap is held until the guards' release instead of pulled in by NDT, which these
runs do not exercise (the odometry jump release, `--seed-correction-odometry-jump-release-m`,
looks only at intervals up to 0.5 s). Not run: the Go2 / JEPLO suites (no JEPLO data on
this machine), a replay with injected odometry jumps across a gap, more than one run per
seed. The guarded drift (seeds 11 after and 3 before of 2026-12-11, seed 12 on here)
remains.

### Crowd drift after accepted swing corrections: a negative result (2026-12-13)

The drift left over in [the section above](#crowd-losses-in-the-swing-the-guards-warmup-after-a-stall-2026-12-12)
(the guards armed, the corrections under their limits) has a mechanism, and the one
fix tried for it did not help. Nothing is merged and no default changes.

**Mechanism** (`outdoor_hard_02b`, 150 pedestrians, the 102-135 s swing). When the
odometry has turned more than about 20 degrees since the last accepted scan, half of
the accepted corrections tilt the pose by more than 2 degrees (2-8 degrees of tilt,
1-3.5 degrees of heading), with a good fitness (0.1-0.4) and under 0.3 m of
translation. In calm walking the tilt per correction has a median of about 0.3
degrees, p95 1.4 degrees, and 3% are over 2 degrees. The guards let them through:

- the tilt guard limits the total tilt of `map -> odom` (5 degrees), not the step, so
  `map -> odom` bounces by 0.5-4.9 degrees;
- the per-scan heading limit is 15 degrees;
- at the release (after 30 rejections) the tilt guard is skipped, and the released pose
  becomes the new tilt reference.

The drifting runs leave the swing with `map -> odom` several degrees off (median tilt
error at 140 s 2.9 degrees, against 0.2-0.3 degrees in runs that tracked), then drift;
the corrections back are held and the release agreement fails. Seed 7 of the third arm
below: corrections at 109-110 s with tilt 4.2 / 7.6 degrees and heading +2.2 / -1.7
degrees, then no accepted correction for 29 s and 3-5 m off. The earlier seed 12 loss
was a release at 134 s that turned the heading by 3.1 degrees and the tilt by 3.6.

**Tried**, all on top of `seed_correction_guard_odometry_gap_sec` 2.5, 15 crowd seeds
and 2 clean runs per arm, one run per seed, main `5b1c799` (`run_benchmark.py
tools/benchmark/suites/dynamic_obstacles.yaml --case outdoor_hard_02b --repeats 1`,
crowd `--scenario pedestrians --people 150 --person-shape human --active 40: --seed N`):

- **base**: the gap 2.5 s alone.
- **rot2**: a prototype per-correction rotation limit of 2 degrees (opt-in, rejecting
  an odometry-seeded correction that turns the pose by more than the limit once the
  guards are warmed up; not merged, so not in the repository).
- **rel**: the release agreement of 8 of 10 with a rigid check (#379).
  `odometry_restart` and planar-odometry options (#391) address other causes (odometry
  restarts, planar odometry on ramps) and were not run.

| | lost (p95 > 1.5 m) | median of p95 (m) | worst max (m) |
|---|---|---|---|
| base | 0 of 15 | 0.82 | 3.59 |
| rot2 | 3 of 15 (seeds 3, 4, 15) | 0.79 | 214.55 |
| rel | 2 of 15 (seeds 7, 12) | 0.76 | 5.81 |

Clean runs: no loss in any arm. rot2 did what it was meant to: the median tilt error
at 140 s fell from 2.89 to 1.27 degrees and the heading error from 0.86 to 0.25
degrees (Mann-Whitney p = 0.12 and 0.34, so not significant at n = 15). But seed 15
failed because of it: consecutive swing rejections, a release at 113.9 s that
restarted the warmup, and the unguarded swing corrections that followed took the pose
72 m off. Seeds 3 (startup) and 4 (off the map, re-acquisition 170-250 s) are other
modes, unrelated to the limit. rel lost seeds 7 and 12, both this mechanism: it
does not stop the bad corrections, it only changes how the hold ends.

<details>
<summary>Per seed: median / p95 / max horizontal error (m)</summary>

| run | base | rot2 (rotation rejections) | rel |
|---|---|---|---|
| seed 1 | 0.17 / 1.03 / 1.46 | 0.18 / 1.01 / 5.90 (166) | 0.15 / 0.85 / 1.45 |
| seed 2 | 0.15 / 0.91 / 1.46 | 0.16 / 0.88 / 1.45 (162) | 0.19 / 1.49 / 1.98 |
| seed 3 | 0.16 / 1.21 / 3.59 | **0.58 / 205.24 / 214.55** (4) | 0.13 / 0.71 / 1.46 |
| seed 4 | 0.16 / 1.03 / 1.46 | **0.29 / 3.48 / 3.85** (122) | 0.15 / 1.17 / 2.01 |
| seed 5 | 0.15 / 0.82 / 1.45 | 0.14 / 0.86 / 1.46 (110) | 0.16 / 0.84 / 1.45 |
| seed 6 | 0.16 / 1.07 / 1.47 | 0.22 / 0.77 / 2.95 (62) | 0.17 / 0.60 / 1.47 |
| seed 7 | 0.15 / 0.48 / 1.45 | 0.14 / 0.61 / 1.45 (130) | **2.95 / 5.57 / 5.81** |
| seed 8 | 0.16 / 1.00 / 1.46 | 0.18 / 0.53 / 1.46 (198) | 0.16 / 0.59 / 1.46 |
| seed 9 | 0.16 / 0.79 / 1.45 | 0.17 / 0.79 / 2.55 (154) | 0.16 / 0.76 / 1.45 |
| seed 10 | 0.15 / 0.74 / 1.45 | 0.13 / 0.78 / 1.45 (156) | 0.16 / 1.22 / 1.70 |
| seed 11 | 0.16 / 0.68 / 1.46 | 0.14 / 0.71 / 1.61 (114) | 0.17 / 0.72 / 1.46 |
| seed 12 | 0.17 / 0.69 / 1.45 | 0.18 / 0.56 / 1.44 (156) | **0.17 / 3.45 / 3.68** |
| seed 13 | 0.17 / 0.60 / 2.11 | 0.16 / 1.19 / 1.59 (102) | 0.15 / 0.69 / 1.81 |
| seed 14 | 0.16 / 0.82 / 1.57 | 0.16 / 0.77 / 1.44 (180) | 0.16 / 0.75 / 1.45 |
| seed 15 | 0.16 / 0.95 / 1.46 | **20.22 / 72.22 / 73.83** (68) | 0.17 / 0.68 / 1.45 |
| clean 1 | 0.08 / 0.35 / 2.97 | 0.08 / 0.29 / 1.44 (236) | 0.08 / 0.30 / 1.45 |
| clean 2 | 0.08 / 0.27 / 1.45 | 0.08 / 0.29 / 1.45 (278) | 0.08 / 0.88 / 1.44 |

</details>

**Reading it.** Fisher exact, base against rot2 p = 0.22, against rel p = 0.48. Base
lost 0 of 15 here and 1 of 15 on 2026-12-12, so this loss occurs in roughly 0-7% of
runs; telling a fix from noise would take about 50 runs per arm, which is not worth
the machine time for a rare mode. **Not merged, defaults unchanged.** Ideas left
untested: clamp instead of reject (accept the translation, keep the odometry's
attitude), and not restarting the warmup on a release during the swing (the way
seed 15 failed).

### Map-difference object detection with the localizer's pose (2026-11-30)

The prototype above, productised as a detector: `tools/perception/map_diff_object_detector.py`
(detection only: it reads the scan the localizer reads and publishes a
`vision_msgs/Detection3DArray`, [perception.md](perception.md)), scored against the
injector's people in the same run as the localization. The question here is not
whether it helps registration (above: it did not) but how good the boxes are, and how
much that depends on the localizer's pose. **Where the pose is right (under 0.3 m
off), the detector finds about 62% of the visible people with 80% of its boxes right,
and flags 66% of the injected points at 98% precision. Its tracks do not last (16% of
the matches change id), and in a run without people it still reports about 10 objects
a scan.**

**Setup.** Koide `outdoor_hard_02b`, `--scenario pedestrians --people 150 --person-shape
human --active 40:`, seeds 1-3, one run each, on `main` at `d47b7ac` (with the tilt
guard, so none of the runs is lost) plus this change, `--detector ""` (the detector's
defaults), Release, Jazzy, 4 vCPUs, 1x, RKO-LIO odometry on the clean cloud, quickstart
defaults. The localizer reads the injected cloud directly (no filter); the detector
reads the same cloud, plus its CPU. One clean run (`--people 0`). The ground truth is
each person with at least 10 injected points in the scan (about 73 per scan, up to 45
m away); a detection matches a person within 1 m in x, y, one to one, closest first.
The localization is the nearest pose within 0.25 s against the ground truth. Localization
of the runs (median / p95 / max m): seed 1 0.14 / 0.87 / 3.07, seed 2 0.15 / 0.81 /
1.45, seed 3 0.13 / 0.98 / 1.46, clean 0.08 / 0.26 / 1.45. Perception pooled over
the three seeds' scans after the first person (40 s on):

| localization at the scan | scans | people | objects P | objects R | ID switches | points P | points R |
|---|---|---|---|---|---|---|---|
| under 0.3 m | 2941 | 214298 | 80% | 62% | 19262 | 98% | 66% |
| 0.3-1 m | 1660 | 122415 | 57% | 53% | 14297 | 79% | 69% |
| 1 m and more | 193 | 13358 | 36% | 26% | 1455 | 81% | 45% |
| no pose within 0.25 s | 612 | 45314 | 67% | 51% | 5297 | 88% | 62% |

Per seed (P / R of the objects):

| seed | under 0.3 m | 0.3-1 m | 1 m and more | median centre error under 0.3 m / 0.3-1 m (m) |
|---|---|---|---|---|
| 1 | 81% / 61% | 59% / 54% | 40% / 22% | 0.22 / 0.57 |
| 2 | 80% / 62% | 58% / 55% | 48% / 25% | 0.21 / 0.58 |
| 3 | 80% / 62% | 55% / 49% | 33% / 30% | 0.20 / 0.62 |

- **The pose matters.** Precision and recall fall as the pose error grows, the points'
  precision from 98% to 79%, and the boxes' centres move with it (median error 0.2 m
  under 0.3 m, 0.6 m at 0.3-1 m). The 1 m and more bucket has few scans (193) in these
  tracked runs, so its numbers are loose; a localizer that is really lost gets almost
  nothing from the detector, which was seen in runs on the code before the tilt guard
  and is not measured here.
- **ID switches** are high: 19262 over 123 k matches (15%) under 0.3 m. A person's track
  breaks and a new one has to be confirmed (5 scans) before it is reported again.
  `--merge-gap-m` (0.4 m: fragments of one person are one box) is on; it was not
  compared with it off. Where the misses are (a person not yet dynamic, merged with a
  neighbour, split into fragments) was not broken down.
- **Latency** (receive less the scan's stamp, sim time): 0.34-0.36 s median, 0.64-0.73 s
  p95 in the crowd runs (0.14 / 0.44 s clean). The scan waits for the localizer's
  `map -> sensor` at its stamp (a median of 66-78 ms, up to the 0.2 s `tf_timeout`;
  71-75% of the crowd scans got the stamped pose, 90% of the clean ones, the rest the
  odometry composition), and the node computes 29-32 ms at the median (90-103 ms p95).
  At 1x it keeps up with the scans it receives.

**False positives from real moving things, and noise.** The clean run gave 9.7
detections per scan on average (89% of the scans had at least one; 33 at p95) while
the localizer tracked. The crowd runs before the people start gave 7.3-10.6 per scan.
There is no ground truth for the real scene, so this counts everything: real pedestrians
and cars, and what the map does not hold (vegetation, a car that was not there when
the map was built, a place the map lacks), whose clusters move in x, y as the view of
them changes. The same objects count among the false positives after the people
start, so the precision above is a lower bound for the people. **This is the
detector's weak point: it is not usable as a "people only" detector on this scene
without more filtering.**

**Limits.**

- One bag, one simulated obstacle type, 3 seeds, one run each; the 1 m and more
  bucket is small.
- The detector adds a Python process (30 ms a scan) and the recorder; they were not
  run against a no-detector control on this `main`, so the detector's CPU is not shown
  to be harmless for the localization (all three runs tracked).
- A detection counts for a person only within 1 m of the box's centre; a box over two
  people matches one.
- The score covers injected people only; real objects in the bag are not in the
  ground truth, and the points' score likewise.
- `summary.md` flags every run, the clean one and earlier runs without the detector
  included, as "odometry stalled": RKO-LIO's worst single registration loop took 11-12
  s (its exit profile: 2131 loops, 148 ms on average, worst case 0.08 Hz; healthy
  replays peak at about 6 s, on the first scan). It appears with the machine otherwise
  idle (the run holds the CPU lock) and looks like one start-up outlier, not a
  stall; the check's 10 s threshold is below it here. It was not investigated further
  and not changed.
- Recall is bounded by the 5-scan confirmation (about 0.5-1 s of every person's walk is
  not reported) and by the 40 m range.
- Humble and Jazzy ship `vision_msgs` 4. Foxy ships 2.x, which has no
  `ObjectHypothesisWithPose.hypothesis`; the node exits there with an install hint
  (not run on Foxy or Humble).

### Map-difference detector: people in a crowd told apart (2026-12-30)

The detector above found 62% of the visible people where the pose was right. Scored
offline at the **ground-truth** poses it still found 61%, so the pose was not the
cause. What was (Koide `outdoor_hard_02b`, 150 people, seed 1, 60-100 s of the bag):

- 19% of the people shared a box with a neighbour: the largest part of the misses.
- Where the map has no points at all (the robot itself is off the map for about 45 s
  of this bag) everything is off the map, and walls and trees that jitter in the
  tracker passed the speed threshold: 27 false movers a scan at 180-220 s, against 5
  at 60-100 s.
- Nearly all the "extra" boxes on injected points (9.9 of 10.1 a scan) were boxes round
  a real person with fewer than 10 points, whom the ground truth leaves out. **The
  objects' precision here and above is therefore a lower bound**: 94% of the boxes were
  on a person, not 78%.

Changed: clusters are cut between their density peaks, and are no longer joined after
(`merge_gap_m` 0); a track is dynamic when its fitted speed is 4 times its standard
error; off the map's coverage, what stays in its voxels is structure; and clusters that
move at 3 m/s or more are tracked whole on coarser cells
([parameters](perception.md#running-it)).

**Offline, ground-truth poses, windows and seeds not used for tuning:**

| window | | objects P | objects R | ID switches per match | boxes on a person |
|---|---|---|---|---|---|
| 110-145 s, seed 3 | before | 79% | 61% | 15% | 94% |
| | after | 81% | 78% | 9% | 94% |
| 235-265 s, seed 4, `--people-motion smooth` | before | 69% | 64% | 13% | 87% |
| | after | 78% | 81% | 7% | 94% |

Vehicles (`--scenario traffic --seed 1`, 158-188 s, 210 vehicle-scans at over 3 m/s with
at least 10 points): at least half of the vehicle's points boxed in 19% before, 50% after.

**Live**, as in the section above (localizer, odometry, injector and detector on 4 vCPUs
at 1x), before and after in turn, one run each:

| seed | detector | objects P / R, under 0.3 m | objects P / R, all scans | ID switches per match, under 0.3 m | detections per scan before the people | detector ms (median / p95) | latency s (median / p95) |
|---|---|---|---|---|---|---|---|
| 1 | before | 81% / 61% | 69% / 55% | 15% | 8.8 | 32 / 90 | 0.36 / 0.73 |
| 1 | after | 83% / 69% | 79% / 66% | 10% | 5.9 | 41 / 78 | 0.51 / 1.26 |
| 3 | before | 77% / 64% | 73% / 59% | 15% | 9.3 | 34 / 114 | 0.38 / 0.83 |
| 3 | after | 84% / 70% | 76% / 64% | 11% | 2.6 | 39 / 72 | 0.41 / 1.18 |

- The gain live (6-8 points of recall) is less than half of the gain offline (17). The
  localizer's pose moves by up to 0.3 m there and scans are dropped; which of the two
  costs more was not separated.
- **The latency grew**, its p95 from 0.7-0.8 s to about 1.2 s.
- Localization (median / p95 / max m): seed 1 0.14 / 0.89 / 2.41 before, 0.13 / 0.53 /
  1.53 after; seed 3 0.14 / 0.43 / 2.20 and 0.17 / 0.67 / 1.93. An earlier run of seed 1
  with a slower version of the new detector (56 / 139 ms) was up to 7.1 m off for a
  while (12.5% of its poses over 1 m). It did not repeat; with one run each, an effect
  of the detector's load on the localizer is not excluded.
- A vehicle is still missed about half of the time, a person who stops soon after
  starting is dropped, and `filter` mode was not measured again.

**Vehicle boxes round groups, and branches in a person's box (same day).** A group that
people join and leave has a centre that runs ahead of them, and was taken for a vehicle;
branches over a person were part of the box. A vehicle is now refused when more than half
of its points are people seen walking, and points over 2.1 m go when a 0.4 m gap is under
them. Offline at ground-truth poses, 40-59 s, seed 3: boxes wider than 1.5 m from 1.2 to
0.7 a scan, taller than 2.1 m from 2.7 to 0.9, objects P / R 85% / 76% and 84% / 77%.
Live, one run each, under 0.3 m: seed 1 P / R 83% / 70%, seed 3 83% / 64% (70% above); the
two pooled 83% / 67%, 10% ID switches, 7.0 detections per scan before the people (4.6
above). Offline the people's recall did not fall in any window, so the live difference is most
likely the spread between runs, which one run each cannot show. Latency (median / p95 s)
0.36 / 0.76 and 0.66 / 1.45.

### Failure modes

| failure | where | load |
|---|---|---|
| **Rejection streak, then no pose** (no odometry): the inlier-ratio gate rejects exact alignments | Boreas alongside and parked | from 11-12% of the voxels |
| **Drag** (slow bias): accepted alignments pulled toward the obstacles | Boreas without the gate (28%: RMSE x2.6, max 1.6 m); Go2 crowd 50% (p95 x5; 2026-11-29: x2-3); Koide crowd 28-43% (drifts off; 2026-11-29: the guards' warmup restarted by a slow scan let it through, [fixed](#a-slow-scan-restarted-the-guards-warmup)) | 28-50% |
| **Wrong convergence** (jump) | Boreas without the gate, 43% | 43% |
| **G2 startup failure**: no unambiguous candidate, manual pose | Go2 crowd and fixed obstacles: 1 of 6 runs started at 11-15%, 0 of 12 at 26-44% ([below](#g2-startup-among-obstacles)); not Koide once the obstacles stand on the ground (11 of 12 at 0-43%) | from 11% of the points on the Go2 |
| **Blind scan**: too few map points left to register | Boreas alongside 39%, parked lot | 30-40% of the voxels |
| CPU overrun | not the cause of a failure here; NDT takes longer among people (Go2 at 50%: 46 ms median, 262 ms p95 per alignment, against 20 / 109 ms clean; the scans come at 10 Hz) | - |

Robust as it is: crossing traffic (Boreas, 7% of the voxels, the most a crossing reaches
around a car), and the Go2 with odometry up to about 40% of the points.

### G2 startup among obstacles

Obstacles from the first scan, quickstart with odometry, 3 seeds per cell (`--seed 1-3`),
the share reached in points. Koide plays the first 90 s
(`run_benchmark.py --play-duration 90`; its clean start takes 11-19 s). "Started" is a
first pose within 1 m; no run started wrong unless noted. "ground band" is the
experiment below, `--global-ground-band-m 2.0`.

| data, scenario | share | main: started, first pose (s) | ground band: started |
|---|---|---|---|
| Go2, crowd | 0 | 3 of 3, 6.8-9.1 s | 3 of 3 |
| Go2, crowd | 0.12-0.13 | 1 of 3, 12.6 s | 1 of 3 |
| Go2, crowd | 0.28-0.29 | **0 of 3** | 0 of 3 |
| Go2, crowd | 0.42-0.44 | **0 of 3** | 0 of 3 |
| Go2, fixed people and cars (`startup`) | 0.11-0.15 | 1 of 3, 8.3 s | 1 of 3 |
| Go2, `startup` | 0.26-0.28 | **0 of 3**, and 1 started 2.7 m off | 0 of 3 |
| Go2, `startup` | 0.32-0.41 | **0 of 3** | 0 of 3 |
| Koide 02b, crowd | 0 | 3 of 3, 12.5-13.3 s | 3 of 3 |
| Koide 02b, crowd | 0.13 | 3 of 3, 12.5-19.0 s | 3 of 3 |
| Koide 02b, crowd | 0.29 | 3 of 3, 14.8-17.3 s | 3 of 3 |
| Koide 02b, crowd | 0.43-0.44 | 2 of 3, 10.3-12.0 s (first fix 0.43 / 0.08 m) | 2 of 3 (0.16 / 0.56 m) |
| Koide 02b, crowd 1.2 m too high (2 seeds) | 0.30 | **0 of 2** | 0 of 2 |

Every run that did not start ended at `manual_pose_required` after six queries. The
Koide `startup` scenario placed nothing: it puts the obstacles around the first pose of
the ground truth, which for 02b is the start of 02a.

So the G2 startup failure is the Go2's, in the 10 m x 4 m capture room. Koide's failure
in the first measurement came from the obstacles floating 1.2 m up, into the 2D search's
band (0.5-5 m above the sensor, 1.8-6.3 m above the ground there); standing on the
ground, a crowd stays below it. Replaying the floating crowd reproduces the failure.

What was tried for the Go2, offline first (`g2_offline_probe.py --inject`, 30 queries
in the first 30 s of EIL_Box on the EIL_Mix map, the suite's G2 settings, ground truth
for the attitude):

- **A height band above the ground** (the primary idea): search and score only the
  points 2-3 m above the ground, which people (1.7 m) and cars (1.5 m) do not reach.
  The Go2's MID-360 is mounted upside down 0.4-1.0 m up and sees up to 7 degrees above
  its plane, so in the room almost nothing lies that high: 0-10 points 2 m above the
  floor in 5 of 6 scans with a crowd on 0.25, 5-217 at 1.5 m, and those still 8-100%
  obstacle (the sixth scan, looking down the room: 2216 points, none on people). The band
  had too few points and fell back to the usual one in 28 of 30 queries; the replays
  above match main. On Koide's first scan the band's edge at 2 m above the ground kept
  the truth among the 2D candidates where main's 0.5 m above the sensor lost it to a
  tie (0.29 and 0.40 of the points), but in the replays main started anyway, from later
  views. Scoring only the band's points with NDT moved Koide's refined start 0.6 m
  instead of 0.3-0.5 m (the height is free without the ground) and did not separate the
  places better. Not merged.
- **Removing compact clusters** (connected 0.25 m cells more than 0.25 m above the
  ground within 15 m, at most 1.2 or 2.0 m across, below 2.5 m): it removed 7-15% of
  the points against 28% on people, since people next to walls or to each other merge
  with them, and it cost the clean case (truth on top 0.90 → 0.77-0.80). With the crowd
  at 0.28: truth on top in 0.23-0.27 of the queries (main 0.23), true-pose fitness 0.29-0.30
  against 0.22 for the best wrong place (main 0.85 against 0.64). Not pursued.
- **Range weighting** does not apply: the whole room is within 10 m.
- **Trimmed or inlier-based fitness** was checked offline in the first measurement and
  did not separate the places either (above).

The ground estimate those checks used (2nd percentile of the levelled heights 1-40 m
away) was within 0.1 m of the floor on the Go2 (median error 0.03-0.07 m, 120 scans of
EIL_Box and EIL_Stairs) and -0.01 m on Koide (19 scans; 5% more than 0.5 m off): good
enough for a band, but the Go2 has nothing above it.

### The fix: the map-distance prefilter

`map_distance_filter_m` aligns only the scan points within that distance of the map at
the predicted pose, so the obstacles leave the alignment, the fitness and the inlier
ratio together. It covers moving and parked obstacles alike, which a temporal filter
would not (a parked car is static, a truck alongside is static relative to the sensor),
and it needs no change to NDT_OMP (whose outlier model is fixed) or small_gicp. The
prediction must be good, so the filter widens with the time since the last accepted
scan, waits for a few accepted scans after an initial pose and aligns the whole scan
when too little is left. It does not help global localization, which has no pose to
filter at.

Real data, the filter on (one run each):

| data | main | fix |
|---|---|---|
| Boreas 120 s, preset, 1x | RMSE 0.132 m, p95 0.24, max 0.41, 100% | 0.130 m, 0.24, 0.43, 100% (0.5 m) |
| Boreas, filter off | | byte-identical trajectory |
| Istanbul A (two runs) / B / C, horizontal RMSE | 0.225, 0.302 / 0.752 / 0.456 m | 0.5 m: 0.243, 0.305 / 0.760 / 0.470 m; 1.0 m: 0.459, 0.232 / 0.753 / 0.467 m |
| Go2 cross-session, EIL_Box map → EIL_Stairs: first pose, median / p95 / max xy | 12.6 s, 0.02 / 0.25 / 0.47 m | 11.1 s, 0.02 / 0.12 / 0.34 m |
| Go2, EIL_Stairs map → EIL_Box | 13.3 s, 0.04 / 0.17 / 1.31 m | 8.8 s, 0.04 / 0.16 / 0.35 m |
| Go2, Long_Stairs map → Outdoor2 | 12.3 s, 0.02 / 0.04 / 0.07 m | 11.6 s, 0.02 / 0.04 / 0.07 m |
| Go2, EIL_Mix map → EIL_Mask1 | 6.8 s, 0.02 / 0.07 / 0.20 m | 9.3 s, 0.02 / 0.07 / 0.17 m |
| Go2, EIL_Mix map → EIL_Box (the stress test's clean run) | 9.3 s, 0.026 / 0.11 / 0.36 m | 9.1 s, 0.026 / 0.09 / 0.23 m |
| Koide outdoor_hard_02b | see above | see above |

Istanbul has no dynamic-obstacle problem to fix, and the filter changes little there:
the window A runs spread 0.23-0.30 m on main alone, and one 1.0 m run spiked to 0.46 m
(z p95 1.28 m) while its repeat scored 0.23 m. Its map is sparse (good alignments have
58-93% of their points within 0.5 m,
[troubleshooting](troubleshooting.md#symptom-good-alignments-rejected-where-the-map-misses-structure)),
so the filter also drops correct points there; it is not recommended for that preset.

**CPU:** one nearest-neighbour search per scan point, on the target's existing tree.
Boreas (about 3000 voxels): 2.4 ms median, 6.1 ms p95 per scan at 1x, against 12.6 ms
for the alignment, which did not change (12.3 ms on main); the localizer used 106 against
96 CPU-ms per scan. Go2 and Koide (11-30k points, no voxel filter): 5-10 ms median, 8-20 ms
p95, on 4 threads.

### Why it is not a quickstart default

The [defaults with odometry prediction](#defaults-with-odometry-prediction) turned on
three settings that had held up on every clean case. The same A/B for
`--map-distance-filter-m 0.5` (with `map_distance_filter_warmup_accepts: 5`, its
default) did not pass: it removes the tracking failures among people, but on clean
cross-session data it adds slides of up to 1.2 m that the window guard and the seed
guard alone do not have. It stays opt-in.

Measured 2026-11-27 on `main` at `33f7318`, Jazzy, 4 vCPUs, replay at 1x, RKO-LIO
odometry with odometry prediction on (so quickstart's three odometry defaults are on in
both arms), standalone profile. **A** passes `--map-distance-filter-m=0`, **B**
`--map-distance-filter-m=0.5`; 3 runs per case and arm (stress: seeds 1-3), alternating
A and B. The suites are `go2_jeplo_cross_session.yaml` (15 of its 16 cases: the
Long_Stairs bag for Outdoor2 → Long_Stairs was not available), `koide_outdoor.yaml`
(`outdoor_hard_01a` and `02b`; 01b, 02a and the kidnap sequences were not available)
and `dynamic_obstacles.yaml` with the injector standing obstacles on the map's ground
(`--map`). Boreas and Istanbul run presets, not quickstart, and were not repeated
(see the table above: unchanged with the filter off, little change with it on).

**Clean data.** Initialized / wrong start / manual pose over the runs, then RMSE,
p95 and max horizontal error in m, as the range over the runs that started:

| case (map → scans) | A | B | A: RMSE / p95 / max | B: RMSE / p95 / max |
|---|---|---|---|---|
| EIL_Box → EIL_Box | 3 / 0 / 0 | 3 / 0 / 0 | 0.029 / 0.04-0.05 / 0.19-0.20 | 0.029 / 0.04-0.05 / 0.19-0.20 |
| EIL_Box → EIL_Mask1 | 3 / 0 / 0 | 3 / 0 / 0 | 0.042-0.097 / 0.08-0.24 / 0.17-0.53 | 0.042-0.148 / 0.08-0.42 / 0.17-0.48 |
| EIL_Box → EIL_Mix | 3 / 0 / 0 | 3 / 0 / 0 | 0.044-0.088 / 0.08-0.17 / 0.32-0.52 | 0.055-0.066 / 0.08-0.10 / 0.37-0.47 |
| EIL_Box → EIL_Stairs | 3 / 0 / 0 | 2 / 0 / 1 | 0.059-0.072 / 0.13-0.15 / 0.38-0.59 | 0.056-0.070 / 0.12-0.14 / 0.33-0.50 |
| EIL_Mix → EIL_Box | 3 / 0 / 0 | 3 / 0 / 0 | 0.046-0.048 / 0.09-0.10 / 0.23-0.25 | 0.046-0.050 / 0.09-0.10 / 0.26-0.27 |
| EIL_Mix → EIL_Mask1 | 3 / 0 / 0 | 3 / 0 / 0 | 0.033-0.040 / 0.06-0.07 / 0.15-0.20 | 0.032-0.038 / 0.06-0.07 / 0.16-0.22 |
| EIL_Mix → EIL_Mask2 | 3 / 0 / 0 | 3 / 0 / 0 | 0.031-0.060 / 0.05-0.06 / 0.20-0.48 | 0.030-0.063 / 0.05 / 0.23-0.48 |
| EIL_Mix → EIL_Mix | 3 / 0 / 0 | 3 / 0 / 0 | 0.034-0.035 / 0.06 / 0.27-0.28 | 0.034 / 0.05-0.06 / 0.21-0.27 |
| EIL_Mix → EIL_Stairs | 3 / 0 / 0 | 3 / 0 / 0 | 0.068-0.071 / 0.12 / 0.53 | 0.069-**0.108** / 0.12-**0.31** / 0.52-**0.73** |
| EIL_Stairs → EIL_Box | 3 / 0 / 0 | 3 / 0 / 0 | 0.066-0.075 / 0.12-0.18 / 0.35-0.40 | 0.077-**0.299** / 0.15-**0.72** / 0.35-**1.17** |
| EIL_Stairs → EIL_Stairs | 3 / 0 / 0 | 3 / 0 / 0 | 0.038-0.044 / 0.06 / 0.36-0.49 | 0.035-0.062 / 0.06-0.09 / 0.32-0.58 |
| Long_Stairs → EIL_Box | 3 / 0 / 0 | 3 / 0 / 0 | 0.113-0.125 / 0.21-0.23 / 0.43-0.58 | 0.112-0.134 / 0.21 / 0.35-0.83 |
| Long_Stairs → EIL_Mask1 | 0 / 0 / 3 | 2 / 0 / 1 | - | 0.123-0.126 / 0.26-0.27 / 0.39-0.42 |
| Long_Stairs → EIL_Stairs | 0 / 0 / 3 | 0 / 0 / 3 | - | - |
| Long_Stairs → Outdoor2 | 3 / 0 / 0 | 3 / 0 / 0 | 0.023 / 0.04 / 0.07-0.09 | 0.023-0.024 / 0.04 / 0.07-0.09 |
| **cross-session, 45 runs** | 39 / 0 / 6 | 40 / 0 / 5 | | |
| Koide outdoor_hard_01a | 3 / 0 / 0 | 3 / 0 / 0 | 0.435-**1.442** / 0.85-2.24 / 1.67-3.41 | 0.488-0.521 / 1.13-1.26 / 1.56-1.66 |
| Koide outdoor_hard_02b | 3 / 0 / 0 | 3 / 0 / 0 | 0.219-0.231 / 0.41-0.46 / 1.45 | 0.184-0.189 / **0.30-0.32** / 1.44-1.45 |

- **No wrong start, no new manual pose, no loss.** Every run that did not start
  asked for a manual pose before the localizer had aligned a single scan (every view
  ambiguous); the filter cannot act there, so 6 against 5 is G2's own spread.
- **The noise.** Most cases repeat to within 0.01 m RMSE and a few cm at p95 in both
  arms; the cases with a step or props that moved spread more in A alone (EIL_Box →
  EIL_Mask1: p95 0.08-0.24 m, max 0.17-0.53 m; EIL_Box → EIL_Mix: p95 0.08-0.17 m).
- **Worse beyond it, in 2 of 45 cross-session runs.** EIL_Stairs → EIL_Box run 1 slid
  four times to 0.7-0.8 m (p95 0.72 m, max 1.17 m; A's three runs: p95 at most 0.18 m,
  max at most 0.40 m), and EIL_Mix → EIL_Stairs run 3 to 0.47-0.73 m (A: p95 0.12 m and
  max 0.53 m in all three). Counting stretches of more than 1 s with the error over
  0.3 m after the first 3 s of tracking: A 4 (7.2 s in all), B 7 (21.9 s).
- **Better on Koide.** On 02b the filter took p95 from 0.41-0.46 m to 0.30-0.32 m in
  every run, with a third fewer scans rejected by fitness (about 320 against 450-470 per run).
  On 01a, one A run accepted a correction of 2-3 m at 110 s and stayed 2 m off until
  the track re-entered the map at 300 s (the loss [the odometry
  defaults](#defaults-with-odometry-prediction) had made rare); no B run did. 01a's
  higher p95 under B comes from 200-300 s, where every scan of both arms is rejected
  by fitness (the scans leave the map) and the filter is off (`gap_too_long`): the pose
  is RKO-LIO's alone there, and B's runs drifted to 1.0-1.4 m, A's to 0.7-1.0 m.

**Stress** (Go2: EIL_Box scans on the EIL_Mix map, obstacles from 20 s; Koide 02b, a
crowd from 40 s; fixed obstacles: `parked` from 20 s, which saturates at 11-24% of
the points; the share reached, mean over the scans with obstacles):

| scenario | share | A: started; RMSE / p95 / max (m) | B: started; RMSE / p95 / max (m) |
|---|---|---|---|
| Go2, crowd | 0.28-0.29 | 3 of 3; 0.045-0.052 / 0.09-0.10 / 0.22-0.36 | 3 of 3; 0.049-0.073 / 0.10-0.15 / 0.24-0.54 |
| Go2, crowd | 0.42-0.43 | 3 of 3; 0.070-**1.374** / 0.14-**3.48** / 0.38-**3.90** (seed 1 lost: 3.9 m) | 3 of 3; 0.061-0.081 / 0.11-0.16 / 0.24-0.39 |
| Go2, parked | 0.11-0.24 | 3 of 3; 0.039-0.064 / 0.07-0.10 / 0.23-0.53 | 3 of 3; 0.046-**0.239** / 0.09-**0.68** / 0.32-**1.01** |
| Go2, `startup` (fixed, from the first scan) | 0.11-0.15 | 1 of 3; 0.040 / 0.08 / 0.19 | 1 of 3; 0.051 / 0.11 / 0.35 |
| Koide, crowd | 0.29 | 3 of 3, **all lost**: 9.5-47 / 17-97 / 19-130 | 2 of 3 (one manual pose before the crowd); 0.26-0.41 / 0.50-0.82 / 1.48-1.77 |
| Koide, crowd | 0.44 | 3 of 3, all lost: 22-47 / 38-86 / 40-96 | 3 of 3, all lost: 54-164 / 92-292 / 102-311 |

The A column is superseded for the Go2 crowd and the Koide crowd
([re-measured 2026-11-29](#re-measured-with-the-quickstart-defaults-of-2026-11-29)).

So the filter fixes the two tracking failures it was built for (Koide at 29%: 3 of 3
lost without it, none with it; Go2 at 43%: 1 of 3 lost without it), does not change
the Go2 crowd at 28% or the G2 startup, cannot hold Koide at 44% (both arms lost, B
farther), and slid once among the parked cars (seed 1: 0.7-1.0 m for 10 s from 43 s;
A's runs stayed within 0.53 m). The Koide gains did not repeat as well later the same
day: B tracked the 29% crowd in 1 of 3 re-runs
([below](#letting-go-of-an-offset-the-seed-guard-defends)).

**How it slides.** The three runs that slid show the same pattern. The pose first
gets 0.4-0.8 m off, either by accepted alignments drifting 0.1-0.2 m a scan where the
scene differs from the map (EIL_Box's boxes on the EIL_Stairs map; the filter kept
0.73-0.82 of the points there against 0.90 just before), or by the guards holding the
odometry through a stretch of rejected scans (the parked run). From there the
alignments that stay near the prediction are accepted (corrections of 0.01-0.2 m with
good fitness), and those back toward the truth (0.35-1.3 m) are rejected by the seed
guard. The filter widens only with the time since the last *accepted* scan, so each
accepted scan narrows it to 0.5 m around the wrong pose again. The track came back
after 2.6-10 s, with the seed guard's release (30 rejected scans) or once the distance
passed 3 m (`gap_too_long`) and a whole scan was aligned. Without the filter the same
moments stayed small: in the parked run A's error stayed under 0.12 m where B's
reached 0.75 m.

**With the other quickstart settings:**

- **Window guard, seed guard, release agreement:** above. The rejection counts did
  not change much (Go2 clean: 0-56 window-guard and 0-210 seed-guard rejections per
  run in B, 0-34 and 0-70 in A; the 210 is the run that slid); the release agreement
  disagreed 9 times in that run and in no other clean Go2 run of either arm.
- **After a G2 fix** (`map_distance_filter_warmup_accepts: 5`): over 61 B starts the
  error at the first filtered scan was 0.03 m median, 0.13 m p95; twice 0.37-0.40 m (a
  fix that the five warmup scans had not corrected), back under 0.15 m after 1-2 s,
  with the window and seed guards holding in between. Five accepted scans are not a
  test that the pose converged.
- **Trusted global start** (`--trusted-global-start-std-m=0.1`, 2 runs per arm of the
  six cases where it mattered before: EIL_Mix → EIL_Mask2 and EIL_Box, EIL_Box → EIL_Mix
  and EIL_Stairs, EIL_Stairs → EIL_Box, Long_Stairs → EIL_Box): 12 / 0 / 0 in both arms,
  B never more than 0.3 m off for 1 s (A once, 0.85 m), first filtered scan at most
  0.14 m off.
- **A long gap or leaving the map:** the filter is off past `map_distance_filter_max_m`
  (3 m: about 2.6 s without an accepted scan) and came back on at the first accepted scan
  after it: on Koide 01a after the 100 s off the map at 0.05-0.10 m, as A. 31 such
  returns in the B runs; the five more than 0.3 m off were in the Koide crowds
  (0.35-10.6 m) and the run that slid (0.75 m).
- **A reset** (`/initialpose`, reinitialization) starts the warmup again, as after a
  G2 fix. No run here was reset; the kidnap sequences were not available.

**CPU** (B, from `map_distance_filter_time_sec`, 4 threads; the scans arrive at 10 Hz):

| data | points per scan | filter: median / p95 / max (ms) | alignment, A → B: median / p95 (ms) |
|---|---|---|---|
| Go2 MID-360, clean | about 11-12k | 3.7 / 6.6 / 42 (38k scans) | 17 / 37 → 16 / 39 |
| Go2, crowd | 11-12k | 5.2 / 9.2 / 41 | 19 / 146 → 17 / 119 |
| Koide MID-360, clean | 20-40k | 6.0 / 13.5 / 62 | 30 / 99 → 26 / 89 |
| Koide, crowd | 20-40k | 5.5 / 11.8 / 48 | 35 / 142 → 30 / 153 |

Acceptable: about 5% of the scan period at the median and at most 14% at p95, and the
alignment of fewer points takes a little less time.

**Decision.** The rule for a default with odometry was: no clean case worse beyond
run-to-run noise, no new wrong start or loss, the stress cases better, CPU acceptable.
Wrong starts, losses and CPU pass, Koide improves, but two Go2 cross-session cases and
one parked-obstacle run got worse beyond A's spread, and the 44% Koide crowd was lost
farther. Turn it on where people or vehicles the map lacks are expected
([troubleshooting](troubleshooting.md#symptom-tracking-is-lost-among-people-and-vehicles-dynamic-obstacles)),
not by default. A default would first need the filter to let go of a prediction the
alignments keep agreeing with; two ways of doing that were tried
[below](#letting-go-of-an-offset-the-seed-guard-defends) and did not qualify either.

### Letting go of an offset the seed guard defends

Two changes to the filter, each tied to the seed guards' rejections, were measured on
2026-11-27 from `caa9feb` with the harness, cases and settings of the A/B above, and
neither was kept: the filter is unchanged and stays opt-in.

- **W (widen):** after the seed correction guard, its window or its release agreement
  rejects a correction, the distance is at least that correction (horizontal) plus
  `map_distance_filter_m`, the whole scan past `map_distance_filter_max_m`, until 5
  scans in a row are accepted.
- **T (two poses):** after such a rejection, the filter also keeps the points within
  the distance of the map at the predicted pose moved by the rejected correction, until
  5 scans in a row are accepted. The distance stays the time's, so people far from the
  map at both poses stay out.

Both ran in `ScanTracker` and `lidarloc_localize`, so the node and the C API shared them.
1 against 5 accepted scans was chosen on the two cases where B slid (EIL_Stairs →
EIL_Box and the parked cars, 3 runs each) with W: neither slid; on EIL_Stairs → EIL_Box
the accepted alignments that kept less than 90% of the points raised the error by more
than 0.1 m in 8 of 234 with 1 and 2 of 196 with 5 (B: 12 of 221).

**What B's slides were.** Read scan by scan, the filter started only one of the three:
in EIL_Stairs → EIL_Box run 1 the accepted alignments that kept 70-82% of the points
moved the pose 0.11-0.15 m a scan where the map lacks the boxes. In EIL_Mix →
EIL_Stairs run 3 the filter had kept 98-100% of the points for 3 s before the slide
(it did nothing), and among the parked cars the pose went 0.75 m off while the guard
held the odometry through 11 rejected scans (aliased corrections of 1.2-2.1 m), then
accepted a scan at the wrong pose with every point kept. The guards defend these
offsets whether or not the filter is on.

**Results** (Anew, Bnew: A and B re-run the same day; ranges over the runs that
started; a slide is a stretch over 0.3 m for more than 1 s after the first 3 s):

| case | A | B | W | T |
|---|---|---|---|---|
| EIL_Stairs → EIL_Box: p95 / max (m) | 0.12-0.18 / 0.35-0.40 | 0.15-0.72 / 0.35-1.17 | 0.12-0.15 / 0.32-0.36 | 0.11-0.15 / 0.32-0.42 |
| Go2 parked cars: p95 / max (m) | 0.07-0.10 / 0.23-0.53 | 0.09-0.68 / 0.32-1.01 | 0.07-0.09 / 0.25-0.35 | 0.08-0.11 / 0.32-0.62 |
| runs of those two that slid | 0 of 6 (Anew 0 of 2) | 2 of 6 | 0 of 6 (and 0 of 12 in the trials of 1 and 5) | 0 of 6 |
| 15 cross-session cases: started / wrong / manual | 39 / 0 / 6 | 40 / 0 / 5 | 41 / 0 / 4 | not run |
| slides there (time) | 4 (7.2 s) | 7 (21.9 s) | 3 (10.6 s) | |
| Koide 01a: p95 (m) | 0.85-2.24; Anew 0.92, 12.1 | 1.13-1.26; Bnew 1.47-6.04 | 1.24-8.53 | 1.04-284 |
| Koide 02b: p95 (m) | 0.41-0.46 | 0.30-0.32; Bnew 0.30-0.32 | 0.30-0.33 | 0.35, 10.7, 254 |
| Koide crowd 29%: tracked | 0 of 3 | 2 of 2 (one manual pose); Bnew 1 of 3 | 0 of 3 | 0 of 3 |
| Koide crowd 44%: tracked | 0 of 3 | 0 of 3 | 0 of 1 | 0 of 1 |

- **Clean Go2 (W):** p95 within A's range in every case. Of W's three slides, two are
  the 0.53 m step A has in EIL_Mix → EIL_Stairs, and one is in a start neither A nor B
  made (Long_Stairs → EIL_Stairs: a fix 0.38 m off, then 0.6-0.97 m for 8.6 s with
  87-100% of the points kept). The max went beyond A's range in EIL_Box → EIL_Box
  (0.52 against 0.20 m), EIL_Mix → EIL_Box (0.54 against 0.25 m) and EIL_Mix → EIL_Mix
  (0.40 against 0.28 m), each for under 1 s while the guards held the odometry with
  every point kept.
- **The Koide crowd (W):** a rejected correction widened the filter in the crowd and
  let people back in. In seed 1 the guard rejected 0.85 m with 43% of the points kept;
  at 1.35 m the next scan kept 90%, was accepted 0.44 m off, and the guard then held
  the odometry until the track was lost.
- **Koide 02b (T):** 2 of 3 runs lost. In one, the two-pose filter was on for 8 s while
  the guard kept rejecting corrections of 0.36-0.73 m and the error grew from 0.2 to
  0.6 m, then 2 m; in the other, the odometry jumped 67 m at a gap in the data and a
  reinitialization took a wrong place.
- **Koide 01a is not repeatable with odometry.** The bag has gaps (5 scan intervals
  without IMU, scan gaps up to 1.7 s) where RKO-LIO re-anchors; the error that follows
  at 100-115 s decides each run. Re-run the same day, B sat 1.3-5.3 m off (median) in 2
  of 3 runs and A 3.4 m (max 36 m) in 1 of 2, against none of 3 and 1 of 3 earlier.
  The 29% Koide crowd is as chaotic: B re-run tracked 1 of 3, not 2 of 2.
- **CPU (T):** the second pose is searched only for the points the first drops: 4.1 ms
  per scan at the median on the Go2 and 6.9 ms on Koide while it is on, against 4.7
  and 6.3 ms for the filter alone.

Neither is a default: both lost runs B tracked (W the crowd it is for, T clean 02b),
and neither is a strict improvement for those who turn the filter on, so neither was
merged. Both removed the slides on the two Go2 cases, but those slides are mostly the
guards': a fix would have to let the guards release toward corrections that keep
agreeing, with or without the filter.

### Releasing toward the odometry: the agreement release

The fix [above](#letting-go-of-an-offset-the-seed-guard-defends) pointed at the guards:
once the pose is 0.4-0.8 m off, the seed correction guard rejects the corrections back
(0.35-2.1 m), and a scan accepted near the wrong pose starts its 30-scan release count
over. `seed_correction_guard_agreement_release_scans` (quickstart
`--seed-correction-agreement-release-scans`; 4 by default with odometry prediction,
else 0, see [quickstart](quickstart.md#defaults-with-odometry-prediction)) lets the
guard accept such a correction early, when the registration keeps agreeing on it and it
takes the pose back to the odometry. It lives in `ScanTracker`, so the node and
`lidarloc_localize` share it.

**The rule.** A scan whose horizontal correction from its seed is beyond the per-scan
guard (`seed_correction_guard_translation_m`, 0.3 m) and which that guard rejects is
accepted when both hold:

- **Agreement.** Its map-frame correction (horizontal offset and signed yaw from the
  seed) lies within `seed_correction_guard_agreement_release_translation_m` (0.15 m)
  and `_yaw_deg` (2 degrees) of each of the last K - 1 corrections the guards rejected,
  none older than `_window_sec` (1 s). The seeds come from the odometry, so the
  odometry's motion between the scans is already out of these corrections; a scan
  accepted in between moves the pose, and the held corrections move with it. A
  rejected scan over the fitness threshold is not kept, and the released scan must
  pass the fitness gate.
- **Back to the odometry.** Added to the corrections accepted within `_drift_sec`
  (5 s), it leaves at most `_drift_tolerance_m` (0.25 m), the horizontal norm of the
  map-frame sum. That is, accepted alignments moved the pose away from the odometry and
  this correction undoes it.

The released scan reports `seed_correction_guard_agreement_released` (level warn); the
guards stay armed (no new warmup), and the window guard counts from it. A scan that
only the window guard rejects, or the per-scan guard rejects for its height or yaw
alone, is not released. With 0 the gate makes the same decisions as before (a 160-scan
`lidarloc_localize` sequence with guard and window rejections gives byte-identical poses
and statuses against `1b36f2f`).

**Choosing the rule from the logged runs.** The `/alignment_status` logs of the 246 A,
B, W and T runs of the two sections above hold, per scan, the message, the size of the
correction (`correction_translation_m`, not its direction), fitness and inlier ratio,
and `est.tum` holds the published pose, which at a rejected scan is the seed. The size
alone bounds what accepting a rejected correction would do against the ground truth:
the pose would end at least |size - seed error| off. Of the 25,774 guard rejections,
11,477 would have left the pose more than 0.3 m off (aliases), 1,693 matched a seed
error of 0.3 m or more within 0.15 m (consistent with a true offset), and 7,850 came
from runs already more than 3 m off. Replaying agreement alone on these sizes (a
necessary condition for the vectors to agree), the aliases agree as often as the true
offsets:

| agreement only (K, translation, yaw, window), correction over 0.3 m | releases consistent with the truth | aliases |
|---|---|---|
| 4, 0.15 m, 2 degrees, 1 s | at most 170 | at most 419 |
| the same, corrections up to 1 m only | at most 158 | at most 128 |
| 6, 0.1 m, 1 degree, 1 s, up to 1 m | at most 50 | at most 33 |
| 8, 0.1 m, 1 degree, 1 s, 0.6-1 m | at most 12 (6 of 150 true-offset streaks) | at most 3 |

The aliases that agree are steady ones: at 93-97 s of the EIL_Box scans every run
answered 1.3-2.2 m along the room for 2-4 s with the pose within 0.3 m; on Koide 02b at
109-112 s, 0.5-0.9 m with the pose within 0.2 m. To see their directions, 17 runs were
repeated with the seed and the result of every gated scan logged (A and B arms of the
slide, alias and stress cases, same code otherwise; they double as the A re-runs, see
below). Of their per-scan guard rejections, 117 would have put the pose within 0.2 m of
the truth (and closer than before) and 485 would have put it more than 0.3 m off and
farther. Agreement alone (4 scans, 0.15 m, 2 degrees) released 19 right and 18 wrong
answers there (the EIL_Box aliases at 1.3-1.6 m, an odometry jump on EIL_Mix → EIL_Stairs
answered 0.69 m the wrong way). What separates them is where the correction goes
relative to the odometry: added to the corrections accepted in the last 5 s, 78 of the
117 right ones leave at most 0.25 m and none of the 485 wrong ones does (3 within
0.3 m); over 10 s the legitimate corrections of the odometry's drift add up and 4 wrong
ones fall within 0.25 m, over 20 s 3. With both conditions (K = 4, 0.15 m, 2 degrees,
1 s, 5 s, 0.25 m) the rule released 4 times in those runs, all right (0.24-0.36 m
to 0.01-0.10 m), plus once in a run that had started 4.5 m off (4.45 to 4.74 m). K = 2
and 3 released right 9 and 6 times, but 7 and 2 times in that wrong start; K = 5 and 6
released 3 times. The cost of the second condition: it never releases toward an odometry jump or
drift (the parked-cars run of #357, where the odometry went 0.75 m while the guards
held), since that correction moves the pose away from the odometry exactly as an alias
does.

**Results.** Measured 2026-11-27 from `1b36f2f` with the harness, suites and settings of
the A/B [above](#why-it-is-not-a-quickstart-default) (Jazzy, 4 vCPUs, replay at 1x,
RKO-LIO odometry with odometry prediction, standalone profile, 3 runs or seeds per
cell). **G** is the agreement release (K = 4) with the map-distance filter off, against
**A** (off, off); **GB** is it with the filter at 0.5 m, against **B**. A and B are the
runs of that A/B. Initialized / wrong start / manual pose, then p95 / max horizontal
error in m over the runs that started, and the releases:

| case (map → scans) | A | G | A: p95 / max | G: p95 / max | G releases |
|---|---|---|---|---|---|
| EIL_Box → EIL_Box | 3 / 0 / 0 | 3 / 0 / 0 | 0.04-0.05 / 0.19-0.20 | 0.04-0.05 / 0.19-0.20 | 0 |
| EIL_Box → EIL_Mask1 | 3 / 0 / 0 | 3 / 0 / 0 | 0.08-0.24 / 0.17-0.53 | 0.08-0.10 / 0.17-0.38 | 1 |
| EIL_Box → EIL_Mix | 3 / 0 / 0 | 3 / 0 / 0 | 0.08-0.17 / 0.32-0.52 | 0.08-0.09 / 0.32-0.47 | 0 |
| EIL_Box → EIL_Stairs | 3 / 0 / 0 | 3 / 0 / 0 | 0.13-0.15 / 0.38-0.59 | 0.13-0.15 / 0.38-0.51 | 0 |
| EIL_Mix → EIL_Box | 3 / 0 / 0 | 3 / 0 / 0 | 0.09-0.10 / 0.23-0.25 | 0.08-0.10 / 0.32-0.36 | 0 |
| EIL_Mix → EIL_Mask1 | 3 / 0 / 0 | 3 / 0 / 0 | 0.06-0.07 / 0.15-0.20 | 0.06-0.07 / 0.16-0.17 | 0 |
| EIL_Mix → EIL_Mask2 | 3 / 0 / 0 | 3 / 0 / 0 | 0.05-0.06 / 0.20-0.48 | 0.05-0.06 / 0.18-0.48 | 0 |
| EIL_Mix → EIL_Mix | 3 / 0 / 0 | 3 / 0 / 0 | 0.06 / 0.27-0.28 | 0.05-0.06 / 0.27-0.28 | 0 |
| EIL_Mix → EIL_Stairs | 3 / 0 / 0 | 3 / 0 / 0 | 0.12 / 0.53 | 0.12-0.13 / 0.42-0.60 | 2 |
| EIL_Stairs → EIL_Box | 3 / 0 / 0 | 3 / 0 / 0 | 0.12-0.18 / 0.35-0.40 | 0.13 / 0.35-0.42 | 1 |
| EIL_Stairs → EIL_Stairs | 3 / 0 / 0 | 3 / 0 / 0 | 0.06 / 0.36-0.49 | 0.06 / 0.24-0.32 | 0 |
| Long_Stairs → EIL_Box | 3 / 0 / 0 | 3 / 0 / 0 | 0.21-0.23 / 0.43-0.58 | 0.21 / 0.37-0.60 | 0 |
| Long_Stairs → EIL_Mask1 | 0 / 0 / 3 | 1 / 0 / 2 | - | 0.26 / 0.52 | 0 |
| Long_Stairs → EIL_Stairs | 0 / 0 / 3 | 0 / 0 / 3 | - | - | 0 |
| Long_Stairs → Outdoor2 | 3 / 0 / 0 | 3 / 0 / 0 | 0.04 / 0.07-0.09 | 0.04 / 0.07 | 0 |
| **cross-session, 45 runs** | 39 / 0 / 6 | 40 / 0 / 5 | stretches over 0.3 m for more than 1 s: 4 (7.2 s) | 1 (1.0 s) | 4 |
| Koide outdoor_hard_01a | 3 / 0 / 0 | 3 / 0 / 0 | 0.85-2.24 / 1.67-3.41 | 0.97-11.61 / 1.62-19.28 | 0 |
| Koide outdoor_hard_02b | 3 / 0 / 0 | 3 / 0 / 0 | 0.41-0.46 / 1.45 | 0.29-0.49 / 1.44-2.17 | 0 |

| stress (as above) | A | G | B | GB | A: p95 / max | G: p95 / max | B: p95 / max | GB: p95 / max | releases G, GB |
|---|---|---|---|---|---|---|---|---|---|
| Go2, crowd 28% | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 | 0.09-0.10 / 0.22-0.36 | 0.09-0.11 / 0.25-0.27 | 0.10-0.15 / 0.24-0.54 | 0.09-0.11 / 0.23-0.27 | 0, 0 |
| Go2, crowd 43% | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 | 0.14-3.48 / 0.38-3.90 (seed 1 lost) | 0.15-2.64 / 0.55-3.13 (seed 1 lost) | 0.11-0.16 / 0.24-0.39 | 0.12-0.13 / 0.24-0.27 | 1, 0 |
| Go2, parked | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 | 3 / 0 / 0 | 0.07-0.10 / 0.23-0.53 | 0.08-0.09 / 0.22-0.24 | 0.09-0.68 / 0.32-1.01 | 0.08-0.10 / 0.23-0.32 | 0, 0 |
| Go2, `startup` | 1 / 0 / 2 | 1 / 0 / 2 | 1 / 0 / 2 | not run | 0.08 / 0.19 | 0.10 / 0.53 | 0.11 / 0.35 | | 0, - |
| Koide, crowd 29% | 3 / 0 / 0, all lost | 3 / 0 / 0, all lost | 2 / 0 / 1 | 3 / 0 / 0, all lost | 17-97 / 19-130 | 31-87 / 35-97 | 0.50-0.82 / 1.48-1.77 | 11-51 / 11-53 | 1, 0 |

GB on the two cases where B slid (3 runs each): EIL_Stairs → EIL_Box p95 0.11-0.13 m, max
0.34-0.41 m (B: 0.15-0.72 / 0.35-1.17), EIL_Mix → EIL_Stairs 0.11-0.14 / 0.31-0.46 (B:
0.12-0.31 / 0.52-0.73), one release each; no stretch over 0.3 m for more than 1 s in
these six runs or the three parked ones (B: 5).

**The releases, against the ground truth** (from the logged seed and result of the
released scan): 8 in 84 runs (66 G, 18 GB), none wrong.

| run | time | correction | error before → after |
|---|---|---|---|
| G, EIL_Mix → EIL_Stairs run 1 | 102.7 s | 0.33 m | 0.29 → 0.04 m (odometry jump, then accepted scans 0.46-0.60 m off) |
| G, EIL_Mix → EIL_Stairs run 2 | 7.5 s | 0.31 m | 0.29 → 0.02 m (the 0.53 m step A has at 5-9 s in all 3 runs) |
| G, EIL_Box → EIL_Mask1 run 3 | 19.3 s | 0.39 m | 0.37 → 0.03 m |
| G, EIL_Stairs → EIL_Box run 3 | 17.8 s | 0.36 m | 0.26 → 0.10 m |
| GB, EIL_Mix → EIL_Stairs run 1 | 8.6 s | 0.40 m | 0.39 → 0.01 m |
| GB, EIL_Stairs → EIL_Box run 1 | 83.2 s | 0.35 m | 0.27 → 0.08 m |
| G, Koide crowd 29%, seed 3 | 76.1 s | 0.34 m | 0.66 → 0.50 m (lost later, as in A) |
| G, Go2 crowd 43%, seed 1 | 95.9 s | 0.55 m | 3.01 → 2.47 m (lost since 40 s, as in A) |

A first build also released corrections that tripped the per-scan guard by their 3D size
with less than 0.3 m horizontally (twice: Koide 01a run 1, 0.01 m horizontally, and
Long_Stairs → EIL_Stairs run 1, 0.28 m, 0.28 → 0.01 m); the rule now needs the
horizontal part beyond the guard, and those two runs were repeated with it.

- **No wrong start, release or loss it caused.** 40 / 0 / 5 cross-session against 39 /
  0 / 6, all wrong starts and manual poses G2's (no view unambiguous). The alias cases
  the window guard, the release agreement and the near-alias rule were made for (the
  Long_Stairs pairs, EIL_Box → EIL_Stairs, EIL_Stairs → EIL_Box) had no wrong release,
  and the EIL_Box aliases at 93-97 s, rejected in nearly every run, were never released.
- **Most runs never release.** 60 of the 66 G runs and 16 of the 18 GB runs had no
  release; with none, the gate decides every scan as without the rule, so those runs
  differ from A and B only by run-to-run variation. That is where every value outside
  A's range comes from: EIL_Mix → EIL_Box max 0.32-0.36 m (A 0.23-0.25), Koide 02b max
  2.17 m once and Koide 01a (every run decided by the gaps in its data; p95 up to
  11.6 m, A re-run 12.1 m), and GB on the 29% Koide crowd (lost 3 of 3; B tracked 2 of 2
  and on a re-run 1 of 3). In the four clean runs with a release, p95 was within A's
  range or 0.01 m above it, and the maximum within it except EIL_Mix → EIL_Stairs run
  1, whose 0.60 m came before its release (A: 0.53 m).
- **Fewer stretches off.** Cross-session, 1 stretch over 0.3 m for more than 1 s (1.0 s)
  against A's 4 (7.2 s); one of the three fewer is a release (EIL_Mix → EIL_Stairs run
  2, at the step A has in every run), the others run-to-run. Elsewhere the same within
  noise (Go2 stress 2 against 2, both in the lost 43% crowd run; Koide 02b 7 against
  12, no release there).
- **What it does not fix.** The releases take 0.26-0.39 m offsets back on the fourth
  agreeing scan; offsets the odometry made (a jump, or drift while the guards held, as in
  #357's parked run) wait for the guards' release as before.
- **The A re-runs** (the A arm of the 17 logged runs, same build as A otherwise): the 7 cross-session
  cells, parked seed 1 and Koide 01a fell within A's range (p95 0.08-0.21 m Go2, 0.90 m
  01a); Koide 02b reached p95 1.01 m (14 s at up to 1.26 m from 227 s, where A's runs
  had 0.42-0.75 m), and the 43% Go2 crowd seed 1 started 4.5 m off. So the harness is
  comparable with A, with Koide 02b's usual spread.

**CPU.** The rule keeps the guard-rejected corrections (at most K) and the accepted
corrections of the last 5 s (about 50): 0.07 µs more per scan for the gate and its
history (0.19 against 0.12 µs, 200,000 synthetic scans). The alignment time did not
change (Go2 clean: median / p95 16.5 / 39.0 ms in A, 16.4 / 37.9 ms in G; Koide clean
30.6 / 102.6 and 30.5 / 102.7 ms).

**Decision.** The rule for a default with odometry was: no new wrong pose or wrong
release, no clean case worse beyond A's spread, fewer or shorter stretches off. G had
no wrong start or release, the values outside A's range are in runs where it did not
act (apart from 0.01 m of p95 and a maximum reached before a release), and the stretches
off fell from 4 to 1 cross-session. It is on by default with
odometry prediction (quickstart, 4 scans); `--seed-correction-agreement-release-scans 0`
restores the old behaviour. Its gain is small: 6 releases in 66 runs, 4 of them taking
0.26-0.37 m back to within 0.1 m, and it leaves the offsets odometry makes alone. With the filter (GB)
neither of B's slides recurred in 9 runs, with 2 releases, so whether it removes them
is not shown.

What this does not cover:

- The parameters were chosen on 17 logged runs (and the sizes of 246 older ones), then
  measured on others of the same robot, sites and odometry: Livox MID-360 (a Go2 and a
  handheld rig) with RKO-LIO. With an odometry that drifts more, the corrections
  accepted within 5 s add up to more, and a steady alias pointing back along them could
  pass the drift test.
- Profiles other than standalone, and odometry jumps on demand (the jump relay of the
  release agreement's section), were not run. Injected odometry jumps and drifts are
  measured in [the next section](#releasing-toward-an-odometry-jump-the-odometry-jump-release).

### Releasing toward an odometry jump: the odometry jump release

The agreement release [above](#releasing-toward-the-odometry-the-agreement-release)
lets go of an offset that accepted alignments made. It cannot let go of one the odometry
made: when the odometry jumps, every correction back moves the pose away from the
odometry, as an alias does. `seed_correction_guard_odometry_jump_release_m` (quickstart
`--seed-correction-odometry-jump-release-m`; 0, off, as the node default, and 0.3 in
quickstart with odometry prediction and the agreement release) releases
those when the odometry's own motion shows the jump. It lives in `ScanTracker`, so the
node and `lidarloc_localize` share it, and it needs the agreement release on (its
agreement test is shared).

**Reproducing it.** `tools/benchmark/odom_fault.py` (run by `run_benchmark.py
--odom-fault`, see [Odometry faults](#odometry-faults-in-a-replay)) moves the odom TF
of a replay by a step or a drift. Measured 2026-11-28 from `d626aa7` (v1.13.0), Jazzy,
4 vCPUs, replay at 1x, RKO-LIO odometry with odometry prediction (so the window guard
and the agreement release are on), standalone profile, the suites of the agreement
release's A/B. Eleven faults, 3 runs each, on two Go2 pairs and Koide `outdoor_hard_02b`,
at times when the track was right and the guards armed (the steps are in the odom
frame; their map-frame direction depends on the run's map -> odom). The main results
are in the **main** columns of the table below:

- **A step of 0.6-0.8 m held the pose off for 3-30 s.** The per-scan guard rejects the
  corrections back; they agree scan after scan (the true correction, ±0.05 m), but the
  drift test fails, so only the guards' release after 30 rejections in a row lets go,
  3.0 s after the step at the earliest. On EIL_Mix → EIL_Box the release came at
  3.1-8.7 s, and in 2 of 3 runs of the 0.6 m sideways step not within 30 s: at 2-3 s
  after the step NDT began to answer an alias 1-1.5 m the other way along the room, the
  release agreement then refused the disagreeing answers, and the pose went 1.25 and
  2.54 m off. On Koide the release came at 2.7-7.9 s.
- **A step of 1.0 m is mostly not this problem.** From 1 m off along the EIL_Box room,
  NDT answers the truth on a third of the scans (27-44 of 114-128 rejected in 15 s) and
  aliases on the rest (1.6 m off at the median, up to 3.7 m), so the answers rarely
  agree; the guards hold for 14.8 s, or more than 30 s.
- **A drift of 0.3 m/s for 3 s is caught by the window guard and released at 3.9-4.9 s**
  by the guards' release (the agreement test holds, since the drift has ended by then).
  A step of 0.4-0.5 m with or without 5 degrees of yaw was mostly taken back within the
  guards' limits by accepted scans (0.26-0.43 m at most).

**The signals.** The `/alignment_status` and a per-scan log of the seed, the result,
the fitness and inlier ratio at both (one more nearest-neighbour pass on scans with a
correction over 0.2 m, logging only) were kept for the 33 main fault runs, 4 runs
among synthetic obstacles and 18 clean runs (the cross-session suite and Koide, one or
two each). A rejected correction is *right*
when it would have put the pose within 0.2 m of the truth and closer than the seed, and
*wrong* (an alias) when it would have put it more than 0.3 m off and farther, as in
#359.

- **Agreement alone takes aliases.** Replaying the agreement test (4 scans, 0.15 m,
  2 degrees, 1 s) on the rejected corrections: 3 right and 8 wrong in the clean runs, 186
  right and 48 wrong in the fault runs, and 9 wrong in 4 runs among synthetic obstacles
  (parked cars and a crowd on EIL_Mix → EIL_Box, `dynamic_obstacles.yaml`).
- **Fitness and inlier ratio at the corrected pose against the seed do not separate
  them.** Of the guard-rejected corrections over 0.3 m, the right ones improved the
  fitness by a factor of 2.2 at the median on the Go2 (1.25 on Koide), the wrong ones by
  1.8 (1.2); a factor of 1.5 or more and an inlier ratio at least 0.02 higher held for
  556 of 1,372 right and 1,149 of 2,307 wrong ones. The EIL_Box alias at 51-52 s fits
  better than the truth (0.003 against 0.02-0.03), and a 0.6 m offset in a room keeps
  most points within the 0.5 m inlier distance (0.95-0.98 at the seed against
  0.96-0.98).
- **The direction does not separate them either.** The aliases lie along the EIL_Box
  room, and so does any odometry step with a component along it.
- **The odometry's own increment does.** Between two scans the odometry seed moves as
  the robot does; a jump shows as motion the velocity of the scans before does not
  predict. Seeds are interpolated between the odometry's updates, so a step usually
  shows half on one scan and half on the next. Counted that way (a residual of at least
  0.15 m held and added to the next, 0.3 m in all), the 18 clean runs had 125 jumps (94
  of them on Koide: fast handheld motion, skipped scans) and the obstacle runs 44, but in
  none of them did 4 rejected corrections agree on undoing them. Replayed with the rule
  below, the clean and obstacle runs release nothing and the fault runs release 17
  times, all right (with a 0.25 m jump or a 0.25 m tolerance, 16 and 19, also all
  right; 0.3 m and 0.2 m are the tighter pair). Taking each jump separately instead of
  their sum missed the split steps (12 right); taking the better of the two released
  wrongly once when replayed on a J run's log (a 1 m step answered 1.2 m off).

**The rule.** For every odometry-seeded scan the horizontal motion of the seed since the
previous scan (from the previous seed, or the accepted pose when that scan was
accepted) is compared with the motion the previous interval's velocity predicts. A
residual of at least half of `seed_correction_guard_odometry_jump_release_m` is held
and added to the next scan's; a residual, or such a sum, of at least
`seed_correction_guard_odometry_jump_release_m` (0.3 m) is a jump and does not update
the velocity. A scan not seeded from odometry, or more than 0.5 s after the previous
one, starts the velocity over. A scan the per-scan guard rejects for a horizontal
correction beyond its limit is accepted when

- its correction agrees with each of the last K - 1 rejected ones (the agreement
  release's test: `seed_correction_guard_agreement_release_scans` K,
  `_translation_m`, `_yaw_deg`, `_window_sec`), and
- added to the jumps within `seed_correction_guard_odometry_jump_release_window_sec`
  (5 s) and to the corrections accepted since the first of them, it leaves at most
  `seed_correction_guard_odometry_jump_release_tolerance_m` (0.2 m): it undoes what the
  odometry jumped.

The released scan must pass the fitness gate and reports
`seed_correction_guard_odometry_jump_released`; as after the agreement release, the
guards stay armed, the window guard counts from it, and the jumps and the held
corrections are forgotten. With 0 the gate makes the same decisions as before (the
detector is not run). A drift is not a jump and is not released this way.

After the J runs, one case of the detector was changed: a held residual that the next
scan takes back (a seed out by 0.15-0.3 m and back) updated the velocity with the way
back, which made the next two scans look like jumps of about twice its size. Neither of
those two intervals updates the velocity now. Replayed on the logs of all 86 runs
(clean, obstacle, main and J), the changed detector releases at the same 17 scans of
the main fault runs and nowhere else, as before; the J runs below were repeated
with it [further down](#re-run-live-with-the-detector-as-committed).

**Results.** Same harness and settings; **J** adds
`--seed-correction-odometry-jump-release-m=0.3` to the quickstart's defaults with
odometry, against **main** (v1.13.0, those defaults). Per run: when the error went over
0.3 m within 3 s of the fault, the seconds until it was back under 0.3 m for 2 s ("-":
it did not go over; ">30": not within 30 s); the seconds over 0.3 m and the largest
error within 30 s of the fault; the J releases within those 30 s:

| fault | case | main: back after / off (s) / max (m) | J: back after / off (s) / max (m) | J releases |
|---|---|---|---|---|
| step 0.6 m x at 45 s | EIL_Mix → EIL_Box | 8.7, 3.1, 8.2 / 8.6, 3.0, 8.1 / 0.68, 0.64, 0.67 | 1.5, 2.4, 0.4 / 1.4, 2.3, 0.3 / 0.63, 0.61, 0.60 | 3 right |
| step 0.6 m y at 45 s | EIL_Mix → EIL_Box | >30, >30, 3.0 / 29.9, 29.9, 2.9 / 2.54, 1.25, 0.62 | 0.5, 0.5, - / 0.6, 0.7, 1.1 / 0.61, 0.61, 0.47 | 3 right |
| step 1 m x at 70 s | EIL_Mix → EIL_Box | 14.8, 14.8, >30 / 14.7, 14.9, 29.8 / 1.10, 1.10, 1.81 | 14.8, 3.5, 15.1 / 14.7, 3.6, 15.0 / 1.05, 1.04, 1.16 | 1 right |
| step 0.8 m x at 50 s | EIL_Box → EIL_Stairs | 3.0, 3.0, 3.7 / 3.7, 2.9, 4.3 / 0.84, 0.85, 0.85 | 2.8, 0.5 / 3.2, 1.0 / 0.88, 0.85 | 2 right |
| step 0.5 m x at 100 s | EIL_Mix → EIL_Stairs | -, -, 2.0 / 0.3, 0.2, 0.4 / 0.31, 0.43, 0.36 | 2.0, 1.9, - / 0.4, 0.7, 0.3 / 0.36, 0.42, 0.43 | 0 |
| drift 0.3 m/s for 3 s at 45 s | EIL_Mix → EIL_Box | 3.9, 3.9, 4.0 / 2.5, 1.9, 2.3 / 0.63, 0.64, 0.62 | 3.9, 2.0, 4.0 / 1.9, 0.5, 2.1 / 0.64, 0.39, 0.66 | 1 right |
| step 0.4 m x, 5° at 60 s | EIL_Mix → EIL_Stairs | -, -, - / 0.0, 0.0, 0.0 / 0.30, 0.26, 0.26 | 1.8, -, 1.8 / 0.4, 0.0, 1.7 / 0.33, 0.29, 0.45 | 1 right |
| step 0.6 m x at 95 s | Koide 02b | 4.4, 4.2, 4.3 / 5.8, 7.6, 5.5 / 0.50, 0.54, 0.68 | 3.8, 3.8, 4.5 / 4.1, 6.7, 6.3 / 0.67, 0.66, 0.64 | 1 right |
| step 0.8 m y at 145 s | Koide 02b | 3.0, 3.0, 3.0 / 2.9, 2.9, 2.9 / 0.86, 0.86, 0.89 | 0.3, 0.3, 0.3 / 0.2, 0.2, 0.2 / 0.87, 0.87, 0.86 | 3 right |
| drift 0.3 m/s for 3 s at 265 s | Koide 02b | 4.5, 4.6, 4.9 / 2.9, 2.9, 2.9 / 0.73, 0.73, 0.72 | 4.9, 4.9, 5.1 / 3.6, 3.4, 3.5 / 0.72, 0.74, 0.73 | 0 |
| step (-0.5, 0.3) m at 30 s | Koide 02b | 5.5, 2.7, 7.9 / 5.2, 2.9, 7.0 / 0.62, 0.41, 0.67 | 5.4, 2.0, 3.0 / 5.1, 1.7, 2.2 / 0.66, 0.60, 0.60 | 2 right |

- **The steps it is for come back within a second or two.** A 0.6 m step on EIL_Box
  came back after 0.4-2.4 s (main 3.1-8.7 s and twice not within 30 s), 0.8 m on
  Koide after 0.3 s in all 3 runs (main 3.0 s), the 0.8 m step on EIL_Box → EIL_Stairs
  after 0.5 and 2.8 s (main 3.0-3.7 s). Every release put the pose within 0.1 m of the
  truth: 17 releases in the J fault runs, from 0.32-1.01 m to 0.01-0.08 m, none
  wrong. Each arm had 34 fault runs; the table has those that started right (one J and
  one main run of the 0.8 m step did not start, so each got a fourth; one J run of the
  EIL_Box drift started 4.5 m off, so it got a fourth as well).
- **It does not always act.** On Koide the scans are skipped under load (one in 2-4 at
  times) and the handheld motion is fast, so the velocity misses some steps or finds
  extra jumps; the 0.6 m step was released once in 3 runs (3.8-4.5 s, main 4.2-4.4 s)
  and the diagonal step in 2 of 3 (back after 2.0 and 3.0 s; main 2.7-7.9 s). A 1 m step on EIL_Box was released once in 3 runs
  (3.5 s against 14.8 s), when NDT happened to answer the truth.
- **Drift is not released, and was not faster.** The 0.3 m/s drift on EIL_Box came back
  at 3.9-4.0 s, as on main, by the guards' release; one run released at 2.0 s (the
  odometry's walking jitter plus the drift added up to a jump, and the corrections
  undid it, 0.32 to 0.02 m). The Koide drift came back later than on main: after
  4.9-5.1 s against 4.5-4.9 s, 3.4-3.6 s off against 2.9 s, with no release in any
  of its runs (so the gate decided as on main, and the difference is run-to-run).
- **Where J measured worse.** Besides the Koide drift: the 0.5 m step on
  EIL_Mix → EIL_Stairs went over 0.3 m in 2 of 3 J runs (back after 1.9-2.0 s, max
  0.36-0.42 m) against 1 of 3 on main (2.0 s), with no release; the 0.4 m step with
  5 degrees went over 0.3 m in 2 of 3 J runs (1.8 s each, max 0.45 m) against none on
  main, where accepted scans took it back within the guard; the one release there (run
  3, 0.41 to 0.01 m) ended its stretch. The 0.6 m step on Koide reached 0.64-0.67 m
  against 0.50-0.68 m.

**Clean runs and stress.** The 15 cross-session cases (3 runs each), Koide clean
(3 runs per sequence) and the obstacle runs of the agreement release's stress table,
**J** against **main** (v1.13.0 with its quickstart defaults; both builds with the
same per-scan logging, all runs on 2026-11-28).
Initialized / wrong start / manual pose, p95 / max horizontal error in m over the runs
that started, and the releases in J's runs (A: agreement release, J: odometry jump
release, labelled against the ground truth):

| case (map → scans) | main | J | main: p95 / max | J: p95 / max | J's releases |
|---|---|---|---|---|---|
| Long_Stairs → Outdoor2 | 3 / 0 / 0 | 3 / 0 / 0 | 0.04 / 0.07 | 0.04 / 0.07 | 0 |
| EIL_Mix → EIL_Box | 3 / 0 / 0 | 3 / 0 / 0 | 0.08-0.09 / 0.30-0.43 | 0.09-0.10 / 0.28-0.44 | 0 |
| EIL_Mix → EIL_Stairs | 3 / 0 / 0 | 3 / 0 / 0 | 0.12 / 0.46-0.53 | 0.13-0.19 / 0.35-1.94 | 2 A, right |
| EIL_Mix → EIL_Mask1 | 3 / 0 / 0 | 3 / 0 / 0 | 0.06 / 0.16-0.22 | 0.06 / 0.20-0.22 | 0 |
| EIL_Mix → EIL_Mask2 | 3 / 0 / 0 | 3 / 0 / 0 | 0.05-0.06 / 0.09-0.48 | 0.05 / 0.08-0.20 | 0 |
| EIL_Box → EIL_Mix | 3 / 1 / 0 | 3 / 1 / 0 | 0.08-0.17 / 0.39-1.87 | 0.08-0.34 / 0.29-1.84 | 2 A, right |
| EIL_Box → EIL_Stairs | 3 / 0 / 0 | 2 / 0 / 1 | 0.14-0.15 / 0.39-0.59 | 0.14-0.15 / 0.41-0.42 | 0 |
| EIL_Box → EIL_Mask1 | 3 / 0 / 0 | 3 / 0 / 0 | 0.30-0.42 / 0.46-0.48 | 0.09-0.10 / 0.33-0.41 | 1 A, right |
| EIL_Stairs → EIL_Box | 3 / 0 / 0 | 3 / 0 / 0 | 0.13-0.15 / 0.34-0.40 | 0.12 / 0.34 | 3 A, right |
| Long_Stairs → EIL_Box | 3 / 0 / 0 | 2 / 0 / 1 | 0.20-0.21 / 0.35-0.73 | 0.20-0.21 / 0.37-0.85 | 0 |
| Long_Stairs → EIL_Stairs | 2 / 0 / 1 | 2 / 0 / 1 | 0.25-0.70 / 0.37-0.93 | 0.28-0.71 / 0.62-0.93 | 1 A, right |
| Long_Stairs → EIL_Mask1 | 0 / 0 / 3 | 0 / 0 / 3 | - | - | 0 |
| EIL_Box → EIL_Box | 3 / 0 / 0 | 3 / 0 / 0 | 0.05-0.48 / 0.19-1.40 | 0.05-0.06 / 0.19-0.36 | 0 |
| EIL_Stairs → EIL_Stairs | 3 / 0 / 0 | 3 / 0 / 0 | 0.06 / 0.30-0.37 | 0.06-0.33 / 0.43-1.48 | 0 |
| EIL_Mix → EIL_Mix | 3 / 0 / 0 | 3 / 0 / 0 | 0.05 / 0.24-0.28 | 0.05 / 0.27-0.29 | 0 |
| **cross-session, 45 runs** | 41 / 1 / 4 | 39 / 1 / 6 | stretches over 0.3 m for more than 1 s: 5 (16.7 s) | 8 (22.5 s) | 9 A, right |
| Koide outdoor_hard_01a | 3 / 0 / 0 | 3 / 0 / 0 | 1.14-4.00 / 2.14-4.40 | 0.88-233.97 / 1.59-266.02 | 0 |
| Koide outdoor_hard_02b | 3 / 0 / 0 | 3 / 0 / 0 | 0.30-0.37 / 1.44 | 0.38-27.04 / 1.45-38.35 | 0 |
| Go2 parked cars (3 seeds) | 3 / 0 / 0 | 3 / 0 / 0 | 0.08-0.09 / 0.21-0.42 | 0.09-0.10 / 0.36-0.45 | 0 |
| Go2 crowd 40% (1 seed) | 1 / 0 / 0 | 1 / 0 / 0 | 0.12 / 0.23 | 0.15 / 0.51 | 0 |

- **It never acted on a clean or stress run.** No odometry jump release in the 45
  cross-session, 6 Koide and 4 obstacle runs. With none, the gate decides every scan
  as without the rule, so these runs differ from main only by run-to-run variation,
  and so does every value outside main's range: the wrong start on EIL_Box → EIL_Mix
  (one in each arm, G2's), the manual poses (J 6 against 4, all the initial global
  search), EIL_Mix → EIL_Stairs max 1.94 m and EIL_Stairs → EIL_Stairs 1.48 m once
  each, and 8 stretches off (22.5 s) against 5 (16.7 s).
- **Koide lost two clean J runs, without a release.** On 01a run 3 the localizer
  rejected scan after scan from 218 s with the fitness in the thousands, and at 230 s
  the RKO-LIO seeds themselves were 259 m off (max 266 m). On 02b run 2 the pose went
  from 0.4 m off at 120 s to 3.5 m at 135 s and 7.5 m at 155 s, the odometry drifting
  while the guards rejected the corrections back (38 m max). The same stretch of 02b
  (120-155 s) took 5 of the 15 J runs of that sequence over 2 m (this clean run and
  the 0.6 m, 0.6 m, diagonal step and drift fault runs at 124-151 s) against 1 of 15
  on main (the drift fault run at 123 s). Three of the five J runs had no release of
  any kind before it, so the gate there decided as main's does; the other two had
  released 35 s and 117 s before, with the pose within 0.1 m afterwards. Main's runs reach
  0.4-0.9 m on that stretch as well; that more J runs went off there is not explained
  by the rule, but it is not ruled out either.

**CPU.** The detector keeps one reference pose, a velocity and the jumps of the last
5 s: within the noise of a synthetic benchmark of the gate and its state (200,000
scans, 0.21-0.30 against 0.19-0.27 µs per scan over several runs). No point cloud is
touched.

#### Re-run live with the detector as committed

The runs above used the detector before its last change (a residual taken back on the
next scan is no jump). Measured again on 2026-11-28 from `a2b98e7`, the commit that
added the rule, with the same per-scan logging, harness, suites and settings. Each
replay ran alone on the 4 vCPUs with a warm page cache, and none was invalid (no odom TF
timeout). **J** is `--seed-correction-odometry-jump-release-m=0.3` on that build. The
fault columns compare it with the **main** runs above (v1.13.0, which has the same
quickstart defaults). The clean Koide runs and three drift runs compare it with
**J off**: the same build without the flag, interleaved with the J runs.

| fault | case | main: back after / off (s) / max (m) | J (committed detector): back after / off (s) / max (m) | J releases |
|---|---|---|---|---|
| step 0.6 m x at 45 s | EIL_Mix → EIL_Box | 8.7, 3.1, 8.2 / 8.6, 3.0, 8.1 / 0.68, 0.64, 0.67 | 0.4, 2.4, 1.3 / 0.3, 2.3, 1.2 / 0.62, 0.61, 0.71 | 3 right |
| step 0.6 m y at 45 s | EIL_Mix → EIL_Box | >30, >30, 3.0 / 29.9, 29.9, 2.9 / 2.54, 1.25, 0.62 | 0.4, 0.4, 0.4 / 0.3, 0.3, 0.3 / 0.60, 0.59, 0.60 | 3 right |
| step 1 m x at 70 s | EIL_Mix → EIL_Box | 14.8, 14.8, >30 / 14.7, 14.9, 29.8 / 1.10, 1.10, 1.81 | 3.4, 14.7, 1.9 / 3.3, 14.6, 1.8 / 1.09, 1.10, 1.06 | 2 right |
| step 0.8 m x at 50 s | EIL_Box → EIL_Stairs | 3.0, 3.0, 3.7 / 3.7, 2.9, 4.3 / 0.84, 0.85, 0.85 | 3.1, 2.5, 2.8 / 3.3, 2.5, 3.3 / 0.85, 0.82, 0.88 | 3 right |
| step 0.5 m x at 100 s | EIL_Mix → EIL_Stairs | -, -, 2.0 / 0.3, 0.2, 0.4 / 0.31, 0.43, 0.36 | -, -, - / 0.2, 0.4, 0.2 / 0.43, 0.44, 0.43 | 0 |
| drift 0.3 m/s for 3 s at 45 s | EIL_Mix → EIL_Box | 3.9, 3.9, 4.0 / 2.5, 1.9, 2.3 / 0.63, 0.64, 0.62 | >30, >30, >30, 3.9, 3.9, 2.0 / 27.7, 27.7, 28.5, 1.9, 2.2, 0.3 / 1.17, 1.17, 3.79, 0.65, 0.62, 0.39 | 1 right |
| step 0.4 m x, 5° at 60 s | EIL_Mix → EIL_Stairs | -, -, - / 0.0, 0.0, 0.0 / 0.30, 0.26, 0.26 | -, -, - / 0.0, 0.1, 0.0 / 0.26, 0.33, 0.26 | 0 |
| step 0.6 m x at 95 s | Koide 02b | 4.4, 4.2, 4.3 / 5.8, 7.6, 5.5 / 0.50, 0.54, 0.68 | 0.4, 0.4, 3.8 / 0.8, 1.7, 8.2 / 0.59, 0.54, 0.59 | 2 right |
| step 0.8 m y at 145 s | Koide 02b | 3.0, 3.0, 3.0 / 2.9, 2.9, 2.9 / 0.86, 0.86, 0.89 | 0.3, 0.3, 0.3 / 0.2, 0.2, 0.2 / 0.89, 0.88, 0.88 | 3 right |
| drift 0.3 m/s for 3 s at 265 s | Koide 02b | 4.5, 4.6, 4.9 / 2.9, 2.9, 2.9 / 0.73, 0.73, 0.72 | 4.9, 4.4, 4.6 / 3.2, 2.8, 3.7 / 0.73, 0.73, 0.72 | 0 |
| step (-0.5, 0.3) m at 30 s | Koide 02b | 5.5, 2.7, 7.9 / 5.2, 2.9, 7.0 / 0.62, 0.41, 0.67 | 1.7, 1.2, 2.0 / 1.2, 0.9, 1.5 / 0.62, 0.60, 0.60 | 3 right |

- **The step recoveries hold with the committed detector, and every release was
  right.** The J fault runs released 21 times, each one labelled against the ground
  truth. 20 of the releases came within 30 s of an injected fault and took the pose
  from 0.32-1.05 m off to 0.00-0.09 m. One of those 20 fell in a ground-truth gap, and
  the estimate shows it went from 0.58 to 0.02 m. The 21st came at 133.0 s of a Koide
  run whose injected step was at 30 s. RKO-LIO's own seed had jumped about 0.3 m at
  131.4 s, and the release took the pose from 0.36 to 0.09 m, the first one on a real
  odometry jump. The 0.6 m steps on EIL_Box came back after 0.4-2.4 s (main 3.1 s to
  more than 30 s). The 0.8 m step on Koide came back after 0.3 s in all 3 runs. The 1 m
  step on EIL_Box was released in 2 of 3 runs (3.4 and 1.9 s against 14.8 s or more).
  The Koide 0.6 m step was released in 2 of 3 runs (0.4 s; the third took 3.8 s), and
  the diagonal step in all 3 (1.2-2.0 s against 2.7-7.9 s). An emulation of the rule
  and the committed detector on the per-scan logs finds exactly these 21 scans, and no
  other scan with a fitness the gate accepts.
- **The EIL_Box drift row is about where the drift points, not about J.** The drift is
  injected along the odom frame's x axis. Its direction in the map therefore depends on
  the run's map → odom, which follows RKO-LIO's start. In the first three J runs it
  pointed 31°, 31° and 144° from the map's x axis, against -60° to -68° in every main
  run. With it pointing along the room, NDT answered an alias 1-2.5 m along the room
  from 2.5 s after the onset, and the guards held the pose 1.2-3.8 m off. None of those
  three runs had any release, so the gate decided as without J. (The 144° run had
  already started 1.3 m off at 10 s, before the fault.) Three more J runs pointed
  -65°, -69° and 48°. The first two came back after 3.9 s, as main did. The 48° run
  released once (right) and came back after 2.0 s. Three J off runs on the same build
  pointed -39° to -67° and came back after 4.4-11.8 s.
- **The small EIL_Stairs steps no longer measured worse.** Neither the 0.5 m step nor
  the 0.4 m step with 5 degrees went over 0.3 m within 3 s of the fault in any run
  (main: 1 of 3 and 0 of 3). The largest errors within 30 s were 0.43-0.44 m and
  0.26-0.33 m (main 0.31-0.43 m and 0.26-0.30 m). The Koide drift came back after 4.4-4.9 s (main 4.5-4.9 s).
  Neither had a release.

**Where it must not act.** Twelve cross-session runs on 10 of the 15 cases (two of
them started only with a manual pose, so each was run again and started), the four
obstacle runs, Koide `outdoor_hard_01a` and 20 clean Koide `outdoor_hard_02b` runs, all
with J. There was no odometry jump release in any of them, and the emulation finds no
scan where its condition held. One obstacle run (parked cars, seed 1) started 4.6 m off.
That happened in global startup, before tracking and the guards, and the agreement
release then acted twice on the wrong pose (one release neutral, one wrong); see
[A late fix at the EIL_Box step down](#a-late-fix-at-the-eil_box-step-down-roll-and-pitch-from-the-odometry). The 01a
run went 9-11 m off in height at about 125 s (horizontal within 2 m), failed the
fitness gate on every scan until 300 s, and then went 155 m off. No release of either
kind happened there; the earlier J run 3 of 01a failed in the same way.

**Koide 02b at 120-155 s.** Counted as above: a run is off when the error goes over
2 m in that stretch.

| arm | clean runs off | fault runs off |
|---|---|---|
| J, committed detector | 6 of 20 (at 120.6, 132.1, 132.5, 135.0, 136.8, 149.7 s) | 1 of 12 (135.9 s, before its fault at 145 s) |
| J off, same build, interleaved | 1 of 24 (136.3 s) | - |
| earlier runs (J before the change / v1.13.0 main) | 1 of 3 / 0 of 3 | 4 of 12 / 1 of 12 |

- **J did not act in any of the runs that went off.** None of the seven new runs that
  went off had an odometry jump release before going off. The fault run released at
  145.3 s, after it was already off. In the emulation, J's condition never held between
  0 and 155 s of any clean run, J or J off. With the condition false, the gate makes
  the same decision on every scan as without the rule. The J state does not touch the
  seed, the guards' histories or any other input to the gate (`ScanTracker::observeSeed`
  and `acceptMeasurement` only feed `OdometryJumpHistory`). The configurations differ
  only in that one value. Localizer CPU per scan is the same: median 0.027-0.033 s
  against 0.026-0.032 s.
- **J off goes off there too, in the same ways.** The localizer lets the pose go in
  two ways. In one J run, the guards accepted wrong NDT answers at 117-119 s:
  0.6-1.0 m corrections with 7-16 degrees of yaw, taking the pose 3-5 m off; it was
  back by 134 s. In the other runs, the pose is held 1.5-2.5 m off while every
  correction back is rejected. The corrections disagree with each other (inlier ratio
  0.2-0.5, `seed_correction_guard_release_disagreed` scan after scan), and the
  odometry carries the pose. In 6 of the 7 runs that went off, the odometry seed moved
  1.8-2.8 m against the truth over the 35 s. In the runs that stayed on, it moved at
  most 1.95 m, and under 1 m in most. The J off run and the earlier main fault run
  went off this second way. In the runs that stayed on, the agreement release at
  123-133 s often took the pose back first (7 of 23 J off runs, 3 of 14 J runs).
- **Why J runs went off more often: chance and the live replay, not the rule.** 6 of 20
  against 1 of 24 gives a one-sided Fisher p of about 0.03 (the earlier 5 of 15 against
  1 of 15, about 0.08; with the three runs of the replay below, 6 of 22 against 2 of
  25, about 0.09). No mechanism was found in the code: the rule did not act, and
  no input to the gate differs between the arms except the one parameter. RKO-LIO runs
  alone and never sees the localizer. A deterministic replay of the same inputs with
  and without the rule ([below](#deterministic-replay-the-same-inputs-with-and-without-j))
  then found no difference at all until it releases.

**Decision: a quickstart default of 0.3 with odometry prediction.** The live re-run
with the committed detector meets two of the three conditions for a default with odometry prediction. It made no wrong release:
21 releases, all right, 20 of them after injected faults and one after a real RKO-LIO
jump, and none in 37 clean, cross-session, obstacle and Koide runs. The fault
recoveries hold: the steps come back within 0.3-3.4 s where it acts, and the rows that
measured worse have no release (the EIL_Box drift rows depend on the run's map → odom).
The third condition failed live: J runs went more than 2 m off on Koide 02b at
120-155 s in 6 of 20 clean runs, against 1 of 24 without J on the same build. The rule
never acted in those runs, and the same failure happens without J. The deterministic
replay below shows that, given the same inputs, J changes nothing unless it releases,
so the difference in how often comes from the live inputs (RKO-LIO's drift and the scan
drops that reset the guards), not from the rule. That answers the third condition, so
0.3 is the quickstart default, as for the agreement release. Quickstart
turns it on exactly when odometry prediction and the agreement release are on
(`--seed-correction-odometry-jump-release-m 0` turns it off). The node parameter stays
0. Its gain is limited to jumps: injected ones, and one real
one. It does not cover drifts, the 1 m step from which NDT answers aliases, or a Koide
step where the detector misses a skipped scan.

#### Deterministic replay: the same inputs with and without J

Measured 2026-11-28 on `6ce868a`. Three more clean live Koide 02b runs on the build of
the re-run above (two J, one J off) also logged every odom → livox_frame TF that
RKO-LIO published (a small logger node ran beside the replay). The J off run went more than 2 m off at 130.7 s (7.0 m in the
stretch); the J runs stayed within 1.1 and 0.9 m. A scratch driver then fed each run's
inputs through `lidarloc_localize` (the C API's copy of the node's per-scan flow:
`ScanTracker`, the gate, the prediction), once with J at 0 and once at 0.3. The inputs
were the bag's `/livox/points` with the node's 1-100 m range filter, and only the scans
the live run processed (1875-1950 of 2247). Each seed was the node's odometry seed: the
map → odom of the last accepted scan times the logged odom TF, interpolated at the scan
stamp. The 1-3 scans per run that the live node had to seed without odometry (its TF
lookup timed out) got no seed here either. The driver also used the node's full gate
configuration from the live parameter dump and the node's reset of the guards' warmup
after an odometry-seed gap over 1 s. Each scan's decision, status, fitness, seed,
pose and gate state was written in hexadecimal floating point.

- **It reproduces the live runs.** On the J off run, all 1950 accept or reject
  decisions match the live log, and the pose goes more than 2 m off at 130.7 s, as it
  did live. On the first J run all 1883 match. On the second, they match until 118.8 s;
  from there the replay went off at 137 s and the live run did not.
- **J changes nothing unless it releases.** With J at 0 and at 0.3, the three replays
  are bit-identical scan by scan in decision, status, fitness, seed, pose and every
  gate state value, although J held jumps on 308-561 scans of each. None of them
  released. The J off run that went off therefore goes off the same way with J on.
  Replayed without the gap reset, or over all scans, the replays stay bit-identical up
  to the first J release and only differ after it. That happened once, at 135.1-135.2 s
  of the J off run's inputs, and it was right: 0.57 m off before, 0.09 m after. The
  replays are deterministic: a repeat, and 1 against 4 NDT threads, are bit-identical.
- **J does not change the timing either.** In a synthetic benchmark the gate
  bookkeeping takes 0.37-0.41 µs per scan without J and 0.44-0.47 µs with it, against
  a median of 15 ms wall and 63 ms CPU per scan for the registration in the replay.
  Over 12 pairs of whole replays, the registration CPU with J was 0.92-1.09 times
  that without it, as often lower as higher: the noise of the shared machine.
- **What varies live is the inputs.** RKO-LIO's odometry differs from run to run:
  between 120 and 155 s its seeds moved 6.7 m against the truth in the J off run that
  went off, and 0.8 m in the two J runs. Live, the node also drops scans. Every run
  lost 1-2 s of scans at about 113-118 s (and at 78 s and 237-239 s). A gap of more than
  1 s between odometry-seeded scans restarts the guards' warmup, so the next wrong NDT
  answer is accepted. That is the 117-119 s failure above, and whether a gap passes
  1 s depends on timing. Without the gap reset, the replay of the J off run stayed on.

The driver has limits against live. It has no global start (it starts from the live
run's first published pose with the guards' warmup restarted), no trusted-start or
reinitialization logic, and no IMU. The original 26 runs logged no odometry, so their
inputs could not be replayed. The replays reproduce the live decisions only up to
small differences that build up over time, such as a different NDT answer from the
same seed.

What this does not cover:

- The thresholds (0.3 m, 0.2 m, 5 s) were chosen on the logs of the clean runs and of
  the main fault runs, then measured on the J runs of the same faults, robot, sites and
  odometry (Livox MID-360 on a Go2 and a handheld rig, RKO-LIO). An odometry that jumps
  in smaller steps, or over more than two of its updates, is not seen as a jump.
- Real odometry jumps: the faults are injected steps. RKO-LIO's own jumps on the stair
  module (0.3-0.5 m back and forth, 1.9 m once at 93 s of EIL_Mix → EIL_Stairs in a J
  run) built up over several scans and were not released.
- A drift, a yaw-only jump (the jump is horizontal), profiles other than standalone,
  and other odometry sources.
- Replays of the inputs of the original runs that went off: their odometry was not
  logged. The deterministic replay used three new runs, one of which went off.

## Boreas with the small-computer knobs

The knobs of [the low-resource preset](mid360_legged_jetson.md#low-resource-preset) that
need no odometry, on the vehicle case: the 120 s fixture of the Boreas section above,
`boreas_ndt_velodyne.yaml` (no IMU, 1.5 m voxel, 8 NDT threads, 25 iterations, no pose
timer), the localizer pinned to two cores with `taskset` as in the budget below, replays
at 1x on 2026-11-19, 1158 scans, all aligned. Boreas has no wheel odometry, so the
seed is the localizer's own motion model. CPU is CPU seconds per second of data and per
scan; latency is the median / p95 / largest from the control node receiving a cloud to
receiving its pose.

```bash
python3 tools/benchmark/boreas_replay.py FIXTURE OUT --ws WS \
  --wrap "budget.sh 2,3 0" --set voxel_leaf_size=2.0
```

| setting | RMSE / max (m) | cores | CPU ms/scan | peak RSS (MB) | latency (ms) |
|---|---|---|---|---|---|
| preset (2 runs) | 0.132 / 0.41 | 0.81, 0.84 | 83, 87 | 438, 448 | 27-28 / 84-88 / 228-244 |
| `ndt_num_threads: 2` | 0.132 / 0.41 | 0.88 | 91 | 432 | 31 / 119 / 299 |
| `ndt_num_threads: 1` | 0.132 / 0.41 | 0.90 | 94 | 441 | 37 / 148 / 384 |
| `ndt_max_iterations: 15` | 0.132 / 0.40 | 0.77 | 80 | 457 | 28 / 71 / 227 |
| 2 threads, 15 iterations (2 runs) | 0.132 / 0.40 | 0.88, 0.93 | 91, 96 | 427-428 | 32-34 / 105-122 / 338-346 |
| `voxel_leaf_size: 2.0` (2 runs) | 0.135 / 0.47 | 0.64, 0.76 | 67, 79 | 457, 466 | 21-25 / 55-73 / 203-269 |
| 2 threads, 15 iterations, voxel 2.0 (2 runs) | 0.135 / 0.47 | 0.78, 0.81 | 81, 84 | 425-431 | 25-26 / 84-88 / 214-287 |
| `voxel_leaf_size: 1.0` | 0.134 / 0.69 | 1.05 | 109 | 451 | 41 / 137 / 392 |
| `enable_timer_publishing` (30 Hz) | 0.551 / 2.04 | 0.74 | 77 | 452 | |

- **Only the scan voxel saved CPU**: 2.0 m took 10-20% off (the two runs differ by
  more than the 5% of run-to-run noise on the shared host, but both are below both
  baselines) for 2% RMSE. Threads and iterations saved none and fewer threads cost
  latency: the localizer with 8 threads on two cores finished scans sooner than with 2
  or 1.
- **The pose timer is unsafe here**: with the timer, 4009 poses are published for the
  1158 scans, the extrapolated ones scored against the ground truth (likely the cause),
  RMSE 0.551 m. The preset's timer is off.
- Within the 10% accuracy bound: voxel 2.0 (+2%), 1.0 (+2%), and threads or iterations
  (0%). The latency columns are not comparable across hosts; the Orin has not been
  measured.

## Low-resource budget (Go2, MID-360)

For a Jetson Orin Nano/NX on a Unitree Go2 or G1, shared with perception: how much
CPU and memory the localizer needs, and what can be cut
([the preset](mid360_legged_jetson.md#low-resource-preset)). Measured on 2026-11-18
on a 4-vCPU x86 host (Xeon, 2.3 GHz), the localizer pinned to two cores
(`taskset`) in its own cgroups, the replay harness and the odometry on the other
two. The Orin's Cortex-A78AE cores are slower for this code, so the CPU figures are a
lower bound. CPU is in cores: CPU seconds per second of data, the mean and the p95 of
1 s intervals. Memory is the resident set (VmRSS, with about 53 MB of shared-library
pages) and its anonymous part (RssAnon). Latency runs from the replay's control node
receiving a cloud to receiving its pose.

```bash
python3 tools/benchmark/boreas_replay.py FIXTURE OUT --ws WS \
  --preset param/mid360_legged_low_resource.yaml \
  --points-topic /livox/lidar --imu-topic /livox/imu --base-frame livox_frame \
  --wrap "budget.sh 2,3 256" \
  --companion "rko_lio online_node --ros-args --params-file rko_jeplo_online.yaml"
python3 scripts/run_koide_public_bag.py --data-dir DATA --output OUT \
  --preset param/mid360_legged_low_resource.yaml --set base_frame_id=livox_frame \
  --set imu_accel_scale=1.0 --wrap "budget.sh 2,3 0"
```

`budget.sh CPUS MEM_MB` writes its PID into a memory cgroup limited to MEM_MB (and,
for the quota runs, a cpu cgroup with `cpu.cfs_quota_us`), then
`exec taskset -c CPUS "$@"`. The JEPLO fixture is a bag converted with
`jeplo_to_pc2_bag.py`, a map of EIL_Mix built from RKO-LIO's trajectory and moved
into the motion-capture frame (580k points), and the ground truth as
`reference.tum`; the localizer starts from the first ground-truth pose. The Koide
runs also pass `use_odom_tf_prediction`, `publish_bridge_pose_when_lost`,
`use_sim_time`, `point_timestamp_unit: auto`, no pose timer and the reliable
cloud QoS; that bag is already in m/s^2.

### EIL_Stairs with odometry

RKO-LIO publishes `odom -> livox_frame`; `use_odom_tf_prediction` and
`publish_bridge_pose_when_lost` are on. Each row is `mid360_legged.yaml` with one
change, then the combinations. 137 s, 1370 scans:

| setting | RMSE / max (m) | aligned | cores mean / p95 | CPU ms/scan | peak RSS (MB) | latency median / p95 / max (ms) |
|---|---|---|---|---|---|---|
| `mid360_legged.yaml` | 0.077 / 0.82 | 1359/1370 | 0.27 / 0.36 | 27.2 | 132 | 24 / 34 / 80 |
| `mid360_legged.yaml`, odometry in m/s^2 | 0.066 / 0.27 | 1370/1370 | 0.24 / 0.33 | 24.5 | 123 | 22 / 30 / 125 |
| `ndt_num_threads: 2` | 0.066 / 0.25 | 1363/1370 | 0.26 / 0.38 | 26.7 | 123 | 24 / 36 / 86 |
| `ndt_num_threads: 1` | 0.066 / 0.27 | 1370/1370 | 0.24 / 0.33 | 24.1 | 133 | 26 / 35 / 90 |
| `ndt_max_iterations: 15` | 0.066 / 0.27 | 1370/1370 | 0.23 / 0.31 | 23.7 | 133 | 22 / 30 / 47 |
| `voxel_leaf_size: 0.4` | 0.067 / 0.29 | 1370/1370 | 0.18 / 0.25 | 18.7 | 122 | 20 / 26 / 42 |
| `voxel_leaf_size: 0.5` | 0.067 / 0.26 | 1370/1370 | 0.16 / 0.22 | 16.4 | 133 | 19 / 24 / 38 |
| `scan_max_range: 30` | 0.066 / 0.26 | 1370/1370 | 0.23 / 0.34 | 23.2 | 133 | 22 / 30 / 70 |
| `use_continuous_time_deskew: false` | 0.066 / 0.26 | 1370/1370 | 0.22 / 0.32 | 22.8 | 122 | 21 / 30 / 74 |
| `use_imu_preintegration: false` | 0.066 / 0.33 | 1361/1370 | 0.35 / 0.48 | 35.6 | 121 | 22 / 32 / 93 |
| `imu_smoother_window_size: 20` | 0.066 / 0.26 | 1370/1370 | 0.21 / 0.30 | 21.3 | 132 | 19 / 27 / 68 |
| `ndt_resolution: 2.0` | 0.293 / 1.22 | 1365/1370 | 0.24 / 0.33 | 24.0 | 124 | 22 / 31 / 71 |
| map voxelized at 0.1 m (133k points) | 0.081 / 0.32 | 1370/1370 | 0.22 / 0.30 | 22.0 | 88 | 22 / 29 / 52 |
| map voxelized at 0.2 m (28k points) | 0.103 / 0.38 | 1361/1370 | 0.21 / 0.29 | 21.4 | 79 | 22 / 28 / 41 |
| `min_scan_interval_sec: 0.19` (5 Hz) | 0.076 / 0.78 | 685/1370 | 0.15 / 0.22 | 15.1 | 133 | 24 / 34 / 64 |
| `enable_timer_publishing` (20 Hz) | 0.084 / 0.62 | 1370/1370 | 0.25 / 0.36 | 25.1 | 133 | 22 / 32 / 80 |
| threads 2, voxel 0.5, 15 iterations | 0.068 / 0.28 | 1370/1370 | 0.18 / 0.24 | 18.4 | 132 | 20 / 26 / 34 |
| the same, window 20 | 0.067 / 0.27 | 1370/1370 | 0.15 / 0.21 | 15.2 | 132 | 17 / 22 / 32 |
| the same, window 10 | 0.068 / 0.27 | 1370/1370 | 0.13 / 0.17 | 13.2 | 132 | 15 / 19 / 27 |
| the same (window 50), 5 Hz | 0.067 / 0.25 | 685/1370 | 0.12 / 0.16 | 12.4 | 121 | 21 / 27 / 37 |
| `mid360_legged_low_resource.yaml` | 0.067 / 0.26 | 1370/1370 | 0.21 / 0.28 | 21.7 | 132 | 21 / 28 / 38 |
| the same, repeat | 0.067 / 0.26 | 1370/1370 | 0.20 / 0.26 | 20.2 | 121 | 20 / 27 / 38 |
| the same, in 256 MB | 0.067 / 0.26 | 1370/1370 | 0.19 / 0.26 | 19.6 | 121 | 20 / 27 / 34 |
| the same, window 30 | 0.067 / 0.26 | 1363/1370 | 0.16 / 0.20 | 16.5 | 132 | 18 / 22 / 59 |
| the same, window 20, 5 Hz | 0.127 / 1.26 | 682/1370 | 0.10 / 0.13 | 9.7 | 132 | 17 / 22 / 33 |
| the same, 5 Hz | 0.072 / 0.52 | 685/1370 | 0.14 / 0.18 | 13.9 | 132 | 22 / 29 / 35 |

- **The scan voxel is the largest single cut**: 0.5 m leaves about 550 of 1550 points
  and a third of the CPU, at the same error. The NDT resolution is not: 2.0 m
  quadrupled the error.
- **The IMU smoother is the next largest cost.** perf with the 0.5 m voxel: the
  smoother's sparse solves took 25% of the node's CPU, the ROS executor and DDS 18%,
  NDT 16%, the kernel 13%, malloc and copies 11%, the fitness kd-tree 6%, scan
  conversion, deskew and voxel filter 4%. It re-optimizes all 50 scans of its window
  on every update. `imu_smoother_window_size` (new) at 20 or 10 cuts 18-29% here
  with the same error, but lost the Koide bag (below).
- **Without the IMU, more CPU, not less** (0.35 against 0.24 cores): NDT then needs
  more iterations from a worse seed.
- **Threads do not save CPU**, they spread it: one thread costs the same and adds
  4 ms of latency. Deskew (0.02 cores), the range (0.01) and the pose timer (0.01)
  cost little.
- **The map's point count sets the memory**: 580k points, 133k (0.1 m) and 28k
  (0.2 m) peaked at 123-133, 88 and 79 MB, but the error rose by 23% and 56%.
- **Five Hertz is marginal**: 0.12-0.15 cores and 0.067-0.076 m RMSE, but up to
  0.52-1.26 m off.
- The first two rows differ in RKO-LIO's acceleration unit: `g`, as the MID-360
  publishes it, in the first; m/s^2 in the second, where its initialization absorbed
  gravity into an 8.8 m/s^2 accelerometer bias. Run to run, the CPU varies by about
  0.02 cores and the resident memory between 121 and 133 MB.

RKO-LIO itself took 0.06-0.07 cores and 40 MB (13 MB anonymous).

### EIL_Stairs without odometry

| setting | RMSE / max (m) | aligned | cores mean / p95 | CPU ms/scan | peak RSS (MB) | latency median / p95 / max (ms) |
|---|---|---|---|---|---|---|
| `mid360_legged.yaml` | 0.130 / 1.76 | 1354/1370 | 0.29 / 0.43 | 29.4 | 132 | 15 / 29 / 68 |
| `voxel_leaf_size: 0.5` | 0.300 / 1.53 | 1207/1370 | 0.17 / 0.25 | 18.6 | 132 | 61 / 107 / 125 |
| threads 2, voxel 0.5, 15 iterations | 0.266 / 1.38 | 1201/1370 | 0.19 / 0.25 | 19.3 | 132 | 62 / 107 / 126 |
| threads 2, 15 iterations, window 20 | 1.018 / 13.18 | 1091/1370 | 0.31 / 0.74 | 31.2 | 132 | 64 / 109 / 126 |

Without odometry the localizer seeds from its own motion model. The 0.5 m scan then
locked onto the wrong stair level (1.5 m up) for seconds, with a good fitness, and
two threads, 15 iterations and a 20-scan window lost the robot (13 m off at 19 s).
Do not cut below `mid360_legged.yaml` without odometry.

### IMU acceleration units

`livox_ros_driver2` publishes the MID-360 acceleration in g, and the localizer does not
detect the unit: `imu_accel_scale` multiplies it. `mid360_legged.yaml` shipped
`1.0` (as the low-resource preset shipped `9.80665`) until 2026-11-19. With
`mid360_legged.yaml` on the JEPLO EIL_Stairs bag (IMU in g), RKO-LIO running as the
odometry (its TF unused, `use_odom_tf_prediction` off), pinned to two cores, two runs each:

| `imu_accel_scale` | RMSE / max (m) |
|---|---|
| `1.0` (before) | 0.197 / 1.64, 0.271 / 1.52 |
| `9.80665` (after) | 0.117 / 0.33, 0.139 / 1.78 |

CPU is the same (0.19-0.21 cores, 100 MB). Without the odometry's `odom` frame in the TF
tree (the first attempt, which had no companion) both values did worse (5.4 and 1.0 m)
because `enable_map_odom_tf` needs the frame; that is a harness issue, not the unit.
On the Koide `outdoor_hard_02b` bag, whose IMU is in m/s^2, `mid360_legged.yaml` with
odometry seeding and no pose timer gave 0.242 m at `1.0` and 0.873 m at `9.80665` (on the
map 0.193 and 0.195 m, off it 0.32 and 1.55 m): a driver in m/s^2 needs `1.0`, so
set it to match the driver, with `--set imu_accel_scale=1.0` for the Koide replays.

### Under a CPU quota and a memory limit

The same two cores with a CFS quota (`cpu.cfs_quota_us` per 100 ms period); the rows
"window 20" are an earlier version of the preset with a 20-scan IMU window:

| run | quota (cores) | aligned | RMSE / max (m) | latency median / p95 / max (ms) |
|---|---|---|---|---|
| `mid360_legged.yaml` | 0.25 | 1253/1370 | 0.067 / 0.26 | 74 / 261 / 562 |
| `mid360_legged.yaml` | 0.25 | 1190/1370 | 0.067 / 0.25 | 153 / 252 / 765 |
| low resource | 0.25 | 1370/1370 | 0.067 / 0.26 | 20 / 97 / 113 |
| low resource | 0.15 | 1049/1370 | 0.069 / 0.26 | 112 / 212 / 408 |
| low resource, window 20 | 0.25 | 1370/1370 | 0.067 / 0.27 | 16 / 21 / 119 |
| low resource, window 20 | 0.15 | 1360/1370 | 0.068 / 0.27 | 26 / 129 / 233 |
| low resource, window 20 | 0.15 | 1349/1370 | 0.067 / 0.24 | 16 / 113 / 212 |
| low resource, window 20 | 0.10 | 1070/1370 | 0.068 / 0.24 | 136 / 238 / 437 |
| low resource, window 20, 5 Hz | 0.10 | 680/1370 | 0.066 / 0.23 | 17 / 116 / 310 |

- **Short of CPU, the node drops scans** (`cloud_queue_depth: 1`) instead of
  building up lag, and the odometry carries the pose: no quota run came more than
  0.27 m off. The preset needs about 0.2 cores here; at 0.15 it aligns 77% of the
  scans.
- **Memory**: `mid360_legged.yaml` and the preset passed in a 256 MB cgroup, the
  preset with window 20 also in 128 and 96 MB, at the unlimited error. The node's anonymous memory is
  67-78 MB with this map, and the cgroup reclaims page cache first.

### Koide outdoor_hard_02b

A handheld MID-360 outdoors, 298 s, about 100 s of it off the 2.0M-point map;
`run_koide_public_bag.py` with its own RKO-LIO:

| setting | RMSE / on map / p95 (m) | localizer cores mean / p95 | CPU ms/scan | peak / steady RSS (MB) | anonymous peak / steady (MB) | latency median / p95 / max (ms) | RKO-LIO cores, peak RSS |
|---|---|---|---|---|---|---|---|
| `koide_outdoor_hard_02b_online.yaml` (75 m crop, no IMU) | 0.240 / 0.171 / 0.54 | 0.44 / 0.76 | 60 | 361 / 297 | 289 / 244 | 28 / 95 / 456 | 0.31, 168 MB |
| `mid360_legged.yaml` | 0.245 / 0.193 / 0.58 | 0.70 / 1.57 | 95 | 360 / 357 | 306 / 302 | 43 / 183 / 551 | 0.31, 170 MB |
| `mid360_legged_low_resource.yaml` | 0.228 / 0.203 / 0.46 | 0.50 / 1.01 | 68 | 354 / 350 | 300 / 296 | 36 / 119 / 320 | 0.31, 173 MB |
| the same, repeat | 0.227 / 0.203 / 0.43 | 0.45 / 0.88 | 62 | 354 / 351 | 300 / 297 | 30 / 109 / 268 | 0.32, 171 MB |
| the same, IMU window 20 | 4.340 / 5.228 / 12.50 | 0.53 / 0.99 | 72 | 356 / 350 | 302 / 296 | 37 / 125 / 354 | 0.34, 172 MB |
| the same, IMU window 20, 30 iterations | 3.221 / 3.884 / 11.51 | 0.53 / 1.09 | 72 | 352 / 351 | 298 / 297 | 35 / 144 / 318 | 0.32, 170 MB |
| the same, IMU window 30 | 22.204 / 19.085 / 32.03 | 0.70 / 1.13 | 95 | 350 / 348 | 296 / 294 | 55 / 150 / 364 | 0.32, 170 MB |

- **The preset takes 0.45-0.50 cores instead of 0.70**, at the same error.
  `mid360_legged.yaml` dropped 3% of the scans (coverage 96.8%, a FAIL of the
  replay's 97% threshold).
- **A shorter IMU smoother window lost the pose**: from 67 s on, with 20 scans for
  about 40 s (up to 14-24 m off, both runs), with 30 scans for the rest of the bag
  (up to 38 m). With 50 the same settings held. The cause was one IMU retry seed, not
  the window; it is fixed ([below](#memory-and-cpu-in-code)).
- **Memory is the map's**: about 350 MB resident and 300 MB anonymous whatever the
  preset. In 256 MB and in 192 MB the node was killed while it built the NDT target
  (192 MB: at 194 MB anonymous). heaptrack put the heap's peak at 292 MB: the map
  points (XYZI, 32 bytes each) 63 MB, the NDT voxel grid 58 MB, the map file as read
  24 MB, and about 100 MB in FLANN kd-trees, mostly the one over the map that scores
  the fitness. Since then the node fits in 224 MB ([below](#memory-and-cpu-in-code)).
- **RKO-LIO costs as much as the localizer outdoors**: 0.31-0.34 cores and 170 MB
  (136 MB anonymous) here, against 0.07 cores and 40 MB indoors.

### Memory and CPU in code

The same setup on 2026-11-18, `main` before these changes against after: the fitness
kd-tree and map loading (memory), the IMU smoother's block solve (CPU) and no IMU
retry after an odometry seed. CPU is CPU seconds per second of data and the p95 of
1 s intervals; memory is peak / steady, anonymous then resident.

| run | RMSE / largest (m) | aligned | CPU s/s, p95 | ms/scan | anonymous MB | resident MB | latency median / p95 (ms) |
|---|---|---|---|---|---|---|---|
| EIL_Stairs, low resource, before | 0.067 / 0.24-0.26 | 1363-1370 | 0.20-0.22, 0.26-0.28 | 20-22 | 68-77 | 121-132 | 21 / 28-29 |
| EIL_Stairs, low resource, after | 0.067 / 0.26 | 1370 | 0.145, 0.18 | 14.5 | 44 | 98 | 15.5 / 20 |
| EIL_Stairs, `mid360_legged.yaml`, before | 0.066 / 0.25 | 1370 | 0.29, 0.42 | 29 | 78 | 132 | 24 / 36 |
| EIL_Stairs, `mid360_legged.yaml`, after | 0.066 / 0.25 | 1364 | 0.21, 0.28 | 21 | 46 | 100 | 18 / 25 |
| Koide, low resource, before | 0.228-0.236 (0.201-0.203 on the map) | | 0.51-0.52, 1.01 | 69-70 | 300-302 / 295 | 354-356 | 35 / 119-124 |
| Koide, low resource, after (3 runs) | 0.227-0.235 (0.201-0.203) | | 0.40-0.41, 0.70-0.71 | 54-55 | 218-221 / 215 | 272-275 | 26-27 / 90-93 |
| Koide, `mid360_legged.yaml`, before | 0.245 (0.193) | | 0.70, 1.57 | 95 | 306 / 303 | 360 | 43 / 183 |
| Koide, `mid360_legged.yaml`, after | 0.238 (0.193) | | 0.59, 0.96 | 80 | 225 / 219 | 280 | 37 / 137 |
| Boreas 120 s, before | 0.132 / 0.41 | 1158 | 0.79, 1.37 | 82 | 496 / 389 | 554 / 442 | 28 / 75 |
| Boreas 120 s, after | 0.132 / 0.41 | 1158 | 0.77, 1.41 | 80 | 397 / 272 | 456 / 326 | 26 / 77 |
| Boreas, `use_imu_preintegration`, before (2 runs) | 0.127 / 0.36 | 1158 | 0.73, 1.47-1.48 | 75-76 | 468-482 / 383-384 | 538-540 / 436-437 | 25 / 76-83 |
| Boreas, `use_imu_preintegration`, after (2 runs) | 0.127 / 0.36 | 1158 | 0.73-0.78, 1.55-1.59 | 76-81 | 375-377 / 305-313 | 434-438 / 359-366 | 23-25 / 90-110 |

- **The fitness kd-tree was the largest single block of memory.** PCL's FLANN tree
  copies the target's coordinates twice and adds an index mapping: 98 MB of heap for
  the 2.0M-point Koide map in a micro-benchmark. `CompactKdTree` keeps a 4-byte
  index per point and its nodes, 13 MB, and reads the points from the target; it
  returns the same squared distances (all 200 000 test queries bit-identical,
  near and up to 20 m off the map) and answered 23% faster. Freeing the map file as
  read (24 MB) and the xyz-to-XYZI temporary (32 MB) before the target is built took
  the load off the peak: the node's anonymous memory is now highest at the end of the
  run, not while it builds the target.
- **The 2.0M-point map now runs in a 224 MB cgroup** (low resource, 0.235 m); it was
  killed at 256 MB before. 192 MB, tried with the kd-tree change only, was killed
  during the run. The anonymous memory still grows by about 30 MB over the 298 s,
  likely glibc keeping freed memory: fixed `MALLOC_MMAP_THRESHOLD_` and
  `MALLOC_TRIM_THRESHOLD_` (4 and 8 MB) took 10-15 MB of it off; not adopted.
- **The IMU smoother is about four times cheaper.** Its normal equations are block
  tridiagonal over the poses plus the bias rows; they are now solved by blocks with a
  6 x 6 Schur complement, instead of triplets and a general sparse LDLT. On a
  synthetic 1500-scan walk an update took 0.46 instead of 2.0 ms (window 50), an IMU
  sample 0.76 instead of 0.99 us, with the same poses and biases to 1e-15. On the
  replays that is 0.055-0.06 cores, a quarter of the low-resource preset's CPU on
  EIL_Stairs (0.20 with the kd-tree change alone, 0.145 with this). On Koide the
  changes together took 0.51 to 0.40 cores.
- **Why a shorter IMU window lost the Koide pose**: it did not, by itself. At 435.7 s
  of the ground truth, 9.9 s into a streak of rejected scans whose odometry seeds were
  0.2-0.3 m off, the node aligned the scan again from the IMU prediction dead-reckoned
  over those 9.9 s. That alignment came 10-35 m off with a fitness of 2.9-4.3 (the
  threshold is 6) and was accepted, in 8 of 13 runs: three of the study's four with a
  20- or 30-scan window, and all five with the kd-tree change alone (their scans were
  processed about 7 ms sooner, which likely changed the IMU data the retry saw; not
  traced). A scan seeded from odometry no longer gets that retry; since then all six
  Koide runs held, two of them with a 20-scan window (0.227-0.228 m). With the
  smoother this cheap, 20 scans save only about 0.01 cores (0.134 against 0.145 on
  EIL_Stairs, the same on Koide), so the preset keeps 50.
- **Boreas** (`boreas_ndt_velodyne.yaml`, local map crops) gave a byte-identical
  trajectory without the IMU and one within 1.5 cm with it; its memory fell by the
  crops' kd-trees, about 100 MB. Its CPU did not change: the smoother is a small part
  of its 75-80 ms per scan, and there is no odometry seed.
