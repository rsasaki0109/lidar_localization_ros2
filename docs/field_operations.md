# Field Operations Runbook

One page for whoever runs the robot: for each fault, what the localization stack does
on its own and what you do. It assumes the stack launch
(`localization_safety_stack.launch.py`, docs/runtime.md), so the localizer's watchdog
publishes on `/diagnostics`, the safety gate sits between the velocity source and the
base, and with `auto_reinit:=true` the reinitialization supervisor and G2 run too.

The gate is not a safety-rated stop. Keep the base's own command timeout and the
hardware e-stop on.

## Where to look

| What | Command |
| --- | --- |
| Is the robot allowed to move? | `ros2 topic echo /localization_safety_gate/allowed` |
| Why not? | `ros2 topic echo /diagnostics --field status` and read `localization_safety_gate: safety gate` (state and reason) |
| Which task is unhealthy? | the `lidar_localization: <task>` statuses on `/diagnostics`, or `rqt_robot_monitor`; the localizer logs one `health [<task>]: ...` line per change |
| Tracking state | the `[localization_status]` line or the RViz label (docs/troubleshooting.md, "Reading the Status Line") |
| Supervisor decisions | its log; `event_log_csv` if set |
| Acceptance before a shift | `ros2 run lidar_localization_ros2 check_lidar_localization_bringup.py` (fails on an ERROR task) |

## Faults

Times are the defaults. "Stops" means the gate sends zero velocity at 10 Hz; it
resumes once every stop task stayed below ERROR for 2 s (with `latch:=true`, only
after `ros2 service call /localization_safety_gate/reset std_srvs/srv/Trigger`).

| Fault | What you see | What the stack does | What you do |
| --- | --- | --- | --- |
| LiDAR stops (cable, driver crash, power) | `cloud input` ERROR `point cloud stopped`; gate reason `cloud input ERROR` | gate stops 1 s after the last scan; supervisor holds its queries and keeps its attempt budget; the localizer publishes no pose and takes the first scan back from its odometry or twist prediction (on the Istanbul bag at 18 m/s, back to its usual error after 1-5 s dropouts) | check the driver (`ros2 topic hz <cloud topic>`), cable, power. When scans return the gate resumes 2 s later. If the robot was pushed while stopped, check the pose in RViz and set it if wrong |
| Short LiDAR dropout (1-2 s) | one `cloud input` ERROR and `recovered` pair in the log | gate stops for the dropout plus 2 s | nothing if rare. Repeated dropouts: cable, network (packet loss on an Ethernet LiDAR), CPU starvation of the driver |
| Scans get lost on the way | `cloud input` WARN `about N % of the scans are missing` | gate passes, but stops whenever no scan arrives for 1 s, also while the pose is right | large clouds: subscribe reliably (`cloud_reliable:=true` with `vehicle_edge.launch.py`, else [`qos_overrides`](edge_vehicle.md#if-poses-are-missing)) if the driver publishes reliably. Otherwise thin the cloud before it is published, or look for CPU starvation of the driver or the localizer |
| Tracking lost (scans arrive, none matches) | `localization` ERROR (no accepted scan for 5 s); status line `Tracking lost` | gate stops; with `auto_reinit` the supervisor queries G2 and publishes a reset only when its guards pass. A pose set while lost (yours or the supervisor's) keeps the gate stopped until scans match it for 1 s | without `auto_reinit`: set the pose (RViz 2D Pose Estimate). With it: wait. If the log says `reinitialization gave up ... operator intervention needed`, set the pose by hand. On a vehicle that moves during the search, the reset is stale unless an odometry TF or the stale-reset replay (`enable_stale_reset_replay` with `use_twist_prediction`) carries it to the present (docs/runtime.md, "A kidnap on a public dataset") |
| Not localized yet after a start (`stop_until_localized`, on by default) | gate reason `no scans matched the map since the localizer started (...)` | gate stays stopped until scans match the map for 1 s | give the pose (RViz 2D Pose Estimate) or wait for the global search; if it stays, the pose is wrong: set it again |
| Automatic reset not verified yet (`stop_on_unverified_reset`, on by default) | gate reason `reset verification ERROR: reset not verified yet (<state>)` while the localizer reports healthy | gate stays stopped from the supervisor's reset until its cross-check confirms the pose | wait; if it does not clear, check that G2 (`global_localization_node`) runs and answers (`cross_check_no_answer` or `cross_check_timeout` in the supervisor's log: it does not), compare the pose in RViz with the surroundings and set it by hand |
| Localization weak (few points, poor match) | `localization` WARN; status line `Tracking is weak` / `Scans do not match the map well` | gate passes, scaled by `warn_speed_scale` (1.0 = full speed) | look for a covered sensor, a crowd, or a changed place; run `map_change_detector.py` if the place changed (docs/perception.md) |
| Localizer stuck (callback hangs) | `processing` ERROR `a scan callback has been running for N s` | gate stops; supervisor holds | restart the localizer; if it repeats, CPU load or map size (docs/troubleshooting.md, "Pose Rate Drops") |
| Localizer dead or hung as a whole | no `lidar_localization:` statuses; gate reason `no localizer health for 3.x s` | gate stops after 3 s; supervisor holds | restart the stack; keep the localizer log for the report |
| Gate dead | `/localization_safety_gate/allowed` silent, nothing on the base's command topic | nothing reaches the base; the base's command timeout stops it | restart the gate (or the stack) |
| Clock or scan stamps jumped back (rebooted sensor, restarted bag) | `time` ERROR for 10 s | gate stops for 10 s plus 2 s; supervisor not held (a reset helps here) | check the pose and set it if wrong; find what rebooted |
| Out-of-order or duplicate scans | `time` WARN | dropped; gate passes | two publishers on the cloud topic, or a driver reordering scans |
| IMU / odometry / twist stopped | `imu input` / `odom input` / `twist input` ERROR | not a gate stop task by default; scans still correct the pose | check that driver. Add the task to the gate's `stop_tasks` if the robot must not move without it |
| `odom -> base` TF stopped | `odom tf` ERROR | not a gate stop task by default | check the odometry front end; after it restarts, check the pose (docs/troubleshooting.md) |
| Scans late (bag without sim time, unsynchronized sensor clock) | `cloud input` WARN, latency | gate passes | fix `use_sim_time` or the sensor's time sync |
| Robot stays stopped at startup | gate reason `waiting for the localizer's health` | gate waits for the first watchdog status (one period after activation) | check the localizer reached active (`ros2 lifecycle get /lidar_localization`) and has a map and an initial pose |

## After any stop

1. Read the gate's reason before restarting anything: it names the task.
2. Before driving again after a long stop, a pushed robot, or a supervisor reset,
   compare the scan with the map in RViz.
3. Keep the localizer and supervisor logs and, if you can, a bag of the cloud and
   `/diagnostics` around the event for the report.
