"""Three-node bringup for the G3 guarded automatic reinitialization loop.

Brings up, in one launch, the full closed recovery loop documented in
``docs/dev/global_localization_roadmap.md`` (G3 section):

1. the core ``lidar_localization`` lifecycle node (raises
   ``/reinitialization_requested`` and publishes ``/alignment_status``),
2. the G2 ``global_localization_node`` (answers ``~/query`` with ranked
   candidates from a map-wide BBS_2D search),
3. the G3 ``reinitialization_supervisor_node`` (watches the lost-tracking
   signal, queries G2, and republishes ``/initialpose`` -- only when every
   safety guard in ``reinitialization_supervisor_policy`` passes).

This is the bringup the roadmap's post-reset recovery-evidence gate needs: with
all three running against the Koide kidnapped-start window, tracking should
actually recover after the supervisor publishes its guarded reset. Everything is
still opt-in -- this launch is never part of the default bringup, and the
supervisor publishes nothing until ``/reinitialization_requested`` is asserted
and the guards pass.

Example (Koide outdoor_hard_01a, Livox frame)::

    ros2 launch lidar_localization_ros2 global_localization_recovery.launch.py \\
        cloud_topic:=/livox/points imu_topic:=/livox/imu \\
        occupancy_yaml:=/path/to/occupancy.yaml \\
        localization_param_dir:=/path/to/localization.yaml \\
        base_frame_id:=livox_frame lidar_frame_id:=livox_frame \\
        publish_lidar_tf:=false use_imu_preintegration:=true \\
        use_sim_time:=true

Then replay the bag with ``set_initial_pose:=false`` (or let tracking diverge);
the supervisor closes the loop without manual intervention.
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('lidar_localization_ros2')

    cloud_topic = LaunchConfiguration('cloud_topic')
    occupancy_yaml = LaunchConfiguration('occupancy_yaml')
    map_path = LaunchConfiguration('map_path')
    global_frame_id = LaunchConfiguration('global_frame_id')
    odom_frame_id = LaunchConfiguration('odom_frame_id')
    base_frame_id = LaunchConfiguration('base_frame_id')
    use_sim_time = LaunchConfiguration('use_sim_time')
    localization_param_dir = LaunchConfiguration('localization_param_dir')

    # Pass-through to the core localization launch so dataset TF trees (Koide
    # bags) and the lidar frame can be selected from this single entry point.
    twist_topic = LaunchConfiguration('twist_topic')
    imu_topic = LaunchConfiguration('imu_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    enable_map_odom_tf = LaunchConfiguration('enable_map_odom_tf')
    use_odom = LaunchConfiguration('use_odom')
    use_odom_tf_prediction = LaunchConfiguration('use_odom_tf_prediction')
    publish_bridge_pose_when_lost = LaunchConfiguration(
        'publish_bridge_pose_when_lost')
    use_dataset_tf_tree = LaunchConfiguration('use_dataset_tf_tree')
    dataset_root_frame = LaunchConfiguration('dataset_root_frame')
    publish_lidar_tf = LaunchConfiguration('publish_lidar_tf')
    lidar_frame_id = LaunchConfiguration('lidar_frame_id')
    publish_imu_tf = LaunchConfiguration('publish_imu_tf')
    imu_frame_id = LaunchConfiguration('imu_frame_id')
    use_imu_preintegration = LaunchConfiguration('use_imu_preintegration')
    imu_preintegration_use_base_frame_transform = LaunchConfiguration(
        'imu_preintegration_use_base_frame_transform')
    use_continuous_time_deskew = LaunchConfiguration('use_continuous_time_deskew')
    continuous_time_deskew_reference_time_sec = LaunchConfiguration(
        'continuous_time_deskew_reference_time_sec')

    # Supervisor guards most likely to be tuned per scenario; the rest keep the
    # node's own defaults (see reinitialization_supervisor_policy).
    supervisor_min_candidate_score = LaunchConfiguration('supervisor_min_candidate_score')
    supervisor_max_attempts = LaunchConfiguration('supervisor_max_attempts')
    # G2's BBS query can take ~10-25 s; query/settle timeouts must allow for it.
    supervisor_query_timeout_sec = LaunchConfiguration('supervisor_query_timeout_sec')
    supervisor_settle_timeout_sec = LaunchConfiguration('supervisor_settle_timeout_sec')
    supervisor_recovery_confirmation_samples = LaunchConfiguration(
        'supervisor_recovery_confirmation_samples')
    supervisor_max_walk_candidates = LaunchConfiguration('supervisor_max_walk_candidates')
    supervisor_confirm_cross_check = LaunchConfiguration('supervisor_confirm_cross_check')
    supervisor_cross_check_mismatch_m = LaunchConfiguration(
        'supervisor_cross_check_mismatch_m')
    supervisor_enable_bbs_shadow_motion_gate = LaunchConfiguration(
        'supervisor_enable_bbs_shadow_motion_gate')
    supervisor_bbs_shadow_required_samples = LaunchConfiguration(
        'supervisor_bbs_shadow_required_samples')
    supervisor_bbs_shadow_max_translation_mismatch_m = LaunchConfiguration(
        'supervisor_bbs_shadow_max_translation_mismatch_m')
    supervisor_bbs_shadow_max_yaw_mismatch_deg = LaunchConfiguration(
        'supervisor_bbs_shadow_max_yaw_mismatch_deg')
    supervisor_bbs_shadow_bridge_stamp_tolerance_sec = LaunchConfiguration(
        'supervisor_bbs_shadow_bridge_stamp_tolerance_sec')
    supervisor_enable_seed_motion = LaunchConfiguration('supervisor_enable_seed_motion_compensation')
    supervisor_max_seed_speed_mps = LaunchConfiguration('supervisor_max_seed_speed_mps')
    supervisor_max_seed_latency_sec = LaunchConfiguration('supervisor_max_seed_latency_sec')
    supervisor_seed_velocity_max_age_sec = LaunchConfiguration(
        'supervisor_seed_velocity_max_age_sec')
    supervisor_seed_motion_wall_fallback = LaunchConfiguration(
        'supervisor_seed_motion_wall_fallback')
    supervisor_event_log_csv = LaunchConfiguration('supervisor_event_log_csv')
    supervisor_reset_default_z_m = LaunchConfiguration('supervisor_reset_default_z_m')
    supervisor_prefer_reset_default_z_m = LaunchConfiguration(
        'supervisor_prefer_reset_default_z_m')
    supervisor_seed_motion_skip_registration_fitness_threshold = LaunchConfiguration(
        'supervisor_seed_motion_skip_registration_fitness_threshold')
    g2_ndt_scan_voxel_leaf_size = LaunchConfiguration('g2_ndt_scan_voxel_leaf_size')
    g2_ndt_target_voxel_leaf_size = LaunchConfiguration('g2_ndt_target_voxel_leaf_size')

    # Odom bridge (see reinitialization_supervisor_policy): a candidate built from
    # a live TF lookup, tried before every BBS query. Needs the same
    # enable_map_odom_tf front-end architecture as the localizer's own frozen
    # map -> odom rebroadcast, so it defaults off with everything else here.
    supervisor_use_odom_bridge_candidate = LaunchConfiguration(
        'supervisor_use_odom_bridge_candidate')
    supervisor_odom_bridge_max_attempts = LaunchConfiguration(
        'supervisor_odom_bridge_max_attempts')
    supervisor_odom_bridge_max_age_sec = LaunchConfiguration(
        'supervisor_odom_bridge_max_age_sec')
    supervisor_odom_bridge_position_std_m = LaunchConfiguration(
        'supervisor_odom_bridge_position_std_m')
    supervisor_odom_bridge_yaw_std_rad = LaunchConfiguration(
        'supervisor_odom_bridge_yaw_std_rad')

    declared = [
        DeclareLaunchArgument(
            'cloud_topic', default_value='/velodyne_points',
            description='Scan topic shared by the localizer and the G2 search.'),
        DeclareLaunchArgument(
            'occupancy_yaml', default_value='',
            description='Occupancy grid YAML for the G2 BBS_2D search '
                        '(ros2 run lidar_localization_ros2 generate_occupancy_map_from_pcd).'),
        DeclareLaunchArgument(
            'g2_second_occupancy_yaml', default_value='',
            description='Another grid of the same map and resolution, say of a higher band: '
                        'the G2 search looks in both, registration ranks the answers.'),
        DeclareLaunchArgument(
            'map_path', default_value='',
            description='3D map PCD/PLY for optional G2 NDT registration scoring.'),
        DeclareLaunchArgument(
            'g2_enable_registration_scoring', default_value='true',
            description='Re-rank BBS candidates by NDT fitness when map_path is set.'),
        DeclareLaunchArgument(
            'g2_registration_score_gate', default_value='6.0',
            description='NDT fitness gate used to map registration scores to [0, 1].'),
        DeclareLaunchArgument(
            'g2_registration_refine_candidates', default_value='false',
            description='Report the NDT-refined pose of converged candidates instead '
                        'of the raw BBS cell pose. Off by default: on high-aliasing '
                        'maps refinement snaps wrong hypotheses to locally-perfect '
                        'poses and collapses walk-candidate diversity.'),
        DeclareLaunchArgument(
            'g2_registration_seed_z_m', default_value='0.0',
            description='Map-frame z used for NDT registration scoring on 2D candidates.'),
        DeclareLaunchArgument(
            'g2_registration_sensor_height_m', default_value='-1.0',
            description='Sensor height above the ground; when set, 2D candidates are '
                        'scored at the map ground under them plus this height. '
                        'Negative uses g2_registration_seed_z_m.'),
        DeclareLaunchArgument(
            'g2_registration_seed_slope', default_value='false',
            description='Register each candidate also from the tilt of the map ground '
                        'under it and keep the better fit. No effect when the scan is levelled with '
                        'the odometry attitude.'),
        DeclareLaunchArgument(
            'global_frame_id', default_value='map',
            description='Map frame shared by all three nodes and /initialpose.'),
        DeclareLaunchArgument('odom_frame_id', default_value='odom'),
        DeclareLaunchArgument('base_frame_id', default_value='base_link'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'localization_param_dir',
            default_value=os.path.join(pkg_share, 'param', 'localization.yaml'),
            description='Parameter file for the core lidar_localization node.'),
        DeclareLaunchArgument('twist_topic', default_value='/twist'),
        DeclareLaunchArgument('imu_topic', default_value='/imu'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument(
            'enable_map_odom_tf', default_value='false',
            description='Look up an external odom -> base_frame_id TF (e.g. from an '
                        'external LIO front end) and publish map -> odom instead of '
                        'map -> base_frame_id directly.'),
        DeclareLaunchArgument(
            'use_odom', default_value='false',
            description='Subscribe odom_topic (nav_msgs/Odometry) as a twist-'
                        'integration seed fallback when IMU preintegration is off.'),
        DeclareLaunchArgument(
            'use_odom_tf_prediction', default_value='false',
            description='Seed scan registration from the frozen map -> odom x '
                        'live odom -> base TF composition (external LIO).'),
        DeclareLaunchArgument(
            'publish_bridge_pose_when_lost', default_value='false',
            description='Publish the odom-bridge composed pose as the pose '
                        'output while scan matching is rejected.'),
        DeclareLaunchArgument('use_dataset_tf_tree', default_value='false'),
        DeclareLaunchArgument('dataset_root_frame', default_value='camera_base'),
        DeclareLaunchArgument('publish_lidar_tf', default_value='true'),
        DeclareLaunchArgument('lidar_frame_id', default_value='velodyne'),
        DeclareLaunchArgument('publish_imu_tf', default_value='false'),
        DeclareLaunchArgument('imu_frame_id', default_value='imu_link'),
        DeclareLaunchArgument('use_imu_preintegration', default_value='true'),
        DeclareLaunchArgument(
            'imu_preintegration_use_base_frame_transform', default_value='false'),
        DeclareLaunchArgument('use_continuous_time_deskew', default_value='true'),
        DeclareLaunchArgument(
            'continuous_time_deskew_reference_time_sec', default_value='0.0'),
        DeclareLaunchArgument(
            'supervisor_min_candidate_score', default_value='0.15',
            description='No reset is published below this candidate score. '
                        'Use ~0.15 when G2 registration scoring maps NDT fitness to '
                        '[0, 1]; use ~0.6 for BBS-only scores.'),
        DeclareLaunchArgument(
            'supervisor_max_attempts', default_value='5',
            description='Hard ceiling on query attempts for one continuous problem.'),
        DeclareLaunchArgument(
            'supervisor_query_timeout_sec', default_value='45.0',
            description='Abandon a G2 query that returns nothing within this long '
                        '(raise above the BBS+NDT query latency, ~15-30 s).'),
        DeclareLaunchArgument(
            'supervisor_settle_timeout_sec', default_value='20.0',
            description='Time to observe post-reset recovery before counting the '
                        'attempt failed (wall seconds; allow headroom for slow bag replay).'),
        DeclareLaunchArgument(
            'supervisor_recovery_confirmation_samples', default_value='3',
            description='Consecutive post-reset low-fitness observations required '
                        'before recovery is confirmed.'),
        DeclareLaunchArgument(
            'supervisor_recovery_fitness_threshold', default_value='1.5',
            description='Post-reset fitness below this confirms recovery. Some map '
                        'sections score ~1.5-1.7 even when tracking is correct; raise '
                        'with care (a looser threshold also admits false confirms).'),
        DeclareLaunchArgument(
            'supervisor_max_walk_candidates', default_value='4',
            description='Walk at most this many candidates from one (possibly stale) '
                        'query before re-querying on a fresher scan; a stale query '
                        'can return a full list none of whose poses lock '
                        '(g3_live_closed_loop.md). Set high to walk the whole list.'),
        DeclareLaunchArgument(
            'supervisor_max_walk_answer_age_sec', default_value='0.0',
            description='Walk to the next candidate only while the answer is at most '
                        'this old (s, from its query); an older one queries again on '
                        'a fresh scan. 0 = off. Set it to the localizer '
                        'stale_reset_replay_max_age_sec with enable_stale_reset_replay.'),
        DeclareLaunchArgument(
            'supervisor_seed_refined_pose', default_value='false',
            description='Publish a reset at the pose where the G2 registration of the '
                        'candidate converged, with its roll and pitch, instead of at '
                        'the search cell (needs g2_enable_registration_scoring).'),
        DeclareLaunchArgument(
            'supervisor_near_answer_max_fitness', default_value='3.0',
            description='Use the G2 answer around the last trusted pose '
                        '(g2_near_search_radius_m) up to this registration fitness when '
                        'the map-wide answer names no place. 0 = never.'),
        DeclareLaunchArgument(
            'supervisor_confirm_cross_check', default_value='true',
            description='After post-reset recovery evidence, issue one more G2 query '
                        'and compare the fresh fix to the localizer pose to reject '
                        'along-corridor alias locks that pass fitness alone.'),
        DeclareLaunchArgument(
            'supervisor_cross_check_mismatch_m', default_value='5.0',
            description='Euclidean xy distance (m) above which the verify query is '
                        'treated as an alias and recovery is rejected.'),
        DeclareLaunchArgument(
            'supervisor_cross_check_ambiguous_retries', default_value='0',
            description='Repeat the verify query up to this many times when its answer '
                        'names no place (empty, weak or aliased) and the localizer '
                        'tracks stably, instead of searching for a new reset at once.'),
        DeclareLaunchArgument(
            'supervisor_light_cross_check', default_value='false',
            description='While the vehicle stands (twist_topic), check a reset by '
                        'registering the candidates of the last answer with the newest '
                        'scan. If that does not confirm it, search as without this.'),
        DeclareLaunchArgument(
            'supervisor_standdown_rearm_sec', default_value='0.0',
            description='After a confirmed recovery, resume when the reinitialization '
                        'request stays raised this long (s) without clearing once. '
                        '0 = wait until it clears.'),
        DeclareLaunchArgument(
            'supervisor_enable_bbs_shadow_motion_gate', default_value='false',
            description='Withhold BBS resets until successive global fixes have '
                        'relative SE(2) motion consistent with the odom bridge.'),
        DeclareLaunchArgument(
            'supervisor_bbs_shadow_required_samples', default_value='2',
            description='Consecutive temporally consistent BBS fixes required before '
                        'rank-1 may be published.'),
        DeclareLaunchArgument(
            'supervisor_bbs_shadow_max_translation_mismatch_m', default_value='5.0'),
        DeclareLaunchArgument(
            'supervisor_bbs_shadow_max_yaw_mismatch_deg', default_value='20.0'),
        DeclareLaunchArgument(
            'supervisor_bbs_shadow_bridge_stamp_tolerance_sec', default_value='2.0'),
        DeclareLaunchArgument(
            'supervisor_enable_seed_motion_compensation', default_value='false',
            description='Forward-extrapolate a candidate by the measured query->publish '
                        'latency so it lands where the moving vehicle is now, not where '
                        'it was when the (slow) BBS query was issued. Velocity is inferred '
                        'from successive query fixes (g3_live_closed_loop.md). Off by '
                        'default; helps only on a moving vehicle with slow queries.'),
        DeclareLaunchArgument(
            'supervisor_max_seed_speed_mps', default_value='30.0',
            description='Reject seed-motion velocity estimates faster than this; lower '
                        'for slow bags to avoid compensating between aliased wrong '
                        'candidates.'),
        DeclareLaunchArgument(
            'supervisor_max_seed_latency_sec', default_value='30.0',
            description='Clamp seed-motion compensation latency to this many seconds.'),
        DeclareLaunchArgument(
            'supervisor_seed_velocity_max_age_sec', default_value='60.0',
            description='Reject pose-derived seed velocity older than this many seconds; '
                        'constant-velocity extrapolation decays under cornering.'),
        DeclareLaunchArgument(
            'supervisor_seed_motion_wall_fallback', default_value='false',
            description='When true, fall back to wall-clock seed motion compensation '
                        'if bag-clock sim fix-to-fix velocity is unavailable. Off by '
                        'default; wall-clock paths have produced garbage seeds.'),
        DeclareLaunchArgument(
            'supervisor_event_log_csv', default_value='',
            description='Optional CSV path for supervisor recovery events.'),
        DeclareLaunchArgument(
            'supervisor_odometry_confirmation_mode', default_value='window_waiver',
            description='window_waiver (default) or segment_defer (experimental): '
                        'confirm G2 answers only across gapless odometry and hold '
                        'queries while odometry is out.'),
        DeclareLaunchArgument(
            'supervisor_reset_default_z_m', default_value='0.0',
            description='Fallback map-frame z for /initialpose seeds.'),
        DeclareLaunchArgument(
            'supervisor_prefer_reset_default_z_m', default_value='false',
            description='When true, always use reset_default_z_m for seed z instead of '
                        'the last /pcl_pose z (outdoor kidnapped-start helper).'),
        DeclareLaunchArgument(
            'supervisor_seed_motion_skip_registration_fitness_threshold',
            default_value='1.0',
            description='Skip seed motion compensation when a candidate registration '
                        'fitness is at or below this value.'),
        DeclareLaunchArgument(
            'supervisor_use_odom_bridge_candidate', default_value='false',
            description="Try a candidate from the localizer's odom_bridge_pose "
                        'topic before every BBS query -- with enable_map_odom_tf '
                        'and an external LIO front end (e.g. GLIM) this carries '
                        'map -> odom(last accepted) x odom -> base_link(now), a far '
                        'tighter and zero-latency reseed during a short dropout. '
                        'Off by default.'),
        DeclareLaunchArgument(
            'supervisor_odom_bridge_max_attempts', default_value='1',
            description='Publish-and-settle tries the odom bridge gets per episode '
                        'before permanently falling back to the BBS query for the '
                        'rest of the episode (each try does not spend max_attempts).'),
        DeclareLaunchArgument(
            'supervisor_odom_bridge_max_age_sec', default_value='2.0',
            description='Reject an odom_bridge_pose message older than this many '
                        'seconds (bag/sim clock) -- the external front end stalled.'),
        DeclareLaunchArgument(
            'supervisor_odom_bridge_position_std_m', default_value='0.3',
            description='Initial-pose x/y std advertised on an odom-bridge reset '
                        '(tighter than the BBS reset -- see reset_position_std_m).'),
        DeclareLaunchArgument(
            'supervisor_odom_bridge_yaw_std_rad', default_value='0.1',
            description='Initial-pose yaw std advertised on an odom-bridge reset '
                        '(tighter than the BBS reset -- see reset_yaw_std_rad).'),
        DeclareLaunchArgument(
            'g2_ndt_scan_voxel_leaf_size', default_value='1.0',
            description='G2 NDT scoring scan voxel size; 0 disables downsampling.'),
        DeclareLaunchArgument(
            'g2_ndt_target_voxel_leaf_size', default_value='0.2',
            description='G2 NDT scoring map voxel size (match localizer target).'),
        DeclareLaunchArgument(
            'g2_ndt_local_map_radius', default_value='150.0',
            description='G2 NDT scoring map crop radius (m) around each candidate. '
                        '0 scores against the whole map, prepared once at startup '
                        'instead of a crop per candidate and query: much faster, '
                        'but the whole map target is held in memory.'),
        DeclareLaunchArgument(
            'g2_ndt_scan_max_range', default_value='0.0',
            description='G2 NDT scoring uses only scan points within this range (m); '
                        '0 keeps them all. Returns from beyond the mapped area '
                        'dominate the fitness score otherwise.'),
        DeclareLaunchArgument(
            'g2_ndt_scan_retry_range', default_value='0.0',
            description='When no candidate fits clearly best, G2 registers them again '
                        'with the scan points within this shorter range (m); 0 = off.'),
        DeclareLaunchArgument(
            'g2_search_nice', default_value='0',
            description='Nice value (0-19) of the thread that runs the G2 search, so '
                        'it takes the cores the odometry and the localizer leave idle; '
                        '0 runs it on the service thread at the node priority.'),
        DeclareLaunchArgument(
            'g2_bbs_num_threads', default_value='1',
            description='Threads of the G2 C++ BBS search (g2_use_cpp_backend); '
                        'any count returns the same candidates.'),
        DeclareLaunchArgument(
            'g2_near_search_radius_m', default_value='0.0',
            description='Also search the square of this half-width (m) around the last '
                        'trusted pose and add the answer to the reply. 0 = off. It must '
                        'cover the way from there to where the robot stops, plus what the '
                        'scan sees around it.'),
        DeclareLaunchArgument(
            'g2_near_search_retry_radius_m', default_value='0.0',
            description='When neither the map-wide nor the near search names a place, '
                        'search once more within this half-width (m), below '
                        'g2_near_search_radius_m, of the last trusted pose. 0 = off.'),
        DeclareLaunchArgument(
            'g2_registration_restarts', default_value='false',
            description='Refine the best answer from 27 starts around it and report the '
                        'best fitting pose as its refined one, for '
                        'supervisor_seed_refined_pose. Whether it is used does not change.'),
        DeclareLaunchArgument(
            'g2_near_search_min_inlier_ratio', default_value='0.5',
            description='A pose is trusted (g2_near_search_radius_m) after 10 accepted '
                        'scans in a row with at least this share of their points on the '
                        'map.'),
        DeclareLaunchArgument(
            'g2_ndt_num_threads', default_value='1',
            description='Threads of each G2 NDT scoring alignment and fitness score '
                        '(the KDTREE neighbour search always uses one).'),
        DeclareLaunchArgument(
            'g2_angular_resolution_deg', default_value='10.0',
            description='G2 BBS yaw sampling step; coarser = faster query, fresher '
                        'seed (e.g. 10.0).'),
        DeclareLaunchArgument(
            'g2_max_scan_points', default_value='256',
            description='G2 BBS scan points; fewer = faster query (e.g. 256).'),
        DeclareLaunchArgument(
            'g2_pyramid_depth', default_value='4',
            description='G2 BBS branch-and-bound pyramid depth.'),
        DeclareLaunchArgument(
            'g2_max_candidates', default_value='16',
            description='G2 ranked candidate count returned per query.'),
        DeclareLaunchArgument(
            'g2_nms_radius_m', default_value='2.0',
            description='G2 candidate non-maximum suppression radius. Lower values '
                        'keep more near-by/yaw-alternative hypotheses for candidate '
                        'walking; higher values improve spatial diversity.'),
        DeclareLaunchArgument(
            'g2_z_min_m', default_value='0.5',
            description='G2 scan height band, lower edge in the levelled base frame.'),
        DeclareLaunchArgument(
            'g2_z_max_m', default_value='5.0',
            description='G2 scan height band, upper edge in the levelled base frame.'),
        DeclareLaunchArgument(
            'g2_max_range_m', default_value='0.0',
            description='G2 2D search uses only scan points within this range (m); '
                        '0 keeps them all. Set it, and g2_ndt_scan_max_range, when the '
                        'scan reaches beyond the mapped area.'),
        DeclareLaunchArgument(
            'g2_sparse_band_min_points', default_value='0',
            description='Search again from the sensor plane up when the G2 height band '
                        'holds fewer 2D points than this (0 = off).'),
        DeclareLaunchArgument(
            'g2_global_search_engine', default_value='bbs2d',
            description='G2 map-wide search: bbs2d (2D occupancy grid) or bbs3d '
                        '(3D-BBS voxel maps of map_path, for multi-level maps; '
                        'docs/global_localization.md).'),
        DeclareLaunchArgument(
            'g2_bbs3d_top_k', default_value='8',
            description='bbs3d: answers per query, each 3 m from a better one.'),
        DeclareLaunchArgument(
            'g2_bbs3d_timeout_sec', default_value='10.0',
            description='bbs3d: hard time limit of one search.'),
        DeclareLaunchArgument(
            'g2_bbs3d_num_threads', default_value='4',
            description='bbs3d: OpenMP threads of the search.'),
        DeclareLaunchArgument(
            'g2_bbs3d_min_level_res_m', default_value='0.5',
            description='bbs3d: finest voxel edge (outdoor maps: 1.0).'),
        DeclareLaunchArgument(
            'g2_use_cpp_backend', default_value='true',
            description='Use the compiled C++ BBS backend (bbs_cpp) when built; '
                        'falls back to the Python search if unavailable.'),
        DeclareLaunchArgument(
            'g2_candidate_source', default_value='bbs',
            description='G2 candidate source: bbs (map-wide branch-and-bound) or '
                        'route_crop (reference trajectory window; requires '
                        'g2_reference_csv).'),
        DeclareLaunchArgument(
            'g2_reference_csv', default_value='',
            description='Reference trajectory CSV for route_crop candidate generation '
                        '(same format as make_route_grid_relocalization_attempts).'),
        DeclareLaunchArgument(
            'g2_route_time_radius_sec', default_value='20.0',
            description='Reference poses within +/- this many seconds of the query '
                        'scan stamp become route-crop seeds.'),
        DeclareLaunchArgument(
            'g2_route_min_spacing_m', default_value='8.0',
            description='Minimum XY spacing between route-crop seed poses.'),
        DeclareLaunchArgument(
            'g2_route_max_poses', default_value='32',
            description='Maximum route seed poses per query after spacing.'),
        DeclareLaunchArgument(
            'g2_route_yaw_offsets_deg', default_value='-15,0,15',
            description='Comma-separated yaw offsets (deg) for route-crop candidates.'),
        DeclareLaunchArgument(
            'g2_route_lateral_offsets_m', default_value='-2,0,2',
            description='Comma-separated lateral offsets (m) for route-crop candidates.'),
        DeclareLaunchArgument(
            'g2_route_longitudinal_offsets_m', default_value='-1,0,1',
            description='Comma-separated longitudinal offsets (m) for route-crop '
                        'candidates.'),
        DeclareLaunchArgument(
            'start_localization', default_value='true',
            description='Start the localizer too; false adds the global localization '
                        'node and the supervisor to a localizer already running.'),
    ]

    # 1. Core localizer (also raises /reinitialization_requested + /alignment_status).
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'lidar_localization.launch.py')),
        condition=IfCondition(LaunchConfiguration('start_localization')),
        launch_arguments={
            'localization_param_dir': localization_param_dir,
            'cloud_topic': cloud_topic,
            'twist_topic': twist_topic,
            'imu_topic': imu_topic,
            'odom_topic': odom_topic,
            'enable_map_odom_tf': enable_map_odom_tf,
            'use_odom': use_odom,
            'use_odom_tf_prediction': use_odom_tf_prediction,
            'publish_bridge_pose_when_lost': publish_bridge_pose_when_lost,
            'global_frame_id': global_frame_id,
            'odom_frame_id': odom_frame_id,
            'base_frame_id': base_frame_id,
            'use_sim_time': use_sim_time,
            'use_dataset_tf_tree': use_dataset_tf_tree,
            'dataset_root_frame': dataset_root_frame,
            'publish_lidar_tf': publish_lidar_tf,
            'lidar_frame_id': lidar_frame_id,
            'publish_imu_tf': publish_imu_tf,
            'imu_frame_id': imu_frame_id,
            'use_imu_preintegration': use_imu_preintegration,
            'imu_preintegration_use_base_frame_transform':
                imu_preintegration_use_base_frame_transform,
            'use_continuous_time_deskew': use_continuous_time_deskew,
            'continuous_time_deskew_reference_time_sec':
                continuous_time_deskew_reference_time_sec,
        }.items())

    # 2. G2 on-demand global-localization service. The search-cost parameters are
    # exposed because query latency directly bounds live recovery: a candidate is
    # stale by the query duration on a moving vehicle (see g3_live_closed_loop.md),
    # so a coarser/faster setting trades a little accuracy for a fresher seed.
    global_localization = Node(
        package='lidar_localization_ros2',
        executable='global_localization_node.py',
        name='global_localization_node',
        output='screen',
        parameters=[{
            'occupancy_yaml': occupancy_yaml,
            'second_occupancy_yaml': ParameterValue(
                LaunchConfiguration('g2_second_occupancy_yaml'), value_type=str),
            'cloud_topic': cloud_topic,
            'global_frame_id': global_frame_id,
            'base_frame_id': base_frame_id,
            'odom_frame_id': odom_frame_id,
            'map_path': map_path,
            'enable_registration_scoring': ParameterValue(
                LaunchConfiguration('g2_enable_registration_scoring'), value_type=bool),
            'registration_score_gate': ParameterValue(
                LaunchConfiguration('g2_registration_score_gate'), value_type=float),
            # pclomp's KDTREE neighbour search is not thread-safe (4 threads
            # degraded HDL fixes from fitness 0.03-0.9 to 5-12 with no runtime
            # gain), so the scorer aligns on one thread with it whatever
            # g2_ndt_num_threads says. The default search is DIRECT7.
            'ndt_num_threads': ParameterValue(
                LaunchConfiguration('g2_ndt_num_threads'), value_type=int),
            'search_nice': ParameterValue(
                LaunchConfiguration('g2_search_nice'), value_type=int),
            'bbs_num_threads': ParameterValue(
                LaunchConfiguration('g2_bbs_num_threads'), value_type=int),
            'near_search_radius_m': ParameterValue(
                LaunchConfiguration('g2_near_search_radius_m'), value_type=float),
            'registration_restarts': ParameterValue(
                LaunchConfiguration('g2_registration_restarts'), value_type=bool),
            'near_search_retry_radius_m': ParameterValue(
                LaunchConfiguration('g2_near_search_retry_radius_m'), value_type=float),
            'near_search_min_inlier_ratio': ParameterValue(
                LaunchConfiguration('g2_near_search_min_inlier_ratio'), value_type=float),
            'ndt_local_map_radius': ParameterValue(
                LaunchConfiguration('g2_ndt_local_map_radius'), value_type=float),
            'ndt_scan_retry_range': ParameterValue(
                LaunchConfiguration('g2_ndt_scan_retry_range'), value_type=float),
            'ndt_scan_max_range': ParameterValue(
                LaunchConfiguration('g2_ndt_scan_max_range'), value_type=float),
            'registration_refine_candidates': ParameterValue(
                LaunchConfiguration('g2_registration_refine_candidates'),
                value_type=bool),
            'registration_seed_z_m': ParameterValue(
                LaunchConfiguration('g2_registration_seed_z_m'), value_type=float),
            'registration_sensor_height_m': ParameterValue(
                LaunchConfiguration('g2_registration_sensor_height_m'), value_type=float),
            'registration_seed_slope': ParameterValue(
                LaunchConfiguration('g2_registration_seed_slope'), value_type=bool),
            'ndt_scan_voxel_leaf_size': ParameterValue(
                g2_ndt_scan_voxel_leaf_size, value_type=float),
            'ndt_target_voxel_leaf_size': ParameterValue(
                g2_ndt_target_voxel_leaf_size, value_type=float),
            'angular_resolution_deg': ParameterValue(
                LaunchConfiguration('g2_angular_resolution_deg'), value_type=float),
            'max_scan_points': ParameterValue(
                LaunchConfiguration('g2_max_scan_points'), value_type=int),
            'pyramid_depth': ParameterValue(
                LaunchConfiguration('g2_pyramid_depth'), value_type=int),
            'max_candidates': ParameterValue(
                LaunchConfiguration('g2_max_candidates'), value_type=int),
            'nms_radius_m': ParameterValue(
                LaunchConfiguration('g2_nms_radius_m'), value_type=float),
            'z_min_m': ParameterValue(
                LaunchConfiguration('g2_z_min_m'), value_type=float),
            'max_range_m': ParameterValue(
                LaunchConfiguration('g2_max_range_m'), value_type=float),
            'z_max_m': ParameterValue(
                LaunchConfiguration('g2_z_max_m'), value_type=float),
            'sparse_band_min_points': ParameterValue(
                LaunchConfiguration('g2_sparse_band_min_points'), value_type=int),
            'use_cpp_backend': ParameterValue(
                LaunchConfiguration('g2_use_cpp_backend'), value_type=bool),
            'candidate_source': LaunchConfiguration('g2_candidate_source'),
            'global_search_engine': LaunchConfiguration('g2_global_search_engine'),
            'bbs3d_top_k': ParameterValue(
                LaunchConfiguration('g2_bbs3d_top_k'), value_type=int),
            'bbs3d_timeout_sec': ParameterValue(
                LaunchConfiguration('g2_bbs3d_timeout_sec'), value_type=float),
            'bbs3d_num_threads': ParameterValue(
                LaunchConfiguration('g2_bbs3d_num_threads'), value_type=int),
            'bbs3d_min_level_res_m': ParameterValue(
                LaunchConfiguration('g2_bbs3d_min_level_res_m'), value_type=float),
            'reference_csv': LaunchConfiguration('g2_reference_csv'),
            'route_time_radius_sec': ParameterValue(
                LaunchConfiguration('g2_route_time_radius_sec'), value_type=float),
            'route_min_spacing_m': ParameterValue(
                LaunchConfiguration('g2_route_min_spacing_m'), value_type=float),
            'route_max_poses': ParameterValue(
                LaunchConfiguration('g2_route_max_poses'), value_type=int),
            'route_yaw_offsets_deg': LaunchConfiguration('g2_route_yaw_offsets_deg'),
            'route_lateral_offsets_m': LaunchConfiguration('g2_route_lateral_offsets_m'),
            'route_longitudinal_offsets_m': LaunchConfiguration(
                'g2_route_longitudinal_offsets_m'),
            'use_sim_time': use_sim_time,
        }])

    # 3. G3 guarded automatic reinitialization supervisor (opt-in, guarded).
    supervisor = Node(
        package='lidar_localization_ros2',
        executable='reinitialization_supervisor_node.py',
        name='reinitialization_supervisor_node',
        output='screen',
        parameters=[{
            'query_service': '/global_localization_node/query',
            'alignment_status_topic': '/alignment_status',
            'initialpose_topic': '/initialpose',
            'global_frame_id': global_frame_id,
            'odom_frame_id': odom_frame_id,
            'min_candidate_score': ParameterValue(
                supervisor_min_candidate_score, value_type=float),
            'max_attempts': ParameterValue(supervisor_max_attempts, value_type=int),
            'query_timeout_sec': ParameterValue(
                supervisor_query_timeout_sec, value_type=float),
            'settle_timeout_sec': ParameterValue(
                supervisor_settle_timeout_sec, value_type=float),
            'recovery_confirmation_samples': ParameterValue(
                supervisor_recovery_confirmation_samples, value_type=int),
            'recovery_fitness_threshold': ParameterValue(
                LaunchConfiguration('supervisor_recovery_fitness_threshold'),
                value_type=float),
            'max_walk_candidates': ParameterValue(
                supervisor_max_walk_candidates, value_type=int),
            'max_walk_answer_age_sec': ParameterValue(
                LaunchConfiguration('supervisor_max_walk_answer_age_sec'),
                value_type=float),
            'seed_refined_pose': ParameterValue(
                LaunchConfiguration('supervisor_seed_refined_pose'),
                value_type=bool),
            'near_answer_max_fitness': ParameterValue(
                LaunchConfiguration('supervisor_near_answer_max_fitness'),
                value_type=float),
            'confirm_cross_check': ParameterValue(
                supervisor_confirm_cross_check, value_type=bool),
            'cross_check_mismatch_m': ParameterValue(
                supervisor_cross_check_mismatch_m, value_type=float),
            'cross_check_ambiguous_retries': ParameterValue(
                LaunchConfiguration('supervisor_cross_check_ambiguous_retries'),
                value_type=int),
            'light_cross_check': ParameterValue(
                LaunchConfiguration('supervisor_light_cross_check'), value_type=bool),
            'twist_topic': twist_topic,
            'standdown_rearm_sec': ParameterValue(
                LaunchConfiguration('supervisor_standdown_rearm_sec'), value_type=float),
            'enable_bbs_shadow_motion_gate': ParameterValue(
                supervisor_enable_bbs_shadow_motion_gate, value_type=bool),
            'bbs_shadow_required_samples': ParameterValue(
                supervisor_bbs_shadow_required_samples, value_type=int),
            'bbs_shadow_max_translation_mismatch_m': ParameterValue(
                supervisor_bbs_shadow_max_translation_mismatch_m, value_type=float),
            'bbs_shadow_max_yaw_mismatch_deg': ParameterValue(
                supervisor_bbs_shadow_max_yaw_mismatch_deg, value_type=float),
            'bbs_shadow_bridge_stamp_tolerance_sec': ParameterValue(
                supervisor_bbs_shadow_bridge_stamp_tolerance_sec, value_type=float),
            'enable_seed_motion_compensation': ParameterValue(
                supervisor_enable_seed_motion, value_type=bool),
            'max_seed_speed_mps': ParameterValue(
                supervisor_max_seed_speed_mps, value_type=float),
            'max_seed_latency_sec': ParameterValue(
                supervisor_max_seed_latency_sec, value_type=float),
            'seed_velocity_max_age_sec': ParameterValue(
                supervisor_seed_velocity_max_age_sec, value_type=float),
            'seed_motion_wall_fallback': ParameterValue(
                supervisor_seed_motion_wall_fallback, value_type=bool),
            'reset_default_z_m': ParameterValue(
                supervisor_reset_default_z_m, value_type=float),
            'prefer_reset_default_z_m': ParameterValue(
                supervisor_prefer_reset_default_z_m, value_type=bool),
            'seed_motion_skip_registration_fitness_threshold': ParameterValue(
                supervisor_seed_motion_skip_registration_fitness_threshold,
                value_type=float),
            'use_odom_bridge_candidate': ParameterValue(
                supervisor_use_odom_bridge_candidate, value_type=bool),
            'odom_bridge_max_attempts': ParameterValue(
                supervisor_odom_bridge_max_attempts, value_type=int),
            'odom_bridge_max_age_sec': ParameterValue(
                supervisor_odom_bridge_max_age_sec, value_type=float),
            'odom_bridge_position_std_m': ParameterValue(
                supervisor_odom_bridge_position_std_m, value_type=float),
            'odom_bridge_yaw_std_rad': ParameterValue(
                supervisor_odom_bridge_yaw_std_rad, value_type=float),
            'event_log_csv': supervisor_event_log_csv,
            'odometry_confirmation_mode': LaunchConfiguration(
                'supervisor_odometry_confirmation_mode'),
            'use_sim_time': use_sim_time,
        }])

    return LaunchDescription(declared + [localization, global_localization, supervisor])
