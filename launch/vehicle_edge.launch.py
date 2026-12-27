"""The settings for a road vehicle on a small computer, in one launch (docs/edge_vehicle.md).

localization_safety_stack.launch.py with automatic reinitialization, param/vehicle_edge.yaml
for the localizer and the matching settings of G2, the supervisor and the safety gate.
None of these are defaults elsewhere.

  ros2 launch lidar_localization_ros2 vehicle_edge.launch.py \\
    map_path:=/path/to/map.pcd occupancy_yaml:=/path/to/occupancy.yaml \\
    cloud_topic:=/points twist_topic:=/twist \\
    cmd_vel_in:=/cmd_vel_nav cmd_vel_out:=/cmd_vel

Every argument of the included launch files can be given too and wins over SETTINGS.
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import OpaqueFunction, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml

# Arguments of the included launch files whose defaults differ here.
SETTINGS = {
    'auto_reinit': 'true',
    # The recovery launch turns these on whatever the parameter file says.
    'use_imu_preintegration': 'false',
    'use_continuous_time_deskew': 'false',
    # G2: search faster, also near the last trusted pose, and register on slopes.
    'g2_bbs_num_threads': '4',
    'g2_near_search_radius_m': '150.0',
    'g2_near_search_retry_radius_m': '40.0',
    # Finds more places than 10 deg; costs some seconds where 10 deg finds them too.
    'g2_angular_resolution_deg': '5.0',
    'g2_ndt_num_threads': '4',
    'g2_registration_seed_slope': 'true',
    'g2_registration_restarts': 'true',
    # Above cars and people; the occupancy grid needs the same band (docs/edge_vehicle.md).
    'g2_z_min_m': '2.0',
    # base_link on the ground; else its height above the ground.
    'g2_registration_sensor_height_m': '0.0',
    'supervisor_max_walk_answer_age_sec': '25.0',
    'supervisor_cross_check_ambiguous_retries': '3',
    'supervisor_light_cross_check': 'true',
    'supervisor_seed_refined_pose': 'true',
    'supervisor_standdown_rearm_sec': '5.0',
    # Stand until the supervisor has checked its reset.
    'hold_until_reset_verified': 'true',
}


def localizer_file(context):
    """The localizer's file with the arguments given; G2 gets its map and scan range."""
    source = LaunchConfiguration('localization_param_dir').perform(context)
    with open(source, encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    parameters = config['/**']['ros__parameters']
    map_path = LaunchConfiguration('map_path').perform(context) or parameters['map_path']
    max_range = float(LaunchConfiguration('scan_max_range').perform(context)
                      or parameters['scan_max_range'])
    reliable = LaunchConfiguration('cloud_reliable').perform(context).lower() in ('true', '1')
    parameters['map_path'] = map_path
    parameters['scan_max_range'] = max_range
    if reliable:
        topic = LaunchConfiguration('cloud_topic').perform(context)
        parameters[f"qos_overrides./{topic.lstrip('/')}.subscription.reliability"] = 'reliable'
        # Foxy has no QoS overrides.
        parameters['cloud_reliable_qos'] = os.environ.get('ROS_DISTRO') == 'foxy'
    fd, path = tempfile.mkstemp(prefix='vehicle_edge_', suffix='.yaml')
    with os.fdopen(fd, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(config, stream)
    return [SetLaunchConfiguration('localization_param_dir', path),
            SetLaunchConfiguration('map_path', map_path),
            *[SetLaunchConfiguration(name, str(max_range))
              for name in ('g2_max_range_m', 'g2_ndt_scan_max_range')
              if name not in context.launch_configurations]]


def generate_launch_description():
    """The safety stack with the settings above."""
    share = get_package_share_directory('lidar_localization_ros2')
    return LaunchDescription([
        DeclareLaunchArgument(
            'localization_param_dir',
            default_value=os.path.join(share, 'param', 'vehicle_edge.yaml'),
            description='parameter file of the localizer'),
        DeclareLaunchArgument(
            'map_path', default_value='',
            description='map for the localizer and G2 (default: map_path of the parameter file)'),
        DeclareLaunchArgument(
            'scan_max_range', default_value='',
            description='use only points within this range (m), in the localizer and in G2: '
                        'less than how far from the road the map reaches (default: '
                        'scan_max_range of the parameter file)'),
        DeclareLaunchArgument(
            'cloud_topic', default_value='/velodyne_points', description='LiDAR points'),
        DeclareLaunchArgument(
            'cloud_reliable', default_value='false',
            description='receive the points reliably, so that large clouds are not lost; '
                        'only if the driver publishes them reliably, else none arrive'),
        *[DeclareLaunchArgument(name, default_value=value) for name, value in SETTINGS.items()],
        OpaqueFunction(function=localizer_file),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'localization_safety_stack.launch.py'))),
    ])
