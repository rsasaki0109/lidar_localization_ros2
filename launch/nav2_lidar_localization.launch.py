import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from launch_param_overrides import resolve_parameter_overrides  # noqa: E402

# Node parameters that a launch argument overrides only when it is set.
# Empty arguments keep the parameter YAML value, or the fallback below.
# enable_map_odom_tf and use_imu_preintegration have a launch default and
# always override the YAML.
PARAMETER_OVERRIDES = {
    'use_sim_time': (bool, False),
    'map_path': (str, '/map/map.pcd'),
    'global_frame_id': (str, 'map'),
    'odom_frame_id': (str, 'odom'),
    'base_frame_id': (str, 'base_link'),
    'enable_map_odom_tf': (bool, True),
    'use_imu_preintegration': (bool, False),
    'imu_preintegration_use_base_frame_transform': (bool, False),
    'use_continuous_time_deskew': (bool, True),
    'continuous_time_deskew_reference_time_sec': (float, 0.0),
}


def generate_launch_description():
    """Launch lidar_localization configured for Nav2 integration.

    Key differences from standard launch:
    - enable_map_odom_tf: true (publishes map→odom TF for Nav2)
    - Requires an odometry source publishing odom→base_link TF
    - Covariance populated from fitness score
    - Defaults to nav2_ndt_urban.yaml, which expects a twist topic and /initialpose
    """

    ld = LaunchDescription()

    # Arguments
    default_localization_param_dir = os.path.join(
        get_package_share_directory('lidar_localization_ros2'),
        'param', 'nav2_ndt_urban.yaml')
    localization_param_dir = LaunchConfiguration(
        'localization_param_dir',
        default=default_localization_param_dir)

    base_frame_id = LaunchConfiguration('resolved_base_frame_id')
    cloud_topic = LaunchConfiguration('cloud_topic', default='/velodyne_points')
    twist_topic = LaunchConfiguration('twist_topic', default='/twist')
    imu_topic = LaunchConfiguration('imu_topic', default='/imu/data')
    publish_lidar_tf = LaunchConfiguration('publish_lidar_tf', default='true')
    lidar_frame_id = LaunchConfiguration('lidar_frame_id', default='velodyne')
    lidar_tf_x = LaunchConfiguration('lidar_tf_x', default='0.0')
    lidar_tf_y = LaunchConfiguration('lidar_tf_y', default='0.0')
    lidar_tf_z = LaunchConfiguration('lidar_tf_z', default='0.0')
    lidar_tf_roll = LaunchConfiguration('lidar_tf_roll', default='0.0')
    lidar_tf_pitch = LaunchConfiguration('lidar_tf_pitch', default='0.0')
    lidar_tf_yaw = LaunchConfiguration('lidar_tf_yaw', default='0.0')
    publish_imu_tf = LaunchConfiguration('publish_imu_tf', default='true')
    imu_frame_id = LaunchConfiguration('imu_frame_id', default='imu_link')
    imu_tf_x = LaunchConfiguration('imu_tf_x', default='0.0')
    imu_tf_y = LaunchConfiguration('imu_tf_y', default='0.0')
    imu_tf_z = LaunchConfiguration('imu_tf_z', default='0.0')
    imu_tf_roll = LaunchConfiguration('imu_tf_roll', default='0.0')
    imu_tf_pitch = LaunchConfiguration('imu_tf_pitch', default='0.0')
    imu_tf_yaw = LaunchConfiguration('imu_tf_yaw', default='0.0')

    ld.add_action(DeclareLaunchArgument('localization_param_dir', default_value=default_localization_param_dir))
    ld.add_action(DeclareLaunchArgument(
        'map_path', default_value='',
        description='Empty keeps the parameter YAML value (fallback: /map/map.pcd).'))
    ld.add_action(DeclareLaunchArgument(
        'global_frame_id', default_value='',
        description='Empty keeps the parameter YAML value (fallback: map).'))
    ld.add_action(DeclareLaunchArgument(
        'odom_frame_id', default_value='',
        description='Empty keeps the parameter YAML value (fallback: odom).'))
    ld.add_action(DeclareLaunchArgument(
        'base_frame_id', default_value='',
        description='Empty keeps the parameter YAML value (fallback: base_link).'))
    ld.add_action(DeclareLaunchArgument(
        'use_sim_time', default_value='',
        description='Empty keeps the parameter YAML value (fallback: false).'))
    ld.add_action(DeclareLaunchArgument(
        'enable_map_odom_tf', default_value='true',
        description='Nav2 needs map -> odom: overrides the parameter YAML.'))
    ld.add_action(DeclareLaunchArgument('cloud_topic', default_value='/velodyne_points'))
    ld.add_action(DeclareLaunchArgument('twist_topic', default_value='/twist'))
    ld.add_action(DeclareLaunchArgument('imu_topic', default_value='/imu/data'))
    ld.add_action(DeclareLaunchArgument('publish_lidar_tf', default_value='true'))
    ld.add_action(DeclareLaunchArgument('lidar_frame_id', default_value='velodyne'))
    ld.add_action(DeclareLaunchArgument('lidar_tf_x', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('lidar_tf_y', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('lidar_tf_z', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('lidar_tf_roll', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('lidar_tf_pitch', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('lidar_tf_yaw', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('publish_imu_tf', default_value='true'))
    ld.add_action(DeclareLaunchArgument('imu_frame_id', default_value='imu_link'))
    ld.add_action(DeclareLaunchArgument('imu_tf_x', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('imu_tf_y', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('imu_tf_z', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('imu_tf_roll', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('imu_tf_pitch', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('imu_tf_yaw', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument(
        'use_imu_preintegration', default_value='false',
        description='Overrides the parameter YAML; pass true to use the IMU.'))
    ld.add_action(DeclareLaunchArgument(
        'imu_preintegration_use_base_frame_transform', default_value='',
        description='Empty keeps the parameter YAML value (fallback: false).'))
    ld.add_action(DeclareLaunchArgument(
        'use_continuous_time_deskew', default_value='',
        description='Deskew scans when point timing and motion data are ready; '
                    'otherwise keep the input scan unchanged.'
                    ' Empty keeps the parameter YAML value (fallback: true).'))
    ld.add_action(DeclareLaunchArgument(
        'continuous_time_deskew_reference_time_sec', default_value='',
        description='Empty keeps the parameter YAML value (fallback: 0.0).'))
    ld.add_action(resolve_parameter_overrides(
        'localization_param_dir', 'lidar_localization', PARAMETER_OVERRIDES))

    # Static TF: base_link → velodyne (adjust per robot)
    lidar_tf = Node(
        name='lidar_tf',
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--x', lidar_tf_x, '--y', lidar_tf_y, '--z', lidar_tf_z,
                   '--roll', lidar_tf_roll, '--pitch', lidar_tf_pitch, '--yaw', lidar_tf_yaw,
                   '--frame-id', base_frame_id, '--child-frame-id', lidar_frame_id],
        condition=IfCondition(publish_lidar_tf))

    # Static TF: base_link → imu_link (adjust per robot)
    imu_tf = Node(
        name='imu_tf',
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--x', imu_tf_x, '--y', imu_tf_y, '--z', imu_tf_z,
                   '--roll', imu_tf_roll, '--pitch', imu_tf_pitch, '--yaw', imu_tf_yaw,
                   '--frame-id', base_frame_id, '--child-frame-id', imu_frame_id],
        condition=IfCondition(publish_imu_tf))

    # Localization lifecycle node
    lidar_localization = Node(
        name='lidar_localization',
        namespace='',
        package='lidar_localization_ros2',
        executable='lidar_localization_node',
        parameters=[localization_param_dir,
                    LaunchConfiguration('lidar_localization_override_file')],
        remappings=[
            ('/cloud', cloud_topic),
            ('/twist', twist_topic),
            ('/imu', imu_topic),
            ('/pcl_pose', '/localization/pose_with_covariance'),
        ],
        output='screen')

    startup = Node(
        package='lidar_localization_ros2',
        executable='start_lifecycle_node.py',
        arguments=['lidar_localization'],
        output='screen')

    ld.add_action(lidar_localization)
    ld.add_action(lidar_tf)
    ld.add_action(imu_tf)
    ld.add_action(startup)

    return ld
