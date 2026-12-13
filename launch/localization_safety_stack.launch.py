"""The localizer with its safety pieces in one launch (docs/runtime.md).

Starts, in one go:

1. the localizer (lidar_localization.launch.py), whose runtime watchdog reports on
   /diagnostics;
2. the safety gate (localization_safety_gate.launch.py), which forwards cmd_vel_in
   to cmd_vel_out only while that watchdog is healthy;
3. with auto_reinit:=true, the automatic reinitialization instead of the plain
   localizer: global_localization_recovery.launch.py, i.e. the localizer, the G2
   global localization node and the supervisor, which holds while the watchdog
   reports an input fault. It needs occupancy_yaml (or g2_global_search_engine:=bbs3d
   with map_path).

Every argument of the included launch files can be given here too (they share the
launch configuration), e.g.

  ros2 launch lidar_localization_ros2 localization_safety_stack.launch.py \\
    localization_param_dir:=/path/to/localization.yaml \\
    cmd_vel_in:=/cmd_vel_nav cmd_vel_out:=/cmd_vel latch:=true

  ros2 launch lidar_localization_ros2 localization_safety_stack.launch.py \\
    auto_reinit:=true occupancy_yaml:=/path/to/occupancy.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """The localizer (or the recovery stack) and the safety gate."""
    launch_dir = os.path.join(get_package_share_directory('lidar_localization_ros2'), 'launch')

    def include(name, **kwargs):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name)), **kwargs)

    auto_reinit = LaunchConfiguration('auto_reinit')
    return LaunchDescription([
        DeclareLaunchArgument(
            'auto_reinit', default_value='false',
            description='true: also run G2 and the reinitialization supervisor '
                        '(global_localization_recovery.launch.py; needs occupancy_yaml)'),
        DeclareLaunchArgument(
            'start_gate', default_value='true',
            description='false: no safety gate (the watchdog still reports on /diagnostics)'),
        include('lidar_localization.launch.py', condition=UnlessCondition(auto_reinit)),
        include('global_localization_recovery.launch.py', condition=IfCondition(auto_reinit)),
        include(
            'localization_safety_gate.launch.py',
            condition=IfCondition(LaunchConfiguration('start_gate'))),
    ])
