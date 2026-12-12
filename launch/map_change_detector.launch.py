"""Find where the map no longer matches the place (docs/perception.md).

Run it beside the localizer: it reads the scans on input_topic, the scan-stamped
map -> sensor TF and /alignment_status, and only uses the scans the localizer
accepted. Structure added to or removed from the place is grouped into regions,
published as markers (~/regions), voxel clouds (~/added, ~/removed), a
"map consistency" task on /diagnostics, and written to report (JSON).
"""

import shlex

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ARGUMENTS = (
    ('input_topic', '/points', 'scan topic to read (sensor_msgs/PointCloud2)'),
    ('map', '', 'the localizer\'s map (binary float32 PLY or PCD), in the map frame'),
    ('report', '', 'JSON report path, rewritten every publish period ("" for none)'),
    ('map_frame', 'map', 'the localizer\'s map frame'),
    ('sensor_frame', '', 'the sensor\'s TF frame (default: the scan\'s frame_id)'),
    ('alignment_status_topic', '/alignment_status', 'the localizer\'s alignment status'),
    ('reliable', 'false', 'true for a scan topic published reliable only'),
    ('extra_args', '', 'more options, e.g. "--min-scans 20 --min-persist-sec 30"'),
    ('use_sim_time', 'false', 'true when replaying a bag with --clock'),
)


def detector(context):
    """The detector node with the options the arguments give."""
    def value(name):
        return LaunchConfiguration(name).perform(context).strip()

    parameters = {
        'input': value('input_topic'),
        'map_path': value('map'),
        'report': value('report'),
        'map_frame': value('map_frame'),
        'sensor_frame': value('sensor_frame'),
        'alignment_status_topic': value('alignment_status_topic'),
        'reliable': value('reliable'),
        'use_sim_time': value('use_sim_time').lower() in ('true', '1', 'yes'),
    }
    return [
        Node(
            package='lidar_localization_ros2',
            executable='map_change_detector.py',
            name='map_change_detector',
            arguments=shlex.split(value('extra_args')),
            parameters=[parameters],
            output='screen',
        ),
    ]


def generate_launch_description():
    """Declare the detector's arguments."""
    return LaunchDescription([
        *[
            DeclareLaunchArgument(name, default_value=default, description=text)
            for name, default, text in ARGUMENTS
        ],
        OpaqueFunction(function=detector),
    ])
