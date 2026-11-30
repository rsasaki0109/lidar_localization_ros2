"""Detect moving objects by comparing scans with the map (docs/perception.md).

Run it beside the localizer: the scans on input_topic and the localizer's map -> odom
on TF give each scan's pose in the map; moving off-map objects are published as
vision_msgs/Detection3DArray on detections_topic (in the map frame), their points on
points_topic. mode:=filter also republishes the scan without them on output_topic.
"""

import shlex

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ARGUMENTS = (
    ('input_topic', '/points', 'scan topic to read (sensor_msgs/PointCloud2)'),
    ('map', '', 'the localizer\'s map (binary float32 PLY or PCD), in the map frame'),
    ('mode', 'detect', 'detect: detections only; filter: also republish the scan'),
    ('output_topic', '/points_filtered', 'mode filter: the scan without dynamic points'),
    ('detections_topic', 'dynamic_objects', 'vision_msgs/Detection3DArray topic'),
    ('points_topic', 'dynamic_points', 'topic of the dynamic points ("" for none)'),
    ('map_frame', 'map', 'the localizer\'s map frame (the detections\' frame_id)'),
    ('odom_frame', 'odom', 'the odometry frame (map -> odom is the localizer\'s)'),
    ('sensor_frame', '', 'the sensor\'s TF frame (default: the scan\'s frame_id)'),
    ('pose_source', 'auto',
     'auto: the scan-stamped map -> sensor TF, else map -> odom * odom -> sensor '
     '(filter mode: the latter); stamped; composed'),
    ('log', '', 'per-scan CSV log (points, clusters, tracks, time)'),
    ('extra_args', '', 'more options, e.g. "--min-track-scans 8 --off-map-m 0.3"'),
    ('use_sim_time', 'false', 'true when replaying a bag with --clock'),
)


def detector(context):
    """The detector node with the options the arguments give."""
    def value(name):
        return LaunchConfiguration(name).perform(context).strip()

    parameters = {
        'input': value('input_topic'),
        'map_path': value('map'),
        'mode': value('mode'),
        'output': value('output_topic') if value('mode') == 'filter' else '',
        'detections_topic': value('detections_topic'),
        'points_topic': value('points_topic'),
        'map_frame': value('map_frame'),
        'odom_frame': value('odom_frame'),
        'sensor_frame': value('sensor_frame'),
        'pose_source': value('pose_source'),
        'log': value('log'),
        'use_sim_time': value('use_sim_time').lower() in ('true', '1', 'yes'),
    }
    return [
        Node(
            package='lidar_localization_ros2',
            executable='map_diff_object_detector.py',
            name='map_diff_object_detector',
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
