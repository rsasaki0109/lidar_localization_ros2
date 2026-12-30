"""Inject synthetic people and vehicles into a replayed cloud (docs/dynamic_obstacles.md).

Play the bag with the cloud remapped to INPUT (e.g. --remap /points:=/points_raw);
this republishes it with the obstacles on OUTPUT. Without gt:=, the obstacles are
placed from the sensor's pose in reference_frame (TF, e.g. odom from the odometry).
"""

import shlex

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ARGUMENTS = (
    ('input_topic', '/points_raw', 'cloud topic to read (the bag remapped)'),
    ('output_topic', '/points', 'cloud topic to publish, with the obstacles'),
    ('scenario', 'pedestrians',
     'pedestrians, traffic, crowd, crossing, alongside, startup or parked (gt only)'),
    ('people', '60', 'pedestrians: how many people walk around'),
    ('people_motion', 'stepped',
     'pedestrians: stepped (as in the benchmarks) or smooth (natural turns)'),
    ('sensor', 'mid360', 'scan pattern preset; see dynamic_obstacles.py --help'),
    ('reference_frame', 'odom', 'TF frame of the reference pose (ignored with gt)'),
    ('gt', '', 'TUM trajectory of the sensor; when set, used instead of TF'),
    ('seed', '0', 'the same seed and input give the same obstacles'),
    ('sensor_height', 'auto', 'sensor height over the ground, m'),
    ('map', '', 'map in the reference frame: keep obstacles out of walls'),
    ('log', '', 'per-scan CSV log (obstacle share, time)'),
    ('extra_args', '', 'more dynamic_obstacles.py options, e.g. "--fraction 0.2"'),
    ('use_sim_time', 'true', 'true when replaying a bag with --clock'),
)


def injector(context):
    """The injector node with the options the arguments give."""
    def value(name):
        return LaunchConfiguration(name).perform(context).strip()

    args = [
        '--input', value('input_topic'),
        '--output', value('output_topic'),
        '--scenario', value('scenario'),
        '--people', value('people'),
        '--people-motion', value('people_motion'),
        '--sensor', value('sensor'),
        '--seed', value('seed'),
        '--sensor-height', value('sensor_height'),
    ]
    if value('gt'):
        args += ['--gt', value('gt')]
    else:
        args += ['--reference-frame', value('reference_frame')]
    for name in ('map', 'log'):
        if value(name):
            args += [f'--{name}', value(name)]
    args += shlex.split(value('extra_args'))
    return [
        Node(
            package='lidar_localization_ros2',
            executable='dynamic_obstacles.py',
            name='dynamic_obstacles',
            arguments=args,
            parameters=[{
                'use_sim_time': value('use_sim_time').lower() in ('true', '1', 'yes'),
            }],
            output='screen',
        ),
    ]


def generate_launch_description():
    """Declare the injector's arguments."""
    return LaunchDescription([
        *[
            DeclareLaunchArgument(name, default_value=default, description=text)
            for name, default, text in ARGUMENTS
        ],
        OpaqueFunction(function=injector),
    ])
