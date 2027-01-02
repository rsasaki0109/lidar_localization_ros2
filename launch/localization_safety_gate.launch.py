"""Stop the robot when localization fails (docs/runtime.md).

Put the gate between the velocity source and the base: it forwards cmd_vel_in to
cmd_vel_out while the localizer's runtime watchdog on /diagnostics is healthy and
publishes zero velocity otherwise (also when the watchdog went silent, and before
it was first heard). ~/allowed (std_msgs/Bool) says which; ~/reset clears a
latched stop.

  ros2 launch lidar_localization_ros2 localization_safety_gate.launch.py \\
    cmd_vel_in:=/cmd_vel_nav cmd_vel_out:=/cmd_vel
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ARGUMENTS = (
    ('cmd_vel_in', '/cmd_vel_nav', 'velocity commands to gate (from Nav2 or a teleop)'),
    ('cmd_vel_out', '/cmd_vel', 'gated velocity commands, to the robot base'),
    ('stamped', 'false', 'true for geometry_msgs/TwistStamped (Nav2 enable_stamped_cmd_vel)'),
    ('stop_tasks', 'localization, cloud input, processing, time',
     'watchdog tasks that stop the robot'),
    ('stop_level', '2', 'level that stops: 2 ERROR (1 would stop on WARN too)'),
    ('health_timeout_sec', '3.0', 'no watchdog status this long stops the robot'),
    ('resume_hold_sec', '2.0', 'healthy this long before commands pass again'),
    ('latch', 'false', 'true: stay stopped after a fault until ~/reset is called'),
    ('warn_speed_scale', '1.0', 'speed factor while a stop task is at WARN'),
    ('localizer_name', 'lidar_localization',
     'the localizer\'s node name, without namespace ("" = any node)'),
    ('health_topic', '/diagnostics', 'the localizer\'s health_diagnostics_topic'),
    ('stop_until_localized', 'true',
     'stop until scans matched the map once since the localizer started'),
    ('stop_on_unverified_reset', 'true',
     'stop while the reinitialization supervisor reports a reset it has not verified'),
    ('hold_until_reset_verified', 'false',
     'true: also stop when that report is missing or old (no supervisor running)'),
    ('supervisor_name', 'reinitialization_supervisor_node',
     'the supervisor\'s node name, without namespace ("" = any node)'),
    ('use_sim_time', 'false', 'true when replaying a bag with --clock'),
)


def gate(context):
    """The gate node with the values the arguments give."""
    def value(name):
        return LaunchConfiguration(name).perform(context).strip()

    def flag(name):
        return value(name).lower() in ('true', '1', 'yes')

    parameters = {
        'cmd_vel_in': value('cmd_vel_in'),
        'cmd_vel_out': value('cmd_vel_out'),
        'stamped': flag('stamped'),
        'stop_tasks': value('stop_tasks'),
        'stop_level': int(value('stop_level')),
        'health_timeout_sec': float(value('health_timeout_sec')),
        'resume_hold_sec': float(value('resume_hold_sec')),
        'latch': flag('latch'),
        'warn_speed_scale': float(value('warn_speed_scale')),
        'localizer_name': value('localizer_name'),
        'health_topic': value('health_topic'),
        'stop_until_localized': flag('stop_until_localized'),
        'stop_on_unverified_reset': flag('stop_on_unverified_reset'),
        'hold_until_reset_verified': flag('hold_until_reset_verified'),
        'supervisor_name': value('supervisor_name'),
        'use_sim_time': flag('use_sim_time'),
    }
    return [
        Node(
            package='lidar_localization_ros2',
            executable='localization_safety_gate.py',
            name='localization_safety_gate',
            parameters=[parameters],
            output='screen',
        ),
    ]


def generate_launch_description():
    """Declare the gate's arguments."""
    return LaunchDescription([
        *[
            DeclareLaunchArgument(name, default_value=default, description=text)
            for name, default, text in ARGUMENTS
        ],
        OpaqueFunction(function=gate),
    ])
