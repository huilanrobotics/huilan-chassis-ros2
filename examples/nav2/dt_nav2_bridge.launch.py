"""
HUILAN DT-Series ROS 2 Humble -> Standard Nav2 Topic Remap Launch File.

Remaps `/dt/velocity_ctrl` -> `/cmd_vel`, `/dt/odom_info` -> `/odom`, and
`/dt/battery_state` -> `/battery_state` so Nav2 (`controller_server` /
`nav2_collision_monitor`) connects without editing C++ driver source.

Usage:
  ros2 launch /path/to/dt_nav2_bridge.launch.py drive_type:=SDFZ
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    drive_type = LaunchConfiguration('drive_type')
    odom_enable = LaunchConfiguration('odom_enable')

    return LaunchDescription([
        DeclareLaunchArgument(
            'drive_type',
            default_value='SDFZ',
            description='Motor driver type: SDFZ (default) or HLS'
        ),
        DeclareLaunchArgument(
            'odom_enable',
            default_value='true',
            description='Enable integrated wheel odometry publishing on /odom'
        ),
        Node(
            package='dt_can_ros2',
            executable='dt_can_ros2_node',
            name='dt_can_ros2_node',
            output='screen',
            parameters=[{
                'dt_odom_enable': odom_enable,
                'dt_drive_type': drive_type,
                'dt_log_display': True,
                'dt_original_display': False,
                'dt_skip_find': True,
            }],
            remappings=[
                # Standard Nav2 / REP-105 topics
                ('/dt/velocity_ctrl', '/cmd_vel'),
                ('/dt/odom_info', '/odom'),
                ('/dt/battery_state', '/battery_state'),
            ],
        ),
    ])
