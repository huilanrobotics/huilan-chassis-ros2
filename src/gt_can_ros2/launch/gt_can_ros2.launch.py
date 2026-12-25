from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='gt_can_ros2',
            executable='gt_can_ros2_node',
            name='gt_can_ros2_node',
            output='screen',
            parameters=[{
                'gt_odom_enable': True,
                'gt_log_display': True,
                'gt_original_display': False,
                'gt_skip_find': True,
            }],
            remappings=[
                # pub: old, new
                ('/gt/frame_info',             '/gt/frame_info'),
                ('/gt/drive_left_error_info',  '/gt/drive_left_error_info'),
                ('/gt/drive_right_error_info', '/gt/drive_right_error_info'),
                ('/gt/auto_charge_info',       '/gt/auto_charge_info'),
                ('/gt/battery_info',           '/gt/battery_info'),
                ('/gt/date_info',              '/gt/date_info'),
                ('/gt/parameter_info',         '/gt/parameter_info'),
                ('/gt/state_info',             '/gt/state_info'),
                ('/gt/velocity_info',          '/gt/velocity_info'),
                ('/gt/hardware_version_info',  '/gt/hardware_version_info'),
                ('/gt/remote_control_info',    '/gt/remote_control_info'),
                ('/gt/software_version_info',  '/gt/software_version_info'),
                ('/gt/current_info',           '/gt/current_info'),
                ('/gt/speed_info',             '/gt/speed_info'),
                ('/gt/odom_info',              '/gt/odom_info'),

                # sub: old, new
                ('/gt/velocity_ctrl',    '/gt/velocity_ctrl'),
                ('/gt/speed_ctrl',       '/gt/speed_ctrl'),
                ('/gt/lamp_ctrl',        '/gt/lamp_ctrl'),
                ('/gt/stop_ctrl',        '/gt/stop_ctrl'),
                ('/gt/collision_clean',  '/gt/collision_clean'),
                ('/gt/fault_clean',      '/gt/fault_clean'),
                ('/gt/auto_charge_ctrl', '/gt/auto_charge_ctrl'),
                ('/gt/odom_clean',       '/gt/odom_clean'),
            ]
        )
    ])