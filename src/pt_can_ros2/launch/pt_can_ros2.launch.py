from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pt_can_ros2',
            executable='pt_can_ros2_node',
            name='pt_can_ros2_node',
            output='screen',
            parameters=[{
                'pt_odom_enable': True,
                'pt_log_display': True,
                'pt_original_display': False,
                'pt_skip_find': True,
            }],
            remappings=[
                # pub: old, new
                ('/pt/frame_info',                   '/pt/frame_info'),
                ('/pt/drive_front_left_error_info',  '/pt/drive_front_left_error_info'),
                ('/pt/drive_front_right_error_info', '/pt/drive_front_right_error_info'),
                ('/pt/drive_rear_left_error_info',   '/pt/drive_rear_left_error_info'),
                ('/pt/drive_rear_right_error_info',  '/pt/drive_rear_right_error_info'),
                ('/pt/auto_charge_info',             '/pt/auto_charge_info'),
                ('/pt/battery_info',                 '/pt/battery_info'),
                ('/pt/date_info',                    '/pt/date_info'),
                ('/pt/parameter_info',               '/pt/parameter_info'),
                ('/pt/state_info',                   '/pt/state_info'),
                ('/pt/velocity_info',                '/pt/velocity_info'),
                ('/pt/hardware_version_info',        '/pt/hardware_version_info'),
                ('/pt/remote_control_info',          '/pt/remote_control_info'),
                ('/pt/software_version_info',        '/pt/software_version_info'),
                ('/pt/current_info',                 '/pt/current_info'),
                ('/pt/speed_info',                   '/pt/speed_info'),
                ('/pt/odom_info',                    '/pt/odom_info'),

                # sub: old, new
                ('/pt/velocity_ctrl',    '/pt/velocity_ctrl'),
                ('/pt/speed_ctrl',       '/pt/speed_ctrl'),
                ('/pt/lamp_ctrl',        '/pt/lamp_ctrl'),
                ('/pt/stop_ctrl',        '/pt/stop_ctrl'),
                ('/pt/collision_clean',  '/pt/collision_clean'),
                ('/pt/fault_clean',      '/pt/fault_clean'),
                ('/pt/auto_charge_ctrl', '/pt/auto_charge_ctrl'),
                ('/pt/odom_clean',       '/pt/odom_clean'),
            ]
        )
    ])