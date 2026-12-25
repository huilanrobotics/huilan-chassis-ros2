from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='mt_can_ros2',
            executable='mt_can_ros2_node',
            name='mt_can_ros2_node',
            output='screen',
            parameters=[{
                'mt_log_display': True,
                'mt_original_display': False,
                'mt_skip_find': True,
            }],
            remappings=[
                # pub: old, new
                ('/mt/frame_info',                '/mt/frame_info'),
                ('/mt/drive_steering_error_info', '/mt/drive_steering_error_info'),
                ('/mt/drive_left_error_info',     '/mt/drive_left_error_info'),
                ('/mt/drive_right_error_info',    '/mt/drive_right_error_info'),
                ('/mt/current_info',              '/mt/current_info'),
                ('/mt/speed_info',                '/mt/speed_info'),
                ('/mt/battery_info',              '/mt/battery_info'),
                ('/mt/state_info',                '/mt/state_info'),
                ('/mt/velocity_info',             '/mt/velocity_info'),
                ('/mt/remote_control_info',       '/mt/remote_control_info'),

                # sub: old, new
                ('/mt/velocity_ctrl',   '/mt/velocity_ctrl'),
                ('/mt/lamp_ctrl',       '/mt/lamp_ctrl'),
                ('/mt/stop_ctrl',       '/mt/stop_ctrl'),
                ('/mt/collision_clean', '/mt/collision_clean'),
                ('/mt/fault_clean',     '/mt/fault_clean'),
            ]
        )
    ])