from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('calibration_dry_run', default_value='true'),
        Node(
            package='hexapod_locomotion',
            executable='servo_driver',
            name='servo_driver',
            output='screen',
            parameters=[{
                'dry_run': True,
                'apply_offsets': False
            }]
        ),
        Node(
            package='hexapod_locomotion',
            executable='calibration',
            name='calibration',
            output='screen',
            parameters=[{'dry_run': LaunchConfiguration('calibration_dry_run')}]
        ),
    ])
