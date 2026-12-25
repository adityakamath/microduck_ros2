from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'source', default_value='teleop', choices=['teleop', 'navigation']
            ),
            Node(
                package='microduck_control',
                executable='motion_gate',
                output='screen',
                parameters=[{'source': LaunchConfiguration('source')}],
            ),
        ]
    )
