"""Connect the standard bringup to an independently running Microduck simulator."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'signaller',
                default_value='ws://127.0.0.1:8443',
                description="WebRTC signalling URL of the simulated duck's mediad",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare('microduck_bringup'),
                            'launch',
                            'bringup.launch.py',
                        ]
                    )
                ),
                launch_arguments={'signaller': LaunchConfiguration('signaller')}.items(),
            ),
        ]
    )
