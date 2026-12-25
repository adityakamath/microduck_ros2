from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('signaller', description='Microduck WebRTC signalling URL'),
            DeclareLaunchArgument(
                'motion_commands',
                default_value='false',
                description='Forward stamped planar cmd_vel messages over WebRTC',
            ),
            DeclareLaunchArgument('cmd_vel_topic', default_value='cmd_vel'),
            DeclareLaunchArgument(
                'peer_id', default_value='', description='Select a particular producer'
            ),
            DeclareLaunchArgument(
                'robot_description',
                default_value='true',
                description='Start robot_state_publisher with microduck_description',
            ),
            Node(
                package='microduck_bridge',
                executable='microduck_bridge',
                output='screen',
                remappings=[('cmd_vel', LaunchConfiguration('cmd_vel_topic'))],
                parameters=[
                    {
                        'signaller': ParameterValue(
                            LaunchConfiguration('signaller'), value_type=str
                        ),
                        'peer_id': ParameterValue(LaunchConfiguration('peer_id'), value_type=str),
                        'motion_commands': ParameterValue(
                            LaunchConfiguration('motion_commands'), value_type=bool
                        ),
                    }
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare('microduck_description'),
                            'launch',
                            'urdf.launch.py',
                        ]
                    )
                ),
                condition=IfCondition(LaunchConfiguration('robot_description')),
            ),
        ]
    )
