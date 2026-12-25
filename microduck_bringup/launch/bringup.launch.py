from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include(package, filename, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), 'launch', filename])
        ),
        launch_arguments=arguments.items(),
    )


def start_profile(context):
    mode = LaunchConfiguration('mode').perform(context)
    actions = [
        include(
            'microduck_bridge',
            'bridge.launch.py',
            {
                'signaller': LaunchConfiguration('signaller'),
                'peer_id': LaunchConfiguration('peer_id'),
                'motion_commands': 'false' if mode == 'observe' else 'true',
                'cmd_vel_topic': 'control/cmd_vel',
            },
        )
    ]
    if mode != 'observe':
        actions.append(include('microduck_control', 'control.launch.py', {'source': mode}))
    if mode == 'navigation':
        actions.append(
            include(
                'microduck_navigation',
                'navigation.launch.py',
                {
                    'params_file': LaunchConfiguration('nav_params'),
                    'autostart': LaunchConfiguration('nav_autostart'),
                },
            )
        )
    if mode == 'teleop':
        actions.extend(
            [
                Node(
                    package='microduck_control',
                    executable='steam_deck',
                    output='screen',
                    condition=IfCondition(LaunchConfiguration('joy')),
                    parameters=[LaunchConfiguration('joy_config')],
                    remappings=[('joy', LaunchConfiguration('joy_topic'))],
                ),
                Node(
                    package='joy_teleop',
                    executable='joy_teleop',
                    name='joy_teleop',
                    output='screen',
                    condition=IfCondition(LaunchConfiguration('joy')),
                    parameters=[LaunchConfiguration('joy_config')],
                    remappings=[('joy', 'teleop/mapped_joy')],
                ),
            ]
        )
    return actions


def generate_launch_description():
    bringup = FindPackageShare('microduck_bringup')
    return LaunchDescription(
        [
            DeclareLaunchArgument('signaller', description='Microduck WebRTC signalling URL'),
            DeclareLaunchArgument('peer_id', default_value=''),
            DeclareLaunchArgument(
                'mode', default_value='observe', choices=['observe', 'teleop', 'navigation']
            ),
            DeclareLaunchArgument('rviz', default_value='false'),
            DeclareLaunchArgument(
                'joy', default_value='true', description='Enable joy_teleop in teleop mode'
            ),
            DeclareLaunchArgument(
                'joy_topic', default_value='joy', description='Joy topic from an external driver'
            ),
            DeclareLaunchArgument('nav_autostart', default_value='true'),
            DeclareLaunchArgument(
                'joy_config',
                default_value=PathJoinSubstitution([bringup, 'config', 'joy_teleop.yaml']),
            ),
            DeclareLaunchArgument(
                'nav_params',
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare('microduck_navigation'),
                        'config',
                        'nav2.yaml',
                    ]
                ),
            ),
            OpaqueFunction(function=start_profile),
            Node(
                package='rviz2',
                executable='rviz2',
                output='screen',
                arguments=['-d', PathJoinSubstitution([bringup, 'rviz', 'microduck.rviz'])],
                condition=IfCondition(LaunchConfiguration('rviz')),
            ),
        ]
    )
