from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from microduck_bringup_node.bag import TOPICS


def generate_launch_description():
    qos = PathJoinSubstitution([FindPackageShare('microduck_bringup'), 'config', 'bag_qos.yaml'])
    return LaunchDescription(
        [
            DeclareLaunchArgument('output', description='New directory for the recording'),
            ExecuteProcess(
                cmd=[
                    FindExecutable(name='ros2'),
                    'bag',
                    'record',
                    '-o',
                    LaunchConfiguration('output'),
                    '--qos-profile-overrides-path',
                    qos,
                    '--topics',
                    *TOPICS,
                ],
                output='screen',
            ),
        ]
    )
