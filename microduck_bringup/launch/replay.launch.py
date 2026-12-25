from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from microduck_bringup_node.bag import TOPICS


def generate_launch_description():
    bringup = FindPackageShare('microduck_bringup')
    environment = {'ROS_DOMAIN_ID': LaunchConfiguration('replay_domain')}
    return LaunchDescription(
        [
            DeclareLaunchArgument('bag', description='Bag directory to replay'),
            DeclareLaunchArgument(
                'replay_domain', default_value='74', description='ROS domain for offline replay'
            ),
            DeclareLaunchArgument('rviz', default_value='false'),
            ExecuteProcess(
                cmd=[
                    FindExecutable(name='ros2'),
                    'bag',
                    'play',
                    LaunchConfiguration('bag'),
                    '--clock',
                    '--topics',
                    *TOPICS,
                ],
                additional_env=environment,
                output='screen',
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                additional_env=environment,
                output='screen',
                condition=IfCondition(LaunchConfiguration('rviz')),
                parameters=[{'use_sim_time': True}],
                arguments=['-d', PathJoinSubstitution([bringup, 'rviz', 'microduck.rviz'])],
            ),
        ]
    )
