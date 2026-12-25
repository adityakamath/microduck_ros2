from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    parameters = LaunchConfiguration('params_file')
    behavior_tree = PathJoinSubstitution(
        [
            FindPackageShare('nav2_bt_navigator'),
            'behavior_trees',
            'navigate_w_replanning_time.xml',
        ]
    )
    nodes = {
        'controller_server': 'nav2_controller',
        'planner_server': 'nav2_planner',
        'collision_monitor': 'nav2_collision_monitor',
        'bt_navigator': 'nav2_bt_navigator',
        'waypoint_follower': 'nav2_waypoint_follower',
    }
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'params_file',
                default_value=PathJoinSubstitution(
                    [FindPackageShare('microduck_navigation'), 'config', 'nav2.yaml']
                ),
            ),
            DeclareLaunchArgument('autostart', default_value='true'),
            Node(
                package=nodes['controller_server'],
                executable='controller_server',
                output='screen',
                parameters=[parameters],
                remappings=[('cmd_vel', 'cmd_vel/nav_unfiltered')],
            ),
            Node(
                package=nodes['planner_server'],
                executable='planner_server',
                output='screen',
                parameters=[parameters],
            ),
            Node(
                package=nodes['collision_monitor'],
                executable='collision_monitor',
                output='screen',
                parameters=[parameters],
            ),
            Node(
                package=nodes['bt_navigator'],
                executable='bt_navigator',
                output='screen',
                parameters=[
                    parameters,
                    {'default_nav_to_pose_bt_xml': ParameterValue(behavior_tree, value_type=str)},
                ],
            ),
            Node(
                package=nodes['waypoint_follower'],
                executable='waypoint_follower',
                output='screen',
                parameters=[parameters],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                parameters=[
                    {
                        'autostart': ParameterValue(
                            LaunchConfiguration('autostart'), value_type=bool
                        ),
                        'node_names': list(nodes),
                    }
                ],
            ),
        ]
    )
