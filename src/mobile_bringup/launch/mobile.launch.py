import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    bringup = get_package_share_directory('mobile_bringup')
    try:
        sim_maps = os.path.join(get_package_share_directory('sim_cell'), 'maps', 'cell.yaml')
    except Exception:
        sim_maps = os.path.join(bringup, 'config', 'cell.yaml')
    nav2_params = os.path.join(bringup, 'config', 'nav2_params.yaml')
    ekf = os.path.join(bringup, 'config', 'ekf.yaml')

    ns = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    start_nav2 = LaunchConfiguration('start_nav2')
    use_ekf = LaunchConfiguration('use_ekf')

    nav2_launch = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py'
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument('namespace', default_value='mobile'),
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            DeclareLaunchArgument('start_nav2', default_value='true'),
            DeclareLaunchArgument('use_ekf', default_value='true'),
            DeclareLaunchArgument('use_nav2_actions', default_value='true'),
            GroupAction(
                [
                    PushRosNamespace(ns),
                    Node(
                        package='mobile_bringup',
                        executable='named_pose_server',
                        name='named_pose_server',
                        output='screen',
                        parameters=[
                            {
                                'use_sim_time': use_sim_time,
                                'use_nav2': LaunchConfiguration('use_nav2_actions'),
                            }
                        ],
                    ),
                    Node(
                        package='mobile_bringup',
                        executable='dock_server',
                        name='dock_server',
                        output='screen',
                        parameters=[{'use_sim_time': use_sim_time}],
                    ),
                    Node(
                        package='mobile_bringup',
                        executable='odom_tf_broadcaster',
                        name='odom_tf_broadcaster',
                        output='screen',
                        parameters=[{'use_sim_time': use_sim_time, 'odom_topic': 'odom'}],
                    ),
                    Node(
                        package='robot_localization',
                        executable='ekf_node',
                        name='ekf_filter_node',
                        output='screen',
                        condition=IfCondition(use_ekf),
                        parameters=[ekf, {'use_sim_time': use_sim_time}],
                    ),
                ]
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch),
                condition=IfCondition(start_nav2),
                launch_arguments={
                    'namespace': ns,
                    'use_namespace': 'True',
                    'use_sim_time': use_sim_time,
                    'map': sim_maps,
                    'params_file': nav2_params,
                    'autostart': 'true',
                    'use_composition': 'False',
                }.items(),
            ),
        ]
    )
