"""Full stack: cell + Nav2/arm + queue + proxies + behaviour tree."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    num = LaunchConfiguration('num_mobiles')
    sim = get_package_share_directory('sim_cell')
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            DeclareLaunchArgument('headless', default_value='false'),
            DeclareLaunchArgument('num_mobiles', default_value='1'),
            DeclareLaunchArgument('spawn_unseen', default_value='true'),
            DeclareLaunchArgument('use_ground_truth', default_value='true'),
            DeclareLaunchArgument('obstacles', default_value='false'),
            DeclareLaunchArgument('tree_file', default_value='process_order.xml'),
            DeclareLaunchArgument('dock_offset_x', default_value='0.0'),
            DeclareLaunchArgument('dock_offset_y', default_value='0.0'),
            DeclareLaunchArgument('dock_offset_yaw', default_value='0.0'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(sim, 'launch', 'demo_cell.launch.py')),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'headless': LaunchConfiguration('headless'),
                    'num_mobiles': num,
                    'spawn_unseen': LaunchConfiguration('spawn_unseen'),
                    'use_ground_truth': LaunchConfiguration('use_ground_truth'),
                    'obstacles': LaunchConfiguration('obstacles'),
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('mission_order_queue'),
                        'launch',
                        'queue.launch.py',
                    )
                ),
                launch_arguments={'use_sim_time': use_sim_time}.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('fault_injection'),
                        'launch',
                        'proxies.launch.py',
                    )
                ),
                launch_arguments={'use_sim_time': use_sim_time, 'num_mobiles': num}.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('mission_bt'),
                        'launch',
                        'mission.launch.py',
                    )
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'num_mobiles': num,
                    'tree_file': LaunchConfiguration('tree_file'),
                    'dock_offset_x': LaunchConfiguration('dock_offset_x'),
                    'dock_offset_y': LaunchConfiguration('dock_offset_y'),
                    'dock_offset_yaw': LaunchConfiguration('dock_offset_yaw'),
                }.items(),
            ),
        ]
    )
