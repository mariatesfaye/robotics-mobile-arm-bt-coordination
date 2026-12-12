from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_ground_truth = LaunchConfiguration('use_ground_truth')
    perc_launch = os.path.join(
        get_package_share_directory('part_perception'), 'launch', 'perception.launch.py'
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            DeclareLaunchArgument('use_ground_truth', default_value='true'),
            Node(
                package='arm_bringup',
                executable='joint_commander',
                name='joint_commander',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            ),
            Node(
                package='arm_bringup',
                executable='pick_place_server',
                name='pick_place_server',
                namespace='arm',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(perc_launch),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'use_ground_truth': use_ground_truth,
                }.items(),
            ),
        ]
    )
