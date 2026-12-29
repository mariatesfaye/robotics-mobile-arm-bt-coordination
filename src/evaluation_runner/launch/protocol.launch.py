from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('condition', default_value='nominal'),
            DeclareLaunchArgument('mode', default_value='baseline'),
            DeclareLaunchArgument('batch_start', default_value='0'),
            DeclareLaunchArgument('batch_count', default_value='30'),
            DeclareLaunchArgument('results_dir', default_value='eval_results'),
            Node(
                package='evaluation_runner',
                executable='run_protocol',
                name='protocol_runner',
                output='screen',
                parameters=[
                    {
                        'use_sim_time': True,
                        'condition': LaunchConfiguration('condition'),
                        'mode': LaunchConfiguration('mode'),
                        'batch_start': LaunchConfiguration('batch_start'),
                        'batch_count': LaunchConfiguration('batch_count'),
                        'results_dir': LaunchConfiguration('results_dir'),
                    }
                ],
            ),
        ]
    )
