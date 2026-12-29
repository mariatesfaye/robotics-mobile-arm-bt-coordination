import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    use_gt = LaunchConfiguration('use_ground_truth').perform(context).lower() in (
        'true',
        '1',
        'yes',
    )
    use_sim_time = LaunchConfiguration('use_sim_time')
    config = os.path.join(
        get_package_share_directory('part_perception'), 'config', 'estimator.yaml'
    )
    exe = 'oracle_pose_server' if use_gt else 'depth_pose_server'
    return [
        Node(
            package='part_perception',
            executable=exe,
            name='estimate_part_pose_server',
            namespace='arm',
            output='screen',
            parameters=([] if use_gt else [config]) + [{'use_sim_time': use_sim_time}],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            DeclareLaunchArgument('use_ground_truth', default_value='true'),
            OpaqueFunction(function=launch_setup),
        ]
    )
