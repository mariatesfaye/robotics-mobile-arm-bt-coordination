from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            DeclareLaunchArgument('enable_mutex', default_value='true'),
            Node(
                package='mission_order_queue',
                executable='order_queue',
                name='order_queue',
                namespace='mission',
                parameters=[{'use_sim_time': use_sim_time}],
            ),
            Node(
                package='mission_order_queue',
                executable='station_mutex',
                name='station_mutex',
                namespace='mission',
                parameters=[{'use_sim_time': use_sim_time}],
            ),
        ]
    )
