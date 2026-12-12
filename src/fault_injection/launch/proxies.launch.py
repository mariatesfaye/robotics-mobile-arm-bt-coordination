from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    num = int(LaunchConfiguration('num_mobiles').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time')
    robots = ['mobile'] + (['mobile2'] if num >= 2 else [])
    nodes = []
    for ns in robots:
        nodes.append(
            Node(
                package='fault_injection',
                executable='action_proxies',
                name=f'action_proxies_{ns}',
                output='screen',
                parameters=[
                    {
                        'use_sim_time': use_sim_time,
                        'mobile_namespace': ns,
                        'proxy_arm': ns == 'mobile',
                    }
                ],
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            DeclareLaunchArgument('num_mobiles', default_value='1'),
            OpaqueFunction(function=launch_setup),
        ]
    )
