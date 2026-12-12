from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    num = int(LaunchConfiguration('num_mobiles').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time')
    tree = LaunchConfiguration('tree_file').perform(context)
    if num >= 2 and tree == 'process_order.xml':
        tree = 'process_order_multi.xml'
    robots = ['mobile'] + (['mobile2'] if num >= 2 else [])
    nodes = []
    for robot in robots:
        nodes.append(
            Node(
                package='mission_bt',
                executable='bt_executor',
                name=f'bt_executor_{robot}',
                namespace='mission',
                output='screen',
                parameters=[
                    {
                        'use_sim_time': use_sim_time,
                        'tree_file': tree,
                        'robot_id': robot,
                        'dock_offset_x': LaunchConfiguration('dock_offset_x'),
                        'dock_offset_y': LaunchConfiguration('dock_offset_y'),
                        'dock_offset_yaw': LaunchConfiguration('dock_offset_yaw'),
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
            DeclareLaunchArgument('tree_file', default_value='process_order.xml'),
            DeclareLaunchArgument('dock_offset_x', default_value='0.0'),
            DeclareLaunchArgument('dock_offset_y', default_value='0.0'),
            DeclareLaunchArgument('dock_offset_yaw', default_value='0.0'),
            OpaqueFunction(function=launch_setup),
        ]
    )
