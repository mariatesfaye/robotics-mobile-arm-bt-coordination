import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    num = int(LaunchConfiguration('num_mobiles').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time')
    share = get_package_share_directory('robot_descriptions')
    mobile_xacro = os.path.join(share, 'urdf', 'mobile.urdf.xacro')
    arm_xacro = os.path.join(share, 'urdf', 'ur5e_station.urdf.xacro')

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='arm_state_publisher',
            namespace='arm',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'robot_description': ParameterValue(
                        Command(['xacro ', arm_xacro, ' prefix:=arm/']),
                        value_type=str,
                    ),
                    'frame_prefix': '',
                }
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='world_to_pedestal',
            arguments=['2.5', '0', '0', '0', '0', '0', 'world', 'arm/pedestal_link'],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ]

    for ns, x, y in (('mobile', -3.0, 0.0),) + ((('mobile2', -3.0, -1.2),) if num >= 2 else ()):
        nodes.append(
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='robot_state_publisher',
                namespace=ns,
                parameters=[
                    {
                        'use_sim_time': use_sim_time,
                        'robot_description': ParameterValue(
                            Command(['xacro ', mobile_xacro, f' prefix:={ns}/']),
                            value_type=str,
                        ),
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
