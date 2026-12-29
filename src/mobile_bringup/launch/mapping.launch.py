"""Build the cell map with slam_toolbox (Lab 2 pattern) while the robot drives a loop.

    ros2 launch mobile_bringup mapping.launch.py out:=/ws/src/sim_cell/maps/cell

Run it inside a cell started with `ros2 launch sim_cell demo_cell.launch.py
start_nav2:=false`. It saves <out>.pgm and <out>.yaml, then exits.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('mobile_bringup'), 'config', 'slam.yaml')
    drive = Node(
        package='mobile_bringup',
        executable='mapping_drive',
        output='screen',
        parameters=[{'use_sim_time': True, 'out': LaunchConfiguration('out')}],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('out', default_value='/tmp/cell'),
            Node(
                package='slam_toolbox',
                executable='sync_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[config, {'use_sim_time': True}],
            ),
            drive,
            RegisterEventHandler(OnProcessExit(target_action=drive, on_exit=[EmitEvent(event=Shutdown())])),
        ]
    )
