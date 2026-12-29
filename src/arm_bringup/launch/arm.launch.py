"""UR5e station: ros2_control controllers, MoveIt 2, pick-and-place, perception."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _yaml(share, name):
    with open(os.path.join(share, 'config', name), encoding='utf-8') as f:
        return yaml.safe_load(f)


def generate_launch_description():
    share = get_package_share_directory('arm_bringup')
    xacro_file = os.path.join(
        get_package_share_directory('robot_descriptions'), 'urdf', 'ur5e_station.urdf.xacro'
    )
    with open(os.path.join(share, 'srdf', 'ur5e_station.srdf'), encoding='utf-8') as f:
        srdf = f.read()

    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_time = {'use_sim_time': use_sim_time}
    ompl = {
        'planning_plugin': 'ompl_interface/OMPLPlanner',
        'request_adapters': 'default_planner_request_adapters/AddTimeOptimalParameterization '
        'default_planner_request_adapters/ResolveConstraintFrames '
        'default_planner_request_adapters/FixWorkspaceBounds '
        'default_planner_request_adapters/FixStartStateBounds '
        'default_planner_request_adapters/FixStartStateCollision '
        'default_planner_request_adapters/FixStartStatePathConstraints',
        'start_state_max_bounds_error': 0.1,
        **_yaml(share, 'ompl_planning.yaml'),
    }
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        namespace='arm',
        output='screen',
        parameters=[
            {
                'robot_description': ParameterValue(
                    Command(['xacro ', xacro_file]), value_type=str
                ),
                'robot_description_semantic': srdf,
                'robot_description_kinematics': _yaml(share, 'kinematics.yaml'),
                'robot_description_planning': _yaml(share, 'joint_limits.yaml'),
                'move_group': ompl,
                'moveit_simple_controller_manager': _yaml(share, 'moveit_controllers.yaml'),
                'moveit_controller_manager':
                    'moveit_simple_controller_manager/MoveItSimpleControllerManager',
                'moveit_manage_controllers': True,
                # The simulator may run slower than real time; judge motions by their result.
                'trajectory_execution.execution_duration_monitoring': False,
                'trajectory_execution.allowed_start_tolerance': 0.05,
                'publish_planning_scene': True,
                'publish_geometry_updates': True,
                'publish_state_updates': True,
                'publish_transforms_updates': True,
            },
            sim_time,
        ],
    )
    controllers = Node(
        package='arm_bringup',
        executable='start_controllers',
        namespace='arm',
        output='screen',
    )

    def after_controllers(event, _context):
        if event.returncode == 0:
            return [move_group]
        # Without this the simulator would hang silently, waiting for the arm.
        return [
            LogInfo(msg='ERROR arm controllers did not start; shutting down. Launch again.'),
            EmitEvent(event=Shutdown(reason='arm controllers did not start')),
        ]

    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('part_perception'), 'launch', 'perception.launch.py'
            )
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_ground_truth': LaunchConfiguration('use_ground_truth'),
        }.items(),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            DeclareLaunchArgument('use_ground_truth', default_value='true'),
            controllers,
            RegisterEventHandler(
                OnProcessExit(target_action=controllers, on_exit=after_controllers)
            ),
            Node(
                package='arm_bringup',
                executable='pick_place_server',
                name='pick_place_server',
                namespace='arm',
                output='screen',
                parameters=[sim_time],
            ),
            perception,
        ]
    )
