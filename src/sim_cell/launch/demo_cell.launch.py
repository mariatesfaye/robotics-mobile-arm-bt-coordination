"""Phase 0: Fortress cell, mobile, UR5e station, RGB-D bridge, oracle TF."""

import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def _gz_resource_path(models_dir: str) -> str:
    extras = [
        models_dir,
        '/ws/src/sim_cell/models',
        os.path.join(os.path.dirname(models_dir), '..', '..', '..', '..', 'src', 'sim_cell', 'models'),
        os.environ.get('IGN_GAZEBO_RESOURCE_PATH', ''),
        os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
    ]
    ordered = []
    seen = set()
    for chunk in extras:
        for item in str(chunk).split(os.pathsep):
            item = os.path.normpath(item) if item else ''
            if not item or item in seen:
                continue
            seen.add(item)
            ordered.append(item)
    return os.pathsep.join(ordered)


def launch_setup(context, *args, **kwargs):
    num_mobiles = int(LaunchConfiguration('num_mobiles').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time')
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    spawn_unseen = LaunchConfiguration('spawn_unseen').perform(context).lower() == 'true'
    use_ground_truth = LaunchConfiguration('use_ground_truth')

    sim_share = get_package_share_directory('sim_cell')
    world = os.path.join(sim_share, 'worlds', 'cell.sdf')
    models = os.path.join(sim_share, 'models')
    bridge_yaml = os.path.join(sim_share, 'config', 'bridge.yaml')
    resource = _gz_resource_path(models)
    # gz_sim.launch.py copies os.environ into ExecuteProcess; set it here so
    # model:// names must not collide with OS paths (model://bin -> /bin).
    os.environ['IGN_GAZEBO_RESOURCE_PATH'] = resource
    os.environ['GZ_SIM_RESOURCE_PATH'] = resource

    gz_cmd = ['ruby', shutil.which('ign') or 'ign', 'gazebo']
    if headless:
        gz_cmd.extend(['-s', '-r', '-v', '1', world, '--force-version', '6'])
    else:
        gz_cmd.extend(['-r', '-v', '1', world, '--force-version', '6'])

    actions = [
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resource),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource),
        ExecuteProcess(
            cmd=gz_cmd,
            output='screen',
            additional_env={
                'IGN_GAZEBO_RESOURCE_PATH': resource,
                'GZ_SIM_RESOURCE_PATH': resource,
            },
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gz_bridge',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'config_file': bridge_yaml}],
        ),
        Node(
            package='sim_cell',
            executable='oracle_tf_publisher',
            name='oracle_tf_publisher',
            output='screen',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'use_ground_truth': use_ground_truth,
                }
            ],
        ),
        Node(
            package='sim_cell',
            executable='static_scene_tf',
            name='static_scene_tf',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='sim_cell',
            executable='part_attacher',
            name='part_attacher',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ]

    def spawn(name, file_rel, x, y, z=0.0, yaw=0.0):
        sdf = os.path.join(models, file_rel)
        return Node(
            package='sim_cell',
            executable='spawn_entity',
            name=f'spawn_{name}',
            output='screen',
            arguments=[
                '-world', 'cell',
                '-name', name,
                '-file', sdf,
                '-x', str(x), '-y', str(y), '-z', str(z), '-Y', str(yaw),
            ],
        )

    actions.append(spawn('mobile', 'mobile/model.sdf', -3.0, 0.0, 0.05, 0.0))
    if num_mobiles >= 2:
        actions.append(spawn('mobile2', 'mobile/model.sdf', -3.0, -1.2, 0.05, 0.0))
    actions.append(spawn('ur5e_station', 'station/model.sdf', 2.5, 0.0, 0.0, 0.0))
    actions.append(spawn('part_box', 'part_box/model.sdf', -2.0, 2.0, 0.28, 0.15))
    actions.append(spawn('part_cylinder', 'part_cylinder/model.sdf', -1.75, 2.0, 0.28, 0.0))
    if spawn_unseen:
        actions.append(
            spawn('part_l_bracket', 'part_l_bracket/model.sdf', -2.25, 2.0, 0.28, 0.4)
        )

    robots = ['mobile'] + (['mobile2'] if num_mobiles >= 2 else [])

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('robot_descriptions'),
                    'launch',
                    'publish_descriptions.launch.py',
                )
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'num_mobiles': str(num_mobiles),
            }.items(),
        )
    )

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('arm_bringup'),
                    'launch',
                    'arm.launch.py',
                )
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'use_ground_truth': use_ground_truth,
            }.items(),
        )
    )

    spawn_origins = {
        'mobile': ('-3.0', '0.0', 'mobile'),
        'mobile2': ('-3.0', '-1.2', 'mobile2'),
    }
    for ns in robots:
        ox, oy, gmodel = spawn_origins.get(ns, ('-3.0', '0.0', ns))
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('mobile_bringup'),
                        'launch',
                        'mobile.launch.py',
                    )
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'namespace': ns,
                    'use_nav2_actions': 'false',
                    'start_nav2': 'false',
                    'odom_origin_x': ox,
                    'odom_origin_y': oy,
                    'gazebo_model_name': gmodel,
                }.items(),
            )
        )

    rviz_cfg = os.path.join(sim_share, 'rviz', 'cell.rviz')
    if not headless:
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', rviz_cfg],
                parameters=[{'use_sim_time': use_sim_time}],
                condition=IfCondition(LaunchConfiguration('rviz')),
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            DeclareLaunchArgument('headless', default_value='false'),
            DeclareLaunchArgument('num_mobiles', default_value='1'),
            DeclareLaunchArgument('spawn_unseen', default_value='false'),
            DeclareLaunchArgument('use_ground_truth', default_value='true'),
            DeclareLaunchArgument('rviz', default_value='true'),
            OpaqueFunction(function=launch_setup),
        ]
    )
