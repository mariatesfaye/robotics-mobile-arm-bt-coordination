"""Phase 0: Fortress cell, mobile, UR5e station, RGB-D bridge, oracle TF."""

import os
import re
import shutil
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node

from sim_cell.cell_layout import PART_SPAWNS, SPAWN, UNSEEN_PART
from sim_cell.obstacles import CRATE, WALK

GUI_CONFIG = '/usr/share/ignition/ignition-gazebo6/gui/gui.config'


def _gz_resource_path(models_dir: str) -> str:
    extras = [
        models_dir,
        # UR meshes: package://ur_description/... is looked up below this directory.
        os.path.dirname(get_package_share_directory('ur_description')),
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


def _gui_config(out_dir: str) -> str:
    """Gazebo's own window, with a closer camera and without the two side panels."""
    with open(GUI_CONFIG, encoding='utf-8') as f:
        text = f.read()
    text = re.sub(
        r'<camera_pose>.*?</camera_pose>',
        '<camera_pose>0.1 -3.0 3.3 0 0.785 1.571</camera_pose>',
        text,
    )
    for panel in ('ComponentInspector', 'EntityTree'):
        text = re.sub(rf'<plugin filename="{panel}".*?</plugin>', '', text, flags=re.S)
    path = os.path.join(out_dir, 'gui.config')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    return path


def _window_env() -> dict:
    """Let the PC's graphics chip draw the windows if Docker Desktop on Windows offers it.

    Only the windows: the simulated sensors are always drawn the same way, in software.
    """
    libs = '/usr/lib/wsl/lib'
    if not (os.path.exists('/dev/dxg') and os.path.exists(f'{libs}/libd3d12.so')):
        return {}
    return {
        'LIBGL_ALWAYS_SOFTWARE': '0',
        'GALLIUM_DRIVER': 'd3d12',
        # Gazebo needs this feature. The driver has it but does not announce it.
        'MESA_EXTENSION_OVERRIDE': '+GL_ARB_copy_image',
        'LD_LIBRARY_PATH': os.pathsep.join(
            filter(None, [libs, os.environ.get('LD_LIBRARY_PATH', '')])
        ),
    }


def launch_setup(context, *args, **kwargs):
    num_mobiles = int(LaunchConfiguration('num_mobiles').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time')
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    spawn_unseen = LaunchConfiguration('spawn_unseen').perform(context).lower() == 'true'
    use_ground_truth = LaunchConfiguration('use_ground_truth')
    obstacles = LaunchConfiguration('obstacles').perform(context).lower() == 'true'
    generated = tempfile.mkdtemp(prefix='sim_cell_')

    sim_share = get_package_share_directory('sim_cell')
    world = os.path.join(sim_share, 'worlds', 'cell.sdf')
    models = os.path.join(sim_share, 'models')
    bridge_yaml = os.path.join(sim_share, 'config', 'bridge.yaml')
    resource = _gz_resource_path(models)
    # gz_sim.launch.py copies os.environ into ExecuteProcess; set it here so
    # model:// names must not collide with OS paths (model://bin -> /bin).
    os.environ['IGN_GAZEBO_RESOURCE_PATH'] = resource
    os.environ['GZ_SIM_RESOURCE_PATH'] = resource

    # The window is a process of its own. Started together, the simulator waits for a
    # message from the window, and hangs if that gets lost on a busy computer.
    ign = ['ruby', shutil.which('ign') or 'ign', 'gazebo', '--force-version', '6', '-v', '1']
    gz_cmd = [*ign, '-s', '-r', world]
    gui_cmd = [*ign, '-g', '--gui-config', _gui_config(generated)]

    actions = [
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resource),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource),
        ExecuteProcess(
            cmd=gz_cmd,
            output='screen',
            additional_env={
                'IGN_GAZEBO_RESOURCE_PATH': resource,
                'GZ_SIM_RESOURCE_PATH': resource,
                # Where the gz_ros2_control plugin is installed.
                'IGN_GAZEBO_SYSTEM_PLUGIN_PATH': os.pathsep.join(
                    filter(
                        None,
                        [
                            os.path.join(get_package_prefix('gz_ros2_control'), 'lib'),
                            os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', ''),
                        ],
                    )
                ),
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
            package='topic_tools',
            executable='throttle',
            name='clock_throttle',
            output='screen',
            arguments=['messages', '/clock_raw', '40.0', '/clock'],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gz_set_pose_bridge',
            output='screen',
            arguments=['/world/cell/set_pose@ros_gz_interfaces/srv/SetEntityPose'],
            parameters=[{'use_sim_time': use_sim_time}],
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
        sdf = file_rel if os.path.isabs(file_rel) else os.path.join(models, file_rel)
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

    # Gazebo files generated from the shared sources: one mobile per namespace, and the
    # station from the same xacro that MoveIt uses.
    robots = ['mobile', 'mobile2'][: max(1, min(num_mobiles, 2))]
    with open(os.path.join(models, 'mobile', 'model.sdf'), encoding='utf-8') as f:
        mobile_sdf = f.read()
    for ns in robots:
        path = os.path.join(generated, f'{ns}.sdf')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(mobile_sdf.replace('@NS@', ns))
        actions.append(spawn(ns, path, SPAWN[ns]['x'], SPAWN[ns]['y'], 0.052, SPAWN[ns]['yaw']))

    station = os.path.join(generated, 'ur5e_station.urdf')
    subprocess.run(
        [
            'xacro',
            os.path.join(
                get_package_share_directory('robot_descriptions'), 'urdf', 'ur5e_station.urdf.xacro'
            ),
            'controllers_file:='
            + os.path.join(
                get_package_share_directory('arm_bringup'), 'config', 'ros2_controllers.yaml'
            ),
            '-o',
            station,
        ],
        check=True,
    )
    station_spawn = spawn('ur5e_station', station, 0.0, 0.0)
    actions.append(TimerAction(period=6.0, actions=[station_spawn]))

    for part, p in PART_SPAWNS.items():
        if part != UNSEEN_PART or spawn_unseen:
            actions.append(
                spawn(f'part_{part}', f'part_{part}/model.sdf', p['x'], p['y'], p['z'], p['yaw'])
            )

    if obstacles:
        actions += [
            spawn('crate', 'crate/model.sdf', CRATE['x'], CRATE['y']),
            spawn('person', 'person/model.sdf', *WALK[0], 0.01),
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name='gz_person_bridge',
                output='screen',
                arguments=['/person/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist'],
                parameters=[{'use_sim_time': use_sim_time}],
            ),
            Node(
                package='sim_cell',
                executable='pedestrian',
                name='pedestrian',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            ),
        ]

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

    # The arm plugin asks for the robot model only once while it loads. If its
    # publisher is not up yet, or MoveIt and Nav2 start at the same moment, the answer can
    # get lost and the simulator hangs. So: model publisher, then station, then the rest.
    after_station = []
    after_station.append(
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

    for ns in robots:
        after_station.append(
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
                    'start_nav2': LaunchConfiguration('start_nav2'),
                    'obstacles': LaunchConfiguration('obstacles'),
                    'peers': ' '.join(r for r in robots if r != ns),
                    'initial_x': str(SPAWN[ns]['x']),
                    'initial_y': str(SPAWN[ns]['y']),
                    'initial_yaw': str(SPAWN[ns]['yaw']),
                }.items(),
            )
        )

    actions.append(
        RegisterEventHandler(
            OnProcessExit(
                target_action=station_spawn,
                on_exit=[TimerAction(period=4.0, actions=after_station)],
            )
        )
    )

    rviz_cfg = os.path.join(sim_share, 'rviz', 'cell.rviz')
    if not headless:
        actions.append(ExecuteProcess(cmd=gui_cmd, output='screen', additional_env=_window_env()))
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', rviz_cfg],
                additional_env=_window_env(),
                parameters=[{'use_sim_time': use_sim_time}],
                condition=IfCondition(LaunchConfiguration('rviz')),
            )
        )
        actions.append(
            Node(
                package='sim_cell',
                executable='scene_markers',
                name='scene_markers',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time, 'obstacles': obstacles}],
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
            DeclareLaunchArgument('spawn_unseen', default_value='true'),
            DeclareLaunchArgument('use_ground_truth', default_value='true'),
            DeclareLaunchArgument('rviz', default_value='true'),
            DeclareLaunchArgument('start_nav2', default_value='true'),
            DeclareLaunchArgument('obstacles', default_value='false'),
            OpaqueFunction(function=launch_setup),
        ]
    )
