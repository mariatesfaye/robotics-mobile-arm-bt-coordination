"""One mobile robot: EKF, AMCL and Nav2, named poses, docking. Everything lives in the
robot's namespace and uses its own frames, so several robots can share one map."""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def _fill(template: str, ns: str, values: dict) -> str:
    with open(template, encoding='utf-8') as f:
        text = f.read()
    for key, value in values.items():
        text = text.replace(f'@{key}@', value)
    out = os.path.join(tempfile.mkdtemp(prefix=f'{ns}_'), os.path.basename(template))
    with open(out, 'w', encoding='utf-8') as f:
        f.write(text)
    return out


def launch_setup(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    ns = arg('namespace')
    config = os.path.join(get_package_share_directory('mobile_bringup'), 'config')
    values = {
        'NS': ns,
        'X': arg('initial_x'),
        'Y': arg('initial_y'),
        'YAW': arg('initial_yaw'),
        'MAP': arg('map'),
    }
    # With people around keep further away: the lidar sees their legs, not their whole body.
    wide = arg('obstacles').lower() == 'true'
    values['RADIUS'] = '0.40' if wide else '0.25'
    values['LOCAL_INFLATION'] = '0.60' if wide else '0.35'
    values['GLOBAL_INFLATION'] = '0.75' if wide else '0.4'
    # The wider distance also applies to the bin, so the robot may stop a little earlier there.
    values['GOAL_TOLERANCE'] = '0.15' if wide else '0.10'
    peers = arg('peers').split()
    values['SOURCES'] = 'scan peers' if peers else 'scan'
    sim_time = {'use_sim_time': arg('use_sim_time').lower() == 'true'}
    ekf = _fill(os.path.join(config, 'ekf.yaml'), ns, values)

    nav2 = RewrittenYaml(
        source_file=_fill(os.path.join(config, 'nav2_params.yaml'), ns, values),
        root_key=ns,
        param_rewrites={},
        convert_types=True,
    )

    def node(package, executable, name=None, params=(), **kw):
        return Node(
            package=package,
            executable=executable,
            name=name or executable,
            namespace=ns,
            output='screen',
            parameters=[*params, sim_time],
            **kw,
        )

    nodes = [node('robot_localization', 'ekf_node', 'ekf_filter_node', [ekf])]
    if arg('start_nav2').lower() == 'true':
        quiet = {'arguments': ['--ros-args', '--log-level', 'warn']}
        nodes += [
            node('nav2_map_server', 'map_server', params=[nav2], **quiet),
            node('nav2_amcl', 'amcl', params=[nav2], **quiet),
            node('nav2_controller', 'controller_server', params=[nav2], **quiet),
            node('nav2_planner', 'planner_server', params=[nav2], **quiet),
            node('nav2_behaviors', 'behavior_server', params=[nav2], **quiet),
            node('nav2_bt_navigator', 'bt_navigator', params=[nav2], **quiet),
            node('mobile_bringup', 'nav2_starter', params=[nav2]),
            node('mobile_bringup', 'named_pose_server'),
            node('mobile_bringup', 'dock_server'),
        ]
        if peers:
            # Nav2 adds RADIUS around these points, so the distance between robots stays the same.
            marker = {'peers': peers, 'radius': 0.18 if wide else 0.33}
            nodes.append(node('mobile_bringup', 'peer_obstacles', params=[marker]))
    return nodes


def generate_launch_description():
    default_map = os.path.join(get_package_share_directory('sim_cell'), 'maps', 'cell.yaml')
    return LaunchDescription(
        [
            DeclareLaunchArgument('namespace', default_value='mobile'),
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            DeclareLaunchArgument('start_nav2', default_value='true'),
            DeclareLaunchArgument('map', default_value=default_map),
            DeclareLaunchArgument('peers', default_value='', description='other robots, space separated'),
            DeclareLaunchArgument('obstacles', default_value='false'),
            DeclareLaunchArgument('initial_x', default_value='-3.0'),
            DeclareLaunchArgument('initial_y', default_value='0.0'),
            DeclareLaunchArgument('initial_yaw', default_value='0.0'),
            OpaqueFunction(function=launch_setup),
        ]
    )
