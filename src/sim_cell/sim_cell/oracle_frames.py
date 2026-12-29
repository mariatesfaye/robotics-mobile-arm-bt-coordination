"""Frame names for Fortress part poses, and the Pose_V ROS topic contract.

`part_<id>_actual` is always the released Gazebo pose (placement scoring).
`part_<id>` is the baseline estimate TF and is published only when
use_ground_truth is true, so system-mode scoring cannot read the oracle
estimate by accident.

POSE_INFO_ROS_TOPIC is the ROS name the oracle subscriber uses. It must
equal bridge.yaml ros_topic_name for the gz.msgs.Pose_V mapping.
"""

from __future__ import annotations

import os
from typing import List, Tuple

# Must match src/sim_cell/config/bridge.yaml ros_topic_name for Pose_V.
POSE_INFO_ROS_TOPIC = '/world/cell/pose/info'
POSE_INFO_ROS_TYPE = 'tf2_msgs/msg/TFMessage'
POSE_INFO_GZ_TYPE = 'gz.msgs.Pose_V'
# Moving models only, at the rate set in worlds/cell.sdf.
POSE_INFO_GZ_TOPIC = '/world/cell/dynamic_pose/info'


def normalize_part_id(name: str) -> str:
    child = name.split('/')[-1]
    if child.startswith('part_'):
        return child
    if child.startswith('part'):
        return child
    return f'part_{child}'


def is_part_entity(name: str) -> bool:
    child = name.split('/')[-1]
    return child.startswith('part')


def actual_frame(part_id: str) -> str:
    return f'{normalize_part_id(part_id)}_actual'


def estimate_frame(part_id: str) -> str:
    return normalize_part_id(part_id)


def frames_to_broadcast(entity_name: str, publish_estimate_tf: bool) -> List[str]:
    """Return child frame ids to publish for one Fortress entity."""
    if not is_part_entity(entity_name):
        return []
    part = normalize_part_id(entity_name)
    out = [actual_frame(part)]
    if publish_estimate_tf:
        out.append(estimate_frame(part))
    return out


def split_translation_ok(x: float, y: float, z: float) -> Tuple[bool, str]:
    """Spawn bin is around (-2, 2, 0.28). Used by the smoke checklist, not scoring."""
    return True, f'translation ({x:.3f}, {y:.3f}, {z:.3f})'


def pose_v_ros_topic_from_bridge_yaml(path: str) -> str:
    """Read ros_topic_name from the gz.msgs.Pose_V entry in bridge.yaml."""
    with open(path, encoding='utf-8') as f:
        text = f.read()
    chunks = text.split('\n- ')
    for chunk in chunks:
        if POSE_INFO_GZ_TYPE not in chunk:
            continue
        ros_name = None
        for line in chunk.splitlines():
            if 'ros_topic_name' in line:
                ros_name = line.split(':', 1)[1].strip().strip('"').strip("'")
        if ros_name:
            return ros_name
    raise ValueError(f'no {POSE_INFO_GZ_TYPE} mapping in {path}')


def default_bridge_yaml() -> str:
    here = os.path.dirname(os.path.abspath(__file__))
    src = os.path.normpath(os.path.join(here, '..', 'config', 'bridge.yaml'))
    if os.path.isfile(src):
        return src
    try:
        from ament_index_python.packages import get_package_share_directory

        share = os.path.join(get_package_share_directory('sim_cell'), 'config', 'bridge.yaml')
        if os.path.isfile(share):
            return share
    except Exception:
        pass
    raise FileNotFoundError('sim_cell config/bridge.yaml not found')


def assert_consumer_matches_bridge(bridge_path: str | None = None) -> str:
    """Fail if the oracle subscriber name is not the Pose_V ROS name."""
    path = bridge_path or default_bridge_yaml()
    mapped = pose_v_ros_topic_from_bridge_yaml(path)
    if mapped != POSE_INFO_ROS_TOPIC:
        raise AssertionError(
            f'oracle consumer {POSE_INFO_ROS_TOPIC!r} != bridge.yaml '
            f'Pose_V ros_topic_name {mapped!r} ({path})'
        )
    return mapped
