import os
import tempfile

from sim_cell.oracle_frames import (
    POSE_INFO_GZ_TYPE,
    POSE_INFO_ROS_TOPIC,
    actual_frame,
    assert_consumer_matches_bridge,
    estimate_frame,
    frames_to_broadcast,
    pose_v_ros_topic_from_bridge_yaml,
)


def test_system_mode_does_not_broadcast_estimate_tf():
    frames = frames_to_broadcast('part_box', publish_estimate_tf=False)
    assert frames == ['part_box_actual']
    assert 'part_box' not in frames


def test_baseline_broadcasts_both():
    frames = frames_to_broadcast('part_box', publish_estimate_tf=True)
    assert 'part_box_actual' in frames
    assert 'part_box' in frames


def test_helpers():
    assert actual_frame('box') == 'part_box_actual'
    assert estimate_frame('part_box') == 'part_box'


def test_oracle_subscription_name_matches_bridge_yaml_pose_v():
    mapped = assert_consumer_matches_bridge()
    assert mapped == POSE_INFO_ROS_TOPIC
    assert mapped == '/world/cell/pose/info'
    here = os.path.dirname(os.path.abspath(__file__))
    yaml_path = os.path.normpath(os.path.join(here, '..', 'config', 'bridge.yaml'))
    assert pose_v_ros_topic_from_bridge_yaml(yaml_path) == POSE_INFO_ROS_TOPIC


def test_mismatch_with_bridge_yaml_is_detected():
    text = (
        '- ros_topic_name: "/not/the/oracle/topic"\n'
        f'  gz_type_name: "{POSE_INFO_GZ_TYPE}"\n'
    )
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as fh:
        fh.write(text)
        path = fh.name
    try:
        assert pose_v_ros_topic_from_bridge_yaml(path) == '/not/the/oracle/topic'
        try:
            assert_consumer_matches_bridge(path)
            raise AssertionError('mismatch should raise')
        except AssertionError as exc:
            assert 'oracle consumer' in str(exc)
    finally:
        os.unlink(path)
