import importlib.util
import os

from sim_cell.cell_layout import NAMED_POSES, TUNING_PARTS, UNSEEN_PART


def test_named_poses_cover_mission():
    for name in ('part_bin_A', 'approach_dock', 'dock_pose', 'staging'):
        assert name in NAMED_POSES


def test_unseen_not_in_tuning():
    assert UNSEEN_PART not in TUNING_PARTS


def test_mobile_bringup_uses_the_same_poses():
    path = os.path.join(
        os.path.dirname(__file__), '..', '..', 'mobile_bringup', 'mobile_bringup', 'poses.py'
    )
    spec = importlib.util.spec_from_file_location('poses', path)
    poses = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(poses)
    assert poses.NAMED_POSES == NAMED_POSES
