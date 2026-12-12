from sim_cell.cell_layout import NAMED_POSES, TUNING_PARTS, UNSEEN_PART


def test_named_poses_cover_mission():
    for name in ('part_bin_A', 'approach_dock', 'dock_pose', 'staging'):
        assert name in NAMED_POSES


def test_unseen_not_in_tuning():
    assert UNSEEN_PART not in TUNING_PARTS
