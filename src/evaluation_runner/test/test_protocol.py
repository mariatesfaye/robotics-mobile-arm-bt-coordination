import math

from evaluation_runner.protocol import (
    CELL_SIZE,
    delivered,
    is_flake,
    load_for,
    matrix,
    offset_for,
    part_for,
    recovered,
    seed_for,
    summarize,
    yaw_error,
)


def test_obstacle_trials_are_the_nominal_ones():
    def trials(condition):
        return [
            {k: v for k, v in r.items() if k != 'condition'}
            for r in matrix()
            if r['condition'] == condition
        ]

    assert trials('obstacles') == trials('nominal')


def test_matrix_is_300_paired():
    rows = matrix()
    assert len(rows) == 5 * 2 * 30
    nominal_base = [r for r in rows if r['condition'] == 'nominal' and r['mode'] == 'baseline']
    nominal_sys = [r for r in rows if r['condition'] == 'nominal' and r['mode'] == 'system']
    assert len(nominal_base) == CELL_SIZE
    for a, b in zip(nominal_base, nominal_sys):
        assert a['seed'] == b['seed']
        assert a['part_id'] == b['part_id']
        assert a['shelf_slot'] == b['shelf_slot']
        assert a['offset_x'] == b['offset_x']


def test_unseen_part_never_box_or_cylinder():
    for r in matrix():
        if r['condition'] == 'unseen_part':
            assert r['part_id'] == 'l_bracket'
        if r['condition'] != 'unseen_part':
            assert r['part_id'] in ('box', 'cylinder')


def test_offset_paired_and_in_band():
    dx, dy, yaw = offset_for(3, 'offset_dock')
    assert 0.10 - 1e-9 <= abs(dx) <= 0.15 + 1e-9
    assert 0.10 - 1e-9 <= abs(dy) <= 0.15 + 1e-9
    assert offset_for(3, 'offset_dock') == offset_for(3, 'offset_dock')
    assert offset_for(3, 'nominal') == (0.0, 0.0, 0.0)


def test_flake_policy():
    assert is_flake('watchdog', True)
    assert is_flake('sim_crash', False)
    assert not is_flake('grasp_slip', False)
    assert not is_flake('dock_error', False)


def test_fault_metric_budgets():
    assert recovered(True, 2, 3)
    assert not recovered(True, 3, 1)
    assert not recovered(True, 1, 4)
    assert not recovered(False, 2, 2)


def test_summarize_excludes_flakes():
    rows = [
        {
            'condition': 'nominal',
            'mode': 'baseline',
            'success': True,
            'flake': False,
            'cycle_time': 100,
            'placement_error_m': 0.01,
        },
        {
            'condition': 'nominal',
            'mode': 'baseline',
            'success': False,
            'flake': True,
            'cycle_time': 0,
            'placement_error_m': 0,
        },
    ]
    s = summarize(rows)
    assert s['nominal/baseline']['n_scored'] == 1
    assert s['nominal/baseline']['n_registered'] == 30
    assert s['nominal/baseline']['completion_rate'] == 1.0 / 30.0


def test_seeds():
    assert seed_for(0) == 1000
    assert part_for(0, 'nominal') == 'box'


def test_order_counts_only_if_the_part_is_on_its_slot():
    assert delivered(True, 0.02, 0.025)
    assert not delivered(True, 5.86, 0.1)  # the old runner scored this as a success
    assert not delivered(True, 0.02, -0.55)  # fell to the floor below the slot
    assert not delivered(True, None, None)
    assert not delivered(False, 0.0, 0.025)


def test_part_placement_on_tray_is_repeatable():
    assert load_for(4) == load_for(4)
    assert load_for(4) != load_for(5)


def test_yaw_error_uses_part_symmetry():
    assert yaw_error('part_box', math.pi) < 1e-9
    assert yaw_error('part_cylinder', 1.0) == 0.0
    assert abs(yaw_error('part_l_bracket', math.pi) - math.pi) < 1e-9
