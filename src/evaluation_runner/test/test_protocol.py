from evaluation_runner.protocol import (
    CELL_SIZE,
    is_flake,
    matrix,
    offset_for,
    part_for,
    recovered,
    seed_for,
    summarize,
)


def test_matrix_is_240_paired():
    rows = matrix()
    assert len(rows) == 4 * 2 * 30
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
