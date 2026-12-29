from mission_bt.engine import FACTORY_CONTROLS, Status, parse_tree


GRASP_XML = """
<root>
  <BehaviorTree>
    <Retry num_attempts="3" name="ManipulateWithRecovery">
      <Fallback>
        <Sequence>
          <EstimatePose/>
          <PickAndPlace/>
        </Sequence>
        <Sequence>
          <LogFault/>
          <RedockOrRefreshPose/>
          <AlwaysFailure/>
        </Sequence>
      </Fallback>
    </Retry>
  </BehaviorTree>
</root>
"""


def test_retry_replays_pick_after_recovery():
    log = []

    def pick(bb):
        bb['grasp_attempts'] = bb.get('grasp_attempts', 0) + 1
        log.append('pick')
        return Status.SUCCESS if bb['grasp_attempts'] >= 2 else Status.FAILURE

    tree = parse_tree(
        GRASP_XML,
        {
            'EstimatePose': lambda bb: Status.SUCCESS,
            'PickAndPlace': pick,
            'LogFault': lambda bb: log.append('log') or Status.SUCCESS,
            'RedockOrRefreshPose': lambda bb: log.append('redock') or Status.SUCCESS,
        },
    )
    bb = {}
    assert tree.tick(bb) == Status.SUCCESS
    assert bb['grasp_attempts'] == 2
    assert log == ['pick', 'log', 'redock', 'pick']


def test_recovery_without_always_failure_would_skip_retry():
    """Document the bug we avoided: recovery SUCCESS stops Retry."""
    xml = """
    <root><BehaviorTree>
      <Retry num_attempts="3">
        <Fallback>
          <PickAndPlace/>
          <Redock/>
        </Fallback>
      </Retry>
    </BehaviorTree></root>
    """
    picks = []

    def pick(bb):
        picks.append(1)
        return Status.FAILURE

    tree = parse_tree(xml, {'PickAndPlace': pick, 'Redock': lambda bb: Status.SUCCESS})
    assert tree.tick({}) == Status.SUCCESS
    assert len(picks) == 1


def _retry_always_fail_enters(n: int) -> int:
    entered = []

    def stub(_bb):
        entered.append(1)
        return Status.FAILURE

    xml = f"""
    <root><BehaviorTree>
      <Retry num_attempts="{n}">
        <Stub/>
      </Retry>
    </BehaviorTree></root>
    """
    tree = parse_tree(xml, {'Stub': stub})
    assert tree.tick({}) == Status.FAILURE
    return len(entered)


def test_retry_is_retry_node_factory_registration_not_a_substitution():
    assert 'Retry' in FACTORY_CONTROLS
    assert 'RetryUntilSuccessful' not in FACTORY_CONTROLS
    assert FACTORY_CONTROLS['Retry'].__name__ == 'Retry'


def test_retry_3_always_failure_is_entered_exactly_3_times():
    """Fault metric: grasp budget is exactly 3 attempts, not unbounded."""
    assert _retry_always_fail_enters(3) == 3


def test_retry_2_always_failure_is_entered_exactly_2_times():
    """Fault metric: dock budget is exactly 2 attempts, not unbounded."""
    assert _retry_always_fail_enters(2) == 2


def test_dock_budget_two():
    xml = """
    <root><BehaviorTree>
      <Retry num_attempts="2" name="GoToStation">
        <DockAtStation/>
      </Retry>
    </BehaviorTree></root>
    """
    n = {'c': 0}

    def dock(bb):
        n['c'] += 1
        bb['dock_attempts'] = n['c']
        return Status.FAILURE

    tree = parse_tree(xml, {'DockAtStation': dock})
    assert tree.tick({}) == Status.FAILURE
    assert n['c'] == 2


def _run_multi(pick_status, tree='process_order_multi.xml'):
    import os

    path = os.path.join(os.path.dirname(__file__), '..', 'trees', tree)
    log = []

    def act(name, status=Status.SUCCESS):
        return lambda bb: log.append(name) or status

    actions = {n: act(n) for n in (
        'NavigateToNamedPose', 'LoadPartAtBin', 'AcquireStation', 'DockAtStation', 'EstimatePose',
        'LogFault', 'RedockOrRefreshPose', 'ReleaseStation', 'ReportOrderComplete')}
    actions['PickAndPlace'] = act('PickAndPlace', pick_status)
    with open(path, encoding='utf-8') as f:
        return parse_tree(f.read(), actions).tick({}), log


def test_station_is_released_when_the_order_fails():
    status, log = _run_multi(Status.FAILURE)
    assert status == Status.FAILURE
    assert log.count('PickAndPlace') == 3
    assert log.count('AcquireStation') == log.count('ReleaseStation') == 1
    assert log[-2:] == ['NavigateToNamedPose', 'ReleaseStation']  # leaves the dock first


def test_single_robot_leaves_the_dock_when_the_order_fails():
    status, log = _run_multi(Status.FAILURE, 'process_order.xml')
    assert status == Status.FAILURE
    assert log.count('PickAndPlace') == 3
    assert log[-1] == 'NavigateToNamedPose'
    assert 'ReportOrderComplete' not in log


def test_station_is_released_once_on_success():
    status, log = _run_multi(Status.SUCCESS)
    assert status == Status.SUCCESS
    assert log.count('ReleaseStation') == 1
    assert log[-3:] == ['NavigateToNamedPose', 'ReleaseStation', 'ReportOrderComplete']
