import os
import xml.etree.ElementTree as ET

from mission_bt.load_tree_v4 import LoadError, load_tree, validate_element


def _xml():
    path = os.path.join(os.path.dirname(__file__), '..', 'trees', 'process_order.xml')
    with open(path, encoding='utf-8') as f:
        return f.read()


def test_process_order_loads_as_v4_with_alwaysfailure_leaf():
    root = load_tree(_xml())
    assert root.tag == 'Sequence'
    leaves = [e.tag for e in root.iter() if e.tag == 'AlwaysFailure']
    # One forces the retry, one reports the failure after the robot has left the dock.
    assert leaves == ['AlwaysFailure'] * 2


def test_forcefailure_is_not_required_in_this_tree():
    assert 'ForceFailure' not in _xml()
    assert '<AlwaysFailure' in _xml()


def test_retry_is_not_rewritten_to_retry_until_successful():
    text = _xml()
    load_tree(text)
    assert 'RetryUntilSuccessful' not in text
    retries = [e for e in ET.fromstring(text).iter() if e.tag == 'Retry']
    assert len(retries) == 3
    assert all(int(e.attrib['num_attempts']) >= 1 for e in retries)
    attempts = {e.attrib['name']: int(e.attrib['num_attempts']) for e in retries}
    assert attempts['GoToStation'] == 2
    assert attempts['ManipulateWithRecovery'] == 3


def test_retry_without_num_attempts_is_rejected():
    elem = ET.fromstring('<Retry><AlwaysFailure/></Retry>')
    try:
        validate_element(elem)
        raise AssertionError('should have failed')
    except LoadError as exc:
        assert 'num_attempts' in str(exc)


def test_alwaysfailure_with_child_is_rejected():
    xml = """
    <root BTCPP_format="4"><BehaviorTree>
      <AlwaysFailure><Sequence/></AlwaysFailure>
    </BehaviorTree></root>
    """
    try:
        load_tree(xml)
        raise AssertionError('should have failed')
    except LoadError as exc:
        assert 'leaf' in str(exc).lower() or 'AlwaysFailure' in str(exc)
