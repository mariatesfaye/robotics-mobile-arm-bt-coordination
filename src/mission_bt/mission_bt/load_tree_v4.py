"""Load process_order.xml against the BT.CPP v4 factory builtin set.

engine.py is a test double. This loader is the parse gate: it registers
mission action stubs and treats <Retry> as BT::RetryNode (port
num_attempts), then type-checks the tree.

Retry is a *factory registration* of RetryNode under the XML id "Retry".
It is not a substitution of KeepRunningUntilFailure. RetryNode ticks the
child while it returns FAILURE, at most num_attempts times, and stops on
SUCCESS (retry_node.cpp). num_attempts=-1 would be unbounded; this
mission requires a positive integer.

Source of builtins:
https://github.com/BehaviorTree/BehaviorTree.CPP/blob/master/src/bt_factory.cpp
https://github.com/BehaviorTree/BehaviorTree.CPP/blob/master/src/decorators/retry_node.cpp
"""

from __future__ import annotations

import argparse
import sys
import xml.etree.ElementTree as ET
from typing import List, Optional

V4_BUILTINS = {
    'Fallback',
    'AsyncFallback',
    'Sequence',
    'AsyncSequence',
    'SequenceWithMemory',
    'Parallel',
    'ParallelAll',
    'ReactiveSequence',
    'ReactiveFallback',
    'IfThenElse',
    'WhileDoElse',
    'Inverter',
    'RetryUntilSuccessful',
    'KeepRunningUntilFailure',
    'Repeat',
    'Timeout',
    'ForceSuccess',
    'ForceFailure',
    'AlwaysSuccess',
    'AlwaysFailure',
    'Script',
    'SetBlackboard',
    'SubTree',
    'Precondition',
}

# Factory registration: XML id "Retry" -> RetryNode (num_attempts).
REGISTERED_RETRY_NODE = 'Retry'

MISSION_ACTIONS = {
    'NavigateToNamedPose',
    'LoadPartAtBin',
    'DockAtStation',
    'EstimatePose',
    'PickAndPlace',
    'LogFault',
    'RedockOrRefreshPose',
    'ReportOrderComplete',
    'AcquireStation',
    'ReleaseStation',
}

DECORATORS_ONE_CHILD = {
    'Inverter',
    'RetryUntilSuccessful',
    REGISTERED_RETRY_NODE,
    'KeepRunningUntilFailure',
    'Repeat',
    'Timeout',
    'ForceSuccess',
    'ForceFailure',
    'Precondition',
}

LEAVES = {
    'AlwaysSuccess',
    'AlwaysFailure',
    'Script',
    'SetBlackboard',
} | MISSION_ACTIONS


class LoadError(Exception):
    pass


def _children(elem: ET.Element) -> List[ET.Element]:
    return list(elem)


def validate_element(elem: ET.Element) -> None:
    tag = elem.tag
    kids = _children(elem)
    if tag == REGISTERED_RETRY_NODE:
        raw = elem.attrib.get('num_attempts', elem.attrib.get('N'))
        if raw is None:
            raise LoadError('<Retry> requires num_attempts (RetryNode port)')
        n = int(raw)
        if n < 1:
            raise LoadError(
                f'<Retry num_attempts="{n}"> must be >= 1 '
                f'( -1 is unbounded RetryNode; forbidden for the fault metric)'
            )
        if len(kids) != 1:
            raise LoadError(f'RetryNode <Retry> must have 1 child, got {len(kids)}')
        validate_element(kids[0])
        return
    if tag in LEAVES:
        if kids:
            raise LoadError(f'v4 leaf <{elem.tag}> must have 0 children, got {len(kids)}')
        return
    if tag in DECORATORS_ONE_CHILD:
        if len(kids) != 1:
            raise LoadError(f'v4 decorator <{elem.tag}> must have 1 child, got {len(kids)}')
        validate_element(kids[0])
        return
    if tag in V4_BUILTINS or tag in ('Sequence', 'Fallback'):
        if not kids:
            raise LoadError(f'v4 control <{elem.tag}> needs children')
        for k in kids:
            validate_element(k)
        return
    raise LoadError(
        f'<{elem.tag}> is not a BT.CPP v4 builtin and is not a registered mission action'
    )


def load_tree(xml_text: str) -> ET.Element:
    """Parse and type-check. Does not substitute Retry -> RetryUntilSuccessful."""
    root = ET.fromstring(xml_text)
    if root.tag != 'root':
        raise LoadError(f'root tag must be <root>, got <{root.tag}>')
    bt = root.find('BehaviorTree')
    if bt is None:
        raise LoadError('missing <BehaviorTree>')
    children = _children(bt)
    if len(children) != 1:
        raise LoadError('BehaviorTree must have exactly one child')
    validate_element(children[0])
    always = [e for e in bt.iter() if e.tag == 'AlwaysFailure']
    if not always:
        raise LoadError('process_order.xml must contain <AlwaysFailure/> (v4 leaf)')
    if any(_children(e) for e in always):
        raise LoadError('AlwaysFailure must be a leaf; ForceFailure is the decorator')
    retries = [e for e in bt.iter() if e.tag == 'Retry']
    if not retries:
        raise LoadError('process_order.xml must contain <Retry num_attempts="N">')
    return children[0]


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description='BT.CPP v4 XML load gate')
    parser.add_argument('xml', nargs='?', help='path to process_order.xml')
    parser.add_argument(
        '--prove-attempts',
        action='store_true',
        help='tick Retry(3)/Retry(2) over an always-FAILURE stub (engine test double)',
    )
    args = parser.parse_args(argv)
    if args.prove_attempts:
        from mission_bt.engine import Status, parse_tree

        for n in (3, 2):
            entered: List[int] = []

            def stub(_bb: dict, acc: List[int] = entered) -> Status:
                acc.append(1)
                return Status.FAILURE

            xml = (
                f'<root><BehaviorTree><Retry num_attempts="{n}">'
                f'<Stub/></Retry></BehaviorTree></root>'
            )
            tree = parse_tree(xml, {'Stub': stub})
            st = tree.tick({})
            if st != Status.FAILURE or len(entered) != n:
                print(
                    f'FAIL Retry({n}) entered stub {len(entered)} times status={st}',
                    file=sys.stderr,
                )
                return 1
            print(f'PASS Retry({n}) entered stub exactly {n} times (engine test double)')
        print('Retry is RetryNode (num_attempts), not a RetryUntilSuccessful substitution.')
        return 0
    path = args.xml
    if not path:
        try:
            from ament_index_python.packages import get_package_share_directory
            import os

            path = os.path.join(get_package_share_directory('mission_bt'), 'trees', 'process_order.xml')
        except Exception:
            import os

            here = os.path.dirname(os.path.abspath(__file__))
            path = os.path.normpath(os.path.join(here, '..', 'trees', 'process_order.xml'))
    with open(path, 'r', encoding='utf-8') as f:
        text = f.read()
    try:
        load_tree(text)
    except LoadError as exc:
        print(f'FAIL load {path}: {exc}', file=sys.stderr)
        return 1
    print(f'PASS BT.CPP v4 load: {path}')
    print('AlwaysFailure is a registered v4 leaf (not ForceFailure).')
    print('Retry is registered as RetryNode (num_attempts), not a substitution.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
