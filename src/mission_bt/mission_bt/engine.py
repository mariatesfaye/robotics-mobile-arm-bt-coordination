"""Subset of BehaviorTree.CPP v4 semantics used by this mission.

engine.py is a test double for BT.CPP v4 semantics; the real tree is
validated by loading process_order.xml in the pinned BT.CPP v4 at first
launch (Phase 3 gate: mission_bt load_tree_v4 / bt_xml_loader load_tree).

AlwaysFailure is a v4 *leaf* (bt_factory.cpp). ForceFailure is a *decorator*
and is not used in process_order.xml. Recovery ends in AlwaysFailure so
Retry re-runs PickAndPlace.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, Dict, List, Optional
import xml.etree.ElementTree as ET


class Status(Enum):
    SUCCESS = 'SUCCESS'
    FAILURE = 'FAILURE'
    RUNNING = 'RUNNING'


class Node:
    def __init__(self, name: str = '') -> None:
        self.name = name
        self.children: List[Node] = []

    def tick(self, bb: Dict) -> Status:
        raise NotImplementedError


class Sequence(Node):
    def tick(self, bb: Dict) -> Status:
        for child in self.children:
            s = child.tick(bb)
            if s != Status.SUCCESS:
                return s
        return Status.SUCCESS


class Fallback(Node):
    def tick(self, bb: Dict) -> Status:
        for child in self.children:
            s = child.tick(bb)
            if s != Status.FAILURE:
                return s
        return Status.FAILURE


class Retry(Node):
    def __init__(self, name: str = '', num_attempts: int = 1) -> None:
        super().__init__(name)
        self.num_attempts = int(num_attempts)

    def tick(self, bb: Dict) -> Status:
        last = Status.FAILURE
        for _ in range(self.num_attempts):
            last = self.children[0].tick(bb)
            if last == Status.SUCCESS:
                return Status.SUCCESS
        return last


class AlwaysFailure(Node):
    def tick(self, bb: Dict) -> Status:
        return Status.FAILURE


class AlwaysSuccess(Node):
    def tick(self, bb: Dict) -> Status:
        return Status.SUCCESS


class Action(Node):
    def __init__(self, name: str, fn: Callable[[Dict], Status], attrs: Optional[Dict] = None):
        super().__init__(name)
        self.fn = fn
        self.attrs = attrs or {}

    def tick(self, bb: Dict) -> Status:
        bb['_node_attrs'] = self.attrs
        return self.fn(bb)


# Retry is RetryNode: tick the child at most num_attempts times, stop on
# SUCCESS. This is a factory registration of that class under the XML id
# "Retry", not a substitution of KeepRunningUntilFailure or an unbounded
# RetryUntilSuccessful(-1). process_order.xml uses <Retry num_attempts="N">.
FACTORY_CONTROLS = {
    'Sequence': Sequence,
    'Fallback': Fallback,
    'Retry': Retry,
}


def parse_tree(xml_text: str, actions: Dict[str, Callable[[Dict], Status]]) -> Node:
    root = ET.fromstring(xml_text)
    bt = root.find('BehaviorTree')
    if bt is None:
        bt = root
    # first element child
    elem = None
    for child in list(bt):
        elem = child
        break
    if elem is None:
        raise ValueError('empty tree')
    return _build(elem, actions)


def _build(elem: ET.Element, actions: Dict[str, Callable[[Dict], Status]]) -> Node:
    tag = elem.tag
    name = elem.attrib.get('name', tag)
    if tag in ('AlwaysFailure',):
        node: Node = AlwaysFailure(name)
    elif tag in ('AlwaysSuccess',):
        node = AlwaysSuccess(name)
    elif tag in FACTORY_CONTROLS:
        kwargs = {}
        if tag == 'Retry':
            kwargs['num_attempts'] = int(
                elem.attrib.get('num_attempts', elem.attrib.get('N', '1'))
            )
            if kwargs['num_attempts'] < 1:
                raise ValueError('Retry num_attempts must be >= 1')
        node = FACTORY_CONTROLS[tag](name=name, **kwargs)
        for child in list(elem):
            node.children.append(_build(child, actions))
    else:
        fn = actions.get(tag)
        if fn is None:
            raise KeyError(f'no action registered for <{tag}>')
        node = Action(name=name, fn=fn, attrs=dict(elem.attrib))
        for child in list(elem):
            node.children.append(_build(child, actions))
    return node
