"""Fault injection is outside the BT dependency graph."""

import pathlib


def test_bt_package_xml_does_not_depend_on_fault_injection():
    xml = pathlib.Path(__file__).resolve().parents[2] / 'mission_bt' / 'package.xml'
    text = xml.read_text(encoding='utf-8')
    assert '<depend>fault_injection</depend>' not in text
    assert '<exec_depend>fault_injection</exec_depend>' not in text


def test_executor_does_not_import_fault_injection():
    src = (
        pathlib.Path(__file__).resolve().parents[2]
        / 'mission_bt'
        / 'mission_bt'
        / 'executor.py'
    )
    text = src.read_text(encoding='utf-8')
    assert 'import fault_injection' not in text
    assert 'from fault_injection' not in text


def test_bt_tree_has_no_inject_nodes():
    tree = (
        pathlib.Path(__file__).resolve().parents[2]
        / 'mission_bt'
        / 'trees'
        / 'process_order.xml'
    )
    text = tree.read_text(encoding='utf-8')
    assert 'InjectFault' not in text
    assert 'AlwaysFailure' in text
    assert 'num_attempts="3"' in text
    assert 'num_attempts="2"' in text
