"""HW3: the demo_nodes_cpp talker/listener pair (ROS nodes, topics)."""

import time

import pytest


@pytest.mark.ros
def test_talker_listener_exchange_messages(stack):
    stack.start(['ros2', 'run', 'demo_nodes_cpp', 'listener'], name='listener')
    stack.start(['ros2', 'run', 'demo_nodes_cpp', 'talker'], name='talker')
    listener = stack.procs[0]

    deadline = time.monotonic() + 30
    while time.monotonic() < deadline and listener.log().count("I heard: [Hello World:") < 3:
        time.sleep(0.5)
    heard = listener.log().count("I heard: [Hello World:")
    assert heard >= 3, f'listener heard {heard} messages:\n{listener.tail()}'


@pytest.mark.ros
def test_nodes_and_topics_are_visible(stack, probe):
    stack.start(['ros2', 'run', 'demo_nodes_cpp', 'talker'], name='talker')
    assert probe.wait_for_topic('/chatter', timeout=30)
    deadline = time.monotonic() + 30
    names = set()
    while time.monotonic() < deadline and 'talker' not in names:
        names = {n for n, _ in probe.node.get_node_names_and_namespaces()}
        time.sleep(0.2)
    assert 'talker' in names
