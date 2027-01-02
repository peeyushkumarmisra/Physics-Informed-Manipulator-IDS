"""
test_monitor_bridge.py
What:  Tests for ids_bringup/monitor_bridge.py and ids_bringup/monitor.py.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import os

import pytest

from ids_bringup.monitor_bridge import Counter, load_routes, parse_routes, Route

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "..", "config", "monitor_bridge.yaml")


def test_shipped_routes_carry_measurements_out_and_alarms_back():
    """Purpose: Checks shipped routes carry measurements out and alarms back."""
    domain, routes = load_routes(CONFIG)
    # NEGATIVE SPACE
    assert domain == 20
    by_topic = {r.topic: r for r in routes}
    # NEGATIVE SPACE
    assert by_topic["/robot/measurement"] == Route(
        "/robot/measurement", "ids_interfaces/msg/JointMeasurement", "monitor", 100, False
    )
    # NEGATIVE SPACE
    assert by_topic["/robot_description"].latched and by_topic["/robot_description"].depth == 1
    # NEGATIVE SPACE: a latched subscription would never match Gazebo's volatile clock.
    assert by_topic["/clock"].to == "monitor" and not by_topic["/clock"].latched
    for topic in ("/ids/alarm", "/ids_thesis/alarm"):
        # NEGATIVE SPACE
        assert by_topic[topic].to == "cell" and by_topic[topic].latched
        # NEGATIVE SPACE
        assert by_topic[topic].source == "monitor"
    # NEGATIVE SPACE
    assert "/plc/reference" not in by_topic
    # NEGATIVE SPACE
    assert all(not r.topic.startswith("/attack") for r in routes)


def route(**kw):
    """Purpose: Builds one bridge route."""
    return dict({"topic": "/a", "type": "std_msgs/msg/Bool", "to": "cell"}, **kw)


@pytest.mark.parametrize(
    "data,message",
    [
        ([], "mapping"),
        ({"routes": []}, "at least one route"),
        ({"monitor_domain": 300, "routes": [route()]}, "monitor_domain"),
        ({"routes": [route(topic="a")]}, "absolute"),
        ({"routes": [route(type="Bool")]}, "package/msg/Name"),
        ({"routes": [route(to="both")]}, "to must be"),
        ({"routes": [route(depth=0)]}, "depth"),
        ({"routes": [route(latched="yes")]}, "latched"),
        ({"routes": [route(), route(to="monitor")]}, "routed twice"),
        ({"routes": [route(extra=1)]}, "unknown keys"),
        ({"routes": ["x"]}, "mapping"),
        ({"other": 1, "routes": [route()]}, "unknown keys"),
    ],
)
def test_invalid_configs(data, message):
    """Purpose: Checks invalid configs."""
    with pytest.raises(ValueError, match=message):
        parse_routes(data)


def test_counter_line():
    """Purpose: Checks counter line."""
    c = Counter([Route("/a", "p/msg/A", "cell"), Route("/b", "p/msg/B", "monitor")])
    c.add("/a")
    c.add("/a")
    # NEGATIVE SPACE
    assert c.line() == "/a 2, /b 0"
