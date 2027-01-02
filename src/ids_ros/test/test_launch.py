"""
test_launch.py
What:  Tests for launch/ids.launch.py: which programs each run mode starts, who may write the alarm
       coil, and that a calibration launch ends by itself.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import importlib.util
import os
import time

from launch import LaunchContext, LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, RegisterEventHandler
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH_FILE = os.path.join(HERE, "..", "launch", "ids.launch.py")


class FakeNode(ExecuteProcess):
    """Records the arguments of a launch_ros Node without starting it."""

    def __init__(self, **kwargs):
        """Purpose: Keeps the node arguments."""
        super().__init__(cmd=["true"])
        self.kwargs = kwargs


@pytest.fixture
def launch_file(monkeypatch):
    """Purpose: Loads the launch file with a fake Node and a fixed share folder."""
    spec = importlib.util.spec_from_file_location("ids_launch", LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "Node", FakeNode)
    monkeypatch.setattr(module, "get_package_share_directory", lambda _: "/share")
    return module


def actions(module, **arguments):
    """Purpose: Returns the actions for one set of launch arguments, split by kind."""
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "run_mode": "armed",
            "thesis": "true",
            "replica": "true",
            "pause_plc": "false",
            "plc_host": "10.203.20.20",
        }
    )
    context.launch_configurations.update(arguments)
    out = module._nodes(context)
    nodes = [a for a in out if isinstance(a, FakeNode)]
    return nodes, [a for a in out if isinstance(a, RegisterEventHandler)]


def replica_of(nodes):
    """Purpose: Returns the parameters of the single replica node."""
    found = [n.kwargs for n in nodes if n.kwargs["executable"] == "ids_replica"]
    # NEGATIVE SPACE
    assert len(found) == 1
    return found[0]["parameters"][0]


def test_armed_ids_gets_the_reference_and_leaves_the_plc_running(launch_file):
    """Purpose: Checks armed mode starts both instances and a replica that never pauses the PLC."""
    nodes, handlers = actions(launch_file)
    # NEGATIVE SPACE
    assert [n.kwargs["executable"] for n in nodes] == ["ids_node", "ids_node", "ids_replica"]
    # NEGATIVE SPACE
    assert replica_of(nodes)["write_alarm_coil"] is False
    # NEGATIVE SPACE
    assert handlers == []


def test_halt_test_lets_the_alarm_pause_the_plc(launch_file):
    """Purpose: Checks pause_plc:=true makes the armed replica write the alarm coil."""
    nodes, _ = actions(launch_file, pause_plc="true")
    # NEGATIVE SPACE
    assert replica_of(nodes)["write_alarm_coil"] is True


def test_calibration_gets_the_reference_but_never_writes_the_alarm_coil(launch_file):
    """Purpose: Checks calibrate mode also starts the replica, without the alarm coil."""
    nodes, handlers = actions(launch_file, run_mode="calibrate", pause_plc="true")
    # NEGATIVE SPACE
    assert replica_of(nodes)["write_alarm_coil"] is False
    # NEGATIVE SPACE
    assert len(handlers) == 2


def test_replica_can_be_switched_off(launch_file):
    """Purpose: Checks replica:=false starts only the IDS nodes in both modes."""
    for mode in ("armed", "calibrate"):
        nodes, handlers = actions(launch_file, run_mode=mode, replica="false")
        # NEGATIVE SPACE
        assert {n.kwargs["executable"] for n in nodes} == {"ids_node"}
        # NEGATIVE SPACE
        assert handlers == []


def test_calibration_launch_ends_after_the_last_ids_node(launch_file):
    """Purpose: Checks the launch outlives the first node and stops the replica after the last."""
    first = ExecuteProcess(cmd=["true"])
    last = ExecuteProcess(cmd=["sleep", "1"])
    replica = ExecuteProcess(cmd=["sleep", "60"])
    service = LaunchService()
    service.include_launch_description(
        LaunchDescription([first, last, replica, *launch_file._stop_after([first, last])])
    )
    started = time.monotonic()
    service.run()
    # NEGATIVE SPACE
    assert 1.0 <= time.monotonic() - started < 30.0
    # NEGATIVE SPACE
    assert last.return_code == 0
