"""
test_shutdown.py
What:  Tests for ids_experiments/shutdown.py.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import signal
import threading

import pytest

from ids_experiments import shutdown


class FakeContext:
    def __init__(self):
        """Purpose: Starts a live fake context."""
        self.alive = True

    def ok(self):
        """Purpose: Tells whether the fake context is alive."""
        return self.alive


class FakeNode:
    def __init__(self, context=None):
        """Purpose: Builds a fake node on a context."""
        self.context = context or FakeContext()
        self.destroyed = False

    def destroy_node(self):
        """Purpose: Marks the fake node destroyed."""
        self.destroyed = True


def executor_factory(behaviour, log):
    """Purpose: Builds a fake executor class that runs the given behaviour on each spin."""

    class FakeExecutor:
        def __init__(self, context):
            """Purpose: Builds a fake executor on a context."""
            self.context = context
            self.node = None
            self.spins = 0

        def add_node(self, node):
            """Purpose: Adds the node."""
            self.node = node

        def remove_node(self, node):
            """Purpose: Logs the node removal."""
            log.append(("remove", node))

        def shutdown(self, timeout_sec=None):
            """Purpose: Logs the executor shutdown."""
            log.append(("shutdown", self.node))

        def spin_once(self, timeout_sec=None):
            """Purpose: Counts the spin and runs the behaviour."""
            self.spins += 1
            behaviour(self)

    return FakeExecutor


@pytest.fixture
def ros(monkeypatch):
    """Purpose: Fixture: records rclpy init and shutdown calls."""
    state = {"shutdowns": [], "inits": []}
    monkeypatch.setattr(
        shutdown.rclpy, "try_shutdown", lambda context=None: state["shutdowns"].append(context)
    )
    monkeypatch.setattr(shutdown.rclpy, "init", lambda **kw: state["inits"].append(kw))
    return state


def no_signals(signum, handler):
    """Purpose: Stands in for the signal handler setup."""
    pass


def test_init_turns_rclpy_signal_handling_off(ros):
    """Purpose: Checks init turns rclpy signal handling off."""
    shutdown.init(args=["x"], domain_id=20)
    kw = ros["inits"][0]
    # NEGATIVE SPACE
    assert kw["signal_handler_options"] == shutdown.SignalHandlerOptions.NO
    # NEGATIVE SPACE
    assert kw["domain_id"] == 20 and kw["args"] == ["x"]
    shutdown.init()
    # NEGATIVE SPACE
    assert "domain_id" not in ros["inits"][1]


def test_stop_flag_installs_handlers_for_sigint_and_sigterm():
    """Purpose: Checks stop flag installs handlers for sigint and sigterm."""
    installed = {}
    stop = shutdown.StopFlag(install=lambda s, h: installed.update({s: h}))
    # NEGATIVE SPACE
    assert set(installed) == {signal.SIGINT, signal.SIGTERM}
    # NEGATIVE SPACE
    assert not stop.is_set()
    installed[signal.SIGINT](signal.SIGINT, None)
    # NEGATIVE SPACE
    assert stop.is_set()


def test_a_stop_request_ends_the_loop_without_an_exception(ros):
    """Purpose: Checks a stop request ends the loop without an exception."""
    log = []
    stop = shutdown.StopFlag(install=no_signals)

    def behaviour(executor):
        """Purpose: Requests a stop on the third spin."""
        if executor.spins == 3:
            stop.set()

    node = FakeNode()
    shutdown.spin_until_shutdown(node, stop=stop, executor_type=executor_factory(behaviour, log))
    # NEGATIVE SPACE
    assert node.destroyed and ros["shutdowns"] == [node.context]
    # NEGATIVE SPACE
    assert ("remove", node) in log and ("shutdown", node) in log


def test_an_error_after_shutdown_ends_quietly(ros):
    """Purpose: Checks an error after shutdown ends quietly."""
    stop = shutdown.StopFlag(install=no_signals)
    node = FakeNode()

    def behaviour(executor):
        """Purpose: Raises the error rclpy gives after its context is shut down."""
        node.context.alive = False
        raise RuntimeError("Unable to convert call argument")

    shutdown.spin_until_shutdown(node, stop=stop, executor_type=executor_factory(behaviour, []))
    # NEGATIVE SPACE
    assert node.destroyed


def test_an_error_while_running_is_raised_after_cleanup(ros):
    """Purpose: Checks an error while running is raised after cleanup."""
    stop = shutdown.StopFlag(install=no_signals)

    def behaviour(executor):
        """Purpose: Raises a real error."""
        raise RuntimeError("real bug")

    node = FakeNode()
    with pytest.raises(RuntimeError, match="real bug"):
        shutdown.spin_until_shutdown(
            node, stop=stop, executor_type=executor_factory(behaviour, [])
        )
    # NEGATIVE SPACE
    assert node.destroyed and ros["shutdowns"] == [node.context]


def test_external_shutdown_ends_quietly(ros):
    """Purpose: Checks external shutdown ends quietly."""
    stop = shutdown.StopFlag(install=no_signals)

    def behaviour(executor):
        """Purpose: Raises an external shutdown."""
        raise shutdown.ExternalShutdownException()

    node = FakeNode()
    shutdown.spin_until_shutdown(node, stop=stop, executor_type=executor_factory(behaviour, []))
    # NEGATIVE SPACE
    assert node.destroyed


def test_two_contexts_spin_in_parallel_and_both_shut_down(ros):
    """Purpose: Checks two contexts spin in parallel and both shut down."""
    stop = shutdown.StopFlag(install=no_signals)
    seen = set()
    lock = threading.Lock()

    def behaviour(executor):
        """Purpose: Stops once both nodes have spun."""
        with lock:
            seen.add(id(executor.node))
            if len(seen) == 2 and executor.spins > 2:
                stop.set()

    cell, monitor = FakeNode(), FakeNode()
    shutdown.spin_until_shutdown(
        cell, monitor, stop=stop, period=0.001, executor_type=executor_factory(behaviour, [])
    )
    # NEGATIVE SPACE
    assert cell.destroyed and monitor.destroyed
    # NEGATIVE SPACE
    assert ros["shutdowns"] == [cell.context, monitor.context]
