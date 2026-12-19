"""
shutdown.py
What:  Clean start and stop for every node: rclpy without its own signal handlers, a stop flag set
       by SIGINT and SIGTERM, and executors that spin until the flag is set and are then torn down
       in order.
Core:  none
Shell: init, StopFlag, spin_until_shutdown, _spin
"""

import signal
import threading

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from testbed_params import load

PARAMS = load("ids_experiments", "shutdown")

STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM)


def init(args=None, context=None, domain_id=None):
    """
    Purpose:    Starts rclpy without its signal handlers, so StopFlag decides when a node stops.
    Input:      args list or None; context rclpy Context or None; domain_id int or None.
    Output:     None.
    Complexity: O(1).
    Hazards:    RuntimeError from rclpy if the context is already initialised.
    """
    kwargs = {"args": args, "context": context, "signal_handler_options": SignalHandlerOptions.NO}
    if domain_id is not None:
        kwargs["domain_id"] = int(domain_id)
    rclpy.init(**kwargs)


class StopFlag:
    """A thread-safe flag set by the stop signals or by the program itself."""

    def __init__(self, signals=STOP_SIGNALS, install=signal.signal):
        """
        Purpose:    Installs the signal handlers.
        Input:      signals tuple of signal numbers; install callable, signal.signal or a test
                    stand-in.
        Output:     None.
        Complexity: O(len(signals)).
        Hazards:    Must run in the main thread when install is signal.signal.
        """
        self._event = threading.Event()
        for s in signals:
            install(s, self._handle)

    def _handle(self, signum, frame):
        """
        Purpose:    Signal handler: sets the flag.
        Input:      signum int; frame frame object (unused).
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self._event.set()

    def set(self):
        """
        Purpose:    Sets the flag from code.
        Input:      None.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self._event.set()

    def is_set(self):
        """
        Purpose:    Tells whether a stop was requested.
        Input:      None.
        Output:     bool.
        Complexity: O(1).
        Hazards:    None.
        """
        return self._event.is_set()


def _spin(executor, node, stop, period, errors):
    """
    Purpose:    Spins one executor until stop or context shutdown, collecting unexpected errors.
    Input:      executor rclpy Executor; node rclpy Node; stop StopFlag; period float s; errors
                list, appended to.
    Output:     None; always sets stop when it returns.
    Complexity: O(1) memory; runs until stopped.
    Hazards:    RuntimeError during a normal shutdown is swallowed; other runtime errors are
                recorded.
    """
    try:
        while not stop.is_set() and node.context.ok():
            executor.spin_once(timeout_sec=period)
    except ExternalShutdownException:
        pass
    except RuntimeError as e:
        if node.context.ok() and not stop.is_set():
            errors.append(e)
    finally:
        stop.set()


def spin_until_shutdown(
    *nodes, stop=None, period=PARAMS.period_s, executor_type=SingleThreadedExecutor
):
    """
    Purpose:    Runs each node on its own executor (first in this thread, the rest in daemon
                threads) and shuts everything down cleanly.
    Input:      nodes rclpy Node...; stop StopFlag or None; period float s; executor_type Executor
                class.
    Output:     None.
    Complexity: O(nodes) threads and memory.
    Hazards:    Re-raises the first error a spin loop recorded; threads that do not stop within the
                join timeout are abandoned.
    """
    stop = stop or StopFlag()
    executors = []
    for node in nodes:
        executor = executor_type(context=node.context)
        executor.add_node(node)
        executors.append(executor)
    errors = []
    threads = [
        threading.Thread(target=_spin, args=(e, n, stop, period, errors), daemon=True)
        for e, n in zip(executors[1:], nodes[1:])
    ]
    try:
        for t in threads:
            t.start()
        _spin(executors[0], nodes[0], stop, period, errors)
    finally:
        stop.set()
        for t in threads:
            t.join(timeout=PARAMS.join_timeout_s)
        for executor, node in zip(executors, nodes):
            executor.remove_node(node)
            executor.shutdown(timeout_sec=PARAMS.executor_timeout_s)
            node.destroy_node()
        for node in nodes:
            rclpy.try_shutdown(context=node.context)
    if errors:
        raise errors[0]
