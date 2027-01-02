"""
test_supervisor_node.py
What:  Tests for ids_bringup/supervisor_node.py: the topics it listens to on the cell network.
Core:  none
Shell: pytest test functions
"""

import rclpy

from ids_bringup.supervisor_node import RunSupervisor


def test_run_clock_follows_the_stream_of_the_cell_network():
    """Purpose: Checks the run starts on the gateway's reference, not on the monitor-only one."""
    rclpy.init()
    try:
        node = RunSupervisor()
        topics = {s.topic_name for s in node.subscriptions}
        node.destroy_node()
    finally:
        rclpy.shutdown()
    # NEGATIVE SPACE
    assert "/robot/reference" in topics
    # NEGATIVE SPACE
    assert "/plc/reference" not in topics
