"""
spoof_node.py
What:  The /joint_states spoofer: publishes falsified joint states, following the trusted reference
       when it can hear it and a fixed blind pose when it cannot.
Core:  none (logic in rogue.py)
Shell: JointStateSpoofer, main
"""

from rclpy.node import Node
from sensor_msgs.msg import JointState

from ids_attacks.library import AttackSchedule
from ids_experiments.reports import NodeReport
from ids_experiments.rogue import blind_position, HOME, JOINT_NAMES, MARK, spoofed_state, stamp_of
from ids_experiments.scenario import load_scenario
from ids_experiments.shutdown import init, spin_until_shutdown, StopFlag
from ids_interfaces.msg import JointReference
from testbed_params import load

PARAMS = load("ids_experiments", "spoof_node")
ROS = load("common", "ros")


class JointStateSpoofer(Node):
    """ROS node that writes spoofed JointState messages at a fixed rate."""

    def __init__(self):
        """
        Purpose:    Reads the scenario and topics from ROS parameters, then creates the publisher,
                    the trusted-reference subscription and the timer.
        Input:      None; ROS parameters scenario_file, listen_topic, output_topic, rate (Hz),
                    blind, home (rad), report_file.
        Output:     None.
        Complexity: O(attacks) to load the scenario.
        Hazards:    A missing or invalid scenario file raises during start-up.
        """
        super().__init__("joint_states_spoof")
        self.declare_parameter("scenario_file", "")
        self.declare_parameter("listen_topic", "/plc/reference")
        self.declare_parameter("output_topic", "/joint_states")
        self.declare_parameter("rate", PARAMS.rate_hz)
        self.declare_parameter("blind", False)
        self.declare_parameter("home", list(HOME))
        self.declare_parameter("report_file", "")
        path = self.get_parameter("scenario_file").value
        scenario = load_scenario(path) if path else None
        attacks = scenario.attacks if scenario else ()
        self._schedule = AttackSchedule(attacks)
        self._blind_q = blind_position(self.get_parameter("home").value, attacks)
        self._blind = bool(self.get_parameter("blind").value)
        self._t0 = None
        self._last = None
        self.report = NodeReport(
            self.get_parameter("report_file").value,
            "spoof",
            {
                "scenario": scenario.name if scenario else "",
                "output_topic": self.get_parameter("output_topic").value,
            },
        )
        self._out = self.create_publisher(
            JointState, self.get_parameter("output_topic").value, ROS.event_qos_depth
        )
        self._listen = self.create_subscription(
            JointReference,
            self.get_parameter("listen_topic").value,
            self._on_trusted,
            ROS.stream_qos_depth,
        )
        self.create_timer(1.0 / float(self.get_parameter("rate").value), self._tick)
        self.get_logger().warn(
            f"spoofer up: publishing on " f"{self.get_parameter('output_topic').value}"
        )

    def _on_trusted(self, msg):
        """
        Purpose:    Keeps the latest trusted reference and its start time.
        Input:      msg JointReference.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        if self._t0 is None:
            self._t0 = stamp_of(msg)
        self._last = msg
        self.report.count("received_trusted")

    def _tick(self):
        """
        Purpose:    Publishes one spoofed JointState (following or blind) and updates the report.
        Input:      None (timer callback).
        Output:     None.
        Complexity: O(dof + attacks).
        Hazards:    Publishes nothing when not blind and no trusted reference was heard yet.
        """
        q = None
        msg = JointState()
        if self._last is not None:
            q = spoofed_state(self._schedule, stamp_of(self._last) - self._t0, self._last.position)
            msg.header.stamp = self._last.header.stamp
        elif self._blind:
            q = self._blind_q
        if q is not None:
            msg.header.frame_id = MARK
            msg.name = list(JOINT_NAMES)
            msg.position = q.tolist()
            msg.velocity = [0.0] * len(JOINT_NAMES)
            self._out.publish(msg)
            self.report.count("spoofed")
        self.report.observe("output_subscribers", self._out.get_subscription_count())
        self.report.observe("listen_publishers", self._listen.get_publisher_count())
        self.report.maybe_write()


def main(args=None):
    """
    Purpose:    Entry point: runs the spoofer until SIGINT or SIGTERM and writes the final report.
    Input:      args list or None, ROS arguments.
    Output:     None.
    Complexity: Runs until stopped.
    Hazards:    The final report is written even when spinning fails.
    """
    init(args=args)
    stop = StopFlag()
    node = JointStateSpoofer()
    try:
        spin_until_shutdown(node, stop=stop)
    finally:
        node.report.write(final=True)
