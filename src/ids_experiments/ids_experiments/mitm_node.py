"""
mitm_node.py
What:  The setpoint man-in-the-middle: forwards /plc/reference to /robot/reference, falsifying it
       during scheduled attacks, publishes the ground truth and, when the scenario asks, hides the
       torque evidence (TorqueCover).
Core:  stamp_of
Shell: SetpointMitm, main
"""

import numpy as np
from rclpy.node import Node

from ids_attacks.cover import IIWA_KD, IIWA_KP, TorqueCover
from ids_attacks.library import AttackSchedule
from ids_experiments.reports import NodeReport
from ids_experiments.scenario import load_scenario
from ids_experiments.shutdown import init, spin_until_shutdown, StopFlag
from ids_interfaces.msg import AttackTruth, JointMeasurement, JointReference
from testbed_params import load

PARAMS = load("ids_experiments", "mitm_node")
ROS = load("common", "ros")
UNITS = load("common", "units")


def stamp_of(msg):
    """
    Purpose:    Turns a header stamp into seconds.
    Input:      msg, any ROS message with header.stamp.
    Output:     float s.
    Complexity: O(1).
    Hazards:    None.
    """
    return msg.header.stamp.sec + msg.header.stamp.nanosec * UNITS.ns_to_s


class SetpointMitm(Node):
    """ROS node between the PLC and the robot that applies the attack schedule."""

    def __init__(self):
        """
        Purpose:    Reads the scenario, topics and controller gains from ROS parameters and creates
                    the forwarding and, if needed, the measurement relay.
        Input:      None; ROS parameters scenario_file, topics, kp, kd, reference_hold (s),
                    report_file.
        Output:     None.
        Complexity: O(attacks).
        Hazards:    A missing or invalid scenario file raises during start-up.
        """
        super().__init__("mitm")
        self.declare_parameter("scenario_file", "")
        self.declare_parameter("input_topic", "/plc/reference")
        self.declare_parameter("output_topic", "/robot/reference")
        self.declare_parameter("truth_topic", "/attack/truth")
        self.declare_parameter("measurement_input", "/robot/measurement_raw")
        self.declare_parameter("measurement_output", "/robot/measurement")
        self.declare_parameter("kp", list(IIWA_KP))
        self.declare_parameter("kd", list(IIWA_KD))
        self.declare_parameter("reference_hold", PARAMS.reference_hold_s)
        self.declare_parameter("report_file", "")
        path = self.get_parameter("scenario_file").value
        scenario = load_scenario(path) if path else None
        self._schedule = AttackSchedule(scenario.attacks if scenario else ())
        self._cover = None
        self._t0 = None
        self._last = None
        self.report = NodeReport(
            self.get_parameter("report_file").value,
            "mitm",
            {
                "scenario": scenario.name if scenario else "",
                "input_topic": self.get_parameter("input_topic").value,
                "output_topic": self.get_parameter("output_topic").value,
            },
        )
        self._output = self.create_publisher(
            JointReference, self.get_parameter("output_topic").value, ROS.stream_qos_depth
        )
        self._truth = self.create_publisher(
            AttackTruth, self.get_parameter("truth_topic").value, ROS.stream_qos_depth
        )
        self._input = self.create_subscription(
            JointReference,
            self.get_parameter("input_topic").value,
            self._forward,
            ROS.stream_qos_depth,
        )
        if scenario is not None and scenario.cover_torque:
            self._cover = TorqueCover(
                self.get_parameter("kp").value,
                self.get_parameter("kd").value,
                self.get_parameter("reference_hold").value,
            )
            self._measurement = self.create_publisher(
                JointMeasurement,
                self.get_parameter("measurement_output").value,
                ROS.stream_qos_depth,
            )
            self.create_subscription(
                JointMeasurement,
                self.get_parameter("measurement_input").value,
                self._relay,
                ROS.stream_qos_depth,
            )
            self.get_logger().info("torque-report cover active: relaying measurements")
        for a in self._schedule.attacks:
            joints = " ".join(f"a{j + 1}" for j in a.joints)
            self.get_logger().info(
                f"event {a.event_id}: {a.kind} on {joints}, magnitude {a.magnitude}, "
                f"{a.start:.1f}-{a.end:.1f} s after the first reference"
            )
        if not self._schedule.attacks:
            self.get_logger().info("no attacks scheduled: forwarding transparently")

    def _forward(self, msg):
        """
        Purpose:    Forwards one trusted reference, falsified if an attack is active, and publishes
                    its truth.
        Input:      msg JointReference.
        Output:     None.
        Complexity: O(dof + history).
        Hazards:    Sample times are measured from the first reference received.
        """
        self.report.count("received_trusted")
        stamp = stamp_of(msg)
        if self._t0 is None:
            self._t0 = stamp
        t = stamp - self._t0
        position, velocity, acceleration, truth = self._schedule.apply(
            t, msg.position, msg.velocity, msg.acceleration
        )
        if self._cover is not None:
            self._cover.remember(
                msg.seq,
                stamp,
                position - np.asarray(msg.position),
                velocity - np.asarray(msg.velocity),
            )
        out = JointReference()
        out.header = msg.header
        out.seq = msg.seq
        out.position = position.tolist()
        out.velocity = velocity.tolist()
        out.acceleration = acceleration.tolist()
        out.payload_context = msg.payload_context
        out.payload_mass = msg.payload_mass
        self._output.publish(out)
        self.report.count("forwarded")
        if truth.attack_active:
            self.report.count("forwarded_tampered")
        self.report.observe("output_subscribers", self._output.get_subscription_count())
        self.report.observe("input_publishers", self._input.get_publisher_count())
        self.report.maybe_write()
        report = AttackTruth()
        report.header = msg.header
        report.implant_active = True
        report.attack_active = truth.attack_active
        report.kind = truth.kind
        report.joint_mask = list(truth.joint_mask)
        report.magnitude = float(truth.magnitude)
        report.event_id = int(truth.event_id)
        self._truth.publish(report)
        if truth.attack_active != self._last:
            self._last = truth.attack_active
            if truth.attack_active:
                self.get_logger().warn(f"event {truth.event_id} active at t={t:.2f} s")
            elif t > 0.0:
                self.get_logger().info(f"transparent at t={t:.2f} s")

    def _relay(self, msg):
        """
        Purpose:    Rewrites the reported torque of one measurement and republishes it.
        Input:      msg JointMeasurement.
        Output:     None.
        Complexity: O(dof).
        Hazards:    Only created when the scenario sets cover_torque.
        """
        msg.effort_applied = self._cover.falsify(
            msg.effort_applied, msg.reference_seq, stamp_of(msg)
        ).tolist()
        self._measurement.publish(msg)
        self.report.count("measurements_falsified")


def main(args=None):
    """
    Purpose:    Entry point: runs the MitM until SIGINT or SIGTERM and writes the final report.
    Input:      args list or None.
    Output:     None.
    Complexity: Runs until stopped.
    Hazards:    The final report is written even when spinning fails.
    """
    init(args=args)
    stop = StopFlag()
    node = SetpointMitm()
    try:
        spin_until_shutdown(node, stop=stop)
    finally:
        node.report.write(final=True)
