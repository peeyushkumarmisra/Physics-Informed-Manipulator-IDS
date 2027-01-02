"""
supervisor_node.py
What:  The run supervisor node: counts references, measurements and IDS status for one run, prints
       progress and writes summary.yaml when the run is complete, times out or is interrupted.
Core:  stamp_of
Shell: RunSupervisor, main
"""

import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import yaml

from ids_bringup.cell import ROBOT_REFERENCE
from ids_bringup.monitor import EFFORT_LIMITS, RunMonitor
from ids_interfaces.msg import IdsStatus, JointMeasurement, JointReference
from testbed_params import load

PARAMS = load("ids_bringup", "supervisor_node")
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


class RunSupervisor(Node):
    """ROS node that feeds a RunMonitor and ends the run."""

    def __init__(self):
        """
        Purpose:    Reads the run settings from ROS parameters and subscribes to the reference, the
                    measurement and each IDS status topic.
        Input:      None; ROS parameters duration (s), summary_file, start_timeout (s),
                    progress_period (s), namespaces, effort_limits (N*m), saturation_warning
                    (fraction), measurement_topic.
        Output:     None.
        Complexity: O(namespaces).
        Hazards:    None.
        """
        super().__init__("run_supervisor")
        self.declare_parameter("duration", PARAMS.duration_s)
        self.declare_parameter("summary_file", "")
        self.declare_parameter("start_timeout", PARAMS.start_timeout_s)
        self.declare_parameter("progress_period", PARAMS.progress_period_s)
        self.declare_parameter("namespaces", ["ids", "ids_thesis"])
        self.declare_parameter("effort_limits", list(EFFORT_LIMITS))
        self.declare_parameter("saturation_warning", PARAMS.saturation_warning)
        namespaces = list(self.get_parameter("namespaces").value)
        self.monitor = RunMonitor(
            self.get_parameter("duration").value,
            namespaces,
            self.get_parameter("effort_limits").value,
            self.get_parameter("saturation_warning").value,
        )
        self.status = None
        self._summary_file = self.get_parameter("summary_file").value
        self._start_timeout = self.get_parameter("start_timeout").value
        self._period = self.get_parameter("progress_period").value
        self._next_progress = self._period
        self._started = time.monotonic()
        # The gateway's stream: the trusted /plc/reference stays on the monitor network.
        self.create_subscription(
            JointReference, ROBOT_REFERENCE, self._on_reference, ROS.stream_qos_depth
        )
        self.declare_parameter("measurement_topic", "/robot/measurement")
        self.create_subscription(
            JointMeasurement,
            self.get_parameter("measurement_topic").value,
            self._on_measurement,
            ROS.stream_qos_depth,
        )
        for ns in namespaces:
            self.create_subscription(
                IdsStatus,
                f"/{ns}/status",
                lambda msg, ns=ns: self._on_status(ns, msg),
                ROS.stream_qos_depth,
            )
        self.get_logger().info(
            f"run lasts {self.monitor.duration:.0f} s after the first " "reference"
        )

    def _on_reference(self, msg):
        """
        Purpose:    Counts one reference, logs progress and finishes the run when its duration is
                    reached.
        Input:      msg JointReference.
        Output:     None.
        Complexity: O(namespaces) when it logs, O(1) otherwise.
        Hazards:    Ignored after the run has finished.
        """
        if self.status is not None:
            return
        done = self.monitor.on_reference(stamp_of(msg))
        if self.monitor.elapsed >= self._next_progress:
            self._next_progress += self._period
            self.get_logger().info(self.monitor.progress())
        if done:
            self.finish("complete")

    def _on_measurement(self, msg):
        """
        Purpose:    Passes one measurement to the monitor.
        Input:      msg JointMeasurement.
        Output:     None.
        Complexity: O(dof).
        Hazards:    None.
        """
        self.monitor.on_measurement(msg.effort_applied, msg.halted, stamp_of(msg))

    def _on_status(self, namespace, msg):
        """
        Purpose:    Passes one IDS status message to the monitor.
        Input:      namespace str; msg IdsStatus.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self.monitor.on_status(namespace, stamp_of(msg), msg.mode, msg.alarm)

    def check_timeout(self):
        """
        Purpose:    Ends the run as no_reference when no reference arrived within the start
                    timeout.
        Input:      None.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        if (
            self.status is None
            and not self.monitor.started
            and time.monotonic() - self._started > self._start_timeout
        ):
            self.finish("no_reference")

    def finish(self, status):
        """
        Purpose:    Records the final status, writes the summary file and logs its warnings.
        Input:      status str.
        Output:     None.
        Complexity: O(namespaces).
        Hazards:    OSError if the summary file cannot be written.
        """
        self.status = status
        summary = self.monitor.summary(status)
        if self._summary_file:
            with open(self._summary_file, "w") as f:
                yaml.safe_dump(summary, f, sort_keys=False)
        for warning in summary["warnings"]:
            self.get_logger().warn(warning)
        self.get_logger().info(f"run {status}: {self.monitor.progress()}")


def main(args=None):
    """
    Purpose:    Entry point: spins until the run ends and returns its exit code.
    Input:      args list or None.
    Output:     int, 0 for a complete run, 1 otherwise.
    Complexity: Runs for the scenario's duration.
    Hazards:    Ctrl-C finishes the run as interrupted.
    """
    rclpy.init(args=args)
    node = RunSupervisor()
    try:
        while rclpy.ok() and node.status is None:
            rclpy.spin_once(node, timeout_sec=PARAMS.spin_timeout_s)
            node.check_timeout()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    if node.status is None:
        node.finish("interrupted")
    code = 0 if node.status == "complete" else 1
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return code
