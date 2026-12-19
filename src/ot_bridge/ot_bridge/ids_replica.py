"""
ids_replica.py
What:  The IDS's own trajectory generator on the monitor network: reads the PLC command block from
       the trusted PLC mirror, rebuilds the reference the robot should follow and publishes it to
       the IDS; it also writes the IDS alarm to the PLC's alarm coil.
Core:  ReplicaCore.tick
Shell: IdsReplica, main
"""

import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from ids_experiments.shutdown import init, spin_until_shutdown, StopFlag
from ids_interfaces.msg import JointReference
from ot_bridge.modbus_io import read_command, TcpStore
from ot_bridge.modbus_map import COIL_IDS_ALARM
from ot_bridge.trajectory_generator import TrajectoryGenerator
from testbed_params import load

CELL = load("common", "cell")
MODBUS = load("common", "modbus")
PAYLOAD = load("common", "payload")
ROBOT = load("common", "robot")
ROS = load("common", "ros")
UNITS = load("common", "units")

HOME = list(ROBOT.home_rad)


class ReplicaCore:
    """Turns PLC command blocks into references, free of ROS."""

    def __init__(self, start, payload_mass=PAYLOAD.mass_kg):
        """
        Purpose:    Starts at a joint position with the payload mass to report when the part is
                    held.
        Input:      start (7,) float rad; payload_mass float kg.
        Output:     None.
        Complexity: O(dof).
        Hazards:    None.
        """
        self._generator = TrajectoryGenerator(start)
        self._mass = payload_mass

    def tick(self, t, store):
        """
        Purpose:    Reads the command block and gives the reference for this scan.
        Input:      t float s; store register store (TcpStore or a test stand-in).
        Output:     dict with position, velocity, acceleration, context, mass and seq.
        Complexity: O(dof) plus one Modbus read.
        Hazards:    IOError or OSError when the PLC cannot be read.
        """
        command = read_command(store)
        position, velocity, acceleration = self._generator.step(t, command)
        return {
            "position": position,
            "velocity": velocity,
            "acceleration": acceleration,
            "context": int(command.context),
            "mass": self._mass if command.context else 0.0,
            "seq": int(command.seq),
        }


class IdsReplica(Node):
    """ROS node that publishes the replica reference on the monitor domain."""

    def __init__(self):
        """
        Purpose:    Connects to the PLC mirror, creates the publisher, the alarm subscription and
                    the scan timer.
        Input:      None; ROS parameters plc_host, plc_port, scan_period (s), payload_mass (kg),
                    start (rad), write_alarm_coil.
        Output:     None.
        Complexity: O(1).
        Hazards:    A failed connection is retried on each read.
        """
        super().__init__("ids_replica")
        self.declare_parameter("plc_host", "10.203.20.20")
        self.declare_parameter("plc_port", MODBUS.port)
        self.declare_parameter("scan_period", CELL.scan_period_s)
        self.declare_parameter("payload_mass", PAYLOAD.mass_kg)
        self.declare_parameter("start", HOME)
        self.declare_parameter("write_alarm_coil", True)
        start = np.array(self.get_parameter("start").value, dtype=float)
        self._core = ReplicaCore(start, float(self.get_parameter("payload_mass").value))
        self._store = TcpStore(
            self.get_parameter("plc_host").value, int(self.get_parameter("plc_port").value)
        )
        self._connected = self._store.connect()
        self._write_alarm = bool(self.get_parameter("write_alarm_coil").value)
        self._alarm = False
        self._warned = False
        self._reference_pub = self.create_publisher(
            JointReference, "/plc/reference", ROS.stream_qos_depth
        )
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Bool, "/ids/alarm", self._on_alarm, latched)
        self.create_timer(self.get_parameter("scan_period").value, self._scan)
        self.get_logger().info("IDS replica reading the trusted PLC mirror on the monitor net")

    def _on_alarm(self, msg):
        """
        Purpose:    Writes alarm changes to the PLC's IDS alarm coil.
        Input:      msg std_msgs Bool.
        Output:     None.
        Complexity: One Modbus write on change.
        Hazards:    Write failures are logged, not raised.
        """
        if bool(msg.data) != self._alarm:
            self._alarm = bool(msg.data)
            if self._write_alarm:
                try:
                    self._store.write_coil(COIL_IDS_ALARM, self._alarm)
                    self.get_logger().info(f"wrote IDS alarm coil = {self._alarm} to the PLC")
                except (IOError, OSError) as error:
                    self.get_logger().warn(f"could not write the alarm coil: {error}")

    def _scan(self):
        """
        Purpose:    One scan: read, rebuild and publish the reference.
        Input:      None (timer callback).
        Output:     None.
        Complexity: O(dof).
        Hazards:    On a read failure it publishes nothing and warns once.
        """
        now = self.get_clock().now()
        t = now.nanoseconds * UNITS.ns_to_s
        try:
            out = self._core.tick(t, self._store)
        except (IOError, OSError) as error:
            if not self._warned:
                self._warned = True
                self.get_logger().warn(f"Modbus read failed, holding: {error}")
            return
        self._warned = False
        msg = JointReference()
        msg.header.stamp = now.to_msg()
        msg.seq = out["seq"]
        msg.position = out["position"].tolist()
        msg.velocity = out["velocity"].tolist()
        msg.acceleration = out["acceleration"].tolist()
        msg.payload_context = out["context"]
        msg.payload_mass = float(out["mass"])
        self._reference_pub.publish(msg)


def main(args=None):
    """
    Purpose:    Entry point: runs the replica until SIGINT or SIGTERM.
    Input:      args list or None.
    Output:     None.
    Complexity: Runs until stopped.
    Hazards:    None.
    """
    init(args=args)
    stop = StopFlag()
    spin_until_shutdown(IdsReplica(), stop=stop)
