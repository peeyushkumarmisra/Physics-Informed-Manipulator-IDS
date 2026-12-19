"""
robot_gateway.py
What:  The robot's Modbus gateway: polls the PLC command block every scan, turns it into a smooth
       reference for the controller, drives the gripper on command edges and reports status back to
       the PLC.
Core:  GatewayCore.tick
Shell: RobotGateway, main
"""

import numpy as np
from rclpy.node import Node
from std_msgs.msg import Empty

from ids_experiments.shutdown import init, spin_until_shutdown, StopFlag
from ids_interfaces.msg import JointReference
from ot_bridge.modbus_io import read_command, TcpStore, write_status
from ot_bridge.modbus_map import COIL_SAFE_STOP
from ot_bridge.trajectory_generator import TrajectoryGenerator
from testbed_params import load

CELL = load("common", "cell")
MODBUS = load("common", "modbus")
PAYLOAD = load("common", "payload")
ROBOT = load("common", "robot")
ROS = load("common", "ros")
UNITS = load("common", "units")

HOME = list(ROBOT.home_rad)


class GatewayCore:
    """The gateway logic, free of ROS."""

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
        self._gripper = 0
        self._reference_seq = 0

    def tick(self, t, store):
        """
        Purpose:    One scan: read the command, step the trajectory, detect gripper edges, read the
                    safe-stop coil and write status.
        Input:      t float s; store register store.
        Output:     dict with the reference, context, mass, seq, gripper_edge (attach, detach or
                    None) and safe_stop.
        Complexity: O(dof) plus three Modbus transfers.
        Hazards:    IOError or OSError when the PLC cannot be reached.
        """
        command = read_command(store)
        position, velocity, acceleration = self._generator.step(t, command)
        edge = None
        if command.gripper != self._gripper:
            edge = "attach" if command.gripper else "detach"
            self._gripper = command.gripper
        safe_stop = store.read_coil(COIL_SAFE_STOP)
        self._reference_seq = (self._reference_seq + 1) & MODBUS.u16_max
        write_status(store, safe_stop, command.step, self._reference_seq)
        return {
            "position": position,
            "velocity": velocity,
            "acceleration": acceleration,
            "context": int(command.context),
            "mass": self._mass if command.context else 0.0,
            "seq": int(command.seq),
            "gripper_edge": edge,
            "safe_stop": safe_stop,
        }


class RobotGateway(Node):
    """ROS node that publishes the gateway's reference and gripper commands."""

    def __init__(self):
        """
        Purpose:    Connects to the PLC and creates the publishers and the scan timer.
        Input:      None; ROS parameters plc_host, plc_port, scan_period (s), payload_mass (kg),
                    start (rad).
        Output:     None.
        Complexity: O(1).
        Hazards:    A failed connection is retried on each read.
        """
        super().__init__("robot_gateway")
        self.declare_parameter("plc_host", "10.203.10.20")
        self.declare_parameter("plc_port", MODBUS.port)
        self.declare_parameter("scan_period", CELL.scan_period_s)
        self.declare_parameter("payload_mass", PAYLOAD.mass_kg)
        self.declare_parameter("start", HOME)
        start = np.array(self.get_parameter("start").value, dtype=float)
        self._core = GatewayCore(start, float(self.get_parameter("payload_mass").value))
        self._store = TcpStore(
            self.get_parameter("plc_host").value, int(self.get_parameter("plc_port").value)
        )
        self._connected = self._store.connect()
        self._reference_pub = self.create_publisher(
            JointReference, "/robot/reference", ROS.stream_qos_depth
        )
        self._attach_pub = self.create_publisher(Empty, "/gripper/attach", ROS.event_qos_depth)
        self._detach_pub = self.create_publisher(Empty, "/gripper/detach", ROS.event_qos_depth)
        self._warned = False
        self.create_timer(self.get_parameter("scan_period").value, self._scan)
        self.get_logger().info(
            f"robot gateway polling the PLC Modbus map at "
            f"{self.get_parameter('plc_host').value}:{self.get_parameter('plc_port').value}"
        )

    def _scan(self):
        """
        Purpose:    One scan: run the core and publish its outputs.
        Input:      None (timer callback).
        Output:     None.
        Complexity: O(dof).
        Hazards:    On a read failure it publishes nothing and warns once, so the controller holds.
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
        if out["gripper_edge"] == "attach":
            self._attach_pub.publish(Empty())
        elif out["gripper_edge"] == "detach":
            self._detach_pub.publish(Empty())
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
    Purpose:    Entry point: runs the gateway until SIGINT or SIGTERM.
    Input:      args list or None.
    Output:     None.
    Complexity: Runs until stopped.
    Hazards:    None.
    """
    init(args=args)
    stop = StopFlag()
    spin_until_shutdown(RobotGateway(), stop=stop)
