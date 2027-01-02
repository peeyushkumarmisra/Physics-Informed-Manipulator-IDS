"""
ids_replica.py
What:  The IDS's own trajectory generator on the monitor network: reads the PLC command block from
       the trusted PLC mirror, rebuilds the reference the robot should follow for the PLC's
       current run and publishes it to the IDS; it also writes the IDS alarm to the PLC's alarm
       coil.
Core:  ReplicaCore.tick
Shell: IdsReplica, main
"""

import time

import numpy as np
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from ids_experiments.shutdown import init, spin_until_shutdown, StopFlag
from ids_interfaces.msg import JointReference
from ot_bridge.modbus_io import read_command, TcpStore
from ot_bridge.modbus_map import COIL_IDS_ALARM, COIL_SAFE_STOP
from ot_bridge.trajectory_generator import CommandFollower
from testbed_params import load

PARAMS = load("ot_bridge", "ids_replica")
MODBUS = load("common", "modbus")
PAYLOAD = load("common", "payload")
ROBOT = load("common", "robot")
ROS = load("common", "ros")

HOME = list(ROBOT.home_rad)


class ReplicaCore:
    """Turns PLC command blocks into references, free of ROS. Same follower as the gateway."""

    def __init__(self, start, payload_mass=PAYLOAD.mass_kg):
        """
        Purpose:    Sets the start pose of every run and the payload mass to report while the
                    part is held.
        Input:      start (7,) float rad; payload_mass float kg.
        Output:     None.
        Complexity: O(dof).
        Hazards:    None.
        """
        self._follower = CommandFollower(start, payload_mass)

    @property
    def run(self):
        """
        Purpose:    Gives the PLC run being followed.
        Input:      None.
        Output:     int or None.
        Complexity: O(1).
        Hazards:    None.
        """
        return self._follower.run

    def tick(self, store):
        """
        Purpose:    Reads the command block and gives the reference for a new scan of a run.
        Input:      store register store (TcpStore or a test stand-in).
        Output:     Sample, or None while the PLC is idle (run 0) or when this scan was already
                    seen.
        Complexity: O(dof) plus two Modbus reads.
        Hazards:    IOError or OSError when the PLC cannot be read.
        """
        command = read_command(store)
        if command.run == 0:
            self._follower.end_run()
            return None
        safe_stop = store.read_coil(COIL_SAFE_STOP)
        return self._follower.update(command, safe_stop)


class IdsReplica(Node):
    """ROS node that publishes the replica reference on the monitor domain."""

    def __init__(self):
        """
        Purpose:    Connects to the PLC mirror, creates the publisher, the alarm subscription and
                    the poll timer.
        Input:      None; ROS parameters plc_host, plc_port, poll_period (s), clock_warning (s),
                    payload_mass (kg), start (rad), write_alarm_coil.
        Output:     None.
        Complexity: O(1).
        Hazards:    Polls on the wall clock like the gateway and stamps on the node clock, which
                    must be the sim clock relayed to this domain; nothing is published while that
                    clock reads zero. A failed connection is retried on each poll.
        """
        super().__init__("ids_replica")
        self.declare_parameter("plc_host", "10.203.20.20")
        self.declare_parameter("plc_port", MODBUS.port)
        self.declare_parameter("poll_period", PARAMS.poll_period_s)
        self.declare_parameter("clock_warning", PARAMS.clock_warning_s)
        self.declare_parameter("payload_mass", PAYLOAD.mass_kg)
        self.declare_parameter("start", HOME)
        self.declare_parameter("write_alarm_coil", True)
        p = lambda name: self.get_parameter(name).value
        self._core = ReplicaCore(np.array(p("start"), dtype=float), float(p("payload_mass")))
        self._store = TcpStore(p("plc_host"), int(p("plc_port")))
        self._store.connect()
        self._write_alarm = bool(p("write_alarm_coil"))
        self._clock_warning = p("clock_warning")
        self._started = time.monotonic()
        self._alarm = False
        self._run = None
        self._warned = set()
        self._reference_pub = self.create_publisher(
            JointReference, "/plc/reference", ROS.stream_qos_depth
        )
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Bool, "/ids/alarm", self._on_alarm, latched)
        self.create_timer(
            p("poll_period"), self._poll, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )
        self.get_logger().info("IDS replica reading the trusted PLC mirror on the monitor net")

    def _warn_once(self, key, text):
        """
        Purpose:    Logs a warning only the first time its key is seen.
        Input:      key str; text str.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        if key not in self._warned:
            self._warned.add(key)
            self.get_logger().warn(text)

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

    def _poll(self):
        """
        Purpose:    One poll: read, rebuild and publish the reference of a new PLC scan.
        Input:      None (timer callback).
        Output:     None.
        Complexity: O(dof).
        Hazards:    On a read failure it publishes nothing and warns once.
        """
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            if time.monotonic() - self._started > self._clock_warning:
                self._warn_once(
                    "clock",
                    "no sim clock on this domain yet: check that the monitor bridge relays "
                    "/clock",
                )
            return
        try:
            sample = self._core.tick(self._store)
        except (IOError, OSError) as error:
            self._warn_once("modbus", f"Modbus read failed, holding: {error}")
            return
        self._warned.discard("modbus")
        if self._core.run != self._run:
            self._run = self._core.run
            if self._run is not None:
                self.get_logger().info(f"following PLC run {self._run}")
        if sample is None:
            return
        msg = JointReference()
        msg.header.stamp = now.to_msg()
        msg.seq = sample.seq
        msg.position = sample.position.tolist()
        msg.velocity = sample.velocity.tolist()
        msg.acceleration = sample.acceleration.tolist()
        msg.payload_context = sample.context
        msg.payload_mass = float(sample.mass)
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
