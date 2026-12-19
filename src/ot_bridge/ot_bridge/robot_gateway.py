"""
robot_gateway.py
What:  The robot's Modbus gateway: once the gripper is open it asks the PLC for a new run, then
       polls the PLC command block, turns every new scan into a smooth reference for the
       controller, drives the gripper on command edges, re-seats the part and reports status back
       to the PLC.
Core:  GatewayCore.request_run, GatewayCore.tick
Shell: RobotGateway, main
"""

import time
from dataclasses import dataclass

import numpy as np
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import Empty, String

from ids_experiments.payload import CUBE_SIZE
from ids_experiments.shutdown import init, spin_until_shutdown, StopFlag
from ids_experiments.startup import StartupGate
from ids_interfaces.msg import JointReference
from ot_bridge.modbus_io import read_command, TcpStore, write_status
from ot_bridge.modbus_map import COIL_SAFE_STOP, REG_RUN, REG_RUN_REQUEST
from ot_bridge.trajectory_generator import CommandFollower, Sample
from testbed_params import load

PARAMS = load("ot_bridge", "robot_gateway")
CELL = load("common", "cell")
MODBUS = load("common", "modbus")
PAYLOAD = load("common", "payload")
ROBOT = load("common", "robot")
ROS = load("common", "ros")
UNITS = load("common", "units")

HOME = list(ROBOT.home_rad)


# TYPED
@dataclass
class GatewayOutput:
    """What one new PLC scan asks of the robot."""

    sample: Sample
    gripper_edge: str | None
    seat: tuple | None
    safe_stop: bool


class GatewayCore:
    """The gateway logic, free of ROS."""

    def __init__(self, start, places=None, payload_mass=PAYLOAD.mass_kg):
        """
        Purpose:    Sets the start pose of every run, where the part is re-seated and the payload
                    mass to report while the part is held.
        Input:      start (7,) float rad; places sequence of (x, y) m, used in turn by each seat
                    command, or None; payload_mass float kg.
        Output:     None.
        Complexity: O(dof).
        Hazards:    None.
        """
        self._follower = CommandFollower(start, payload_mass)
        self._places = [tuple(p) for p in places] if places else []
        self._gripper = 0
        self._seats = 0
        self._published = 0
        self.requested = None

    def request_run(self, store):
        """
        Purpose:    Asks the PLC for a new run with an id it has not seen last.
        Input:      store register store.
        Output:     int, the run id requested.
        Complexity: Two Modbus transfers.
        Hazards:    IOError or OSError when the PLC cannot be reached. The PLC restarts its
                    program from the start pose, so the arm must be there.
        """
        current = store.read_holding(REG_RUN, 1)[0]
        run = current % MODBUS.u16_max + 1
        store.write_holding(REG_RUN_REQUEST, [run])
        self.requested = run
        return run

    def stop_run(self, store):
        """
        Purpose:    Ends the run; the PLC then idles and holds its last command.
        Input:      store register store.
        Output:     None.
        Complexity: One Modbus write.
        Hazards:    IOError or OSError when the PLC cannot be reached.
        """
        self.requested = None
        store.write_holding(REG_RUN_REQUEST, [0])

    def tick(self, store):
        """
        Purpose:    One poll: read the command block and, for a new scan of the requested run,
                    give the reference, the gripper edge and any seat request, and write status.
        Input:      store register store.
        Output:     GatewayOutput, or None before the PLC acknowledges the run or when this scan
                    was already seen.
        Complexity: O(dof) plus two Modbus reads and, on a new scan, one write.
        Hazards:    IOError or OSError when the PLC cannot be reached.
        """
        if self.requested is None:
            return None
        command = read_command(store)
        if command.run != self.requested:
            return None
        safe_stop = store.read_coil(COIL_SAFE_STOP)
        if self._follower.run != command.run:
            self._gripper = 0
            self._seats = 0
        sample = self._follower.update(command, safe_stop)
        if sample is None:
            return None
        edge = None
        if command.gripper != self._gripper:
            edge = "attach" if command.gripper else "detach"
            self._gripper = command.gripper
        seat = None
        if command.seats > self._seats and self._places:
            seat = self._places[(command.seats - 1) % len(self._places)]
        self._seats = command.seats
        self._published = (self._published + 1) & MODBUS.u16_max
        write_status(store, safe_stop, command.step, self._published)
        return GatewayOutput(sample, edge, seat, safe_stop)


class RobotGateway(Node):
    """ROS node that starts the PLC run and publishes the reference and gripper commands."""

    def __init__(self):
        """
        Purpose:    Connects to the PLC and creates the publishers, the gripper subscription, the
                    set_pose client and the poll timer.
        Input:      None; ROS parameters plc_host, plc_port, poll_period (s), start_delay (s),
                    wait_for_gripper, gripper_warning (s), run_ack_timeout (s), payload_mass
                    (kg), start (rad), seat_parts, source and destination (m), world,
                    payload_name.
        Output:     None.
        Complexity: O(1).
        Hazards:    Polls on the wall clock, because the PLC scans on the wall clock, and stamps
                    on the node clock (sim time under use_sim_time). A failed connection is
                    retried on each poll.
        """
        super().__init__("robot_gateway")
        self.declare_parameter("plc_host", "10.203.10.20")
        self.declare_parameter("plc_port", MODBUS.port)
        self.declare_parameter("poll_period", PARAMS.poll_period_s)
        self.declare_parameter("start_delay", PARAMS.start_delay_s)
        self.declare_parameter("wait_for_gripper", True)
        self.declare_parameter("gripper_warning", PARAMS.gripper_warning_s)
        self.declare_parameter("run_ack_timeout", PARAMS.run_ack_timeout_s)
        self.declare_parameter("payload_mass", PAYLOAD.mass_kg)
        self.declare_parameter("start", HOME)
        self.declare_parameter("seat_parts", True)
        self.declare_parameter("source", list(CELL.source_xy))
        self.declare_parameter("destination", list(CELL.destination_xy))
        self.declare_parameter("world", "cell")
        self.declare_parameter("payload_name", "payload")
        p = lambda name: self.get_parameter(name).value
        places = (tuple(p("destination")), tuple(p("source"))) if p("seat_parts") else None
        self.core = GatewayCore(
            np.array(p("start"), dtype=float), places, float(p("payload_mass"))
        )
        self.store = TcpStore(p("plc_host"), int(p("plc_port")))
        self.store.connect()
        self._gate = StartupGate(p("start_delay"), wait_for_gripper=p("wait_for_gripper"))
        self._gripper_state = None
        self._gripper_warning = p("gripper_warning")
        self._ack_timeout = p("run_ack_timeout")
        self._waiting_since = None
        self._requested_at = None
        self._acked = False
        self._warned = set()
        self._reference_pub = self.create_publisher(
            JointReference, "/robot/reference", ROS.stream_qos_depth
        )
        self._attach_pub = self.create_publisher(Empty, "/gripper/attach", ROS.event_qos_depth)
        self._detach_pub = self.create_publisher(Empty, "/gripper/detach", ROS.event_qos_depth)
        self.create_subscription(
            String, "/gripper/state", self._on_gripper_state, ROS.event_qos_depth
        )
        self._seat_client = self.create_client(SetEntityPose, f"/world/{p('world')}/set_pose")
        self.create_timer(
            p("poll_period"), self._poll, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )
        self.get_logger().info(
            f"robot gateway for the PLC at {p('plc_host')}:{p('plc_port')}; "
            "waiting for the sim clock and the gripper"
        )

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

    def _on_gripper_state(self, msg):
        """
        Purpose:    Tracks and logs the gripper state.
        Input:      msg std_msgs String.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        if msg.data != self._gripper_state:
            self.get_logger().info(f"gripper {msg.data}")
        self._gripper_state = msg.data

    def _start_up(self, t):
        """
        Purpose:    Runs the start-up gate (open the gripper, settle) and then requests the run.
        Input:      t float s, node clock.
        Output:     None.
        Complexity: O(1) plus Modbus transfers once ready.
        Hazards:    Warns once if the gripper never reports detached.
        """
        detach, ready = self._gate.step(t, True, self._gripper_state)
        if detach:
            self._detach_pub.publish(Empty())
        if t > 0.0 and not self._gate.detached:
            self._waiting_since = self._waiting_since or t
            if t - self._waiting_since > self._gripper_warning:
                self._warn_once(
                    "gripper",
                    "the gripper has not reported detached yet: check that the payload was "
                    "spawned and the bridge is running",
                )
        if ready:
            run = self.core.request_run(self.store)
            self._requested_at = time.monotonic()
            self.get_logger().info(f"requested PLC run {run}")

    def _poll(self):
        """
        Purpose:    One poll: start up, then publish every new PLC scan as a reference.
        Input:      None (timer callback).
        Output:     None.
        Complexity: O(dof).
        Hazards:    On a Modbus failure it publishes nothing and warns once, so the controller
                    holds. Re-requests the run if the PLC does not acknowledge it in time.
        """
        now = self.get_clock().now()
        try:
            if self.core.requested is None:
                self._start_up(now.nanoseconds * UNITS.ns_to_s)
                return
            out = self.core.tick(self.store)
        except (IOError, OSError) as error:
            self._warn_once("modbus", f"Modbus transfer failed, holding: {error}")
            return
        self._warned.discard("modbus")
        if out is None:
            waited = time.monotonic() - self._requested_at
            if not self._acked and waited > self._ack_timeout:
                self._warn_once("ack", "the PLC has not acknowledged the run: requesting again")
                self.core.requested = None
            return
        if not self._acked:
            self._acked = True
            self.get_logger().info(f"PLC run {self.core.requested} started; streaming references")
        if out.gripper_edge == "attach":
            self._attach_pub.publish(Empty())
        elif out.gripper_edge == "detach":
            self._detach_pub.publish(Empty())
        if out.seat is not None:
            self._seat(out.seat)
        sample = out.sample
        msg = JointReference()
        msg.header.stamp = now.to_msg()
        msg.seq = sample.seq
        msg.position = sample.position.tolist()
        msg.velocity = sample.velocity.tolist()
        msg.acceleration = sample.acceleration.tolist()
        msg.payload_context = sample.context
        msg.payload_mass = float(sample.mass)
        self._reference_pub.publish(msg)

    def _seat(self, xy):
        """
        Purpose:    Asks Gazebo to put the part back on its pad.
        Input:      xy (2,) float m.
        Output:     None.
        Complexity: O(1).
        Hazards:    Warns once and skips when the set_pose service is not available.
        """
        if not self._seat_client.service_is_ready():
            self._warn_once("seat", "the set_pose service is not available: no re-seat")
            return
        request = SetEntityPose.Request()
        request.entity.name = self.get_parameter("payload_name").value
        request.entity.type = Entity.MODEL
        request.pose.position.x = float(xy[0])
        request.pose.position.y = float(xy[1])
        request.pose.position.z = CUBE_SIZE / 2.0
        request.pose.orientation.w = 1.0
        self._seat_client.call_async(request)


def main(args=None):
    """
    Purpose:    Entry point: runs the gateway until SIGINT or SIGTERM, then ends the PLC run.
    Input:      args list or None.
    Output:     None.
    Complexity: Runs until stopped.
    Hazards:    The run is left as is when the PLC cannot be reached at shutdown.
    """
    init(args=args)
    stop = StopFlag()
    gateway = RobotGateway()
    core, store = gateway.core, gateway.store
    try:
        spin_until_shutdown(gateway, stop=stop)
    finally:
        if core.requested is not None:
            try:
                core.stop_run(store)
            except (IOError, OSError):
                pass
        store.close()
