"""
plc_planner.py
What:  The ROS PLC planner (pre-OpenPLC path): waits for the robot, the description and the
       gripper, solves the station poses, then streams /plc/reference every scan and drives the
       gripper; it can mirror the reference onto the monitor domain.
Core:  none (logic in sequencer.py, kinematics.py, trajectory.py)
Shell: PlcPlanner, main
"""

import numpy as np
from rclpy.context import Context
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String

from ids_experiments.kinematics import JOINTS, Kinematics, station_targets
from ids_experiments.payload import CUBE_SIZE
from ids_experiments.sequencer import Sequencer, shuttle_program
from ids_experiments.shutdown import init, spin_until_shutdown, StopFlag
from ids_experiments.startup import StartupGate
from ids_experiments.trajectory import move_duration
from ids_interfaces.msg import JointReference
from testbed_params import load

PARAMS = load("ids_experiments", "plc_planner")
CELL = load("common", "cell")
PAYLOAD = load("common", "payload")
ROBOT = load("common", "robot")
ROS = load("common", "ros")
UNITS = load("common", "units")

VELOCITY_LIMITS = np.array(ROBOT.velocity_limits_rad_s)


class PlcPlanner(Node):
    """ROS node that plays the shuttle program as a PLC would."""

    def __init__(self):
        """
        Purpose:    Declares the cell parameters, creates publishers, subscriptions, the set_pose
                    client and, if asked, a mirror node on another DDS domain.
        Input:      None; ROS parameters for timing, stations, payload, gripper and mirror_domain.
        Output:     None.
        Complexity: O(1).
        Hazards:    mirror_domain < 0 disables the mirror; the mirror node runs in its own rclpy
                    context.
        """
        super().__init__("plc_planner")
        self.declare_parameter("scan_period", CELL.scan_period_s)
        self.declare_parameter("start_delay", PARAMS.start_delay_s)
        self.declare_parameter("cycles", PARAMS.cycles)
        self.declare_parameter("payload_mass", PAYLOAD.mass_kg)
        self.declare_parameter("source", list(CELL.source_xy))
        self.declare_parameter("destination", list(CELL.destination_xy))
        self.declare_parameter("hover_height", CELL.hover_height_m)
        self.declare_parameter("grab_height", CELL.grab_height_m)
        self.declare_parameter("drop_height", CELL.drop_height_m)
        self.declare_parameter("travel_time", CELL.travel_time_s)
        self.declare_parameter("approach_time", CELL.approach_time_s)
        self.declare_parameter("dwell", CELL.dwell_s)
        self.declare_parameter("speed_scale", CELL.speed_scale)
        self.declare_parameter("max_acceleration", CELL.max_acceleration_rad_s2)
        self.declare_parameter("wait_for_gripper", True)
        self.declare_parameter("gripper_warning", PARAMS.gripper_warning_s)
        self.declare_parameter("seat_parts", True)
        self.declare_parameter("world", "cell")
        self.declare_parameter("payload_name", "payload")
        self.declare_parameter("mirror_domain", PARAMS.mirror_domain)
        self._joint_positions = None
        self._description = None
        self._sequencer = None
        self._gripper_state = None
        self._waiting_since = None
        self._warned = False
        self._gripper_warning = self.get_parameter("gripper_warning").value
        self._gate = StartupGate(
            self.get_parameter("start_delay").value,
            wait_for_gripper=self.get_parameter("wait_for_gripper").value,
        )
        self._t0 = None
        self._seq = 0
        self._finished_logged = False
        self._seat_warned = False
        self._seat_client = self.create_client(
            SetEntityPose, f"/world/{self.get_parameter('world').value}/set_pose"
        )
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._reference_pub = self.create_publisher(
            JointReference, "/plc/reference", ROS.stream_qos_depth
        )
        self.extra_nodes = []
        self._mirror_pub = None
        mirror = int(self.get_parameter("mirror_domain").value)
        if mirror >= 0:
            context = Context()
            init(args=[], context=context, domain_id=mirror)
            node = Node("plc_mirror", context=context)
            self._mirror_pub = node.create_publisher(
                JointReference, "/plc/reference", ROS.stream_qos_depth
            )
            self.extra_nodes.append(node)
            self.get_logger().info(f"mirroring /plc/reference onto the monitor domain {mirror}")
        self._attach_pub = self.create_publisher(Empty, "/gripper/attach", ROS.event_qos_depth)
        self._detach_pub = self.create_publisher(Empty, "/gripper/detach", ROS.event_qos_depth)
        self.create_subscription(
            JointState, "/joint_states", self._on_joint_states, ROS.event_qos_depth
        )
        self.create_subscription(String, "/robot_description", self._on_description, latched)
        self.create_subscription(
            String, "/gripper/state", self._on_gripper_state, ROS.event_qos_depth
        )
        self.create_timer(self.get_parameter("scan_period").value, self._scan)
        self.get_logger().info("waiting for /joint_states, /robot_description and the gripper")

    def _on_joint_states(self, msg):
        """
        Purpose:    Keeps the latest arm position once all seven joints are present.
        Input:      msg sensor_msgs JointState.
        Output:     None.
        Complexity: O(joints).
        Hazards:    None.
        """
        positions = dict(zip(msg.name, msg.position))
        if all(j in positions for j in JOINTS):
            self._joint_positions = np.array([positions[j] for j in JOINTS])

    def _on_description(self, msg):
        """
        Purpose:    Keeps the robot description for the kinematics.
        Input:      msg std_msgs String.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self._description = msg.data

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

    def _prepare(self):
        """
        Purpose:    Solves the station poses, sizes move durations to the speed limits and builds
                    the sequencer.
        Input:      None; reads the node parameters.
        Output:     None.
        Complexity: Several IK solves.
        Hazards:    IkError when a station is unreachable.
        """
        p = lambda name: self.get_parameter(name).value
        kinematics = Kinematics(self._description)
        start = self._joint_positions.copy()
        targets = station_targets(
            "a", p("source"), p("hover_height"), p("grab_height"), p("drop_height")
        ) + station_targets(
            "b", p("destination"), p("hover_height"), p("grab_height"), p("drop_height")
        )
        solutions = kinematics.chain(targets, start)
        stations = {
            s: {k: solutions[f"{s}_{k}"] for k in ("hover", "grab", "drop")} for s in ("a", "b")
        }
        limits = VELOCITY_LIMITS * p("speed_scale")
        accel = np.full(ROBOT.dof, p("max_acceleration"))
        travel = max(
            p("travel_time"),
            move_duration(stations["a"]["hover"], stations["b"]["hover"], limits, accel),
            move_duration(start, stations["a"]["hover"], limits, accel),
        )
        approach = max(
            p("approach_time"),
            move_duration(stations["a"]["hover"], stations["a"]["grab"], limits, accel),
        )
        places = (tuple(p("destination")), tuple(p("source"))) if p("seat_parts") else None
        program = shuttle_program(
            stations["a"], stations["b"], p("payload_mass"), travel, approach, p("dwell"), places
        )
        self._sequencer = Sequencer(start, program, passes=p("cycles"))
        self.get_logger().info(
            f"program ready: {len(program)} steps per cycle, travel {travel:.2f} s, "
            f'approach {approach:.2f} s, cycles {p("cycles") or "unlimited"}'
        )

    def _scan(self):
        """
        Purpose:    One PLC scan: runs the start-up gate until ready, then publishes the reference
                    and the gripper commands.
        Input:      None (timer callback).
        Output:     None.
        Complexity: O(dof).
        Hazards:    Warns once if the gripper never reports detached.
        """
        now = self.get_clock().now()
        t = now.nanoseconds * UNITS.ns_to_s
        if self._sequencer is None:
            inputs = self._joint_positions is not None and self._description is not None
            detach, ready = self._gate.step(t, inputs, self._gripper_state)
            if detach:
                self._detach_pub.publish(Empty())
            if inputs and t > 0.0 and not self._gate.detached:
                self._waiting_since = self._waiting_since or t
                if not self._warned and t - self._waiting_since > self._gripper_warning:
                    self._warned = True
                    self.get_logger().warn(
                        "the gripper has not reported detached yet: check that "
                        "the payload was spawned and the bridge is running"
                    )
            if ready:
                self._prepare()
            return
        if self._t0 is None:
            self._t0 = t
            self.get_logger().info(f"streaming references from t={t:.3f} s")
        out = self._sequencer.scan(t - self._t0)
        for command in out.commands:
            if command.name == "seat":
                self._seat(command.args)
            elif command.name == "attach":
                self._attach_pub.publish(Empty())
            else:
                self._detach_pub.publish(Empty())
        msg = JointReference()
        msg.header.stamp = now.to_msg()
        msg.seq = self._seq
        msg.position = out.position.tolist()
        msg.velocity = out.velocity.tolist()
        msg.acceleration = out.acceleration.tolist()
        msg.payload_context = int(out.context)
        msg.payload_mass = float(out.mass)
        if self._mirror_pub is not None:
            self._mirror_pub.publish(msg)
        self._reference_pub.publish(msg)
        self._seq += 1
        if out.finished and not self._finished_logged:
            self._finished_logged = True
            self.get_logger().info(
                f"program complete after {self._sequencer.completed_passes} "
                "cycles; holding the last pose"
            )

    def _seat(self, xy):
        """
        Purpose:    Asks Gazebo to put the part back on its pad.
        Input:      xy (2,) float m.
        Output:     None.
        Complexity: O(1).
        Hazards:    Warns once and skips when the set_pose service is not available.
        """
        if not self._seat_client.service_is_ready():
            self._warn_seat("the set_pose service is not available: the part is not re-seated")
            return
        request = SetEntityPose.Request()
        request.entity.name = self.get_parameter("payload_name").value
        request.entity.type = Entity.MODEL
        request.pose.position.x = float(xy[0])
        request.pose.position.y = float(xy[1])
        request.pose.position.z = CUBE_SIZE / 2.0
        request.pose.orientation.w = 1.0
        self._seat_client.call_async(request).add_done_callback(self._seated)

    def _seated(self, future):
        """
        Purpose:    Checks the set_pose reply.
        Input:      future rclpy Future.
        Output:     None.
        Complexity: O(1).
        Hazards:    Warns once on failure.
        """
        result = future.result()
        if result is None or not result.success:
            self._warn_seat("set_pose did not re-seat the part")

    def _warn_seat(self, text):
        """
        Purpose:    Logs a seating problem only the first time.
        Input:      text str.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        if not self._seat_warned:
            self._seat_warned = True
            self.get_logger().warn(text)


def main(args=None):
    """
    Purpose:    Entry point: runs the planner and its mirror node until SIGINT or SIGTERM.
    Input:      args list or None.
    Output:     None.
    Complexity: Runs until stopped.
    Hazards:    None.
    """
    init(args=args)
    stop = StopFlag()
    planner = PlcPlanner()
    spin_until_shutdown(planner, *planner.extra_nodes, stop=stop)
