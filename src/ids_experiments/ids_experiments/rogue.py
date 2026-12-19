"""
rogue.py
What:  Shared helpers for the rogue publisher scenarios: the joint names, the home pose and the
       offsets a rogue node writes.
Core:  stamp_of, offset_position, blind_position, spoofed_state
Shell: none
"""

import numpy as np
from testbed_params import load

ROBOT = load("common", "robot")
UNITS = load("common", "units")

MARK = "rogue"
HOME = ROBOT.home_rad
JOINT_NAMES = tuple(f"joint_a{i}" for i in range(1, ROBOT.dof + 1))


def stamp_of(msg):
    """
    Purpose:    Turns a ROS message header stamp into seconds, so rogue timing uses the same clock
                as the cell.
    Input:      msg, any ROS message with header.stamp.
    Output:     float s.
    Complexity: O(1).
    Hazards:    AttributeError for messages without a header.
    """
    return msg.header.stamp.sec + msg.header.stamp.nanosec * UNITS.ns_to_s


def offset_position(position, attack):
    """
    Purpose:    Adds one attack's per-joint magnitudes to a position, which is what a rogue
                publisher writes.
    Input:      position (7,) float rad; attack Attack.
    Output:     (7,) float rad, a new array.
    Complexity: O(dof).
    Hazards:    The input is not modified.
    """
    q = np.array(position, dtype=float)
    for j, m in zip(attack.joints, attack.joint_magnitudes()):
        q[j] += m
    return q


def blind_position(home, attacks):
    """
    Purpose:    Picks the position a rogue publisher without any view of the robot sends: home plus
                the first attack's offset.
    Input:      home (7,) float rad; attacks sequence of Attack.
    Output:     (7,) float rad.
    Complexity: O(dof).
    Hazards:    Only the first attack is used; later attacks are ignored in blind mode.
    """
    return offset_position(home, attacks[0]) if attacks else np.array(home, dtype=float)


def spoofed_state(schedule, t, position):
    """
    Purpose:    Gives the spoofed joint position at time t, or None when no attack is active.
    Input:      schedule AttackSchedule; t float s; position (7,) float rad, the true position.
    Output:     (7,) float rad or None.
    Complexity: O(n + dof) in the number of attacks.
    Hazards:    None.
    """
    attack = schedule.current(t)
    return None if attack is None else offset_position(position, attack)
