"""
trajectory_generator.py
What:  The robot-side trajectory generator: turns the PLC's discrete command (move to a target in a
       given time, or hold) into a smooth quintic reference every scan.
Core:  TrajectoryGenerator.step
Shell: none
"""

import numpy as np

from ids_experiments.trajectory import quintic
from ot_bridge.modbus_map import DOF, KIND_MOVE
from testbed_params import load

NUMERICS = load("common", "numerics")
UNITS = load("common", "units")


class TrajectoryGenerator:
    """Follows PLC commands step by step from the held pose."""

    def __init__(self, start):
        """
        Purpose:    Starts holding a joint position.
        Input:      start (7,) float rad.
        Output:     None.
        Complexity: O(dof).
        Hazards:    None.
        """
        self._hold = np.asarray(start, dtype=float).copy()
        self._from = self._hold.copy()
        self._step = None
        self._started_at = None

    @property
    def hold(self):
        """
        Purpose:    Gives the pose currently held.
        Input:      None.
        Output:     (7,) float rad, a copy.
        Complexity: O(dof).
        Hazards:    None.
        """
        return self._hold.copy()

    def step(self, t, command):
        """
        Purpose:    Gives the reference for one scan of the current command; a new step number
                    starts a new move from the held pose.
        Input:      t float s; command CellCommand.
        Output:     (position, velocity, acceleration), each (7,) float.
        Complexity: O(dof).
        Hazards:    Non-move commands jump the hold to the target at once.
        """
        target = np.asarray(command.q_target, dtype=float)
        if command.step != self._step:
            self._step = command.step
            self._started_at = t
            self._from = self._hold.copy()
        elapsed = t - self._started_at
        if command.kind == KIND_MOVE:
            duration = command.duration_ms / UNITS.ms_per_s
            position, velocity, acceleration = quintic(self._from, target, duration, elapsed)
            if duration <= 0.0 or elapsed >= duration - NUMERICS.eps:
                self._hold = target.copy()
            return position, velocity, acceleration
        self._hold = target.copy()
        return target.copy(), np.zeros(DOF), np.zeros(DOF)
