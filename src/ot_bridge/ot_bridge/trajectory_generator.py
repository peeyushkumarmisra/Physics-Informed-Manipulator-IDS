"""
trajectory_generator.py
What:  The trajectory generator shared by the robot gateway and the IDS replica: turns the PLC's
       discrete command (move to a target in a given time, or hold) into a smooth quintic
       reference, timed by the PLC's own step clock, and follows the PLC's runs and scans.
Core:  TrajectoryGenerator.step, SeqUnwrapper.update, CommandFollower.update
Shell: none
"""

from dataclasses import dataclass

import numpy as np

from ids_experiments.trajectory import quintic
from ot_bridge.modbus_map import DOF, KIND_MOVE
from testbed_params import load

PARAMS = load("ot_bridge", "trajectory_generator")
MODBUS = load("common", "modbus")
NUMERICS = load("common", "numerics")
UNITS = load("common", "units")

SEQ_MODULUS = MODBUS.u16_max + 1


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
        self._target = self._hold.copy()
        self._step = None
        self._kind = None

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

    def step(self, command, hold=False):
        """
        Purpose:    Gives the reference for one PLC scan. The time inside a move is the PLC's own
                    step clock (command.elapsed_ms), so the gateway and the replica compute the
                    same reference from the same scan, and a PLC pause freezes the motion.
        Input:      command CellCommand; hold bool, true while the PLC asserts safe stop.
        Output:     (position, velocity, acceleration), each (7,) float.
        Complexity: O(dof).
        Hazards:    Non-move commands jump the hold to the target at once. A new step after a
                    move starts from that move's target even if its last scan was missed, because
                    the PLC only leaves a move once it is complete.
        """
        target = np.asarray(command.q_target, dtype=float)
        if command.step != self._step:
            if self._kind == KIND_MOVE:
                self._hold = self._target.copy()
            self._step = command.step
            self._from = self._hold.copy()
        self._kind = command.kind
        self._target = target.copy()
        if command.kind == KIND_MOVE:
            duration = command.duration_ms / UNITS.ms_per_s
            elapsed = command.elapsed_ms / UNITS.ms_per_s
            position, velocity, acceleration = quintic(self._from, target, duration, elapsed)
            if duration <= 0.0 or elapsed >= duration - NUMERICS.eps:
                self._hold = target.copy()
        else:
            self._hold = target.copy()
            position, velocity, acceleration = target.copy(), np.zeros(DOF), np.zeros(DOF)
        if hold:
            return position, np.zeros(DOF), np.zeros(DOF)
        return position, velocity, acceleration


class SeqUnwrapper:
    """Turns the PLC's 16-bit scan counter into a counter that never wraps."""

    def __init__(self):
        """
        Purpose:    Starts with no value seen.
        Input:      None.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self._last = None
        self._wraps = 0

    def update(self, raw):
        """
        Purpose:    Unwraps one observed counter value.
        Input:      raw int, 0..65535.
        Output:     int, raw plus 65536 for every wrap seen.
        Complexity: O(1).
        Hazards:    Two readers agree only if neither misses a whole wrap (655 s at 10 ms scans).
        """
        if self._last is not None and raw < self._last:
            self._wraps += 1
        self._last = raw
        return raw + self._wraps * SEQ_MODULUS


# TYPED
@dataclass
class Sample:
    """One reference sample for the controller or the IDS."""

    seq: int
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    context: int
    mass: float


class CommandFollower:
    """
    The part of the gateway and the replica that must match exactly: restarts on a new PLC run,
    unwraps the scan counter, drops repeated scans and generates the reference.
    """

    def __init__(self, start, payload_mass):
        """
        Purpose:    Sets the start pose of every run and the payload mass to report.
        Input:      start (7,) float rad; payload_mass float kg.
        Output:     None.
        Complexity: O(dof).
        Hazards:    None.
        """
        self._start = np.asarray(start, dtype=float).copy()
        self._mass = payload_mass
        self.run = None
        self._reset(None)

    def _reset(self, run):
        """
        Purpose:    Starts following a new run from the start pose.
        Input:      run int or None.
        Output:     None.
        Complexity: O(dof).
        Hazards:    None.
        """
        self.run = run
        self._generator = TrajectoryGenerator(self._start)
        self._unwrapper = SeqUnwrapper()
        self._last_seq = None

    def end_run(self):
        """
        Purpose:    Forgets the finished run, so the next one restarts at the start pose even when
                    the PLC gives it the same id.
        Input:      None.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self.run = None

    def update(self, command, safe_stop=False):
        """
        Purpose:    Gives the reference sample for a newly seen PLC scan.
        Input:      command CellCommand; safe_stop bool.
        Output:     Sample, or None when this scan was already seen. Its seq is the run id
                    shifted by run_seq_bits plus the unwrapped scan count, so it rises across
                    runs as long as run ids do.
        Complexity: O(dof).
        Hazards:    A change of command.run restarts the generator at the start pose.
        """
        if command.run != self.run:
            self._reset(command.run)
        scans = self._unwrapper.update(int(command.seq))
        seq = (int(command.run) << PARAMS.run_seq_bits) + scans
        if seq == self._last_seq:
            return None
        self._last_seq = seq
        position, velocity, acceleration = self._generator.step(command, hold=safe_stop)
        context = int(command.context)
        return Sample(
            seq, position, velocity, acceleration, context, self._mass if context else 0.0
        )
