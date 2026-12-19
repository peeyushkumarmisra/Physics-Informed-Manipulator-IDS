"""
soft_sequencer.py
What:  The PLC sequencer in Python: plays the program as discrete CellCommands (move, dwell, idle)
       with gripper and context bits, the step clock and the seat count, as the ST program does.
Core:  SoftSequencer.scan, SoftSequencer._advance
Shell: none
"""

import numpy as np

from ids_experiments.sequencer import Command, Dwell, Move, SetContext
from ot_bridge.modbus_map import CellCommand, KIND_DWELL, KIND_IDLE, KIND_MOVE
from testbed_params import load

NUMERICS = load("common", "numerics")
UNITS = load("common", "units")

ATTACH_NAMES = ("attach",)
DETACH_NAMES = ("detach", "release")


class SoftSequencer:
    """Runs a program one PLC scan at a time; passes=0 repeats it forever."""

    def __init__(self, start, program, passes=1):
        """
        Purpose:    Starts the program at a joint position.
        Input:      start (7,) float rad; program list of steps; passes int.
        Output:     None.
        Complexity: O(steps).
        Hazards:    An empty program is finished at once.
        """
        self._hold = np.asarray(start, dtype=float).copy()
        self._from = self._hold.copy()
        self._program = list(program)
        self._passes = passes
        self._completed = 0
        self._index = 0
        self._started_at = None
        self._context = 0
        self._gripper = 0
        self._seats = 0
        self._seq = 0
        self._finished = not self._program

    @property
    def completed_passes(self):
        """
        Purpose:    Counts the finished passes.
        Input:      None.
        Output:     int.
        Complexity: O(1).
        Hazards:    None.
        """
        return self._completed

    @property
    def finished(self):
        """
        Purpose:    Tells whether all passes are done.
        Input:      None.
        Output:     bool.
        Complexity: O(1).
        Hazards:    None.
        """
        return self._finished

    def scan(self, t):
        """
        Purpose:    Runs one scan and gives the command block and any seat request.
        Input:      t float s.
        Output:     (CellCommand, seat (2,) float m or None).
        Complexity: O(dof).
        Hazards:    The sequence number increases on every scan, even while idle.
        """
        index = self._index
        kind = KIND_IDLE
        target = self._hold.copy()
        duration_ms = 0
        elapsed_ms = 0
        seat = None
        if not self._finished:
            step = self._program[self._index]
            if self._started_at is None:
                self._started_at = t
                self._from = self._hold.copy()
                if isinstance(step, Command):
                    if step.name in ATTACH_NAMES:
                        self._gripper = 1
                    elif step.name in DETACH_NAMES:
                        self._gripper = 0
                    elif step.name == "seat":
                        seat = step.args
                        self._seats += 1
                elif isinstance(step, SetContext):
                    self._context = int(step.context)
            elapsed = t - self._started_at
            done = True
            if isinstance(step, Move):
                kind = KIND_MOVE
                target = np.asarray(step.target, dtype=float)
                duration_ms = int(round(step.duration * UNITS.ms_per_s))
                elapsed_ms = int(round(elapsed * UNITS.ms_per_s))
                done = elapsed >= step.duration - NUMERICS.eps
                if done:
                    self._hold = target.copy()
            elif isinstance(step, Dwell):
                kind = KIND_DWELL
                target = self._hold.copy()
                elapsed_ms = int(round(elapsed * UNITS.ms_per_s))
                done = elapsed >= step.duration - NUMERICS.eps
            if done:
                self._advance()
        command = CellCommand(
            seq=self._seq,
            step=index,
            kind=kind,
            duration_ms=duration_ms,
            context=self._context,
            gripper=self._gripper,
            passes=self._completed,
            finished=int(self._finished),
            elapsed_ms=elapsed_ms,
            seats=self._seats,
            q_target=target,
        )
        self._seq += 1
        return command, seat

    def _advance(self):
        """
        Purpose:    Moves to the next step, counting passes.
        Input:      None.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self._started_at = None
        self._index += 1
        if self._index >= len(self._program):
            self._index = 0
            self._completed += 1
            if self._passes and self._completed >= self._passes:
                self._finished = True
