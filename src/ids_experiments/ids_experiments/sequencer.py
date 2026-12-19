"""
sequencer.py
What:  The PLC program as a list of steps (Move, Dwell, SetContext, Command) run one 10 ms scan at
       a time, like a PLC sequencer. The IDS ignores the 0.3 s after a payload context change
       (context guard), so the program settles at the grab pose, switches the context on, attaches
       on the next scan and lifts on the scan after (B23).
Core:  Sequencer.scan, Sequencer._advance, transfer_program, shuttle_program
Shell: none
"""

from dataclasses import dataclass

import numpy as np

from ids_experiments.trajectory import quintic
from testbed_params import load

NUMERICS = load("common", "numerics")


# TYPED
@dataclass(frozen=True)
class Move:
    """Quintic move to a joint target."""

    target: tuple
    duration: float
    label: str = ""


# TYPED
@dataclass(frozen=True)
class Dwell:
    """Hold still for a while."""

    duration: float
    label: str = ""


# TYPED
@dataclass(frozen=True)
class SetContext:
    """Tells the controller and the IDS whether the part is held, and its mass."""

    context: int
    mass: float
    label: str = ""


# TYPED
@dataclass(frozen=True)
class Command:
    """A discrete action for the cell: attach, detach or seat."""

    name: str
    label: str = ""
    args: tuple = ()


# TYPED
@dataclass
class ScanOutput:
    """What one PLC scan produces: the reference, the payload context, commands and progress."""

    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    context: int
    mass: float
    commands: list
    step: int
    label: str
    finished: bool


class Sequencer:
    """Runs a program step by step; passes=0 repeats it forever."""

    def __init__(self, start, program, passes=1):
        """
        Purpose:    Starts the program at a joint position.
        Input:      start (7,) float rad; program list of steps; passes int, 0 for endless.
        Output:     None.
        Complexity: O(steps) memory.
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
        self._mass = 0.0
        self._finished = not self._program

    @property
    def completed_passes(self):
        """
        Purpose:    Counts the finished passes through the program.
        Input:      None.
        Output:     int.
        Complexity: O(1).
        Hazards:    None.
        """
        return self._completed

    @property
    def finished(self):
        """
        Purpose:    Tells whether all requested passes are done.
        Input:      None.
        Output:     bool.
        Complexity: O(1).
        Hazards:    None.
        """
        return self._finished

    def scan(self, t):
        """
        Purpose:    Runs one PLC scan and returns the reference for it.
        Input:      t float s since streaming started.
        Output:     ScanOutput.
        Complexity: O(dof).
        Hazards:    Each step starts on the scan after the previous one ends; a command or context
                    step takes one scan.
        """
        zero = np.zeros_like(self._hold)
        position, velocity, acceleration = self._hold.copy(), zero.copy(), zero.copy()
        commands = []
        label = ""
        index = self._index
        if not self._finished:
            step = self._program[self._index]
            label = step.label
            if self._started_at is None:
                self._started_at = t
                self._from = self._hold.copy()
                if isinstance(step, Command):
                    commands.append(step)
                elif isinstance(step, SetContext):
                    self._context = step.context
                    self._mass = step.mass if step.context else 0.0
            elapsed = t - self._started_at
            done = True
            if isinstance(step, Move):
                position, velocity, acceleration = quintic(
                    self._from, step.target, step.duration, elapsed
                )
                done = elapsed >= step.duration - NUMERICS.eps
                if done:
                    self._hold = np.asarray(step.target, dtype=float).copy()
            elif isinstance(step, Dwell):
                done = elapsed >= step.duration - NUMERICS.eps
            if done:
                self._advance()
        return ScanOutput(
            position,
            velocity,
            acceleration,
            self._context,
            self._mass,
            commands,
            index,
            label,
            self._finished,
        )

    def _advance(self):
        """
        Purpose:    Moves to the next step, counting passes and finishing after the last one.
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


def transfer_program(source, destination, mass, travel_time, approach_time, dwell, place=None):
    """
    Purpose:    Builds the steps that carry the part from one station to the other, in the handover
                order the context guard needs (settle, payload on, attach, lift; payload off,
                detach).
    Input:      source, destination dict with hover, grab, drop joint targets (7,) rad; mass float
                kg; travel_time, approach_time, dwell float s; place (2,) float m or None, where to
                re-seat the part.
    Output:     list of steps.
    Complexity: O(1).
    Hazards:    Re-seating puts the part back on its pad as a locating nest would; without it the
                part drifts a little on every drop (B23).
    """
    program = [
        Move(tuple(source["hover"]), travel_time, "to source hover"),
        Move(tuple(source["grab"]), approach_time, "descend to grab"),
        Dwell(dwell, "settle at grab"),
        SetContext(1, mass, "payload on"),
        Command("attach", "attach"),
        Move(tuple(source["hover"]), approach_time, "lift"),
        Move(tuple(destination["hover"]), travel_time, "transfer"),
        Move(tuple(destination["drop"]), approach_time, "lower"),
        SetContext(0, 0.0, "payload off"),
        Command("detach", "release"),
        Dwell(dwell, "settle release"),
    ]
    if place is not None:
        program.append(Command("seat", "seat part", tuple(place)))
    program.append(Move(tuple(destination["hover"]), approach_time, "retreat"))
    return program


def shuttle_program(a, b, mass, travel_time, approach_time, dwell, places=None):
    """
    Purpose:    Builds one full cycle, A to B and back.
    Input:      a, b station dicts; mass float kg; travel_time, approach_time, dwell float s;
                places pair of (2,) positions or None.
    Output:     list of steps.
    Complexity: O(1).
    Hazards:    None.
    """
    to_b, to_a = places if places is not None else (None, None)
    return transfer_program(
        a, b, mass, travel_time, approach_time, dwell, to_b
    ) + transfer_program(b, a, mass, travel_time, approach_time, dwell, to_a)
