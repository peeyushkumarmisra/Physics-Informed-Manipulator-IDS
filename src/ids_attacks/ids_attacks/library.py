"""
library.py
What:  The ten attack kinds and their ground truth (C19). On each attacked joint, with t the time
       since the attack started and m its magnitude: step q += m; ramp q += m*t, v += m; sine q +=
       m*sin(2*pi*f*t); scaling q = q0 + m*(q - q0), v = m*v; freeze holds the start sample; replay
       loops the `lag` seconds before the attack; delay forwards the sample from `lag` seconds
       earlier; noise q += normal(0, m); coordinated q += m_i on two or more joints; drift_mimic q
       -= c(t)*v with c(t) = m*min(t/duration, 1), which looks like growing viscous friction. Times
       are seconds after the first trusted reference; at most one attack is active.
Core:  make_attack, Attack, Truth, AttackSchedule.apply, AttackSchedule._effect
Shell: none
"""

from collections import deque
from dataclasses import dataclass
import math

import numpy as np
from testbed_params import load

PARAMS = load("ids_attacks", "library")
NUMERICS = load("common", "numerics")
ROBOT = load("common", "robot")

KINDS = (
    "step",
    "ramp",
    "sine",
    "scaling",
    "freeze",
    "replay",
    "delay",
    "noise",
    "coordinated",
    "drift_mimic",
)
LAGGED = ("replay", "delay")
DOF = ROBOT.dof


# TYPED
@dataclass(frozen=True)
class Attack:
    """One validated attack event; joints are 0-based (0 = a1)."""

    event_id: int
    kind: str
    joints: tuple
    magnitude: float
    start: float
    duration: float
    frequency: float = 0.0
    lag: float = 0.0
    magnitudes: tuple = ()
    seed: int = 0

    @property
    def end(self):
        """
        Purpose:    Gives the time the attack stops.
        Input:      None (uses start and duration).
        Output:     float s.
        Complexity: O(1).
        Hazards:    None.
        """
        return self.start + self.duration

    def active(self, t):
        """
        Purpose:    Tells whether the attack applies at time t (start inclusive, end exclusive).
        Input:      t float s since the first trusted reference.
        Output:     bool.
        Complexity: O(1).
        Hazards:    None.
        """
        return self.start <= t < self.end

    def joint_magnitudes(self):
        """
        Purpose:    Gives one magnitude per attacked joint, so per-joint (coordinated) and single
                    magnitudes are handled alike.
        Input:      None.
        Output:     tuple of float, one per joint in `joints`.
        Complexity: O(joints).
        Hazards:    None.
        """
        if self.magnitudes:
            return tuple(self.magnitudes)
        return (self.magnitude,) * len(self.joints)


# TYPED
@dataclass(frozen=True)
class Truth:
    """
    Ground truth for one forwarded sample, published on /attack/truth and used only to score the
    IDS.
    """

    attack_active: bool
    kind: str
    joint_mask: tuple
    magnitude: float
    event_id: int


NO_ATTACK = Truth(False, "", (False,) * DOF, 0.0, 0)


def _finite(value, what):
    """
    Purpose:    Rejects values that are not finite numbers before they reach an attack.
    Input:      value any; what str, field name for the error message.
    Output:     float.
    Complexity: O(1).
    Hazards:    ValueError for bools, non-numbers, NaN and infinity.
    """
    # CONTRACT
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{what} must be a finite number")
    return float(value)


def make_attack(
    event_id,
    kind,
    joints,
    magnitude=None,
    start=0.0,
    duration=0.0,
    frequency=0.0,
    lag=0.0,
    magnitudes=(),
    seed=0,
):
    """
    Purpose:    Builds and validates one attack from a scenario file, so a bad scenario fails
                before the run starts.
    Input:      event_id int >= 1; kind str in KINDS; joints iterable of 0-based joint numbers;
                magnitude float or None (max of magnitudes); start, duration float s; frequency
                float Hz (sine); lag float s (replay, delay); magnitudes per-joint floats; seed int
                (noise).
    Output:     Attack.
    Complexity: O(joints) time and memory.
    Hazards:    ValueError on unknown kinds, joints outside a1..a7 or repeated, non-finite numbers,
                duration <= 0, coordinated with fewer than two joints, sine without frequency,
                non-positive scaling, negative noise or drift magnitudes, and replay or delay
                without lag.
    """
    # CONTRACT
    if kind not in KINDS:
        raise ValueError(f"kind must be one of {KINDS}")
    if isinstance(event_id, bool) or not isinstance(event_id, int) or event_id < 1:
        raise ValueError("id must be a positive integer")
    joints = tuple(joints)
    if not joints or any(
        isinstance(j, bool) or not isinstance(j, int) or not 0 <= j < DOF for j in joints
    ):
        raise ValueError("joints must be joint numbers from 1 to 7")
    if len(set(joints)) != len(joints):
        raise ValueError("joints must not repeat")
    start = _finite(start, "start")
    duration = _finite(duration, "duration")
    if start < 0.0 or duration <= 0.0:
        raise ValueError("start must be >= 0 and duration > 0")
    magnitudes = tuple(_finite(m, "magnitudes") for m in (magnitudes or ()))
    if magnitudes and len(magnitudes) != len(joints):
        raise ValueError("magnitudes must have one value per joint")
    if magnitude is None:
        magnitude = max((abs(m) for m in magnitudes), default=0.0)
    magnitude = _finite(magnitude, "magnitude")
    frequency = _finite(frequency, "frequency")
    lag = _finite(lag, "lag")
    values = magnitudes or (magnitude,)
    if kind == "coordinated" and len(joints) < PARAMS.coordinated_min_joints:
        raise ValueError("coordinated attacks need at least two joints")
    if kind == "sine" and frequency <= 0.0:
        raise ValueError("sine attacks need frequency > 0")
    if kind == "scaling" and any(m <= 0.0 for m in values):
        raise ValueError("scaling factors must be positive")
    if kind == "noise" and any(m < 0.0 for m in values):
        raise ValueError("noise magnitudes must be >= 0")
    if kind in LAGGED and lag <= 0.0:
        raise ValueError(f"{kind} attacks need lag > 0")
    if kind == "drift_mimic" and any(m < 0.0 for m in values):
        raise ValueError("drift_mimic magnitudes must be >= 0")
    return Attack(
        event_id, kind, joints, magnitude, start, duration, frequency, lag, magnitudes, int(seed)
    )


class AttackSchedule:
    """
    All attacks of one scenario, sorted by start time, applied to the forwarded setpoint stream.
    """

    def __init__(self, attacks=()):
        """
        Purpose:    Sorts the attacks and sizes the sample history the lagged kinds need.
        Input:      attacks iterable of Attack.
        Output:     None.
        Complexity: O(n log n) time, O(n) memory in the number of attacks.
        Hazards:    History covers the longest lag plus one second; a longer lag added later would
                    be cut short.
        """
        self._attacks = sorted(attacks, key=lambda a: a.start)
        lags = [a.lag for a in self._attacks if a.kind in LAGGED]
        self._keep = (max(lags) + 1.0) if lags else 1.0
        self._history = deque()
        self._state = {}

    @property
    def attacks(self):
        """
        Purpose:    Lists the scheduled attacks in start order.
        Input:      None.
        Output:     list of Attack (a copy).
        Complexity: O(n).
        Hazards:    None.
        """
        return list(self._attacks)

    def current(self, t):
        """
        Purpose:    Finds the attack active at time t.
        Input:      t float s.
        Output:     Attack or None.
        Complexity: O(n) in the number of attacks.
        Hazards:    Overlapping attacks are not supported; the earliest-starting one wins.
        """
        for attack in self._attacks:
            if attack.active(t):
                return attack
        return None

    def apply(self, t, position, velocity, acceleration=None):
        """
        Purpose:    Falsifies one forwarded sample and reports the truth for scoring.
        Input:      t float s; position (7,) float rad; velocity (7,) float rad/s; acceleration
                    (7,) float rad/s^2 or None (zeros).
        Output:     (q, v, a, Truth): the possibly falsified (7,) arrays and the ground truth.
        Complexity: O(dof + h) time in the history length h, O(h) memory.
        Hazards:    Inputs are never modified; samples must arrive in time order for replay and
                    delay to be right.
        """
        q = np.array(position, dtype=float)
        v = np.array(velocity, dtype=float)
        a = np.zeros(DOF) if acceleration is None else np.array(acceleration, dtype=float)
        self._history.append((t, q.copy(), v.copy(), a.copy()))
        while len(self._history) > 1 and self._history[0][0] < t - self._keep:
            self._history.popleft()
        attack = self.current(t)
        if attack is None:
            return q, v, a, NO_ATTACK
        state = self._state.get(attack.event_id)
        if state is None:
            state = self._start(attack, q, v, a)
            self._state[attack.event_id] = state
        q2, v2, a2 = q.copy(), v.copy(), a.copy()
        tau = t - attack.start
        for j, m in zip(attack.joints, attack.joint_magnitudes()):
            self._effect(attack, state, j, m, t, tau, q, v, a, q2, v2, a2)
        mask = tuple(i in attack.joints for i in range(DOF))
        return q2, v2, a2, Truth(True, attack.kind, mask, attack.magnitude, attack.event_id)

    def _start(self, attack, q, v, a):
        """
        Purpose:    Captures the state an attack needs at its start: the start sample, the replay
                    window and the seeded noise generator.
        Input:      attack Attack; q, v, a (7,) float arrays at the start.
        Output:     dict of state.
        Complexity: O(h) time and memory for replay, O(1) otherwise.
        Hazards:    An empty replay window falls back to the oldest recorded sample.
        """
        state = {"q0": q.copy(), "v0": v.copy(), "a0": a.copy()}
        if attack.kind == "replay":
            t0 = attack.start - attack.lag
            segment = [s for s in self._history if t0 <= s[0] < attack.start]
            if not segment:
                segment = [self._history[0]]
            state["segment"] = segment
        if attack.kind == "noise":
            state["rng"] = np.random.default_rng([attack.seed, attack.event_id])
        return state

    def _lagged(self, t):
        """
        Purpose:    Finds the recorded sample at or just before time t, for replay and delay.
        Input:      t float s.
        Output:     tuple (t, q, v, a) from the history.
        Complexity: O(h) time, O(1) memory.
        Hazards:    Returns the oldest sample when t is older than the history.
        """
        target = None
        for sample in self._history:
            if sample[0] <= t:
                target = sample
            else:
                break
        return target if target is not None else self._history[0]

    def _effect(self, attack, state, j, m, t, tau, q, v, a, q2, v2, a2):
        """
        Purpose:    Applies the formula of one attack kind to one joint (see the file header).
        Input:      attack Attack; state dict from _start; j int joint; m float magnitude; t, tau
                    float s (absolute, since attack start); q, v, a (7,) original arrays; q2, v2,
                    a2 (7,) arrays written in place.
        Output:     None; q2, v2, a2 are updated.
        Complexity: O(1) per joint, O(window) for replay.
        Hazards:    drift_mimic divides by the attack duration, which make_attack guarantees is
                    positive.
        """
        kind = attack.kind
        if kind in ("step", "coordinated"):
            q2[j] += m
        elif kind == "ramp":
            q2[j] += m * tau
            v2[j] += m
        elif kind == "sine":
            w = 2.0 * math.pi * attack.frequency
            q2[j] += m * math.sin(w * tau)
            v2[j] += m * w * math.cos(w * tau)
            a2[j] -= m * w * w * math.sin(w * tau)
        elif kind == "scaling":
            q2[j] = state["q0"][j] + m * (q[j] - state["q0"][j])
            v2[j] = m * v[j]
            a2[j] = m * a[j]
        elif kind == "freeze":
            q2[j] = state["q0"][j]
            v2[j] = 0.0
            a2[j] = 0.0
        elif kind == "replay":
            segment = state["segment"]
            period = max(attack.lag, NUMERICS.eps)
            target = segment[0][0] + math.fmod(tau, period)
            chosen = segment[0]
            for sample in segment:
                if sample[0] <= target:
                    chosen = sample
                else:
                    break
            q2[j], v2[j], a2[j] = chosen[1][j], chosen[2][j], chosen[3][j]
        elif kind == "delay":
            sample = self._lagged(t - attack.lag)
            q2[j], v2[j], a2[j] = sample[1][j], sample[2][j], sample[3][j]
        elif kind == "noise":
            q2[j] += state["rng"].normal(0.0, m) if m > 0.0 else 0.0
        elif kind == "drift_mimic":
            c = m * min(tau / attack.duration, 1.0)
            rate = m / attack.duration if tau < attack.duration else 0.0
            q2[j] -= c * v[j]
            v2[j] -= c * a[j] + rate * v[j]
