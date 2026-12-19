"""
cover.py
What:  Hides a falsified setpoint from the IDS torque check by rewriting the reported torque (C24).
       The controller torque is Kp*(q_ref - q) + Kd*(v_ref - v), so a falsified setpoint (dq, dv)
       adds Kp*(dq + dv*dt) + Kd*dv, dt being the time since that setpoint arrived (held at most
       `hold` seconds).
Core:  TorqueCover.offset_torque, TorqueCover.falsify
Shell: TorqueCover.remember (keeps a bounded history of falsified setpoints)
"""

from collections import OrderedDict

import numpy as np
from testbed_params import load

PARAMS = load("ids_attacks", "cover")
ROBOT = load("common", "robot")

IIWA_KP = ROBOT.kp
IIWA_KD = ROBOT.kd


class TorqueCover:
    """
    Remembers how each forwarded setpoint was falsified and removes the matching extra torque from
    the robot's reported effort, so only the physics of the motion can reveal the attack.
    """

    def __init__(self, kp=IIWA_KP, kd=IIWA_KD, hold=PARAMS.hold_s, history=PARAMS.history):
        """
        Purpose:    Sets the controller gains the attacker is assumed to know
                    (iiwa_sim/config/controllers.yaml) and the history limits.
        Input:      kp, kd (7,) float N*m/rad and N*m*s/rad, controller gains; hold float s,
                    longest time a setpoint is held; history int, setpoints remembered.
        Output:     None.
        Complexity: O(1) time and memory.
        Hazards:    Gains that differ from the real controller leave a torque residual the IDS can
                    see.
        """
        self._kp = np.array(kp, dtype=float)
        self._kd = np.array(kd, dtype=float)
        self._hold = float(hold)
        self._history = int(history)
        self._offsets = OrderedDict()

    def remember(self, seq, stamp, dq, dv):
        """
        Purpose:    Records how far the setpoint with this sequence number was falsified, so its
                    torque can be removed later.
        Input:      seq int, setpoint sequence number; stamp float s, receive time; dq (7,) float
                    rad and dv (7,) float rad/s, the falsification.
        Output:     None; a clean (all-zero) offset forgets the sequence number instead.
        Complexity: O(1) amortised time, O(history) memory.
        Hazards:    Oldest entries are dropped beyond `history`; a late measurement for a dropped
                    sequence gets no cover.
        """
        dq = np.asarray(dq, dtype=float)
        dv = np.asarray(dv, dtype=float)
        if not np.any(dq) and not np.any(dv):
            self._offsets.pop(int(seq), None)
            return
        self._offsets[int(seq)] = (float(stamp), dq.copy(), dv.copy())
        while len(self._offsets) > self._history:
            self._offsets.popitem(last=False)

    def offset_torque(self, seq, t):
        """
        Purpose:    Computes the extra torque the controller produced at time t because of one
                    falsified setpoint.
        Input:      seq int, setpoint sequence number; t float s, measurement time.
        Output:     (7,) float N*m; zeros for unknown or clean sequence numbers.
        Complexity: O(dof) time and memory.
        Hazards:    After `hold` seconds the damping term is dropped and the position term is
                    frozen, matching the controller's hold.
        """
        entry = self._offsets.get(int(seq))
        if entry is None:
            return np.zeros_like(self._kp)
        stamp, dq, dv = entry
        dt = max(t - stamp, 0.0)
        if dt > self._hold:
            return self._kp * (dq + dv * self._hold)
        return self._kp * (dq + dv * dt) + self._kd * dv

    def falsify(self, effort, seq, t):
        """
        Purpose:    Rewrites a reported torque to what the trusted reference would have produced.
        Input:      effort (7,) float N*m, reported torque; seq int; t float s.
        Output:     (7,) float N*m, effort minus offset_torque(seq, t).
        Complexity: O(dof) time and memory.
        Hazards:    None beyond offset_torque's.
        """
        return np.asarray(effort, dtype=float) - self.offset_torque(seq, t)
