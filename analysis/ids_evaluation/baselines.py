"""
baselines.py
What:  Simpler detectors to compare the IDS with (C22). static: |z| > limit on the standardised
       disturbance of the v2 IDS; ewma: one EWMA of z instead of the fast/slow pair; momentum: a
       generalised-momentum observer on the measured torque, the classical collision-detection
       residual r = K*(p - p0 - integral(tau + C^T v - g + r)). Each gets the IDS's debounce and
       hysteresis and the lowest limit that raises no alarm on the training part of a nominal run.
Core:  DetectorRules, Standardiser, static_statistic, ewma_statistic, lowest_quiet_limit,
       alarm_series, status_from_alarms, context_mass, measurement_arrays
Shell: MomentumObserver (Pinocchio model state)
"""

from dataclasses import dataclass
import math

import numpy as np

from ids_evaluation import layout
from testbed_params import load

PARAMS = load("ids_evaluation", "baselines")
NUMERICS = load("common", "numerics")
PAYLOAD = load("common", "payload")


# TYPED
@dataclass(frozen=True)
class DetectorRules:
    """Debounce, clear count and hysteresis, the same rules the IDS uses."""

    debounce: int = PARAMS.debounce_windows
    clear_count: int = PARAMS.clear_windows
    hysteresis: float = PARAMS.hysteresis


# TYPED
@dataclass(frozen=True)
class Standardiser:
    """Per-joint mean and spread learned on training data."""

    mean: np.ndarray
    std: np.ndarray

    @classmethod
    def fit(cls, x, floor=NUMERICS.eps):
        """
        Purpose:    Learns the mean and standard deviation per column.
        Input:      x (n, k) float; floor float, smallest allowed deviation.
        Output:     Standardiser.
        Complexity: O(n * k).
        Hazards:    A constant column gets the floor as its deviation.
        """
        x = np.asarray(x, dtype=float)
        return cls(x.mean(axis=0), np.maximum(x.std(axis=0), floor))

    def __call__(self, x):
        """
        Purpose:    Standardises data with the learned values.
        Input:      x (n, k) float.
        Output:     (n, k) float.
        Complexity: O(n * k).
        Hazards:    None.
        """
        return (np.asarray(x, dtype=float) - self.mean) / self.std


def static_statistic(z):
    """
    Purpose:    The static detector's statistic.
    Input:      z (n, k) float, standardised disturbance.
    Output:     (n, k) float, |z|.
    Complexity: O(n * k).
    Hazards:    None.
    """
    return np.abs(z)


def ewma_statistic(z, lam=PARAMS.ewma_lambda):
    """
    Purpose:    One EWMA of z, scaled to unit variance in steady state.
    Input:      z (n, k) float; lam float, smoothing factor in (0, 1].
    Output:     (n, k) float.
    Complexity: O(n * k).
    Hazards:    lam outside (0, 2) gives a meaningless scale.
    """
    z = np.asarray(z, dtype=float)
    out = np.empty_like(z)
    e = np.zeros(z.shape[1])
    for i, row in enumerate(z):
        e = lam * row + (1.0 - lam) * e
        out[i] = e
    return np.abs(out) / math.sqrt(lam / (2.0 - lam))


def lowest_quiet_limit(statistic, rules=DetectorRules(), skip=0):
    """
    Purpose:    Finds the smallest limit that raises no debounced alarm on training data, a choice
                that favours the baseline.
    Input:      statistic (n, k) float; rules DetectorRules; skip int, leading windows to ignore.
    Output:     float.
    Complexity: O(n * k * debounce).
    Hazards:    ValueError when the training data is shorter than the debounce.
    """
    s = np.asarray(statistic, dtype=float)[skip:]
    n = rules.debounce
    if len(s) < n:
        raise ValueError("training data shorter than the debounce")
    windows = np.lib.stride_tricks.sliding_window_view(s, n, axis=0)
    return float(windows.min(axis=-1).max()) * (1.0 + NUMERICS.eps) + NUMERICS.eps_tiny


def alarm_series(statistic, limit, rules=DetectorRules()):
    """
    Purpose:    Applies per-joint debounce and hysteresis; the primary joint is the one furthest
                above its limit at onset.
    Input:      statistic (n, k) float; limit float or (k,) float; rules DetectorRules.
    Output:     (alarm (n,) bool, primary (n,) int, -1 when quiet).
    Complexity: O(n * k).
    Hazards:    None.
    """
    s = np.asarray(statistic, dtype=float)
    n, k = s.shape
    lim = np.broadcast_to(np.asarray(limit, dtype=float), (k,))
    over = np.zeros(k, dtype=int)
    under = np.zeros(k, dtype=int)
    active = np.zeros(k, dtype=bool)
    alarm = np.zeros(n, dtype=bool)
    primary = np.full(n, -1)
    current = -1
    for i in range(n):
        row = s[i]
        above = row > lim
        below = row < rules.hysteresis * lim
        over = np.where(~active & above, over + 1, np.where(active, over, 0))
        under = np.where(active & below, under + 1, np.where(active, 0, under))
        start = ~active & (over >= rules.debounce)
        stop = active & (under >= rules.clear_count)
        active = (active | start) & ~stop
        over[stop] = 0
        under[start] = 0
        alarm[i] = active.any()
        if alarm[i] and (i == 0 or not alarm[i - 1]):
            current = int(np.argmax(row / lim))
        primary[i] = current if alarm[i] else -1
    return alarm, primary


def status_from_alarms(alarm, primary, statistic, limit):
    """
    Purpose:    Packs a baseline's alarms into the status layout, so the IDS metrics score it.
    Input:      alarm (n,) bool; primary (n,) int; statistic (n, dof) float; limit float or (dof,).
    Output:     (n, STATUS_COLUMNS) float.
    Complexity: O(n * dof).
    Hazards:    None.
    """
    n = len(alarm)
    status = np.zeros((n, layout.STATUS_COLUMNS))
    status[:, layout.MODE] = layout.ARMED
    status[:, layout.ALARM] = alarm
    status[:, layout.PRIMARY] = primary
    status[:, layout.FAST] = statistic
    status[:, layout.LIMIT] = limit
    return status


def context_mass(reference, t):
    """
    Purpose:    Gives the payload mass in effect at each time, from the PLC's payload context and
                mass, as the controller and the IDS use them.
    Input:      reference (m, REFERENCE_COLUMNS) float; t (n,) float s.
    Output:     (n,) float kg.
    Complexity: O(n log m).
    Hazards:    Times before the first reference get zero.
    """
    ref = np.asarray(reference, dtype=float)
    idx = np.searchsorted(ref[:, 0], t, side="right") - 1
    out = np.zeros(len(t))
    ok = idx >= 0
    out[ok] = np.where(ref[idx[ok], 2] != 0.0, ref[idx[ok], 3], 0.0)
    return out


class MomentumObserver:
    """
    Generalised-momentum observer with Pinocchio, the robot URDF and the nominal payload at the
    tool.
    """

    def __init__(
        self,
        urdf,
        gain=PARAMS.observer_gain,
        tip_joint="joint_a7",
        payload_com=PAYLOAD.com_m,
        payload_inertia=PAYLOAD.inertia_kgm2,
        guard=PARAMS.observer_guard,
    ):
        """
        Purpose:    Builds the Pinocchio model and stores the observer settings.
        Input:      urdf str; gain float 1/s; tip_joint str; payload_com (3,) float m;
                    payload_inertia float kg*m^2; guard float s, restart time after a payload
                    change.
        Output:     None.
        Complexity: O(model size).
        Hazards:    ImportError without Pinocchio.
        """
        import pinocchio as pin

        self._pin = pin
        self.model = pin.buildModelFromXML(urdf)
        self.data = self.model.createData()
        self.tip = self.model.getJointId(tip_joint)
        self.base = self.model.inertias[self.tip].copy()
        self.gain = float(gain)
        self.com = np.array(payload_com, dtype=float)
        self.inertia = np.eye(3) * float(payload_inertia)
        self.guard = float(guard)
        self._mass = None

    def _payload(self, mass):
        """
        Purpose:    Adds or removes the payload inertia at the tool when the mass changes.
        Input:      mass float kg.
        Output:     None.
        Complexity: O(model size) on a change, O(1) otherwise.
        Hazards:    None.
        """
        if mass == self._mass:
            return
        pin = self._pin
        self.model.inertias[self.tip] = (
            self.base + pin.Inertia(mass, self.com, self.inertia)
            if mass > 0.0
            else self.base.copy()
        )
        self.data = self.model.createData()
        self._mass = mass

    def residual(self, t, q, v, tau, mass):
        """
        Purpose:    Computes the observer residual for every sample; it restarts after a payload
                    change because the model jumps, and integrates with the trapezoid rule.
        Input:      t (n,) float s; q, v (n, dof) float rad, rad/s; tau (n, dof) float N*m; mass
                    (n,) float kg.
        Output:     (n, dof) float N*m.
        Complexity: O(n * model cost).
        Hazards:    Accuracy depends on the 100 Hz measurement rate; gaps in t degrade the
                    integral.
        """
        pin = self._pin
        n = len(t)
        out = np.zeros((n, q.shape[1]))
        r = np.zeros(q.shape[1])
        p0 = None
        f_prev = None
        integral = np.zeros(q.shape[1])
        changed = -math.inf
        for k in range(n):
            if self._mass is not None and mass[k] != self._mass:
                changed = t[k]
            self._payload(float(mass[k]))
            m = pin.crba(self.model, self.data, q[k])
            m = np.triu(m) + np.triu(m, 1).T
            c = pin.computeCoriolisMatrix(self.model, self.data, q[k], v[k])
            g = pin.computeGeneralizedGravity(self.model, self.data, q[k])
            p = m @ v[k]
            f = tau[k] + c.T @ v[k] - g
            if p0 is None or t[k] - changed < self.guard:
                p0, integral, r = p, np.zeros_like(p), np.zeros_like(p)
            else:
                dt = t[k] - t[k - 1]
                integral = integral + (0.5 * (f + f_prev) + r) * dt
                r = self.gain * (p - p0 - integral)
            f_prev = f
            out[k] = r
        return out


def measurement_arrays(measurement):
    """
    Purpose:    Splits a measurement array into time, position, velocity and torque.
    Input:      measurement (n, MEASUREMENT_COLUMNS) float.
    Output:     (t (n,), q (n, 7), v (n, 7), tau (n, 7)).
    Complexity: O(n).
    Hazards:    None.
    """
    m = np.asarray(measurement, dtype=float)
    return (
        m[:, 0],
        m[:, PARAMS.position_columns : PARAMS.position_columns_end],
        m[:, PARAMS.velocity_columns : PARAMS.velocity_columns_end],
        m[:, PARAMS.torque_columns : PARAMS.torque_columns_end],
    )
