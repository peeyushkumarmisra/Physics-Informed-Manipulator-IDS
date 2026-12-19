"""
halt.py
What:  Scores the halt chain of a run: when the IDS alarmed, when the alarm message arrived, when
       the robot halted, the latency between them, and how still the arm stayed while halted.
Core:  first_alarm, first_alarm_message, halt_summary
Shell: none
"""

import json
import math

import numpy as np

from ids_evaluation import layout
from testbed_params import load

PARAMS = load("ids_evaluation", "halt")
NUMERICS = load("common", "numerics")

T, HALTED = PARAMS.time_halted_columns
Q = slice(PARAMS.position_columns, PARAMS.position_columns_end)
V = slice(PARAMS.velocity_columns, PARAMS.velocity_columns_end)
FIELDS = (
    "run",
    "requested",
    "alarm",
    "alarm_message",
    "first_halt",
    "latency",
    "held_to_end",
    "halted_s",
    "max_speed",
    "hold_drift",
)


def first_alarm(export, name="v2", after=0.0):
    """
    Purpose:    Finds the first armed alarm of one IDS instance.
    Input:      export dict of arrays (export.npz); name str, instance; after float s since the run
                start.
    Output:     float s, or NaN when there is none.
    Complexity: O(windows).
    Hazards:    None.
    """
    status = export.get(name)
    if status is None or not len(status):
        return math.nan
    t = export[f"{name}_t"] - float(export["start"])
    alarm = (
        (status[:, layout.ALARM] > 0.5) & (status[:, layout.MODE] == layout.ARMED) & (t >= after)
    )
    idx = np.nonzero(alarm)[0]
    return float(t[idx[0]]) if len(idx) else math.nan


def first_alarm_message(export, after):
    """
    Purpose:    Finds the first /ids/alarm message at or shortly before an alarm time.
    Input:      export dict; after float s.
    Output:     float s, or NaN.
    Complexity: O(messages).
    Hazards:    Looks back a little before the alarm, since the message and the status window are
                stamped separately.
    """
    rows = np.asarray(export.get("alarm_topic", np.zeros((0, 2))), dtype=float)
    if not len(rows) or math.isnan(after):
        return math.nan
    t = rows[:, 0] - float(export["start"])
    idx = np.nonzero((rows[:, 1] > 0.5) & (t >= after - PARAMS.alarm_lookback_s))[0]
    return float(t[idx[0]]) if len(idx) else math.nan


def halt_summary(export, settle=PARAMS.settle_s):
    """
    Purpose:    Builds one halt row for a run: requested or not, alarm, alarm message, first halt,
                latency, whether the halt held to the end, halted time, largest speed after
                settling and the drift while held.
    Input:      export dict; settle float s, time allowed to come to rest.
    Output:     dict with the FIELDS keys, or None when the run never tracked or never halted
                without being asked to.
    Complexity: O(samples).
    Hazards:    Halts before the first tracking sample are ignored; only halts at or after the
                alarm count.
    """
    m = np.asarray(export["measurement"], dtype=float)
    try:
        requested = bool(json.loads(str(export.get("scenario", "{}"))).get("halt_on_alarm"))
    except ValueError:
        requested = False
    if not len(m):
        return None
    start = float(export["start"])
    t = m[:, T] - start
    halted = m[:, HALTED] > 0.5
    tracking = np.nonzero(~halted)[0]
    if not len(tracking):
        return None
    candidates = np.nonzero(halted & (np.arange(len(t)) > tracking[0]))[0]
    if not requested and not len(candidates):
        return None
    alarm = first_alarm(export)
    row = {
        "run": str(export["run"]),
        "requested": requested,
        "alarm": alarm,
        "alarm_message": first_alarm_message(export, alarm),
        "first_halt": math.nan,
        "latency": math.nan,
        "held_to_end": False,
        "halted_s": 0.0,
        "max_speed": math.nan,
        "hold_drift": math.nan,
    }
    if math.isfinite(alarm):
        candidates = candidates[t[candidates] >= alarm - NUMERICS.eps]
    if not len(candidates):
        return row
    k = int(candidates[0])
    run_end = np.nonzero(~halted[k:])[0]
    stop = k + int(run_end[0]) if len(run_end) else len(t)
    hold = slice(k, stop)
    settled = t[hold] >= t[k] + settle
    speeds = np.abs(m[hold, V][settled]) if settled.any() else np.zeros((0, layout.DOF))
    row.update(
        {
            "first_halt": float(t[k]),
            "latency": float(t[k] - alarm) if math.isfinite(alarm) else math.nan,
            "held_to_end": stop == len(t),
            "halted_s": float(t[stop - 1] - t[k]) if stop > k else 0.0,
            "max_speed": float(speeds.max()) if speeds.size else math.nan,
            "hold_drift": float(np.abs(m[hold, Q] - m[k, Q]).max()),
        }
    )
    return row
