"""
layout.py
What:  Column layouts shared by every module: the IDS status (one row per window), the trusted
       reference, the measurement, the attack truth, the friction truth and the ids_replay output.
       Export, replay, metrics and plots must agree exactly, or a latency would be measured on the
       wrong joint.
Core:  mask_bits, joints_of, joint_label, kind_index, kind_name, status_from_replay, pad_status
Shell: none
"""

import numpy as np
from testbed_params import load

PARAMS = load("ids_evaluation", "layout")
REPLAY_LAYOUT = load("common", "replay_layout")
ROBOT = load("common", "robot")

DOF = ROBOT.dof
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
INSTANCES = {"v2": "/ids/status", "thesis": "/ids_thesis/status"}

MODE, ALARM, LATCHED, PRIMARY, MASK, NIS = PARAMS.status_scalar_columns
DISTURBANCE = slice(PARAMS.disturbance_columns, PARAMS.disturbance_columns_end)
FAST = slice(PARAMS.fast_columns, PARAMS.fast_columns_end)
SLOW = slice(PARAMS.slow_columns, PARAMS.slow_columns_end)
COMMAND = slice(PARAMS.command_columns, PARAMS.command_columns_end)
FRICTION = slice(PARAMS.friction_columns, PARAMS.friction_columns_end)
LIMIT = PARAMS.limit_column
STATUS_COLUMNS = PARAMS.status_columns
ARMED = PARAMS.mode_armed

REFERENCE_COLUMNS = REPLAY_LAYOUT.reference_columns
MEASUREMENT_COLUMNS = REPLAY_LAYOUT.measurement_columns
ATTACK_COLUMNS = PARAMS.attack_columns
FRICTION_TRUTH_COLUMNS = PARAMS.friction_truth_columns

R_T, R_MODE, R_VALID, R_ALARM, R_LATCHED, R_PRIMARY, R_ONSET, R_NIS = range(
    PARAMS.replay_scalar_columns
)
R_DISTURBANCE = slice(PARAMS.replay_disturbance_columns, PARAMS.replay_disturbance_columns_end)
R_FAST = slice(PARAMS.replay_fast_columns, PARAMS.replay_fast_columns_end)
R_SLOW = slice(PARAMS.replay_slow_columns, PARAMS.replay_slow_columns_end)
R_COMMAND = slice(PARAMS.replay_command_columns, PARAMS.replay_command_columns_end)
R_FRICTION = slice(PARAMS.replay_friction_columns, PARAMS.replay_friction_columns_end)
R_PHYSICS_ALARM = slice(
    PARAMS.replay_physics_alarm_columns, PARAMS.replay_physics_alarm_columns_end
)
R_COMMAND_ERROR = slice(
    PARAMS.replay_command_error_columns, PARAMS.replay_command_error_columns_end
)
REPLAY_COLUMNS = REPLAY_LAYOUT.replay_columns


def mask_bits(flags):
    """
    Purpose:    Packs per-joint flags into a bit mask.
    Input:      flags iterable of bool, joint a1 first.
    Output:     int.
    Complexity: O(dof).
    Hazards:    None.
    """
    return sum(1 << i for i, f in enumerate(flags) if f)


def joints_of(bits):
    """
    Purpose:    Unpacks a bit mask into 0-based joint numbers.
    Input:      bits int or float.
    Output:     tuple of int.
    Complexity: O(dof).
    Hazards:    None.
    """
    return tuple(i for i in range(DOF) if int(bits) >> i & 1)


def joint_label(joints):
    """
    Purpose:    Formats joints for tables, such as a2+a4.
    Input:      joints iterable of 0-based int.
    Output:     str, "-" for none.
    Complexity: O(joints).
    Hazards:    None.
    """
    return "+".join(f"a{j + 1}" for j in joints) if joints else "-"


def kind_index(kind):
    """
    Purpose:    Encodes an attack kind as a number for the truth array.
    Input:      kind str.
    Output:     float, -1.0 for unknown kinds.
    Complexity: O(kinds).
    Hazards:    None.
    """
    return float(KINDS.index(kind)) if kind in KINDS else -1.0


def kind_name(index):
    """
    Purpose:    Decodes an attack kind number.
    Input:      index float or int.
    Output:     str, unknown when out of range.
    Complexity: O(1).
    Hazards:    None.
    """
    i = int(index)
    return KINDS[i] if 0 <= i < len(KINDS) else "unknown"


def status_from_replay(windows, limit):
    """
    Purpose:    Converts ids_replay output into the status layout, so live and replayed detectors
                are scored by the same code.
    Input:      windows (n, REPLAY_COLUMNS) float; limit float, the alarm limit to record.
    Output:     (t (n,) float s, status (n, STATUS_COLUMNS) float).
    Complexity: O(n * dof).
    Hazards:    IndexError for arrays with too few columns.
    """
    w = np.asarray(windows, dtype=float)
    out = np.zeros((len(w), STATUS_COLUMNS))
    out[:, MODE] = w[:, R_MODE]
    out[:, ALARM] = w[:, R_ALARM]
    out[:, LATCHED] = w[:, R_LATCHED]
    out[:, PRIMARY] = w[:, R_PRIMARY]
    out[:, MASK] = (w[:, R_PHYSICS_ALARM] > 0.5) @ (1 << np.arange(DOF))
    out[:, NIS] = w[:, R_NIS]
    out[:, DISTURBANCE] = w[:, R_DISTURBANCE]
    out[:, FAST] = w[:, R_FAST]
    out[:, SLOW] = w[:, R_SLOW]
    out[:, COMMAND] = w[:, R_COMMAND]
    out[:, FRICTION] = w[:, R_FRICTION]
    out[:, LIMIT] = limit
    return w[:, R_T].copy(), out


def pad_status(status):
    """
    Purpose:    Accepts status arrays from older exports without a limit column, adding NaN.
    Input:      status array (n, STATUS_COLUMNS or one less).
    Output:     (n, STATUS_COLUMNS) float.
    Complexity: O(n).
    Hazards:    ValueError for any other shape.
    """
    s = np.asarray(status, dtype=float)
    if s.ndim != 2 or s.shape[1] not in (STATUS_COLUMNS - 1, STATUS_COLUMNS):
        raise ValueError(f"status arrays need {STATUS_COLUMNS} columns")
    if s.shape[1] == STATUS_COLUMNS:
        return s
    return np.hstack([s, np.full((len(s), 1), np.nan)])
