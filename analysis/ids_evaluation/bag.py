"""
bag.py
What:  Turns a recorded run (rosbag2 in MCAP, summary.yaml, scenario.yaml, calibration files and
       node reports) into one export dict of numpy arrays saved as export.npz, and reads exports
       back, including v1.2 multi-run exports.
Core:  _stamp, scheduled_attacks, _legacy_attack, normalise
Shell: _yaml, read_limits, read_bag, export_run, save_export, load_export, split_legacy_export
"""

import json
import math
import os
import sys

import numpy as np
import yaml

from ids_evaluation import layout, security
from testbed_params import load

PARAMS = load("ids_evaluation", "bag")
CELL = load("common", "cell")
NUMERICS = load("common", "numerics")
TRAJECTORY = load("ot_bridge", "trajectory_generator")
UNITS = load("common", "units")

TOPICS = (
    "/robot/measurement",
    "/robot/measurement_raw",
    "/plc/reference",
    "/gripper/attach",
    "/gripper/detach",
    "/attack/truth",
    "/sim/friction_truth",
    "/ids/status",
    "/ids_thesis/status",
    "/robot/reference",
    "/joint_states",
    "/ids/alarm",
)
FOREIGN_TOPICS = ("/plc/reference", "/robot/reference", "/joint_states")
ROGUE_MARK = "rogue"
CALIBRATION_FILES = (("v2", "ids_v2.yaml"), ("thesis", "ids_thesis.yaml"))


def _stamp(msg):
    """
    Purpose:    Reads a message header stamp as seconds.
    Input:      msg ROS message with a header.
    Output:     float s.
    Complexity: O(1).
    Hazards:    None.
    """
    return msg.header.stamp.sec + msg.header.stamp.nanosec * UNITS.ns_to_s


def _yaml(path):
    """
    Purpose:    Reads a YAML file if it exists.
    Input:      path str.
    Output:     parsed data, or None when the file is missing.
    Complexity: O(file size).
    Hazards:    Invalid YAML raises.
    """
    if not os.path.isfile(path):
        return None
    with open(path) as f:
        return yaml.safe_load(f)


def read_limits(calibration_dir):
    """
    Purpose:    Reads the fast and slow alarm limits of the v2 and thesis IDS from a calibration
                folder.
    Input:      calibration_dir str or None.
    Output:     dict name -> (limit, slow_limit), NaN for a missing file.
    Complexity: O(files).
    Hazards:    None.
    """
    limits = {}
    for name, filename in CALIBRATION_FILES:
        data = _yaml(os.path.join(calibration_dir, filename)) if calibration_dir else None
        limits[name] = (
            (float(data["limit"]), float(data["slow_limit"])) if data else (math.nan, math.nan)
        )
    return limits


def scheduled_attacks(scenario, reported, stamps, scans, end=math.inf):
    """
    Purpose:    Builds the attack rows of a Modbus run on simulation time. The attacks follow the
                PLC's scan counter, and every recorded control-path reference carries that counter
                and a simulation stamp, so the reference of the first attacked scan gives the
                exact time.
    Input:      scenario dict; reported dict (event id, kind) -> (joint bits, magnitude), the
                attacks the recording reports as active; stamps (n,) float s; scans (n,) int,
                rising, 1 at the start of the PLC run; end float s, later rows are dropped.
    Output:     (rows list in the ATTACK_COLUMNS layout, missing list of (event id, kind) that the
                scenario has and the recording never reports).
    Complexity: O(attacks * log n).
    Hazards:    An attack shorter than the report period can go unreported and is then missing.
    """
    stamps, scans = np.asarray(stamps, dtype=float), np.asarray(scans, dtype=np.int64)

    def time_of(run_time):
        """
        Purpose:    Gives the simulation time of the first scan at or after a PLC run time.
        Input:      run_time float s.
        Output:     float s, inf when the recording ends before it.
        Complexity: O(log n).
        Hazards:    None.
        """
        scan = PARAMS.first_scan + math.ceil(run_time / CELL.scan_period_s - NUMERICS.eps)
        i = int(np.searchsorted(scans, scan))
        return float(stamps[i]) if i < len(stamps) else math.inf

    rows, missing = [], []
    for group in ("attacks", "modbus_attacks"):
        for i, attack in enumerate(scenario.get(group) or []):
            key = (int(attack.get("id", i + 1)), attack["kind"])
            start = float(attack["start"])
            on, off = time_of(start), time_of(start + float(attack["duration"]))
            if on > end or math.isinf(on):
                continue
            if key not in reported:
                missing.append(key)
                continue
            bits, magnitude = reported[key]
            rows.append([on, 1.0, key[0], bits, magnitude, layout.kind_index(key[1])])
            if off <= end and not math.isinf(off):
                rows.append([off, 0.0, 0, 0, 0.0, -1.0])
    return sorted(rows, key=lambda row: (row[0], row[1])), missing


def read_bag(bag_dir, end=math.inf, scenario=None):
    """
    Purpose:    Reads the recorded topics of a bag into arrays: measurements, references, gripper
                events, attack truth, friction truth, both IDS status streams, the alarm topic and
                a count of rogue samples on the cell topics.
    Input:      bag_dir str; end float s, messages later than it are dropped; scenario dict or
                None, which gives the attack times of a run on the Modbus link.
    Output:     dict of numpy arrays in the layout widths.
    Complexity: O(messages).
    Hazards:    Needs rosbag2_py and rclpy; only the attack truth changes are kept, not every
                sample.
    """
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_dir, storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in TOPICS if t in types]))
    rows = {
        k: []
        for k in (
            "measurement",
            "measurement_raw",
            "reference",
            "gripper",
            "attack",
            "friction_truth",
            "alarm_topic",
        )
    }
    foreign = {t: 0 for t in FOREIGN_TOPICS}
    last_alarm = None
    status = {name: ([], []) for name in layout.INSTANCES}
    instance_of = {topic: name for name, topic in layout.INSTANCES.items()}
    last_truth = None
    reported = {}
    stamps, scans = [], []
    while reader.has_next():
        topic, data, received = reader.read_next()
        rt = received * UNITS.ns_to_s
        if topic in ("/gripper/attach", "/gripper/detach"):
            if rt <= end:
                rows["gripper"].append([rt, 1.0 if topic.endswith("attach") else 0.0])
            continue
        msg = deserialize_message(data, get_message(types[topic]))
        if topic == "/ids/alarm":
            if rt <= end and bool(msg.data) != last_alarm:
                last_alarm = bool(msg.data)
                rows["alarm_topic"].append([rt, float(msg.data)])
            continue
        if topic in foreign and msg.header.frame_id == ROGUE_MARK:
            foreign[topic] += 1
            continue
        if topic == "/robot/reference":
            run, scan = divmod(int(msg.seq), 1 << TRAJECTORY.run_seq_bits)
            if run:
                stamps.append(_stamp(msg))
                scans.append(scan)
            continue
        if topic == "/joint_states":
            continue
        if topic == "/attack/truth" and msg.attack_active:
            reported[(int(msg.event_id), msg.kind)] = (
                layout.mask_bits(msg.joint_mask),
                msg.magnitude,
            )
        if topic == "/sim/friction_truth":
            values = list(msg.data)
            ft = _stamp(msg) if hasattr(msg, "header") and msg.header.stamp.sec else rt
            if ft <= end and len(values) >= PARAMS.friction_truth_values:
                rows["friction_truth"].append([ft, *values[: PARAMS.friction_truth_values]])
            continue
        t = _stamp(msg)
        if t > end:
            continue
        if topic in ("/robot/measurement", "/robot/measurement_raw"):
            rows[topic.rsplit("/", 1)[1]].append(
                [
                    t,
                    msg.reference_seq,
                    float(msg.halted),
                    *msg.position,
                    *msg.velocity,
                    *msg.effort_applied,
                ]
            )
        elif topic == "/plc/reference":
            rows["reference"].append(
                [
                    t,
                    msg.seq,
                    msg.payload_context,
                    msg.payload_mass,
                    *msg.position,
                    *msg.velocity,
                    *msg.acceleration,
                ]
            )
        elif topic == "/attack/truth":
            key = (bool(msg.attack_active), int(msg.event_id))
            if key != last_truth:
                last_truth = key
                rows["attack"].append(
                    [
                        t,
                        float(msg.attack_active),
                        msg.event_id,
                        layout.mask_bits(msg.joint_mask),
                        msg.magnitude,
                        layout.kind_index(msg.kind),
                    ]
                )
        else:
            times, values = status[instance_of[topic]]
            times.append(t)
            values.append(
                [
                    msg.mode,
                    msg.alarm,
                    msg.latched,
                    msg.primary_joint,
                    layout.mask_bits(msg.physics_alarm),
                    msg.nis,
                    *msg.disturbance,
                    *msg.physics_statistic,
                    *msg.physics_slow_statistic,
                    *msg.command_statistic,
                    *msg.friction_estimate,
                    msg.limit,
                ]
            )
    # Only a PLC run numbers its references, and only the proxy times its attacks by the PLC.
    role = ((scenario or {}).get("attacker") or {}).get("role", "mitm")
    if scans and scenario and role == "mitm":
        rows["attack"], missing = scheduled_attacks(scenario, reported, stamps, scans, end)
        for event_id, kind in missing:
            print(f"{bag_dir}: attack {event_id} ({kind}) was never reported", file=sys.stderr)
    widths = {
        "measurement": layout.MEASUREMENT_COLUMNS,
        "measurement_raw": layout.MEASUREMENT_COLUMNS,
        "reference": layout.REFERENCE_COLUMNS,
        "gripper": PARAMS.gripper_columns,
        "attack": layout.ATTACK_COLUMNS,
        "friction_truth": layout.FRICTION_TRUTH_COLUMNS,
        "alarm_topic": PARAMS.alarm_topic_columns,
    }
    out = {k: np.array(v, dtype=float).reshape(-1, widths[k]) for k, v in rows.items()}
    out["foreign"] = np.array(
        [foreign[t] if t in types else np.nan for t in FOREIGN_TOPICS], dtype=float
    )
    for name, (times, values) in status.items():
        out[f"{name}_t"] = np.array(times, dtype=float)
        out[name] = np.array(values, dtype=float).reshape(-1, layout.STATUS_COLUMNS)
    return out


def export_run(run_dir, limit=None, calibration_dir=None):
    """
    Purpose:    Exports one run folder: the bag from the first reference on, limits, summary,
                scenario and node reports.
    Input:      run_dir str; limit float s or None (whole run); calibration_dir str or None.
    Output:     export dict.
    Complexity: O(messages).
    Hazards:    ValueError when summary.yaml has no first reference.
    """
    summary = _yaml(os.path.join(run_dir, "summary.yaml"))
    if not summary or summary.get("first_reference") is None:
        raise ValueError(f"{run_dir}: no summary.yaml with a first reference")
    start = float(summary["first_reference"])
    end = start + float(limit) if limit else math.inf
    scenario = _yaml(os.path.join(run_dir, "scenario.yaml")) or {}
    out = read_bag(os.path.join(run_dir, "bag"), end, scenario)
    out["start"] = np.array(start)
    limits = read_limits(calibration_dir)
    out["limits"] = np.array([*limits["v2"], *limits["thesis"]])
    out["summary"] = np.array(json.dumps(summary, default=str))
    out["scenario"] = np.array(json.dumps(scenario))
    out["run"] = np.array(os.path.basename(os.path.normpath(run_dir)))
    out["security"] = np.array(json.dumps(security.read_reports(run_dir), default=str))
    return out


def save_export(path, export):
    """
    Purpose:    Saves an export as a compressed .npz file.
    Input:      path str; export dict.
    Output:     None.
    Complexity: O(size).
    Hazards:    Overwrites the file.
    """
    np.savez_compressed(path, **export)


def _legacy_attack(attack, scenario, start):
    """
    Purpose:    Rebuilds the full attack truth of a v1.2 run from its on/off stream and the
                scenario's attack list.
    Input:      attack (n, 2) array of (t, active); scenario dict or None; start float s.
    Output:     (m, ATTACK_COLUMNS) array.
    Complexity: O(n + attacks log attacks).
    Hazards:    Attacks are matched to onsets by start order; extra onsets get an empty attack.
    """
    rows = []
    attacks = sorted((scenario or {}).get("attacks") or [], key=lambda a: a.get("start", 0.0))
    n = 0
    for t, active in np.asarray(attack, dtype=float).reshape(-1, 2):
        if active > 0.5:
            spec = attacks[n] if n < len(attacks) else {}
            n += 1
            joints = spec.get("joints") or ([spec["joint"]] if "joint" in spec else [])
            bits = layout.mask_bits([j + 1 in joints for j in range(layout.DOF)])
            rows.append(
                [
                    t,
                    1.0,
                    n,
                    bits,
                    float(spec.get("magnitude", 0.0)),
                    layout.kind_index(spec.get("kind", "")),
                ]
            )
        elif rows:
            rows.append([t, 0.0, 0, 0, 0.0, -1.0])
    return np.array(rows, dtype=float).reshape(-1, layout.ATTACK_COLUMNS)


def load_export(path):
    """
    Purpose:    Loads a single-run export file.
    Input:      path str.
    Output:     export dict, normalised.
    Complexity: O(size).
    Hazards:    ValueError for a multi-run file.
    """
    with np.load(path, allow_pickle=False) as data:
        out = {k: data[k] for k in data.files}
    if any("__" in k for k in out):
        raise ValueError(f"{path} holds several runs; use split_legacy_export")
    return normalise(out)


def normalise(export):
    """
    Purpose:    Fills in every field an older export may lack, so later steps see one layout.
    Input:      export dict.
    Output:     new export dict.
    Complexity: O(size).
    Hazards:    None.
    """
    out = dict(export)
    for name in layout.INSTANCES:
        out[name] = layout.pad_status(out.get(name, np.zeros((0, layout.STATUS_COLUMNS))))
        out.setdefault(f"{name}_t", np.zeros(0))
    scenario = json.loads(str(out["scenario"])) if "scenario" in out else {}
    attack = np.asarray(out.get("attack", np.zeros((0, 2))), dtype=float)
    if attack.size and attack.shape[1] == 2:
        out["attack"] = _legacy_attack(attack, scenario, float(out["start"]))
    elif not attack.size:
        out["attack"] = np.zeros((0, layout.ATTACK_COLUMNS))
    for key, width in (
        ("friction_truth", layout.FRICTION_TRUTH_COLUMNS),
        ("measurement_raw", layout.MEASUREMENT_COLUMNS),
        ("gripper", PARAMS.gripper_columns),
        ("alarm_topic", PARAMS.alarm_topic_columns),
    ):
        out.setdefault(key, np.zeros((0, width)))
    out.setdefault("foreign", np.full(len(FOREIGN_TOPICS), np.nan))
    out.setdefault("security", np.array("{}"))
    out.setdefault("limits", np.full(PARAMS.limit_count, np.nan))
    out.setdefault("summary", np.array("{}"))
    out.setdefault("scenario", np.array("{}"))
    out.setdefault("run", np.array("run"))
    return out


def split_legacy_export(path, scenarios=None):
    """
    Purpose:    Splits a v1.2 multi-run export (keys run__field) into one export per run.
    Input:      path str; scenarios dict run -> scenario or None.
    Output:     dict run -> export dict.
    Complexity: O(size).
    Hazards:    None.
    """
    with np.load(path, allow_pickle=False) as data:
        flat = {k: data[k] for k in data.files}
    runs = {}
    for key, value in flat.items():
        run, field = key.split("__", 1)
        runs.setdefault(run, {})[field] = value
    out = {}
    for run, export in runs.items():
        export["run"] = np.array(run)
        if scenarios and run in scenarios:
            export["scenario"] = np.array(json.dumps(scenarios[run]))
        out[run] = normalise(export)
    return out
