"""
cell.py
What:  The run-control folder shared by the robot container and the cell agents: run.yaml says
       which scenario runs and which roles it needs; each agent writes a heartbeat file.
Core:  attacker_of, wiring, roles_for, required_roles, run_path, report_dir, heartbeat_path
Shell: write_yaml, read_yaml, publish_run, read_run, close_run, write_heartbeat, agent_age,
       missing_agents
"""

import datetime
import os
import time

import yaml
from testbed_params import load

PARAMS = load("ids_bringup", "cell")
DDS = load("common", "dds")
PAYLOAD = load("common", "payload")

CELL_DIR = "/ws/data/cell"
RUN_FILE = "run.yaml"
ROLES = ("plc", "attacker")
MONITOR_DOMAIN = DDS.monitor_domain
HEARTBEAT_AGE = PARAMS.heartbeat_age_s
PLC_REFERENCE = "/plc/reference"
ROBOT_REFERENCE = "/robot/reference"
COVERED_MEASUREMENT = "/robot/measurement_raw"


def write_yaml(path, data):
    """
    Purpose:    Writes a YAML file atomically (temporary file, then rename), so agents never read
                half a file.
    Input:      path str; data dict.
    Output:     None.
    Complexity: O(size).
    Hazards:    OSError if the folder cannot be created or written.
    """
    directory = os.path.dirname(path)
    if directory:
        os.makedirs(directory, exist_ok=True)
    tmp = f"{path}.tmp"
    with open(tmp, "w") as f:
        yaml.safe_dump(data, f, sort_keys=False)
    os.replace(tmp, path)


def read_yaml(path):
    """
    Purpose:    Reads a YAML mapping, treating missing or broken files as absent.
    Input:      path str.
    Output:     dict or None.
    Complexity: O(size).
    Hazards:    Returns None instead of raising on read or parse errors.
    """
    try:
        with open(path) as f:
            data = yaml.safe_load(f)
    except (OSError, yaml.YAMLError):
        return None
    return data if isinstance(data, dict) else None


def attacker_of(scenario):
    """
    Purpose:    Gives the attacker role and credentials of a scenario, with the same defaults as
                scenario.py.
    Input:      scenario dict.
    Output:     dict with role and credentials.
    Complexity: O(1).
    Hazards:    None.
    """
    spec = scenario.get("attacker") or {}
    role = spec.get("role", "mitm" if scenario.get("attacks") else "none")
    default = "none" if role == "rogue" else "stolen"
    return {"role": role, "credentials": spec.get("credentials", default)}


def wiring(scenario, halt_on_alarm=False):
    """
    Purpose:    Decides which topics the robot controller and the IDS use for a scenario. On the OT
                network the robot gateway always publishes the control-path reference the
                controller follows; the IDS always compares against the trusted replica reference,
                so only the measurement (torque cover) still moves per scenario.
    Input:      scenario dict; halt_on_alarm bool.
    Output:     dict with reference_topic, measurement_topic (or None) and halt_on_alarm.
    Complexity: O(1).
    Hazards:    None.
    """
    return {
        "reference_topic": ROBOT_REFERENCE,
        "measurement_topic": COVERED_MEASUREMENT if scenario.get("cover_torque") else None,
        "halt_on_alarm": bool(halt_on_alarm or scenario.get("halt_on_alarm", False)),
    }


def roles_for(scenario, mirror_domain=MONITOR_DOMAIN):
    """
    Purpose:    Builds the per-role settings written to run.yaml.
    Input:      scenario dict; mirror_domain int, DDS domain the PLC mirrors onto.
    Output:     dict with plc and attacker entries.
    Complexity: O(1).
    Hazards:    ValueError if cycles or payload_mass are not numbers.
    """
    planner = scenario.get("planner") or {}
    return {
        "plc": {
            "cycles": int(planner.get("cycles", 0)),
            "payload_mass": float(planner.get("payload_mass", PAYLOAD.mass_kg)),
            "mirror_domain": int(mirror_domain),
        },
        "attacker": attacker_of(scenario),
    }


def required_roles(scenario):
    """
    Purpose:    Lists the cell agents a scenario needs. The PLC is the standalone OpenPLC container
                and the robot gateway and IDS replica start with their own containers, so only an
                on-path attacker needs a cell agent.
    Input:      scenario dict.
    Output:     list of str.
    Complexity: O(1).
    Hazards:    None.
    """
    return ["attacker"] if attacker_of(scenario)["role"] != "none" else []


def run_path(cell_dir):
    """
    Purpose:    Path of run.yaml.
    Input:      cell_dir str.
    Output:     str.
    Complexity: O(1).
    Hazards:    None.
    """
    return os.path.join(cell_dir, RUN_FILE)


def report_dir(cell_dir, run_id):
    """
    Purpose:    Folder where the agents write their reports for one run.
    Input:      cell_dir str; run_id str.
    Output:     str.
    Complexity: O(1).
    Hazards:    None.
    """
    return os.path.join(cell_dir, "reports", run_id)


def publish_run(cell_dir, run_id, scenario, roles, now=None):
    """
    Purpose:    Starts a run by writing run.yaml in the running state.
    Input:      cell_dir str; run_id str; scenario dict; roles dict; now datetime or None.
    Output:     dict written.
    Complexity: O(size).
    Hazards:    OSError on write failure.
    """
    data = {
        "run_id": run_id,
        "state": "running",
        "written": (now or datetime.datetime.now()).isoformat(timespec="seconds"),
        "roles": roles,
        "scenario": scenario,
    }
    write_yaml(run_path(cell_dir), data)
    return data


def read_run(cell_dir):
    """
    Purpose:    Reads run.yaml if it is valid.
    Input:      cell_dir str.
    Output:     dict or None.
    Complexity: O(size).
    Hazards:    None for missing, broken or unknown-state files.
    """
    data = read_yaml(run_path(cell_dir))
    if (
        not data
        or not isinstance(data.get("run_id"), str)
        or data.get("state") not in ("running", "finished")
    ):
        return None
    return data


def close_run(cell_dir, run_id=None):
    """
    Purpose:    Marks the current run as finished so the agents stop their roles.
    Input:      cell_dir str; run_id str or None, only close this run.
    Output:     bool, whether a running run was closed.
    Complexity: O(size).
    Hazards:    None.
    """
    data = read_run(cell_dir)
    if data is None or data["state"] != "running":
        return False
    if run_id is not None and data["run_id"] != run_id:
        return False
    data["state"] = "finished"
    write_yaml(run_path(cell_dir), data)
    return True


def heartbeat_path(cell_dir, role):
    """
    Purpose:    Path of one agent's heartbeat file.
    Input:      cell_dir str; role str.
    Output:     str.
    Complexity: O(1).
    Hazards:    None.
    """
    return os.path.join(cell_dir, "agents", f"{role}.yaml")


def write_heartbeat(cell_dir, role, run_id, pid, now=None):
    """
    Purpose:    Records that an agent is alive and which run it follows.
    Input:      cell_dir str; role str; run_id str or None; pid int; now float s or None.
    Output:     None.
    Complexity: O(1).
    Hazards:    OSError on write failure.
    """
    write_yaml(
        heartbeat_path(cell_dir, role),
        {
            "role": role,
            "pid": int(pid),
            "run_id": run_id,
            "time": float(time.time() if now is None else now),
        },
    )


def agent_age(cell_dir, role, now=None):
    """
    Purpose:    Gives the seconds since an agent's last heartbeat.
    Input:      cell_dir str; role str; now float s or None.
    Output:     float s or None when there is no heartbeat.
    Complexity: O(1).
    Hazards:    None.
    """
    data = read_yaml(heartbeat_path(cell_dir, role))
    if not data or "time" not in data:
        return None
    return (time.time() if now is None else now) - float(data["time"])


def missing_agents(cell_dir, scenario, now=None, max_age=HEARTBEAT_AGE):
    """
    Purpose:    Lists the roles a scenario needs whose agent is absent or stale.
    Input:      cell_dir str; scenario dict; now float s or None; max_age float s.
    Output:     list of str.
    Complexity: O(roles).
    Hazards:    None.
    """
    missing = []
    for role in required_roles(scenario):
        age = agent_age(cell_dir, role, now)
        if age is None or age > max_age:
            missing.append(role)
    return missing
