"""
runs.py
What:  One run on disk: its id and folder, the per-run scenario and controller files, finding
       completed runs, and stopping a Gazebo left over from the last run.
Core:  run_id, controllers_for_run
Shell: prepare_run, read_summary, completed_run, gazebo_processes, _signal, stop_gazebo
"""

import copy
from dataclasses import dataclass
import os
import re
import signal
import time

import yaml

from ids_bringup.cell import COVERED_MEASUREMENT, wiring
from testbed_params import load

PARAMS = load("ids_bringup", "runs")

PAYLOAD_POSE = PARAMS.payload_pose
COVERED_MEASUREMENT_TOPIC = COVERED_MEASUREMENT
RUN_ID = re.compile(r"^\d{8}-\d{6}_(.+)_s(\d+)$")
GZ_SIM = re.compile(r"(^|[\s/])gz sim(\s|$)")
BAG_TOPICS = (
    "/plc/reference",
    "/robot/reference",
    "/robot/measurement",
    "/robot/measurement_raw",
    "/attack/truth",
    "/ids/status",
    "/ids/alarm",
    "/ids_thesis/status",
    "/ids_thesis/alarm",
    "/sim/friction_truth",
    "/gripper/attach",
    "/gripper/detach",
    "/gripper/state",
    "/joint_states",
)


# TYPED
@dataclass(frozen=True)
class RunFiles:
    """Paths of the files that belong to one run."""

    directory: str
    scenario_file: str
    controllers_file: str
    summary_file: str
    bag_directory: str


def run_id(name, seed, now):
    """
    Purpose:    Names a run folder: time stamp, scenario name and seed.
    Input:      name str; seed int; now datetime.
    Output:     str, e.g. 20261120-101010_nominal_s1.
    Complexity: O(1).
    Hazards:    None.
    """
    return f"{now:%Y%m%d-%H%M%S}_{name}_s{seed}"


def controllers_for_run(
    template, seed, halt_on_alarm, measurement_topic=None, reference_topic=None
):
    """
    Purpose:    Makes the controller parameters for one run from the template: noise seed, halt on
                alarm and the reference and measurement topics the scenario wiring needs.
    Input:      template dict, controllers.yaml; seed int; halt_on_alarm bool; measurement_topic
                str or None; reference_topic str or None.
    Output:     dict, a deep copy with the run's values.
    Complexity: O(size of the template).
    Hazards:    KeyError if the template has no reference_tracking_controller.
    """
    config = copy.deepcopy(template)
    params = config["reference_tracking_controller"]["ros__parameters"]
    params["noise_seed"] = int(seed)
    params["halt_on_alarm"] = bool(halt_on_alarm)
    if measurement_topic:
        params["measurement_topic"] = measurement_topic
    if reference_topic:
        params["reference_topic"] = reference_topic
    return config


def prepare_run(output_dir, scenario, controllers_template, halt_on_alarm, now):
    """
    Purpose:    Creates the run folder and writes its scenario and controller files.
    Input:      output_dir str; scenario dict; controllers_template str path; halt_on_alarm bool;
                now datetime.
    Output:     RunFiles.
    Complexity: O(file sizes).
    Hazards:    FileExistsError if the folder already exists; OSError on write failures.
    """
    directory = os.path.join(output_dir, run_id(scenario["name"], scenario["seed"], now))
    os.makedirs(directory)
    files = RunFiles(
        directory,
        os.path.join(directory, "scenario.yaml"),
        os.path.join(directory, "controllers.yaml"),
        os.path.join(directory, "summary.yaml"),
        os.path.join(directory, "bag"),
    )
    with open(controllers_template) as f:
        template = yaml.safe_load(f)
    with open(files.scenario_file, "w") as f:
        yaml.safe_dump(scenario, f, sort_keys=False)
    wires = wiring(scenario, halt_on_alarm)
    with open(files.controllers_file, "w") as f:
        yaml.safe_dump(
            controllers_for_run(
                template,
                scenario["seed"],
                wires["halt_on_alarm"],
                wires["measurement_topic"],
                wires["reference_topic"],
            ),
            f,
            sort_keys=False,
        )
    return files


def read_summary(directory):
    """
    Purpose:    Reads a run's summary.yaml.
    Input:      directory str.
    Output:     dict or None when there is no summary.
    Complexity: O(size).
    Hazards:    yaml.YAMLError on a broken file.
    """
    path = os.path.join(directory, "summary.yaml")
    if not os.path.isfile(path):
        return None
    with open(path) as f:
        return yaml.safe_load(f)


def completed_run(output_dir, name, seed):
    """
    Purpose:    Finds the newest complete run of a scenario and seed, so a campaign can skip it.
    Input:      output_dir str; name str; seed int.
    Output:     str folder or None.
    Complexity: O(folders).
    Hazards:    None.
    """
    if not os.path.isdir(output_dir):
        return None
    for entry in sorted(os.listdir(output_dir), reverse=True):
        directory = os.path.join(output_dir, entry)
        match = RUN_ID.match(entry)
        if match and match.groups() == (name, str(seed)) and os.path.isdir(directory):
            summary = read_summary(directory)
            if summary and summary.get("status") == "complete":
                return directory
    return None


def gazebo_processes(proc_root="/proc", own_pid=None):
    """
    Purpose:    Lists the pids of running `gz sim` processes by reading /proc.
    Input:      proc_root str; own_pid int or None.
    Output:     sorted list of int.
    Complexity: O(processes).
    Hazards:    Processes that end during the scan are skipped.
    """
    own_pid = os.getpid() if own_pid is None else own_pid
    found = []
    for entry in os.listdir(proc_root):
        if not entry.isdigit() or int(entry) == own_pid:
            continue
        try:
            with open(os.path.join(proc_root, entry, "cmdline"), "rb") as f:
                command = f.read().replace(b"\0", b" ").decode(errors="replace").strip()
        except OSError:
            continue
        if GZ_SIM.search(command):
            found.append(int(entry))
    return sorted(found)


def _signal(kill, pids, sig):
    """
    Purpose:    Sends a signal to each pid, ignoring ones already gone.
    Input:      kill callable; pids list of int; sig int.
    Output:     None.
    Complexity: O(pids).
    Hazards:    None.
    """
    for pid in pids:
        try:
            kill(pid, sig)
        except ProcessLookupError:
            pass


def stop_gazebo(
    timeout=PARAMS.gazebo_stop_timeout_s,
    settle=PARAMS.gazebo_settle_s,
    find=gazebo_processes,
    kill=os.kill,
    sleep=time.sleep,
):
    """
    Purpose:    Stops a leftover Gazebo: SIGTERM, wait up to the timeout, then SIGKILL and a settle
                pause.
    Input:      timeout, settle float s; find, kill, sleep callables (stand-ins for tests).
    Output:     list of int, the pids found at the start.
    Complexity: O(timeout / poll period) polls.
    Hazards:    Kills every `gz sim` process in the container, not only this run's.
    """
    pids = find()
    if not pids:
        return []
    _signal(kill, pids, signal.SIGTERM)
    waited = 0.0
    while find() and waited < timeout:
        sleep(PARAMS.gazebo_poll_s)
        waited += PARAMS.gazebo_poll_s
    _signal(kill, find(), signal.SIGKILL)
    sleep(settle)
    return pids
