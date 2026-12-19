"""
cell_agent.py
What:  The cell agent in the PLC and attacker containers: watches run.yaml and starts or stops this
       container's nodes for each run, with the SROS2 credentials the scenario gives the attacker.
Core:  credentials_env, _ros_run, plc_processes, attacker_processes, process_env
Shell: Agent, parse_args, main
"""

import argparse
from dataclasses import dataclass, field
import os
import signal
import subprocess
import sys
import threading
import time

from ids_bringup.cell import CELL_DIR, read_run, report_dir, ROLES, write_heartbeat, write_yaml
from testbed_params import load

PARAMS = load("ids_bringup", "cell_agent")

ENCLAVES = {"stolen": "/attacker/implant", "forged": "/attacker/forged"}
# The MitM is now the Modbus proxy in ot_bridge; the rogue and spoof DDS nodes are unchanged.
ATTACKER_PACKAGE = {"mitm": "ot_bridge", "rogue": "ids_experiments", "spoof": "ids_experiments"}
EXECUTABLES = {"mitm": "attacker_proxy", "rogue": "rogue", "spoof": "joint_states_spoof"}
DIRECT_PLC_HOST = "10.203.10.20"


# TYPED
@dataclass
class Process:
    """One command the agent runs for a role, with environment changes."""

    name: str
    command: list
    env: dict = field(default_factory=dict)
    unset: tuple = ()


def credentials_env(credentials):
    """
    Purpose:    Maps the attacker's credentials to SROS2 environment settings.
    Input:      credentials str: none, stolen or forged.
    Output:     (env dict to set, tuple of names to unset).
    Complexity: O(1).
    Hazards:    ValueError for unknown credentials.
    """
    if credentials == "none":
        return {"ROS_SECURITY_ENABLE": "false"}, ("ROS_SECURITY_ENCLAVE_OVERRIDE",)
    if credentials in ENCLAVES:
        return {
            "ROS_SECURITY_ENABLE": "true",
            "ROS_SECURITY_ENCLAVE_OVERRIDE": ENCLAVES[credentials],
        }, ()
    raise ValueError(f"unknown credentials {credentials}")


def _ros_run(package, executable, params):
    """
    Purpose:    Builds a `ros2 run` command with ROS parameters.
    Input:      package str; executable str; params dict.
    Output:     list of str.
    Complexity: O(params).
    Hazards:    Values are written with str(); booleans become true or false.
    """
    command = ["ros2", "run", package, executable, "--ros-args"]
    for key, value in params.items():
        if isinstance(value, bool):
            value = str(value).lower()
        command += ["-p", f"{key}:={value}"]
    return command


def plc_processes(run, reports):
    """
    Purpose:    The PLC role runs no ROS process on the OT network. OpenPLC is its own container,
                and the robot gateway and IDS replica start with their own containers.
    Input:      run dict from run.yaml; reports str folder (both unused).
    Output:     empty list.
    Complexity: O(1).
    Hazards:    None.
    """
    return []


def attacker_processes(run, reports):
    """
    Purpose:    Plans the attacker process for a run and writes the scenario it reads.
    Input:      run dict; reports str folder.
    Output:     list of Process, empty for role none.
    Complexity: O(scenario size).
    Hazards:    ValueError for unknown roles or credentials.
    """
    spec = run["roles"]["attacker"]
    role = spec["role"]
    if role == "none":
        return []
    if role not in EXECUTABLES:
        raise ValueError(f"unknown attacker role {role}")
    scenario_file = os.path.join(reports, "attacker_scenario.yaml")
    write_yaml(scenario_file, run["scenario"])
    if role == "mitm":
        # The Modbus proxy sits between the PLC and the robot gateway, times its attacks by the
        # PLC run clock and stamps its truth on sim time.
        params = {
            "scenario_file": scenario_file,
            "plc_host": DIRECT_PLC_HOST,
            "mode": spec.get("mode", "redirect"),
        }
    else:
        # The rogue and spoof DDS nodes inject on the control-path reference the robot now uses.
        params = {
            "scenario_file": scenario_file,
            "report_file": os.path.join(reports, f"{role}.yaml"),
        }
        if role == "rogue":
            params["listen_topic"] = "/robot/reference"
            params["target_topic"] = "/robot/reference"
    env, unset = credentials_env(spec["credentials"])
    command = _ros_run(ATTACKER_PACKAGE[role], EXECUTABLES[role], params)
    return [Process(role, command, env, unset)]


PLANS = {"plc": plc_processes, "attacker": attacker_processes}


def process_env(process, base=os.environ):
    """
    Purpose:    Builds a process environment from a base with the process's changes.
    Input:      process Process; base mapping.
    Output:     dict.
    Complexity: O(environment size).
    Hazards:    None.
    """
    env = {k: v for k, v in base.items() if k not in process.unset}
    env.update(process.env)
    return env


class Agent:
    """Starts and stops one role's processes as run.yaml changes, and writes a heartbeat."""

    def __init__(
        self,
        role,
        cell_dir=CELL_DIR,
        popen=subprocess.Popen,
        killpg=os.killpg,
        clock=time.time,
        sleep=time.sleep,
        log=print,
        stop_timeout=PARAMS.stop_timeout_s,
        base_env=os.environ,
    ):
        """
        Purpose:    Sets the role, the shared folder and the process and time functions (stand-ins
                    for tests).
        Input:      role str in ROLES; cell_dir str; popen, killpg, clock, sleep, log callables;
                    stop_timeout float s; base_env mapping.
        Output:     None.
        Complexity: O(1).
        Hazards:    ValueError for unknown roles.
        """
        # CONTRACT
        if role not in ROLES:
            raise ValueError(f"role must be one of {ROLES}")
        self.role = role
        self.cell_dir = cell_dir
        self._popen, self._killpg, self._clock = popen, killpg, clock
        self._sleep, self._log, self._stop_timeout = sleep, log, stop_timeout
        self._base_env = base_env
        self.current = None
        self.procs = []
        self._exited = set()

    def desired(self):
        """
        Purpose:    Reads which run should be active.
        Input:      None.
        Output:     (run_id, run dict) or (None, None).
        Complexity: O(run file size).
        Hazards:    None.
        """
        run = read_run(self.cell_dir)
        if run is None or run["state"] != "running":
            return None, None
        return run["run_id"], run

    def _record(self, run_id, processes, event):
        """
        Purpose:    Writes what the agent started or stopped for a run into its report folder.
        Input:      run_id str; processes list of (Process, Popen); event str.
        Output:     None.
        Complexity: O(processes).
        Hazards:    OSError on write failure.
        """
        path = os.path.join(report_dir(self.cell_dir, run_id), f"{self.role}_agent.yaml")
        write_yaml(
            path,
            {
                "role": self.role,
                "run_id": run_id,
                "event": event,
                "time": self._clock(),
                "processes": [
                    {
                        "name": p.name,
                        "command": p.command,
                        "env": p.env,
                        "unset": list(p.unset),
                        "returncode": getattr(proc, "returncode", None),
                    }
                    for p, proc in processes
                ],
            },
        )

    def start(self, run_id, run):
        """
        Purpose:    Starts this role's processes for a run, each in its own session so it can be
                    stopped as a group.
        Input:      run_id str; run dict.
        Output:     None.
        Complexity: O(processes).
        Hazards:    A run that cannot be planned is logged and runs nothing.
        """
        reports = report_dir(self.cell_dir, run_id)
        os.makedirs(reports, exist_ok=True)
        try:
            processes = PLANS[self.role](run, reports)
        except (KeyError, TypeError, ValueError) as e:
            self._log(f"[{self.role}] run {run_id}: cannot plan processes: {e}")
            processes = []
        self.procs = []
        for p in processes:
            proc = self._popen(
                p.command, env=process_env(p, self._base_env), start_new_session=True
            )
            self.procs.append((p, proc))
            extra = " ".join(f"{k}={v}" for k, v in p.env.items())
            self._log(f"[{self.role}] run {run_id}: started {p.name} (pid {proc.pid}) {extra}")
        if not processes:
            self._log(f"[{self.role}] run {run_id}: nothing to run")
        self.current = run_id
        self._exited = set()
        self._record(run_id, self.procs, "started")

    def _signal(self, proc, sig):
        """
        Purpose:    Signals a process group, ignoring ones already gone.
        Input:      proc Popen; sig int.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        try:
            self._killpg(proc.pid, sig)
        except (ProcessLookupError, PermissionError):
            pass

    def stop(self):
        """
        Purpose:    Stops the current processes: SIGINT, then SIGTERM, then SIGKILL, each after a
                    wait.
        Input:      None.
        Output:     None.
        Complexity: Up to stop_timeout plus two grace periods.
        Hazards:    None.
        """
        if self.current is None:
            return
        for _, proc in self.procs:
            if proc.poll() is None:
                self._signal(proc, signal.SIGINT)
        deadline = self._clock() + self._stop_timeout
        for sig in (signal.SIGTERM, signal.SIGKILL):
            while any(proc.poll() is None for _, proc in self.procs) and self._clock() < deadline:
                self._sleep(PARAMS.poll_s)
            for _, proc in self.procs:
                if proc.poll() is None:
                    self._signal(proc, sig)
            deadline = self._clock() + PARAMS.stop_grace_s
        for p, proc in self.procs:
            self._log(
                f"[{self.role}] run {self.current}: {p.name} stopped " f"(exit {proc.poll()})"
            )
        self._record(self.current, self.procs, "stopped")
        self.current = None
        self.procs = []

    def step(self):
        """
        Purpose:    One agent tick: switch runs if run.yaml changed, log exits, write the
                    heartbeat.
        Input:      None.
        Output:     None.
        Complexity: O(processes).
        Hazards:    None.
        """
        run_id, run = self.desired()
        if run_id != self.current:
            self.stop()
            if run_id is not None:
                self.start(run_id, run)
        for p, proc in self.procs:
            code = proc.poll()
            if code is not None and p.name not in self._exited:
                self._exited.add(p.name)
                self._log(f"[{self.role}] run {self.current}: {p.name} exited with {code}")
        write_heartbeat(self.cell_dir, self.role, self.current, os.getpid(), self._clock())

    def run(self, stop, period=PARAMS.period_s):
        """
        Purpose:    Runs ticks until the stop event is set, then stops everything.
        Input:      stop threading.Event; period float s.
        Output:     None.
        Complexity: Runs until stopped.
        Hazards:    None.
        """
        self._log(f"[{self.role}] agent watching {self.cell_dir}/run.yaml")
        try:
            while not stop.is_set():
                self.step()
                stop.wait(period)
        finally:
            self.stop()
            self._log(f"[{self.role}] agent stopped")


def parse_args(argv=None):
    """
    Purpose:    Reads the agent's command line, ignoring ROS arguments.
    Input:      argv list or None.
    Output:     argparse.Namespace.
    Complexity: O(arguments).
    Hazards:    SystemExit for an unknown role.
    """
    parser = argparse.ArgumentParser(
        description="Start and stop this container's nodes for each run of run_campaign."
    )
    parser.add_argument("role", choices=ROLES)
    parser.add_argument("--cell-dir", default=CELL_DIR)
    args, _ = parser.parse_known_args(argv)
    return args


def main(argv=None):
    """
    Purpose:    Entry point: runs the agent until SIGINT or SIGTERM.
    Input:      argv list or None.
    Output:     int exit code 0.
    Complexity: Runs until stopped.
    Hazards:    None.
    """
    args = parse_args(argv if argv is not None else sys.argv[1:])
    stop = threading.Event()
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.set())
    Agent(args.role, args.cell_dir, log=lambda text: print(text, flush=True)).run(stop)
    return 0
