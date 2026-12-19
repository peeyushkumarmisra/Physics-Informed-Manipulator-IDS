"""
soft_plc.py
What:  The Python soft PLC: builds the shuttle program from teach points, runs one scan per period
       against the Modbus map (starting a run on request, pausing on the IDS alarm coil and raising
       safe stop) and serves the map over Modbus TCP.
Core:  build_program, PlcCore.scan
Shell: stations_from_urdf, run_server
"""

from dataclasses import replace

import numpy as np

from ids_experiments.kinematics import Kinematics, station_targets
from ids_experiments.sequencer import shuttle_program
from ids_experiments.trajectory import move_duration
from ot_bridge.modbus_io import write_command
from ot_bridge.modbus_map import (
    CellCommand,
    COIL_IDS_ALARM,
    COIL_RUN,
    COIL_SAFE_STOP,
    KIND_IDLE,
    REG_RUN_REQUEST,
)
from ot_bridge.soft_sequencer import SoftSequencer
from testbed_params import load

PARAMS = load("ot_bridge", "soft_plc")
CELL = load("common", "cell")
MODBUS = load("common", "modbus")
PAYLOAD = load("common", "payload")
ROBOT = load("common", "robot")

VELOCITY_LIMITS = np.array(ROBOT.velocity_limits_rad_s)


def build_program(
    start,
    stations,
    payload_mass=PAYLOAD.mass_kg,
    travel_time=CELL.travel_time_s,
    approach_time=CELL.approach_time_s,
    dwell=CELL.dwell_s,
    speed_scale=CELL.speed_scale,
    max_acceleration=CELL.max_acceleration_rad_s2,
    places=None,
):
    """
    Purpose:    Builds the shuttle program with move durations stretched to respect the scaled
                speed and acceleration limits.
    Input:      start (7,) float rad; stations dict a, b with hover, grab, drop (7,) rad;
                payload_mass float kg; travel_time, approach_time, dwell float s; speed_scale
                float; max_acceleration float rad/s^2; places pair of (2,) m or None.
    Output:     list of sequencer steps.
    Complexity: O(dof).
    Hazards:    None.
    """
    limits = VELOCITY_LIMITS * speed_scale
    accel = np.full(ROBOT.dof, max_acceleration)
    travel = max(
        travel_time,
        move_duration(stations["a"]["hover"], stations["b"]["hover"], limits, accel),
        move_duration(start, stations["a"]["hover"], limits, accel),
    )
    approach = max(
        approach_time, move_duration(stations["a"]["hover"], stations["a"]["grab"], limits, accel)
    )
    return shuttle_program(
        stations["a"], stations["b"], payload_mass, travel, approach, dwell, places
    )


def stations_from_urdf(urdf, start, source, destination, hover_height, grab_height, drop_height):
    """
    Purpose:    Solves the station joint poses from the robot description.
    Input:      urdf str; start (7,) rad; source, destination (2,) m; hover_height, grab_height,
                drop_height float m.
    Output:     dict a, b with hover, grab, drop (7,) rad.
    Complexity: Six IK solves.
    Hazards:    IkError when a pose is unreachable.
    """
    kinematics = Kinematics(urdf)
    targets = station_targets(
        "a", source, hover_height, grab_height, drop_height
    ) + station_targets("b", destination, hover_height, grab_height, drop_height)
    solutions = kinematics.chain(targets, np.asarray(start, dtype=float))
    return {s: {k: solutions[f"{s}_{k}"] for k in ("hover", "grab", "drop")} for s in ("a", "b")}


class PlcCore:
    """
    One PLC: the sequencer plus the run handshake, pause-on-alarm and safe-stop logic of the ST
    program.
    """

    def __init__(self, start, program, passes=0, scan_period=CELL.scan_period_s):
        """
        Purpose:    Sets the start pose and the program; the PLC idles until a run is requested.
        Input:      start (7,) float rad; program list of steps; passes int, 0 for endless;
                    scan_period float s.
        Output:     None.
        Complexity: O(steps).
        Hazards:    None.
        """
        self._start = np.asarray(start, dtype=float).copy()
        self._program = list(program)
        self._passes = passes
        self._dt = scan_period
        self._run_request = 0
        self._running = False
        self._paused = False
        self._restart()

    def _restart(self):
        """
        Purpose:    Puts the program back at its first step, at the start pose.
        Input:      None.
        Output:     None.
        Complexity: O(steps).
        Hazards:    None.
        """
        self._sequencer = SoftSequencer(self._start, self._program, passes=self._passes)
        self._clock = 0.0
        self._scan_seq = 0
        self._last = CellCommand(step=0, kind=KIND_IDLE, q_target=self._start.copy())

    @property
    def paused(self):
        """
        Purpose:    Tells whether the last scan was paused by the IDS alarm.
        Input:      None.
        Output:     bool.
        Complexity: O(1).
        Hazards:    None.
        """
        return self._paused

    @property
    def running(self):
        """
        Purpose:    Tells whether a run is in progress.
        Input:      None.
        Output:     bool.
        Complexity: O(1).
        Hazards:    None.
        """
        return self._running

    @property
    def clock(self):
        """
        Purpose:    Gives the PLC's own program time, which stops while paused.
        Input:      None.
        Output:     float s.
        Complexity: O(1).
        Hazards:    None.
        """
        return self._clock

    @property
    def finished(self):
        """
        Purpose:    Tells whether the program is done.
        Input:      None.
        Output:     bool.
        Complexity: O(1).
        Hazards:    None.
        """
        return self._sequencer.finished

    def scan(self, store):
        """
        Purpose:    One scan: a new run request restarts the program and clears the alarm coil;
                    on alarm the PLC repeats its last command and raises safe stop; otherwise a
                    running program advances. Then it writes the command block and the run coil.
        Input:      store register store.
        Output:     CellCommand written.
        Complexity: O(dof) plus Modbus transfers.
        Hazards:    Program time does not advance while paused, so the program resumes where it
                    stopped.
        """
        request = store.read_holding(REG_RUN_REQUEST, 1)[0]
        if request != self._run_request:
            self._run_request = request
            self._running = request != 0
            self._restart()
            store.write_coil(COIL_IDS_ALARM, False)
        self._scan_seq = (self._scan_seq + 1) & MODBUS.u16_max
        alarm = store.read_coil(COIL_IDS_ALARM)
        self._paused = alarm
        if alarm:
            command = replace(self._last)
        elif self._running:
            self._clock += self._dt
            command, _seat = self._sequencer.scan(self._clock)
            self._last = command
        else:
            command = replace(self._last)
        command.seq = self._scan_seq
        command.run = self._run_request
        store.write_coil(COIL_SAFE_STOP, alarm)
        store.write_coil(COIL_RUN, self._running)
        write_command(store, command)
        return command


def run_server(core, host="0.0.0.0", port=MODBUS.port, scan_period=CELL.scan_period_s):
    """
    Purpose:    Serves the Modbus map and runs the scan loop in a thread until the server stops.
    Input:      core PlcCore; host str; port int; scan_period float s.
    Output:     ContextStore, the served registers.
    Complexity: Runs until stopped.
    Hazards:    Supports both pymodbus argument names (slaves and devices).
    """
    import threading
    import time

    from pymodbus.datastore import ModbusServerContext
    from ot_bridge.modbus_io import ContextStore, new_context

    context = new_context()
    store = ContextStore(context)
    try:
        server_context = ModbusServerContext(slaves=context, single=True)
    except TypeError:
        server_context = ModbusServerContext(devices=context, single=True)
    stop = threading.Event()

    def loop():
        """
        Purpose:    Scan loop of the worker thread.
        Input:      None.
        Output:     None.
        Complexity: Runs until stopped.
        Hazards:    None.
        """
        while not stop.is_set():
            core.scan(store)
            time.sleep(scan_period)

    worker = threading.Thread(target=loop, daemon=True)
    worker.start()
    import asyncio

    from pymodbus.server import StartAsyncTcpServer

    try:
        asyncio.run(StartAsyncTcpServer(context=server_context, address=(host, port)))
    finally:
        stop.set()
        worker.join(timeout=PARAMS.join_timeout_s)
    return store
