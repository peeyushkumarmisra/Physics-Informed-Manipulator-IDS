"""
teach_point.py
What:  Offline teach-point generator: solves IK once and writes the PLC teach and program tables
       (cell.st, Structured Text) and the soft-PLC teach YAML.
Core:  counts, serialize_program, simulate, _qx, render_st
Shell: build_from_urdf, main
"""

import argparse
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "ot_bridge"))
sys.path.insert(0, os.path.join(HERE, "..", "src", "ids_experiments"))
sys.path.insert(0, os.path.join(HERE, "..", "src", "ids_attacks"))
sys.path.insert(0, os.path.join(HERE, "..", "src", "testbed_params"))

from ids_experiments.sequencer import Command, Dwell, Move, SetContext
from ot_bridge.modbus_map import (
    CellCommand,
    COIL_IDS_ALARM,
    COIL_RUN,
    COIL_SAFE_STOP,
    decode_angle,
    DOF,
    encode_angle,
    KIND_DWELL,
    KIND_IDLE,
    KIND_MOVE,
    REG_CONTEXT,
    REG_DURATION_MS,
    REG_ELAPSED_MS,
    REG_FINISHED,
    REG_GRIPPER,
    REG_KIND,
    REG_PASSES,
    REG_QTARGET,
    REG_RUN,
    REG_RUN_REQUEST,
    REG_SEATS,
    REG_SEQ,
    REG_STEP,
)
from testbed_params import load

PARAMS = load("plc", "teach_point")
CELL = load("common", "cell")
NUMERICS = load("common", "numerics")
PAYLOAD = load("common", "payload")
ROBOT = load("common", "robot")
UNITS = load("common", "units")

ATTACH, DETACH, SEAT = PARAMS.gripper_actions
BITS_PER_BYTE = PARAMS.bits_per_byte


def counts(q):
    """
    Purpose:    Encodes joint angles as register counts.
    Input:      q sequence of float rad.
    Output:     list of int.
    Complexity: O(dof).
    Hazards:    None.
    """
    return [encode_angle(x) for x in q]


def serialize_program(start, program):
    """
    Purpose:    Turns a sequencer program into teach points and program steps as the PLC stores
                them.
    Input:      start sequence of float rad; program list of Move, Dwell, SetContext or Command.
    Output:     dict with start, teach and steps.
    Complexity: O(steps * teach).
    Hazards:    Identical targets share one teach point.
    """
    teach = []

    def teach_index(target):
        """
        Purpose:    Gives the teach point index of a target, adding it when new.
        Input:      target sequence of float rad.
        Output:     int.
        Complexity: O(teach).
        Hazards:    None.
        """
        key = counts(target)
        if key not in teach:
            teach.append(key)
        return teach.index(key)

    steps = []
    for step in program:
        row = {"kind": KIND_IDLE, "teach": -1, "duration_ms": 0, "context": -1, "gripper": 0}
        if isinstance(step, Move):
            row.update(
                kind=KIND_MOVE,
                teach=teach_index(step.target),
                duration_ms=int(round(step.duration * UNITS.ms_per_s)),
            )
        elif isinstance(step, Dwell):
            row.update(kind=KIND_DWELL, duration_ms=int(round(step.duration * UNITS.ms_per_s)))
        elif isinstance(step, SetContext):
            row["context"] = int(step.context)
        elif isinstance(step, Command):
            row["gripper"] = {
                "attach": ATTACH,
                "detach": DETACH,
                "release": DETACH,
                "seat": SEAT,
            }.get(step.name, 0)
        steps.append(row)
    return {"start": counts(start), "teach": teach, "steps": steps}


def simulate(serialized, scan_period=CELL.scan_period_s, passes=1):
    """
    Purpose:    Runs the serialized program scan by scan as the PLC would after a run request, for
                checking it against the Python sequencer.
    Input:      serialized dict; scan_period float s; passes int (0 repeats forever).
    Output:     list of CellCommand, one per scan.
    Complexity: O(scans).
    Hazards:    passes=0 never returns.
    """
    start = np.array([decode_angle(r) for r in serialized["start"]], dtype=float)
    teach = [np.array([decode_angle(r) for r in t], dtype=float) for t in serialized["teach"]]
    steps = serialized["steps"]
    hold = start.copy()
    clock = 0.0
    index = 0
    started = None
    context = 0
    gripper = 0
    seats = 0
    completed = 0
    seq = 0
    stream = []
    finished = not steps
    while not finished:
        clock += scan_period
        step = steps[index]
        kind = KIND_IDLE
        target = hold.copy()
        duration_ms = 0
        elapsed_ms = 0
        if started is None:
            started = clock
            if step["gripper"] == ATTACH:
                gripper = 1
            elif step["gripper"] == DETACH:
                gripper = 0
            elif step["gripper"] == SEAT:
                seats += 1
            if step["context"] >= 0:
                context = step["context"]
        elapsed = clock - started
        done = True
        if step["kind"] == KIND_MOVE:
            kind = KIND_MOVE
            target = teach[step["teach"]]
            duration_ms = step["duration_ms"]
            elapsed_ms = int(round(elapsed * UNITS.ms_per_s))
            done = elapsed >= step["duration_ms"] / UNITS.ms_per_s - NUMERICS.eps
            if done:
                hold = target.copy()
        elif step["kind"] == KIND_DWELL:
            kind = KIND_DWELL
            elapsed_ms = int(round(elapsed * UNITS.ms_per_s))
            done = elapsed >= step["duration_ms"] / UNITS.ms_per_s - NUMERICS.eps
        seq += 1
        stream.append(
            CellCommand(
                seq=seq,
                step=index,
                kind=kind,
                duration_ms=duration_ms,
                context=context,
                gripper=gripper,
                passes=completed,
                elapsed_ms=elapsed_ms,
                seats=seats,
                q_target=target.copy(),
            )
        )
        if done:
            started = None
            index += 1
            if index >= len(steps):
                index = 0
                completed += 1
                if passes and completed >= passes:
                    finished = True
    return stream


def _qx(coil):
    """
    Purpose:    Gives the IEC address of a coil, as OpenPLC maps coils to %QX (8 per byte).
    Input:      coil int, Modbus coil number.
    Output:     str, e.g. %QX1.0 for coil 8.
    Complexity: O(1).
    Hazards:    None.
    """
    return f"%QX{coil // BITS_PER_BYTE}.{coil % BITS_PER_BYTE}"


def render_st(serialized):
    """
    Purpose:    Renders the serialized program as the cell_sequencer Structured Text program, with
                the run handshake (a new run_request restarts the program from home), the step
                clock that freezes while the IDS alarm coil pauses the cell, and the seat count.
    Input:      serialized dict.
    Output:     str.
    Complexity: O(steps + teach).
    Hazards:    The register and coil addresses come from modbus_map, so the ST and the Python
                side cannot drift apart.
    """
    teach = serialized["teach"]
    steps = serialized["steps"]
    start = serialized["start"]
    nt, ns, last = len(teach), len(steps), DOF - 1
    scan_ms = int(round(CELL.scan_period_s * UNITS.ms_per_s))
    init = []
    for i, row in enumerate(teach):
        init += [f"      teach[{i},{j}] := {value};" for j, value in enumerate(row)]
    for j, value in enumerate(start):
        init.append(f"      home[{j}] := {value};")
    for i, step in enumerate(steps):
        init.append(
            f"      prog_kind[{i}] := {step['kind']}; prog_teach[{i}] := "
            f"{step['teach']}; prog_ms[{i}] := {step['duration_ms']}; prog_ctx[{i}] := "
            f"{step['context']}; prog_grip[{i}] := {step['gripper']};"
        )
    init_block = "\n".join(init)
    joints = "\n".join(f"    out_q{j} AT %QW{REG_QTARGET + j} : UINT;" for j in range(DOF))
    copy_out = "\n".join(f"  out_q{j} := qbuf[{j}];" for j in range(DOF))
    return f"""PROGRAM cell_sequencer
  VAR
    initialized : BOOL := FALSE;
    running : BOOL := FALSE;
    last_run : UINT := 0;
    pidx : INT := 0;
    started : BOOL := FALSE;
    start_ms : DINT := 0;
    clock_ms : DINT := 0;
    elapsed_ms : DINT := 0;
    context : INT := 0;
    gripper : INT := 0;
    seq : UINT := 0;
    seats : UINT := 0;
    completed : INT := 0;
    done : BOOL := FALSE;
    first : BOOL := FALSE;
    j : INT := 0;
    home : ARRAY[0..{last}] OF UINT;
    hold : ARRAY[0..{last}] OF UINT;
    qbuf : ARRAY[0..{last}] OF UINT;
    teach : ARRAY[0..{nt - 1}, 0..{last}] OF UINT;
    prog_kind : ARRAY[0..{ns - 1}] OF INT;
    prog_teach : ARRAY[0..{ns - 1}] OF INT;
    prog_ms : ARRAY[0..{ns - 1}] OF DINT;
    prog_ctx : ARRAY[0..{ns - 1}] OF INT;
    prog_grip : ARRAY[0..{ns - 1}] OF INT;
  END_VAR
  VAR
    out_seq AT %QW{REG_SEQ} : UINT;
    out_step AT %QW{REG_STEP} : UINT;
    out_kind AT %QW{REG_KIND} : UINT;
    out_ms AT %QW{REG_DURATION_MS} : UINT;
    out_ctx AT %QW{REG_CONTEXT} : UINT;
    out_grip AT %QW{REG_GRIPPER} : UINT;
    out_passes AT %QW{REG_PASSES} : UINT;
    out_finished AT %QW{REG_FINISHED} : UINT;
    out_elapsed AT %QW{REG_ELAPSED_MS} : UINT;
    out_seats AT %QW{REG_SEATS} : UINT;
{joints}
    out_run AT %QW{REG_RUN} : UINT;
    run_request AT %QW{REG_RUN_REQUEST} : UINT;
    run_coil AT {_qx(COIL_RUN)} : BOOL;
    alarm_coil AT {_qx(COIL_IDS_ALARM)} : BOOL;
    safe_coil AT {_qx(COIL_SAFE_STOP)} : BOOL;
  END_VAR

  IF NOT initialized THEN
{init_block}
      FOR j := 0 TO {last} DO hold[j] := home[j]; qbuf[j] := home[j]; END_FOR;
      initialized := TRUE;
  END_IF;

  IF run_request <> last_run THEN
    last_run := run_request;
    running := run_request <> 0;
    pidx := 0;
    started := FALSE;
    clock_ms := 0;
    seq := 0;
    seats := 0;
    completed := 0;
    context := 0;
    gripper := 0;
    alarm_coil := FALSE;
    out_kind := {KIND_IDLE};
    out_ms := 0;
    out_elapsed := 0;
    out_step := 0;
    FOR j := 0 TO {last} DO hold[j] := home[j]; qbuf[j] := home[j]; END_FOR;
  END_IF;

  seq := seq + 1;

  IF alarm_coil THEN
    safe_coil := TRUE;
  ELSIF running THEN
    safe_coil := FALSE;
    clock_ms := clock_ms + {scan_ms};
    IF NOT started THEN
      started := TRUE;
      start_ms := clock_ms;
      first := TRUE;
    ELSE
      first := FALSE;
    END_IF;
    IF first THEN
      IF prog_grip[pidx] = {ATTACH} THEN gripper := 1;
      ELSIF prog_grip[pidx] = {DETACH} THEN gripper := 0;
      ELSIF prog_grip[pidx] = {SEAT} THEN seats := seats + 1;
      END_IF;
      IF prog_ctx[pidx] >= 0 THEN context := prog_ctx[pidx]; END_IF;
    END_IF;
    elapsed_ms := clock_ms - start_ms;
    done := TRUE;
    out_kind := {KIND_IDLE};
    out_ms := 0;
    out_elapsed := 0;
    IF prog_kind[pidx] = {KIND_MOVE} THEN
      out_kind := {KIND_MOVE};
      out_ms := DINT_TO_UINT(prog_ms[pidx]);
      out_elapsed := DINT_TO_UINT(elapsed_ms);
      FOR j := 0 TO {last} DO qbuf[j] := teach[prog_teach[pidx], j]; END_FOR;
      IF elapsed_ms < prog_ms[pidx] THEN
        done := FALSE;
      ELSE
        FOR j := 0 TO {last} DO hold[j] := teach[prog_teach[pidx], j]; END_FOR;
      END_IF;
    ELSIF prog_kind[pidx] = {KIND_DWELL} THEN
      out_kind := {KIND_DWELL};
      out_elapsed := DINT_TO_UINT(elapsed_ms);
      FOR j := 0 TO {last} DO qbuf[j] := hold[j]; END_FOR;
      IF elapsed_ms < prog_ms[pidx] THEN done := FALSE; END_IF;
    ELSE
      FOR j := 0 TO {last} DO qbuf[j] := hold[j]; END_FOR;
    END_IF;
    out_step := INT_TO_UINT(pidx);
    IF done THEN
      started := FALSE;
      pidx := pidx + 1;
      IF pidx >= {ns} THEN
        pidx := 0;
        completed := completed + 1;
      END_IF;
    END_IF;
  ELSE
    safe_coil := FALSE;
  END_IF;

  run_coil := running;
  out_run := last_run;
  out_seq := seq;
  out_ctx := INT_TO_UINT(context);
  out_grip := INT_TO_UINT(gripper);
  out_passes := INT_TO_UINT(completed);
  out_seats := seats;
{copy_out}
END_PROGRAM

CONFIGURATION Config0
  RESOURCE Res0 ON PLC
    TASK Main(INTERVAL := T#{scan_ms}ms, PRIORITY := 0);
    PROGRAM Inst0 WITH Main : cell_sequencer;
  END_RESOURCE
END_CONFIGURATION
"""


def build_from_urdf(
    urdf_path,
    start,
    source,
    destination,
    hover,
    grab,
    drop,
    places,
    payload_mass,
    travel_time,
    approach_time,
    dwell,
):
    """
    Purpose:    Solves the stations by IK on the URDF and builds the pick-and-place program and
                teach YAML.
    Input:      urdf_path str; start array rad; source, destination (x, y) m; hover, grab, drop
                float m; places sequence of (x, y) or None; payload_mass float kg; travel_time,
                approach_time, dwell float s.
    Output:     (program list, teach_yaml dict).
    Complexity: O(IK solves).
    Hazards:    None.
    """
    from ot_bridge.soft_plc import build_program, stations_from_urdf

    with open(urdf_path) as f:
        urdf = f.read()
    stations = stations_from_urdf(urdf, start, source, destination, hover, grab, drop)
    program = build_program(
        start,
        stations,
        payload_mass=payload_mass,
        travel_time=travel_time,
        approach_time=approach_time,
        dwell=dwell,
        places=places,
    )
    teach_yaml = {
        "start": list(map(float, start)),
        "payload_mass": payload_mass,
        "places": [list(p) for p in places] if places else None,
        "stations": {
            s: {k: list(map(float, stations[s][k])) for k in ("hover", "grab", "drop")}
            for s in ("a", "b")
        },
    }
    return program, teach_yaml


def main(argv=None):
    """
    Purpose:    Command: write cell.st and teach.yaml.
    Input:      argv list of str or None.
    Output:     int exit code.
    Complexity: O(IK solves + steps).
    Hazards:    Overwrites both output files.
    """
    parser = argparse.ArgumentParser(
        description="Offline teach-point generator: solve IK once and emit the PLC teach/program "
        "tables (ST) and a soft-PLC teach YAML."
    )
    parser.add_argument("--urdf", required=True)
    parser.add_argument("--out-st", default=os.path.join(HERE, "cell.st"))
    parser.add_argument("--out-yaml", default=os.path.join(HERE, "teach.yaml"))
    parser.add_argument("--source", type=float, nargs=2, default=list(CELL.source_xy))
    parser.add_argument("--destination", type=float, nargs=2, default=list(CELL.destination_xy))
    parser.add_argument("--hover", type=float, default=CELL.hover_height_m)
    parser.add_argument("--grab", type=float, default=CELL.grab_height_m)
    parser.add_argument("--drop", type=float, default=CELL.drop_height_m)
    parser.add_argument("--payload-mass", type=float, default=PAYLOAD.mass_kg)
    parser.add_argument("--travel-time", type=float, default=CELL.travel_time_s)
    parser.add_argument("--approach-time", type=float, default=CELL.approach_time_s)
    parser.add_argument("--dwell", type=float, default=CELL.dwell_s)
    args = parser.parse_args(argv)
    start = np.array(ROBOT.home_rad)
    places = (tuple(args.destination), tuple(args.source))
    program, teach_yaml = build_from_urdf(
        args.urdf,
        start,
        args.source,
        args.destination,
        args.hover,
        args.grab,
        args.drop,
        places,
        args.payload_mass,
        args.travel_time,
        args.approach_time,
        args.dwell,
    )
    serialized = serialize_program(start, program)
    with open(args.out_st, "w") as f:
        f.write(render_st(serialized))
    with open(args.out_yaml, "w") as f:
        yaml.safe_dump(teach_yaml, f, sort_keys=False)
    print(
        f'{len(serialized["teach"])} teach points, {len(serialized["steps"])} program steps '
        f"-> {args.out_st}, {args.out_yaml}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
