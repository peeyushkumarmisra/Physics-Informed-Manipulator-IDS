"""
soft_plc_node.py
What:  Command that runs the Python soft PLC: the same sequencer as the OpenPLC program, serving
       the Modbus map.
Core:  none
Shell: load_stations, main
"""

import argparse
import sys

import numpy as np
import yaml

from ot_bridge.soft_plc import build_program, PlcCore, run_server
from testbed_params import load

PARAMS = load("ot_bridge", "soft_plc_node")
CELL = load("common", "cell")
MODBUS = load("common", "modbus")
PAYLOAD = load("common", "payload")
ROBOT = load("common", "robot")

HOME = list(ROBOT.home_rad)


def load_stations(path):
    """
    Purpose:    Reads the teach-point file written by plc/teach_point.py.
    Input:      path str.
    Output:     (start (7,) rad, stations dict, places tuple or None, payload_mass float kg).
    Complexity: O(file size).
    Hazards:    OSError, yaml.YAMLError or KeyError for missing stations.
    """
    with open(path) as f:
        data = yaml.safe_load(f)
    start = np.array(data.get("start", HOME), dtype=float)
    stations = {
        s: {k: np.array(data["stations"][s][k], dtype=float) for k in ("hover", "grab", "drop")}
        for s in ("a", "b")
    }
    places = data.get("places")
    places = tuple(tuple(p) for p in places) if places else None
    return start, stations, places, float(data.get("payload_mass", PAYLOAD.mass_kg))


def main(argv=None):
    """
    Purpose:    Builds the program and serves it until stopped.
    Input:      argv list or None.
    Output:     int exit code 0.
    Complexity: Runs until stopped.
    Hazards:    Binding port 502 needs root or NET_BIND_SERVICE.
    """
    parser = argparse.ArgumentParser(
        description="Python soft-PLC: runs the discrete sequencer and serves the Modbus map "
        "(a comment-compatible stand-in for the OpenPLC ST program)."
    )
    parser.add_argument("--teach", required=True, help="teach-point YAML from plc/teach_points.py")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=MODBUS.port)
    parser.add_argument("--cycles", type=int, default=PARAMS.cycles)
    parser.add_argument("--scan-period", type=float, default=CELL.scan_period_s)
    args = parser.parse_args(argv)
    start, stations, places, mass = load_stations(args.teach)
    program = build_program(start, stations, payload_mass=mass, places=places)
    core = PlcCore(start, program, passes=args.cycles, scan_period=args.scan_period)
    print(
        f"soft PLC serving the Modbus map on {args.host}:{args.port}, "
        f"{len(program)} program steps",
        flush=True,
    )
    run_server(core, host=args.host, port=args.port, scan_period=args.scan_period)
    return 0


if __name__ == "__main__":
    sys.exit(main())
