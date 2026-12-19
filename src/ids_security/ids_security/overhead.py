"""
overhead.py
What:  Measures the SROS2 overhead in the robot container: the probe pong under the robot enclave
       and the probe ping under the /cell/probe enclave, on a secure and a plain domain, then
       writes the comparison. The PLC is Modbus-only on the OT network, so the probe is a robot
       loopback rather than robot-to-PLC.
Core:  mode_env, probe_command
Shell: run_pong, run_ping, parse_args, main
"""

import argparse
import json
import os
import signal
import subprocess
import sys
import time

import yaml

from ids_security.latency import overhead, report_lines
from testbed_params import load

PARAMS = load("ids_security", "overhead")

SECURE_DOMAIN = PARAMS.secure_domain
PLAIN_DOMAIN = PARAMS.plain_domain
MODES = ("sros2", "plain")


def mode_env(mode, base=os.environ):
    """
    Purpose:    Gives the environment for one mode: the secure domain with security on, or the
                plain domain with it off.
    Input:      mode str, sros2 or plain; base mapping.
    Output:     dict.
    Complexity: O(environment size).
    Hazards:    ValueError for unknown modes.
    """
    env = dict(base)
    if mode == "sros2":
        env["ROS_DOMAIN_ID"] = str(SECURE_DOMAIN)
        env["ROS_SECURITY_ENABLE"] = "true"
    elif mode == "plain":
        env["ROS_DOMAIN_ID"] = str(PLAIN_DOMAIN)
        env["ROS_SECURITY_ENABLE"] = "false"
    else:
        raise ValueError(f"mode must be one of {MODES}")
    return env


def probe_command(role, extra=()):
    """
    Purpose:    Builds the `ros2 run ids_security probe` command.
    Input:      role str, ping or pong; extra iterable of str.
    Output:     list of str.
    Complexity: O(extra).
    Hazards:    None.
    """
    return ["ros2", "run", "ids_security", "probe", role, *extra]


def run_pong(popen=subprocess.Popen, wait_forever=None):
    """
    Purpose:    Runs one pong per mode until Ctrl-C, then stops them.
    Input:      popen callable; wait_forever callable or None (stand-ins for tests).
    Output:     int exit code 0.
    Complexity: Runs until interrupted.
    Hazards:    Pongs that ignore SIGINT are killed after the wait timeout.
    """
    procs = [popen(probe_command("pong"), env=mode_env(m), start_new_session=True) for m in MODES]
    print(
        f"pong running: sros2 on domain {SECURE_DOMAIN}, plain on domain {PLAIN_DOMAIN}; "
        "Ctrl-C to stop",
        flush=True,
    )
    try:
        (wait_forever or (lambda: [p.wait() for p in procs]))()
    except KeyboardInterrupt:
        pass
    finally:
        for p in procs:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
        for p in procs:
            try:
                p.wait(timeout=PARAMS.wait_timeout_s)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
    return 0


def run_ping(out_dir, count, rate, size, run=subprocess.run):
    """
    Purpose:    Runs the ping in both modes and writes report.md and overhead.yaml.
    Input:      out_dir str; count int; rate float Hz; size int bytes; run callable.
    Output:     int exit code 0.
    Complexity: O(count) per mode.
    Hazards:    SystemExit when a ping reports an error, such as no matching pong.
    """
    os.makedirs(out_dir, exist_ok=True)
    results = {}
    for mode in MODES:
        path = os.path.join(out_dir, f"{mode}.json")
        extra = ["--count", str(count), "--rate", str(rate), "--size", str(size), "--out", path]
        print(f"{mode}: {count} samples at {rate:g} Hz", flush=True)
        run(probe_command("ping", extra), env=mode_env(mode), check=False)
        with open(path) as f:
            results[mode] = json.load(f)
        if results[mode].get("error"):
            raise SystemExit(f"{mode}: {results[mode]['error']}")
    lines = report_lines(results["sros2"], results["plain"], size, rate)
    with open(os.path.join(out_dir, "report.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    with open(os.path.join(out_dir, "overhead.yaml"), "w") as f:
        yaml.safe_dump(
            {
                "created": time.strftime("%Y-%m-%dT%H:%M:%S"),
                "size": size,
                "rate": rate,
                "results": results,
                "overhead": overhead(results["sros2"], results["plain"]),
            },
            f,
            sort_keys=False,
        )
    print("\n".join(lines))
    return 0


def parse_args(argv=None):
    """
    Purpose:    Reads the command line.
    Input:      argv list or None.
    Output:     argparse.Namespace.
    Complexity: O(arguments).
    Hazards:    SystemExit on bad arguments.
    """
    parser = argparse.ArgumentParser(
        description='SROS2 overhead: run "overhead pong" in the robot container first, then '
        '"overhead ping" in the same robot container (enclave /cell/probe).'
    )
    parser.add_argument("role", choices=("ping", "pong"))
    parser.add_argument("--out", default="/ws/data/cell/overhead")
    parser.add_argument("--count", type=int, default=PARAMS.count)
    parser.add_argument("--rate", type=float, default=PARAMS.rate_hz)
    parser.add_argument("--size", type=int, default=PARAMS.size_bytes)
    return parser.parse_args(argv)


def main(argv=None):
    """
    Purpose:    Entry point for the overhead command.
    Input:      argv list or None.
    Output:     int exit code.
    Complexity: As run_ping or run_pong.
    Hazards:    None.
    """
    args = parse_args(argv)
    if args.role == "pong":
        return run_pong()
    return run_ping(args.out, args.count, args.rate, args.size)


if __name__ == "__main__":
    sys.exit(main())
