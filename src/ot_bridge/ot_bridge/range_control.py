"""
range_control.py
What:  The range orchestrator: packet capture and rosbag recording around a run, optionally
       wrapping the run command.
Core:  none
Shell: start_pcap, start_rosbag, stop, run, main
"""

import argparse
import os
import signal
import subprocess
import sys
import time
from testbed_params import load

PARAMS = load("ot_bridge", "range_control")


def start_pcap(interface, out_path, snaplen=PARAMS.snaplen_bytes):
    """
    Purpose:    Starts tcpdump on the Modbus port.
    Input:      interface str; out_path str; snaplen int bytes.
    Output:     Popen or None when tcpdump is missing.
    Complexity: One process.
    Hazards:    Needs NET_RAW; prints a note and returns None without tcpdump.
    """
    try:
        return subprocess.Popen(
            ["tcpdump", "-i", interface, "-s", str(snaplen), "-w", out_path, "tcp port 502"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
    except FileNotFoundError:
        print("tcpdump not available; skipping pcap", file=sys.stderr)
        return None


def start_rosbag(topics, out_dir):
    """
    Purpose:    Starts a rosbag recording of the given topics.
    Input:      topics iterable of str; out_dir str.
    Output:     Popen or None when ros2 is missing.
    Complexity: One process.
    Hazards:    None.
    """
    try:
        return subprocess.Popen(
            ["ros2", "bag", "record", "-o", out_dir, *topics],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
    except FileNotFoundError:
        print("ros2 not available; skipping rosbag", file=sys.stderr)
        return None


def stop(process):
    """
    Purpose:    Stops a recorder with SIGINT, then SIGKILL after a timeout.
    Input:      process Popen or None.
    Output:     None.
    Complexity: Up to the stop timeout.
    Hazards:    None.
    """
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=PARAMS.stop_timeout_s)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)


TOPICS = (
    "/plc/reference",
    "/robot/reference",
    "/robot/measurement",
    "/ids/status",
    "/ids_thesis/status",
    "/ids/alarm",
    "/attack/truth",
    "/joint_states",
)


def run(args):
    """
    Purpose:    Records around a wrapped command, or until Ctrl-C.
    Input:      args Namespace.
    Output:     int exit code 0.
    Complexity: Runs until the command ends or Ctrl-C.
    Hazards:    The wrapped command is terminated if still running at exit.
    """
    os.makedirs(args.out, exist_ok=True)
    pcap = start_pcap(args.interface, os.path.join(args.out, "cell.pcap")) if args.pcap else None
    bag = start_rosbag(TOPICS, os.path.join(args.out, "bag")) if args.rosbag else None
    campaign = None
    try:
        if args.command:
            campaign = subprocess.Popen(args.command)
            campaign.wait()
        else:
            print("range capturing; Ctrl-C to stop", flush=True)
            while True:
                time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        if campaign is not None and campaign.poll() is None:
            campaign.terminate()
        stop(bag)
        stop(pcap)
    return 0


def main(argv=None):
    """
    Purpose:    Entry point for the range command.
    Input:      argv list or None.
    Output:     int exit code.
    Complexity: As run.
    Hazards:    None.
    """
    parser = argparse.ArgumentParser(
        description="Range orchestrator: packet capture and rosbag recording around a run."
    )
    parser.add_argument("--out", default="/ws/data/cell/range")
    parser.add_argument("--interface", default="eth0")
    parser.add_argument("--pcap", action="store_true")
    parser.add_argument("--rosbag", action="store_true")
    parser.add_argument(
        "command", nargs=argparse.REMAINDER, help="optional run command to wrap, after --"
    )
    args = parser.parse_args(argv)
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
