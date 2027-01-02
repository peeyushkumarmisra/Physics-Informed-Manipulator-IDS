"""
replay.py
What:  Calls the ids_replay binary from Python: writes an export's references and measurements to
       .npy files, runs the replay (calibrating or armed) and reads the per-window output back, so
       a calibration made on one run can be used on others.
Core:  replay_status
Shell: find_replay_binary, package_params, run_replay, read_limits
"""

import os
import shutil
import subprocess
import tempfile

import numpy as np
import yaml

from ids_evaluation import layout
from testbed_params import load

PARAMS = load("ids_evaluation", "replay")


def find_replay_binary():
    """
    Purpose:    Finds ids_replay: the IDS_REPLAY environment variable, then the installed ids_ros
                package, then PATH.
    Input:      None.
    Output:     str path.
    Complexity: O(PATH entries).
    Hazards:    FileNotFoundError when it is nowhere.
    """
    explicit = os.environ.get("IDS_REPLAY")
    if explicit:
        return explicit
    try:
        from ament_index_python.packages import get_package_prefix

        candidate = os.path.join(get_package_prefix("ids_ros"), "lib", "ids_ros", "ids_replay")
        if os.access(candidate, os.X_OK):
            return candidate
    except Exception:
        pass
    found = shutil.which("ids_replay")
    if found:
        return found
    raise FileNotFoundError("ids_replay not found: build ids_ros or set IDS_REPLAY")


def package_params(name):
    """
    Purpose:    Finds an ids_ros parameter file (ids.yaml, ids_thesis.yaml): installed share folder
                first, then the source tree.
    Input:      name str.
    Output:     str path.
    Complexity: O(1).
    Hazards:    The source-tree path is returned even if it does not exist.
    """
    try:
        from ament_index_python.packages import get_package_share_directory

        return os.path.join(get_package_share_directory("ids_ros"), "config", name)
    except Exception:
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.join(here, "..", "..", "src", "ids_ros", "config", name)


def run_replay(
    export,
    urdf,
    params,
    workdir=None,
    calibration=None,
    calibrate=None,
    duration=PARAMS.replay_duration_s,
    warmup=PARAMS.training_warmup_s,
    overrides=(),
    binary=None,
):
    """
    Purpose:    Runs ids_replay over one export, either making a calibration or using one.
    Input:      export dict of arrays; urdf str; params str path; workdir str or None (a temporary
                folder); calibration str path or None; calibrate str output path or None; duration
                float s of calibration data; warmup float s; overrides iterable of key=value str;
                binary str or None.
    Output:     (windows (n, REPLAY_COLUMNS) float, limit float, stderr str).
    Complexity: O(samples) plus the replay run.
    Hazards:    ValueError unless exactly one of calibration and calibrate is given, or when the
                run has no trusted reference; RuntimeError when ids_replay fails; a temporary
                workdir is always removed.
    """
    # CONTRACT
    if (calibration is None) == (calibrate is None):
        raise ValueError("give exactly one of calibration and calibrate")
    if len(export["reference"]) == 0:
        raise ValueError("the run has no /plc/reference, which a replay needs")
    binary = binary or find_replay_binary()
    own = workdir is None
    workdir = workdir or tempfile.mkdtemp(prefix="ids_replay_")
    try:
        paths = {
            name: os.path.join(workdir, f"{name}.npy")
            for name in ("reference", "measurement", "output")
        }
        np.save(paths["reference"], np.ascontiguousarray(export["reference"], dtype=np.float64))
        np.save(
            paths["measurement"], np.ascontiguousarray(export["measurement"], dtype=np.float64)
        )
        urdf_path = os.path.join(workdir, "robot.urdf")
        with open(urdf_path, "w") as f:
            f.write(urdf)
        cmd = [
            binary,
            "--urdf",
            urdf_path,
            "--params",
            params,
            "--reference",
            paths["reference"],
            "--measurement",
            paths["measurement"],
            "--output",
            paths["output"],
            "--warmup",
            str(warmup),
        ]
        if calibration is not None:
            cmd += ["--calibration", calibration]
        else:
            cmd += ["--calibrate", calibrate, "--duration", str(duration)]
        for o in overrides:
            cmd += ["--set", o]
        done = subprocess.run(cmd, capture_output=True, text=True)
        if done.returncode != 0:
            raise RuntimeError(f"ids_replay failed: {done.stderr.strip()}")
        windows = np.load(paths["output"])
        limit = read_limits(calibration or calibrate)[0]
        return windows, limit, done.stderr
    finally:
        if own:
            shutil.rmtree(workdir, ignore_errors=True)


def read_limits(path):
    """
    Purpose:    Reads the fast and slow alarm limits from a calibration file.
    Input:      path str.
    Output:     (limit float, slow_limit float).
    Complexity: O(file size).
    Hazards:    KeyError when the file is not a calibration.
    """
    with open(path) as f:
        data = yaml.safe_load(f)
    return float(data["limit"]), float(data["slow_limit"])


def replay_status(windows, limit):
    """
    Purpose:    Converts replay windows to the status layout.
    Input:      windows (n, REPLAY_COLUMNS) float; limit float.
    Output:     (t, status) as layout.status_from_replay.
    Complexity: O(n * dof).
    Hazards:    None.
    """
    return layout.status_from_replay(windows, limit)
