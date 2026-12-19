"""
pipeline.py
What:  The evaluation steps put together: loads runs (cached exports), extracts the live IDS
       series, scores them, and builds the baseline series: residual baselines on the recorded v2
       disturbance, the momentum observer, and three ids_replay variants (v2 settings, thesis
       settings, and v2 with commanded-torque input). Training uses the first warm-up + duration +
       1 s of a nominal run; that part is not scored, so baselines are judged on data they have not
       seen.
Core:  Series, run_name, start_of, live_series, held_out, evaluate, crop, training_end,
       armed_disturbance, residual_baselines, momentum_residual, momentum_baseline,
       replay_fidelity, saturated, keep_runs, scenario_of
Shell: is_run_dir, expand, load_run, legacy_scenarios, load_legacy, replay_baselines
"""

from dataclasses import dataclass
import glob
import json
import math
import os

import numpy as np

from ids_evaluation import bag, baselines, layout, metrics, replay
from testbed_params import load

PARAMS = load("ids_evaluation", "pipeline")
NUMERICS = load("common", "numerics")

WARMUP = PARAMS.warmup_s
DEFAULT_CALIBRATION_DIR = "/ws/data/calibration"
REPLAYS = {
    "v2_replay": ("ids.yaml", ()),
    "thesis_replay": ("ids_thesis.yaml", ()),
    "tau_cmd_replay": ("ids.yaml", ("input_source=commanded_torque",)),
}
SOURCES = {
    "v2": "live /ids/status",
    "thesis": "live /ids_thesis/status",
    "v2_replay": "ids_replay, ids.yaml",
    "thesis_replay": "ids_replay, ids_thesis.yaml",
    "tau_cmd_replay": "ids_replay, ids.yaml + input_source=commanded_torque",
    "static": "static threshold on standardised v2 disturbance",
    "ewma": "single EWMA (lambda 0.2) on standardised v2 disturbance",
    "momentum": "generalised-momentum observer (K 5) on measured torque",
}


# TYPED
@dataclass
class Series:
    """One detector's output on one run: name, time, status, fast and slow limit."""

    name: str
    t: np.ndarray
    status: np.ndarray
    limit: float
    slow_limit: float = math.nan


def run_name(export):
    """
    Purpose:    The run name of an export.
    Input:      export dict.
    Output:     str.
    Complexity: O(1).
    Hazards:    None.
    """
    return str(export["run"])


def start_of(export):
    """
    Purpose:    The start time of an export (the first reference).
    Input:      export dict.
    Output:     float s.
    Complexity: O(1).
    Hazards:    None.
    """
    return float(export["start"])


def is_run_dir(path):
    """
    Purpose:    Tells whether a folder is a recorded run (a bag and summary.yaml).
    Input:      path str.
    Output:     bool.
    Complexity: O(1).
    Hazards:    None.
    """
    return os.path.isdir(os.path.join(path, "bag")) and os.path.isfile(
        os.path.join(path, "summary.yaml")
    )


def expand(paths):
    """
    Purpose:    Expands campaign folders into their run folders; other paths are kept.
    Input:      paths iterable of str.
    Output:     list of str.
    Complexity: O(entries).
    Hazards:    None.
    """
    out = []
    for p in paths:
        if os.path.isdir(p) and not is_run_dir(p):
            out += sorted(d for d in glob.glob(os.path.join(p, "*")) if is_run_dir(d))
        else:
            out.append(p)
    return out


def load_run(path, calibration_dir=DEFAULT_CALIBRATION_DIR, force=False):
    """
    Purpose:    Loads a run, re-exporting only when the bag is newer than the cached export.npz.
    Input:      path str (run folder or .npz); calibration_dir str; force bool.
    Output:     export dict.
    Complexity: O(messages) when exporting, else O(size).
    Hazards:    Writes export.npz into the run folder.
    """
    if path.endswith(".npz"):
        return bag.load_export(path)
    cache = os.path.join(path, "export.npz")
    bag_dir = os.path.join(path, "bag")
    fresh = os.path.isfile(cache) and all(
        os.path.getmtime(cache) >= os.path.getmtime(f)
        for f in glob.glob(os.path.join(bag_dir, "*"))
    )
    if fresh and not force:
        return bag.load_export(cache)
    export = bag.export_run(path, calibration_dir=calibration_dir)
    bag.save_export(cache, export)
    return bag.normalise(export)


def legacy_scenarios(runs, campaign_path):
    """
    Purpose:    Finds the scenario of each v1.2 run from its name and the campaign file.
    Input:      runs iterable of str; campaign_path str or None.
    Output:     dict run -> scenario.
    Complexity: O(runs).
    Hazards:    Returns empty when the campaign or ids_bringup is not available.
    """
    if not campaign_path or not os.path.isfile(campaign_path):
        return {}
    try:
        from ids_bringup.campaign import load_campaign, resolve
    except ImportError:
        return {}
    campaign = load_campaign(campaign_path)
    out = {}
    for run in runs:
        name, _, seed = run.rpartition("_s")
        if name in campaign.entries and seed.isdigit():
            out[run] = resolve(campaign, name, int(seed))
    return out


def load_legacy(path, campaign_path=None, scenarios=None):
    """
    Purpose:    Loads every run of a v1.2 multi-run export.
    Input:      path str; campaign_path str or None; scenarios dict or None.
    Output:     list of export dict, sorted by run.
    Complexity: O(size).
    Hazards:    None.
    """
    with np.load(path, allow_pickle=False) as data:
        runs = sorted({k.split("__", 1)[0] for k in data.files})
    if scenarios is None and campaign_path:
        scenarios = legacy_scenarios(runs, campaign_path)
    split = bag.split_legacy_export(path, scenarios)
    return [split[r] for r in runs]


def live_series(export):
    """
    Purpose:    Extracts the live IDS series of an export, with times from the start.
    Input:      export dict.
    Output:     list of Series.
    Complexity: O(n).
    Hazards:    A missing limit falls back to the largest limit in the status.
    """
    limits = np.asarray(export["limits"], dtype=float)
    out = []
    for i, name in enumerate(layout.INSTANCES):
        status = export[name]
        if not len(status):
            continue
        limit = limits[2 * i]
        if math.isnan(limit):
            col = status[:, layout.LIMIT]
            limit = float(np.nanmax(col)) if np.isfinite(col).any() else math.nan
        out.append(
            Series(name, export[f"{name}_t"] - start_of(export), status, limit, limits[2 * i + 1])
        )
    return out


def held_out(series, after):
    """
    Purpose:    Marks the training part as not armed, so it is not scored.
    Input:      series Series; after float s or None (keep all).
    Output:     Series.
    Complexity: O(n).
    Hazards:    None.
    """
    if after is None:
        return series
    status = series.status.copy()
    status[series.t < after, layout.MODE] = 0.0
    return Series(series.name, series.t, status, series.limit, series.slow_limit)


def evaluate(export, series, grace=PARAMS.grace_s, tail=PARAMS.tail_s, after=None):
    """
    Purpose:    Scores every series of a run against its attack truth.
    Input:      export dict; series list of Series; grace, tail float s; after float s or None.
    Output:     (events, list of InstanceResult).
    Complexity: O(series * n).
    Hazards:    None.
    """
    events = metrics.events_from_truth(export["attack"], start_of(export))
    results = []
    for s in series:
        s = held_out(s, after)
        results.append(
            metrics.evaluate_instance(s.name, s.t, s.status, events, WARMUP, grace, tail)
        )
    return events, results


def crop(export, end):
    """
    Purpose:    Keeps the references and measurements up to a time after the start.
    Input:      export dict; end float s.
    Output:     new export dict.
    Complexity: O(n).
    Hazards:    Other fields are not cropped.
    """
    out = dict(export)
    stop = start_of(export) + end
    for key in ("reference", "measurement"):
        out[key] = export[key][export[key][:, 0] <= stop]
    return out


def training_end(duration, warmup=PARAMS.training_warmup_s):
    """
    Purpose:    The end of the training part of a run.
    Input:      duration float s; warmup float s.
    Output:     float s.
    Complexity: O(1).
    Hazards:    None.
    """
    return warmup + duration + 1.0


def armed_disturbance(export):
    """
    Purpose:    The v2 disturbance in armed windows, with times from the start.
    Input:      export dict.
    Output:     (t, disturbance (n, dof)).
    Complexity: O(n).
    Hazards:    None.
    """
    status = export["v2"]
    armed = status[:, layout.MODE] == layout.ARMED
    return export["v2_t"][armed] - start_of(export), status[armed][:, layout.DISTURBANCE]


def residual_baselines(train, tests, train_end, rules=baselines.DetectorRules()):
    """
    Purpose:    Builds the static and EWMA baselines: standardise with the training windows, set
                the lowest quiet limit, then apply them to every test run.
    Input:      train export; tests list of export; train_end float s; rules DetectorRules.
    Output:     (dict run -> list of Series, dict name -> limit).
    Complexity: O(tests * n).
    Hazards:    ValueError when the training run has too few armed windows.
    """
    t, d = armed_disturbance(train)
    keep = (t >= t[0] + WARMUP) & (t <= train_end) if len(t) else np.zeros(0, dtype=bool)
    if keep.sum() < PARAMS.min_training_windows:
        raise ValueError("training run has fewer than 100 armed v2 windows")
    scale = baselines.Standardiser.fit(d[keep])
    statistics = {"static": baselines.static_statistic, "ewma": baselines.ewma_statistic}
    limits = {
        name: baselines.lowest_quiet_limit(f(scale(d))[keep], rules)
        for name, f in statistics.items()
    }
    out = {}
    for export in tests:
        tt, dd = armed_disturbance(export)
        runs = []
        for name, f in statistics.items():
            s = f(scale(dd))
            alarm, primary = baselines.alarm_series(s, limits[name], rules)
            status = baselines.status_from_alarms(alarm, primary, s, limits[name])
            runs.append(Series(name, tt, status, limits[name]))
        out[run_name(export)] = runs
    return out, limits


def momentum_residual(observer, export):
    """
    Purpose:    The momentum observer residual of a run, with times from the start.
    Input:      observer MomentumObserver; export dict.
    Output:     (t, residual (n, dof)).
    Complexity: O(n * dynamics).
    Hazards:    None.
    """
    t, q, v, tau = baselines.measurement_arrays(export["measurement"])
    mass = baselines.context_mass(export["reference"], t)
    return t - start_of(export), observer.residual(t, q, v, tau, mass)


def momentum_baseline(urdf, train, tests, train_end, rules=baselines.DetectorRules()):
    """
    Purpose:    Builds the momentum-observer baseline on the training part and applies it to every
                test run.
    Input:      urdf str; train export; tests list of export; train_end float s; rules
                DetectorRules.
    Output:     (dict run -> Series, limit float).
    Complexity: O(tests * n * dynamics).
    Hazards:    ValueError when the training run has too few samples.
    """
    observer = baselines.MomentumObserver(urdf)
    t, r = momentum_residual(observer, train)
    keep = (t >= PARAMS.training_warmup_s) & (t <= train_end)
    if keep.sum() < PARAMS.min_training_windows:
        raise ValueError("training run has fewer than 100 measurement samples")
    scale = baselines.Standardiser.fit(r[keep])
    limit = baselines.lowest_quiet_limit(np.abs(scale(r))[keep], rules)
    out = {}
    for export in tests:
        tt, rr = momentum_residual(observer, export)
        s = np.abs(scale(rr))
        alarm, primary = baselines.alarm_series(s, limit, rules)
        out[run_name(export)] = Series(
            "momentum", tt, baselines.status_from_alarms(alarm, primary, s, limit), limit
        )
    return out, limit


def replay_baselines(
    urdf, train, tests, workdir, duration=PARAMS.replay_duration_s, variants=REPLAYS, binary=None
):
    """
    Purpose:    Calibrates each ids_replay variant on the training part, then arms it on every test
                run.
    Input:      urdf str; train export; tests list of export; workdir str; duration float s;
                variants dict name -> (params file, overrides); binary str or None.
    Output:     (dict run -> list of Series, dict name -> (limit, slow_limit)).
    Complexity: O(variants * tests) replay runs.
    Hazards:    Writes calibration files into workdir.
    """
    os.makedirs(workdir, exist_ok=True)
    cropped = crop(train, training_end(duration))
    out = {run_name(e): [] for e in tests}
    calibrations = {}
    for name, (params_file, overrides) in variants.items():
        params = replay.package_params(params_file)
        cal = os.path.join(workdir, f"{name}_calibration.yaml")
        replay.run_replay(
            cropped,
            urdf,
            params,
            calibrate=cal,
            duration=duration,
            overrides=overrides,
            binary=binary,
        )
        calibrations[name] = replay.read_limits(cal)
        for export in tests:
            windows, limit, _ = replay.run_replay(
                export, urdf, params, calibration=cal, overrides=overrides, binary=binary
            )
            t, status = replay.replay_status(windows, limit)
            out[run_name(export)].append(
                Series(name, t - start_of(export), status, limit, calibrations[name][1])
            )
    return out, calibrations


def replay_fidelity(live, replayed, tolerance=PARAMS.replay_tolerance, agree=PARAMS.replay_agree):
    """
    Purpose:    Checks the replay itself: how closely the replayed disturbance matches the live
                one, window by window.
    Input:      live Series; replayed Series; tolerance float s for matching windows; agree float
                for close windows.
    Output:     dict of matched counts, agreement, relative RMS and correlation per joint, or None
                when nothing matches.
    Complexity: O(n log n).
    Hazards:    None.
    """
    a = live.status[:, layout.MODE] == layout.ARMED
    b = replayed.status[:, layout.MODE] == layout.ARMED
    ta, tb = live.t[a], replayed.t[b]
    if not len(ta) or not len(tb):
        return None
    idx = np.clip(np.searchsorted(tb, ta), 0, len(tb) - 1)
    prev = np.clip(idx - 1, 0, len(tb) - 1)
    idx = np.where(np.abs(tb[prev] - ta) < np.abs(tb[idx] - ta), prev, idx)
    match = np.abs(tb[idx] - ta) <= tolerance
    if not match.any():
        return None
    da = live.status[a][match][:, layout.DISTURBANCE]
    db = replayed.status[b][idx[match]][:, layout.DISTURBANCE]
    rms = np.sqrt(np.mean(da**2, axis=0))
    diff = np.sqrt(np.mean((da - db) ** 2, axis=0))
    corr = [
        float(np.corrcoef(da[:, j], db[:, j])[0, 1]) if da[:, j].std() > 0 else math.nan
        for j in range(layout.DOF)
    ]
    close = np.abs(da - db).max(axis=1) <= agree
    return {
        "matched": int(match.sum()),
        "live": int(a.sum()),
        "replay": int(b.sum()),
        "agree_fraction": float(close.mean()),
        "relative_rms": (diff / np.maximum(rms, NUMERICS.eps_tiny)).tolist(),
        "correlation": corr,
    }


def saturated(export):
    """
    Purpose:    Tells whether a run hit a torque limit; such runs are not nominal and are left out
                unless asked for.
    Input:      export dict.
    Output:     bool.
    Complexity: O(warnings).
    Hazards:    An unreadable summary counts as not saturated.
    """
    try:
        summary = json.loads(str(export["summary"]))
    except ValueError:
        return False
    return any("effort limit" in str(w) for w in summary.get("warnings") or [])


def keep_runs(exports, include_saturated=False):
    """
    Purpose:    Drops saturated runs unless asked to keep them.
    Input:      exports list of export; include_saturated bool.
    Output:     (kept exports, dropped run names).
    Complexity: O(exports).
    Hazards:    None.
    """
    drop = [not include_saturated and saturated(e) for e in exports]
    return (
        [e for e, d in zip(exports, drop) if not d],
        [run_name(e) for e, d in zip(exports, drop) if d],
    )


def scenario_of(export):
    """
    Purpose:    The scenario stored in an export.
    Input:      export dict.
    Output:     dict, empty when unreadable.
    Complexity: O(size).
    Hazards:    None.
    """
    try:
        return json.loads(str(export["scenario"]))
    except ValueError:
        return {}
