"""
metrics.py
What:  Detection, latency, attribution and false alarms (C18). An attack is detected when an alarm
       onset falls in [start, end + grace]; latency is onset - start (0 when an alarm was already
       active at the start); attributed when the primary joint at that onset is an attacked joint;
       before attack end when the onset came while the attack was active; a false alarm is an onset
       after the warm-up and outside every [start, end + tail], counted per hour of that observed
       time.
Core:  Event, Episode, EventResult, InstanceResult, events_from_truth, episodes, _in_windows,
       _overlap, evaluate_instance, per_joint_table, false_alarm_table
Shell: none
"""

from dataclasses import dataclass, field
import math

import numpy as np

from ids_evaluation import layout
from testbed_params import load

PARAMS = load("ids_evaluation", "metrics")
UNITS = load("common", "units")


# TYPED
@dataclass(frozen=True)
class Event:
    """
    One attack event from the truth stream: id, kind, joints, magnitude, start and end in seconds.
    """

    event_id: int
    kind: str
    joints: tuple
    magnitude: float
    start: float
    end: float


# TYPED
@dataclass(frozen=True)
class Episode:
    """One alarm episode: onset, end and the primary joint at the onset."""

    start: float
    end: float
    primary: int


# TYPED
@dataclass
class EventResult:
    """How one detector did on one attack event."""

    event: Event
    detected: bool
    latency: float
    attributed: bool
    already_alarmed: bool
    primary: int
    before_end: bool = False


# TYPED
@dataclass
class InstanceResult:
    """How one detector did on one run: event results, false alarms and armed time."""

    instance: str
    events: list = field(default_factory=list)
    false_alarms: list = field(default_factory=list)
    observed_hours: float = 0.0
    armed_windows: int = 0
    alarm_windows: int = 0
    detection_start: float = math.nan

    @property
    def false_alarms_per_hour(self):
        """
        Purpose:    False alarms per hour of observed time.
        Input:      None.
        Output:     float, NaN when nothing was observed.
        Complexity: O(1).
        Hazards:    None.
        """
        if self.observed_hours <= 0.0:
            return math.nan
        return len(self.false_alarms) / self.observed_hours

    @property
    def alarm_fraction(self):
        """
        Purpose:    Share of armed windows that were in alarm.
        Input:      None.
        Output:     float, NaN when there were no armed windows.
        Complexity: O(1).
        Hazards:    None.
        """
        return self.alarm_windows / self.armed_windows if self.armed_windows else math.nan


def events_from_truth(attack, start=0.0):
    """
    Purpose:    Turns the truth stream into attack events; an event still active at the end of the
                run stays open (end = inf).
    Input:      attack (n, ATTACK_COLUMNS) array; start float s subtracted from every time.
    Output:     list of Event.
    Complexity: O(n).
    Hazards:    None.
    """
    rows = np.asarray(attack, dtype=float).reshape(-1, layout.ATTACK_COLUMNS)
    events = []
    current = None
    for t, active, event_id, bits, magnitude, kind in rows:
        if current is not None and (active < 0.5 or int(event_id) != current[0]):
            events.append(
                Event(current[0], current[1], current[2], current[3], current[4], t - start)
            )
            current = None
        if active > 0.5 and current is None:
            current = (
                int(event_id),
                layout.kind_name(kind),
                layout.joints_of(bits),
                float(magnitude),
                t - start,
            )
    if current is not None:
        events.append(Event(current[0], current[1], current[2], current[3], current[4], math.inf))
    return events


def episodes(t, alarm, primary):
    """
    Purpose:    Finds the alarm episodes: onset, end and primary joint.
    Input:      t (n,) float s; alarm (n,) 0/1; primary (n,) int.
    Output:     list of Episode.
    Complexity: O(n).
    Hazards:    The last window's length is the median step, or the window period for a single
                sample.
    """
    t = np.asarray(t, dtype=float)
    a = np.asarray(alarm) > 0.5
    if not a.any():
        return []
    edges = np.diff(np.r_[0, a.astype(int), 0])
    starts = np.nonzero(edges == 1)[0]
    ends = np.nonzero(edges == -1)[0] - 1
    step = float(np.median(np.diff(t))) if len(t) > 1 else PARAMS.window_period_s
    return [
        Episode(float(t[s]), float(t[e]) + step, int(primary[s])) for s, e in zip(starts, ends)
    ]


def _in_windows(x, windows):
    """
    Purpose:    Tells whether a time falls in any of the windows.
    Input:      x float; windows list of (lo, hi).
    Output:     bool.
    Complexity: O(windows).
    Hazards:    None.
    """
    return any(a <= x <= b for a, b in windows)


def _overlap(a, b, windows):
    """
    Purpose:    Total time of [a, b] that the windows cover.
    Input:      a, b float; windows list of (lo, hi).
    Output:     float s.
    Complexity: O(windows).
    Hazards:    Overlapping windows are counted twice.
    """
    total = 0.0
    for lo, hi in windows:
        total += max(0.0, min(b, hi) - max(a, lo))
    return total


def evaluate_instance(
    name,
    t,
    status,
    events,
    warmup=PARAMS.warmup_s,
    grace=PARAMS.grace_s,
    tail=PARAMS.tail_s,
    horizon=None,
):
    """
    Purpose:    Scores one detector on one run. Only armed windows count, and detection starts
                warmup seconds after arming, as in the live IDS.
    Input:      name str; t (n,) float s; status (n, k) status layout; events list of Event;
                warmup, grace, tail float s; horizon float s or None (the last armed window).
    Output:     InstanceResult.
    Complexity: O(n + events * episodes).
    Hazards:    Returns an empty result when the run was never armed.
    """
    t = np.asarray(t, dtype=float)
    status = layout.pad_status(status)
    armed = status[:, layout.MODE] == layout.ARMED
    result = InstanceResult(name)
    if not armed.any():
        return result
    ta = t[armed]
    sa = status[armed]
    result.armed_windows = int(armed.sum())
    result.alarm_windows = int((sa[:, layout.ALARM] > 0.5).sum())
    result.detection_start = float(ta[0] + warmup)
    eps = episodes(ta, sa[:, layout.ALARM], sa[:, layout.PRIMARY])
    end = float(ta[-1]) if horizon is None else float(horizon)
    excluded = []
    for ev in events:
        ev_end = min(ev.end, end)
        excluded.append((ev.start, ev_end + tail))
        ongoing = [e for e in eps if e.start < ev.start <= e.end]
        if ongoing:
            p = ongoing[0].primary
            result.events.append(EventResult(ev, True, 0.0, p in ev.joints, True, p, True))
            continue
        hit = [e for e in eps if ev.start <= e.start <= ev_end + grace]
        if hit:
            p = hit[0].primary
            result.events.append(
                EventResult(
                    ev,
                    True,
                    hit[0].start - ev.start,
                    p in ev.joints,
                    False,
                    p,
                    bool(hit[0].start < ev_end),
                )
            )
        else:
            result.events.append(EventResult(ev, False, math.nan, False, False, -1))
    result.false_alarms = [
        e for e in eps if e.start >= result.detection_start and not _in_windows(e.start, excluded)
    ]
    observed = max(0.0, end - result.detection_start)
    observed -= _overlap(result.detection_start, end, excluded)
    result.observed_hours = observed / UNITS.s_per_h
    return result


def per_joint_table(results):
    """
    Purpose:    Pools the event results by detector, kind, joints and magnitude.
    Input:      results list of (run, InstanceResult).
    Output:     list of dict rows, sorted.
    Complexity: O(events log events).
    Hazards:    None.
    """
    groups = {}
    for run, r in results:
        for e in r.events:
            key = (r.instance, e.event.kind, layout.joint_label(e.event.joints), e.event.magnitude)
            groups.setdefault(key, []).append(e)
    rows = []
    for (instance, kind, joints, magnitude), items in sorted(groups.items()):
        lat = [e.latency for e in items if e.detected]
        rows.append(
            {
                "instance": instance,
                "kind": kind,
                "joints": joints,
                "magnitude": magnitude,
                "events": len(items),
                "detected": sum(e.detected for e in items),
                "before_end": sum(e.before_end for e in items),
                "attributed": sum(e.attributed for e in items),
                "median_latency": float(np.median(lat)) if lat else math.nan,
                "max_latency": float(np.max(lat)) if lat else math.nan,
            }
        )
    return rows


def false_alarm_table(results):
    """
    Purpose:    Pools false alarms and observed hours by detector.
    Input:      results list of (run, InstanceResult).
    Output:     list of dict rows, sorted by detector.
    Complexity: O(results).
    Hazards:    None.
    """
    pooled = {}
    for run, r in results:
        p = pooled.setdefault(r.instance, [0, 0.0, 0, 0])
        p[0] += len(r.false_alarms)
        p[1] += r.observed_hours
        p[2] += r.alarm_windows
        p[3] += r.armed_windows
    return [
        {
            "instance": k,
            "false_alarms": v[0],
            "hours": v[1],
            "per_hour": v[0] / v[1] if v[1] > 0 else math.nan,
            "alarm_fraction": v[2] / v[3] if v[3] else math.nan,
        }
        for k, v in sorted(pooled.items())
    ]
