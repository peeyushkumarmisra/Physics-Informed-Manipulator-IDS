"""
reports.py
What:  Periodic YAML reports from each node (counts, matched sequence numbers, security context),
       written atomically so a reader never sees half a file.
Core:  security_context, NodeReport.snapshot
Shell: NodeReport.maybe_write, NodeReport.write
"""

import os
import time

import yaml
from testbed_params import load

PARAMS = load("ids_experiments", "reports")


def security_context(env=os.environ):
    """
    Purpose:    Records the SROS2 settings a node ran with, so each report shows whether security
                was on.
    Input:      env mapping, the process environment.
    Output:     dict with security_enabled, strategy, enclave and domain.
    Complexity: O(1).
    Hazards:    ValueError if ROS_DOMAIN_ID is not an integer.
    """
    enabled = env.get("ROS_SECURITY_ENABLE", "").lower() == "true"
    return {
        "security_enabled": enabled,
        "strategy": env.get("ROS_SECURITY_STRATEGY", "") if enabled else "",
        "enclave": env.get("ROS_SECURITY_ENCLAVE_OVERRIDE", "") if enabled else "",
        "domain": int(env.get("ROS_DOMAIN_ID", "0") or 0),
    }


class NodeReport:
    """Collects counters for one node and writes them to a YAML file at a fixed period."""

    def __init__(
        self, path, role, info=None, period=PARAMS.period_s, clock=time.monotonic, env=os.environ
    ):
        """
        Purpose:    Sets where and how often the report is written and captures the security
                    context.
        Input:      path str or None (None disables writing); role str; info dict, fixed fields;
                    period float s; clock callable returning s; env mapping.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self.path = path
        self.role = role
        self.info = dict(info or {})
        self.counts = {}
        self.matched = {}
        self._period = period
        self._clock = clock
        self._started = clock()
        self._next = self._started
        self._security = security_context(env)

    def count(self, key, n=1):
        """
        Purpose:    Adds n to a named counter.
        Input:      key str; n int.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self.counts[key] = self.counts.get(key, 0) + n

    def observe(self, key, value):
        """
        Purpose:    Tracks the largest and the last value seen for a key, such as a matched
                    sequence number.
        Input:      key str; value int-like.
        Output:     None.
        Complexity: O(1).
        Hazards:    ValueError if value is not an integer.
        """
        value = int(value)
        seen = self.matched.setdefault(key, {"max": value, "last": value})
        seen["max"] = max(seen["max"], value)
        seen["last"] = value

    def snapshot(self, final=False):
        """
        Purpose:    Builds the report content.
        Input:      final bool, marks the last report of a run.
        Output:     dict ready for YAML.
        Complexity: O(k log k) in the number of keys (sorted for stable files).
        Hazards:    None.
        """
        return {
            "role": self.role,
            "final": final,
            **self._security,
            "elapsed_s": round(self._clock() - self._started, 3),
            **self.info,
            "counts": dict(sorted(self.counts.items())),
            "matched": {k: dict(v) for k, v in sorted(self.matched.items())},
        }

    def maybe_write(self):
        """
        Purpose:    Writes the report when its period has passed.
        Input:      None.
        Output:     None.
        Complexity: O(k log k) when it writes, O(1) otherwise.
        Hazards:    Same as write.
        """
        if self._clock() >= self._next:
            self._next = self._clock() + self._period
            self.write()

    def write(self, final=False):
        """
        Purpose:    Writes the report through a temporary file and an atomic rename.
        Input:      final bool.
        Output:     dict written, or None when the report has no path.
        Complexity: O(k log k) time, O(k) memory.
        Hazards:    OSError if the folder cannot be created or written.
        """
        if not self.path:
            return None
        data = self.snapshot(final)
        directory = os.path.dirname(self.path)
        if directory:
            os.makedirs(directory, exist_ok=True)
        tmp = f"{self.path}.tmp"
        with open(tmp, "w") as f:
            yaml.safe_dump(data, f, sort_keys=False)
        os.replace(tmp, self.path)
        return data
