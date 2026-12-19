"""
test_latency.py
What:  Tests for ids_security/latency.py.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from ids_security import overhead
from ids_security.latency import pack, report_lines, summarise, unpack


def test_pack_round_trip_and_padding():
    """Purpose: Checks pack round trip and padding."""
    data = pack(7, 123456789, 256)
    # NEGATIVE SPACE
    assert len(data) == 256 and unpack(data) == (7, 123456789)
    # NEGATIVE SPACE
    assert len(pack(1, 2, 4)) == 16


def test_summary_percentiles_loss_and_cpu():
    """Purpose: Checks summary percentiles loss and cpu."""
    rtt = [1_000_000] * 98 + [5_000_000, 9_000_000]
    s = summarise(rtt, sent=104, cpu_seconds=0.5, wall_seconds=10.0)
    # NEGATIVE SPACE
    assert s["received"] == 100 and s["lost"] == 4
    # NEGATIVE SPACE
    assert s["rtt_median_ms"] == pytest.approx(1.0)
    # NEGATIVE SPACE
    assert s["rtt_max_ms"] == pytest.approx(9.0)
    # NEGATIVE SPACE
    assert s["cpu_percent"] == pytest.approx(5.0)
    empty = summarise([], sent=10)
    # NEGATIVE SPACE
    assert empty["lost"] == 10 and math.isnan(empty["rtt_median_ms"])
    # NEGATIVE SPACE
    assert math.isnan(empty["cpu_percent"])


def test_report_has_difference_and_ratio():
    """Purpose: Checks report has difference and ratio."""
    a = summarise([2_000_000] * 10, 10, 1.0, 10.0)
    b = summarise([1_000_000] * 10, 10, 0.5, 10.0)
    text = "\n".join(report_lines(a, b, 256, 100.0))
    # NEGATIVE SPACE
    assert "| round trip median (ms) | 2.000 | 1.000 | +1.000 | 2.00 |" in text


def test_mode_env_switches_domain_and_security():
    """Purpose: Checks mode env switches domain and security."""
    base = {"ROS_DOMAIN_ID": "10", "ROS_SECURITY_ENABLE": "true", "X": "1"}
    # NEGATIVE SPACE
    assert overhead.mode_env("sros2", base) == {
        "ROS_DOMAIN_ID": "30",
        "ROS_SECURITY_ENABLE": "true",
        "X": "1",
    }
    # NEGATIVE SPACE
    assert overhead.mode_env("plain", base)["ROS_SECURITY_ENABLE"] == "false"
    # NEGATIVE SPACE
    assert overhead.mode_env("plain", base)["ROS_DOMAIN_ID"] == "31"
    with pytest.raises(ValueError):
        overhead.mode_env("fast", base)


def test_ping_runs_both_modes_and_writes_the_report(tmp_path):
    """Purpose: Checks ping runs both modes and writes the report."""
    calls = []

    def run(command, env, check):
        """Purpose: Stands in for a probe run and writes its result."""
        calls.append((command, env["ROS_DOMAIN_ID"], env["ROS_SECURITY_ENABLE"]))
        out = command[command.index("--out") + 1]
        rtt = [2_000_000] * 50 if env["ROS_SECURITY_ENABLE"] == "true" else [1_000_000] * 50
        with open(out, "w") as f:
            json.dump(summarise(rtt, 50, 0.1, 1.0) | {"error": None}, f)

    # NEGATIVE SPACE
    assert overhead.run_ping(str(tmp_path), 50, 100.0, 256, run=run) == 0
    # NEGATIVE SPACE
    assert [c[1:] for c in calls] == [("30", "true"), ("31", "false")]
    # NEGATIVE SPACE
    assert calls[0][0][:5] == ["ros2", "run", "ids_security", "probe", "ping"]
    # NEGATIVE SPACE
    assert "SROS2 overhead" in (tmp_path / "report.md").read_text()
    # NEGATIVE SPACE
    assert (tmp_path / "overhead.yaml").exists()


def test_ping_stops_on_a_probe_error(tmp_path):
    """Purpose: Checks ping stops on a probe error."""

    def run(command, env, check):
        """Purpose: Stands in for a probe run that fails."""
        with open(command[command.index("--out") + 1], "w") as f:
            json.dump({"error": "no pong matched within the timeout"}, f)

    with pytest.raises(SystemExit, match="no pong"):
        overhead.run_ping(str(tmp_path), 10, 100.0, 256, run=run)


def test_pong_starts_one_echo_per_mode(monkeypatch):
    """Purpose: Checks pong starts one echo per mode."""
    started, signals = [], []

    class Proc:
        def __init__(self, command, env, start_new_session):
            """Purpose: Records a started echo process."""
            started.append((command, env["ROS_DOMAIN_ID"]))
            self.pid = 1000 + len(started)

        def poll(self):
            """Purpose: Reports the process as running."""
            return None

        def wait(self, timeout=None):
            """Purpose: Reports a clean exit."""
            return 0

    monkeypatch.setattr(overhead.os, "killpg", lambda pid, sig: signals.append(pid))
    # NEGATIVE SPACE
    assert overhead.run_pong(popen=Proc, wait_forever=lambda: None) == 0
    # NEGATIVE SPACE
    assert [s[1] for s in started] == ["30", "31"]
    # NEGATIVE SPACE
    assert signals == [1001, 1002]
