"""
test_reports.py
What:  Tests for ids_experiments/reports.py.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import numpy as np
import yaml

from ids_attacks.library import AttackSchedule, make_attack
from ids_experiments.reports import NodeReport, security_context
from ids_experiments.rogue import (
    blind_position,
    HOME,
    JOINT_NAMES,
    offset_position,
    spoofed_state,
    stamp_of,
)


class Clock:
    def __init__(self):
        """Purpose: Starts the fake clock at zero."""
        self.t = 0.0

    def __call__(self):
        """Purpose: Returns the fake time."""
        return self.t


def test_security_context_reads_the_sros2_environment():
    """Purpose: Checks security context reads the sros2 environment."""
    env = {
        "ROS_SECURITY_ENABLE": "true",
        "ROS_SECURITY_STRATEGY": "Enforce",
        "ROS_SECURITY_ENCLAVE_OVERRIDE": "/attacker/implant",
        "ROS_DOMAIN_ID": "10",
    }
    # NEGATIVE SPACE
    assert security_context(env) == {
        "security_enabled": True,
        "strategy": "Enforce",
        "enclave": "/attacker/implant",
        "domain": 10,
    }
    off = security_context({"ROS_SECURITY_ENABLE": "false", "ROS_SECURITY_ENCLAVE_OVERRIDE": "/x"})
    # NEGATIVE SPACE
    assert off == {"security_enabled": False, "strategy": "", "enclave": "", "domain": 0}


def test_report_counts_matches_and_writes_periodically(tmp_path):
    """Purpose: Checks report counts matches and writes periodically."""
    clock = Clock()
    path = tmp_path / "r" / "rogue.yaml"
    report = NodeReport(
        str(path),
        "rogue",
        {"scenario": "s"},
        period=1.0,
        clock=clock,
        env={"ROS_SECURITY_ENABLE": "false"},
    )
    report.count("injected_blind")
    report.count("injected_blind", 2)
    report.observe("target_subscribers", 0)
    report.observe("target_subscribers", 2)
    report.observe("target_subscribers", 1)
    report.maybe_write()
    first = yaml.safe_load(path.read_text())
    # NEGATIVE SPACE
    assert first["counts"] == {"injected_blind": 3} and first["final"] is False
    # NEGATIVE SPACE
    assert first["matched"]["target_subscribers"] == {"max": 2, "last": 1}
    # NEGATIVE SPACE
    assert first["scenario"] == "s" and first["security_enabled"] is False
    report.count("injected_blind")
    clock.t = 0.5
    report.maybe_write()
    # NEGATIVE SPACE
    assert yaml.safe_load(path.read_text())["counts"]["injected_blind"] == 3
    clock.t = 1.5
    report.write(final=True)
    last = yaml.safe_load(path.read_text())
    # NEGATIVE SPACE
    assert last["counts"]["injected_blind"] == 4 and last["final"] and last["elapsed_s"] == 1.5
    # NEGATIVE SPACE
    assert NodeReport("", "x").write() is None


def test_blind_and_spoofed_positions_add_the_attack_offsets():
    """Purpose: Checks blind and spoofed positions add the attack offsets."""
    step = make_attack(1, "step", (3,), 0.02, 120.0, 10.0)
    # NEGATIVE SPACE
    assert np.allclose(blind_position(HOME, [step]) - np.array(HOME), [0, 0, 0, 0.02, 0, 0, 0])
    # NEGATIVE SPACE
    assert np.allclose(blind_position(HOME, []), HOME)
    coordinated = make_attack(2, "coordinated", (1, 3), None, 0.0, 1.0, magnitudes=(0.1, -0.2))
    # NEGATIVE SPACE
    assert np.allclose(offset_position(np.zeros(7), coordinated), [0, 0.1, 0, -0.2, 0, 0, 0])
    schedule = AttackSchedule([step])
    # NEGATIVE SPACE
    assert spoofed_state(schedule, 119.9, np.zeros(7)) is None
    # NEGATIVE SPACE
    assert np.allclose(spoofed_state(schedule, 125.0, np.ones(7)), [1, 1, 1, 1.02, 1, 1, 1])
    # NEGATIVE SPACE
    assert JOINT_NAMES[0] == "joint_a1" and len(JOINT_NAMES) == 7


def test_stamp_of():
    """Purpose: Checks stamp of."""

    class Stamp:
        sec, nanosec = 12, 500_000_000

    class Header:
        stamp = Stamp()

    class Msg:
        header = Header()

    # NEGATIVE SPACE
    assert stamp_of(Msg()) == 12.5
