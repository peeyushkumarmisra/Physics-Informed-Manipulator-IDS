"""
test_bag.py
What:  Tests for ids_evaluation/bag.py.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import json
import os

import numpy as np
import pytest
import yaml

from conftest import START
from ids_evaluation import bag, layout


def test_read_limits(tmp_path):
    """Purpose: Checks read limits."""
    with open(tmp_path / "ids_v2.yaml", "w") as f:
        yaml.safe_dump({"limit": 2.5, "slow_limit": 1.5}, f)
    limits = bag.read_limits(str(tmp_path))
    # NEGATIVE SPACE
    assert limits["v2"] == (2.5, 1.5)
    # NEGATIVE SPACE
    assert all(np.isnan(limits["thesis"]))
    # NEGATIVE SPACE
    assert all(np.isnan(bag.read_limits(None)["v2"]))


def test_save_and_load_round_trip(tmp_path, make_export):
    """Purpose: Checks save and load round trip."""
    export = make_export(events=[(1, "step", (3,), 0.02, 30.0, 40.0)])
    path = str(tmp_path / "export.npz")
    bag.save_export(path, export)
    back = bag.load_export(path)
    # NEGATIVE SPACE
    assert str(back["run"]) == "run_s1"
    # NEGATIVE SPACE
    assert back["attack"].shape == (2, layout.ATTACK_COLUMNS)
    # NEGATIVE SPACE
    assert np.allclose(back["v2"], export["v2"])


def _legacy(tmp_path):
    """Purpose: Writes a v1.2-style multi-run export for the legacy tests."""
    t = START + np.arange(0.0, 20.0, 0.01)
    flat = {}
    for run, attack in (
        ("nominal_s1", np.zeros((0, 2))),
        ("step_a4_s1", np.array([[START + 10.0, 1.0], [START + 15.0, 0.0]])),
    ):
        flat[f"{run}__start"] = np.array(START)
        flat[f"{run}__measurement"] = np.zeros((len(t), layout.MEASUREMENT_COLUMNS))
        flat[f"{run}__reference"] = np.zeros((len(t), layout.REFERENCE_COLUMNS))
        flat[f"{run}__gripper"] = np.zeros((0, 2))
        flat[f"{run}__attack"] = attack
        flat[f"{run}__v2_t"] = t
        flat[f"{run}__v2"] = np.zeros((len(t), layout.STATUS_COLUMNS - 1))
        flat[f"{run}__thesis_t"] = t
        flat[f"{run}__thesis"] = np.zeros((len(t), layout.STATUS_COLUMNS - 1))
    path = str(tmp_path / "runs_export.npz")
    np.savez(path, **flat)
    return path


def test_split_legacy_export_converts_attack(tmp_path):
    """Purpose: Checks split legacy export converts attack."""
    path = _legacy(tmp_path)
    scenarios = {
        "step_a4_s1": {
            "attacks": [
                {"kind": "step", "joint": 4, "magnitude": 0.02, "start": 10.0, "duration": 5.0}
            ]
        }
    }
    runs = bag.split_legacy_export(path, scenarios)
    # NEGATIVE SPACE
    assert set(runs) == {"nominal_s1", "step_a4_s1"}
    a = runs["step_a4_s1"]["attack"]
    # NEGATIVE SPACE
    assert a.shape == (2, layout.ATTACK_COLUMNS)
    # NEGATIVE SPACE
    assert list(a[0]) == [START + 10.0, 1.0, 1, 8, 0.02, 0.0]
    # NEGATIVE SPACE
    assert a[1, 1] == 0.0
    # NEGATIVE SPACE
    assert runs["nominal_s1"]["attack"].shape == (0, layout.ATTACK_COLUMNS)
    # NEGATIVE SPACE
    assert runs["step_a4_s1"]["v2"].shape[1] == layout.STATUS_COLUMNS
    # NEGATIVE SPACE
    assert json.loads(str(runs["step_a4_s1"]["scenario"]))["attacks"][0]["joint"] == 4
    with pytest.raises(ValueError):
        bag.load_export(path)


def test_legacy_attack_without_scenario_is_unknown(tmp_path):
    """Purpose: Checks legacy attack without scenario is unknown."""
    runs = bag.split_legacy_export(_legacy(tmp_path))
    a = runs["step_a4_s1"]["attack"]
    # NEGATIVE SPACE
    assert a[0, 3] == 0 and a[0, 5] == -1.0


def test_export_run_needs_summary(tmp_path):
    """Purpose: Checks export run needs summary."""
    os.makedirs(tmp_path / "bag")
    with pytest.raises(ValueError):
        bag.export_run(str(tmp_path))


SCENARIO = {
    "attacks": [{"id": 1, "kind": "step", "joint": 4, "start": 120.0, "duration": 10.0}],
    "modbus_attacks": [{"kind": "payload_poison", "start": 1.1, "duration": 5.0}],
}
REPORTED = {(1, "step"): (8, 0.02), (1, "payload_poison"): (0, 0.0)}


def _plc_run(seconds, offset=40.0):
    """Purpose: Builds the stamps and scan numbers of a PLC run that starts at a given time."""
    scans = np.arange(1, int(seconds * 100) + 1)
    return offset + (scans - 1) * 0.01, scans


def test_attack_times_come_from_the_plc_scans_on_simulation_time():
    """Purpose: Checks each attack starts and ends at the stamp of its first and last scan."""
    rows, missing = bag.scheduled_attacks(SCENARIO, REPORTED, *_plc_run(180.0))
    # NEGATIVE SPACE
    assert missing == []
    # NEGATIVE SPACE
    assert np.allclose([r[0] for r in rows], [41.1, 46.1, 160.0, 170.0], atol=1e-6)
    # NEGATIVE SPACE
    assert rows[2][1:] == [1.0, 1, 8, 0.02, layout.kind_index("step")]
    # NEGATIVE SPACE
    assert [r[1] for r in rows] == [1.0, 0.0, 1.0, 0.0]


def test_attack_times_follow_a_simulation_slower_than_the_plc():
    """Purpose: Checks the time is the stamp of the scan, not the scenario time plus the start."""
    stamps, scans = _plc_run(180.0)
    rows, _ = bag.scheduled_attacks(SCENARIO, REPORTED, 40.0 + (stamps - 40.0) * 0.8, scans)
    # NEGATIVE SPACE
    assert np.allclose([r[0] for r in rows[2:]], [136.0, 144.0], atol=1e-6)


def test_attack_outside_or_missing_from_the_recording():
    """Purpose: Checks a cut run, an open attack and an attack that was never reported."""
    rows, missing = bag.scheduled_attacks(SCENARIO, REPORTED, *_plc_run(125.0))
    # NEGATIVE SPACE: the recording ends during the step, so it stays open.
    assert [r[1] for r in rows] == [1.0, 0.0, 1.0] and missing == []
    rows, missing = bag.scheduled_attacks(SCENARIO, REPORTED, *_plc_run(180.0), end=100.0)
    # NEGATIVE SPACE
    assert len(rows) == 2 and missing == []
    rows, missing = bag.scheduled_attacks(
        SCENARIO, {(1, "payload_poison"): (0, 0.0)}, *_plc_run(180.0)
    )
    # NEGATIVE SPACE
    assert len(rows) == 2 and missing == [(1, "step")]
