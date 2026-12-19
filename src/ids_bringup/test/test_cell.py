"""
test_cell.py
What:  Tests for ids_bringup/cell.py.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import datetime
import os

import pytest
import yaml

from ids_bringup import cell
from ids_bringup.campaign import load_campaign, resolve
from ids_experiments.scenario import parse_scenario

HERE = os.path.dirname(os.path.abspath(__file__))
CAMPAIGN = os.path.join(HERE, "..", "config", "campaign.yaml")
NOW = datetime.datetime(2026, 11, 21, 10, 0, 0)


@pytest.fixture(scope="module")
def campaign():
    """Purpose: Fixture: the repository campaign."""
    return load_campaign(CAMPAIGN)


def test_attacker_defaults_agree_with_the_scenario_parser(campaign):
    """Purpose: Checks attacker defaults agree with the scenario parser."""
    for name in campaign.entries:
        scenario = resolve(campaign, name, 1)
        parsed = parse_scenario(scenario)
        # NEGATIVE SPACE
        assert cell.attacker_of(scenario) == {
            "role": parsed.attacker_role,
            "credentials": parsed.credentials,
        }, name


def test_roles_carry_the_planner_settings_and_the_mirror_domain(campaign):
    """Purpose: Checks roles carry the planner settings and the mirror domain."""
    roles = cell.roles_for(resolve(campaign, "step_a4", 1))
    # NEGATIVE SPACE
    assert roles == {
        "plc": {"cycles": 0, "payload_mass": 5.0, "mirror_domain": 20},
        "attacker": {"role": "mitm", "credentials": "stolen"},
    }
    # NEGATIVE SPACE
    assert cell.roles_for(resolve(campaign, "nominal", 1), 21)["plc"]["mirror_domain"] == 21
    # NEGATIVE SPACE: the PLC is standalone, so only an on-path attacker needs a cell agent.
    assert cell.required_roles(resolve(campaign, "nominal", 1)) == []
    # NEGATIVE SPACE
    assert cell.required_roles(resolve(campaign, "rogue_nocred", 1)) == ["attacker"]


def test_wiring(campaign):
    """Purpose: Checks wiring."""
    w = cell.wiring(resolve(campaign, "step_a4_cover", 1))
    # NEGATIVE SPACE
    assert w == {
        "reference_topic": "/robot/reference",
        "measurement_topic": "/robot/measurement_raw",
        "halt_on_alarm": False,
    }
    # NEGATIVE SPACE
    assert cell.wiring(resolve(campaign, "nominal", 1), halt_on_alarm=True)["halt_on_alarm"]
    # NEGATIVE SPACE: the robot controller always follows the gateway's control-path reference.
    assert (
        cell.wiring(resolve(campaign, "joint_states_spoof", 1))["reference_topic"]
        == "/robot/reference"
    )


def test_run_file_life_cycle(tmp_path, campaign):
    """Purpose: Checks run file life cycle."""
    d = str(tmp_path / "cell")
    # NEGATIVE SPACE
    assert cell.read_run(d) is None and not cell.close_run(d)
    scenario = resolve(campaign, "step_a4", 1)
    data = cell.publish_run(d, "r1", scenario, cell.roles_for(scenario), NOW)
    # NEGATIVE SPACE
    assert data["written"] == "2026-11-21T10:00:00"
    run = cell.read_run(d)
    # NEGATIVE SPACE
    assert run["run_id"] == "r1" and run["state"] == "running"
    # NEGATIVE SPACE
    assert run["scenario"]["name"] == "step_a4"
    # NEGATIVE SPACE
    assert not cell.close_run(d, "other")
    # NEGATIVE SPACE
    assert cell.close_run(d, "r1")
    # NEGATIVE SPACE
    assert cell.read_run(d)["state"] == "finished"
    # NEGATIVE SPACE
    assert not cell.close_run(d)
    # NEGATIVE SPACE
    assert not os.path.exists(cell.run_path(d) + ".tmp")


@pytest.mark.parametrize(
    "text",
    ["", "just text", "run_id: 3\nstate: running\n", "run_id: r\nstate: paused\n", "{bad yaml"],
)
def test_unreadable_run_files_mean_no_run(tmp_path, text):
    """Purpose: Checks unreadable run files mean no run."""
    (tmp_path / "run.yaml").write_text(text)
    # NEGATIVE SPACE
    assert cell.read_run(str(tmp_path)) is None


def test_heartbeats_decide_which_agents_are_missing(tmp_path, campaign):
    """Purpose: Checks heartbeats decide which agents are missing."""
    d = str(tmp_path)
    attack = resolve(campaign, "step_a4", 1)
    # NEGATIVE SPACE: step_a4 is an on-path MitM, so it needs the attacker agent.
    assert cell.missing_agents(d, attack, now=1000.0) == ["attacker"]
    # NEGATIVE SPACE: a nominal run needs no cell agent at all.
    assert cell.missing_agents(d, resolve(campaign, "nominal", 1), now=1000.0) == []
    cell.write_heartbeat(d, "attacker", "r1", 43, now=998.0)
    # NEGATIVE SPACE: a fresh heartbeat clears it.
    assert cell.missing_agents(d, attack, now=1000.0) == []
    # NEGATIVE SPACE: a stale heartbeat counts as missing.
    assert cell.missing_agents(d, attack, now=1010.0) == ["attacker"]
    # NEGATIVE SPACE
    assert cell.agent_age(d, "attacker", now=1000.0) == pytest.approx(2.0)
    with open(cell.heartbeat_path(d, "attacker")) as f:
        # NEGATIVE SPACE
        assert yaml.safe_load(f) == {"role": "attacker", "pid": 43, "run_id": "r1", "time": 998.0}
    # NEGATIVE SPACE
    assert cell.report_dir(d, "r1") == os.path.join(d, "reports", "r1")
