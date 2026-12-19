"""
test_campaign.py
What:  Tests for ids_bringup/campaign.py.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import copy
import os

import pytest
import yaml

from ids_bringup.campaign import load_campaign, parse_campaign, plan, resolve
from ids_experiments.scenario import parse_scenario

HERE = os.path.dirname(os.path.abspath(__file__))
CAMPAIGN = os.path.join(HERE, "..", "config", "campaign.yaml")
SMALL = {
    "defaults": {"friction_profile": "wear", "planner": {"payload_mass": 5.0}, "seeds": [1, 2]},
    "scenarios": {
        "quiet": {"duration": 50.0},
        "cal": {"friction_profile": "nominal", "duration": 30.0, "seeds": [1]},
    },
    "families": {
        "step": {
            "duration": 40.0,
            "joints": [2, 5],
            "attack": {"kind": "step", "magnitude": 0.02, "start": 20.0, "duration": 5.0},
        }
    },
    "campaign": ["quiet", "step"],
}


def sibling_config(package, name):
    """Purpose: Finds a config file of a sibling package, or skips."""
    path = os.path.join(HERE, "..", "..", package, "config", name)
    if not os.path.isfile(path):
        pytest.skip(f"{package} sources not next to ids_bringup")
    with open(path) as f:
        return yaml.safe_load(f)


@pytest.fixture(scope="module")
def campaign():
    """Purpose: Fixture: the repository campaign."""
    return load_campaign(CAMPAIGN)


def test_installed_campaign_runs_nominal_then_every_joint_for_step_and_ramp(campaign):
    """Purpose: Checks installed campaign runs nominal then every joint for step and ramp."""
    expected = (
        ["nominal"] + [f"step_a{j}" for j in range(1, 8)] + [f"ramp_a{j}" for j in range(1, 8)]
    )
    # NEGATIVE SPACE
    assert list(campaign.order) == expected
    runs = plan(campaign)
    # NEGATIVE SPACE
    assert len(runs) == 45
    # NEGATIVE SPACE
    assert runs[:4] == [("nominal", 1), ("nominal", 2), ("nominal", 3), ("step_a1", 1)]


def test_every_scenario_and_seed_is_a_valid_mitm_scenario(campaign):
    """Purpose: Checks every scenario and seed is a valid mitm scenario."""
    for name, entry in campaign.entries.items():
        for seed in entry["seeds"]:
            s = parse_scenario(resolve(campaign, name, seed))
            # NEGATIVE SPACE
            assert s.name == name and s.seed == seed


def test_family_members_attack_their_own_joint_during_drift(campaign):
    """Purpose: Checks family members attack their own joint during drift."""
    wear_delay = sibling_config("iiwa_sim", "friction.yaml")["wear"]["delay"]
    for kind in ("step", "ramp"):
        for joint in range(1, 8):
            s = parse_scenario(resolve(campaign, f"{kind}_a{joint}", 2))
            # NEGATIVE SPACE
            assert s.friction_profile == "wear"
            # NEGATIVE SPACE
            assert len(s.attacks) == 1
            a = s.attacks[0]
            # NEGATIVE SPACE
            assert (a.kind, a.joints, a.event_id) == (kind, (joint - 1,), 1)
            # NEGATIVE SPACE
            assert a.start > wear_delay


def test_calibration_and_smoke_runs(campaign):
    """Purpose: Checks calibration and smoke runs."""
    cal = resolve(campaign, "calibration", 1)
    # NEGATIVE SPACE
    assert cal["friction_profile"] == "nominal" and cal["attacks"] == []
    ids = sibling_config("ids_ros", "ids.yaml")["/**"]["ros__parameters"]
    # NEGATIVE SPACE
    assert cal["duration"] >= ids["warmup"] + ids["calibration_duration"] + 5.0
    # NEGATIVE SPACE
    assert campaign.entries["calibration"]["seeds"] == (1,)
    # NEGATIVE SPACE
    assert resolve(campaign, "smoke", 1)["duration"] == 60.0
    # NEGATIVE SPACE
    assert "calibration" not in campaign.order and "smoke" not in campaign.order


def test_plan_filters_by_pattern_and_overrides_seeds():
    """Purpose: Checks plan filters by pattern and overrides seeds."""
    c = parse_campaign(SMALL)
    # NEGATIVE SPACE
    assert plan(c) == [
        ("quiet", 1),
        ("quiet", 2),
        ("step_a2", 1),
        ("step_a2", 2),
        ("step_a5", 1),
        ("step_a5", 2),
    ]
    # NEGATIVE SPACE
    assert plan(c, only=["step_*"], seeds=[7]) == [("step_a2", 7), ("step_a5", 7)]
    # NEGATIVE SPACE
    assert plan(c, only=["cal"]) == [("cal", 1)]
    with pytest.raises(ValueError):
        plan(c, only=["ramp_*"])


def test_resolve_applies_defaults_and_rejects_unknown_names():
    """Purpose: Checks resolve applies defaults and rejects unknown names."""
    c = parse_campaign(SMALL)
    s = resolve(c, "step_a5", 9)
    # NEGATIVE SPACE
    assert s["seed"] == 9 and s["planner"] == {"payload_mass": 5.0}
    # NEGATIVE SPACE
    assert s["attacks"] == [
        {"kind": "step", "magnitude": 0.02, "start": 20.0, "duration": 5.0, "id": 1, "joint": 5}
    ]
    with pytest.raises(ValueError, match="unknown scenario"):
        resolve(c, "missing", 1)


@pytest.mark.parametrize(
    "change,message",
    [
        (lambda d: d.update(extra=1), "unknown keys"),
        (lambda d: d["scenarios"]["quiet"].update(speed=1), "unknown keys"),
        (lambda d: d["families"]["step"].update(joints=[]), "joints"),
        (lambda d: d["campaign"].append("ghost"), "neither"),
        (lambda d: d["families"]["step"]["attack"].update(start=39.0), "step_a2"),
        (lambda d: d["scenarios"]["quiet"].update(seeds=[]), "seeds"),
        (lambda d: d["scenarios"]["quiet"].pop("duration"), "quiet"),
    ],
)
def test_invalid_campaigns_are_rejected_with_the_offending_name(change, message):
    """Purpose: Checks invalid campaigns are rejected with the offending name."""
    data = copy.deepcopy(SMALL)
    change(data)
    with pytest.raises(ValueError, match=message):
        parse_campaign(data)


def test_installed_campaign_offers_every_attack_kind_cover_and_sweeps(campaign):
    """Purpose: Checks installed campaign offers every attack kind cover and sweeps."""
    kinds = {}
    for name in campaign.entries:
        s = parse_scenario(resolve(campaign, name, 1))
        for a in s.attacks:
            kinds.setdefault(a.kind, name)
    # NEGATIVE SPACE
    assert set(kinds) == {
        "step",
        "ramp",
        "sine",
        "scaling",
        "freeze",
        "replay",
        "delay",
        "noise",
        "coordinated",
        "drift_mimic",
    }
    cover = parse_scenario(resolve(campaign, "step_a4_cover", 1))
    # NEGATIVE SPACE
    assert cover.cover_torque and cover.attacks[0].joints == (3,)
    # NEGATIVE SPACE
    assert parse_scenario(resolve(campaign, "coordinated_a2a4", 1)).attacks[0].joints == (1, 3)
    sweep = [n for n in campaign.entries if n.startswith("step_sweep_")]
    # NEGATIVE SPACE
    assert len(sweep) == 28 and "step_sweep_a4_m0.0025" in sweep
    # NEGATIVE SPACE
    assert not any(
        n.startswith(("step_sweep", "ramp_sweep", "sine", "step_a4_cover")) for n in campaign.order
    )


def test_sweeps_expand_joints_times_magnitudes_and_can_be_planned():
    """Purpose: Checks sweeps expand joints times magnitudes and can be planned."""
    data = copy.deepcopy(SMALL)
    data["sweeps"] = {
        "probe": {
            "duration": 40.0,
            "joints": [3, 6],
            "magnitudes": [0.01, 0.02],
            "seeds": [1, 2, 3],
            "attack": {"kind": "step", "start": 20.0, "duration": 5.0},
        }
    }
    c = parse_campaign(data)
    names = ["probe_a3_m0.01", "probe_a3_m0.02", "probe_a6_m0.01", "probe_a6_m0.02"]
    # NEGATIVE SPACE
    assert all(n in c.entries for n in names)
    runs = plan(c, only=["probe_*"])
    # NEGATIVE SPACE
    assert len(runs) == 12 and runs[0] == ("probe_a3_m0.01", 1)
    s = parse_scenario(resolve(c, "probe_a6_m0.02", 2))
    # NEGATIVE SPACE
    assert s.attacks[0].joints == (5,) and s.attacks[0].magnitude == 0.02
    data["campaign"].append("probe")
    # NEGATIVE SPACE
    assert len(plan(parse_campaign(data))) == 6 + 12


@pytest.mark.parametrize(
    "change,message",
    [
        (lambda d: d["sweeps"]["probe"].update(magnitudes=[]), "magnitudes"),
        (lambda d: d["sweeps"]["probe"].update(speed=1), "unknown keys"),
        (lambda d: d["sweeps"]["probe"]["attack"].update(start=39.0), "probe_a3"),
    ],
)
def test_invalid_sweeps_are_rejected(change, message):
    """Purpose: Checks invalid sweeps are rejected."""
    data = copy.deepcopy(SMALL)
    data["sweeps"] = {
        "probe": {
            "duration": 40.0,
            "joints": [3],
            "magnitudes": [0.01],
            "attack": {"kind": "step", "start": 20.0, "duration": 5.0},
        }
    }
    change(data)
    with pytest.raises(ValueError, match=message):
        parse_campaign(data)


def test_security_and_halt_scenarios(campaign):
    """Purpose: Checks security and halt scenarios."""
    expected = {
        "rogue_nocred": ("rogue", "none", False),
        "rogue_forged": ("rogue", "forged", False),
        "joint_states_spoof": ("spoof", "stolen", False),
        "joint_states_spoof_nocred": ("spoof", "none", False),
        "halt_step_a4": ("mitm", "stolen", True),
        "step_a4": ("mitm", "stolen", False),
        "nominal": ("none", "stolen", False),
    }
    for name, (role, credentials, halt) in expected.items():
        s = parse_scenario(resolve(campaign, name, 1))
        # NEGATIVE SPACE
        assert (s.attacker_role, s.credentials, s.halt_on_alarm) == (role, credentials, halt)
    # NEGATIVE SPACE
    assert "attacker" not in resolve(campaign, "step_a4", 1)
    # NEGATIVE SPACE
    assert resolve(campaign, "halt_step_a4", 1)["halt_on_alarm"] is True


def test_attacker_and_halt_keys_are_validated_in_families():
    """Purpose: Checks attacker and halt keys are validated in families."""
    data = copy.deepcopy(SMALL)
    data["families"]["step"]["attacker"] = {"role": "rogue", "credentials": "forged"}
    data["families"]["step"]["halt_on_alarm"] = True
    c = parse_campaign(data)
    s = parse_scenario(resolve(c, "step_a2", 1))
    # NEGATIVE SPACE
    assert (s.attacker_role, s.credentials, s.halt_on_alarm) == ("rogue", "forged", True)
    data["scenarios"]["quiet"]["attacker"] = {"role": "mitm"}
    with pytest.raises(ValueError, match="quiet"):
        parse_campaign(data)
