"""
scenario.py
What:  Reads and validates a scenario file (attacks, attacker role and credentials, friction
       profile, planner settings, Modbus attacks), so a bad scenario fails before any container
       starts.
Core:  parse_scenario, _number, _joints, _attack, _modbus_attack, _attacker
Shell: load_scenario
"""

from dataclasses import dataclass, field
import math

import yaml

from ids_attacks.library import make_attack
from testbed_params import load

PAYLOAD = load("common", "payload")
ROBOT = load("common", "robot")

FRICTION_PROFILES = ("none", "nominal", "wear", "thesis")
PLANNER_DEFAULTS = {"cycles": 0, "payload_mass": PAYLOAD.mass_kg}
SCENARIO_KEYS = {
    "name",
    "seed",
    "friction_profile",
    "duration",
    "planner",
    "attacks",
    "cover_torque",
    "attacker",
    "halt_on_alarm",
    "modbus_attacks",
}
ROLES = ("none", "mitm", "rogue", "spoof")
CREDENTIALS = ("stolen", "none", "forged")
ATTACKER_KEYS = {"role", "credentials"}
ATTACK_KEYS = {
    "id",
    "kind",
    "joint",
    "joints",
    "magnitude",
    "magnitudes",
    "start",
    "duration",
    "frequency",
    "lag",
}
MODBUS_KINDS = ("payload_poison", "modbus_freeze", "modbus_replay")
MODBUS_ATTACK_KEYS = {"id", "kind", "start", "duration", "value", "period"}


# TYPED
@dataclass(frozen=True)
class Scenario:
    """One validated scenario."""

    name: str
    seed: int
    friction_profile: str
    duration: float
    planner: dict = field(default_factory=dict)
    attacks: tuple = ()
    cover_torque: bool = False
    attacker_role: str = "none"
    credentials: str = "stolen"
    halt_on_alarm: bool = False
    modbus_attacks: tuple = ()


def _number(value, what):
    """
    Purpose:    Accepts only finite numbers.
    Input:      value any; what str, field name for the error.
    Output:     float.
    Complexity: O(1).
    Hazards:    ValueError for bools, non-numbers, NaN and infinity.
    """
    # CONTRACT
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{what} must be a finite number")
    return float(value)


def _joints(a, i):
    """
    Purpose:    Reads `joint` or `joints` (1-based in the file) and converts them to 0-based
                numbers.
    Input:      a dict, one attack; i int, its index for errors.
    Output:     tuple of int.
    Complexity: O(joints).
    Hazards:    ValueError when both keys are given or a joint is outside 1..7.
    """
    # CONTRACT
    if "joint" in a and "joints" in a:
        raise ValueError(f"attack {i}: give joint or joints, not both")
    joints = a.get("joints", [a.get("joint")] if "joint" in a else None)
    if (
        not isinstance(joints, list)
        or not joints
        or any(
            isinstance(j, bool) or not isinstance(j, int) or not 1 <= j <= ROBOT.dof
            for j in joints
        )
    ):
        raise ValueError(f"attack {i}: joint(s) must be integers from 1 to 7")
    return tuple(j - 1 for j in joints)


def _attack(a, i, seed, duration):
    """
    Purpose:    Validates one attack entry and builds its Attack.
    Input:      a dict; i int; seed int; duration float s, scenario length.
    Output:     Attack.
    Complexity: O(joints).
    Hazards:    ValueError on unknown keys, a missing magnitude (except freeze, replay, delay) or
                an attack outside the scenario.
    """
    # CONTRACT
    if not isinstance(a, dict):
        raise ValueError(f"attack {i} must be a mapping")
    unknown = set(a) - ATTACK_KEYS
    if unknown:
        raise ValueError(f"unknown keys in attack {i}: {sorted(unknown)}")
    magnitudes = a.get("magnitudes") or ()
    if not isinstance(magnitudes, (list, tuple)):
        raise ValueError(f"attack {i}: magnitudes must be a list")
    magnitude = a.get("magnitude")
    if magnitude is None and not magnitudes:
        if a.get("kind") not in ("freeze", "replay", "delay"):
            raise ValueError(f"attack {i}: magnitude is required")
        magnitude = 0.0
    joints = _joints(a, i)
    try:
        attack = make_attack(
            a.get("id", i + 1),
            a.get("kind"),
            joints,
            magnitude,
            a.get("start"),
            a.get("duration"),
            a.get("frequency", 0.0),
            a.get("lag", 0.0),
            tuple(magnitudes),
            seed,
        )
    except (TypeError, ValueError) as e:
        raise ValueError(f"attack {i}: {e}") from None
    if attack.end > duration:
        raise ValueError(f"attack {i} must lie inside the scenario duration")
    return attack


def _modbus_attack(a, i, duration):
    """
    Purpose:    Validates one Modbus attack entry.
    Input:      a dict; i int; duration float s.
    Output:     dict with id, kind, start, duration and value or period.
    Complexity: O(1).
    Hazards:    ValueError on unknown keys or kinds, or an attack outside the scenario.
    """
    # CONTRACT
    if not isinstance(a, dict):
        raise ValueError(f"modbus_attack {i} must be a mapping")
    unknown = set(a) - MODBUS_ATTACK_KEYS
    if unknown:
        raise ValueError(f"unknown keys in modbus_attack {i}: {sorted(unknown)}")
    kind = a.get("kind")
    if kind not in MODBUS_KINDS:
        raise ValueError(f"modbus_attack {i}: kind must be one of {MODBUS_KINDS}")
    start = _number(a.get("start", 0.0), "start")
    length = _number(a.get("duration"), "duration")
    if start < 0.0 or length <= 0.0 or start + length > duration:
        raise ValueError(f"modbus_attack {i} must lie inside the scenario duration")
    spec = {"id": a.get("id", i + 1), "kind": kind, "start": start, "duration": length}
    if kind == "payload_poison":
        spec["value"] = int(a.get("value", 0))
    if kind == "modbus_replay":
        spec["period"] = _number(a.get("period", 1.0), "period")
    return spec


def _attacker(data, has_attacks, cover):
    """
    Purpose:    Validates the attacker role and credentials against the attacks given.
    Input:      data dict, the scenario; has_attacks bool; cover bool, cover_torque.
    Output:     (role str, credentials str).
    Complexity: O(1).
    Hazards:    ValueError when the role and attacks do not fit together, or cover_torque is set
                without the mitm role.
    """
    spec = data.get("attacker")
    if spec is None:
        spec = {}
    if not isinstance(spec, dict):
        raise ValueError("attacker must be a mapping with role and credentials")
    unknown = set(spec) - ATTACKER_KEYS
    if unknown:
        raise ValueError(f"unknown attacker keys: {sorted(unknown)}")
    role = spec.get("role", "mitm" if has_attacks else "none")
    if role not in ROLES:
        raise ValueError(f"attacker.role must be one of {ROLES}")
    credentials = spec.get("credentials", "none" if role == "rogue" else "stolen")
    if credentials not in CREDENTIALS:
        raise ValueError(f"attacker.credentials must be one of {CREDENTIALS}")
    if role == "none" and has_attacks:
        raise ValueError("attacks need an attacker role other than none")
    if role != "none" and not has_attacks:
        raise ValueError(f"attacker role {role} needs at least one attack")
    if cover and role != "mitm":
        raise ValueError("cover_torque needs the mitm role")
    return role, credentials


def parse_scenario(data):
    """
    Purpose:    Validates a parsed scenario mapping and builds the Scenario.
    Input:      data dict from YAML.
    Output:     Scenario.
    Complexity: O(n log n) in the number of attacks.
    Hazards:    ValueError naming the first problem found; overlapping attacks and repeated ids are
                rejected.
    """
    # CONTRACT
    if not isinstance(data, dict):
        raise ValueError("scenario must be a mapping")
    unknown = set(data) - SCENARIO_KEYS
    if unknown:
        raise ValueError(f"unknown scenario keys: {sorted(unknown)}")
    name = data.get("name")
    if not isinstance(name, str) or not name:
        raise ValueError("name must be a non-empty string")
    seed = data.get("seed", 1)
    if isinstance(seed, bool) or not isinstance(seed, int) or seed < 0:
        raise ValueError("seed must be a non-negative integer")
    profile = data.get("friction_profile", "wear")
    if profile not in FRICTION_PROFILES:
        raise ValueError(f"friction_profile must be one of {FRICTION_PROFILES}")
    duration = _number(data.get("duration"), "duration")
    if duration <= 0.0:
        raise ValueError("duration must be positive")
    planner = dict(PLANNER_DEFAULTS)
    planner_data = data.get("planner") or {}
    unknown = set(planner_data) - set(PLANNER_DEFAULTS)
    if unknown:
        raise ValueError(f"unknown planner keys: {sorted(unknown)}")
    planner.update(planner_data)
    if (
        isinstance(planner["cycles"], bool)
        or not isinstance(planner["cycles"], int)
        or planner["cycles"] < 0
    ):
        raise ValueError("planner.cycles must be a non-negative integer")
    planner["payload_mass"] = _number(planner["payload_mass"], "planner.payload_mass")
    if planner["payload_mass"] <= 0.0:
        raise ValueError("planner.payload_mass must be positive")
    cover = data.get("cover_torque", False)
    if not isinstance(cover, bool):
        raise ValueError("cover_torque must be true or false")
    attacks = [_attack(a, i, seed, duration) for i, a in enumerate(data.get("attacks") or [])]
    attacks.sort(key=lambda x: x.start)
    for first, second in zip(attacks, attacks[1:]):
        if second.start < first.end:
            raise ValueError(f"attacks {first.event_id} and {second.event_id} overlap")
    if len({a.event_id for a in attacks}) != len(attacks):
        raise ValueError("attack ids must be unique")
    modbus_attacks = [
        _modbus_attack(a, i, duration) for i, a in enumerate(data.get("modbus_attacks") or [])
    ]
    role, credentials = _attacker(data, bool(attacks) or bool(modbus_attacks), cover)
    halt = data.get("halt_on_alarm", False)
    if not isinstance(halt, bool):
        raise ValueError("halt_on_alarm must be true or false")
    return Scenario(
        name,
        seed,
        profile,
        duration,
        planner,
        tuple(attacks),
        cover,
        role,
        credentials,
        halt,
        tuple(modbus_attacks),
    )


def load_scenario(path):
    """
    Purpose:    Reads and validates a scenario file.
    Input:      path str.
    Output:     Scenario.
    Complexity: O(file size).
    Hazards:    OSError for unreadable files, yaml.YAMLError for bad YAML, ValueError for bad
                content.
    """
    with open(path) as f:
        return parse_scenario(yaml.safe_load(f))
