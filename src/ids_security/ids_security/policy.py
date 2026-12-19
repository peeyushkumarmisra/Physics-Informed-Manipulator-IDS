"""
policy.py
What:  The cell's access-control policy (cell_policy.yaml): which enclave may publish or subscribe
       which topic on which DDS domain, and how that becomes ordered Cyclone DDS rules. In Cyclone
       the first matching rule decides, so each grant is written as allow-subscribe, deny-publish,
       allow-publish.
Core:  dds_topic, parse_policy, validate_enclave_path, rules, allowed, _strings, _mapping, _keys,
       _matches, _first_rule
Shell: default_policy_path, load_policy
"""

from dataclasses import dataclass
import fnmatch
import os
import re

import yaml
from testbed_params import load

PARAMS = load("ids_security", "policy")
DDS = load("common", "dds")

ACTIONS = ("publish", "subscribe")
STORES = ("keystore", "loot")
AUTHORITIES = ("cell", "forged")
DOMAIN_KEYS = {"publish", "subscribe", "deny_publish"}
ENCLAVE_KEYS = {"store", "ca", "domains"}
TOP_KEYS = {"authority", "domains", "infrastructure", "enclaves"}
AUTHORITY_KEYS = {"common_name", "forged_common_name", "validity_days"}
SEGMENT = re.compile(r"^[A-Za-z][A-Za-z0-9_]*$")


# TYPED
@dataclass(frozen=True)
class DomainGrant:
    """What one enclave may do on one DDS domain."""

    name: str
    domain_id: int
    publish: tuple = ()
    subscribe: tuple = ()
    deny_publish: tuple = ()


# TYPED
@dataclass(frozen=True)
class Enclave:
    """One SROS2 identity, the store it lives in and the authority that signs it."""

    path: str
    store: str
    ca: str
    grants: tuple

    @property
    def relative(self):
        """
        Purpose:    Gives the enclave path without its leading slash.
        Input:      None.
        Output:     str.
        Complexity: O(1).
        Hazards:    None.
        """
        return self.path.lstrip("/")

    def grant(self, domain_id):
        """
        Purpose:    Finds the enclave's grant for a domain.
        Input:      domain_id int.
        Output:     DomainGrant or None.
        Complexity: O(grants).
        Hazards:    None.
        """
        return next((g for g in self.grants if g.domain_id == domain_id), None)


# TYPED
@dataclass(frozen=True)
class Policy:
    """The whole validated policy."""

    common_name: str
    forged_common_name: str
    validity_days: int
    domains: dict
    infrastructure: dict
    enclaves: tuple

    @property
    def domain_ids(self):
        """
        Purpose:    Lists the policy's DDS domain ids.
        Input:      None.
        Output:     sorted tuple of int.
        Complexity: O(domains).
        Hazards:    None.
        """
        return tuple(sorted(set(self.domains.values())))

    def enclave(self, path):
        """
        Purpose:    Finds an enclave by path.
        Input:      path str.
        Output:     Enclave.
        Complexity: O(enclaves).
        Hazards:    KeyError for unknown paths.
        """
        for e in self.enclaves:
            if e.path == path:
                return e
        raise KeyError(f"no enclave {path} in the policy")

    def in_store(self, store):
        """
        Purpose:    Lists the enclaves kept in one store (keystore or loot).
        Input:      store str.
        Output:     tuple of Enclave.
        Complexity: O(enclaves).
        Hazards:    None.
        """
        return tuple(e for e in self.enclaves if e.store == store)


def dds_topic(name):
    """
    Purpose:    Converts a ROS topic name to its DDS name (rt prefix).
    Input:      name str.
    Output:     str.
    Complexity: O(len(name)).
    Hazards:    Relative names are returned unchanged.
    """
    return "rt" + name if name.startswith("/") else name


def _strings(value, what):
    """
    Purpose:    Accepts a list of non-empty strings or nothing.
    Input:      value any; what str.
    Output:     tuple of str.
    Complexity: O(n).
    Hazards:    ValueError otherwise.
    """
    if value is None:
        return ()
    if not isinstance(value, list) or any(not isinstance(v, str) or not v for v in value):
        raise ValueError(f"{what} must be a list of non-empty strings")
    return tuple(value)


def _mapping(value, what):
    """
    Purpose:    Accepts a mapping or nothing.
    Input:      value any; what str.
    Output:     dict.
    Complexity: O(1).
    Hazards:    ValueError for other types.
    """
    if value is None:
        return {}
    if not isinstance(value, dict):
        raise ValueError(f"{what} must be a mapping")
    return value


def _keys(value, allowed, what):
    """
    Purpose:    Rejects unknown keys.
    Input:      value dict; allowed set; what str.
    Output:     None.
    Complexity: O(keys).
    Hazards:    ValueError naming the unknown keys.
    """
    unknown = set(value) - allowed
    if unknown:
        raise ValueError(f"unknown keys in {what}: {sorted(unknown)}")


def validate_enclave_path(path):
    """
    Purpose:    Checks an enclave path is absolute and made of valid segments.
    Input:      path any.
    Output:     str, the path.
    Complexity: O(len(path)).
    Hazards:    ValueError for relative paths, the root, or segments that are not identifiers.
    """
    # CONTRACT
    if not isinstance(path, str) or not path.startswith("/") or path == "/":
        raise ValueError(f"enclave {path!r} must be an absolute path such as /cell/robot")
    for segment in path[1:].split("/"):
        if not SEGMENT.match(segment):
            raise ValueError(
                f"enclave {path}: segment {segment!r} must start with a letter "
                "and hold only letters, digits and underscores"
            )
    return path


def parse_policy(data):
    """
    Purpose:    Validates the policy mapping and builds the Policy.
    Input:      data dict from YAML.
    Output:     Policy.
    Complexity: O(enclaves^2 + rules).
    Hazards:    ValueError on unknown keys, domains outside 0..232 or repeated, unknown stores or
                authorities, forged identities outside the loot store, enclaves without grants, or
                nested enclaves.
    """
    data = _mapping(data, "policy")
    _keys(data, TOP_KEYS, "policy")
    authority = _mapping(data.get("authority"), "authority")
    _keys(authority, AUTHORITY_KEYS, "authority")
    common_name = authority.get("common_name", "thesis-cell-ca")
    forged = authority.get("forged_common_name", "rogue-ca")
    days = authority.get("validity_days", PARAMS.validity_days)
    if isinstance(days, bool) or not isinstance(days, int) or days <= 0:
        raise ValueError("authority.validity_days must be a positive integer")
    if not common_name or not forged or common_name == forged:
        raise ValueError("authority names must be set and differ")
    domains = _mapping(data.get("domains"), "domains")
    if not domains:
        raise ValueError("domains must name at least one DDS domain")
    for name, domain_id in domains.items():
        if (
            isinstance(domain_id, bool)
            or not isinstance(domain_id, int)
            or not 0 <= domain_id <= DDS.max_domain_id
        ):
            raise ValueError(f"domain {name} must be an integer from 0 to 232")
    if len(set(domains.values())) != len(domains):
        raise ValueError("domain ids must be unique")
    infra = _mapping(data.get("infrastructure"), "infrastructure")
    _keys(infra, set(ACTIONS), "infrastructure")
    infrastructure = {a: _strings(infra.get(a), f"infrastructure.{a}") for a in ACTIONS}
    enclaves = []
    for path, spec in _mapping(data.get("enclaves"), "enclaves").items():
        validate_enclave_path(path)
        spec = _mapping(spec, f"enclave {path}")
        _keys(spec, ENCLAVE_KEYS, f"enclave {path}")
        store = spec.get("store", "keystore")
        if store not in STORES:
            raise ValueError(f"enclave {path}: store must be one of {STORES}")
        ca = spec.get("ca", "cell")
        if ca not in AUTHORITIES:
            raise ValueError(f"enclave {path}: ca must be one of {AUTHORITIES}")
        if ca == "forged" and store != "loot":
            raise ValueError(f"enclave {path}: a forged identity belongs in the loot store")
        grants = []
        for name, rules in _mapping(spec.get("domains"), f"enclave {path}.domains").items():
            if name not in domains:
                raise ValueError(f"enclave {path}: unknown domain {name}")
            rules = _mapping(rules, f"enclave {path}.domains.{name}")
            _keys(rules, DOMAIN_KEYS, f"enclave {path}.domains.{name}")
            grants.append(
                DomainGrant(
                    name,
                    domains[name],
                    **{
                        k: _strings(rules.get(k), f"enclave {path}.domains.{name}.{k}")
                        for k in DOMAIN_KEYS
                    },
                )
            )
        if not grants:
            raise ValueError(f"enclave {path} must be granted at least one domain")
        enclaves.append(Enclave(path, store, ca, tuple(grants)))
    if not enclaves:
        raise ValueError("the policy must define at least one enclave")
    for a, b in ((x, y) for i, x in enumerate(enclaves) for y in enclaves[i + 1 :]):
        if a.path.startswith(b.path + "/") or b.path.startswith(a.path + "/"):
            raise ValueError(f"enclaves {a.path} and {b.path} are nested")
    return Policy(common_name, forged, days, dict(domains), infrastructure, tuple(enclaves))


def default_policy_path():
    """
    Purpose:    Finds cell_policy.yaml: installed share folder first, then the source tree.
    Input:      None.
    Output:     str path.
    Complexity: O(1).
    Hazards:    The source-tree path is returned even if it does not exist.
    """
    try:
        from ament_index_python.packages import get_package_share_directory

        path = os.path.join(
            get_package_share_directory("ids_security"), "config", "cell_policy.yaml"
        )
        if os.path.isfile(path):
            return path
    except Exception:
        pass
    return os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "cell_policy.yaml"
    )


def load_policy(path=None):
    """
    Purpose:    Reads and validates a policy file.
    Input:      path str or None for the default.
    Output:     Policy.
    Complexity: As parse_policy.
    Hazards:    OSError, yaml.YAMLError or ValueError.
    """
    with open(path or default_policy_path()) as f:
        return parse_policy(yaml.safe_load(f))


# TYPED
@dataclass(frozen=True)
class Rule:
    """One Cyclone DDS permissions rule."""

    kind: str
    domains: tuple
    publish: tuple = ()
    subscribe: tuple = ()


def rules(policy, enclave):
    """
    Purpose:    Orders an enclave's grants into Cyclone rules: per domain allow-subscribe,
                deny-publish, allow-publish, then the shared infrastructure topics.
    Input:      policy Policy; enclave Enclave.
    Output:     list of Rule, empty rules dropped.
    Complexity: O(grants).
    Hazards:    Order matters: Cyclone applies the first matching rule.
    """
    out = []
    for g in enclave.grants:
        out += [
            Rule("allow_rule", (g.domain_id,), subscribe=g.subscribe),
            Rule("deny_rule", (g.domain_id,), publish=g.deny_publish),
            Rule("allow_rule", (g.domain_id,), publish=g.publish),
        ]
    out.append(
        Rule(
            "allow_rule",
            tuple(sorted(g.domain_id for g in enclave.grants)),
            policy.infrastructure["publish"],
            policy.infrastructure["subscribe"],
        )
    )
    return [r for r in out if r.publish or r.subscribe]


def _matches(patterns, topic):
    """
    Purpose:    Tells whether a DDS topic matches any ROS topic pattern.
    Input:      patterns iterable of str; topic str, DDS name.
    Output:     bool.
    Complexity: O(patterns).
    Hazards:    None.
    """
    return any(fnmatch.fnmatchcase(topic, dds_topic(p)) for p in patterns)


def _first_rule(ordered, domain_id, name, actions):
    """
    Purpose:    Applies the first rule that matches a domain, topic and action set.
    Input:      ordered list of Rule; domain_id int; name str, DDS topic; actions tuple of str.
    Output:     bool, allowed or not; False when no rule matches (default deny).
    Complexity: O(rules * patterns).
    Hazards:    None.
    """
    for rule in ordered:
        if domain_id in rule.domains and _matches(
            sum((getattr(rule, a) for a in actions), ()), name
        ):
            return rule.kind == "allow_rule"
    return False


def allowed(policy, enclave, domain_id, action, topic):
    """
    Purpose:    Decides, as Cyclone would, whether an enclave may publish or subscribe a topic on a
                domain.
    Input:      policy Policy; enclave Enclave; domain_id int; action str; topic str, ROS name.
    Output:     bool.
    Complexity: O(rules * patterns).
    Hazards:    ValueError for unknown actions.
    """
    # CONTRACT
    if action not in ACTIONS:
        raise ValueError(f"action must be one of {ACTIONS}")
    ordered = rules(policy, enclave)
    name = dds_topic(topic)
    return _first_rule(ordered, domain_id, name, ACTIONS) and _first_rule(
        ordered, domain_id, name, (action,)
    )
