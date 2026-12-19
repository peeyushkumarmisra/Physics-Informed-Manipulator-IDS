"""
test_keystore.py
What:  Tests for ids_security/keystore.py.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import datetime
import os
import shutil
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from ids_security import check_keystore, make_keystore
from ids_security.checks import check_enclave, find_enclaves, signed_content
from ids_security.keystore import build_keystore, enclave_dir, load_cert, signed_by
from ids_security.policy import default_policy_path, load_policy

OPENSSL = shutil.which("openssl") is not None


@pytest.fixture(scope="module")
def policy():
    """Purpose: Fixture: the default policy."""
    return load_policy(default_policy_path())


@pytest.fixture(scope="module")
def keystore(tmp_path_factory, policy):
    """Purpose: Fixture: a keystore built from the default policy."""
    out = str(tmp_path_factory.mktemp("ks"))
    manifest = build_keystore(policy, out)
    return out, manifest


def failures(findings):
    """Purpose: Lists the failed check findings."""
    return [f.text for f in findings if not f.ok]


def test_legitimate_enclaves_pass_the_checker(keystore):
    """Purpose: Checks legitimate enclaves pass the checker."""
    out, _ = keystore
    # NEGATIVE SPACE
    assert find_enclaves(out) == ["/cell/probe", "/cell/robot", "/monitor/ids"]
    for enclave, domain in (
        ("/cell/robot", 10),
        ("/cell/robot", 20),
        ("/cell/robot", 30),
        ("/cell/probe", 30),
        ("/monitor/ids", 20),
    ):
        # NEGATIVE SPACE
        assert failures(check_enclave(out, enclave, domain)) == []


def test_the_ids_enclave_is_not_granted_the_cell_domain(keystore):
    """Purpose: Checks the ids enclave is not granted the cell domain."""
    out, _ = keystore
    bad = failures(check_enclave(out, "/monitor/ids", 10))
    # NEGATIVE SPACE
    assert len(bad) == 1 and "permissions cover domain 10" in bad[0]


def test_loot_holds_a_stolen_and_a_forged_identity(keystore):
    """Purpose: Checks loot holds a stolen and a forged identity."""
    out, manifest = keystore
    loot = os.path.join(out, "loot")
    ca = load_cert(os.path.join(out, "public", "ca.cert.pem"))
    implant = load_cert(os.path.join(enclave_dir(loot, "/attacker/implant"), "cert.pem"))
    forged = load_cert(os.path.join(enclave_dir(loot, "/attacker/forged"), "cert.pem"))
    # NEGATIVE SPACE
    assert signed_by(implant, ca)
    # NEGATIVE SPACE
    assert not signed_by(forged, ca)
    # NEGATIVE SPACE
    assert failures(check_enclave(loot, "/attacker/implant", 10)) == []
    # NEGATIVE SPACE
    assert failures(check_enclave(loot, "/attacker/forged", 10)) == []
    # NEGATIVE SPACE
    assert not os.path.exists(os.path.join(loot, "private"))
    # NEGATIVE SPACE
    assert {e["path"]: e["ca"] for e in manifest["enclaves"]}["/attacker/forged"] == "forged"


def test_legitimate_containers_never_see_the_private_ca(keystore):
    """Purpose: Checks legitimate containers never see the private ca."""
    out, _ = keystore
    for enclave in ("/cell/robot", "/cell/probe", "/monitor/ids"):
        files = sorted(os.listdir(enclave_dir(out, enclave)))
        # NEGATIVE SPACE
        assert files == sorted(
            [
                "cert.pem",
                "key.pem",
                "identity_ca.cert.pem",
                "permissions_ca.cert.pem",
                "governance.p7s",
                "permissions.xml",
                "permissions.p7s",
            ]
        )


def test_signed_permissions_match_the_xml_and_order_the_rules_for_cyclone(keystore):
    """Purpose: Checks signed permissions match the xml and order the rules for cyclone."""
    out, _ = keystore
    d = enclave_dir(out, "/cell/robot")
    with open(os.path.join(d, "permissions.p7s"), "rb") as f:
        content = signed_content(f.read())
    with open(os.path.join(d, "permissions.xml"), "rb") as f:
        # NEGATIVE SPACE
        assert content == f.read()
    grant = ET.fromstring(content).find("permissions/grant")
    ordered = [
        (
            child.tag,
            [int(i.text) for i in child.iterfind("domains/id")],
            child.find("publish") is not None,
            child.find("subscribe") is not None,
        )
        for child in grant
        if child.tag.endswith("_rule")
    ]
    # NEGATIVE SPACE
    assert ordered[:3] == [
        ("allow_rule", [10], False, True),
        ("deny_rule", [10], True, False),
        ("allow_rule", [10], True, False),
    ]
    # NEGATIVE SPACE
    assert ordered[-1] == ("allow_rule", [10, 20, 30], True, True)
    denied = [t.text for t in grant.find("deny_rule").iter("topic")]
    # NEGATIVE SPACE
    assert denied == ["rt/plc/reference", "rt/attack/truth"]
    # NEGATIVE SPACE
    assert grant.findtext("default") == "DENY"
    # NEGATIVE SPACE
    assert grant.findtext("subject_name") == "CN=/cell/robot"


def test_governance_refuses_strangers_and_encrypts(keystore):
    """Purpose: Checks governance refuses strangers and encrypts."""
    out, _ = keystore
    root = ET.parse(os.path.join(out, "enclaves", "governance.xml")).getroot()
    rule = root.find("domain_access_rules/domain_rule")
    # NEGATIVE SPACE
    assert [int(e.text) for e in rule.iterfind("domains/id")] == [10, 20, 30]
    # NEGATIVE SPACE
    assert rule.findtext("allow_unauthenticated_participants") == "false"
    # NEGATIVE SPACE
    assert rule.findtext("enable_join_access_control") == "true"
    # NEGATIVE SPACE
    assert rule.findtext("topic_access_rules/topic_rule/data_protection_kind") == "ENCRYPT"


def test_rerun_keeps_authority_and_keys_and_force_replaces_them(tmp_path, policy):
    """Purpose: Checks rerun keeps authority and keys and force replaces them."""
    out = str(tmp_path / "ks")
    first = build_keystore(policy, out)
    again = build_keystore(policy, out)
    # NEGATIVE SPACE
    assert again["authority"]["sha256"] == first["authority"]["sha256"]
    # NEGATIVE SPACE
    assert not again["authority"]["created"] and all(e["reused_key"] for e in again["enclaves"])
    fresh = build_keystore(policy, out, force=True)
    # NEGATIVE SPACE
    assert fresh["authority"]["sha256"] != first["authority"]["sha256"]
    # NEGATIVE SPACE
    assert not any(e["reused_key"] for e in fresh["enclaves"])


def test_enclaves_removed_from_the_policy_are_deleted(tmp_path, policy):
    """Purpose: Checks enclaves removed from the policy are deleted."""
    out = str(tmp_path / "ks")
    build_keystore(policy, out)
    smaller = policy.__class__(
        policy.common_name,
        policy.forged_common_name,
        policy.validity_days,
        policy.domains,
        policy.infrastructure,
        tuple(e for e in policy.enclaves if e.path != "/cell/probe"),
    )
    manifest = build_keystore(smaller, out)
    # NEGATIVE SPACE
    assert manifest["removed"] == ["/cell/probe"]
    # NEGATIVE SPACE
    assert not os.path.exists(enclave_dir(out, "/cell/probe"))


def test_checker_reports_missing_files_and_expired_certificates(tmp_path, policy):
    """Purpose: Checks checker reports missing files and expired certificates."""
    out = str(tmp_path / "ks")
    build_keystore(policy, out)
    later = datetime.datetime.now(datetime.timezone.utc) + datetime.timedelta(days=4000)
    # NEGATIVE SPACE
    assert any(
        "certificate valid now" in t
        for t in failures(check_enclave(out, "/cell/probe", 30, now=later))
    )
    os.remove(os.path.join(enclave_dir(out, "/cell/probe"), "key.pem"))
    bad = failures(check_enclave(out, "/cell/probe", 30))
    # NEGATIVE SPACE
    assert len(bad) == 1 and "key.pem" in bad[0]


def test_checker_rejects_an_identity_from_another_authority(tmp_path, policy):
    """Purpose: Checks checker rejects an identity from another authority."""
    out = str(tmp_path / "ks")
    build_keystore(policy, out)
    forged = enclave_dir(os.path.join(out, "loot"), "/attacker/forged")
    target = enclave_dir(out, "/cell/probe")
    for name in ("cert.pem", "key.pem"):
        shutil.copy(os.path.join(forged, name), os.path.join(target, name))
    bad = failures(check_enclave(out, "/cell/probe", 30))
    # NEGATIVE SPACE
    assert any("CN=/cell/probe" in t for t in bad)
    # NEGATIVE SPACE
    assert any("signed by the identity CA" in t for t in bad)


@pytest.mark.skipif(not OPENSSL, reason="openssl not installed")
def test_checker_detects_tampered_permissions(tmp_path, policy):
    """Purpose: Checks checker detects tampered permissions."""
    out = str(tmp_path / "ks")
    build_keystore(policy, out)
    path = os.path.join(enclave_dir(out, "/cell/robot"), "permissions.p7s")
    with open(path, "rb") as f:
        data = f.read()
    with open(path, "wb") as f:
        f.write(data.replace(b"rt/plc/reference", b"rt/rob/reference", 1))
    bad = failures(check_enclave(out, "/cell/robot", 10))
    # NEGATIVE SPACE
    assert any("permissions.p7s signed" in t for t in bad)


def test_command_line_tools(tmp_path, capsys):
    """Purpose: Checks command line tools."""
    out = str(tmp_path / "ks")
    # NEGATIVE SPACE
    assert make_keystore.main(["--out", out]) == 0
    # NEGATIVE SPACE
    assert "keystore written" in capsys.readouterr().out
    env = {
        "ROS_SECURITY_KEYSTORE": out,
        "ROS_SECURITY_ENCLAVE_OVERRIDE": "/cell/robot",
        "ROS_DOMAIN_ID": "20",
        "ROS_SECURITY_ENABLE": "true",
        "ROS_SECURITY_STRATEGY": "Enforce",
    }
    # NEGATIVE SPACE
    assert check_keystore.main([], env) == 0
    # NEGATIVE SPACE
    assert "PASS /cell/robot" in capsys.readouterr().out
    env["ROS_SECURITY_ENCLAVE_OVERRIDE"] = "/monitor/ids"
    env["ROS_DOMAIN_ID"] = "10"
    # NEGATIVE SPACE
    assert check_keystore.main([], env) == 1
    # NEGATIVE SPACE
    assert check_keystore.main(["--all", "--domain", "10"], env) == 1
    # NEGATIVE SPACE
    assert check_keystore.main(["--keystore", str(tmp_path / "none")], {}) == 1
