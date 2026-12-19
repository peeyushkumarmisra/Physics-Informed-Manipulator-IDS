"""
checks.py
What:  Checks one SROS2 enclave as Cyclone DDS will see it: files present, certificate subject,
       signer, validity and key, signed permissions and governance, the grant for this enclave and
       its domains.
Core:  signed_content, _domain_ids, _parse_time
Shell: verify_smime, find_enclaves, check_enclave
"""

from dataclasses import dataclass
import email
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET

from ids_security.keystore import (
    common_name,
    enclave_dir,
    load_cert,
    load_key,
    same_key,
    signed_by,
    TIME_FORMAT,
    utc_now,
    validity,
)

REQUIRED = (
    "identity_ca.cert.pem",
    "cert.pem",
    "key.pem",
    "permissions_ca.cert.pem",
    "governance.p7s",
    "permissions.p7s",
)


# TYPED
@dataclass(frozen=True)
class Finding:
    """One check result: passed or not, and what was checked."""

    ok: bool
    text: str


def signed_content(data):
    """
    Purpose:    Extracts the signed XML from an S/MIME multipart/signed document.
    Input:      data bytes, the .p7s file.
    Output:     bytes, the XML with LF line ends.
    Complexity: O(size).
    Hazards:    ValueError when the file is not multipart/signed.
    """
    message = email.message_from_bytes(data)
    if not message.is_multipart():
        raise ValueError("not an S/MIME multipart/signed document")
    body = message.get_payload(0).get_payload(decode=True)
    return body.replace(b"\r\n", b"\n")


def verify_smime(path, ca_path, openssl="openssl"):
    """
    Purpose:    Verifies an S/MIME signature against a CA with openssl.
    Input:      path str; ca_path str; openssl str, the executable.
    Output:     bool, or None when openssl is not installed.
    Complexity: One openssl process.
    Hazards:    None.
    """
    if shutil.which(openssl) is None:
        return None
    result = subprocess.run(
        [
            openssl,
            "smime",
            "-verify",
            "-purpose",
            "any",
            "-in",
            path,
            "-CAfile",
            ca_path,
            "-out",
            os.devnull,
        ],
        capture_output=True,
        text=True,
    )
    return result.returncode == 0


def _domain_ids(element, path):
    """
    Purpose:    Collects the DDS domain ids listed under an XML element.
    Input:      element ElementTree Element; path str, an ElementTree path.
    Output:     set of int.
    Complexity: O(elements).
    Hazards:    ValueError for non-integer ids.
    """
    return {int(e.text) for e in element.iterfind(path)}


def _parse_time(text):
    """
    Purpose:    Reads a validity time in the keystore's format.
    Input:      text str.
    Output:     naive datetime (UTC).
    Complexity: O(1).
    Hazards:    ValueError for other formats.
    """
    import datetime

    return datetime.datetime.strptime(text.strip(), TIME_FORMAT)


def find_enclaves(keystore):
    """
    Purpose:    Lists the enclaves under a keystore (folders holding a key.pem).
    Input:      keystore str.
    Output:     sorted list of str, such as /cell/robot.
    Complexity: O(files).
    Hazards:    None.
    """
    base = os.path.join(keystore, "enclaves")
    found = []
    for d, _, files in os.walk(base):
        if "key.pem" in files:
            found.append("/" + os.path.relpath(d, base).replace(os.sep, "/"))
    return sorted(found)


def check_enclave(keystore, enclave, domain_id=None, now=None, openssl="openssl"):
    """
    Purpose:    Runs every check on one enclave and returns the findings.
    Input:      keystore str; enclave str; domain_id int or None, the domain this container joins;
                now datetime or None; openssl str.
    Output:     list of Finding.
    Complexity: O(file sizes) plus two openssl runs.
    Hazards:    Stops early when files are missing or the signed XML cannot be read; S/MIME checks
                pass with a note when openssl is absent.
    """
    now = (now or utc_now()).replace(tzinfo=None)
    directory = enclave_dir(keystore, enclave)
    out = []

    def add(ok, text):
        """
        Purpose:    Appends one finding.
        Input:      ok any truthy value; text str.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        out.append(Finding(bool(ok), text))

    missing = [f for f in REQUIRED if not os.path.isfile(os.path.join(directory, f))]
    add(
        not missing,
        (
            f"files present in {directory}"
            if not missing
            else f'missing in {directory}: {", ".join(missing)}'
        ),
    )
    if missing:
        return out
    path = lambda name: os.path.join(directory, name)
    cert, key = load_cert(path("cert.pem")), load_key(path("key.pem"))
    identity_ca = load_cert(path("identity_ca.cert.pem"))
    add(cert.subject == common_name(enclave), f"certificate subject is CN={enclave}")
    add(signed_by(cert, identity_ca), "certificate signed by the identity CA in the enclave")
    start, end = validity(cert)
    add(start <= now <= end, f"certificate valid now ({start:%Y-%m-%d} to {end:%Y-%m-%d})")
    add(same_key(cert, key), "private key matches the certificate")
    for name in ("permissions.p7s", "governance.p7s"):
        verified = verify_smime(path(name), path("permissions_ca.cert.pem"), openssl)
        if verified is None:
            add(True, f"{name}: signature not checked (openssl not found)")
        else:
            add(verified, f"{name} signed by the permissions CA")
    try:
        permissions = ET.fromstring(signed_content(open(path("permissions.p7s"), "rb").read()))
        governance = ET.fromstring(signed_content(open(path("governance.p7s"), "rb").read()))
    except (ValueError, ET.ParseError, IndexError) as e:
        add(False, f"cannot read the signed XML: {e}")
        return out
    grants = permissions.findall("permissions/grant")
    subjects = [g.findtext("subject_name") for g in grants]
    add(f"CN={enclave}" in subjects, f"permissions grant for CN={enclave}")
    grant = next((g for g in grants if g.findtext("subject_name") == f"CN={enclave}"), None)
    if grant is not None:
        before = _parse_time(grant.findtext("validity/not_before"))
        after = _parse_time(grant.findtext("validity/not_after"))
        add(before <= now <= after, "permissions valid now")
        add(grant.findtext("default") == "DENY", "permissions default is DENY")
        granted = _domain_ids(grant, ".//domains/id")
        governed = _domain_ids(governance, "domain_access_rules/domain_rule/domains/id")
        if domain_id is not None:
            add(
                domain_id in granted,
                f"permissions cover domain {domain_id} " f"(granted {sorted(granted)})",
            )
            add(
                domain_id in governed,
                f"governance covers domain {domain_id} " f"(governed {sorted(governed)})",
            )
    rule = governance.find("domain_access_rules/domain_rule")
    add(
        rule is not None and rule.findtext("allow_unauthenticated_participants") == "false",
        "governance refuses unauthenticated participants",
    )
    return out
