"""
latency.py
What:  Round-trip latency maths for the SROS2 overhead probe: the probe payload, the summary
       statistics and the SROS2-versus-plain comparison table.
Core:  pack, unpack, summarise, overhead, report_lines
Shell: none
"""

import math
import struct

import numpy as np
from testbed_params import load

PARAMS = load("ids_security", "latency")
UNITS = load("common", "units")

HEADER = struct.Struct("<QQ")


def pack(seq, sent_ns, size):
    """
    Purpose:    Builds a probe payload: sequence number and send time, padded to the requested
                size.
    Input:      seq int; sent_ns int ns; size int bytes.
    Output:     bytes of max(size, 16) length.
    Complexity: O(size).
    Hazards:    struct.error for negative or too large integers.
    """
    head = HEADER.pack(seq, sent_ns)
    return head + bytes(max(0, size - len(head)))


def unpack(data):
    """
    Purpose:    Reads the sequence number and send time back from a payload.
    Input:      data bytes-like, at least 16 bytes.
    Output:     (seq int, sent_ns int).
    Complexity: O(1).
    Hazards:    struct.error for payloads shorter than the header.
    """
    return HEADER.unpack_from(bytes(data[: HEADER.size]))


def summarise(rtt_ns, sent, cpu_seconds=math.nan, wall_seconds=math.nan):
    """
    Purpose:    Summarises round trips: counts, loss, CPU share and latency percentiles.
    Input:      rtt_ns iterable of int ns; sent int; cpu_seconds float s; wall_seconds float s.
    Output:     dict with sent, received, lost, cpu_percent and rtt_*_ms values (NaN when nothing
                came back).
    Complexity: O(n log n) in the number of samples.
    Hazards:    cpu_percent is NaN when the wall time is unknown or zero.
    """
    rtt = np.asarray(rtt_ns, dtype=float) * UNITS.ns_to_ms
    out = {
        "sent": int(sent),
        "received": int(rtt.size),
        "lost": int(max(0, sent - rtt.size)),
        "cpu_percent": (
            UNITS.percent * cpu_seconds / wall_seconds
            if wall_seconds and math.isfinite(wall_seconds) and wall_seconds > 0
            else math.nan
        ),
    }
    if rtt.size:
        q = np.percentile(rtt, list(PARAMS.rtt_percentiles))
        out.update(
            {
                "rtt_median_ms": float(q[0]),
                "rtt_p95_ms": float(q[1]),
                "rtt_p99_ms": float(q[2]),
                "rtt_max_ms": float(rtt.max()),
                "rtt_mean_ms": float(rtt.mean()),
            }
        )
    else:
        out.update(
            {
                k: math.nan
                for k in ("rtt_median_ms", "rtt_p95_ms", "rtt_p99_ms", "rtt_max_ms", "rtt_mean_ms")
            }
        )
    return out


def overhead(secure, plain):
    """
    Purpose:    Compares the SROS2 and plain summaries key by key.
    Input:      secure dict; plain dict, both from summarise.
    Output:     dict of {sros2, plain, difference, ratio} per quantity.
    Complexity: O(1).
    Hazards:    ratio is NaN when the plain value is zero or unknown.
    """
    out = {}
    for key in ("rtt_median_ms", "rtt_p95_ms", "rtt_p99_ms", "rtt_max_ms", "cpu_percent"):
        a, b = secure.get(key, math.nan), plain.get(key, math.nan)
        out[key] = {
            "sros2": a,
            "plain": b,
            "difference": a - b,
            "ratio": a / b if b and math.isfinite(b) and b > 0 else math.nan,
        }
    return out


def report_lines(secure, plain, size, rate):
    """
    Purpose:    Formats the comparison as a Markdown table for report.md.
    Input:      secure, plain dict; size int bytes; rate float Hz.
    Output:     list of str.
    Complexity: O(1).
    Hazards:    None.
    """
    rows = overhead(secure, plain)
    lines = [
        "# SROS2 overhead (probe round trip, plc -> robot -> plc)",
        "",
        f"- payload {size} bytes, {rate:g} Hz; sros2: domain 30 with the cell enclaves; "
        "plain: domain 31, security off",
        f"- sent / received: sros2 {secure['sent']} / {secure['received']}, "
        f"plain {plain['sent']} / {plain['received']}",
        "",
        "| quantity | SROS2 | plain | difference | ratio |",
        "|---|---|---|---|---|",
    ]
    labels = {
        "rtt_median_ms": "round trip median (ms)",
        "rtt_p95_ms": "round trip p95 (ms)",
        "rtt_p99_ms": "round trip p99 (ms)",
        "rtt_max_ms": "round trip max (ms)",
        "cpu_percent": "ping process CPU (%)",
    }
    for key, label in labels.items():
        r = rows[key]
        lines.append(
            f"| {label} | {r['sros2']:.3f} | {r['plain']:.3f} | "
            f"{r['difference']:+.3f} | {r['ratio']:.2f} |"
        )
    return lines
