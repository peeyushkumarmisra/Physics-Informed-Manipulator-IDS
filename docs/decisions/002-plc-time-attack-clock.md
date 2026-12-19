# 2. Time attacks and references by the PLC step clock, not the wall clock

## Context
The robot gateway, the IDS replica and the attacker proxy all run in separate containers on their
own wall clocks, and the sim clock can pause. If each timed its interpolation or its attack window
on its own wall clock, the gateway and the replica would diverge (breaking the IDS trust property)
and an attack's start/end would land at a different point of the motion on every run.

## Decision
Time everything by the PLC's own step clock. The PLC publishes `elapsed_ms` (HR8); the trajectory
generator evaluates its quintic at that time, so the gateway and the replica compute the same
reference from the same scan and a PLC pause freezes the motion on both. The attacker proxy derives
its attack time from the PLC scan counter (× scan period since the run started), so an attack
window is tied to the motion, not the wall clock. Ground truth is still stamped on sim time for the
offline evaluation.

## Alternatives
- **Wall clock from first tick (v1.6 proxy behaviour).** Rejected: non-deterministic across runs
  and containers.
- **Bridge the sim clock to every container and time on it.** Rejected: more coupling, and the
  attacker must not depend on DDS; the scan counter already carries PLC time.

## Consequences
Deterministic, reproducible references and attack windows; a PLC pause cleanly freezes motion. The
forwarding loop runs on a wall-clock thread so it keeps relaying while the sim is paused, using the
scan counter (not the thread's clock) for attack timing.
