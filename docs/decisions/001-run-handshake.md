# 1. PLC run handshake over Modbus

## Context
The OpenPLC ST program runs in a continuous loop with no notion of a "run". A fresh Gazebo world,
a re-spawned payload and a gripper that attaches at home all need the cell program to start from a
known point, and the IDS replica and the robot gateway must agree on exactly which scan is the
first of a run. A free-running counter alone cannot express "this is a new run, restart".

## Decision
Add a run handshake on the Modbus map. The robot gateway writes a new, non-zero run id to the run
request register (HR20); the PLC restarts its program from home, zeroes its step clock and seat
count, clears the alarm coil, echoes the run id in HR17 and raises the run coil. The gateway and
the IDS replica follow only scans whose run id matches the one requested and restart their
trajectory generators at home on any run change. The published reference `seq` folds the run id
above the unwrapped scan count so it always rises across runs.

## Alternatives
- **Free-running program, gateway gates locally.** Rejected: the replica (which reads the PLC's
  monitor mirror, not the gateway) could not learn where a run began, breaking byte-identical
  agreement.
- **Restart the PLC container per run.** Rejected: slow, and it loses the persistent OpenPLC
  install/volume state the test plan relies on.

## Consequences
The program is deterministic per run and byte-identical between the gateway and the replica
(the IDS trust property). It adds two registers (run request, run echo) to the map. Verified
against the real OpenPLC runtime.
