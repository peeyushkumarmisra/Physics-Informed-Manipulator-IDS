# Physics-Informed Manipulator IDS

**Intrusion detection for an industrial robot arm, based on the physics of how the arm moves.**

[![CI](https://github.com/peeyushkumarmisra/Physics-Informed-Manipulator-IDS/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/peeyushkumarmisra/Physics-Informed-Manipulator-IDS/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E)](https://docs.ros.org/en/jazzy/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/)
[![Licence](https://img.shields.io/badge/Licence-AGPL--3.0--only-blue)](LICENSE)
[![Version](https://img.shields.io/badge/version-2.0.0-informational)](docs/CHANGELOG.md)

This is v2.0.0, a rebuild and extension of my MSc dissertation. The original submitted code is release [v1.0.0](https://github.com/peeyushkumarmisra/Physics-Informed-Manipulator-IDS/releases/tag/v1.0.0). Its results and known limits are in the [v1.0 README](https://github.com/peeyushkumarmisra/Physics-Informed-Manipulator-IDS/blob/17f971785e7fa4302cd4112bc2adad52f51c7b1e/README.md).

## What it does

In a factory, a controller (PLC) tells the robot where to move. An attacker on the network between them can change those positions, and the robot will follow them without noticing. This project builds that attack on a simulated KUKA LBR iiwa arm and detects it from the way the arm moves.

The detector reads the PLC's commands over a separate, trusted network. It works out how each joint should move, compares that with what the joints did, and raises an alarm when they disagree. The alarm names the joint under attack. Slow friction wear also changes how the arm moves, so the detector learns the wear instead of treating it as an attack.

v2.0.0 moves the cell to Modbus TCP, with an OpenPLC controller and 7 containers. [How it works](docs/ARCHITECTURE.md) and [the maths](docs/README_REFINED.md#10-algorithms--implementation-decisions) are in the docs.

> [!NOTE]
> The v2.0.0 cell is implemented, unit-tested, not run in simulation. Its results will be added after the first runs, and [the attack runs cannot be scored yet](docs/v2.0.md#9-problems-found-before-the-first-full-run). The results below come from v1.4 and v1.6. To run an attack today, use tag `v1.4.0`.

![Detector readings during the step_a4 attack](media/v1.4/v1.4_attack_step_a4.png)

*v1.4, seed 1, 180 s run. The grey band is the attack: joint a4 is moved by 0.02 rad from 120 s to 130 s. Top: this detector. Bottom: the dissertation design on the same data. Red marks are alarms.*

## Attack results

Each row is one 180 s Gazebo run with friction wear. The attack starts at 120 s and lasts 10 s.

| Attack | What it does | Joint and size | Detected | Detection time | Correct joint named | False alarms | Seed | Code version | Run date |
|---|---|---|---|---|---|---|---|---|---|
| `step_a4` | Shifts the commanded position | a4, +0.02 rad | Yes | 44 ms | Yes | 0 | 1 | v1.4 | 2026-11-21 |
| `step_a4_cover` | The same shift, and falsifies the robot's torque report to hide it | a4, +0.02 rad | Yes | 50 ms | Yes | 2 | 1 | v1.4 | 2026-11-21 |
| `step_a4`, stolen credentials | The same shift, from an attacker who passes the ROS 2 security checks | a4, +0.02 rad | Yes | 42 ms | Yes | **16** | 1 | v1.6 | 2026-11-21 |
| `halt_step_a4`, stolen credentials | The same shift, with the alarm set to stop the robot | a4, +0.02 rad | Yes | 48 ms | Yes | 0 | 1 | v1.6 | 2026-11-21 |

- **No attack:** 0 false alarms in 600 s of friction wear, seed 1, in both v1.4 and v1.6.
- **The 16 false alarms:** 15 were on joint a6 and 1 on a1. The cause found at the time was commands reaching the robot late, which the detector does not allow for. v2.0.0 has not been run yet, so this is still open.
- **The halt run:** the robot stopped following the PLC 10 ms after the alarm and held until the end of the run. It still moved by up to 0.025 rad, because the PLC kept running its program.
- **Missed attacks:** this detector has missed none of the four. The dissertation design, run on the same data, missed `halt_step_a4`.

[docs/v1.4.md](docs/v1.4.md) compares the v1.4 runs with five baseline detectors.

These attacks are implemented and unit-tested, but not run in simulation yet:

- a position shift on the other six joints, and a slow ramp on all seven
- sine, scaling, freeze, replay, delay, noise and wear-mimicking attacks, and one on two joints at once
- sweeps over the size of the shift and the ramp
- attacks on the Modbus link: shifted positions, a false payload value, and frozen or replayed commands
- a rogue node without valid credentials, and falsified joint readings
- a tampered PLC program uploaded from the engineering workstation

## The tripwire

The detector works out how the arm should move from the PLC's trusted commands. When a joint moves in a way the physics can't explain, the alarm goes off. In the v1.4 `step_a4` run (seed 1, joint a4, 0.02 rad, 180 s), that took 44 ms.

[![Tripwire 5 of 5. AI proposes, physics checks, robot acts, sensors report. This project asks: Is the joint data tampered with?](docs/tripwire.png)](https://github.com/peeyushkumarmisra)

One of five projects that guard the same loop: [Packing](https://github.com/peeyushkumarmisra/Physics-Aware-VLM-Packing) · [VLA](https://github.com/peeyushkumarmisra/VLA-Visual-Haptics) · [Ten controllers](https://github.com/peeyushkumarmisra/Fault-Tolerant-Controllers-Broken-Elbow) · [Navigation](https://github.com/peeyushkumarmisra/Autonomous-Navigation-Security) · **Dissertation**

## Quick start

You need Git and Docker. No GPU is needed.

```bash
git clone https://github.com/peeyushkumarmisra/Physics-Informed-Manipulator-IDS.git
cd Physics-Informed-Manipulator-IDS
docker compose build robot ids plc
docker compose run --rm keystore
docker compose up -d
```

Then follow the [test plan](docs/USER_TEST_PLAN.md) from test 3. The note above says what still has to be fixed before the attack runs count. To run v1.4 instead, use `git checkout v1.4.0` and follow the [v1.4 steps](docs/README_REFINED.md#13-installation--setup).

## Limits

- v2.0.0 has no measured results yet.
- Everything runs in simulation. Nothing has been tested on a real robot.
- The results cover one seed, one joint and one attack size, with one run each. That is too little data for a false alarm rate.
- The detector trusts the PLC and the monitoring network, and it knows the robot's controller settings.
- The simulated wear is a slow rise in viscous friction. Other kinds of wear are not modelled.
- The attacker proxy's ARP mode needs scapy, which is GPL-2.0-only and conflicts with this project's licence. Scapy is not installed or shipped here, so that mode does not run. The results do not use it.

## What comes next

I will add more attack types and attack profiles, and run each one with seeds 1, 2 and 3. Every result goes in the table above, including attacks the detector misses.

## Documentation

| Document | What is in it |
|---|---|
| [docs/v2.0.md](docs/v2.0.md) | What v2.0.0 adds: the Modbus cell, OpenPLC, the 7 containers and the attacker proxy |
| [docs/USER_TEST_PLAN.md](docs/USER_TEST_PLAN.md) | The first full runs of v2.0.0, step by step |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | Nodes, topics, timing, containers and the life of a run |
| [docs/README_REFINED.md](docs/README_REFINED.md) | The full v1.4 story: design, algorithms, results and the problems solved |
| [docs/v1.4.md](docs/v1.4.md) | v1.4 release notes, results, baseline detectors and graphs |
| [docs/v1.2.md](docs/v1.2.md) | v1.2 release notes, results and graphs |
| [docs/CONFIGURATION.md](docs/CONFIGURATION.md) | Every parameter and its default |
| [docs/TESTING.md](docs/TESTING.md) | Test suites and how to run them |
| [docs/CHANGELOG.md](docs/CHANGELOG.md) | Release history |
| [docs/CONTRIBUTING.md](docs/CONTRIBUTING.md) | How to work on the project |

## Licence and citation

Copyright (C) 2026 Piyush Mishra

From v2.0.0 this project is licensed under [AGPL-3.0-only](LICENSE). Versions v1.2 to v1.8 stay under Apache-2.0. The iiwa meshes and robot parameters are third-party files and stay under Apache-2.0 (see [src/iiwa_sim/NOTICE](src/iiwa_sim/NOTICE)).

If you use this work, please cite it: [CITATION.cff](CITATION.cff) has the details. If you need other licence terms, please [contact me on LinkedIn](https://www.linkedin.com/in/pkm29).
