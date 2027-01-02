# Red-Teaming an Industrial Robot Testbed

**Physics-informed intrusion detection for a KUKA LBR iiwa in a simulated industrial cell.**

[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E)](https://docs.ros.org/en/jazzy/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/)
[![License](https://img.shields.io/badge/License-AGPL--3.0--only-blue)](LICENSE)
[![Release](https://img.shields.io/badge/release-v1.4.0-success)](docs/CHANGELOG.md)

An attacker on the network between a PLC and a robot can quietly change the robot's setpoints. This project builds that attack in a simulated cell and catches it from physics: the IDS taps the PLC's trusted reference, replays the robot's controller and dynamics, estimates the extra torque on each joint every 10 ms, and tells slow friction wear apart from an attack.

| v1.4.0, seed 1, one run each | IDS v2 | Dissertation design |
|---|---|---|
| 600 s of friction wear, no attack | **0 false alarms** | 31 false alarms as wear grows |
| +0.02 rad setpoint attack on joint a4 | **detected in 44 ms, on a4** | 114 ms, on a4 |
| Same attack, torque report also falsified | **detected in 50 ms, on a4** | 50 ms, on a4 |

v1.4 adds ten attack kinds, an attacker who hides the torque evidence, sweeps, an offline replay of recorded runs, an evaluation package and five baseline detectors.

![IDS statistics during the covered step_a4 attack](media/v1.4/v1.4_attack_step_a4_cover.png)

> [!NOTE]
> These are narrow results (one seed, one attacked joint, 0.165 h of nominal data). See the full documentation for what is measured, what is only unit-tested, and the limitations.

> [!NOTE]
> **v2.0 (branch `v2.0`)** rewires the cell onto Modbus TCP with an OpenPLC soft-PLC and a 7-container network (see [docs/v2.0.md](docs/v2.0.md)). Every module is implemented and unit-tested, and the PLC program is verified against the real OpenPLC runtime, but the full Gazebo + Docker run has not been executed yet, so v2.0 cell results are "implemented, unit-tested, not run in simulation".

## The tripwire

A momentum observer works out the torque that the arm's physics can't explain. When it jumps, the alarm goes off, about 25 ms after the attack starts.

[![Tripwire 5 of 5. AI proposes, physics checks, robot acts, sensors report. This project asks: Is the joint data tampered with?](docs/tripwire.png)](https://github.com/peeyushkumarmisra)

One of five projects that guard the same loop: [Packing](https://github.com/peeyushkumarmisra/Physics-Aware-VLM-Packing) · [VLA](https://github.com/peeyushkumarmisra/VLA-Visual-Haptics) · [Ten controllers](https://github.com/peeyushkumarmisra/Fault-Tolerant-Controllers-Broken-Elbow) · [Navigation](https://github.com/peeyushkumarmisra/Autonomous-Navigation-Security) · **Dissertation**

## Quick start

```bash
git clone https://github.com/peeyushkumarmisra/red-teaming-a-industrial-test-bed.git
cd red-teaming-a-industrial-test-bed && git checkout v1.4-ids-attacks-eval
docker compose build robot ids && docker compose up -d robot ids
```

Then follow [§13–14 of the full README](docs/README_REFINED.md#13-installation--setup) to build, calibrate and run an attack.

## Documentation

| Document | What is in it |
|---|---|
| [**README_REFINED.md**](docs/README_REFINED.md) | The full story: objective, v1 problems, every change, algorithms, results, limitations, future work, and the challenges we solved |
| [**docs/v2.0.md**](docs/v2.0.md) | **v2.0 OT network**: Modbus cell, OpenPLC, 7 containers, run handshake, attacker proxy (implemented and unit-tested; the full Gazebo pass is pending) |
| [docs/v1.4.md](docs/v1.4.md) | v1.4 release notes, results, baselines and graphs |
| [docs/v1.2.md](docs/v1.2.md) | v1.2 release notes, results and graphs |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | Nodes, topics, timing, containers, run life cycle |
| [docs/CONFIGURATION.md](docs/CONFIGURATION.md) | Every parameter and its default |
| [docs/TESTING.md](docs/TESTING.md) | Test suites, how to run them, verification status |
| [CHANGELOG.md](docs/CHANGELOG.md) | Release history |
| [CONTRIBUTING.md](docs/CONTRIBUTING.md) | How to work on the project |

The original dissertation code is preserved at tag [`v1.0.0`](https://github.com/peeyushkumarmisra/red-teaming-a-industrial-test-bed/tree/v1.0.0).

## Licence and citation

Copyright (C) 2026 Piyush Mishra

From v2.0.0 this project is licensed under [AGPL-3.0-only](LICENSE). Versions v1.2 to v1.8 stay under Apache-2.0. The iiwa meshes and robot parameters are third-party files and stay under Apache-2.0 (see [src/iiwa_sim/NOTICE](src/iiwa_sim/NOTICE)).

If you use this work, please cite it: [CITATION.cff](CITATION.cff) has the details. If you need other licence terms, please [contact me on LinkedIn](https://www.linkedin.com/in/pkm29).
