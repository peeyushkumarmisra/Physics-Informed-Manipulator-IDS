# Physics-Informed Intrusion Detection for Industrial Manipulators

[![CI](https://github.com/peeyushkumarmisra/physics-informed-manipulator-ids/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/peeyushkumarmisra/physics-informed-manipulator-ids/actions/workflows/ci.yml)

Built by Piyush Mishra. Building robots? [Message me on LinkedIn](https://www.linkedin.com/in/pkm29).

Detects False Data Injection Attacks (FDIA) on a 7-DOF KUKA LBR iiwa running ROS 2, and is designed to tell them apart from slow mechanical wear. MSc Robotics dissertation (University of Bristol, 2026); this branch holds the submitted v1.0 code.

![Combined experiment: residual, dual EWMA, adaptive threshold and detected attacks](exp_combined.png)

## The tripwire

A momentum observer works out the torque that the arm's physics can't explain. When it jumps, the alarm goes off, about 25 ms after the attack starts.

[![Tripwire 5 of 5. AI proposes, physics checks, robot acts, sensors report. This project asks: Is the joint data tampered with?](docs/tripwire.png)](https://github.com/peeyushkumarmisra)

One of five projects that guard the same loop: [Packing](https://github.com/peeyushkumarmisra/Physics-Aware-VLM-Packing) · [VLA](https://github.com/peeyushkumarmisra/VLA-Visual-Haptics) · [Ten controllers](https://github.com/peeyushkumarmisra/Fault-Tolerant-Controllers-Broken-Elbow) · [Navigation](https://github.com/peeyushkumarmisra/Autonomous-Navigation-Security) · **Dissertation**

## Problem
A man-in-the-middle on an internal ROS 2 network can bias joint telemetry. Static residual thresholds age badly: as joints wear, the normal residual drifts upward, operators widen the threshold, and attacks slip through.

## Approach
- **Physics residual:** a generalised momentum observer on the arm's rigid-body dynamics, with the mass matrix from Pinocchio's CRBA and Coriolis/gravity terms from RNEA, driven by the controller's commanded torque. Anything the model does not explain shows up in the residual.
- **Online parameter tracking:** an Extended Kalman Filter estimates per-joint viscous friction and payload mass; its updates are frozen while the alarm is raised, so an attack is not learned as wear. In v1.0 the alarm does not use these estimates (see Limitations).
- **Dual-timescale EWMA:** a slow filter (λ = 0.005) follows friction wear, a fast filter (λ = 0.2) reacts to sudden injections, and an alarm fires when they separate by more than an adaptive 3σ limit set after a 30 s burn-in.
- **Context-aware:** a task-context topic switches the payload model (loaded vs unloaded) during pick-and-place.
- **ROS 2 C++ node** at 100 Hz, plus a stale-telemetry check that alarms if joint states stop arriving.

## Results (Gazebo, one 193 s run, elbow joint)
| Metric | Value |
|---|---|
| Attacks detected | **6 / 6** |
| Detection latency | **20–30 ms (mean 25 ms)**, 2 to 3 cycles at 100 Hz |
| False-positive rate after the 30 s calibration | **0.55 %** |
| Precision / recall per sample | 72.9 % / 57.8 % |

Every false alarm falls within half a second of an attack ending; there are none during normal motion. Recall per sample is lower than detection per attack because the alarm marks the start of an attack and drops before the attack window closes.

Scenario: calibration, normal pick-and-place, then repeated attacks while a Gazebo plugin slowly adds joint friction. Each attack adds a 0.8 rad offset to joint 4 for 0.5 s of simulated time. Raw log: `experiment_data.csv`; `src/ids_bringup/launch/results.py` computes the table and the figure from it.

## Repository layout
| Package | Role |
|---|---|
| `src/context_aware_ids` | C++ IDS node: `robot_model` (Pinocchio), `ekf_estimator`, `dual_ewma`, `ids_node` |
| `src/vulnerable_controller` | PD joint controller plus an attacker node that injects FDIA offsets on a schedule (with a ground-truth topic) |
| `src/ids_experiments` | Task planner: pick-and-place via ikpy IK with randomised payload mass/inertia |
| `src/custom_gazebo_plugins` | `friction_drift` plugin simulating gradual joint wear |
| `src/ids_bringup` | Launch file and results plotting |
| `src/iiwa_description` | iiwa URDF, ros2_control and Gazebo configs; third-party package (maintainer M. Bednarczyk, Apache-2.0) |

## Run
Built and run inside the provided Dev Container (`.devcontainer/`, Ubuntu 24.04 + ROS 2 Jazzy):
```bash
colcon build --symlink-install && source install/setup.bash
./run_exp.sh          # launches the experiment, then plots experiment_data.csv
```

## Limitations (v1.0)
- Validated in simulation only, on one joint, one attack type and one run; Gazebo's `/joint_states` effort field was unreliable, so measured torque was not used.
- The simulated wear is mild: at the configured rate (0.0005 N·m·s/rad per second, from 60 s), friction stays below 0.1 N·m·s/rad in this run. Robustness to heavy wear is not shown yet.
- Found in a post-submission review: the observer uses C(q,q̇)q̇ where the momentum dynamics need Cᵀ(q,q̇)q̇; the EKF's estimates are not fed back into the observer; and the loop uses dynamically sized Eigen matrices, so it allocates memory every cycle. A rewrite that addresses these is in progress.

**Stack:** C++17 · ROS 2 Jazzy · Pinocchio · Eigen · Gazebo · Python · Docker
