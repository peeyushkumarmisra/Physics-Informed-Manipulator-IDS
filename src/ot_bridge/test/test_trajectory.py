"""
test_trajectory.py
What:  Tests for ot_bridge/trajectory_generator.py against the Python sequencer.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

from dataclasses import replace

import numpy as np

from ids_experiments.sequencer import Sequencer, shuttle_program
from ot_bridge.modbus_map import CellCommand, Q_SCALE
from ot_bridge.soft_sequencer import SoftSequencer
from ot_bridge.trajectory_generator import CommandFollower, SeqUnwrapper, TrajectoryGenerator

START = np.array([0.0, 0.5, 0.0, -1.2, 0.0, 0.8, 0.0])


def _station(seed):
    """Purpose: Builds a random station near the start pose."""
    r = np.random.default_rng(seed)
    base = START + r.uniform(-0.4, 0.4, 7)
    return {
        "hover": base,
        "grab": base + r.uniform(-0.1, 0.1, 7),
        "drop": base + r.uniform(-0.1, 0.1, 7),
    }


def _program():
    """Purpose: Builds a shuttle program between two stations."""
    return shuttle_program(_station(1), _station(2), 5.0, 4.0, 2.0, 0.5, ((0.0, 0.5), (-0.5, 0.0)))


def test_generator_reproduces_the_v16_sequencer_and_replica_is_identical():
    """Purpose: Checks the step-clocked generator matches the v16 sequencer; replica identical."""
    program = _program()
    reference = Sequencer(START, program, passes=1)
    soft = SoftSequencer(START, program, passes=1)
    robot = TrajectoryGenerator(START)
    replica = TrajectoryGenerator(START)
    worst_vs_v16 = 0.0
    worst_replica = 0.0
    for k in range(6000):
        t = k * 0.01
        ref = reference.scan(t)
        command, _ = soft.scan(t)
        pr = robot.step(command)
        pi = replica.step(command)
        worst_vs_v16 = max(
            worst_vs_v16,
            float(np.abs(pr[0] - ref.position).max()),
            float(np.abs(pr[1] - ref.velocity).max()),
            float(np.abs(pr[2] - ref.acceleration).max()),
        )
        worst_replica = max(
            worst_replica, float(np.abs(pr[0] - pi[0]).max()), float(np.abs(pr[1] - pi[1]).max())
        )
    # NEGATIVE SPACE
    assert worst_vs_v16 < 1e-9
    # NEGATIVE SPACE
    assert worst_replica == 0.0
    # NEGATIVE SPACE
    assert soft.finished and soft.completed_passes == 1


def test_generator_through_quantised_registers_is_within_one_lsb():
    """Purpose: Checks the generator through quantised registers is within one lsb."""
    program = _program()
    reference = Sequencer(START, program, passes=1)
    soft = SoftSequencer(START, program, passes=1)
    robot = TrajectoryGenerator(START)
    worst = 0.0
    for k in range(6000):
        t = k * 0.01
        ref = reference.scan(t)
        command, _ = soft.scan(t)
        wire = CellCommand.from_registers(command.to_registers())
        position = robot.step(wire)[0]
        worst = max(worst, float(np.abs(position - ref.position).max()))
    # NEGATIVE SPACE
    assert worst <= 1.0 / Q_SCALE + 1e-9


def test_safe_stop_holds_the_position_and_zeros_the_rates():
    """Purpose: Checks a safe-stop hold keeps the position but zeroes velocity and acceleration."""
    program = _program()
    soft = SoftSequencer(START, program, passes=1)
    free = TrajectoryGenerator(START)
    # Step to the middle of the first move, where the quintic has a non-zero velocity.
    for k in range(150):
        command, _ = soft.scan(k * 0.01)
        free_pos, free_vel, _ = free.step(command)
    hold_pos, hold_vel, hold_acc = TrajectoryGenerator(START).step(command, hold=True)
    # NEGATIVE SPACE
    assert np.allclose(free_pos, hold_pos)
    assert np.any(np.abs(free_vel) > 1e-6)
    assert np.allclose(hold_vel, 0.0) and np.allclose(hold_acc, 0.0)


def test_seq_unwrapper_counts_past_the_16_bit_wrap():
    """Purpose: Checks the unwrapper turns the 16-bit scan counter into a rising count."""
    unwrap = SeqUnwrapper()
    out = [unwrap.update(v) for v in (65534, 65535, 0, 1, 2)]
    # CONTRACT
    assert out == [65534, 65535, 65536, 65537, 65538]


def test_follower_restarts_on_a_new_run_and_drops_repeats():
    """Purpose: Checks a new PLC run restarts the generator and a repeated scan yields nothing."""
    program = _program()
    soft = SoftSequencer(START, program, passes=1)
    follower = CommandFollower(START, 5.0)
    first = None
    for k in range(10):
        command, _ = soft.scan(k * 0.01)
        command = replace(command, run=1, seq=k + 1)
        sample = follower.update(command)
        if first is None and sample is not None:
            first = sample
    # A repeat of the last command yields nothing.
    repeat = follower.update(replace(command, run=1, seq=10))
    # A new run restarts the generator at the start pose; its first scan (step 0, a few ms in)
    # is still essentially at home because a quintic leaves with zero velocity.
    first0, _ = SoftSequencer(START, program, passes=1).scan(0.01)
    restart = follower.update(replace(first0, run=2, seq=1))
    # CONTRACT
    assert first.seq == (1 << 32) + 1
    assert repeat is None
    assert follower.run == 2
    assert np.allclose(restart.position, START, atol=1e-2)
    assert restart.seq == (2 << 32) + 1


def test_follower_reports_the_payload_mass_only_while_the_part_is_held():
    """Purpose: Checks the follower reports the mass only when the context bit is set."""
    program = _program()
    soft = SoftSequencer(START, program, passes=1)
    follower = CommandFollower(START, 5.0)
    held = empty = False
    for k in range(5500):
        command, _ = soft.scan(k * 0.01)
        command = replace(command, run=1, seq=k + 1)
        sample = follower.update(command)
        if sample is None:
            continue
        if sample.context:
            held = held or sample.mass == 5.0
        else:
            empty = empty or sample.mass == 0.0
    # CONTRACT
    assert held and empty
