"""
test_gateway_replica.py
What:  Tests for ot_bridge/robot_gateway.py and ot_bridge/ids_replica.py, run against the soft PLC.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import numpy as np

from ids_experiments.sequencer import shuttle_program
from ot_bridge.ids_replica import ReplicaCore
from ot_bridge.modbus_io import LocalStore
from ot_bridge.modbus_map import (
    COIL_SAFE_STOP,
    COMMAND_REGISTERS,
    poison_registers,
    REG_RUN,
    REG_RUN_REQUEST,
)
from ot_bridge.robot_gateway import GatewayCore
from ot_bridge.soft_plc import PlcCore

START = np.array([0.0, 0.5, 0.0, -1.2, 0.0, 0.8, 0.0])


def _program():
    """Purpose: Builds a pick-and-place program between two random stations."""

    def station(seed):
        """Purpose: Builds a random station near the start pose."""
        r = np.random.default_rng(seed)
        base = START + r.uniform(-0.4, 0.4, 7)
        return {
            "hover": base,
            "grab": base + r.uniform(-0.1, 0.1, 7),
            "drop": base + r.uniform(-0.1, 0.1, 7),
        }

    return shuttle_program(station(1), station(2), 5.0, 4.0, 2.0, 0.5, ((0.0, 0.5), (-0.5, 0.0)))


def _mirror(src, dst):
    """Purpose: Copies the command block and the safe-stop coil from one store to another."""
    dst.write_holding(0, src.read_holding(0, COMMAND_REGISTERS))
    dst.write_coil(COIL_SAFE_STOP, src.read_coil(COIL_SAFE_STOP))


def test_gateway_and_replica_agree_without_an_attack():
    """Purpose: Checks gateway and replica agree without an attack, scan by scan of one run."""
    truth, control = LocalStore(), LocalStore()
    plc = PlcCore(START, _program(), passes=1)
    gateway, replica = GatewayCore(START), ReplicaCore(START)
    run = gateway.request_run(truth)
    worst = 0.0
    samples = 0
    for _ in range(5500):
        plc.scan(truth)
        _mirror(truth, control)
        g = gateway.tick(control)
        r = replica.tick(truth)
        if g is None or r is None:
            continue
        samples += 1
        worst = max(worst, float(np.abs(g.sample.position - r.position).max()))
        assert g.sample.seq == r.seq
    # CONTRACT
    assert run == 1
    # NEGATIVE SPACE
    assert worst == 0.0
    assert samples > 5000


def test_setpoint_mitm_diverges_only_on_the_attacked_joint():
    """Purpose: Checks setpoint mitm diverges only on the attacked joint."""
    truth, control = LocalStore(), LocalStore()
    plc = PlcCore(START, _program(), passes=1)
    gateway, replica = GatewayCore(START), ReplicaCore(START)
    gateway.request_run(truth)
    joint, gamma = 3, 0.02
    diffs = []
    for k in range(5500):
        plc.scan(truth)
        registers = truth.read_holding(0, COMMAND_REGISTERS)
        if 1500 <= k < 3000:
            registers = poison_registers(registers, joint, gamma)
        control.write_holding(0, registers)
        control.write_coil(COIL_SAFE_STOP, truth.read_coil(COIL_SAFE_STOP))
        g = gateway.tick(control)
        r = replica.tick(truth)
        if g is None or r is None:
            continue
        if 1500 <= k < 3000:
            diffs.append(g.sample.position - r.position)
    diffs = np.array(diffs)
    # NEGATIVE SPACE
    assert abs(np.abs(diffs[:, joint]).max() - gamma) < 1e-4
    # NEGATIVE SPACE
    assert np.abs(np.delete(diffs, joint, axis=1)).max() < 1e-9


def test_gateway_reports_safe_stop_from_the_coil():
    """Purpose: Checks gateway holds and reports safe stop from the coil."""
    store = LocalStore()
    gateway = GatewayCore(START)
    gateway.request_run(store)
    PlcCore(START, _program(), passes=1).scan(store)
    store.write_coil(COIL_SAFE_STOP, True)
    out = gateway.tick(store)
    # NEGATIVE SPACE
    assert out is not None and out.safe_stop
    # NEGATIVE SPACE
    assert np.allclose(out.sample.velocity, 0.0) and np.allclose(out.sample.acceleration, 0.0)


def test_replica_restarts_when_the_next_run_reuses_the_id():
    """Purpose: Checks a replica that outlives a run follows the next one from the start pose."""
    truth, control = LocalStore(), LocalStore()
    plc = PlcCore(START, _program(), passes=1)
    replica = ReplicaCore(START)
    runs = []
    for _ in range(2):
        gateway = GatewayCore(START)
        runs.append(gateway.request_run(truth))
        samples = 0
        for _ in range(900):
            plc.scan(truth)
            _mirror(truth, control)
            g, r = gateway.tick(control), replica.tick(truth)
            if g is None or r is None:
                continue
            samples += 1
            # NEGATIVE SPACE
            assert g.sample.seq == r.seq
            # NEGATIVE SPACE
            assert np.array_equal(g.sample.position, r.position)
        # NEGATIVE SPACE
        assert samples > 800
        gateway.stop_run(truth)
        plc.scan(truth)
        # NEGATIVE SPACE
        assert replica.tick(truth) is None
    # CONTRACT
    assert runs == [1, 1]


def test_gateway_requests_a_new_run_id_each_time():
    """Purpose: Checks the gateway asks for a run id the PLC has not just echoed."""
    store = LocalStore()
    gateway = GatewayCore(START)
    first = gateway.request_run(store)
    store.write_holding(REG_RUN, [first])
    second = gateway.request_run(store)
    # CONTRACT
    assert first == 1 and second == 2
    assert store.read_holding(REG_RUN_REQUEST, 1)[0] == 2


def test_gateway_re_seats_the_part_once_per_cycle():
    """Purpose: Checks the gateway raises a seat request each time the PLC's seat count rises."""
    truth = LocalStore()
    gateway = GatewayCore(START, places=((0.0, 0.5), (-0.5, 0.0)))
    plc = PlcCore(START, _program(), passes=1)
    gateway.request_run(truth)
    seated = []
    for _ in range(5500):
        plc.scan(truth)
        out = gateway.tick(truth)
        if out is None:
            continue
        if out.seat is not None:
            seated.append(out.seat)
    # CONTRACT: one cycle seats twice, at each place in turn.
    assert seated == [(0.0, 0.5), (-0.5, 0.0)]
