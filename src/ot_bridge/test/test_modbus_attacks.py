"""
test_modbus_attacks.py
What:  Tests for ot_bridge/modbus_attacks.py.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import numpy as np

from ids_attacks.library import AttackSchedule, make_attack
from ids_experiments.scenario import parse_scenario
from ot_bridge.attacker_proxy import ProxyCore
from ot_bridge.modbus_attacks import (
    attacker_from_scenario,
    BlockAttack,
    ModbusAttacker,
    PayloadPoison,
)
from ot_bridge.modbus_io import LocalStore
from ot_bridge.modbus_map import (
    CellCommand,
    COIL_RUN,
    COIL_SAFE_STOP,
    COMMAND_REGISTERS,
    KIND_MOVE,
    REG_CONTEXT,
    REG_RUN_REQUEST,
    STATUS_BASE,
)

HOME = CellCommand(step=1, kind=KIND_MOVE, q_target=np.array([0.0, 0.5, 0.0, -1.2, 0.0, 0.8, 0.0]))


def test_setpoint_step_poisons_one_joint_in_the_window():
    """Purpose: Checks setpoint step poisons one joint in the window."""
    schedule = AttackSchedule(
        [make_attack(1, "step", [3], magnitude=0.02, start=2.0, duration=4.0)]
    )
    attacker = ModbusAttacker(schedule=schedule)
    before, _ = attacker.transform(1.0, HOME.to_registers())
    during, truth = attacker.transform(3.0, HOME.to_registers())
    # NEGATIVE SPACE
    assert abs(CellCommand.from_registers(before).q_target[3] - (-1.2)) <= 1e-4
    # NEGATIVE SPACE
    assert abs(CellCommand.from_registers(during).q_target[3] - (-1.18)) <= 1e-4
    # NEGATIVE SPACE
    assert truth.attack_active and truth.kind == "step"


def test_payload_poison_flips_the_context_register():
    """Purpose: Checks payload poison flips the context register."""
    attacker = ModbusAttacker(payload=PayloadPoison(9, 2.0, 4.0, 1))
    during, truth = attacker.transform(3.0, HOME.to_registers())
    after, _ = attacker.transform(7.0, HOME.to_registers())
    # NEGATIVE SPACE
    assert during[REG_CONTEXT] == 1 and truth.kind == "payload_poison"
    # NEGATIVE SPACE
    assert after[REG_CONTEXT] == 0


def test_block_freeze_holds_a_constant_block_but_keeps_the_heartbeat():
    """Purpose: Checks a freeze holds the motion but lets the scan counter and run id advance."""
    attacker = ModbusAttacker(block=BlockAttack(3, "freeze", 2.0, 4.0))
    attacker.transform(1.9, HOME.to_registers())
    moving_a = CellCommand(step=5, seq=10, run=1, q_target=np.full(7, 0.1)).to_registers()
    moving_b = CellCommand(step=6, seq=11, run=1, q_target=np.full(7, 0.9)).to_registers()
    first, _ = attacker.transform(2.5, moving_a)
    second, _ = attacker.transform(3.5, moving_b)
    fa = CellCommand.from_registers(first)
    fb = CellCommand.from_registers(second)
    # NEGATIVE SPACE: the frozen motion is identical...
    assert np.array_equal(fa.q_target, fb.q_target) and fa.step == fb.step
    # CONTRACT: ...but the scan counter follows the live stream.
    assert fa.seq == 10 and fb.seq == 11 and fa.run == 1 and fb.run == 1


def test_a_new_run_resets_the_freeze():
    """Purpose: Checks reset() lets a freeze take a fresh snapshot for a new run."""
    attacker = ModbusAttacker(block=BlockAttack(3, "freeze", 0.0, 10.0))
    a = CellCommand(step=1, q_target=np.full(7, 0.1)).to_registers()
    b = CellCommand(step=2, q_target=np.full(7, 0.9)).to_registers()
    first, _ = attacker.transform(0.5, a)
    attacker.reset()
    after, _ = attacker.transform(0.5, b)
    # CONTRACT
    assert np.allclose(CellCommand.from_registers(first).q_target, 0.1)
    assert np.allclose(CellCommand.from_registers(after).q_target, 0.9)


def test_scenario_builds_a_combined_attacker():
    """Purpose: Checks scenario builds a combined attacker."""
    scenario = parse_scenario(
        {
            "name": "mix",
            "duration": 180.0,
            "attacks": [
                {"kind": "step", "joint": 4, "magnitude": 0.02, "start": 120.0, "duration": 10.0}
            ],
            "modbus_attacks": [
                {"kind": "payload_poison", "start": 60.0, "duration": 5.0, "value": 1}
            ],
            "attacker": {"role": "mitm", "credentials": "stolen"},
        }
    )
    attacker = attacker_from_scenario(scenario)
    step, _ = attacker.transform(121.0, HOME.to_registers())
    payload, _ = attacker.transform(61.0, HOME.to_registers())
    # NEGATIVE SPACE
    assert abs(CellCommand.from_registers(step).q_target[3] - (-1.18)) <= 1e-4
    # NEGATIVE SPACE
    assert payload[REG_CONTEXT] == 1


def test_proxy_poisons_at_plc_time_and_relays_both_ways():
    """Purpose: Checks the proxy uses PLC-scan time and relays run and status both ways."""
    schedule = AttackSchedule(
        [make_attack(1, "step", [3], magnitude=0.02, start=2.0, duration=4.0)]
    )
    proxy = ProxyCore(ModbusAttacker(schedule=schedule), scan_period=0.01)
    upstream, downstream = LocalStore(), LocalStore()
    # The robot asks for a run and reports its status downstream; the proxy relays both upstream.
    downstream.write_holding(REG_RUN_REQUEST, [7])
    downstream.write_holding(STATUS_BASE, [1, 42, 99, 0])
    poisoned, clean = [], []
    for scan in range(500):
        command = CellCommand(seq=(scan + 1) & 0xFFFF, run=1, step=1, kind=KIND_MOVE)
        command.q_target = np.array([0.0, 0.5, 0.0, -1.2, 0.0, 0.8, 0.0])
        upstream.write_holding(0, command.to_registers())
        upstream.write_coil(COIL_RUN, True)
        upstream.write_coil(COIL_SAFE_STOP, scan >= 450)
        proxy.refresh(upstream, downstream)
        joint3 = CellCommand.from_registers(
            downstream.read_holding(0, COMMAND_REGISTERS)
        ).q_target[3]
        t = scan * 0.01
        (poisoned if 2.0 <= t < 6.0 else clean).append(joint3)
    # CONTRACT: the run request and status reached the PLC.
    assert upstream.read_holding(REG_RUN_REQUEST, 1)[0] == 7
    assert upstream.read_holding(STATUS_BASE, 3) == [1, 42, 99]
    # CONTRACT: the run coil and safe stop reached the robot.
    assert downstream.read_coil(COIL_RUN) and downstream.read_coil(COIL_SAFE_STOP)
    # NEGATIVE SPACE: joint 3 is poisoned only inside the PLC-time window.
    assert abs(max(poisoned) - (-1.18)) <= 1e-4
    assert all(abs(v - (-1.2)) <= 1e-4 for v in clean)
