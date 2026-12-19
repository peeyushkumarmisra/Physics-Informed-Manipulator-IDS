"""
test_soft_plc.py
What:  Tests for ot_bridge/soft_plc.py.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import numpy as np

from ids_experiments.sequencer import shuttle_program
from ot_bridge.modbus_io import LocalStore, read_command
from ot_bridge.modbus_map import (
    COIL_IDS_ALARM,
    COIL_SAFE_STOP,
    COMMAND_REGISTERS,
    REG_RUN_REQUEST,
)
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


def _request_run(store, run=1):
    """Purpose: Asks the PLC for a run, as the gateway does."""
    store.write_holding(REG_RUN_REQUEST, [run])


def test_soft_plc_writes_a_fresh_sequence_each_scan():
    """Purpose: Checks soft plc writes a fresh sequence each scan."""
    store = LocalStore()
    plc = PlcCore(START, _program(), passes=1)
    seqs = []
    for _ in range(50):
        command = plc.scan(store)
        seqs.append(command.seq)
        # NEGATIVE SPACE
        assert len(store.read_holding(0, COMMAND_REGISTERS)) == COMMAND_REGISTERS
    # NEGATIVE SPACE
    assert seqs == list(range(1, 51))


def test_alarm_coil_pauses_the_plc_and_asserts_safe_stop():
    """Purpose: Checks the alarm freezes the clock, repeats the command and safe-stops."""
    store = LocalStore()
    plc = PlcCore(START, _program(), passes=0)
    _request_run(store)
    for _ in range(500):
        last = plc.scan(store)
    clock_before = plc.clock
    store.write_coil(COIL_IDS_ALARM, True)
    for _ in range(300):
        command = plc.scan(store)
    # NEGATIVE SPACE
    assert plc.paused
    # NEGATIVE SPACE
    assert store.read_coil(COIL_SAFE_STOP)
    # NEGATIVE SPACE: a paused scan repeats the last command before the alarm (bar the seq).
    assert command.kind == last.kind and command.step == last.step
    assert np.array_equal(command.q_target, last.q_target)
    # NEGATIVE SPACE
    assert abs(plc.clock - clock_before) < 1e-12
    store.write_coil(COIL_IDS_ALARM, False)
    plc.scan(store)
    # NEGATIVE SPACE
    assert not plc.paused and not store.read_coil(COIL_SAFE_STOP)
    # NEGATIVE SPACE
    assert plc.clock > clock_before


def test_soft_plc_completes_the_program():
    """Purpose: Checks soft plc completes the program."""
    store = LocalStore()
    plc = PlcCore(START, _program(), passes=1)
    _request_run(store)
    for _ in range(6000):
        plc.scan(store)
    # NEGATIVE SPACE
    assert plc.finished
    # NEGATIVE SPACE
    assert read_command(store).finished == 1
