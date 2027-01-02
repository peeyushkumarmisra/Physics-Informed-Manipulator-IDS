"""
test_modbus_io.py
What:  Tests for ot_bridge/modbus_io.py.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import numpy as np
import pytest

from ot_bridge import modbus_io as mio
from ot_bridge.modbus_map import CellCommand, COIL_IDS_ALARM, COIL_SAFE_STOP, KIND_MOVE


def _command():
    """Purpose: Builds a sample cell command."""
    return CellCommand(
        seq=5,
        step=3,
        kind=KIND_MOVE,
        duration_ms=4000,
        context=1,
        gripper=1,
        q_target=np.array([0.1, -0.2, 0.3, -1.2, 0.0, 0.8, 0.05]),
    )


def test_local_store_command_round_trip():
    """Purpose: Checks local store command round trip."""
    store = mio.LocalStore()
    command = _command()
    mio.write_command(store, command)
    back = mio.read_command(store)
    # NEGATIVE SPACE
    assert back.step == 3 and back.kind == KIND_MOVE and back.context == 1
    # NEGATIVE SPACE
    assert np.abs(back.q_target - command.q_target).max() <= 1e-4


def test_local_store_coils_and_status():
    """Purpose: Checks local store coils and status."""
    store = mio.LocalStore()
    store.write_coil(COIL_IDS_ALARM, True)
    store.write_coil(COIL_SAFE_STOP, False)
    # NEGATIVE SPACE
    assert store.read_coil(COIL_IDS_ALARM) and not store.read_coil(COIL_SAFE_STOP)
    mio.write_status(store, halted=True, step_ack=7, reference_seq=123)
    status = mio.read_status(store)
    # NEGATIVE SPACE
    assert status["halted"] and status["step_ack"] == 7 and status["reference_seq"] == 123


def test_context_store_matches_local_store():
    """Purpose: Checks context store matches local store."""
    local = mio.LocalStore()
    context = mio.ContextStore()
    command = _command()
    mio.write_command(local, command)
    mio.write_command(context, command)
    # NEGATIVE SPACE
    assert local.read_holding(0, 24) == context.read_holding(0, 24)
    context.write_coil(COIL_SAFE_STOP, True)
    # NEGATIVE SPACE
    assert context.read_coil(COIL_SAFE_STOP)


def test_tcp_store_reports_an_unreachable_plc_as_ioerror():
    """Purpose: Checks a refused connection reaches the callers as the error they handle."""
    store = mio.TcpStore("127.0.0.1", port=1, timeout=0.2)
    store.connect()
    # NEGATIVE SPACE
    with pytest.raises(IOError):
        store.read_holding(0, 1)
    # NEGATIVE SPACE
    with pytest.raises(IOError):
        store.write_coil(COIL_IDS_ALARM, True)
    store.close()
