"""
test_hmi.py
What:  Tests for ot_bridge/hmi.py: its settings and what it shows when the PLC is away.
Core:  none
Shell: pytest test functions
"""

from ot_bridge import hmi
from ot_bridge.modbus_io import LocalStore, TcpStore


def test_hmi_has_its_port_and_period():
    """Purpose: Checks params.yaml gives the HMI the settings its start-up reads."""
    # NEGATIVE SPACE
    assert hmi.PARAMS.listen_port == 8081 and hmi.PARAMS.period_s > 0.0


def test_hmi_shows_a_lost_plc_and_recovers():
    """Purpose: Checks an unreachable PLC reads as not connected instead of stopping the poller."""
    state = hmi.CellState()
    state.update(TcpStore("127.0.0.1", port=1, timeout=0.2))
    # NEGATIVE SPACE
    assert state.snapshot()["connected"] is False
    state.update(LocalStore())
    # NEGATIVE SPACE
    assert state.snapshot()["connected"] is True
