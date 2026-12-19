"""
modbus_attacks.py
What:  Attacks on the Modbus command block: setpoint attacks from the attack library applied to the
       joint targets, payload-context poisoning, and freezing or replaying whole register blocks.
Core:  PayloadPoison, BlockAttack, ModbusAttacker.transform, ModbusAttacker._apply_block,
       attacker_from_scenario
Shell: none
"""

from dataclasses import dataclass

import numpy as np

from ids_attacks.library import AttackSchedule, DOF, Truth
from ot_bridge.modbus_map import CellCommand, REG_CONTEXT, REG_RUN, REG_SEQ
from testbed_params import load

PARAMS = load("ot_bridge", "modbus_attacks")
MODBUS = load("common", "modbus")
NUMERICS = load("common", "numerics")


# TYPED
@dataclass(frozen=True)
class PayloadPoison:
    """Forces the payload context register to a value for a while."""

    event_id: int
    start: float
    duration: float
    value: int

    def active(self, t):
        """
        Purpose:    Tells whether the poison applies at time t.
        Input:      t float s.
        Output:     bool.
        Complexity: O(1).
        Hazards:    None.
        """
        return self.start <= t < self.start + self.duration


# TYPED
@dataclass(frozen=True)
class BlockAttack:
    """Freezes or replays the whole command block for a while."""

    event_id: int
    kind: str
    start: float
    duration: float
    period: float = PARAMS.block_period_s

    def active(self, t):
        """
        Purpose:    Tells whether the block attack applies at time t.
        Input:      t float s.
        Output:     bool.
        Complexity: O(1).
        Hazards:    None.
        """
        return self.start <= t < self.start + self.duration


def _payload_truth(event_id):
    """
    Purpose:    Ground truth for a payload-poison sample.
    Input:      event_id int.
    Output:     Truth.
    Complexity: O(dof).
    Hazards:    None.
    """
    return Truth(True, "payload_poison", (False,) * DOF, 0.0, event_id)


def _block_truth(attack):
    """
    Purpose:    Ground truth for a frozen or replayed sample.
    Input:      attack BlockAttack.
    Output:     Truth.
    Complexity: O(dof).
    Hazards:    None.
    """
    return Truth(True, f"modbus_{attack.kind}", (False,) * DOF, 0.0, attack.event_id)


class ModbusAttacker:
    """Rewrites the command registers the robot reads, as the attacker proxy forwards them."""

    def __init__(self, schedule=None, payload=None, block=None):
        """
        Purpose:    Sets the attacks and the replay recording window (one period before the block
                    attack).
        Input:      schedule AttackSchedule or None; payload PayloadPoison or None; block
                    BlockAttack or None.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self._schedule = schedule if schedule is not None else AttackSchedule()
        self._payload = payload
        self._block = block
        self._frozen = None
        self._record = []
        self._record_window = (block.start - block.period, block.start) if block else None

    def reset(self):
        """
        Purpose:    Forgets the freeze and replay state for a new PLC run, so an attack keyed to
                    run time starts afresh.
        Input:      None.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self._frozen = None
        self._record = []

    def transform(self, t, registers):
        """
        Purpose:    Gives the registers to forward at time t and their ground truth.
        Input:      t float s; registers sequence of int.
        Output:     (list of int, Truth).
        Complexity: O(registers + history).
        Hazards:    A block attack overrides the setpoint and payload attacks while it is active.
        """
        registers = list(registers)
        if self._block is not None and self._block.kind == "replay":
            if self._record_window[0] <= t < self._block.start:
                self._record.append((t, list(registers)))
        if self._block is not None and self._block.active(t):
            return self._apply_block(t, registers)
        self._frozen = None
        command = CellCommand.from_registers(registers)
        q2, _v, _a, truth = self._schedule.apply(t, command.q_target, np.zeros(DOF), np.zeros(DOF))
        command.q_target = np.asarray(q2, dtype=float)
        out = command.to_registers()
        if self._payload is not None and self._payload.active(t):
            out[REG_CONTEXT] = int(self._payload.value) & MODBUS.u16_max
            if not truth.attack_active:
                truth = _payload_truth(self._payload.event_id)
        return out, truth

    def _apply_block(self, t, registers):
        """
        Purpose:    Freezes the first block seen, or loops the recorded window.
        Input:      t float s; registers list of int.
        Output:     (list of int, Truth).
        Complexity: O(recorded samples).
        Hazards:    A replay with nothing recorded forwards the live registers.
        """
        if self._block.kind == "freeze":
            if self._frozen is None:
                self._frozen = list(registers)
            return self._heartbeat(self._frozen, registers), _block_truth(self._block)
        if self._block.kind == "replay" and self._record:
            tau = t - self._block.start
            period = max(self._block.period, NUMERICS.eps)
            base = self._record[0][0]
            target = base + (tau % period)
            chosen = self._record[0][1]
            for stamp, regs in self._record:
                if stamp <= target:
                    chosen = regs
                else:
                    break
            return self._heartbeat(chosen, registers), _block_truth(self._block)
        return list(registers), _block_truth(self._block)

    @staticmethod
    def _heartbeat(held, live):
        """
        Purpose:    Copies the frozen or replayed block but keeps the live scan counter and run id,
                    so a watcher of the raw stream still sees it advance and the robot does not
                    stall on a repeated sequence number.
        Input:      held list of int, the block to forward; live sequence of int, this scan.
        Output:     list of int.
        Complexity: O(registers).
        Hazards:    None.
        """
        out = list(held)
        out[REG_SEQ] = live[REG_SEQ]
        out[REG_RUN] = live[REG_RUN]
        return out


def attacker_from_scenario(scenario):
    """
    Purpose:    Builds the attacker from a scenario's setpoint and Modbus attacks.
    Input:      scenario Scenario or any object with attacks and modbus_attacks.
    Output:     ModbusAttacker.
    Complexity: O(attacks).
    Hazards:    Only the last payload and the last block attack are kept.
    """
    schedule = AttackSchedule(list(getattr(scenario, "attacks", ()) or ()))
    payload = None
    block = None
    for i, spec in enumerate(getattr(scenario, "modbus_attacks", ()) or (), start=1):
        kind = spec["kind"]
        if kind == "payload_poison":
            payload = PayloadPoison(
                spec.get("id", i), spec["start"], spec["duration"], int(spec.get("value", 0))
            )
        elif kind in ("modbus_freeze", "modbus_replay"):
            block = BlockAttack(
                spec.get("id", i),
                kind.split("_", 1)[1],
                spec["start"],
                spec["duration"],
                spec.get("period", PARAMS.block_period_s),
            )
    return ModbusAttacker(schedule=schedule, payload=payload, block=block)
