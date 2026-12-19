"""
modbus_map.py
What:  The Modbus register map shared by the PLC program, the robot gateway, the soft PLC, the IDS
       replica and the attacker: command and status registers, the run handshake, coils, and joint
       angles as 16-bit counts (q_counts = (q + offset) * scale).
Core:  _clip_u16, encode_angle, decode_angle, CellCommand, poison_registers
Shell: none
"""

from dataclasses import dataclass, field
from typing import List

import numpy as np
from testbed_params import load

PARAMS = load("ot_bridge", "modbus_map")
MODBUS = load("common", "modbus")
ROBOT = load("common", "robot")

DOF = ROBOT.dof
Q_SCALE = PARAMS.q_scale
Q_OFFSET = PARAMS.q_offset_rad

KIND_IDLE = PARAMS.kind_idle
KIND_MOVE = PARAMS.kind_move
KIND_DWELL = PARAMS.kind_dwell

REG_SEQ = PARAMS.reg_seq
REG_STEP = PARAMS.reg_step
REG_KIND = PARAMS.reg_kind
REG_DURATION_MS = PARAMS.reg_duration_ms
REG_CONTEXT = PARAMS.reg_context
REG_GRIPPER = PARAMS.reg_gripper
REG_PASSES = PARAMS.reg_passes
REG_FINISHED = PARAMS.reg_finished
REG_ELAPSED_MS = PARAMS.reg_elapsed_ms
REG_SEATS = PARAMS.reg_seats
REG_QTARGET = PARAMS.reg_qtarget
REG_RUN = PARAMS.reg_run
REG_RUN_REQUEST = PARAMS.reg_run_request
COMMAND_REGISTERS = REG_RUN + 1

COIL_RUN = PARAMS.coil_run
COIL_IDS_ALARM = PARAMS.coil_ids_alarm
COIL_SAFE_STOP = PARAMS.coil_safe_stop
COIL_COUNT = PARAMS.coil_count

STATUS_BASE = PARAMS.status_base
STATUS_HALTED = PARAMS.status_halted
STATUS_STEP_ACK = PARAMS.status_step_ack
STATUS_REFERENCE_SEQ = PARAMS.status_reference_seq
STATUS_REGISTERS = PARAMS.status_registers

MOVE_DURATION_MAX_MS = PARAMS.move_duration_max_ms


def _clip_u16(value):
    """
    Purpose:    Keeps a value inside one 16-bit register.
    Input:      value int-like.
    Output:     int, 0..65535.
    Complexity: O(1).
    Hazards:    Wraps instead of saturating; callers clamp first where it matters.
    """
    return int(value) & MODBUS.u16_max


def encode_angle(q):
    """
    Purpose:    Converts a joint angle to register counts.
    Input:      q float rad.
    Output:     int counts, clamped to 0..65535.
    Complexity: O(1).
    Hazards:    Angles outside the encodable range are clamped silently.
    """
    return _clip_u16(max(0, min(MODBUS.u16_max, int(round((float(q) + Q_OFFSET) * Q_SCALE)))))


def decode_angle(reg):
    """
    Purpose:    Converts register counts back to a joint angle.
    Input:      reg int counts.
    Output:     float rad.
    Complexity: O(1).
    Hazards:    Resolution is 1 / scale rad.
    """
    return (int(reg) & MODBUS.u16_max) / Q_SCALE - Q_OFFSET


# TYPED
@dataclass
class CellCommand:
    """
    One command block as the PLC writes it: sequence, step, kind, duration, context, gripper,
    passes, finished, program time in the step, seat count, the joint target and the run being
    executed.
    """

    seq: int = 0
    step: int = 0
    kind: int = KIND_IDLE
    duration_ms: int = 0
    context: int = 0
    gripper: int = 0
    passes: int = 0
    finished: int = 0
    elapsed_ms: int = 0
    seats: int = 0
    q_target: np.ndarray = field(default_factory=lambda: np.zeros(DOF))
    run: int = 0

    def to_registers(self):
        """
        Purpose:    Encodes the command into holding registers.
        Input:      None.
        Output:     list of int, COMMAND_REGISTERS long.
        Complexity: O(dof).
        Hazards:    The move duration and the step time are capped at the largest encodable values.
        """
        regs = [0] * COMMAND_REGISTERS
        regs[REG_SEQ] = _clip_u16(self.seq)
        regs[REG_STEP] = _clip_u16(self.step)
        regs[REG_KIND] = _clip_u16(self.kind)
        regs[REG_DURATION_MS] = _clip_u16(min(self.duration_ms, MOVE_DURATION_MAX_MS))
        regs[REG_CONTEXT] = _clip_u16(self.context)
        regs[REG_GRIPPER] = _clip_u16(self.gripper)
        regs[REG_PASSES] = _clip_u16(self.passes)
        regs[REG_FINISHED] = _clip_u16(self.finished)
        regs[REG_ELAPSED_MS] = _clip_u16(min(self.elapsed_ms, MODBUS.u16_max))
        regs[REG_SEATS] = _clip_u16(self.seats)
        target = np.asarray(self.q_target, dtype=float)
        for j in range(DOF):
            regs[REG_QTARGET + j] = encode_angle(target[j])
        regs[REG_RUN] = _clip_u16(self.run)
        return regs

    @classmethod
    def from_registers(cls, regs):
        """
        Purpose:    Decodes holding registers into a command.
        Input:      regs sequence of int, at least COMMAND_REGISTERS long.
        Output:     CellCommand.
        Complexity: O(dof).
        Hazards:    IndexError for short register lists.
        """
        target = np.array([decode_angle(regs[REG_QTARGET + j]) for j in range(DOF)])
        return cls(
            seq=regs[REG_SEQ],
            step=regs[REG_STEP],
            kind=regs[REG_KIND],
            duration_ms=regs[REG_DURATION_MS],
            context=regs[REG_CONTEXT],
            gripper=regs[REG_GRIPPER],
            passes=regs[REG_PASSES],
            finished=regs[REG_FINISHED],
            elapsed_ms=regs[REG_ELAPSED_MS],
            seats=regs[REG_SEATS],
            q_target=target,
            run=regs[REG_RUN],
        )


def poison_registers(regs: List[int], joint_index: int, delta_rad: float):
    """
    Purpose:    Shifts one joint target inside a register block, as the payload-poison attack does.
    Input:      regs list of int; joint_index int, 0-based; delta_rad float rad.
    Output:     list of int, a modified copy.
    Complexity: O(len(regs)).
    Hazards:    The shifted value is clamped to the register range.
    """
    out = list(regs)
    out[REG_QTARGET + joint_index] = _clip_u16(
        max(
            0,
            min(MODBUS.u16_max, out[REG_QTARGET + joint_index] + int(round(delta_rad * Q_SCALE))),
        )
    )
    return out
