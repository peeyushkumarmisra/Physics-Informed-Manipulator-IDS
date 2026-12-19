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
REG_QTARGET = PARAMS.reg_qtarget
COMMAND_REGISTERS = REG_QTARGET + DOF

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
    return int(value) & MODBUS.u16_max


def encode_angle(q):
    return _clip_u16(max(0, min(MODBUS.u16_max, int(round((float(q) + Q_OFFSET) * Q_SCALE)))))


def decode_angle(reg):
    return (int(reg) & MODBUS.u16_max) / Q_SCALE - Q_OFFSET


@dataclass
class CellCommand:
    seq: int = 0
    step: int = 0
    kind: int = KIND_IDLE
    duration_ms: int = 0
    context: int = 0
    gripper: int = 0
    passes: int = 0
    finished: int = 0
    q_target: np.ndarray = field(default_factory=lambda: np.zeros(DOF))

    def to_registers(self):
        regs = [0] * COMMAND_REGISTERS
        regs[REG_SEQ] = _clip_u16(self.seq)
        regs[REG_STEP] = _clip_u16(self.step)
        regs[REG_KIND] = _clip_u16(self.kind)
        regs[REG_DURATION_MS] = _clip_u16(min(self.duration_ms, MOVE_DURATION_MAX_MS))
        regs[REG_CONTEXT] = _clip_u16(self.context)
        regs[REG_GRIPPER] = _clip_u16(self.gripper)
        regs[REG_PASSES] = _clip_u16(self.passes)
        regs[REG_FINISHED] = _clip_u16(self.finished)
        target = np.asarray(self.q_target, dtype=float)
        for j in range(DOF):
            regs[REG_QTARGET + j] = encode_angle(target[j])
        return regs

    @classmethod
    def from_registers(cls, regs):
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
            q_target=target,
        )


def poison_registers(regs: List[int], joint_index: int, delta_rad: float):
    out = list(regs)
    out[REG_QTARGET + joint_index] = _clip_u16(
        max(
            0,
            min(MODBUS.u16_max, out[REG_QTARGET + joint_index] + int(round(delta_rad * Q_SCALE))),
        )
    )
    return out
