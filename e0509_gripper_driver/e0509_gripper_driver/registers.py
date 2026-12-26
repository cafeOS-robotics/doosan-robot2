"""RH-P12-RN(A) control table mapped to Modbus holding registers.

Modbus register = control-table byte address // 2. Inside one register the even
address is the low byte and the odd address the high byte (verified on hardware:
Torque Enable 512 = low byte of reg 256, Operating Mode 11 = high byte of reg 5).
32-bit values span two registers, low word first (verified).
"""
from dataclasses import dataclass, field
import time

MODEL_NUMBER = 35074          # RH-P12-RN(A)
OP_MODE_CURRENT_BASED_POSITION = 5

# EEPROM area (write only with torque off)
REG_MODEL = 0                 # addr 0
REG_OP_MODE = 5               # addr 11 = high byte
REG_CURRENT_LIMIT = 19        # addr 38
REG_MAX_POS = 24              # addr 48, u32
REG_MIN_POS = 26              # addr 52, u32

# RAM area
REG_TORQUE = 256              # addr 512 = low byte
REG_HW_ERROR = 259            # addr 518 = low byte
REG_POS_P_GAIN = 266          # addr 532 (I = 265, D = 264 read 0 on our unit)
REG_GOAL_CURRENT = 275        # addr 550, s16 mA
REG_PROFILE_ACC = 278         # addr 556, u32
REG_PROFILE_VEL = 280         # addr 560, u32
REG_GOAL_POS = 282            # addr 564, s32
REG_MOVING = 285              # addr 570 low = Moving, 571 high = Moving Status
REG_PRESENT_PWM = 286         # addr 572, s16
REG_PRESENT_CURRENT = 287     # addr 574, s16 mA
REG_PRESENT_VEL = 288         # addr 576, s32
REG_PRESENT_POS = 290         # addr 580, s32
REG_VOLTAGE = 296             # addr 592, 0.1 V
REG_TEMPERATURE = 297         # addr 594 = low byte, degC

# One FC03 read of 256..297 returns every state value above (~243 ms on flange X1).
STATE_START = 256
STATE_COUNT = 42


def s16(v):
    return v - 0x10000 if v & 0x8000 else v


def u32(lo, hi):
    return (hi << 16) | lo


def s32(lo, hi):
    v = u32(lo, hi)
    return v - 0x100000000 if v & 0x80000000 else v


def split_u32(v):
    v &= 0xFFFFFFFF
    return v & 0xFFFF, v >> 16


@dataclass
class GripperState:
    torque: bool = False
    hw_error: int = 0
    goal_current: int = 0
    profile_acc: int = 0
    profile_vel: int = 0
    goal_position: int = 0
    moving: int = 0
    moving_status: int = 0
    pwm: int = 0
    current: int = 0
    velocity: int = 0
    position: int = 0
    voltage: float = 0.0
    temperature: int = 0
    stamp: float = field(default_factory=time.monotonic)

    @classmethod
    def from_block(cls, v):
        """Decode the STATE_START..STATE_START+STATE_COUNT register block."""
        if len(v) != STATE_COUNT:
            raise ValueError(f'expected {STATE_COUNT} registers, got {len(v)}')

        def r(reg):
            return v[reg - STATE_START]

        return cls(
            torque=bool(r(REG_TORQUE) & 0xFF),
            hw_error=r(REG_HW_ERROR) & 0xFF,
            goal_current=s16(r(REG_GOAL_CURRENT)),
            profile_acc=u32(r(REG_PROFILE_ACC), r(REG_PROFILE_ACC + 1)),
            profile_vel=u32(r(REG_PROFILE_VEL), r(REG_PROFILE_VEL + 1)),
            goal_position=s32(r(REG_GOAL_POS), r(REG_GOAL_POS + 1)),
            moving=r(REG_MOVING) & 0xFF,
            moving_status=r(REG_MOVING) >> 8,
            pwm=s16(r(REG_PRESENT_PWM)),
            current=s16(r(REG_PRESENT_CURRENT)),
            velocity=s32(r(REG_PRESENT_VEL), r(REG_PRESENT_VEL + 1)),
            position=s32(r(REG_PRESENT_POS), r(REG_PRESENT_POS + 1)),
            voltage=r(REG_VOLTAGE) * 0.1,
            temperature=r(REG_TEMPERATURE) & 0xFF,
        )
