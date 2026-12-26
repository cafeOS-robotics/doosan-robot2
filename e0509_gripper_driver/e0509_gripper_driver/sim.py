"""In-process RH-P12-RN(A) Modbus slave for tests and RViz demos without hardware.

Rough physics tuned to what the real unit showed: ~460 pulses/s travel, settles one
pulse short in free space (~70 mA), current = 69 mA/pulse of error clamped at Goal
Current when blocked by an object.
"""
import threading
import time

from . import modbus
from . import registers as R
from .transport import Transport, TransportError

SPEED = 460.0          # pulses/s
MA_PER_PULSE = 69.0
COMPLIANCE = 0.02      # object squeeze, pulses per mA


class SimGripperTransport(Transport):
    def __init__(self, device_id=1, object_position=None, latency_s=0.24, time_scale=1.0,
                 clock=time.monotonic):
        self.dev = device_id
        self.object_position = object_position
        self.latency_s = latency_s
        self.time_scale = time_scale
        self.clock = clock
        self.regs = [0] * 400
        self.pos = 0.0
        self._t = clock()
        self._lock = threading.Lock()
        self.regs[R.REG_MODEL] = R.MODEL_NUMBER
        self.regs[R.REG_OP_MODE] = R.OP_MODE_CURRENT_BASED_POSITION << 8
        self.regs[R.REG_CURRENT_LIMIT] = 661      # our unit reads 661
        self._set_u32(R.REG_MAX_POS, 1150)
        self._set_u32(R.REG_MIN_POS, 0)
        self.regs[R.REG_POS_P_GAIN] = 193
        self.regs[R.REG_GOAL_CURRENT] = 661
        self._set_u32(R.REG_PROFILE_ACC, 3447)
        self.regs[R.REG_MOVING] = 0x31 << 8
        self.regs[R.REG_VOLTAGE] = 238
        self.regs[R.REG_TEMPERATURE] = 40
        self.unsupported_calls = 0

    def _set_u32(self, reg, v):
        self.regs[reg], self.regs[reg + 1] = R.split_u32(int(v))

    def _get_s32(self, reg):
        return R.s32(self.regs[reg], self.regs[reg + 1])

    def _step(self):
        now = self.clock()
        dt = (now - self._t) * self.time_scale
        self._t = now
        goal = self._get_s32(R.REG_GOAL_POS)
        torque = self.regs[R.REG_TORQUE] & 0xFF
        gc = abs(R.s16(self.regs[R.REG_GOAL_CURRENT]))
        obj = self.object_position
        desired = self.pos
        if torque:
            desired = float(goal)
            if obj is not None and goal > obj:
                desired = min(goal, obj + gc * COMPLIANCE)
            step = SPEED * dt
            if abs(desired - self.pos) <= step:
                self.pos = desired
            else:
                self.pos += step if desired > self.pos else -step
        p = int(round(self.pos))
        err = goal - p
        blocked = bool(torque) and obj is not None and goal > obj and p >= obj
        moving = bool(torque) and abs(desired - self.pos) > 0.5 if torque else False
        if not torque:
            cur = 0
        elif moving:
            cur = min(gc, 300) * (1 if err > 0 else -1)
        elif blocked:
            cur = max(-gc, min(gc, MA_PER_PULSE * err))
        else:
            cur = 70 if err >= 0 else -70      # holding friction in free space
        self._set_u32(R.REG_PRESENT_POS, p)
        self.regs[R.REG_PRESENT_CURRENT] = int(cur) & 0xFFFF
        self.regs[R.REG_MOVING] = (0x31 << 8) | (1 if moving else 0)
        self._set_u32(R.REG_PRESENT_VEL, 0 if not moving else (100 if err > 0 else -100))

    def transact(self, tx, expected):
        if self.latency_s:
            time.sleep(self.latency_s)
        tx = bytes(tx)
        with self._lock:
            self._step()
            if not modbus.crc_ok(tx) or tx[0] != self.dev:
                raise TransportError('no reply (bad frame)')
            fc = tx[1]
            reg = tx[2] << 8 | tx[3]
            if fc == 0x03:
                n = tx[4] << 8 | tx[5]
                body = [self.dev, 0x03, 2 * n]
                for i in range(n):
                    v = self.regs[reg + i]
                    body += [v >> 8, v & 0xFF]
                return modbus.with_crc(body)
            if fc == 0x06:
                self.regs[reg] = tx[4] << 8 | tx[5]
                return tx
            if fc == 0x10:
                n = tx[4] << 8 | tx[5]
                for i in range(n):
                    self.regs[reg + i] = tx[7 + 2 * i] << 8 | tx[8 + 2 * i]
                return modbus.with_crc(tx[:6])
            self.unsupported_calls += 1
            raise TransportError('no reply (function not supported)')
