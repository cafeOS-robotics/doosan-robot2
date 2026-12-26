"""Register access with the project's write policy.

A write whose acknowledgement is missing or wrong is never resent: the register is
read back once and the write counts as done only if the value matches.
"""
import threading

from . import modbus
from . import registers as R
from .transport import TransportError


class GripperError(Exception):
    pass


class WriteUnconfirmed(GripperError):
    pass


class GripperCore:
    def __init__(self, transport, device_id=1):
        self.t = transport
        self.dev = device_id
        self._lock = threading.Lock()

    def _tx(self, tx, expected):
        with self._lock:
            return self.t.transact(tx, expected)

    # raw access -----------------------------------------------------------------
    def read(self, start, count):
        rx = self._tx(modbus.read_request(self.dev, start, count), modbus.read_response_size(count))
        return modbus.parse_read_response(self.dev, count, rx)

    def write_u16(self, reg, value):
        tx = modbus.write_single_request(self.dev, reg, value)
        modbus.parse_write_single_response(self.dev, tx, self._tx(tx, 8))

    def write_u32(self, reg, value):
        lo, hi = R.split_u32(value)
        tx = modbus.write_multiple_request(self.dev, reg, [lo, hi])
        modbus.parse_write_multiple_response(self.dev, reg, 2, self._tx(tx, 8))

    def read_u32(self, reg, signed=False):
        lo, hi = self.read(reg, 2)
        return R.s32(lo, hi) if signed else R.u32(lo, hi)

    def _write_checked(self, write, readback, expected, what):
        try:
            write()
            return
        except (TransportError, modbus.ModbusError) as e:
            first = e
        try:
            got = readback()
        except (TransportError, modbus.ModbusError) as e:
            raise WriteUnconfirmed(f'{what}: write failed ({first}), read-back failed ({e})') from e
        if got != expected:
            raise WriteUnconfirmed(f'{what}: write failed ({first}), register holds {got}')

    # typed access ---------------------------------------------------------------
    def identify(self):
        return dict(
            model=self.read(R.REG_MODEL, 1)[0],
            op_mode=self.read(R.REG_OP_MODE, 1)[0] >> 8,
            current_limit=self.read(R.REG_CURRENT_LIMIT, 1)[0],
            max_position=self.read_u32(R.REG_MAX_POS),
            min_position=self.read_u32(R.REG_MIN_POS),
        )

    def read_state(self):
        return R.GripperState.from_block(self.read(R.STATE_START, R.STATE_COUNT))

    def set_torque(self, on):
        v = 1 if on else 0
        self._write_checked(lambda: self.write_u16(R.REG_TORQUE, v),
                            lambda: self.read(R.REG_TORQUE, 1)[0] & 0xFF, v, 'torque')

    def set_goal_current(self, ma):
        ma = int(ma)
        self._write_checked(lambda: self.write_u16(R.REG_GOAL_CURRENT, ma & 0xFFFF),
                            lambda: R.s16(self.read(R.REG_GOAL_CURRENT, 1)[0]), ma, 'goal current')

    def set_profile_acceleration(self, v):
        v = int(v)
        self._write_checked(lambda: self.write_u32(R.REG_PROFILE_ACC, v),
                            lambda: self.read_u32(R.REG_PROFILE_ACC), v, 'profile acceleration')

    def set_goal_position(self, pulse):
        pulse = int(pulse)
        self._write_checked(lambda: self.write_u32(R.REG_GOAL_POS, pulse),
                            lambda: self.read_u32(R.REG_GOAL_POS, signed=True), pulse, 'goal position')
