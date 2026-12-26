"""One position command with grasp detection.

Measured on the real gripper (mode 5, pos P only, I = 0): when blocked, the steady
current is about 69 mA per pulse of position error and saturates at Goal Current.
Moving Status keeps In-Position = 1 even while blocked, so it is NOT used here.
A grasp is declared when the position error stays >= contact_error and the position
stops changing for contact_reads consecutive reads (a single in-motion current spike
gave a false contact on hardware).
"""
from dataclasses import dataclass
import time

from .core import GripperError
from .modbus import ModbusError
from .transport import TransportError


@dataclass
class MoveParams:
    tolerance: int = 3            # |goal - position| counted as reached [pulses]
    contact_error: int = 3        # error that counts as blocked [pulses]
    contact_reads: int = 2        # consecutive blocked reads needed
    still_band: int = 1           # position change still counted as "not moving" [pulses]
    min_stall_time: float = 0.8   # ignore stalls right after the write (motion start delay) [s]
    hold_offset: int = 10         # after a grasp, goal = contact + hold_offset (limits travel if it slips)
    timeout: float = 8.0          # [s]
    max_read_failures: int = 3


@dataclass
class MoveResult:
    outcome: str                  # reached | grasped | blocked | timeout | canceled | error
    position: int = 0
    current: int = 0
    message: str = ''

    @property
    def reached(self):
        return self.outcome == 'reached'

    @property
    def stalled(self):
        return self.outcome in ('grasped', 'blocked')

    @property
    def ok(self):
        return self.outcome in ('reached', 'grasped')


def execute_move(core, target, params=None, should_cancel=lambda: False, on_state=lambda s: None,
                 start=None):
    """start: a state just read by the caller (saves one ~230 ms flange read); None reads it."""
    p = params or MoveParams()
    comm_errors = (TransportError, ModbusError)
    if start is None:
        try:
            start = core.read_state()
        except comm_errors as e:
            return MoveResult('error', message=f'state read failed: {e}')
        on_state(start)
    if start.hw_error:
        return MoveResult('error', start.position, start.current, f'hardware error 0x{start.hw_error:02x}')
    if not start.torque:
        return MoveResult('error', start.position, start.current, 'torque is off')

    try:
        core.set_goal_position(target)
    except GripperError as e:
        return MoveResult('error', start.position, start.current, str(e))

    direction = 1 if target > start.position else -1
    t0 = time.monotonic()
    prev = start.position
    blocked = 0
    failures = 0
    last = start

    def stop_here(outcome, msg):
        try:
            core.set_goal_position(last.position)
        except GripperError as e:
            msg += f' (stop write failed: {e})'
        return MoveResult(outcome, last.position, last.current, msg)

    while True:
        if should_cancel():
            return stop_here('canceled', 'canceled, holding current position')
        if time.monotonic() - t0 > p.timeout:
            return stop_here('timeout', f'not settled within {p.timeout:.1f} s')
        try:
            st = core.read_state()
            failures = 0
        except comm_errors as e:
            failures += 1
            if failures >= p.max_read_failures:
                return MoveResult('error', last.position, last.current, f'state reads failing: {e}')
            continue
        last = st
        on_state(st)
        if st.hw_error:
            return MoveResult('error', st.position, st.current, f'hardware error 0x{st.hw_error:02x}')

        err = target - st.position
        if abs(err) <= p.tolerance:
            return MoveResult('reached', st.position, st.current, 'reached goal')

        still = abs(st.position - prev) <= p.still_band
        prev = st.position
        if err * direction >= p.contact_error and still and time.monotonic() - t0 >= p.min_stall_time:
            blocked += 1
        else:
            blocked = 0
        if blocked >= p.contact_reads:
            if direction > 0:
                hold = min(target, st.position + p.hold_offset)
                try:
                    core.set_goal_position(hold)
                except GripperError as e:
                    return MoveResult('grasped', st.position, st.current, f'grasped, hold write failed: {e}')
                return MoveResult('grasped', st.position, st.current,
                                  f'object between fingers, holding (goal {hold})')
            return stop_here('blocked', 'opening blocked')
