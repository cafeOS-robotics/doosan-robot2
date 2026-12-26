"""RH-P12-RN(A) live command test over flange X1 (moves the gripper!).

Run only after the operator confirmed the work area is safe. Requires the
controller parameter flange_allow_write:=true.

Measures per command: write acknowledgement time, time until motion is seen,
time until the target is reached, and success / failure. A failed write is
NEVER resent; the goal position is read back to learn whether it applied.
"""
import json
import statistics
import sys
import time

import rclpy
from rclpy.node import Node
from dsr_msgs2.srv import FlangeSerialTransact

DEV = 1
SRV = '/dsr01/flange/serial_transact'
# control-table byte address -> Modbus PDU register = address // 2
REG = dict(model=0, torque=256, hw_error=259, op_mode=5, current_limit=19,
           goal_current=275, profile_acc=278, profile_vel=280, goal_pos=282,
           moving=285, present_current=287, present_pos=290, max_pos=24, min_pos=26)


def crc16(data):
    c = 0xFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c


def with_crc(body):
    c = crc16(body)
    return bytes(body) + bytes([c & 0xFF, c >> 8])


def crc_ok(rx):
    return len(rx) >= 4 and crc16(rx[:-2]) == (rx[-2] | rx[-1] << 8)


class Gripper:
    def __init__(self, node):
        self.node = node
        self.cli = node.create_client(FlangeSerialTransact, SRV)
        if not self.cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('flange service missing')

    def _call(self, tx, expected):
        fut = self.cli.call_async(FlangeSerialTransact.Request(port=1, tx=list(tx), expected_size=expected, timeout_s=1.0))
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=5.0)
        r = fut.result()
        if r is None:
            raise RuntimeError('service call timed out')
        return r

    def read(self, reg, count=1):
        tx = with_crc([DEV, 0x03, reg >> 8, reg & 0xFF, 0, count])
        r = self._call(tx, 5 + 2 * count)
        rx = bytes(r.rx)
        if not (r.success and crc_ok(rx) and rx[0] == DEV and rx[1] == 0x03 and rx[2] == 2 * count):
            raise RuntimeError(f'read {reg} failed: {r.message} {rx.hex(" ")}')
        return [rx[3 + 2 * i] << 8 | rx[4 + 2 * i] for i in range(count)]

    def read_u32(self, reg, signed=False):
        lo, hi = self.read(reg, 2)  # low word first (verified on hardware)
        v = hi << 16 | lo
        return v - (1 << 32) if signed and v & 0x80000000 else v

    def write_u16(self, reg, value):
        tx = with_crc([DEV, 0x06, reg >> 8, reg & 0xFF, value >> 8, value & 0xFF])
        t = time.perf_counter()
        r = self._call(tx, 8)
        ms = (time.perf_counter() - t) * 1000
        return r.success and bytes(r.rx) == tx, ms, r.message

    def write_u32(self, reg, value):
        lo, hi = value & 0xFFFF, (value >> 16) & 0xFFFF
        body = [DEV, 0x10, reg >> 8, reg & 0xFF, 0, 2, 4, lo >> 8, lo & 0xFF, hi >> 8, hi & 0xFF]
        tx = with_crc(body)
        t = time.perf_counter()
        r = self._call(tx, 8)
        ms = (time.perf_counter() - t) * 1000
        rx = bytes(r.rx)
        ok = r.success and crc_ok(rx) and rx[:6] == bytes([DEV, 0x10, reg >> 8, reg & 0xFF, 0, 2])
        return ok, ms, r.message


def state(g):
    s = {}
    s['torque'] = g.read(REG['torque'])[0] & 0xFF
    s['hw_error'] = g.read(REG['hw_error'])[0] & 0xFF
    s['op_mode'] = g.read(REG['op_mode'])[0] >> 8          # addr 11 = high byte of word 5
    s['current_limit'] = g.read(REG['current_limit'])[0]
    s['goal_current'] = g.read(REG['goal_current'])[0]
    s['profile_acc'] = g.read_u32(REG['profile_acc'])
    s['profile_vel'] = g.read_u32(REG['profile_vel'])
    s['min_pos'] = g.read_u32(REG['min_pos'])
    s['max_pos'] = g.read_u32(REG['max_pos'])
    s['goal_pos'] = g.read_u32(REG['goal_pos'], True)
    s['present_pos'] = g.read_u32(REG['present_pos'], True)
    return s


def move_and_measure(g, target, tol=15, timeout=6.0):
    """Write goal position, then poll present position until reached."""
    start_pos = g.read_u32(REG['present_pos'], True)
    t0 = time.perf_counter()
    ok, ack_ms, msg = g.write_u32(REG['goal_pos'], target)
    res = dict(target=target, start=start_pos, ack_ok=ok, ack_ms=round(ack_ms, 1), msg=msg)
    if not ok:
        try:  # never resend: learn whether it applied
            res['goal_readback'] = g.read_u32(REG['goal_pos'], True)
        except Exception as e:
            res['goal_readback'] = f'unknown ({e})'
        res['success'] = False
        return res
    motion_s = reach_s = None
    last = start_pos
    polls = 0
    while time.perf_counter() - t0 < timeout:
        try:
            pos = g.read_u32(REG['present_pos'], True)
        except Exception:
            res['read_fail'] = res.get('read_fail', 0) + 1
            continue
        polls += 1
        now = time.perf_counter() - t0
        if motion_s is None and abs(pos - start_pos) > 5:
            motion_s = now
        last = pos
        if abs(pos - target) <= tol:
            reach_s = now
            break
    res.update(final=last, polls=polls,
               motion_s=None if motion_s is None else round(motion_s, 3),
               reach_s=None if reach_s is None else round(reach_s, 3),
               success=reach_s is not None)
    return res


def main():
    cycles = int(sys.argv[1]) if len(sys.argv) > 1 else 10
    close_target = int(sys.argv[2]) if len(sys.argv) > 2 else 740
    rclpy.init()
    node = Node('gripper_cycle_test')
    g = Gripper(node)
    model = g.read(REG['model'])[0]
    assert model == 35074, f'unexpected model {model}'
    before = state(g)
    print('initial state:', json.dumps(before))
    if before['hw_error']:
        print('hardware error set, abort'); return
    if before['op_mode'] != 5:
        print('not current-based position mode, abort'); return
    if not (before['min_pos'] <= close_target <= before['max_pos']):
        print('close target outside position limits, abort'); return

    restore = []
    if before['goal_current'] == 0:
        ok, _, _ = g.write_u16(REG['goal_current'], 300)
        print('goal current 0 -> 300 mA:', ok)
        restore.append(('goal_current', 0))
    if before['torque'] != 1:
        ok, _, _ = g.write_u16(REG['torque'], 1)
        print('torque on:', ok)
        if not ok:
            print('torque write not acknowledged, abort (no resend)'); return

    results = []
    targets = [0] + [close_target if i % 2 == 0 else 0 for i in range(2 * cycles)]
    for tgt in targets:
        r = move_and_measure(g, tgt)
        results.append(r)
        print(json.dumps(r))
        if not r['ack_ok']:
            print('write not acknowledged: stopping the sequence (no blind replay)')
            break

    # burst: back-to-back writes without waiting for motion (command rate)
    burst = []
    for i in range(10):
        ok, ms, _ = g.write_u32(REG['goal_pos'], 100 if i % 2 else 0)
        burst.append((ok, ms))
    time.sleep(1.5)

    # restore: open, original torque / goal current
    final_open = move_and_measure(g, 0)
    for key, val in restore:
        g.write_u16(REG[key], val)
    if before['torque'] != 1:
        g.write_u16(REG['torque'], before['torque'])
    after = state(g)

    moves = results[1:]  # first entry only homes to open
    ok_moves = [m for m in moves if m['success']]
    print('\n=== summary ===')
    print(f'moves: {len(ok_moves)}/{len(moves)} reached target')
    if ok_moves:
        for k in ('ack_ms', 'motion_s', 'reach_s'):
            v = [m[k] for m in ok_moves if m[k] is not None]
            if v:
                print(f'  {k:9s} min {min(v):.3f} median {statistics.median(v):.3f} max {max(v):.3f}')
        per_cycle = [m['reach_s'] for m in ok_moves]
        print(f'  one open/close cycle ~ {2 * statistics.median(per_cycle):.2f} s (incl. confirmation reads)')
    bok = [ms for ok, ms in burst if ok]
    print(f'burst writes: {len(bok)}/{len(burst)} acknowledged, median {statistics.median(bok) if bok else float("nan"):.0f} ms each'
          f' -> ~{1000 / statistics.median(bok):.1f} commands/s' if bok else '')
    print('final open move:', json.dumps(final_open))
    print('state after restore:', json.dumps(after))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
