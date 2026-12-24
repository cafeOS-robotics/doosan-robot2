"""Read-only flange X1 latency benchmark (no gripper motion).

Opens X1 once, then repeats Modbus FC 0x03 reads and records:
  write_ms  - time inside flange_serial_write (controller side)
  read_ms   - write return -> full response (controller side)
  call_ms   - ROS service round trip seen from this PC
"""
import statistics, sys, time
import rclpy
from rclpy.node import Node
from dsr_msgs2.srv import FlangeSerialOpen, FlangeSerialTransact

NS = '/dsr01/flange/'


def crc16(data: bytes) -> int:
    c = 0xFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c


def frame(dev, fc, addr, count):
    body = bytes([dev, fc, addr >> 8, addr & 0xFF, count >> 8, count & 0xFF])
    c = crc16(body)
    return body + bytes([c & 0xFF, c >> 8])


def crc_ok(rx: bytes) -> bool:
    if len(rx) < 4:
        return False
    c = crc16(rx[:-2])
    return rx[-2] == (c & 0xFF) and rx[-1] == (c >> 8)


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 100
    rclpy.init()
    node = Node('flange_bench')
    op = node.create_client(FlangeSerialOpen, NS + 'serial_open')
    tr = node.create_client(FlangeSerialTransact, NS + 'serial_transact')
    for cli in (op, tr):
        if not cli.wait_for_service(timeout_sec=5.0):
            print('service missing', cli.srv_name); return

    def call(cli, req):
        t = time.perf_counter()
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
        return fut.result(), (time.perf_counter() - t) * 1000

    r, ms = call(op, FlangeSerialOpen.Request(port=1, baudrate=57600))
    print(f'open: success={r.success} msg={r.message} ({ms:.1f} ms)')
    time.sleep(0.2)

    # 1) alternate two different registers so a stale (previous) reply is detected
    reqs = [('model', frame(1, 0x03, 0, 1)), ('fw_id', frame(1, 0x03, 3, 1))]
    rows, fails, values, diag = [], {}, {'model': set(), 'fw_id': set()}, []
    for i in range(n):
        name, tx = reqs[i % 2]
        req = FlangeSerialTransact.Request(port=1, tx=list(tx), expected_size=7, timeout_s=1.0)
        r, ms = call(tr, req)
        rx = bytes(r.rx)
        good = r.success and crc_ok(rx) and rx[:3] == b'\x01\x03\x02'
        val = (rx[3] << 8 | rx[4]) if good else None
        if good:
            values[name].add(val)
            if (name == 'model') != (val == 35074):
                good = False
                fails['mismatch(stale?)'] = fails.get('mismatch(stale?)', 0) + 1
        elif True:
            key = r.message if not r.success else 'crc/header'
            fails[key] = fails.get(key, 0) + 1
        if good:
            rows.append((r.write_ms, r.read_ms, ms))
        diag.append((name, good, r.read_ms, r.drained_bytes, r.empty_polls, len(rx)))
    print(f'\nalternating reads: {len(rows)}/{n} ok, failures={fails}, values={values}')
    print('  drained bytes total:', sum(d[3] for d in diag), ' empty polls median:', statistics.median(d[4] for d in diag))
    bad = [d for d in diag if not d[1]][:5]
    for d in bad:
        print('  fail sample: req=%s read_ms=%.1f drained=%d empty_polls=%d rx_len=%d' % (d[0], d[2], d[3], d[4], d[5]))
    if rows:
        for idx, name in enumerate(('write_ms', 'read_ms', 'call_ms')):
            v = sorted(x[idx] for x in rows)
            p95 = v[min(len(v) - 1, int(len(v) * 0.95))]
            print(f'  {name:8s} min {v[0]:7.1f}  median {statistics.median(v):7.1f}  p95 {p95:7.1f}  max {v[-1]:7.1f}')

    # 2) Present Position (addr 580 -> PDU 290, 2 regs) to learn 32-bit word order
    req = FlangeSerialTransact.Request(port=1, tx=list(frame(1, 0x03, 290, 2)), expected_size=9, timeout_s=1.0)
    r, ms = call(tr, req)
    rx = bytes(r.rx)
    print(f'\npresent position raw: {rx.hex(" ")} success={r.success} crc={crc_ok(rx)} read_ms={r.read_ms:.1f}')
    if r.success and crc_ok(rx) and len(rx) >= 9:
        w0, w1 = rx[3] << 8 | rx[4], rx[5] << 8 | rx[6]
        print(f'  low-word-first  -> {w1 << 16 | w0}')
        print(f'  high-word-first -> {w0 << 16 | w1}')
    node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
