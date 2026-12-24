"""Read-only: success rate vs idle gap between Modbus requests over flange X1."""
import statistics, sys, time
import rclpy
from rclpy.node import Node
from dsr_msgs2.srv import FlangeSerialTransact
sys.path.insert(0, __import__('os').path.dirname(__file__))
from flange_bench import frame, crc_ok

rclpy.init(); node = Node('flange_gap')
tr = node.create_client(FlangeSerialTransact, '/dsr01/flange/serial_transact'); tr.wait_for_service(5.0)
def call(tx, exp):
    f = tr.call_async(FlangeSerialTransact.Request(port=1, tx=list(tx), expected_size=exp, timeout_s=1.0))
    rclpy.spin_until_future_complete(node, f, timeout_sec=10.0); return f.result()
reqs = [frame(1, 3, 0, 1), frame(1, 3, 3, 1)]
for gap in (0, 100, 200, 300, 500):
    seq, lat = '', []
    for i in range(20):
        time.sleep(gap / 1000)
        r = call(reqs[i % 2], 7)
        ok = r.success and crc_ok(bytes(r.rx))
        seq += 'O' if ok else '.'
        if ok: lat.append(r.read_ms)
    med = f'{statistics.median(lat):.0f}' if lat else '-'
    print(f'gap {gap:3d} ms: {seq}  ok {seq.count("O")}/20  read_ms median {med}')
r = call(frame(1, 3, 290, 2), 9); time.sleep(0.5)
r = call(frame(1, 3, 290, 2), 9); rx = bytes(r.rx)
print('present position raw:', rx.hex(' '), 'ok' if r.success and crc_ok(rx) else r.message)
if r.success and crc_ok(rx):
    w0, w1 = rx[3] << 8 | rx[4], rx[5] << 8 | rx[6]
    print('  low-word-first', w1 << 16 | w0, ' high-word-first', w0 << 16 | w1)
node.destroy_node(); rclpy.shutdown()
