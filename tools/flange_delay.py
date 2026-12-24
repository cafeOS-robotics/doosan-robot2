"""Read-only: success rate vs fixed wait before the first read (no early polling)."""
import statistics, sys, time
import rclpy
from rclpy.node import Node
from dsr_msgs2.srv import FlangeSerialTransact
sys.path.insert(0, __import__('os').path.dirname(__file__))
from flange_bench import frame, crc_ok
rclpy.init(); node = Node('flange_delay')
tr = node.create_client(FlangeSerialTransact, '/dsr01/flange/serial_transact'); tr.wait_for_service(5.0)
def call(tx, exp, delay):
    f = tr.call_async(FlangeSerialTransact.Request(port=1, tx=list(tx), expected_size=exp, timeout_s=1.5, pre_read_delay_ms=delay))
    rclpy.spin_until_future_complete(node, f, timeout_sec=10.0); return f.result()
reqs = [frame(1, 3, 0, 1), frame(1, 3, 3, 1)]
for delay in (150, 200, 250, 300, 400):
    seq, lat, polls = '', [], []
    for i in range(20):
        r = call(reqs[i % 2], 7, delay)
        ok = r.success and crc_ok(bytes(r.rx))
        seq += 'O' if ok else '.'
        if ok: lat.append(r.read_ms); polls.append(r.empty_polls)
    med = f'{statistics.median(lat):.0f}' if lat else '-'
    print(f'wait {delay:3d} ms: {seq}  ok {seq.count("O")}/20  total read_ms median {med}  empty_polls {sum(polls)}', flush=True)
r = call(frame(1, 3, 290, 2), 9, 300); rx = bytes(r.rx)
print('present position raw:', rx.hex(' '), 'ok' if r.success and crc_ok(rx) else r.message)
if r.success and crc_ok(rx):
    w0, w1 = rx[3] << 8 | rx[4], rx[5] << 8 | rx[6]
    print('  low-word-first', w1 << 16 | w0, ' high-word-first', w0 << 16 | w1)
node.destroy_node(); rclpy.shutdown()
