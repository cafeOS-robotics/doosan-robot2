#!/usr/bin/env python3
"""Vertical straight-line descent of the tool with external-torque collision watch.

MOVES THE ARM. Run only after the operator has confirmed on site that the work area is
clear and the e-stop is in reach.

Keeps the current flange x, y and orientation and moves only z (move_line, base frame):
first fast to `--slow-from` mm above the target, then slowly to the target. While moving,
/dsr01/state/joint_load is turned into one number: the vertical force at the fingertip.
Per sample the URDF tool weight torque is removed from the external torque of the moving
joints among J2, J3, J5 (a still joint reads exactly 0 and is skipped), and the residuals
are projected on the torque a unit upward tip force would make. Smoothed over 0.2 s and
compared with its median over the first steady part of each segment, a change above
`--threshold` N sends a quick stop. Everything is logged to a CSV.

Free descent at 30 mm/s (2026-12-26): about -2.3..+1.1 N, +3.5 N when J2 starts moving.

  xacro .../e0509_rh_p12_rn_a.urdf.xacro > /tmp/full.urdf
  python3 tools/descend_test.py out.csv --flange-z 154.9 --urdf /tmp/full.urdf [--dry-run]
"""
import argparse
import csv
import sys
import threading
import time
from collections import deque

import numpy as np
import rclpy
from urdf_parser_py.urdf import URDF
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data

from dsr_msgs2.msg import JointLoad
from dsr_msgs2.srv import CheckMotion, GetCurrentPosx, MoveLine, MoveStop

sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
import gravity_match as gm  # noqa: E402

NS = '/dsr01'
WATCH = (1, 2, 4)            # J2, J3, J5 (0-based)
MIN_FLANGE_Z = 140.0         # hard floor for this test [mm, base frame]
ARM = {'base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6'}
TIP = 0.0349                 # closed fingertip beyond gripper_tcp along the tool axis [m]


def tip_force(qdeg, ext):
    """Upward fingertip force [N] from the external torque of the moving watched joints."""
    q = {f'joint_{i + 1}': np.radians(qdeg[i]) for i in range(6)}
    for f in ('rh_r1', 'rh_r2', 'rh_l1', 'rh_l2'):
        q[f] = 1.1192
    T, jf = gm.fk(q)
    bare, _ = gm.gravity(q, lambda l: l in ARM)
    full, _ = gm.gravity(q)
    tip = T['gripper_tcp'][:3, 3] + T['gripper_tcp'][:3, 2] * TIP
    num = den = 0.0
    for j in WATCH:
        if ext[j] == 0.0:
            continue
        p, z = jf[f'joint_{j + 1}']
        g = float(np.dot(z, np.cross(tip - p, [0.0, 0.0, 1.0])))
        name = f'joint_{j + 1}'
        r = ext[j] - (full[name] - bare[name])      # ext = J^T F_ext; tool weight is external here
        num += g * r
        den += g * g
    return num / den if den > 1e-6 else float('nan')


class Descender:
    def __init__(self, node, out, threshold, urdf):
        gm.r = URDF.from_xml_string(open(urdf).read())
        self.node = node
        self.threshold = threshold
        self.lock = threading.Lock()
        self.win = deque(maxlen=20)            # 0.2 s at 100 Hz
        self.base = None
        self.base_buf = []
        self.arming = False
        self.tripped = None
        self.label = 'idle'
        self.f = open(out, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t', 'label'] + [f'q{i + 1}' for i in range(6)]
                        + [f'ext{i + 1}' for i in range(6)] + [f'mt{i + 1}' for i in range(6)] + ['fz', 'dev'])
        node.create_subscription(JointLoad, f'{NS}/state/joint_load', self.on_load, qos_profile_sensor_data)
        self.move = node.create_client(MoveLine, f'{NS}/motion/move_line')
        self.stop = node.create_client(MoveStop, f'{NS}/motion/move_stop')
        self.check = node.create_client(CheckMotion, f'{NS}/motion/check_motion')
        self.posx = node.create_client(GetCurrentPosx, f'{NS}/aux_control/get_current_posx')

    def on_load(self, m):
        ext = np.array(m.rt_external_joint_torque)
        fz = tip_force(np.array(m.position_deg), ext)
        dev = 0.0
        with self.lock:
            if np.isfinite(fz):
                self.win.append(fz)
            sm = float(np.mean(self.win)) if self.win else float('nan')
            if self.arming and np.isfinite(sm):
                self.base_buf.append(sm)
            elif self.base is not None and np.isfinite(sm):
                dev = sm - self.base
                if abs(dev) > self.threshold and self.tripped is None:
                    self.tripped = (self.label, dev)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            self.w.writerow([f'{t:.4f}', self.label] + [f'{x:.4f}' for x in m.position_deg]
                            + [f'{x:.4f}' for x in ext] + [f'{x:.4f}' for x in m.rt_motor_torque]
                            + [f'{fz:.4f}', f'{dev:.4f}'])
        if self.tripped is not None and not getattr(self, '_stop_sent', False):
            self._stop_sent = True
            threading.Thread(target=self.quick_stop, daemon=True).start()

    def call(self, client, req, timeout=5.0):
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f'{client.srv_name} not available')
        fut = client.call_async(req)
        t0 = time.time()
        while not fut.done():
            if time.time() - t0 > timeout:
                raise RuntimeError(f'{client.srv_name} timed out')
            time.sleep(0.005)
        return fut.result()

    def quick_stop(self):
        try:
            self.call(self.stop, MoveStop.Request(stop_mode=1))
            print('QUICK STOP sent', flush=True)
        except Exception as e:  # noqa: BLE001
            print(f'STOP FAILED: {e}', file=sys.stderr, flush=True)

    def current(self):
        r = self.call(self.posx, GetCurrentPosx.Request(ref=0))
        return list(r.task_pos_info[0].data[:6])

    def segment(self, target, vel, label, settle=0.8, arm_time=0.6):
        cur = self.current()
        span = abs(cur[2] - target[2])
        budget = span / vel + 8.0
        print(f'{label}: flange z {cur[2]:.1f} -> {target[2]:.1f} mm at {vel} mm/s', flush=True)
        with self.lock:
            self.label, self.base, self.base_buf = label, None, []
        res = self.call(self.move, MoveLine.Request(pos=target, vel=[vel, 10.0], acc=[2 * vel, 20.0],
                                                    time=0.0, radius=0.0, ref=0, mode=0,
                                                    blend_type=0, sync_type=1))
        if not res.success:
            raise RuntimeError(f'move_line rejected ({label})')
        t0 = time.time()
        time.sleep(min(settle, span / vel / 3))            # skip the acceleration
        if span / vel > 2.0:                               # long enough to learn a baseline
            with self.lock:
                self.arming = True
            time.sleep(arm_time)
            with self.lock:
                self.arming = False
                self.base = float(np.median(self.base_buf)) if self.base_buf else 0.0
            print(f'  watching tip force, baseline {self.base:.2f} N, trip at +-{self.threshold} N', flush=True)
        while True:
            if self.tripped is not None:
                lab, dev = self.tripped
                raise RuntimeError(f'COLLISION suspected in {lab}: tip force change {dev:+.2f} N')
            busy = self.call(self.check, CheckMotion.Request()).status != 0
            if not busy and time.time() - t0 > 0.5:
                return
            if time.time() - t0 > budget:
                raise RuntimeError(f'{label} overdue')
            time.sleep(0.02)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--flange-z', type=float, required=True, help='target flange z, base frame [mm]')
    ap.add_argument('--slow-from', type=float, default=50.0, help='mm above the target where it slows')
    ap.add_argument('--v-fast', type=float, default=30.0)
    ap.add_argument('--v-slow', type=float, default=5.0)
    ap.add_argument('--threshold', type=float, default=8.0, help='N, vertical tip force change')
    ap.add_argument('--urdf', default='/tmp/full.urdf', help='expanded e0509_rh_p12_rn_a URDF')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    if a.flange_z < MIN_FLANGE_Z:
        sys.exit(f'flange z {a.flange_z} is below the test floor {MIN_FLANGE_Z} mm')
    rclpy.init()
    node = rclpy.create_node('descend_test')
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    d = Descender(node, a.out, a.threshold, a.urdf)
    try:
        cur = d.current()
        mid = list(cur); mid[2] = a.flange_z + a.slow_from
        end = list(cur); end[2] = a.flange_z
        print(f'current flange {np.round(cur, 2)}')
        print(f'plan: z {cur[2]:.1f} -> {mid[2]:.1f} ({a.v_fast} mm/s) -> {end[2]:.1f} ({a.v_slow} mm/s); '
              'x, y, orientation unchanged')
        if a.dry_run or mid[2] > cur[2]:
            if mid[2] > cur[2]:
                print('slow-start point is above the current pose: not moving')
            return
        d.segment(mid, a.v_fast, 'fast')
        d.segment(end, a.v_slow, 'slow')
        print(f'done: flange {np.round(d.current(), 2)}', flush=True)
    except BaseException as e:  # noqa: BLE001
        print(f'ABORT: {e!r}', file=sys.stderr, flush=True)
        d.quick_stop()
        raise
    finally:
        d.f.close()
        ex.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
