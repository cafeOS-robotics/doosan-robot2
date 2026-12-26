#!/usr/bin/env python3
"""Slow vertical touch-down: move the tool straight down until the fingertip meets the table.

MOVES THE ARM. Run only after the operator has confirmed on site that the work area is
clear and the e-stop is in reach.

Keeps the current flange x, y and orientation and moves only z (move_line, base frame, slow)
towards `--flange-z`, which should lie a few mm below the expected contact. Contact is seen
in the motor torque (rt_motor_torque), because the controller's external torque reads 0 while
a joint turns slower than about 0.5 deg/s, which is the case for J2/J3 below ~10 mm/s:

  r_j = motor_torque_j + gravity_model_j        (J2, J3; gravity model from the URDF incl. tool)
  F   = -sum(g_j r_j) / sum(g_j^2),  g_j = z_j . ((p_tip - p_j) x z_base)

F is the vertical fingertip force plus a constant friction term while the motion is steady.
Smoothed over 0.1 s and compared with a rolling baseline (median over the window 1.0..0.3 s
before, built only from samples that were not themselves suspicious), a rise above
`--threshold` N (upward push on the tip) sends a quick stop. The flange z at the trip sample
(from forward kinematics of the logged joint angles) and after the stop are reported, then
the tool goes back up to the start height unless --no-retract.

Free descent at 5 mm/s (2026-12-26 log): steady-state deviation within +-3 N; the end of a
move (deceleration) swings it negative, which is why only an upward rise trips.

  python3 tools/touch_test.py out.csv --flange-z 120 --urdf /tmp/full.urdf [--dry-run]
"""
import argparse
import csv
import sys
import threading
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from urdf_parser_py.urdf import URDF

from dsr_msgs2.msg import JointLoad
from dsr_msgs2.srv import CheckMotion, GetCurrentPosx, MoveLine, MoveStop

sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
import gravity_match as gm  # noqa: E402

NS = '/dsr01'
WATCH = (1, 2)               # J2, J3 (0-based); J5 has no lever on a vertical tip force here
MIN_FLANGE_Z = 115.0         # default floor for this test [mm, base frame]
HARD_FLOOR_Z = 90.0          # --min-flange-z cannot go below this (open fingers reach ~28 mm less low)
MAX_SPEED = 5.0              # mm/s
TIP = 0.0349                 # closed fingertip beyond gripper_tcp along the tool axis [m]


def model(qdeg):
    q = {f'joint_{i + 1}': np.radians(qdeg[i]) for i in range(6)}
    for f in ('rh_r1', 'rh_r2', 'rh_l1', 'rh_l2'):
        q[f] = 1.1192
    T, jf = gm.fk(q)
    full, _ = gm.gravity(q)
    return T, jf, full


def tip_force(qdeg, mt):
    """(vertical tip force incl. friction offset [N], flange z [mm])."""
    T, jf, full = model(qdeg)
    tip = T['gripper_tcp'][:3, 3] + T['gripper_tcp'][:3, 2] * TIP
    num = den = 0.0
    for j in WATCH:
        p, z = jf[f'joint_{j + 1}']
        g = float(np.dot(z, np.cross(tip - p, [0.0, 0.0, 1.0])))
        r = mt[j] + full[f'joint_{j + 1}']
        num += g * r
        den += g * g
    return -num / den, (T['link_6'][2, 3] - T['base_link'][2, 3]) * 1000.0


class Toucher:
    def __init__(self, node, out, threshold):
        self.threshold = threshold
        self.lock = threading.Lock()
        self.win = deque(maxlen=10)            # 0.1 s at 100 Hz
        self.hist = deque()                    # (t, smoothed F) usable for the baseline
        self.watch = False
        self.t_start = None
        self.tripped = None
        self._stop_sent = False
        self.stop_done = threading.Event()
        self.label = 'idle'
        self.f = open(out, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t', 'label'] + [f'q{i + 1}' for i in range(6)]
                        + [f'mt{i + 1}' for i in range(6)] + ['flange_z', 'F', 'base', 'dev'])
        node.create_subscription(JointLoad, f'{NS}/state/joint_load', self.on_load, qos_profile_sensor_data)
        self.move = node.create_client(MoveLine, f'{NS}/motion/move_line')
        self.stop = node.create_client(MoveStop, f'{NS}/motion/move_stop')
        self.check = node.create_client(CheckMotion, f'{NS}/motion/check_motion')
        self.posx = node.create_client(GetCurrentPosx, f'{NS}/aux_control/get_current_posx')

    def on_load(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        mt = np.array(m.rt_motor_torque)
        F, fz = tip_force(np.array(m.position_deg), mt)
        base = dev = float('nan')
        with self.lock:
            self.win.append(F)
            sm = float(np.mean(self.win))
            if self.watch:
                if self.t_start is None:
                    self.t_start = t
                old = [v for (tt, v) in self.hist if t - 1.0 <= tt <= t - 0.3]
                while self.hist and self.hist[0][0] < t - 1.0:
                    self.hist.popleft()
                if t - self.t_start >= 1.3 and len(old) >= 30:
                    base = float(np.median(old))
                    dev = sm - base
                    if dev > self.threshold and self.tripped is None:
                        self.tripped = (t, fz, dev)
                if not (dev > self.threshold / 2):
                    self.hist.append((t, sm))
            if self.f.closed:
                return
            self.w.writerow([f'{t:.4f}', self.label] + [f'{x:.4f}' for x in m.position_deg]
                            + [f'{x:.4f}' for x in mt] + [f'{fz:.3f}', f'{sm:.3f}', f'{base:.3f}', f'{dev:.3f}'])
        if self.tripped is not None and not self._stop_sent:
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
        finally:
            self.stop_done.set()

    def current(self):
        r = self.call(self.posx, GetCurrentPosx.Request(ref=0))
        return list(r.task_pos_info[0].data[:6])

    def go(self, target, vel, label, watch):
        cur = self.current()
        span = abs(cur[2] - target[2])
        budget = span / vel + 8.0
        print(f'{label}: flange z {cur[2]:.2f} -> {target[2]:.2f} mm at {vel} mm/s'
              + (f', trip at +{self.threshold} N' if watch else ''), flush=True)
        with self.lock:
            self.label, self.watch, self.t_start = label, watch, None
            self.hist.clear()
        res = self.call(self.move, MoveLine.Request(pos=target, vel=[vel, 10.0], acc=[4 * vel, 20.0],
                                                    time=0.0, radius=0.0, ref=0, mode=0,
                                                    blend_type=0, sync_type=1))
        if not res.success:
            raise RuntimeError(f'move_line rejected ({label})')
        t0 = time.time()
        try:
            while True:
                if watch and self.tripped is not None:
                    # the stop request must be answered before anything else is sent, or a
                    # late stop would cut the next motion short (seen 2026-12-26: reply > 0.5 s)
                    if not self.stop_done.wait(5.0):
                        raise RuntimeError('quick stop not acknowledged within 5 s')
                    time.sleep(0.3)
                    return True
                busy = self.call(self.check, CheckMotion.Request()).status != 0
                if not busy and time.time() - t0 > 0.5:
                    return False
                if time.time() - t0 > budget:
                    raise RuntimeError(f'{label} overdue')
                time.sleep(0.02)
        finally:
            with self.lock:
                self.watch = False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--flange-z', type=float, required=True, help='lowest flange z to go to, base frame [mm]')
    ap.add_argument('--vel', type=float, default=2.0, help='descent speed [mm/s]')
    ap.add_argument('--threshold', type=float, default=8.0, help='N, upward tip force rise')
    ap.add_argument('--urdf', default='/tmp/full.urdf', help='expanded e0509_rh_p12_rn_a URDF')
    ap.add_argument('--min-flange-z', type=float, default=MIN_FLANGE_Z,
                    help=f'floor for --flange-z [mm], not below {HARD_FLOOR_Z}')
    ap.add_argument('--no-retract', action='store_true')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    floor = max(a.min_flange_z, HARD_FLOOR_Z)
    if a.flange_z < floor:
        sys.exit(f'flange z {a.flange_z} is below the test floor {floor} mm')
    if not 0 < a.vel <= MAX_SPEED:
        sys.exit(f'--vel must be in (0, {MAX_SPEED}] mm/s')
    gm.r = URDF.from_xml_string(open(a.urdf).read())
    rclpy.init()
    node = rclpy.create_node('touch_test')
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    d = Toucher(node, a.out, a.threshold)
    try:
        start = d.current()
        end = list(start); end[2] = a.flange_z
        print(f'current flange {np.round(start, 2)}')
        if end[2] >= start[2] - 2.0:
            print('target is not below the current pose: not moving')
            return
        if a.dry_run:
            print(f'plan: z {start[2]:.2f} -> {end[2]:.2f} at {a.vel} mm/s, then back up')
            return
        hit = d.go(end, a.vel, 'down', watch=True)
        stopped = d.current()
        if hit:
            _, fz, dev = d.tripped
            print(f'CONTACT: flange z at trip {fz:.2f} mm (rise {dev:+.1f} N), after stop {stopped[2]:.2f} mm',
                  flush=True)
        else:
            print(f'NO CONTACT down to flange z {stopped[2]:.2f} mm', flush=True)
        if not a.no_retract:
            up = list(stopped); up[2] = start[2]
            d.go(up, 10.0, 'up', watch=False)
            print(f'back at flange {np.round(d.current(), 2)}', flush=True)
    except BaseException as e:  # noqa: BLE001
        print(f'ABORT: {e!r}', file=sys.stderr, flush=True)
        d.quick_stop()
        raise
    finally:
        with d.lock:
            d.f.close()
        ex.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
