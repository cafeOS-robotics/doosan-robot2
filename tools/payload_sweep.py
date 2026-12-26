#!/usr/bin/env python3
"""Slow single-joint sweeps for payload (tool mass / COM) identification.

MOVES THE ARM. Run only after the operator has confirmed on site that the work area is
clear and the e-stop is in reach.

From BASE every sweep goes lo -> hi -> lo -> back to BASE at VEL deg/s, one joint at a time,
while /dsr01/state/joint_load is recorded (100 Hz) to a CSV. Going both ways lets the fit
cancel friction. Ctrl-C or any failed/overdue move sends a soft stop and exits.

  python3 tools/payload_sweep.py out.csv [--dry-run]
"""
import argparse
import csv
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data

from dsr_msgs2.msg import JointLoad
from dsr_msgs2.srv import CheckMotion, MoveJoint, MoveStop

NS = '/dsr01'
BASE = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]    # forearm level, tool pointing down
VEL, ACC = 5.0, 10.0                         # deg/s, deg/s^2
# (label, joint index, lo, hi); clearance checked against the URDF (>= 66 mm to the arm,
# >= 171 mm above the table). J6 kept to +-60 deg for the camera USB cable.
SWEEPS = [('J6', 5, -60.0, 60.0), ('J5', 4, 55.0, 125.0), ('J4', 3, -45.0, 45.0),
          ('J3', 2, 70.0, 110.0)]
FIELDS = ['position_deg', 'motor_current', 'joint_torque', 'rt_motor_torque',
          'rt_gravity_torque', 'rt_external_joint_torque']


class Sweeper:
    def __init__(self, node, out):
        self.node = node
        self.label = 'start'
        self.pos = None
        self.lock = threading.Lock()
        self.f = open(out, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t', 'label'] + [f'{f}_{i + 1}' for f in FIELDS for i in range(6)])
        node.create_subscription(JointLoad, f'{NS}/state/joint_load', self.on_load,
                                 qos_profile_sensor_data)
        self.move = node.create_client(MoveJoint, f'{NS}/motion/move_joint')
        self.stop = node.create_client(MoveStop, f'{NS}/motion/move_stop')
        self.check = node.create_client(CheckMotion, f'{NS}/motion/check_motion')

    def on_load(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        with self.lock:
            self.pos = list(m.position_deg)
            self.w.writerow([f'{t:.4f}', self.label] + [f'{x:.5f}' for f in FIELDS for x in getattr(m, f)])

    def call(self, client, req, timeout=5.0):
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f'{client.srv_name} not available')
        fut = client.call_async(req)
        t0 = time.time()
        while not fut.done():
            if time.time() - t0 > timeout:
                raise RuntimeError(f'{client.srv_name} timed out')
            time.sleep(0.01)
        return fut.result()

    def soft_stop(self):
        try:
            self.call(self.stop, MoveStop.Request(stop_mode=2))
            print('soft stop sent')
        except Exception as e:  # noqa: BLE001
            print(f'STOP FAILED: {e}', file=sys.stderr)

    def goto(self, q, label):
        with self.lock:
            start = list(self.pos)
            self.label = label
        span = max(abs(a - b) for a, b in zip(q, start))
        budget = span / VEL + 2 * VEL / ACC + 8.0
        print(f'{label}: -> {q} ({span:.1f} deg, budget {budget:.0f} s)', flush=True)
        res = self.call(self.move, MoveJoint.Request(pos=q, vel=VEL, acc=ACC, time=0.0, radius=0.0,
                                                     mode=0, blend_type=0, sync_type=1))
        if not res.success:
            raise RuntimeError(f'move_joint rejected for {label}')
        t0 = time.time()
        time.sleep(0.5)
        while True:
            with self.lock:
                err = max(abs(a - b) for a, b in zip(q, self.pos))
            busy = self.call(self.check, CheckMotion.Request()).status != 0
            if err < 0.05 and not busy:
                return
            if time.time() - t0 > budget:
                raise RuntimeError(f'{label} overdue (err {err:.2f} deg)')
            time.sleep(0.05)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--dry-run', action='store_true', help='print the plan, do not move')
    ap.add_argument('--sweeps', default='',
                    help='override, e.g. "J3:85:95" or "J3:85:95,J5:80:100" (deg, around BASE)')
    ap.add_argument('--cycles', type=int, default=1, help='up/down passes per sweep')
    a = ap.parse_args()
    sweeps = SWEEPS
    if a.sweeps:
        sweeps = []
        for item in a.sweeps.split(','):
            lab, lo, hi = item.split(':')
            i = int(lab[1:]) - 1
            lo, hi = float(lo), float(hi)
            if not (min(dlo for _, j, dlo, _ in SWEEPS if j == i) <= lo < hi
                    <= max(dhi for _, j, _, dhi in SWEEPS if j == i)):
                sys.exit(f'{item} is outside the clearance-checked range')
            sweeps.append((lab, i, lo, hi))
    plan = [(list(BASE), 'base')]
    for lab, i, lo, hi in sweeps:
        steps = [(lo, 'to_lo')] + [(hi, 'up'), (lo, 'down')] * max(1, a.cycles) + [(BASE[i], 'back')]
        for tgt, tag in steps:
            q = list(BASE)
            q[i] = tgt
            plan.append((q, f'{lab}_{tag}'))
    if a.dry_run:
        for q, lab in plan:
            print(lab, q)
        return
    rclpy.init()
    node = rclpy.create_node('payload_sweep')
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    s = Sweeper(node, a.out)
    t0 = time.time()
    while s.pos is None:
        if time.time() - t0 > 5:
            sys.exit('no joint_load')
        time.sleep(0.05)
    try:
        for q, lab in plan:
            s.goto(q, lab)
            s.label = f'{lab}_hold'
            time.sleep(1.0)
        print(f'done in {time.time() - t0:.0f} s')
    except BaseException as e:  # noqa: BLE001  (KeyboardInterrupt included)
        print(f'ABORT: {e!r}', file=sys.stderr)
        s.soft_stop()
        raise
    finally:
        s.f.close()
        ex.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
