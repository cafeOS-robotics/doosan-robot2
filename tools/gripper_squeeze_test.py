#!/usr/bin/env python3
"""Squeeze test: close to a nominal finger gap, then step 1 mm tighter and log current.

Mode 5 (current-based position) is kept; Goal Current stays as configured, so the
squeeze force can never exceed it. Gap <-> pulse uses the measured
width fit from the project notes (0 -> 105.9 mm, 600 -> 23.1 mm, 700 -> 6.3 mm).

Stops when |current| stays near Goal Current, at the minimum gap, or on any error,
then opens to 0 and restores the original torque state. A failed write is never
resent: the goal is read back instead.

usage: gripper_squeeze_test.py [start_gap_mm=20] [min_gap_mm=6] [pre_steps=3]
"""
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node

from gripper_cycle_test import Gripper, REG

# Measured finger width vs command (Notion "미니프로젝트1", 15 points 0..700, circle fit):
# W(c) = 2 (xd + r cos(th0 + k c)),  c(W) = (acos((W/2 - xd)/r) - th0) / k
XD, R, TH0, K = 4.446124, 56.302390, 0.532602, 0.00151819
# Two-point check on the current setup (operator ruler): c=589 -> 23 mm, c=0 -> ~105 mm.
# Both fit one pulse offset (+10.2 / +12.1 -> 11): our zero sits ~11 pulses from the
# software the notes were measured with. Residual <= 0.2 mm on both points.
PULSE_OFFSET = 11  # setup-specific: re-check after gripper/robot/tip/software change (e0509_gripper_description/docs/gripper_width_calibration.md)


def gap_mm(p):
    return 2 * (XD + R * math.cos(TH0 + K * (p + PULSE_OFFSET)))


def pulse_for_gap(g_mm):
    c = (g_mm / 2 - XD) / R
    return round((math.acos(max(-1.0, min(1.0, c))) - TH0) / K - PULSE_OFFSET)


def s16(v):
    return v - 65536 if v >= 32768 else v


def sample(g):
    v = g.read(285, 7)  # 285 moving/status, 286 pwm, 287 current, 288-289 vel, 290-291 pos
    return dict(moving=v[0] & 0xFF, status=v[0] >> 8, pwm=s16(v[1]), current=s16(v[2]),
                pos=s16(v[5]) if v[6] in (0, 0xFFFF) else (v[6] << 16 | v[5]))


def goto(g, p, settle=1.0, reads=2):
    ok, _, _ = g.write_u32(REG['goal_pos'], p)
    if not ok:
        back = g.read_u32(REG['goal_pos'])
        if back != p:
            raise RuntimeError(f'goal write failed, goal reads {back}')
    time.sleep(settle)
    ss = [sample(g) for _ in range(reads)]
    return dict(goal=p, goal_gap=round(gap_mm(p), 1),
                pos=ss[-1]['pos'], pos_gap=round(gap_mm(ss[-1]['pos']), 1),
                err=p - ss[-1]['pos'],
                current=round(sum(s['current'] for s in ss) / len(ss)),
                pwm=ss[-1]['pwm'], moving=ss[-1]['moving'], status=hex(ss[-1]['status']))


def main():
    start_gap = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
    min_gap = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0
    pre = int(sys.argv[3]) if len(sys.argv) > 3 else 3
    rclpy.init()
    g = Gripper(Node('gripper_squeeze_test'))
    assert g.read(REG['model'])[0] == 35074
    torque0 = g.read(REG['torque'])[0] & 0xFF  # addr 512 = low byte (verified)
    hw = g.read(REG['hw_error'])[0]
    op = g.read(REG['op_mode'])[0] >> 8
    goal_cur = g.read(REG['goal_current'])[0]
    lo, hi = g.read_u32(REG['min_pos']), g.read_u32(REG['max_pos'])
    print(json.dumps(dict(torque=torque0, hw_error=hw, op_mode=op, goal_current=goal_cur,
                          min_pos=lo, max_pos=hi)))
    if hw or op != 5 or goal_cur == 0:
        print('precondition failed, abort')
        return
    stop_cur = int(goal_cur * 0.95)

    rows = []
    try:
        if not torque0:
            ok, _, _ = g.write_u16(REG['torque'], 1)
            print('torque on:', ok)
            time.sleep(0.2)
        gaps = [start_gap + i for i in range(pre, 0, -1)]
        gaps += [start_gap - i for i in range(0, int(start_gap - min_gap) + 1)]
        near = 0
        for gp in gaps:
            p = pulse_for_gap(gp)
            if not (lo <= p <= min(hi, 740)):
                print('target out of limits, stop'); break
            r = goto(g, p, settle=2.0 if not rows else 1.0)
            r['step_gap'] = gp
            rows.append(r)
            print(json.dumps(r))
            if g.read(REG['hw_error'])[0]:
                print('hardware error, stop'); break
            near = near + 1 if abs(r['current']) >= stop_cur else 0
            if near >= 2:
                print('current at goal-current clamp for 2 steps, stop'); break
    finally:
        try:
            r = goto(g, 0, settle=2.0, reads=1)
            print('opened:', json.dumps(r))
        except Exception as e:  # noqa: BLE001
            print('OPEN FAILED:', e)
        if not torque0:
            ok, _, _ = g.write_u16(REG['torque'], 0)
            print('torque restored off:', ok)

    print('\nstep_gap  goal  pos  err  pos_gap  current_mA')
    for r in rows:
        print(f"{r['step_gap']:7.1f} {r['goal']:5d} {r['pos']:4d} {r['err']:4d} {r['pos_gap']:7.1f} {r['current']:8d}")


if __name__ == '__main__':
    main()
