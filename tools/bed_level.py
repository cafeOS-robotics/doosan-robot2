#!/usr/bin/env python3
"""Probe the table height on a grid with the closed fingertip and fit a plane (bed levelling).

MOVES THE ARM AND GRIPPER (except --dry-run). Run only after the operator has confirmed on
site that the work area is clear, nothing stands on the probe points, and the e-stop is in
reach.

Grid: x = x0 + i*dx (nx points, away from the base), y = y0 + j*dy, visited row by row in a
serpentine. Tool straight down, fixed yaw (same as the home pose [0,0,90,0,90,0]).
Per point: move_line at the approach height (fingertip z = --approach), down to --slow-from
above the expected table, then the touch_test descent (motor-torque contact, quick stop at
+--threshold N) at --vel down to at most --depth below the expected table, then back up.
The contact height is the closed fingertip z at the trip sample.

Before anything moves, every pose (approach, slow start, deepest point with fingers allowed
on the table) and every transfer path, including the path from home to the first point and
back, is checked by reach_check (IK on the home branch, joint limits, table, base plate,
tool-vs-arm and arm-vs-arm clearance on the collision meshes).

  python3 tools/bed_level.py out.csv --dry-run
  python3 tools/bed_level.py out.csv
"""
import argparse
import csv
import sys
import threading
import time

import numpy as np

sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
import reach_check as rc  # noqa: E402
from view_mode import expand_urdf  # noqa: E402

TIP = rc.TIP_OFF * 1000.0      # flange -> closed fingertip [mm]
HOME = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]


def grid(a):
    pts = []
    for i in range(a.nx):
        ys = [a.y0 + j * a.dy for j in range(a.ny)]
        for y in (ys if i % 2 == 0 else ys[::-1]):
            pts.append((a.x0 + i * a.dx, y))
    return pts


def plan(a, pts):
    """Check every pose and path; return joint solutions per point or raise."""
    z_app, z_slow, z_low = a.approach, a.table_z + a.slow_from, a.table_z - a.depth
    seed = rc.BASEQ.copy()
    home_tip = np.array([373.0, 0.0, 405.0 - TIP])
    out = []
    prev = None
    worst = (np.inf, None)

    def ok_pose(tip_mm, touch, label):
        nonlocal seed, worst
        R, p = rc.target_flange(np.array(tip_mm) / 1000.0)
        q, conv = rc.ik(R, p, seed)
        if not conv:
            raise RuntimeError(f'{label}: no IK solution at tip {np.round(tip_mm, 1)}')
        if np.max(np.abs(q - seed)) > np.radians(45):
            raise RuntimeError(f'{label}: joint jump {np.degrees(q - seed).round(1)} (branch change)')
        good, rep = rc.check(q, touch)
        if not good:
            raise RuntimeError(f'{label}: {rep}')
        if rep['self_min_mm'] < worst[0]:
            worst = (rep['self_min_mm'], f'{label} {rep["self_pair"]}')
        seed = q
        return q

    def ok_line(a_tip, b_tip, label, step=20.0):
        n = max(2, int(np.linalg.norm(np.array(b_tip) - np.array(a_tip)) / step) + 1)
        for s in np.linspace(0, 1, n)[1:]:
            ok_pose(np.array(a_tip) + (np.array(b_tip) - np.array(a_tip)) * s, False, label)

    for k, (x, y) in enumerate(pts):
        start = home_tip if prev is None else np.array([prev[0], prev[1], z_app])
        ok_line(start, [x, y, z_app], f'P{k + 1} transfer')
        q_app = ok_pose([x, y, z_app], False, f'P{k + 1} approach')
        ok_pose([x, y, z_slow], True, f'P{k + 1} slow start')     # only the fingertips this low
        ok_pose([x, y, z_low], True, f'P{k + 1} deepest')
        seed = q_app
        out.append(q_app)
        prev = (x, y)
    ok_line([prev[0], prev[1], z_app], home_tip, 'return home')
    return out, worst


def fit_plane(rows):
    A = np.array([[1.0, x, y] for x, y, _ in rows])
    z = np.array([r[2] for r in rows])
    c, *_ = np.linalg.lstsq(A, z, rcond=None)
    res = z - A @ c
    return c, res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--x0', type=float, default=250.0)
    ap.add_argument('--dx', type=float, default=200.0)
    ap.add_argument('--nx', type=int, default=3)
    ap.add_argument('--y0', type=float, default=-200.0)
    ap.add_argument('--dy', type=float, default=200.0)
    ap.add_argument('--ny', type=int, default=3)
    ap.add_argument('--table-z', type=float, default=-26.4, help='expected table [mm, base frame]')
    ap.add_argument('--approach', type=float, default=50.0, help='fingertip z while moving between points [mm]')
    ap.add_argument('--slow-from', type=float, default=15.0, help='mm above the expected table where the probe starts')
    ap.add_argument('--depth', type=float, default=10.0, help='mm below the expected table the probe may go')
    ap.add_argument('--vel', type=float, default=3.0, help='probe speed [mm/s]')
    ap.add_argument('--speed-scale', type=float, default=1.0,
                    help='multiplier for the travel moves (30/15/20 mm/s at 1.0); the probe keeps --vel')
    ap.add_argument('--threshold', type=float, default=8.0, help='contact: upward tip force rise [N]')
    ap.add_argument('--urdf', help='expanded URDF (default: xacro of the installed description)')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    if not 0 < a.vel <= 5:
        sys.exit('--vel must be in (0, 5] mm/s')
    if not 0 < a.speed_scale <= 2:
        sys.exit('--speed-scale must be in (0, 2]')
    k_v = a.speed_scale

    rc.init(expand_urdf(a.urdf))
    pts = grid(a)
    print('probe points (fingertip x, y) [mm]:', [tuple(round(v) for v in p) for p in pts])
    t0 = time.time()
    qs, worst = plan(a, pts)
    print(f'plan OK ({time.time() - t0:.1f} s): all poses and paths clear; '
          f'smallest self clearance {worst[0]:.0f} mm (capped at 50) at {worst[1]}')
    for k, ((x, y), q) in enumerate(zip(pts, qs)):
        print(f'  P{k + 1} ({x:.0f}, {y:.0f})  joints at approach {np.degrees(q).round(1).tolist()}')
    if a.dry_run:
        return

    import rclpy
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from control_msgs.action import GripperCommand
    from dsr_msgs2.srv import GetCurrentPosj, MoveJoint
    import touch_test as tt          # shares gravity_match (gm.r) already set by rc.init

    rclpy.init()
    node = rclpy.create_node('bed_level')
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    d = tt.Toucher(node, a.out.replace('.csv', '_trace.csv'), a.threshold)
    movej = node.create_client(MoveJoint, f'{tt.NS}/motion/move_joint')
    posj = node.create_client(GetCurrentPosj, f'{tt.NS}/aux_control/get_current_posj')
    grip = ActionClient(node, GripperCommand, f'{tt.NS}/gripper/gripper_cmd')
    results = []

    def wait_motion(budget):
        t = time.time()
        time.sleep(0.5)
        while d.call(d.check, tt.CheckMotion.Request()).status != 0:
            if time.time() - t > budget:
                raise RuntimeError('motion overdue')
            time.sleep(0.05)

    def go_home():
        q = list(d.call(posj, GetCurrentPosj.Request()).pos)
        path = [np.radians(q) + (rc.BASEQ - np.radians(q)) * s for s in np.linspace(0, 1, 15)]
        for qq in path:
            good, rep = rc.check(qq)
            if not good:
                raise RuntimeError(f'joint move to home not clear: {rep}')
        res = d.call(movej, MoveJoint.Request(pos=HOME, vel=10.0, acc=20.0, time=0.0, radius=0.0,
                                              mode=0, blend_type=0, sync_type=1))
        if not res.success:
            raise RuntimeError('move_joint rejected')
        wait_motion(60)

    def close_gripper():
        if not grip.wait_for_server(timeout_sec=2.0):
            raise RuntimeError('gripper action server not available')
        g = GripperCommand.Goal()
        g.command.position, g.command.max_effort = 0.0, 150.0
        done = threading.Event()
        box = {}

        def on_goal(f):
            gh = f.result()
            if not gh.accepted:
                box['err'] = 'rejected'; done.set(); return
            gh.get_result_async().add_done_callback(lambda r: (box.update(r=r.result().result), done.set()))
        grip.send_goal_async(g).add_done_callback(on_goal)
        if not done.wait(15.0) or 'err' in box:
            raise RuntimeError('gripper close failed')
        print(f'gripper closed: {box["r"].position * 1000:.1f} mm', flush=True)

    def line(target, vel, label):
        cur = d.current()
        dist = float(np.linalg.norm(np.array(target[:3]) - np.array(cur[:3])))
        print(f'{label}: -> {np.round(target[:3], 1).tolist()} at {vel} mm/s', flush=True)
        res = d.call(d.move, tt.MoveLine.Request(pos=[float(v) for v in target], vel=[vel, 15.0],
                                                 acc=[2 * vel, 30.0], time=0.0, radius=0.0, ref=0,
                                                 mode=0, blend_type=0, sync_type=1))
        if not res.success:
            raise RuntimeError(f'move_line rejected ({label})')
        wait_motion(dist / vel + 10.0)

    def posx_at(x, y, tip_z):
        return [x, y, tip_z + TIP, 0.0, 180.0, 0.0]

    try:
        print('-> home (joint move)', flush=True)
        go_home()
        close_gripper()
        for k, (x, y) in enumerate(pts):
            line(posx_at(x, y, a.approach), 30.0 * k_v, f'P{k + 1} approach')
            line(posx_at(x, y, a.table_z + a.slow_from), 15.0 * k_v, f'P{k + 1} lower')
            d.tripped, d._stop_sent = None, False
            d.stop_done.clear()
            hit = d.go(posx_at(x, y, a.table_z - a.depth), a.vel, f'P{k + 1} probe', watch=True)
            if hit:
                _, fz, dev = d.tripped
                z = fz - TIP
                print(f'  P{k + 1} ({x:.0f}, {y:.0f}): CONTACT at fingertip z {z:.2f} mm (rise {dev:+.1f} N)',
                      flush=True)
                results.append((x, y, z))
            else:
                print(f'  P{k + 1} ({x:.0f}, {y:.0f}): no contact down to z {a.table_z - a.depth:.1f} mm',
                      flush=True)
            line(posx_at(x, y, a.approach), 20.0 * k_v, f'P{k + 1} up')
        line([373.0, 0.0, 405.0, 0.0, 180.0, 0.0], 30.0 * k_v, 'return')
        go_home()
    except BaseException as e:  # noqa: BLE001
        print(f'ABORT: {e!r}', file=sys.stderr, flush=True)
        d.quick_stop()
        raise
    finally:
        with open(a.out, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['x_mm', 'y_mm', 'tip_z_mm'])
            w.writerows([[f'{v:.2f}' for v in r] for r in results])
        with d.lock:
            d.f.close()
        ex.shutdown()
        rclpy.shutdown()

    if len(results) >= 3:
        c, res = fit_plane(results)
        zs = np.array([r[2] for r in results])
        print(f'plane z = {c[0]:.2f} + {c[1] * 1000:.3f}/m * x + {c[2] * 1000:.3f}/m * y  [mm]')
        print(f'tilt: {np.degrees(np.arctan(c[1])):+.3f} deg along x, {np.degrees(np.arctan(c[2])):+.3f} deg along y')
        print(f'heights {zs.min():.2f} .. {zs.max():.2f} mm (span {zs.max() - zs.min():.2f}); '
              f'plane residuals rms {np.sqrt(np.mean(res ** 2)):.2f}, max {np.abs(res).max():.2f} mm')


if __name__ == '__main__':
    main()
