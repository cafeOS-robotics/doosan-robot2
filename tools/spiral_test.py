#!/usr/bin/env python3
"""Table-frame check: flat spiral of the closed fingertip just above the table.

MOVES THE ARM. Run only after the operator has confirmed on site that the work area is
clear and the e-stop is in reach.

The fingertip is aligned with the table normal (view_mode tip mode, table frame from
~/.ros/cafeos/table_tf.yaml) over --center (base x, y), lowered to --z above the table plane
and driven along an Archimedean spiral (--pitch mm per turn up to --rmax) laid out in table
coordinates and sent as one constant-velocity task spline (move_spline_task, 98 points), so
the height above the table stays fixed. (Doosan move_spiral was accepted but did not move.)

Contact watch (motor-torque tip force of touch_test along the table normal). J2/J3 keep
reversing during a spiral, so the force carries friction steps and slow posture drift:
  --no-ref (recommended): trip when the force rises more than --threshold N above its median
      0.4..0.1 s earlier. Contact-free 1.7 mm run: rise max 10.4 N, so use --threshold 16.
  default: compare with a reference spiral at --ref-z (indexed by path length) after a check
      spiral at --check-z (upward difference must stay below threshold/2; --skip-check).
A trip quick-stops the arm and lifts it by --lift mm along the table normal.

  python3 tools/spiral_test.py --dry-run
  python3 tools/spiral_test.py --z 1.7 --no-ref --threshold 16
"""
import argparse
import csv
import os
import sys
import threading
import time
from collections import deque

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import view_mode as vm  # noqa: E402
import gravity_match as gm  # noqa: E402

NS = '/dsr01'
WATCH = (1, 2)


class Watcher:
    def __init__(self, node, model, fr, T_wb, log_path):
        from dsr_msgs2.msg import JointLoad
        from rclpy.qos import qos_profile_sensor_data
        self.model, self.fr, self.T_wb = model, fr, T_wb
        self.lock = threading.Lock()
        self.active = False
        self.samples = []              # (t, s, F, tip_table_xyz)
        self.win = deque(maxlen=10)
        self.ref = None                # (s array, F array)
        self.offset = None
        self.offset_buf = []
        self.threshold = None
        self.rise = False
        self.tripped = None
        self.on_trip = None
        self.max_dev = -np.inf
        self.min_dev = np.inf
        self.f = open(log_path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t', 'run', 's_mm', 'x', 'y', 'z', 'F', 'dev'])
        self.run = ''
        node.create_subscription(JointLoad, f'{NS}/state/joint_load', self.cb, qos_profile_sensor_data)

    def start(self, run, ref=None, threshold=None):
        with self.lock:
            self.run, self.samples, self.ref, self.threshold = run, [], ref, threshold
            self.offset, self.offset_buf, self.tripped = None, [], None
            self.max_dev, self.min_dev = -np.inf, np.inf
            self.win.clear()
            self.active = True

    def stop(self):
        with self.lock:
            self.active = False
            s = np.array([x[1] for x in self.samples])
            F = np.array([x[2] for x in self.samples])
        return s, F

    def cb(self, m):
        if not self.active:
            return
        q = {f'joint_{i + 1}': np.radians(v) for i, v in enumerate(m.position_deg)}
        q.update({f: vm.CLOSED for f in ('rh_r1', 'rh_r2', 'rh_l1', 'rh_l2')})
        T, jf = gm.fk(q)
        full, _ = gm.gravity(q)
        B = np.linalg.inv(T['base_link'])
        L6 = B @ T['link_6']
        tip_b = L6[:3, :3] @ self.model.ref['tip'][0] + L6[:3, 3]
        num = den = 0.0
        for j in WATCH:
            p, z = jf[f'joint_{j + 1}']
            p = B[:3, :3] @ p + B[:3, 3]
            z = B[:3, :3] @ z
            g = float(np.dot(z, np.cross(tip_b - p, self.fr.R[:, 2])))   # unit force along the table normal
            r = m.rt_motor_torque[j] + full[f'joint_{j + 1}']
            num += g * r
            den += g * g
        F = -num / den
        tip_t = self.fr.to_frame(tip_b)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        dev = float('nan')
        with self.lock:
            if not self.active:
                return
            if self.samples:
                s = self.samples[-1][1] + float(np.linalg.norm(tip_t[:2] - self.samples[-1][3][:2])) * 1000
            else:
                s = 0.0
            self.win.append(F)
            sm = float(np.mean(self.win))
            self.samples.append((t, s, sm, tip_t))
            if self.rise and s > 2.0:
                # rise detector: force now minus the median of 0.4..0.1 s ago (slow posture drift ignored)
                hist = [x[2] for x in self.samples if t - 0.4 <= x[0] <= t - 0.1]
                if t - self.samples[0][0] > 0.6 and len(hist) >= 15:
                    dev = sm - float(np.median(hist))
                    self.max_dev, self.min_dev = max(self.max_dev, dev), min(self.min_dev, dev)
                    if self.threshold is not None and dev > self.threshold and self.tripped is None:
                        self.tripped = (s, tip_t.copy(), dev)
                        if self.on_trip:
                            threading.Thread(target=self.on_trip, daemon=True).start()
            elif self.ref is not None and s > 2.0:
                d = sm - float(np.interp(s, *self.ref))
                if self.offset is None:
                    self.offset_buf.append(d)
                    if t - self.samples[0][0] > 1.5 and len(self.offset_buf) >= 50:
                        self.offset = float(np.median(self.offset_buf))
                else:
                    dev = d - self.offset
                    self.max_dev, self.min_dev = max(self.max_dev, dev), min(self.min_dev, dev)
                    if self.threshold is not None and dev > self.threshold and self.tripped is None:
                        self.tripped = (s, tip_t.copy(), dev)
                        if self.on_trip:
                            threading.Thread(target=self.on_trip, daemon=True).start()
            if self.f.closed:
                return
            self.w.writerow([f'{t:.4f}', self.run, f'{s:.1f}'] + [f'{v * 1000:.2f}' for v in tip_t]
                            + [f'{sm:.3f}', f'{dev:.3f}'])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--center', type=float, nargs=2, default=[450.0, 0.0], help='base x y [mm]')
    ap.add_argument('--z', type=float, default=1.7, help='fingertip height above the table [mm]')
    ap.add_argument('--ref-z', type=float, default=30.0)
    ap.add_argument('--check-z', type=float, default=15.0)
    ap.add_argument('--no-ref', action='store_true',
                    help='no reference/check spirals: go straight to --z with a flat force baseline')
    ap.add_argument('--skip-check', action='store_true',
                    help='skip the check spiral (only when its noise was just measured below threshold/2)')
    ap.add_argument('--pitch', type=float, default=30.0, help='radius growth per turn [mm]')
    ap.add_argument('--rmax', type=float, default=150.0)
    ap.add_argument('--vel', type=float, default=50.0, help='spiral path speed [mm/s]')
    ap.add_argument('--threshold', type=float, default=15.0, help='N, upward force vs reference')
    ap.add_argument('--lift', type=float, default=10.0, help='mm along the table normal after a trip')
    ap.add_argument('--log', default=os.path.expanduser('~/.ros/cafeos/spiral_test.csv'))
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    if not (0 < a.vel <= 80 and a.z >= 1.0 and a.rmax <= 200):
        sys.exit('limits: vel <= 80 mm/s, z >= 1 mm, rmax <= 200 mm')

    T_wb = vm.load_table_tf()
    if T_wb is None:
        sys.exit(f'needs {vm.TABLE_TF}')
    fr = vm.Frame('table', np.linalg.inv(T_wb))
    table = vm.Table(T_wb, 0.0)
    model = vm.ToolModel(vm.expand_urdf(None))
    c_t = fr.to_frame(np.array([a.center[0], a.center[1], 0.0]) / 1000.0)   # centre in table coords
    turns = a.rmax / a.pitch
    th_end = 2 * np.pi * turns
    th = np.linspace(0, th_end, 20000)
    rr = a.pitch / 1000 * th / (2 * np.pi)
    xy = np.stack([rr * np.cos(th), rr * np.sin(th)], 1)
    arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    idx = np.searchsorted(arc, np.linspace(0, arc[-1], 99)[1:])
    spiral_xy = xy[np.minimum(idx, len(xy) - 1)]   # first waypoint after the centre (start point)
    path_len = arc[-1] * 1000
    print(f'centre base ({a.center[0]:.0f}, {a.center[1]:.0f}) = table ({c_t[0] * 1000:.1f}, {c_t[1] * 1000:.1f}); '
          f'{turns:.1f} turns to r {a.rmax:.0f} mm at {a.vel:.0f} mm/s '
          f'(path {path_len:.0f} mm, {len(spiral_xy)} spline points, ~{path_len / a.vel:.0f} s per spiral)')

    # tool pose: tip mode in the table frame (straight down along the table normal, home yaw)
    R0 = vm.zyz_to_R(0, 180, 0)
    Rt = vm.rot_between(R0 @ model.ref['tip'][1], fr.down) @ R0

    def flange_at(z_mm, xy_t=(c_t[0], c_t[1])):
        tip = fr.to_base(np.array([xy_t[0], xy_t[1], z_mm / 1000.0]))
        return Rt, tip - Rt @ model.ref['tip'][0]

    # clearance of the whole tool over the spiral disc (orientation constant: check the corners)
    for zz in (a.z, a.check_z, a.ref_z):
        lows = []
        for ang in np.linspace(0, 2 * np.pi, 16, endpoint=False):
            for rr in (0.0, a.rmax / 2, a.rmax):
                R, p = flange_at(zz, (c_t[0] + rr / 1000 * np.cos(ang), c_t[1] + rr / 1000 * np.sin(ang)))
                lows.append(float(np.min(table.clearance(model.points @ R.T + p))) * 1000)
        print(f'  spiral at tip z {zz:.1f}: lowest tool point {min(lows):.2f} mm above the table plane')
        if min(lows) < 0.9:
            sys.exit('REFUSED: tool below 0.9 mm')
    if a.dry_run:
        return

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from dsr_msgs2.srv import CheckMotion, GetCurrentPosx, MoveLine, MoveSplineTask, MoveStop
    from std_msgs.msg import Float64MultiArray
    rclpy.init()
    node = rclpy.create_node('spiral_test')
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    cl = {k: node.create_client(t, f'{NS}/{k}') for k, t in (
        ('motion/move_line', MoveLine), ('motion/move_spline_task', MoveSplineTask), ('motion/move_stop', MoveStop),
        ('motion/check_motion', CheckMotion), ('aux_control/get_current_posx', GetCurrentPosx))}

    def call(name, req, timeout=5.0):
        c = cl[name]
        if not c.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f'{name} not available')
        f = c.call_async(req)
        t0 = time.time()
        while not f.done():
            if time.time() - t0 > timeout:
                raise RuntimeError(f'{name} timed out')
            time.sleep(0.005)
        return f.result()

    def busy():
        return call('motion/check_motion', CheckMotion.Request()).status != 0

    def wait(budget, w=None):
        t0 = time.time()
        time.sleep(0.4)
        while busy():
            if w is not None and w.tripped is not None:
                time.sleep(0.3)
                while busy():
                    time.sleep(0.05)
                return False
            if time.time() - t0 > budget:
                raise RuntimeError('motion overdue')
            time.sleep(0.02)
        return True

    def line(R, p, vel, label):
        cur = call('aux_control/get_current_posx', GetCurrentPosx.Request(ref=0)).task_pos_info[0].data[:3]
        dist = float(np.linalg.norm(p * 1000 - np.array(cur)))
        pos = [float(v) for v in list(p * 1000) + list(vm.R_to_zyz(R))]
        print(f'{label}: flange {np.round(pos[:3], 1).tolist()}', flush=True)
        if not call('motion/move_line', MoveLine.Request(pos=pos, vel=[vel, 20.0], acc=[2 * vel, 40.0], time=0.0,
                                                         radius=0.0, ref=0, mode=0, blend_type=0,
                                                         sync_type=1)).success:
            raise RuntimeError(f'move_line rejected ({label})')
        wait(dist / vel + 10)

    stop_done = threading.Event()

    def quick_stop():
        try:
            call('motion/move_stop', MoveStop.Request(stop_mode=1))
            print('QUICK STOP sent', flush=True)
        finally:
            stop_done.set()

    w = Watcher(node, model, fr, T_wb, a.log)
    w.on_trip = quick_stop

    def spiral(z_mm, label, ref=None, threshold=None):
        R, p = flange_at(z_mm + 10.0)
        line(R, p, 40.0, f'{label}: to centre, tip z {z_mm + 10:.1f}')
        R, p = flange_at(z_mm)
        line(R, p, 5.0, f'{label}: down to tip z {z_mm:.1f}')
        stop_done.clear()
        w.start(label, ref, threshold)
        pts = []
        for x, y in spiral_xy:
            R, p = flange_at(z_mm, (c_t[0] + x, c_t[1] + y))
            pts.append(Float64MultiArray(data=[float(v) for v in list(p * 1000) + list(vm.R_to_zyz(R))]))
        req = MoveSplineTask.Request(pos=pts, pos_cnt=len(pts), vel=[a.vel, 30.0], acc=[2 * a.vel, 60.0],
                                     time=0.0, ref=0, mode=0, opt=1, sync_type=1)
        if not call('motion/move_spline_task', req).success:
            w.stop()
            raise RuntimeError('move_spline_task rejected')
        done = wait(2 * path_len / a.vel + 20, w if threshold else None)
        s, F = w.stop()
        with w.lock:
            tips = np.array([x[3] for x in w.samples])
        r = np.linalg.norm(tips[:, :2] - c_t[:2], axis=1) * 1000 if len(tips) else np.array([0])
        zt = tips[:, 2] * 1000 if len(tips) else np.array([0])
        print(f'  {label}: path {s[-1] if len(s) else 0:.0f} mm, max radius {r.max():.1f} mm, '
              f'tip z {zt.min():.2f}..{zt.max():.2f} mm'
              + (f', force vs reference {w.min_dev:+.1f}..{w.max_dev:+.1f} N' if (ref is not None or w.rise) else ''),
              flush=True)
        return done, (s, F)

    try:
        cur = call('aux_control/get_current_posx', GetCurrentPosx.Request(ref=0)).task_pos_info[0].data[:6]
        print(f'current flange {np.round(cur, 1).tolist()}')
        R, p = flange_at(a.ref_z + 50)
        line(R, p, 40.0, 'align tip with the table normal above the centre')
        if a.no_ref:
            # no reference: a flat baseline false-tripped (posture drift 9 -> 15 N over 2 s), so trip on
            # fast rises instead. Contact-free 1.7 mm run: rise (0.4..0.1 s window) max 9.4 N, p99 9.1 N.
            w.rise = True
            ref = None
        else:
            _, ref = spiral(a.ref_z, 'reference')
        if not a.skip_check and not a.no_ref:
            _, _ = spiral(a.check_z, 'check', ref=ref)
            noise = w.max_dev   # only upward deviations can trip
            print(f'  check spiral: largest upward difference {noise:+.1f} N (threshold {a.threshold:.0f} N)')
            if noise > a.threshold / 2:
                raise RuntimeError('reference comparison too noisy for this threshold; not going low')
        done, _ = spiral(a.z, 'low', ref=ref, threshold=a.threshold)
        if not done:
            stop_done.wait(5.0)
            s_t, tip_t, dev = w.tripped
            print(f'CONTACT at path {s_t:.0f} mm, tip table ({tip_t[0] * 1000:.1f}, {tip_t[1] * 1000:.1f}, '
                  f'{tip_t[2] * 1000:.2f}) mm, +{dev:.1f} N -> lifting {a.lift:.0f} mm', flush=True)
            cur = call('aux_control/get_current_posx', GetCurrentPosx.Request(ref=0)).task_pos_info[0].data[:6]
            Rc = vm.zyz_to_R(*cur[3:6])
            pc = np.array(cur[:3]) / 1000 + fr.R[:, 2] * a.lift / 1000
            line(Rc, pc, 10.0, 'lift')
            return
        print('low spiral finished without contact', flush=True)
        R, p = flange_at(a.ref_z)
        line(R, p, 40.0, 'back over the centre')
    except BaseException as e:  # noqa: BLE001
        print(f'ABORT: {e!r}', file=sys.stderr, flush=True)
        try:
            call('motion/move_stop', MoveStop.Request(stop_mode=1))
        except Exception:  # noqa: BLE001
            pass
        raise
    finally:
        with w.lock:
            w.f.close()
            w.active = False
        ex.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
