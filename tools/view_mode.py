#!/usr/bin/env python3
"""Two reference modes for the E0509 tool: fingertip (tip) and wrist camera (camera).

MOVES THE ARM (except `status` and --dry-run). Run only after the operator has confirmed on
site that the work area is clear and the e-stop is in reach.

  tip     reference point = closed fingertip on the tool axis (gripper_tcp + 34.9 mm);
          the tool axis points straight down.
  camera  reference point = colour camera optical centre (D455F, from the URDF);
          the optical axis points straight down, so the image is parallel to the floor.
          The gripper is opened first (the fingers then clear the middle of the view),
          unless --keep-gripper.

Switching mode keeps the vertical line of the current reference point: the new reference
point is put on it, turned by the smallest rotation that makes its axis vertical (the yaw
about the vertical is kept), at its own current height unless --z is given. Switching back
returns to the same line; the height of each point is kept, so a round trip may end a few
mm off in z (the tip rises/falls as the tool tilts by the 25 deg camera angle).

`move` moves the current reference point (absolute --x/--y/--z, relative --dx/--dy/--dz,
--dyaw about the vertical through the point) keeping its axis vertical.

Coordinate frame setting (`frame`), stored in ~/.ros/cafeos/view_mode.yaml, --frame overrides:
  base   coordinates, "vertical" and yaw are those of the robot base (base_link).
  table  coordinates are in the table frame `world` from tools/table_tf.py
         (~/.ros/cafeos/table_tf.yaml): z = height above the table surface, "vertical" =
         the table normal, so moves along x/y keep a constant gap to the table.
The switch itself does not move the arm; the next tip/camera/move uses the new frame
(a reference axis that is vertical in one frame is 0.7 deg off in the other, so `move`
asks for a tip/camera switch first).

Every motion is one move_line of the flange (base frame). Before sending it, the whole
gripper + camera (URDF meshes, fingers open and closed) is swept along the interpolated
path and must stay --margin mm above the table: the measured (tilted) table plane when
table_tf.yaml exists, else the level plane --table-z (base frame). The arm links
themselves are not checked.

  python3 tools/view_mode.py status
  python3 tools/view_mode.py camera [--z 360] [--keep-gripper] [--dry-run]
  python3 tools/view_mode.py tip [--z 250]
  python3 tools/view_mode.py move --dx 50 --dyaw 10
  python3 tools/view_mode.py frame [base|table]      # show / set the coordinate frame
"""
import argparse
import os
import subprocess
import sys
import time

import numpy as np
from scipy.spatial import ConvexHull

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gravity_match as gm  # noqa: E402

NS = '/dsr01'
TIP = 0.0349                  # closed fingertip beyond gripper_tcp along the tool axis [m]
COLOR_OFFSET = (0.0, -0.059, 0.0)   # colour imager in camera_link (D455)
CLOSED, OPEN = 1.1192, 0.0126       # rh_r1 [rad] at 734 / 0 pulses
DOWN = np.array([0.0, 0.0, -1.0])
LEVEL_TOL_DEG = 0.3
CFG_DIR = os.path.expanduser('~/.ros/cafeos')
SETTINGS = os.path.join(CFG_DIR, 'view_mode.yaml')
TABLE_TF = os.path.join(CFG_DIR, 'table_tf.yaml')


# ---------------------------------------------------------------------------- frames
def load_table_tf(path=TABLE_TF):
    """T_world_base from table_tf.yaml, or None."""
    if not os.path.exists(path):
        return None
    rows, take = [], False
    for line in open(path):
        if line.startswith('T_world_base:'):
            take = True
            continue
        if take and line.strip().startswith('- ['):
            rows.append([float(v) for v in line.strip()[3:].rstrip(']').split(',')])
    if len(rows) != 4:
        raise ValueError(f'{path}: T_world_base not found')
    return np.array(rows)


def read_setting(key, default):
    if os.path.exists(SETTINGS):
        for line in open(SETTINGS):
            if line.split(':')[0].strip() == key:
                return line.split(':', 1)[1].split('#')[0].strip()
    return default


def write_setting(key, value):
    os.makedirs(CFG_DIR, exist_ok=True)
    lines = [ln for ln in (open(SETTINGS).readlines() if os.path.exists(SETTINGS) else [])
             if ln.split(':')[0].strip() != key]
    lines.append(f'{key}: {value}\n')
    open(SETTINGS, 'w').writelines(lines)


class Frame:
    """Coordinate frame for inputs/outputs; T = frame pose in base_link (4x4)."""

    def __init__(self, name, T):
        self.name, self.T = name, T
        self.R, self.t = T[:3, :3], T[:3, 3]
        self.down = self.R @ DOWN                 # "straight down" in base coordinates

    def to_frame(self, p):
        return self.R.T @ (p - self.t)

    def to_base(self, p):
        return self.R @ p + self.t


class Table:
    """Clearance of base-frame points to the table surface."""

    def __init__(self, T_wb, table_z_mm):
        self.T_wb, self.z0 = T_wb, table_z_mm / 1000.0
        self.desc = 'measured plane (table_tf.yaml)' if T_wb is not None else f'level z {table_z_mm:.1f} mm'

    def clearance(self, P):
        if self.T_wb is None:
            return P[:, 2] - self.z0
        return P @ self.T_wb[2, :3] + self.T_wb[2, 3]


# ---------------------------------------------------------------------------- geometry
def zyz_to_R(a, b, c):
    a, b, c = np.radians([a, b, c])
    rz = lambda t: np.array([[np.cos(t), -np.sin(t), 0], [np.sin(t), np.cos(t), 0], [0, 0, 1]])  # noqa: E731
    ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    return rz(a) @ ry @ rz(c)


def R_to_zyz(R):
    s = np.hypot(R[0, 2], R[1, 2])
    b = np.arctan2(s, R[2, 2])
    if s > 1e-6:
        a, c = np.arctan2(R[1, 2], R[0, 2]), np.arctan2(R[2, 1], -R[2, 0])
    elif R[2, 2] > 0:
        a, c = np.arctan2(R[1, 0], R[0, 0]), 0.0
    else:                                   # b = 180: R = Rz(a - c) diag(-1, 1, -1)
        a, c = np.arctan2(-R[1, 0], -R[0, 0]), 0.0
    return np.degrees([a, b, c])


def rot_between(u, v):
    """Smallest rotation taking unit vector u to unit vector v."""
    u, v = u / np.linalg.norm(u), v / np.linalg.norm(v)
    w, c = np.cross(u, v), float(np.dot(u, v))
    if np.linalg.norm(w) < 1e-9:
        if c > 0:
            return np.eye(3)
        raise ValueError('axis points straight up: no unique rotation')
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


def axis_angle(R):
    ang = np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))
    if ang < 1e-9:
        return np.array([0, 0, 1.0]), 0.0
    ax = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    n = np.linalg.norm(ax)
    if n < 1e-9:                       # 180 deg
        w, V = np.linalg.eigh((R + np.eye(3)) / 2)
        return V[:, -1], ang
    return ax / n, ang


def axrot(ax, ang):
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


# ---------------------------------------------------------------------------- tool model
def expand_urdf(path):
    if path:
        return open(path).read()
    from ament_index_python.packages import get_package_share_directory
    x = os.path.join(get_package_share_directory('e0509_gripper_description'), 'urdf',
                     'e0509_rh_p12_rn_a.urdf.xacro')
    return subprocess.run(['xacro', x], check=True, capture_output=True, text=True).stdout


def read_stl(path):
    data = open(path, 'rb').read()
    if data[:5] == b'solid' and b'facet' in data[:400]:
        v = [list(map(float, ln.split()[1:4])) for ln in data.decode(errors='ignore').splitlines()
             if ln.strip().startswith('vertex')]
        return np.array(v)
    n = int(np.frombuffer(data[80:84], np.uint32)[0])
    rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)),
                                                               ('a', '<u2')]))
    return rec['v'].reshape(-1, 3).astype(float)


def resolve(uri):
    if uri.startswith('package://'):
        from ament_index_python.packages import get_package_share_directory
        pkg, rel = uri[len('package://'):].split('/', 1)
        return os.path.join(get_package_share_directory(pkg), rel)
    return uri.replace('file://', '')


class ToolModel:
    """Reference frames and hull points of everything below link_6, in link_6 coordinates."""

    def __init__(self, urdf_xml):
        from urdf_parser_py.urdf import URDF
        gm.r = URDF.from_xml_string(urdf_xml)
        self.ref = {}
        pts = []
        for i, a in enumerate((CLOSED, OPEN)):
            q = {f: a for f in ('rh_r1', 'rh_r2', 'rh_l1', 'rh_l2')}
            T, _ = gm.fk(q)
            inv6 = np.linalg.inv(T['link_6'])
            if i == 0:
                tcp = inv6 @ T['gripper_tcp']
                self.ref['tip'] = (tcp[:3, 3] + tcp[:3, 2] * TIP, tcp[:3, 2])
                cl = inv6 @ T['camera_link']
                self.ref['camera'] = (cl[:3, 3] + cl[:3, :3] @ np.array(COLOR_OFFSET), cl[:3, 0])
            for name in gm.descendants('joint_6'):
                fingers = name.startswith('rh_p12_rn_') and name != 'rh_p12_rn_base'
                if name == 'link_6' or (i == 1 and not fingers):   # open pass: fingers only
                    continue
                L = gm.r.link_map[name]
                for vis in (L.visuals or []):
                    g = vis.geometry
                    if not hasattr(g, 'filename'):
                        continue
                    v = read_stl(resolve(g.filename)) * np.array(g.scale or [1, 1, 1])
                    if len(v) > 8:
                        v = v[ConvexHull(v).vertices]
                    Tv = inv6 @ T[name] @ gm.tf(vis.origin)
                    pts.append(v @ Tv[:3, :3].T + Tv[:3, 3])
        self.points = np.vstack(pts)


# ---------------------------------------------------------------------------- planning
def current_mode(model, R, fr):
    best = None
    for m, (_, ax) in model.ref.items():
        tilt = np.degrees(np.arccos(np.clip(np.dot(R @ ax, fr.down), -1, 1)))
        if tilt <= LEVEL_TOL_DEG and (best is None or tilt < best[1]):
            best = (m, tilt)
    return best[0] if best else None


def ref_pose(model, mode, R, p):
    pt, ax = model.ref[mode]
    return R @ pt + p, R @ ax


def plan_switch(model, R, p, mode, fr, z=None):
    """Put `mode`'s point on the vertical line (frame vertical) of the current point."""
    cur = current_mode(model, R, fr) or 'tip'
    line_pt = fr.to_frame(ref_pose(model, cur, R, p)[0])
    pt, ax = model.ref[mode]
    Rn = rot_between(R @ ax, fr.down) @ R
    zn = fr.to_frame(R @ pt + p)[2] if z is None else z / 1000.0
    target = fr.to_base(np.array([line_pt[0], line_pt[1], zn]))
    return Rn, target - Rn @ pt


def plan_move(model, R, p, mode, fr, a):
    pt, _ = model.ref[mode]
    t = fr.to_frame(R @ pt + p)
    for i, (k, dk) in enumerate((('x', 'dx'), ('y', 'dy'), ('z', 'dz'))):
        if getattr(a, k) is not None:
            t[i] = getattr(a, k) / 1000.0
        t[i] += (getattr(a, dk) or 0.0) / 1000.0
    Rn = axrot(fr.R[:, 2], np.radians(a.dyaw or 0.0)) @ R     # yaw about the frame vertical
    return Rn, fr.to_base(t) - Rn @ pt


def sweep_lowest(model, table, R0, p0, R1, p1, n=25):
    """Smallest table clearance of the tool hull along the interpolated path [m]."""
    ax, ang = axis_angle(R1 @ R0.T)
    low = np.inf
    for s in np.linspace(0, 1, n):
        Rs = axrot(ax, ang * s) @ R0
        ps = p0 + (p1 - p0) * s
        low = min(low, float(np.min(table.clearance(model.points @ Rs.T + ps))))
    return low


# ---------------------------------------------------------------------------- robot I/O
class Robot:
    def __init__(self):
        import rclpy
        from rclpy.action import ActionClient
        from control_msgs.action import GripperCommand
        from dsr_msgs2.srv import CheckMotion, GetCurrentPosx, MoveLine
        self.rclpy, self.GripperCommand = rclpy, GripperCommand
        self.S = dict(CheckMotion=CheckMotion, GetCurrentPosx=GetCurrentPosx, MoveLine=MoveLine)
        rclpy.init()
        self.n = rclpy.create_node('view_mode')
        self.cli = {}
        self.grip = ActionClient(self.n, GripperCommand, f'{NS}/gripper/gripper_cmd')

    def call(self, name, srv, req, timeout=5.0):
        c = self.cli.get(name) or self.n.create_client(self.S[srv], f'{NS}/{name}')
        self.cli[name] = c
        if not c.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f'{name} not available')
        f = c.call_async(req)
        self.rclpy.spin_until_future_complete(self.n, f, timeout_sec=timeout)
        if not f.done():
            raise RuntimeError(f'{name} timed out')
        return f.result()

    def posx(self):
        r = self.call('aux_control/get_current_posx', 'GetCurrentPosx',
                      self.S['GetCurrentPosx'].Request(ref=0))
        d = list(r.task_pos_info[0].data[:6])
        return zyz_to_R(*d[3:6]), np.array(d[:3]) / 1000.0

    def move_line(self, R, p, v, w):
        pos = list(p * 1000.0) + list(R_to_zyz(R))
        req = self.S['MoveLine'].Request(pos=[float(x) for x in pos], vel=[v, w], acc=[2 * v, 2 * w],
                                         time=0.0, radius=0.0, ref=0, mode=0, blend_type=0, sync_type=1)
        if not self.call('motion/move_line', 'MoveLine', req).success:
            raise RuntimeError('move_line rejected')
        t0 = time.time()
        time.sleep(0.5)
        while self.call('motion/check_motion', 'CheckMotion', self.S['CheckMotion'].Request()).status != 0:
            if time.time() - t0 > 60:
                raise RuntimeError('motion overdue')
            time.sleep(0.05)

    def open_gripper(self):
        if not self.grip.wait_for_server(timeout_sec=2.0):
            raise RuntimeError('gripper action server not available')
        g = self.GripperCommand.Goal()
        g.command.position, g.command.max_effort = 0.110, 150.0
        f = self.grip.send_goal_async(g)
        self.rclpy.spin_until_future_complete(self.n, f, timeout_sec=3.0)
        gh = f.result()
        if gh is None or not gh.accepted:
            raise RuntimeError('gripper goal rejected')
        r = gh.get_result_async()
        self.rclpy.spin_until_future_complete(self.n, r, timeout_sec=12.0)
        print(f'gripper open: {r.result().result.position * 1000:.1f} mm', flush=True)


def fmt(R, p):
    return f'flange [{", ".join(f"{x:.1f}" for x in p * 1000)}] zyz [{", ".join(f"{x:.1f}" for x in R_to_zyz(R))}]'


def describe(model, R, p, fr):
    mode = current_mode(model, R, fr)
    print(f'frame: {fr.name}   mode: {mode or "none (no reference axis vertical in this frame)"}   {fmt(R, p)}')
    for m in ('tip', 'camera'):
        pt, ax = ref_pose(model, m, R, p)
        tilt = np.degrees(np.arccos(np.clip(np.dot(ax, fr.down), -1, 1)))
        q = fr.to_frame(pt) * 1000
        print(f'  {m:6s} point [{", ".join(f"{x:.1f}" for x in q)}] mm ({fr.name}), axis tilt {tilt:.2f} deg')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['status', 'tip', 'camera', 'move', 'frame'])
    ap.add_argument('value', nargs='?', choices=['base', 'table'], help='frame: new setting')
    ap.add_argument('--frame', choices=['base', 'table'], help='override the stored frame setting')
    ap.add_argument('--z', type=float, help='height of the reference point [mm, in the frame]')
    ap.add_argument('--x', type=float)
    ap.add_argument('--y', type=float)
    ap.add_argument('--dx', type=float)
    ap.add_argument('--dy', type=float)
    ap.add_argument('--dz', type=float)
    ap.add_argument('--dyaw', type=float, help='deg about the vertical through the reference point')
    ap.add_argument('--keep-gripper', action='store_true', help='camera mode: do not open the gripper')
    ap.add_argument('--vel', type=float, default=30.0, help='mm/s')
    ap.add_argument('--rot-vel', type=float, default=15.0, help='deg/s')
    ap.add_argument('--table-z', type=float, default=-26.4,
                    help='level table [mm, base frame], used only without table_tf.yaml')
    ap.add_argument('--margin', type=float, default=15.0, help='mm the tool must stay above the table')
    ap.add_argument('--urdf', help='expanded URDF (default: xacro of the installed description)')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    if not (0 < a.vel <= 100 and 0 < a.rot_vel <= 30):
        sys.exit('--vel must be in (0, 100] mm/s and --rot-vel in (0, 30] deg/s')

    T_wb = load_table_tf()
    if a.cmd == 'frame':
        if a.value:
            if a.value == 'table' and T_wb is None:
                sys.exit(f'no {TABLE_TF}: run tools/bed_level.py + tools/table_tf.py first')
            write_setting('frame', a.value)
        print(f'frame: {read_setting("frame", "base")}  ({SETTINGS})')
        return
    fname = a.frame or read_setting('frame', 'base')
    if fname == 'table':
        if T_wb is None:
            sys.exit(f'frame table needs {TABLE_TF}')
        fr = Frame('table', np.linalg.inv(T_wb))
    else:
        fr = Frame('base', np.eye(4))
    table = Table(T_wb, a.table_z)

    model = ToolModel(expand_urdf(a.urdf))
    rob = Robot()
    try:
        R, p = rob.posx()
        describe(model, R, p, fr)
        if a.cmd == 'status':
            return
        if a.cmd == 'move':
            mode = current_mode(model, R, fr)
            if mode is None:
                sys.exit(f'no mode active in frame {fr.name}: run `tip` or `camera` first')
            Rn, pn = plan_move(model, R, p, mode, fr, a)
        else:
            Rn, pn = plan_switch(model, R, p, a.cmd, fr, a.z)
        low = sweep_lowest(model, table, R, p, Rn, pn) * 1000.0
        print(f'plan: {fmt(Rn, pn)}')
        print(f'smallest table clearance along the path {low:.1f} mm ({table.desc}, margin {a.margin:.0f})')
        if low < a.margin:
            sys.exit('REFUSED: the tool would come closer to the table than the margin')
        if a.dry_run:
            return
        if a.cmd == 'camera' and not a.keep_gripper:
            rob.open_gripper()
        rob.move_line(Rn, pn, a.vel, a.rot_vel)
        R, p = rob.posx()
        describe(model, R, p, fr)
    finally:
        rob.n.destroy_node()
        rob.rclpy.shutdown()


if __name__ == '__main__':
    main()
