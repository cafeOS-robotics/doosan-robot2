#!/usr/bin/env python3
"""Table (world) <-> robot base transform from bed_level.py probe heights.

Input: CSV with x_mm, y_mm, tip_z_mm (closed-fingertip contact heights in the robot base frame).
A plane z = c0 + a x + b y is fitted; the table frame `world` is defined as
  origin  the foot of the perpendicular from the base_link origin onto the table plane
  z       the table normal (up)
  x       base_link x projected onto the table plane
  y       z cross x
so base_link sits straight "above" the world origin and its yaw about the table normal is 0.

Prints T_world_base (and its inverse), the residuals, the xacro argument
  world_to_base:="x y z roll pitch yaw"   (m, rad; URDF fixed-axis rpy)
for e0509_rh_p12_rn_a.urdf.xacro / display.launch.py, a static_transform_publisher line,
and writes a YAML. The YAML is cell calibration: keep it out of the repository (default
~/.ros/cafeos/table_tf.yaml).

  python3 tools/table_tf.py bed.csv [--out ~/.ros/cafeos/table_tf.yaml]
  python3 tools/table_tf.py --arg ~/.ros/cafeos/table_tf.yaml      # print the xacro value only
"""
import argparse
import csv
import datetime
import os
import sys

import numpy as np


def fit_plane(pts):
    A = np.c_[np.ones(len(pts)), pts[:, 0], pts[:, 1]]
    c, *_ = np.linalg.lstsq(A, pts[:, 2], rcond=None)
    return c, pts[:, 2] - A @ c


def table_frame(c):
    """T_base_world (world = table frame) from plane z = c0 + a x + b y [m]."""
    c0, a, b = c
    n = np.array([-a, -b, 1.0])
    n /= np.linalg.norm(n)
    o = (c0 * n[2]) * n                      # foot of the perpendicular from the base origin
    x = np.array([1.0, 0, 0]) - n[0] * n
    x /= np.linalg.norm(x)
    y = np.cross(n, x)
    T = np.eye(4)
    T[:3, :3] = np.c_[x, y, n]
    T[:3, 3] = o
    return T


def rpy(R):
    """URDF fixed-axis roll-pitch-yaw: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    pitch = np.arcsin(-np.clip(R[2, 0], -1, 1))
    roll = np.arctan2(R[2, 1], R[2, 2])
    yaw = np.arctan2(R[1, 0], R[0, 0])
    return np.array([roll, pitch, yaw])


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv', nargs='?')
    ap.add_argument('--out', default='~/.ros/cafeos/table_tf.yaml')
    ap.add_argument('--arg', metavar='YAML', help='print the world_to_base value stored in YAML and exit')
    a = ap.parse_args()
    if a.arg:
        for line in open(os.path.expanduser(a.arg)):
            if line.startswith('world_to_base:'):
                print(line.split('"')[1])
                return
        sys.exit('world_to_base not found')
    if not a.csv:
        ap.error('csv is required')

    rows = list(csv.DictReader(open(a.csv)))
    pts = np.array([[float(r['x_mm']), float(r['y_mm']), float(r['tip_z_mm'])] for r in rows]) / 1000.0
    if len(pts) < 3:
        sys.exit('need at least 3 points')
    c, res = fit_plane(pts)
    T_bw = table_frame(c)
    T_wb = np.linalg.inv(T_bw)
    xyz, ang = T_wb[:3, 3], rpy(T_wb[:3, :3])
    # check: rebuilding from xyz/rpy gives the same matrix, and the probe points lie at world z ~ 0
    assert np.allclose(rpy_to_R(*ang), T_wb[:3, :3], atol=1e-9)
    pw = (T_wb[:3, :3] @ pts.T).T + T_wb[:3, 3]
    tilt = np.degrees(np.arccos(T_bw[2, 2]))

    np.set_printoptions(precision=6, suppress=True)
    print(f'{len(pts)} points; plane z = {c[0] * 1000:.2f} mm + {c[1] * 1000:.3f} mm/m x + {c[2] * 1000:.3f} mm/m y')
    print(f'table tilt vs base: {tilt:.3f} deg (x {np.degrees(np.arctan(c[1])):+.3f}, y {np.degrees(np.arctan(c[2])):+.3f}); '
          f'base origin {xyz[2] * 1000:.2f} mm above the table along its normal')
    print(f'probe points in world: z rms {np.sqrt(np.mean(pw[:, 2] ** 2)) * 1000:.2f} mm, max {np.abs(pw[:, 2]).max() * 1000:.2f} mm')
    print('T_world_base =\n', T_wb)
    print('T_base_world =\n', T_bw)
    arg = ' '.join(f'{round(v, 6) + 0.0:.6f}' for v in list(xyz) + list(ang))   # no '-0.000000'
    print(f'\nxacro / launch:  world_to_base:="{arg}"')
    print('static TF:       ros2 run tf2_ros static_transform_publisher '
          f'--x {xyz[0]:.6f} --y {xyz[1]:.6f} --z {xyz[2]:.6f} '
          f'--roll {ang[0]:.6f} --pitch {ang[1]:.6f} --yaw {ang[2]:.6f} --frame-id world --child-frame-id base_link')

    out = os.path.expanduser(a.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w') as f:
        f.write(f'# table (world) -> base_link, from {os.path.abspath(a.csv)}\n')
        f.write(f'# {datetime.datetime.now().isoformat(timespec="seconds")}, tools/table_tf.py; cell calibration, do not commit\n')
        f.write(f'world_to_base: "{arg}"   # x y z [m] roll pitch yaw [rad]\n')
        f.write(f'plane_base_mm: [{c[0] * 1000:.4f}, {c[1] * 1000:.5f}, {c[2] * 1000:.5f}]   # z = c0 + c1 x[m] + c2 y[m]\n')
        f.write(f'tilt_deg: {tilt:.4f}\n')
        f.write(f'residual_rms_mm: {np.sqrt(np.mean(res ** 2)) * 1000:.3f}\n')
        f.write('T_world_base:\n' + ''.join(f'  - [{", ".join(f"{v:.9f}" for v in row)}]\n' for row in T_wb))
    print(f'\nwrote {out}')


if __name__ == '__main__':
    main()
