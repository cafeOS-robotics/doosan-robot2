#!/usr/bin/env python3
"""Offline payload (grasped object) estimate from a /dsr01/state/joint_load recording.

Read-only: works on CSV files written by payload_sweep.py (or any recording with the
same columns). Nothing is sent to the robot.

Model, per sample and per joint j that is MOVING at near-constant speed:

    y_j = Y_j(q) . theta  [+ coulomb_j * sign(qdot_j)]

  theta = [m]                         (default: COM fixed at the TCP + --com-offset)
        = [m, m*cx, m*cy, m*cz]       (--full; COM in the link_6 frame)
  y_j   = holding torque the object needs at joint j, from
          ext   : -external_joint_torque - tool_hold     (controller has no tool set)
          motor : motor_torque - (arm + tool holding torque from the URDF)

Rules learned on the real arm (2026-12-26):
  * external torque is exactly 0 on joints that are not moving, so only moving joints'
    rows are used (a stationary 0 would pull the mass toward 0);
  * J1 (vertical axis) and a vertical-tool J6 carry no gravity information;
  * friction is a directional bias: both directions are needed, and a per-joint coulomb
    term is fitted when both are present;
  * --baseline: the same path recorded with an empty gripper. It is matched per joint,
    direction and angle and subtracted, which removes the tool-model error and most of
    the periodic gear ripple.

  python3 tools/payload_estimate.py full.urdf load.csv [--baseline empty.csv [--baseline-mode mean|angle]]
          [--signal ext|motor] [--full] [--com-offset 0 0 0.05]
"""
import argparse
import csv
import os
import sys

import numpy as np
from urdf_parser_py.urdf import URDF

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gravity_match as gm  # noqa: E402

G = 9.81
ARM = {'base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6'}
FINGERS = ('rh_r1', 'rh_r2', 'rh_l1', 'rh_l2')
GRAVITY_JOINTS = (1, 2, 3, 4, 5)          # J2..J6 (0-based); J1 has no gravity term


def load(path):
    rows = list(csv.DictReader(open(path)))
    if not rows:
        sys.exit(f'{path}: empty')
    arr = lambda f: np.array([[float(r[f'{f}_{i + 1}']) for i in range(6)] for r in rows])  # noqa: E731
    t = np.array([float(r['t']) for r in rows])
    return dict(t=t - t[0], q=arr('position_deg'), ext=arr('rt_external_joint_torque'),
                mt=arr('rt_motor_torque'), grav=arr('rt_gravity_torque'))


def joint_velocity(t, q):
    """position_deg refreshes at ~10 Hz inside a 100 Hz stream: differentiate at the
    refresh points, then interpolate back to every sample [deg/s]."""
    v = np.zeros_like(q)
    for j in range(6):
        idx = np.r_[0, np.where(np.diff(q[:, j]) != 0)[0] + 1]
        if len(idx) < 3:
            continue
        tk, qk = t[idx], q[idx, j]
        vk = np.gradient(qk, tk)
        v[:, j] = np.interp(t, tk, vk)
    return v


def select_moving(q, v, min_speed, steady, trim):
    """Mask [n, 6]: joint moving one way, its speed within `steady` of that run's median
    speed, and more than `trim` deg from where the run starts and ends (acceleration,
    deceleration and the stale 10 Hz position at turnarounds)."""
    sp = np.abs(v)
    mask = np.zeros_like(v, bool)
    for j in range(6):
        moving = sp[:, j] > min_speed
        sgn = np.sign(v[:, j]) * moving
        edges = np.r_[0, np.where(np.diff(sgn) != 0)[0] + 1, len(sgn)]
        for a, b in zip(edges[:-1], edges[1:]):
            if sgn[a] == 0 or b - a < 10:
                continue
            qa, qb = q[a, j], q[b - 1, j]
            lo, hi = min(qa, qb) + trim, max(qa, qb) - trim
            seg = slice(a, b)
            med = np.median(sp[seg, j])
            mask[seg, j] = ((q[seg, j] > lo) & (q[seg, j] < hi)
                            & (np.abs(sp[seg, j] - med) <= steady * med))
    return mask


class Model:
    def __init__(self, urdf, com_offset):
        gm.r = URDF.from_xml_string(open(urdf).read())
        self.com_offset = np.asarray(com_offset, float)

    def terms(self, qdeg):
        """Per sample: tool holding torque (6), arm+tool holding torque (6),
        mass-only regressor (6), full regressor (6x4)."""
        q = {f'joint_{i + 1}': np.radians(qdeg[i]) for i in range(6)}
        for f in FINGERS:
            q[f] = 1.0
        T, jf = gm.fk(q)
        bare, _ = gm.gravity(q, lambda l: l in ARM)
        full, _ = gm.gravity(q)
        p6, R6 = T['link_6'][:3, 3], T['link_6'][:3, :3]
        tcp = T['gripper_tcp']
        pc = tcp[:3, 3] + tcp[:3, :3] @ self.com_offset
        F = np.array([0.0, 0.0, -G])
        tool, hold, ym, yf = np.zeros(6), np.zeros(6), np.zeros(6), np.zeros((6, 4))
        for j in range(6):
            name = f'joint_{j + 1}'
            p, z = jf[name]
            tool[j] = -(full[name] - bare[name])
            hold[j] = -full[name]
            ym[j] = -np.dot(z, np.cross(pc - p, F))
            yf[j] = [-np.dot(z, np.cross(p6 - p, F))] + [-np.dot(z, np.cross(R6[:, k], F)) for k in range(3)]
        return tool, hold, ym, yf


def measurement(d, model, signal, stride):
    n = len(d['t'])
    keep = np.arange(0, n, stride)
    tool = np.zeros((len(keep), 6)); hold = np.zeros_like(tool)
    ym = np.zeros_like(tool); yf = np.zeros((len(keep), 6, 4))
    for k, i in enumerate(keep):
        tool[k], hold[k], ym[k], yf[k] = model.terms(d['q'][i])
    if signal == 'ext':
        y = -d['ext'][keep] - tool
    else:
        y = d['mt'][keep] - hold
    return keep, y, ym, yf


def subtract_baseline(qa, va, ya, qb, vb, yb, mb, mode='mean'):
    """Per joint and direction subtract the baseline: its mean over the shared angle range
    (mode 'mean', robust for short sweeps), or its value interpolated at the same angle
    (mode 'angle', also cancels gear ripple but needs long runs: the 10 Hz position is
    stale by up to 0.1 s, which misaligns the ripple on short sweeps)."""
    out = np.full_like(ya, np.nan)
    for j in range(6):
        for s in (1, -1):
            sel_b = mb[:, j] & (np.sign(vb[:, j]) == s)
            if sel_b.sum() < 20:
                continue
            o = np.argsort(qb[sel_b, j])
            xb, ybj = qb[sel_b, j][o], yb[sel_b, j][o]
            sel_a = np.sign(va[:, j]) == s
            inside = sel_a & (qa[:, j] >= xb[0]) & (qa[:, j] <= xb[-1])
            if mode == 'angle':
                out[inside, j] = ya[inside, j] - np.interp(qa[inside, j], xb, ybj)
            else:
                out[inside, j] = ya[inside, j] - ybj.mean()
    return out


def solve(rows_y, rows_reg, rows_joint, rows_sign, n_theta):
    joints = sorted(set(rows_joint))
    both = [j for j in joints if {1, -1} <= set(rows_sign[rows_joint == j])]
    cols = [rows_reg]
    for j in both:                                   # coulomb per joint seen both ways
        cols.append(((rows_joint == j) * rows_sign)[:, None])
    A = np.hstack(cols)
    keep = np.ones(len(rows_y), bool)
    for _ in range(10):                              # robust: drop > 4 sigma (MAD)
        x, *_ = np.linalg.lstsq(A[keep], rows_y[keep], rcond=None)
        r = rows_y - A @ x
        sig = 1.4826 * np.median(np.abs(r[keep] - np.median(r[keep])))
        new = np.abs(r) <= max(4 * sig, 1e-3)
        if (new == keep).all():
            break
        keep = new
    # block bootstrap (blocks of 10 rows) for the spread
    rng = np.random.default_rng(0)
    idx = np.where(keep)[0]
    blocks = [idx[i:i + 10] for i in range(0, len(idx), 10)]
    boots = []
    for _ in range(300):
        s = np.concatenate([blocks[k] for k in rng.integers(0, len(blocks), len(blocks))])
        xb, *_ = np.linalg.lstsq(A[s], rows_y[s], rcond=None)
        boots.append(xb[:n_theta])
    return x, np.std(boots, axis=0), keep, r, both


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('urdf')
    ap.add_argument('load_csv')
    ap.add_argument('--baseline', help='same path recorded with an empty gripper')
    ap.add_argument('--baseline-mode', choices=('mean', 'angle'), default='mean')
    ap.add_argument('--signal', choices=('ext', 'motor'), default='ext')
    ap.add_argument('--full', action='store_true', help='also estimate the COM (needs varied wrist poses)')
    ap.add_argument('--com-offset', type=float, nargs=3, default=(0.0, 0.0, 0.0),
                    help='mass-only mode: object COM in the TCP frame [m]')
    ap.add_argument('--min-speed', type=float, default=1.0, help='deg/s')
    ap.add_argument('--steady', type=float, default=0.3, help='allowed speed deviation from local median')
    ap.add_argument('--trim', type=float, default=1.5, help='deg dropped at both ends of each run')
    ap.add_argument('--stride', type=int, default=3, help='use every n-th sample')
    a = ap.parse_args()

    model = Model(a.urdf, a.com_offset)
    d = load(a.load_csv)
    v = joint_velocity(d['t'], d['q'])
    mask = select_moving(d['q'], v, a.min_speed, a.steady, a.trim)
    keep, y, ym, yf = measurement(d, model, a.signal, a.stride)
    q, v, mask = d['q'][keep], v[keep], mask[keep]
    if a.signal == 'ext':                            # ext is 0 whenever a joint is not moving
        mask &= np.abs(d['ext'][keep]) > 0
    if a.baseline:
        b = load(a.baseline)
        vb = joint_velocity(b['t'], b['q'])
        mb = select_moving(b['q'], vb, a.min_speed, a.steady, a.trim)
        kb, yb, _, _ = measurement(b, model, a.signal, a.stride)
        mbk = mb[kb] & ((np.abs(b['ext'][kb]) > 0) if a.signal == 'ext' else True)
        y = subtract_baseline(q, v, y, b['q'][kb], vb[kb], yb, mbk, a.baseline_mode)
        mask &= np.isfinite(y)

    rows = [(i, j) for i in range(len(keep)) for j in GRAVITY_JOINTS if mask[i, j]]
    if len(rows) < 20:
        sys.exit(f'only {len(rows)} usable rows: no joint with gravity information moved at steady speed')
    ri = np.array([i for i, _ in rows]); rj = np.array([j for _, j in rows])
    Y = yf[ri, rj] if a.full else ym[ri, rj][:, None]
    if a.full:
        sv = np.linalg.svd(Y / np.linalg.norm(Y, axis=0), compute_uv=False)
        if sv[-1] / sv[0] < 1e-2:
            print(f'COM not identifiable from this motion (condition {sv[0] / sv[-1]:.0f}): '
                  'it needs J4/J5 moves that change the wrist orientation. Falling back to mass only.')
            a.full = False
            Y = ym[ri, rj][:, None]
    sgn = np.sign(v[ri, rj])
    # a baseline at the same speed already removes the tool-model error and friction
    x, sd, ok, res, both = solve(y[ri, rj], Y, rj, sgn, Y.shape[1])

    used = sorted(set(rj[ok] + 1))
    print(f'signal {a.signal}{" minus baseline" if a.baseline else ""}; rows {ok.sum()} of {len(rows)} '
          f'(dropped {(~ok).sum()} outliers); moving joints used: {["J%d" % j for j in used]}')
    print(f'coulomb fitted for: {["J%d" % (j + 1) for j in both] or "none"} '
          f'-> {np.round(x[Y.shape[1]:], 3)} Nm')
    print(f'residual rms {np.sqrt(np.mean(res[ok] ** 2)):.3f} Nm')
    m = x[0]
    if a.full:
        c = x[1:4] / m * 1000
        if abs(m) < 3 * sd[0]:
            print(f'mass {m * 1000:.0f} g (+-{sd[0] * 1000:.0f}): too small to place a COM')
        else:
            print(f'mass {m * 1000:.0f} g (+-{sd[0] * 1000:.0f}), COM link_6 {np.round(c, 1)} mm '
                  f'(+-{np.round(sd[1:4] / abs(m) * 1000, 1)})')
    else:
        print(f'mass {m * 1000:.0f} g (+-{sd[0] * 1000:.0f} g bootstrap; bias from friction/model not included)')


if __name__ == '__main__':
    main()
