"""Reachability and collision check for tool-down poses of the E0509 + gripper + camera.

IK (damped least squares, seeded, so it stays on the seed's branch) plus, per pose: joint
limits, table clearance (fingers may touch when touch=True), the base plate, and minimum
surface distance between the tool (gripper, bracket, camera) and arm links base..link_5,
and between non-adjacent arm links. Surfaces are sampled from the collision meshes (the
Doosan .dae collision meshes are read from the identical MuJoCo STL assets).
Call init(urdf_xml) first.
"""
import os
import sys

import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gravity_match as gm
from view_mode import read_stl, resolve

MJ = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'dsr_description2', 'mujoco_models',
                  'e0509', 'assets')
TABLE = -0.0264                       # table surface, base frame [m] (touch tests 2026-12-26)
TIP_OFF = 0.15485                     # flange -> closed fingertip
J = [f'joint_{i}' for i in range(1, 7)]
LIM = {}
FING = {f: 1.1192 for f in ('rh_r1', 'rh_r2', 'rh_l1', 'rh_l2')}


def surface(v, spacing=0.008):
    tri = v.reshape(-1, 3, 3)
    a = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    n = np.maximum(1, (a / spacing ** 2).astype(int))
    rng = np.random.default_rng(0)
    idx = np.repeat(np.arange(len(tri)), n)
    r1, r2 = rng.random(len(idx)), rng.random(len(idx))
    s = np.sqrt(r1)
    t = tri[idx]
    p = (1 - s)[:, None] * t[:, 0] + (s * (1 - r2))[:, None] * t[:, 1] + (s * r2)[:, None] * t[:, 2]
    return np.vstack([p, tri.reshape(-1, 3)])


def box_pts(size, spacing=0.008):
    sx, sy, sz = [s / 2 for s in size]
    g = lambda a: np.linspace(-a, a, max(2, int(2 * a / spacing) + 1))  # noqa: E731
    pts = []
    for X in g(sx):
        for Y in g(sy):
            pts += [(X, Y, -sz), (X, Y, sz)]
    for X in g(sx):
        for Z in g(sz):
            pts += [(X, -sy, Z), (X, sy, Z)]
    for Y in g(sy):
        for Z in g(sz):
            pts += [(-sx, Y, Z), (sx, Y, Z)]
    return np.array(pts)


geo = {}
TOOL, FINGERS, PAIRS, EXCLUDE, TREE, BOX = [], [], [], set(), {}, {}
ARM = ['base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6']


def fk(qv):
    q = dict(zip(J, qv)); q.update(FING)
    T, _ = gm.fk(q)
    B = np.linalg.inv(T['base_link'])
    return {k: B @ v for k, v in T.items()}


def world(T, name):
    P = geo[name]; M = T[name]
    return P @ M[:3, :3].T + M[:3, 3]


R_DOWN = np.diag([-1.0, 1.0, -1.0])


def target_flange(tip_xyz, yaw_deg=0.0):
    t = np.radians(yaw_deg)
    Rz = np.array([[np.cos(t), -np.sin(t), 0], [np.sin(t), np.cos(t), 0], [0, 0, 1]])
    R = Rz @ R_DOWN
    return R, np.array(tip_xyz) - R @ np.array([0, 0, TIP_OFF])


def ik(R, p, seed, iters=200):
    q = np.array(seed, float)
    for _ in range(iters):
        T = fk(q)[ 'link_6']
        e = np.concatenate([p - T[:3, 3], 0.5 * (np.cross(T[:3, 0], R[:, 0]) + np.cross(T[:3, 1], R[:, 1])
                                                + np.cross(T[:3, 2], R[:, 2]))])
        if np.linalg.norm(e[:3]) < 1e-5 and np.linalg.norm(e[3:]) < 1e-5:
            return q, True
        Jm = np.zeros((6, 6)); h = 1e-6
        for i in range(6):
            dq = q.copy(); dq[i] += h
            Td = fk(dq)['link_6']
            Jm[:3, i] = (Td[:3, 3] - T[:3, 3]) / h
            dR = Td[:3, :3] @ T[:3, :3].T
            Jm[3:, i] = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / (2 * h)
        lam = 1e-3
        q = q + Jm.T @ np.linalg.solve(Jm @ Jm.T + lam * np.eye(6), e)
    return q, False




def pair_dist(T, a, b, cap=0.05):
    """Min distance between link a and link b surfaces (capped)."""
    M = np.linalg.inv(T[b]) @ T[a]
    Pa = geo[a] @ M[:3, :3].T + M[:3, 3]
    lo, hi = BOX[b]
    m = np.all((Pa > lo - cap) & (Pa < hi + cap), axis=1)
    if not m.any():
        return cap
    return min(cap, float(TREE[b].query(Pa[m], k=1, distance_upper_bound=cap)[0].min()))


def check(qv, touch=False):
    """Return (ok, report dict). touch: fingers may reach the table."""
    T = fk(qv)
    rep = {}
    for j, v in zip(J, qv):
        lo, hi = LIM[j]
        if not lo + 0.05 < v < hi - 0.05:
            rep['limit'] = j
    zmin = {}
    for n in geo:
        M = T[n]
        zmin[n] = float((geo[n] @ M[2, :3] + M[2, 3]).min())
    low_tool = min(zmin[n] for n in TOOL if not (touch and n in FINGERS))
    low_arm = min(zmin[n] for n in ARM[1:])
    rep['tool_above_table_mm'] = (low_tool - TABLE) * 1000
    rep['arm_above_table_mm'] = (low_arm - TABLE) * 1000
    plate = []
    for n in TOOL + ARM[3:]:
        M = T[n]; W = geo[n] @ M[:3, :3].T + M[:3, 3]
        if np.any((np.abs(W[:, 0]) < 0.12) & (np.abs(W[:, 1]) < 0.14) & (W[:, 2] < 0.02)):
            plate.append(n)
    if plate:
        rep['near_plate'] = plate
    dmin, dpair = 9, None
    for a, b in PAIRS:
        if (a, b) in EXCLUDE:
            continue
        d = pair_dist(T, a, b)
        if d < dmin:
            dmin, dpair = d, (a, b)
    rep['self_min_mm'] = dmin * 1000
    rep['self_pair'] = dpair
    ok = ('limit' not in rep and rep['self_min_mm'] > 15 and 'near_plate' not in rep
          and rep['tool_above_table_mm'] > (5 if touch else 20) and rep['arm_above_table_mm'] > 30)
    return ok, rep



BASEQ = np.radians([0, 0, 90, 0, 90, 0])


def init(urdf_xml):
    from urdf_parser_py.urdf import URDF
    gm.r = URDF.from_xml_string(urdf_xml)
    LIM.update({j: (gm.r.joint_map[j].limit.lower, gm.r.joint_map[j].limit.upper) for j in J})
    geo.clear()
    for L in gm.r.links:
        pts = []
        for c in (L.collisions or []):
            g = c.geometry
            if hasattr(g, 'filename'):
                fn = g.filename
                if fn.endswith('.dae'):
                    fn = os.path.join(MJ, os.path.basename(fn).replace('.dae', '.stl'))
                    v = read_stl(fn) * 0.001
                else:
                    v = read_stl(resolve(fn)) * np.array(g.scale or [1, 1, 1])
                p = surface(v)
            elif hasattr(g, 'size'):
                p = box_pts(g.size)
            elif hasattr(g, 'radius') and hasattr(g, 'length'):
                th = np.linspace(0, 2 * np.pi, 24, endpoint=False)
                zz = np.linspace(-g.length / 2, g.length / 2, 8)
                p = np.array([(g.radius * np.cos(a), g.radius * np.sin(a), z) for a in th for z in zz])
            else:
                continue
            T = gm.tf(c.origin)
            pts.append(p @ T[:3, :3].T + T[:3, 3])
        if pts:
            geo[L.name] = np.vstack(pts)

    TOOL[:] = [l for l in gm.descendants('joint_6') if l != 'link_6' and l in geo]
    FINGERS[:] = [l for l in TOOL if l.startswith('rh_p12_rn_') and l != 'rh_p12_rn_base']
    PAIRS[:] = [(t, a) for t in TOOL for a in ARM[:-1]] + \
        [(a, b) for i, a in enumerate(ARM) for b in ARM[i + 2:]]
    TREE.clear(); TREE.update({n: cKDTree(P) for n, P in geo.items()})
    BOX.clear(); BOX.update({n: (P.min(0), P.max(0)) for n, P in geo.items()})
    EXCLUDE.clear()
    T0 = fk(BASEQ)
    for a, b in PAIRS:            # pairs already touching at home (mount overlap) are not informative
        if pair_dist(T0, a, b) < 0.01:
            EXCLUDE.add((a, b))
