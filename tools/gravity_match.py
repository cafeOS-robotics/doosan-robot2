#!/usr/bin/env python3
"""Static gravity check: torque needed to hold the current pose vs what the motors give.

Reads /dsr01/state/joint_load for a few seconds (read-only, nothing moves), computes the
holding torque from the URDF (bare arm and arm + gripper/bracket/camera) and prints it next
to the controller's gravity model, the joint torque sensor and the measured motor torque
and current.

  xacro .../e0509_rh_p12_rn_a.urdf.xacro > /tmp/full.urdf
  python3 tools/gravity_match.py /tmp/full.urdf [seconds]

Holding torque here = -(torque of gravity), the controller's sign convention.
"""
import sys
import time

import numpy as np
from urdf_parser_py.urdf import URDF
import xml.etree.ElementTree as ET
r = None
def rpy(r_,p,y):
    cr,sr,cp,sp,cy,sy=np.cos(r_),np.sin(r_),np.cos(p),np.sin(p),np.cos(y),np.sin(y)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
def tf(o):
    T=np.eye(4)
    if o is None: return T
    T[:3,:3]=rpy(*(o.rpy or [0,0,0])); T[:3,3]=o.xyz or [0,0,0]; return T
def axrot(ax,q):
    ax=np.array(ax)/np.linalg.norm(ax); K=np.array([[0,-ax[2],ax[1]],[ax[2],0,-ax[0]],[-ax[1],ax[0],0]])
    T=np.eye(4); T[:3,:3]=np.eye(3)+np.sin(q)*K+(1-np.cos(q))*K@K; return T
def fk(q):
    child={j.child:j for j in r.joints}
    T={r.get_root():np.eye(4)}; jframe={}
    def go(link):
        for j in r.joints:
            if j.parent==link:
                Tj=T[link]@tf(j.origin)
                if j.type in('revolute','continuous'):
                    jframe[j.name]=(Tj[:3,3].copy(), Tj[:3,:3]@np.array(j.axis))
                    Tj=Tj@axrot(j.axis,q.get(j.name,0.0))
                T[j.child]=Tj; go(j.child)
    go(r.get_root()); return T,jframe
def descendants(jname):
    j=r.joint_map[jname]; out=[j.child]; stack=[j.child]
    while stack:
        l=stack.pop()
        for jj in r.joints:
            if jj.parent==l: out.append(jj.child); stack.append(jj.child)
    return out
def gravity(q, links_filter=None, g=9.81):
    T,jf=fk(q); tau={}
    for jn,(p,z) in jf.items():
        t=0
        for l in descendants(jn):
            L=r.link_map[l]
            if L.inertial is None or (links_filter and not links_filter(l)): continue
            c=(T[l]@tf(L.inertial.origin))[:3,3]; F=np.array([0,0,-L.inertial.mass*g])
            t+=np.dot(z,np.cross(c-p,F))
        tau[jn]=t
    return tau, T


ARM = {'base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6'}
FINGER_RAD = 1.1192   # fingers closed (734 pulses); finger pose barely changes the result


def main():
    global r
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from dsr_msgs2.msg import JointLoad
    r = URDF.from_xml_string(open(sys.argv[1]).read())
    secs = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
    rclpy.init()
    n = rclpy.create_node('gravity_match')
    buf = []
    n.create_subscription(JointLoad, '/dsr01/state/joint_load', buf.append, qos_profile_sensor_data)
    t0 = time.time()
    while time.time() - t0 < secs:
        rclpy.spin_once(n, timeout_sec=0.1)
    if not buf:
        sys.exit('no /dsr01/state/joint_load messages')
    avg = lambda f: np.mean([np.array(getattr(m, f)) for m in buf], axis=0)  # noqa: E731
    qdeg = avg('position_deg')
    q = {f'joint_{i + 1}': np.radians(qdeg[i]) for i in range(6)}
    for j in ('rh_r1', 'rh_r2', 'rh_l1', 'rh_l2'):
        q[j] = FINGER_RAD
    bare, _ = gravity(q, lambda l: l in ARM)
    full, _ = gravity(q)
    hold = lambda t: [-t[f'joint_{i + 1}'] for i in range(6)]  # noqa: E731
    print(f'pose [deg] {np.round(qdeg, 2)}  samples {len(buf)}')
    rows = [('URDF bare arm', hold(bare)), ('URDF arm+tool', hold(full)),
            ('ctrl gravity', avg('rt_gravity_torque')), ('JTS', avg('joint_torque')),
            ('motor torque', avg('rt_motor_torque')), ('motor current A', avg('motor_current'))]
    for name, v in rows:
        print(f'{name:16s}' + ' '.join(f'{x:8.3f}' for x in v))
    res = avg('rt_motor_torque') - np.array(hold(full))
    print(f'{"motor - URDFtool":16s}' + ' '.join(f'{x:8.3f}' for x in res))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
