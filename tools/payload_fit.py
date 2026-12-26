#!/usr/bin/env python3
"""Fit tool mass and COM (link_6 frame) from a payload_sweep.py recording.

Per swept joint, at constant speed: motor torque = URDF bare-arm holding torque
+ payload regressor * [m, m*cx, m*cy, m*cz] + coulomb * sign(velocity).
Up/down passes cancel friction. Outliers (|residual| > 4 robust sigma) are dropped
iteratively; a 1 s block bootstrap gives the spread. Read-only.

  python3 tools/payload_fit.py full.urdf sweep.csv
"""
import csv
import os
import sys

import numpy as np
from urdf_parser_py.urdf import URDF

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gravity_match as gm  # noqa: E402

urdf, data = sys.argv[1], sys.argv[2]
gm.r = URDF.from_xml_string(open(urdf).read())
r, fk, gravity, tf = gm.r, gm.fk, gm.gravity, gm.tf
G = 9.81
ARM = {'base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6'}
rows=list(csv.DictReader(open(data)))
print('samples',len(rows))
def col(r,f): return np.array([float(r[f'{f}_{i+1}']) for i in range(6)])
# URDF tool (everything below link_6) in link_6 frame
q0={f'joint_{i+1}':0.0 for i in range(6)}
for j in ('rh_r1','rh_r2','rh_l1','rh_l2'): q0[j]=1.1192
T0,_=fk(q0); inv6=np.linalg.inv(T0['link_6']); mt=0; mc=np.zeros(3)
for l,L in r.link_map.items():
    if l in ARM or l in('world','base_plate') or L.inertial is None: continue
    c=(inv6@T0[l]@tf(L.inertial.origin))[:3,3]; mt+=L.inertial.mass; mc+=L.inertial.mass*c
print('URDF tool: m=%.3f kg  c=%s mm'%(mt, np.round(mc/mt*1000,1)))
SW={'J3':2,'J4':3,'J5':4,'J6':5}
A=[];b=[];meta=[]
for k,rw in enumerate(rows):
    lab=rw['label']; parts=lab.split('_')
    if len(parts)!=2 or parts[1] not in('up','down') or k%3: continue
    j=SW[parts[0]]; qd=col(rw,'position_deg')
    # interior of the sweep only (constant speed)
    lo,hi={'J3':(70,110),'J4':(-45,45),'J5':(55,125),'J6':(-60,60)}[parts[0]]
    if not (lo+4 < qd[j] < hi-4): continue
    q={f'joint_{i+1}':np.radians(qd[i]) for i in range(6)}
    T,jf=fk(q)
    jn=f'joint_{j+1}'; p,z=jf[jn]
    tb,_=gravity(q, lambda l: l in ARM)
    arm_hold=-tb[jn]
    p6=T['link_6'][:3,3]; R6=T['link_6'][:3,:3]; F=np.array([0,0,-G])
    row=[-np.dot(z,np.cross(p6-p,F))]+[-np.dot(z,np.cross(R6[:,i],F)) for i in range(3)]
    s=1.0 if parts[1]=='up' else -1.0
    fr=[0.0]*8; idx=list(SW).index(parts[0]); fr[2*idx]=1.0; fr[2*idx+1]=s   # offset? no: [unused, coulomb]
    A.append(row+[s if i==idx else 0.0 for i in range(4)]); b.append(col(rw,'rt_motor_torque')[j]-arm_hold)
    meta.append((parts[0],parts[1],qd[j],col(rw,'rt_motor_torque')[j],arm_hold))
A=np.array(A); b=np.array(b); print('fit rows',len(b))
keep=np.ones(len(b),bool)
for it in range(10):
    x,*_=np.linalg.lstsq(A[keep],b[keep],rcond=None); res=b-A@x
    sig=1.4826*np.median(np.abs(res[keep]-np.median(res[keep])))
    new=np.abs(res)<max(4*sig,0.05)
    if (new==keep).all(): break
    keep=new
print('outliers rejected: %d of %d (threshold %.3f Nm)'%((~keep).sum(),len(b),max(4*sig,0.05)))
from collections import Counter
print('  by segment', dict(Counter(f"{meta[i][0]}_{meta[i][1]}" for i in np.where(~keep)[0])))
for name in ('J3','J4','J5','J6'):
    idx=[i for i in np.where(~keep)[0] if meta[i][0]==name]
    if idx: print(f'  {name} rejected angle range {min(meta[i][2] for i in idx):.1f}..{max(meta[i][2] for i in idx):.1f} deg, worst {max(abs(res[i]) for i in idx):.2f} Nm')
res_all=res.copy(); A_all,b_all=A,b
A,b,res=A[keep],b[keep],res[keep]; meta=[meta[i] for i in np.where(keep)[0]]
m=x[0]; c=x[1:4]/m
print('FIT tool: m=%.3f kg  c=%s mm'%(m, np.round(c*1000,1)))
print('coulomb [Nm] J3..J6', np.round(x[4:],3))
for name in SW:
    sel=np.array([mm[0]==name for mm in meta])
    if sel.any(): print(f'{name}: n={sel.sum()} residual rms {np.sqrt(np.mean(res[sel]**2)):.3f} Nm  max {np.abs(res[sel]).max():.3f}')
# URDF-tool residual for comparison
xu=np.r_[mt, mc, x[4:]]; ru=b-A@xu
print('with URDF tool params: rms %.3f Nm'%np.sqrt(np.mean(ru**2)))
# block bootstrap (blocks of ~1 s) for parameter spread
rng=np.random.default_rng(1); nb=30; blocks=[np.arange(i,min(i+nb,len(b))) for i in range(0,len(b),nb)]
P=[]
for _ in range(400):
    sel=np.concatenate([blocks[k] for k in rng.integers(0,len(blocks),len(blocks))])
    xx,*_=np.linalg.lstsq(A[sel],b[sel],rcond=None); P.append([xx[0],*(xx[1:4]/xx[0]*1000)])
P=np.array(P); print('bootstrap sd: m %.3f kg, c %s mm'%(P[:,0].std(), np.round(P[:,1:].std(0),1)))
sel=np.array([mm[0]=='J3' for mm in meta])
xm=np.linalg.lstsq(A[sel][:,[0,4]], b[sel]-A[sel][:,1:4]@mc, rcond=None)[0]
print('J3-only mass (URDF COM): %.3f kg'%xm[0])
