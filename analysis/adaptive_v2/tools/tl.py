import sys
from common import *
import numpy as np
name = sys.argv[1]; t0, t1 = float(sys.argv[2]), float(sys.argv[3]); step = float(sys.argv[4]) if len(sys.argv) > 4 else 1.0
d = load(name)
if '/adaptive_fusion/gate' in d:
    for c in health_changes(d):
        if t0-5 < c[0] < t1: print('H', round(c[0],2), c[1])
    for c in gate_changes(d):
        if t0-5 < c[0] < t1: print('G', round(c[0],2), c[1])
    for c in state_changes(d):
        if t0-5 < c[0] < t1: print('S', round(c[0],2), c[1])
else:
    for c in health_changes(d):
        if t0-5 < c[0] < t1: print('H', round(c[0],2), c[1])
g = gt_map(d); o = d['/odom']; w = d['/wheel/odom']; c = d['/cmd_vel']
gs = np.hypot(np.gradient(g[:,1], g[:,0]), np.gradient(g[:,2], g[:,0]))
gw = np.gradient(np.unwrap(g[:,3]), g[:,0])
te, eo = err(d, '/odom'); ta, ea = err(d, '/amcl_pose')
mo = d.get('map_odom_tf')
for t in np.arange(t0, t1, step):
    i = min(np.searchsorted(o[:,0], t), len(o)-1); j = np.searchsorted(g[:,0], t); k = np.searchsorted(c[:,0], t)-1; m=min(np.searchsorted(w[:,0],t), len(w)-1)
    ia = np.searchsorted(ta, t)-1
    s = f'{t:6.1f} gt_v={gs[j]:.2f} gt_w={gw[j]:+.2f} cmd={c[k,1]:+.2f},{c[k,2]:+.2f} wheel={w[m,4]:+.2f},{w[m,5]:+.2f}@{w[m,0]:.1f} ekf={o[i,4]:+.2f},{o[i,5]:+.2f} odomErr={eo[i]:.2f} amclErr={ea[ia]:.2f}@{ta[ia]:.1f}'
    if mo is not None and len(mo):
        q = np.searchsorted(mo[:,0], t)-1
        s += f' m2o=({mo[q,1]:+.2f},{mo[q,2]:+.2f},{mo[q,3]:+.2f})'
    if '/speed_limit' in d and len(d['/speed_limit']):
        q = np.searchsorted(d['/speed_limit'][:,0], t)-1
        s += f' lim={d["/speed_limit"][q,1]:.0f}'
    print(s)
