import json, pickle, glob, os
import numpy as np
PK = os.environ.get('DIAG_PK', 'analysis/cache/diag_v2')
SPAWN = (-2.0, -0.5, 0.0)
def load(name):
    return pickle.load(open(os.path.join(PK, name + '.pkl'), 'rb'))
def gt_map(d):
    g = d['/ground_truth/odom'].copy()
    g[:,1] -= SPAWN[0]; g[:,2] -= SPAWN[1]
    return g
def interp(t, src, col):
    return np.interp(t, src[:,0], src[:,col])
def changes(d, topic, key):
    prev = None; out = []
    for t, s in d.get(topic, []):
        j = json.loads(s); v = key(j)
        if v != prev:
            out.append((t, v)); prev = v
    return out
def health_changes(d, sensors=('odom','imu','scan','fused','system')):
    return changes(d, '/health_monitor/sensor_health',
                   lambda j: {k: (j['sensors'][k]['level'], tuple(j['sensors'][k].get('checks', [])))
                              for k in sensors if k in j['sensors'] and j['sensors'][k]['level'] not in ('OK','STALE')})
def gate_changes(d):
    return changes(d, '/adaptive_fusion/gate', lambda j: j['actions'])
def state_changes(d):
    return changes(d, '/adaptive_fusion/state', lambda j: (j['state'], tuple(j['reasons'])))
def faults(d):
    return changes(d, '/fault_injector/active_faults', lambda j: j.get('active', j))
def err(d, topic):
    g = gt_map(d); e = d[topic]
    if topic == '/amcl_pose':
        t, x, y = e[:,0], e[:,2], e[:,3]
    else:
        t, x, y = e[:,0], e[:,1], e[:,2]
    gx, gy = interp(t, g, 1), interp(t, g, 2)
    return t, np.hypot(x-gx, y-gy)
