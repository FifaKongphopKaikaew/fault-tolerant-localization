from common import *
import glob
def speed(g):
    vx = np.gradient(g[:,1], g[:,0]); vy = np.gradient(g[:,2], g[:,0])
    return vx*np.cos(g[:,3]) + vy*np.sin(g[:,3])
def odom_fault(name, t0, t1):
    d = load(name); g = gt_map(d); o = d['/odom']
    m = (o[:,0] > t0) & (o[:,0] < t1)
    gv = np.interp(o[m,0], g[:,0], speed(g))
    vexc = np.max(np.abs(o[m,4] - gv))
    te, eo = err(d, '/odom'); ta, ea = err(d, '/amcl_pose')
    i0 = np.searchsorted(te, t0); i1 = np.searchsorted(te, t1)
    ma = (ta > t0) & (ta < t1 + 10)
    res = dict(v_err_max=vexc, odom_err_growth=eo[i1]-eo[i0], amcl_err_max=ea[ma].max() if ma.any() else np.nan)
    if '/adaptive_fusion/wheel/odom' in d and len(d['/adaptive_fusion/wheel/odom']):
        w = d['/wheel/odom']; a = d['/adaptive_fusion/wheel/odom']
        nin = ((w[:,0] > t0) & (w[:,0] < t1 + 5)).sum(); nout = ((a[:,0] > t0) & (a[:,0] < t1 + 5)).sum()
        a_m = a[(a[:,0] > t0) & (a[:,0] < t1+5)]
        res['msgs_withheld_s'] = (nin - nout) / 50.0 if nin else 0
        res['lin_dropped_s'] = (a_m[:,6] >= 999).sum() / 50.0
    return res
def show(label, rows):
    keys = sorted({k for r in rows for k in r})
    print(label.ljust(28), '  '.join(f'{k}={np.nanmean([r.get(k, np.nan) for r in rows]):.2f}' for k in keys))
for sc, (t0, t1) in {'wheel_slip': (20, 35), 'odom_dropout': (20, 25), 'odom_delay': (20, 40)}.items():
    for s, pat in (('adaptive', f'adaptive__{sc}_run0*'), ('baseline', f'bags__{sc}_2026*')):
        rows = [odom_fault(os.path.basename(f)[:-4], t0, t1) for f in sorted(glob.glob(os.path.join(PK, pat + '.pkl')))]
        show(f'{sc} {s} n={len(rows)}', rows)
for s, pat in (('adaptive', 'adaptive__combined_run0*'), ('baseline', 'baseline_rerun__combined_run0*')):
    rows = [odom_fault(os.path.basename(f)[:-4], 50, 60) for f in sorted(glob.glob(os.path.join(PK, pat + '.pkl')))]
    show(f'combined(slip 50-60) {s}', rows)
