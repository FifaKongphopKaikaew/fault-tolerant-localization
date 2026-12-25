from common import *
import glob, sys
def one(name, t0, t1):
    d = load(name); g = gt_map(d)
    m = (g[:,0] > t0) & (g[:,0] < t1)
    dist = np.sum(np.hypot(np.diff(g[m,1]), np.diff(g[m,2])))
    dyaw = np.sum(np.abs(np.diff(np.unwrap(g[m,3]))))
    ta, ea = err(d, '/amcl_pose'); te, eo = err(d, '/odom')
    k = np.searchsorted(ta, t1 + 0.3)   # first AMCL pose after return
    after = (ta > t1) & (ta < t1 + 20)
    before = (ta > t0 - 10) & (ta < t0)
    return dict(dist=dist, rot=dyaw, amcl_before=ea[before].mean(), amcl_first=ea[k] if k < len(ea) else np.nan,
                amcl_20s_after=ea[after].mean(), amcl_max_after=ea[after].max())
sc, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
for pat in sys.argv[4:]:
    rows = [one(os.path.basename(f)[:-4], t0, t1) for f in sorted(glob.glob(os.path.join(PK, pat + '.pkl')))]
    print(pat.ljust(34), 'n=%d' % len(rows), '  '.join(f'{k}={np.nanmean([r[k] for r in rows]):.2f}' for k in rows[0]))
