import sys, glob, numpy as np, rosbag2_py
for bag in sys.argv[1:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr','cdr'))
    tops = ['/imu_raw','/imu/data']
    r.set_filter(rosbag2_py.StorageFilter(topics=tops))
    ts = {t: [] for t in tops}
    while r.has_next():
        t, _, ns = r.read_next(); ts[t].append(ns*1e-9)
    out = []
    for t in tops:
        a = np.asarray(ts[t]); m = (a > 3) & (a < 20); a = a[m]
        g = np.diff(a); k = np.argmax(g) if len(g) else 0
        out.append(f'{t}:{g[k]:.2f}@{a[k]:.1f}' if len(g) else t+':-')
    print(bag.split('bags/')[1], ' '.join(out))
