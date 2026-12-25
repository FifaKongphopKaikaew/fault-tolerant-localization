"""Read a recorded run (rosbag2 / MCAP) into plain numpy arrays, with an npz cache.

Kept apart from the pure evaluation logic (evaluation.py). Needs rosbag2_py,
i.e. ``source /opt/ros/jazzy/setup.bash``, only when a bag is not cached yet.

Output dict:
* pose topics -> float array (N, 5): recv_time, header_stamp, x, y, yaw
* JSON String topics -> (recv float array, str array of the raw JSON)
"""

import glob
import json
import os

import numpy as np

POSE_TOPICS = {
    'gt': '/ground_truth/odom',
    'odom': '/odom',
    'wheel': '/wheel/odom',
    'amcl': '/amcl_pose',
}
JSON_TOPICS = {
    'active_faults': '/fault_injector/active_faults',
    'events': '/health_monitor/events',
    'sensor_health': '/health_monitor/sensor_health',
}
CACHE_VERSION = 1


def _bag_signature(bag_dir):
    files = sorted(glob.glob(os.path.join(bag_dir, '*.mcap')) +
                   glob.glob(os.path.join(bag_dir, '*.db3')))
    return [CACHE_VERSION] + [[os.path.basename(f), os.path.getsize(f),
                               int(os.path.getmtime(f))] for f in files]


def _read_bag(bag_dir):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    storage = 'mcap' if glob.glob(os.path.join(bag_dir, '*.mcap')) else 'sqlite3'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in list(POSE_TOPICS.values()) + list(JSON_TOPICS.values()) if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    classes = {t: get_message(types[t]) for t in wanted}
    by_topic = {v: k for k, v in POSE_TOPICS.items()}
    by_json = {v: k for k, v in JSON_TOPICS.items()}
    poses = {k: [] for k in POSE_TOPICS}
    texts = {k: ([], []) for k in JSON_TOPICS}
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        msg = deserialize_message(data, classes[topic])
        recv = t_ns * 1e-9
        if topic in by_json:
            r, s = texts[by_json[topic]]
            r.append(recv)
            s.append(msg.data)
            continue
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose
        q = p.orientation
        yaw = np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        poses[by_topic[topic]].append((recv, st, p.position.x, p.position.y, yaw))
    out = {}
    for k, rows in poses.items():
        out[k] = np.asarray(rows, float).reshape(-1, 5)
    for k, (r, s) in texts.items():
        out[k + '_recv'] = np.asarray(r, float)
        out[k] = np.asarray(s, dtype=str)
    return out


def load_run(bag_dir, cache_dir=None, refresh=False):
    """Parsed arrays for one bag directory; cached as ``<cache_dir>/<name>.npz``."""
    sig = json.dumps(_bag_signature(bag_dir))
    cache = None
    if cache_dir:
        os.makedirs(cache_dir, exist_ok=True)
        cache = os.path.join(cache_dir, os.path.basename(os.path.normpath(bag_dir)) + '.npz')
        if not refresh and os.path.exists(cache):
            with np.load(cache, allow_pickle=False) as z:
                if str(z['_signature']) == sig:
                    return {k: z[k] for k in z.files if k != '_signature'}
    data = _read_bag(bag_dir)
    if cache:
        tmp = cache + '.tmp.npz'
        np.savez_compressed(tmp, _signature=np.asarray(sig), **data)
        os.replace(tmp, cache)
    return data


# ------------------------------------------------ health monitor input topics
# Used by the offline health-monitor replay (scripts/replay_health.py). Columns:
#   odom  (N,4): recv, stamp, twist.linear.x, twist.angular.z
#   imu   (N,8): recv, stamp, ang_vel x y z, lin_acc x y z
#   scan  (N,3): recv, stamp, hash(tuple(ranges))  (same payload key as the node)
#   fused (N,2): recv, stamp
#   cmd   (N,3): recv, linear.x, angular.z
# recv = bag receive time (sim time when recorded with use_sim_time).
INPUT_TOPICS = {
    'odom': '/wheel/odom',
    'imu': '/imu/data',
    'scan': '/scan',
    'fused': '/odom',
    'cmd': '/cmd_vel',
}
INPUT_COLS = {'odom': 4, 'imu': 8, 'scan': 3, 'fused': 2, 'cmd': 3}
INPUT_CACHE_VERSION = 1


def _read_inputs(bag_dir, topics=None):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    topics = dict(topics or INPUT_TOPICS)
    storage = 'mcap' if glob.glob(os.path.join(bag_dir, '*.mcap')) else 'sqlite3'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in topics.values() if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    classes = {t: get_message(types[t]) for t in wanted}
    key_of = {v: k for k, v in topics.items()}
    rows = {k: [] for k in topics}
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        msg = deserialize_message(data, classes[topic])
        recv = t_ns * 1e-9
        key = key_of[topic]
        if key == 'cmd':
            tw = msg.twist if hasattr(msg, 'twist') else msg
            rows[key].append((recv, tw.linear.x, tw.angular.z))
            continue
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if key == 'odom':
            tw = msg.twist.twist
            rows[key].append((recv, st, tw.linear.x, tw.angular.z))
        elif key == 'imu':
            av, la = msg.angular_velocity, msg.linear_acceleration
            rows[key].append((recv, st, av.x, av.y, av.z, la.x, la.y, la.z))
        elif key == 'scan':
            rows[key].append((recv, st, float(hash(tuple(msg.ranges)))))
        else:
            rows[key].append((recv, st))
    return {k: np.asarray(r, float).reshape(-1, INPUT_COLS[k]) for k, r in rows.items()}


def load_inputs(bag_dir, cache_dir=None, refresh=False):
    """Health-monitor input topics of one bag; cached as ``<cache_dir>/<name>_inputs.npz``."""
    sig = json.dumps(['inputs', INPUT_CACHE_VERSION] + _bag_signature(bag_dir))
    cache = None
    if cache_dir:
        os.makedirs(cache_dir, exist_ok=True)
        cache = os.path.join(cache_dir,
                             os.path.basename(os.path.normpath(bag_dir)) + '_inputs.npz')
        if not refresh and os.path.exists(cache):
            with np.load(cache, allow_pickle=False) as z:
                if str(z['_signature']) == sig:
                    return {k: z[k] for k in z.files if k != '_signature'}
    data = _read_inputs(bag_dir)
    if cache:
        tmp = cache + '.tmp.npz'
        np.savez_compressed(tmp, _signature=np.asarray(sig), **data)
        os.replace(tmp, cache)
    return data


def json_list(data, key):
    """Parsed JSON dicts of a String topic (skips malformed messages)."""
    out = []
    for s in data.get(key, []):
        try:
            out.append(json.loads(str(s)))
        except ValueError:
            pass
    return out


def ros_available():
    try:
        import rosbag2_py  # noqa: F401
        return True
    except ImportError:
        return False
