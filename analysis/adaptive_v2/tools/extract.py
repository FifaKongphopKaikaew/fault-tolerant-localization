"""Extract diagnosis topics from a bag into npz/json (scratch tool)."""
import glob, json, os, sys, pickle
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

def yaw(q):
    return float(np.arctan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))

def extract(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr','cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = ['/ground_truth/odom','/odom','/wheel/odom','/adaptive_fusion/wheel/odom','/imu/data',
            '/adaptive_fusion/imu/data','/cmd_vel','/amcl_pose','/speed_limit','/tf',
            '/adaptive_fusion/state','/adaptive_fusion/gate','/adaptive_fusion/map_odom',
            '/health_monitor/sensor_health','/health_monitor/events','/fault_injector/active_faults',
            '/adaptive_fusion/events','/scan']
    want = [w for w in want if w in types]
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {t: get_message(types[t]) for t in want}
    out = {w: [] for w in want}
    out['map_odom_tf'] = []
    while r.has_next():
        topic, data, tns = r.read_next()
        t = tns*1e-9
        m = deserialize_message(data, cls[topic])
        if topic in ('/ground_truth/odom','/odom','/wheel/odom','/adaptive_fusion/wheel/odom'):
            p = m.pose.pose; tw = m.twist.twist; c = m.twist.covariance
            out[topic].append((t, p.position.x, p.position.y, yaw(p.orientation), tw.linear.x, tw.angular.z, c[0], c[35]))
        elif topic in ('/imu/data','/adaptive_fusion/imu/data'):
            out[topic].append((t, m.angular_velocity.z, m.angular_velocity_covariance[8]))
        elif topic == '/cmd_vel':
            out[topic].append((t, m.linear.x, m.angular.z))
        elif topic == '/amcl_pose':
            p = m.pose.pose
            st = m.header.stamp.sec + m.header.stamp.nanosec*1e-9
            out[topic].append((t, st, p.position.x, p.position.y, yaw(p.orientation), m.pose.covariance[0], m.pose.covariance[35]))
        elif topic == '/speed_limit':
            out[topic].append((t, m.speed_limit))
        elif topic == '/scan':
            out[topic].append((t,))
        elif topic == '/tf':
            for tr in m.transforms:
                if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                    q = tr.transform.rotation
                    out['map_odom_tf'].append((t, tr.transform.translation.x, tr.transform.translation.y, yaw(q)))
        else:
            out[topic].append((t, m.data))
    res = {}
    for k, v in out.items():
        if v and isinstance(v[0][-1], str):
            res[k] = v
        else:
            res[k] = np.asarray(v, float)
    return res

if __name__ == '__main__':
    dst = sys.argv[1]
    os.makedirs(dst, exist_ok=True)
    for bag in sys.argv[2:]:
        name = os.path.basename(os.path.normpath(bag))
        parent = os.path.basename(os.path.dirname(os.path.normpath(bag)))
        f = os.path.join(dst, f'{parent}__{name}.pkl')
        if os.path.exists(f): continue
        with open(f, 'wb') as fh:
            pickle.dump(extract(bag), fh)
        print('done', f, flush=True)
