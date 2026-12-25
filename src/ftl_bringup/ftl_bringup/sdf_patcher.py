"""Patch the stock TurtleBot3 Burger SDF for the fault-tolerant localization project.

The stock model from ``turtlebot3_gazebo`` is meant for demos. This module rewrites
a copy of it so that:

* the diff-drive plugin publishes wheel odometry on ``/odom_raw`` and does NOT
  publish the odom->base_footprint TF (the EKF owns that transform now);
* the IMU publishes on ``/imu_raw`` with Gaussian noise on every axis;
* the LiDAR publishes on ``/scan_raw`` with Gaussian range noise;
* an OdometryPublisher system publishes the true pose on ``/ground_truth/odom``
  (frame ``world``) for evaluation only - it must never be fused.

Raw topics are consumed by ``ftl_fault_injector`` which republishes the
(possibly corrupted) data on the topics the EKF and Nav2 use.

The stock file is never modified; a patched copy is written to a temp directory.
Relative mesh URIs are rewritten to absolute ``file://`` URIs so the copy still
finds its meshes.
"""

import os
import xml.etree.ElementTree as ET

LIDAR_TYPES = ('gpu_lidar', 'lidar', 'gpu_ray', 'ray')


def _child(parent, tag):
    elem = parent.find(tag)
    if elem is None:
        elem = ET.SubElement(parent, tag)
    return elem


def _set(parent, tag, text):
    _child(parent, tag).text = str(text)


def _is_diff_drive(plugin):
    name = plugin.get('name', '').lower()
    fname = plugin.get('filename', '').lower()
    return 'diffdrive' in name or 'diff-drive' in fname or 'diff_drive' in fname


def _is_joint_state_pub(plugin):
    name = plugin.get('name', '').lower()
    fname = plugin.get('filename', '').lower()
    return 'jointstatepublisher' in name or 'joint-state-publisher' in fname


def _absolutize_uris(model, src_dir):
    count = 0
    for uri in model.iter('uri'):
        text = (uri.text or '').strip()
        if not text or '://' in text or text.startswith('/'):
            continue
        uri.text = 'file://' + os.path.normpath(os.path.join(src_dir, text))
        count += 1
    return count


def _set_imu_noise(imu_elem, group, std):
    group_elem = _child(imu_elem, group)
    for axis in ('x', 'y', 'z'):
        axis_elem = _child(group_elem, axis)
        for old in axis_elem.findall('noise'):
            axis_elem.remove(old)
        noise = ET.SubElement(axis_elem, 'noise', {'type': 'gaussian'})
        _set(noise, 'mean', 0.0)
        _set(noise, 'stddev', std)


def patch_turtlebot3_sdf(src_path, dst_path, imu_gyro_std=0.01, imu_accel_std=0.05,
                         lidar_std=0.01, imu_rate=100.0, odom_rate=30.0,
                         ground_truth_rate=50.0):
    """Write a patched copy of ``src_path`` to ``dst_path``.

    Returns a list of human readable lines describing what was changed.
    Raises RuntimeError if an expected element (diff drive, IMU, LiDAR) is missing.
    """
    tree = ET.parse(src_path)
    root = tree.getroot()
    model = root.find('model') if root.tag == 'sdf' else root
    if model is None or model.tag != 'model':
        raise RuntimeError(f'No <model> element found in {src_path}')

    report = []
    n_uri = _absolutize_uris(model, os.path.dirname(os.path.abspath(src_path)))
    if n_uri:
        report.append(f'rewrote {n_uri} relative mesh URI(s) to absolute paths')

    found = {'diff_drive': False, 'imu': False, 'lidar': False}

    for plugin in list(model.iter('plugin')):
        if _is_diff_drive(plugin):
            _set(plugin, 'topic', '/cmd_vel')
            _set(plugin, 'odom_topic', '/odom_raw')
            # Send the plugin's TF to a topic nobody bridges -> EKF owns odom->base_footprint.
            _set(plugin, 'tf_topic', '/ftl/unused/diff_drive_tf')
            _set(plugin, 'frame_id', 'odom')
            _set(plugin, 'child_frame_id', 'base_footprint')
            _set(plugin, 'odom_publisher_frequency', odom_rate)
            found['diff_drive'] = True
            report.append(f'diff drive: odom -> /odom_raw @ {odom_rate} Hz, TF disabled')
        elif _is_joint_state_pub(plugin):
            _set(plugin, 'topic', '/joint_states')
            report.append('joint state publisher -> /joint_states')

    for sensor in model.iter('sensor'):
        stype = sensor.get('type', '')
        if stype == 'imu':
            _set(sensor, 'topic', '/imu_raw')
            _set(sensor, 'gz_frame_id', 'imu_link')
            _set(sensor, 'update_rate', imu_rate)
            imu = _child(sensor, 'imu')
            _set_imu_noise(imu, 'angular_velocity', imu_gyro_std)
            _set_imu_noise(imu, 'linear_acceleration', imu_accel_std)
            found['imu'] = True
            report.append(f'imu "{sensor.get("name")}": -> /imu_raw @ {imu_rate} Hz, '
                          f'gyro std {imu_gyro_std}, accel std {imu_accel_std}')
        elif stype in LIDAR_TYPES:
            _set(sensor, 'topic', '/scan_raw')
            _set(sensor, 'gz_frame_id', 'base_scan')
            container = sensor.find('lidar')
            if container is None:
                container = sensor.find('ray')
            if container is None:
                container = ET.SubElement(sensor, 'lidar')
            noise = _child(container, 'noise')
            _set(noise, 'type', 'gaussian')
            _set(noise, 'mean', 0.0)
            _set(noise, 'stddev', lidar_std)
            rate = (sensor.findtext('update_rate') or '?').strip()
            found['lidar'] = True
            report.append(f'lidar "{sensor.get("name")}" ({stype}): -> /scan_raw @ {rate} Hz, '
                          f'range std {lidar_std}')

    missing = [k for k, v in found.items() if not v]
    if missing:
        raise RuntimeError(f'Could not find {missing} in {src_path}; '
                           'the TurtleBot3 model layout may have changed.')

    gt = ET.SubElement(model, 'plugin', {
        'filename': 'gz-sim-odometry-publisher-system',
        'name': 'gz::sim::systems::OdometryPublisher',
    })
    _set(gt, 'odom_frame', 'world')
    _set(gt, 'robot_base_frame', 'base_footprint')
    _set(gt, 'odom_topic', '/ground_truth/odom')
    _set(gt, 'tf_topic', '/ftl/unused/ground_truth_tf')
    _set(gt, 'dimensions', 2)
    _set(gt, 'odom_publish_frequency', ground_truth_rate)
    report.append(f'ground truth: OdometryPublisher -> /ground_truth/odom @ {ground_truth_rate} Hz')

    os.makedirs(os.path.dirname(os.path.abspath(dst_path)), exist_ok=True)
    tree.write(dst_path, encoding='utf-8', xml_declaration=True)
    return report
