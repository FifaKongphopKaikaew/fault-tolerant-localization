import xml.etree.ElementTree as ET

import pytest

from ftl_bringup.sdf_patcher import patch_turtlebot3_sdf

SDF = """<?xml version="1.0"?>
<sdf version="1.8">
  <model name="turtlebot3_burger">
    <link name="base_link">
      <visual name="v"><geometry><mesh><uri>meshes/burger_base.dae</uri></mesh></geometry></visual>
      <sensor name="tb3_imu" type="imu">
        <topic>imu</topic><update_rate>200</update_rate>
        <imu><angular_velocity><z><noise type="gaussian"><mean>0</mean><stddev>2e-4</stddev></noise></z></angular_velocity></imu>
      </sensor>
    </link>
    <link name="base_scan">
      <sensor name="hls_lfcd_lds" type="gpu_lidar">
        <topic>scan</topic><update_rate>5</update_rate><lidar><range><min>0.12</min></range></lidar>
      </sensor>
    </link>
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <topic>cmd_vel</topic><odom_topic>odom</odom_topic><tf_topic>tf</tf_topic>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>joint_states</topic>
    </plugin>
  </model>
</sdf>
"""


def test_patch(tmp_path):
    src = tmp_path / 'model' / 'model.sdf'
    src.parent.mkdir()
    src.write_text(SDF)
    dst = tmp_path / 'out' / 'patched.sdf'
    report = patch_turtlebot3_sdf(str(src), str(dst), imu_gyro_std=0.01, lidar_std=0.02)
    assert any('ground truth' in r for r in report)

    m = ET.parse(dst).getroot().find('model')
    dd = [p for p in m.iter('plugin') if 'DiffDrive' in p.get('name')][0]
    assert dd.findtext('odom_topic') == '/odom_raw'
    assert dd.findtext('tf_topic') == '/ftl/unused/diff_drive_tf'

    imu = [s for s in m.iter('sensor') if s.get('type') == 'imu'][0]
    assert imu.findtext('topic') == '/imu_raw'
    z = imu.find('imu/angular_velocity/z')
    assert len(z.findall('noise')) == 1
    assert z.findtext('noise/stddev') == '0.01'
    assert imu.find('imu/linear_acceleration/x/noise') is not None

    lidar = [s for s in m.iter('sensor') if s.get('type') == 'gpu_lidar'][0]
    assert lidar.findtext('topic') == '/scan_raw'
    assert lidar.findtext('lidar/noise/stddev') == '0.02'

    gt = [p for p in m.iter('plugin') if 'OdometryPublisher' in p.get('name')][0]
    assert gt.findtext('odom_topic') == '/ground_truth/odom'

    uri = m.find('.//mesh/uri').text
    assert uri.startswith('file://') and uri.endswith('model/meshes/burger_base.dae')


def test_missing_imu_raises(tmp_path):
    src = tmp_path / 'model.sdf'
    src.write_text(SDF.replace('type="imu"', 'type="camera"'))
    with pytest.raises(RuntimeError):
        patch_turtlebot3_sdf(str(src), str(tmp_path / 'o.sdf'))
