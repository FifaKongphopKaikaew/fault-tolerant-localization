"""Simulation + sensing + estimation layer (parts 1-3).

    Gazebo (turtlebot3_world) -> patched TurtleBot3 (noisy sensors + ground truth)
      -> ros_gz_bridge -> fault_injector -> robot_localization EKF -> /odom + TF
      -> health_monitor -> /diagnostics

Examples:
    ros2 launch ftl_bringup sim.launch.py
    ros2 launch ftl_bringup sim.launch.py scenario:=imu_gyro_drift record:=true
    ros2 launch ftl_bringup sim.launch.py scenario:=/abs/path/my_faults.yaml headless:=true
    ros2 launch ftl_bringup sim.launch.py scenario:=imu_freeze fusion:=adaptive

fusion:=baseline  (default) EKF on /wheel/odom + /imu/data, no outlier handling
fusion:=adaptive  part 4: fusion_gate (pass/inflate/drop per health) in front of
                  the EKF + adaptive_supervisor (state machine, /speed_limit)
fusion:=rejection EKF with robot_localization *_rejection_threshold, no gate
fusion:=adaptive_v2 same nodes as adaptive with config/adaptive_fusion_v2.yaml
                  (linear-velocity substitution, timeout pass-through, AMCL re-init)
"""

import os
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'ftl_bringup'

RECORD_TOPICS = [
    '/clock', '/tf', '/tf_static',
    '/ground_truth/odom', '/odom_raw', '/wheel/odom', '/imu_raw', '/imu/data', '/scan',
    '/odom', '/amcl_pose', '/cmd_vel',
    '/fault_injector/active_faults',
    '/health_monitor/sensor_health', '/health_monitor/events', '/diagnostics',
    # part 4 (only present with fusion:=adaptive)
    '/adaptive_fusion/state', '/adaptive_fusion/events', '/adaptive_fusion/gate',
    '/adaptive_fusion/wheel/odom', '/adaptive_fusion/imu/data', '/adaptive_fusion/map_odom',
    '/speed_limit',
    '/initialpose',      # adaptive_v2: AMCL re-initialisation by the map->odom keeper
]

FUSION_MODES = ('baseline', 'adaptive', 'rejection', 'adaptive_v2')
# parameter file of the part 4 nodes per adaptive variant
ADAPTIVE_CONFIG = {'adaptive': 'adaptive_fusion.yaml',
                   'adaptive_v2': 'adaptive_fusion_v2.yaml'}


def _resolve_scenario(value, share):
    scen_dir = os.path.join(share, 'config', 'scenarios')
    if not value or value.lower() == 'none':
        value = 'nominal'
    if os.path.isfile(value):
        return os.path.abspath(value)
    name = value if value.endswith('.yaml') else value + '.yaml'
    path = os.path.join(scen_dir, name)
    if not os.path.isfile(path):
        available = sorted(f[:-5] for f in os.listdir(scen_dir) if f.endswith('.yaml'))
        raise RuntimeError(f"Unknown scenario '{value}'. Available: {available} "
                           'or an absolute path to a YAML file.')
    return path


def _setup(context, *args, **kwargs):
    from ftl_bringup.sdf_patcher import patch_turtlebot3_sdf

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = get_package_share_directory(PKG)
    tb3 = get_package_share_directory('turtlebot3_gazebo')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    def cfg(name):
        return os.path.join(share, 'config', name)

    world = arg('world') or os.path.join(tb3, 'worlds', 'turtlebot3_world.world')
    headless = arg('headless').lower() in ('true', '1', 'yes')
    # -s = server only; --headless-rendering keeps the gpu_lidar working without a display
    gz_args = f"-r -v 2 {'-s --headless-rendering ' if headless else ''}{world}"

    if not os.path.isfile(world):
        raise RuntimeError(f'World file not found: {world}')
    src_sdf = os.path.join(tb3, 'models', 'turtlebot3_burger', 'model.sdf')
    if not os.path.isfile(src_sdf):
        raise RuntimeError(f'TurtleBot3 model not found: {src_sdf} '
                           '(is ros-jazzy-turtlebot3-gazebo installed?)')
    out_dir = os.path.join(tempfile.gettempdir(), 'ftl')
    dst_sdf = os.path.join(out_dir, 'turtlebot3_burger_ftl.sdf')
    report = patch_turtlebot3_sdf(
        src_sdf, dst_sdf,
        imu_gyro_std=float(arg('imu_gyro_noise')),
        imu_accel_std=float(arg('imu_accel_noise')),
        lidar_std=float(arg('lidar_noise')))

    scenario = _resolve_scenario(arg('scenario'), share)
    fusion = arg('fusion').lower()
    if fusion not in FUSION_MODES:
        raise RuntimeError(f"Unknown fusion '{fusion}'. Use one of {list(FUSION_MODES)}.")
    scenario_name = os.path.splitext(os.path.basename(scenario))[0]

    actions = [LogInfo(msg=f'[ftl] patched model: {src_sdf} -> {dst_sdf}')]
    actions += [LogInfo(msg=f'[ftl]   {line}') for line in report]
    actions.append(LogInfo(msg=f'[ftl] scenario: {scenario}'))
    actions.append(LogInfo(msg=f'[ftl] fusion: {fusion}'))

    # Gazebo
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()))

    # robot_state_publisher with the burger URDF. (turtlebot3_gazebo's own
    # robot_state_publisher.launch.py is not used: it prefixes every frame with
    # '/', which tf2 tolerates but breaks string matching when analysing bags.)
    urdf = os.path.join(tb3, 'urdf', 'turtlebot3_burger.urdf')
    if not os.path.isfile(urdf):
        urdf = os.path.join(get_package_share_directory('turtlebot3_description'),
                            'urdf', 'turtlebot3_burger.urdf')
    with open(urdf, 'r', encoding='utf-8') as f:
        robot_description = f.read()
    actions.append(LogInfo(msg=f'[ftl] URDF: {urdf}'))
    actions.append(Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}]))

    # Spawn the patched robot
    actions.append(Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-name', 'ftl_tb3', '-file', dst_sdf,
                   '-x', arg('x_pose'), '-y', arg('y_pose'), '-z', '0.01',
                   '-Y', arg('yaw')]))

    # Gazebo <-> ROS
    stamped = arg('cmd_vel_stamped').lower() in ('true', '1', 'yes')
    bridge_cfg = cfg('gz_bridge_stamped.yaml' if stamped else 'gz_bridge.yaml')
    actions.append(LogInfo(msg=f'[ftl] /cmd_vel type: '
                               f"{'TwistStamped' if stamped else 'Twist'} ({bridge_cfg})"))
    actions.append(Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='ftl_gz_bridge',
        output='screen',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}]))

    # Part 2: fault injector (always running; nominal scenario = pass-through + noise)
    actions.append(Node(
        package='ftl_fault_injector', executable='fault_injector', name='fault_injector',
        output='screen',
        parameters=[cfg('fault_injector.yaml'),
                    {'scenario_file': scenario, 'use_sim_time': True}]))

    # Part 1: EKF (wheel odom + IMU). Part 4 variants load an overlay after ekf.yaml.
    ekf_params = [cfg('ekf.yaml')]
    if fusion in ADAPTIVE_CONFIG:
        ekf_params.append(cfg('ekf_adaptive.yaml'))      # read the gated topics
    elif fusion == 'rejection':
        ekf_params.append(cfg('ekf_rejection.yaml'))     # Mahalanobis rejection
    actions.append(Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        output='screen',
        parameters=ekf_params + [{'use_sim_time': True}],
        remappings=[('odometry/filtered', '/odom')]))

    # Part 4: gate in front of the EKF + state machine / speed limit
    if fusion in ADAPTIVE_CONFIG:
        for exe, name in (('fusion_gate', 'fusion_gate'), ('supervisor', 'adaptive_supervisor')):
            actions.append(Node(
                package='ftl_adaptive_fusion', executable=exe, name=name, output='screen',
                parameters=[cfg(ADAPTIVE_CONFIG[fusion]), {'use_sim_time': True}]))

    # Part 3: health monitor
    actions.append(Node(
        package='ftl_health_monitor', executable='health_monitor', name='health_monitor',
        output='screen',
        parameters=[cfg('health_monitor.yaml'),
                    {'use_sim_time': True, 'cmd_vel_stamped': stamped}]))

    if arg('record').lower() in ('true', '1', 'yes'):
        bag = arg('bag_dir') or os.path.join(
            'bags', f"{scenario_name}_{time.strftime('%Y%m%d_%H%M%S')}")
        actions.append(LogInfo(msg=f'[ftl] recording rosbag -> {bag}'))
        actions.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '--use-sim-time', '-o', bag] + RECORD_TOPICS,
            output='screen'))

    return actions


def generate_launch_description():
    tb3 = get_package_share_directory('turtlebot3_gazebo')
    args = [
        ('scenario', 'nominal', 'Scenario name in config/scenarios or absolute YAML path'),
        ('world', '', 'World SDF (default: turtlebot3_world)'),
        ('headless', 'false', 'Run Gazebo without GUI'),
        ('x_pose', '-2.0', 'Spawn x [m]'),
        ('y_pose', '-0.5', 'Spawn y [m]'),
        ('yaw', '0.0', 'Spawn yaw [rad]'),
        ('imu_gyro_noise', '0.01', 'IMU gyro noise std [rad/s] (SDF)'),
        ('imu_accel_noise', '0.05', 'IMU accel noise std [m/s^2] (SDF)'),
        ('lidar_noise', '0.01', 'LiDAR range noise std [m] (SDF)'),
        ('cmd_vel_stamped', 'false',
         'Use geometry_msgs/TwistStamped on /cmd_vel (Nav2 Jazzy default: Twist)'),
        ('fusion', 'baseline',
         'Sensor fusion variant: baseline | adaptive | rejection | adaptive_v2'),
        ('record', 'false', 'Record a rosbag of the evaluation topics'),
        ('bag_dir', '', 'Output bag directory (default bags/<scenario>_<time>)'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in args] + [
            SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger'),
            AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(tb3, 'models')),
            OpaqueFunction(function=_setup),
        ])
