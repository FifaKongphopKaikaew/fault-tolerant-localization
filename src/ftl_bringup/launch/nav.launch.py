"""Full stack: sim.launch.py + Nav2 (AMCL on your own map) + RViz.

Needs the map built once with mapping.launch.py (see maps/README.md).

Examples:
    ros2 launch ftl_bringup nav.launch.py
    ros2 launch ftl_bringup nav.launch.py scenario:=wheel_slip run_route:=true record:=true
    ros2 launch ftl_bringup nav.launch.py scenario:=scan_dropout fusion:=adaptive run_route:=true

fusion:=baseline|adaptive|rejection|adaptive_v2 selects the estimator variant (see
sim.launch.py). With fusion:=adaptive or adaptive_v2 the map->odom keeper
(ftl_adaptive_fusion, parameters from the variant's config file) owns the
map->odom TF and AMCL runs with tf_broadcast:=false (override written to a copy
of params_file; the stock nav2_params.yaml is not modified). Use
map_odom_keeper:=true|false to switch it independently of fusion.
"""

import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PKG = 'ftl_bringup'
# parameter file of the part 4 nodes per adaptive variant (same as sim.launch.py)
ADAPTIVE_CONFIG = {'adaptive': 'adaptive_fusion.yaml', 'adaptive_v2': 'adaptive_fusion_v2.yaml'}


def _check_map(context, *args, **kwargs):
    path = LaunchConfiguration('map').perform(context)
    if not os.path.isfile(path):
        raise RuntimeError(
            f'Map not found: {path}\n'
            '  Build it once:  ros2 launch ftl_bringup mapping.launch.py\n'
            '                  (drive with teleop), then  bash scripts/save_map.sh\n'
            '  or pass map:=/path/to/map.yaml')
    if LaunchConfiguration('cmd_vel_stamped').perform(context).lower() == 'true':
        return [LogInfo(msg='[ftl] cmd_vel_stamped:=true -> make sure params_file sets '
                            'enable_stamped_cmd_vel: true for Nav2 (Jazzy default is false)')]
    return [LogInfo(msg=f'[ftl] map: {path}')]


def _use_keeper(context):
    value = LaunchConfiguration('map_odom_keeper').perform(context).lower()
    if value == 'auto':
        return LaunchConfiguration('fusion').perform(context).lower() in ADAPTIVE_CONFIG
    return value in ('true', '1', 'yes')


def _nav2(context, *args, **kwargs):
    """Nav2 bringup; with the keeper, AMCL must not broadcast map->odom itself."""
    share = get_package_share_directory(PKG)
    nav2 = get_package_share_directory('nav2_bringup')
    lc = LaunchConfiguration
    params_file = lc('params_file').perform(context)
    actions = []
    if _use_keeper(context):
        with open(params_file, 'r', encoding='utf-8') as f:
            params = yaml.safe_load(f)
        params.setdefault('amcl', {}).setdefault('ros__parameters', {})['tf_broadcast'] = False
        out_dir = os.path.join(tempfile.gettempdir(), 'ftl')
        os.makedirs(out_dir, exist_ok=True)
        params_file = os.path.join(out_dir, f'nav2_params_keeper_{os.getpid()}.yaml')
        with open(params_file, 'w', encoding='utf-8') as f:
            yaml.safe_dump(params, f, sort_keys=False)
        actions.append(LogInfo(msg=f'[ftl] map_odom_keeper on: AMCL tf_broadcast=false '
                                   f'({params_file})'))
        actions.append(Node(
            package='ftl_adaptive_fusion', executable='map_odom_keeper',
            name='map_odom_keeper', output='screen',
            parameters=[os.path.join(share, 'config', ADAPTIVE_CONFIG.get(
                LaunchConfiguration('fusion').perform(context).lower(),
                'adaptive_fusion.yaml')), {'use_sim_time': True}]))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': lc('map'),
            'params_file': params_file,
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items()))
    return actions


def generate_launch_description():
    share = get_package_share_directory(PKG)
    nav2 = get_package_share_directory('nav2_bringup')
    lc = LaunchConfiguration

    args = [
        ('scenario', 'nominal', 'Fault scenario (see sim.launch.py)'),
        ('headless', 'false', 'Run Gazebo without GUI'),
        ('x_pose', '-2.0', 'Spawn x [m] (must match the pose used for mapping)'),
        ('y_pose', '-0.5', 'Spawn y [m] (must match the pose used for mapping)'),
        ('yaw', '0.0', 'Spawn yaw [rad] (must match the pose used for mapping)'),
        ('map', os.path.join(share, 'maps', 'tb3_world.yaml'), 'Map YAML for AMCL'),
        ('params_file', os.path.join(nav2, 'params', 'nav2_params.yaml'), 'Nav2 parameters'),
        ('cmd_vel_stamped', 'false', 'Use geometry_msgs/TwistStamped on /cmd_vel'),
        ('fusion', 'baseline',
         'Sensor fusion variant: baseline | adaptive | rejection | adaptive_v2'),
        ('map_odom_keeper', 'auto',
         'Keep map->odom alive during LiDAR loss (auto = only with fusion:=adaptive[_v2])'),
        ('use_rviz', 'true', 'Start RViz'),
        ('run_route', 'false', 'Drive the test route automatically'),
        ('route_file', os.path.join(share, 'config', 'routes', 'tb3_world_loop.yaml'),
         'Route YAML'),
        ('exit_after_route', 'false', 'Shut the whole launch down 10 s after route_runner exits'),
        ('record', 'false', 'Record a rosbag'),
        ('bag_dir', '', 'Output bag directory'),
    ]
    decl = [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in args]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')),
        launch_arguments={k: lc(k) for k in (
            'scenario', 'headless', 'x_pose', 'y_pose', 'yaw', 'record', 'bag_dir',
            'cmd_vel_stamped', 'fusion')}.items())

    nav = OpaqueFunction(function=_nav2)

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'rviz_launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
        condition=IfCondition(lc('use_rviz')))

    # Map frame starts at the spawn pose -> initial pose is the map origin.
    initial_pose = Node(
        package=PKG, executable='initial_pose', name='ftl_initial_pose', output='screen',
        parameters=[{'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'use_sim_time': True}])

    route = Node(
        package=PKG, executable='route_runner', name='ftl_route_runner', output='screen',
        parameters=[{'route_file': lc('route_file'),
                     'spawn_x': ParameterValue(lc('x_pose'), value_type=float),
                     'spawn_y': ParameterValue(lc('y_pose'), value_type=float),
                     'spawn_yaw': ParameterValue(lc('yaw'), value_type=float),
                     'bag_dir': ParameterValue(lc('bag_dir'), value_type=str),
                     'use_sim_time': True}],
        condition=IfCondition(lc('run_route')))

    # Batch runs: stop everything (and close the bag) shortly after the route ends.
    # The delay keeps recording after the last waypoint to capture recovery.
    stop_after_route = RegisterEventHandler(OnProcessExit(
        target_action=route,
        on_exit=[TimerAction(period=float(10.0), actions=[EmitEvent(event=Shutdown(
            reason='route_runner finished'))])]),
        condition=IfCondition(lc('exit_after_route')))

    # Give Gazebo and the EKF a head start before Nav2 asks for TF.
    return LaunchDescription(decl + [
        OpaqueFunction(function=_check_map),
        sim,
        TimerAction(period=5.0, actions=[nav, rviz, initial_pose]),
        stop_after_route,
        TimerAction(period=10.0, actions=[route]),
    ])
