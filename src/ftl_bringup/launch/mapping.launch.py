"""Build the map of the simulation world with slam_toolbox (run once).

    ros2 launch ftl_bringup mapping.launch.py
    ros2 run teleop_twist_keyboard teleop_twist_keyboard      # in another terminal
    bash scripts/save_map.sh                                  # when the map is complete

Uses the same robot, sensors and spawn pose as the experiments, with the
nominal (fault-free) scenario. The map frame starts at the spawn pose, which is
the convention the rest of the project relies on (see ftl_bringup/frames.py),
so do not change x_pose / y_pose / yaw between mapping and experiments.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'ftl_bringup'


def generate_launch_description():
    share = get_package_share_directory(PKG)
    slam = get_package_share_directory('slam_toolbox')
    nav2 = get_package_share_directory('nav2_bringup')
    lc = LaunchConfiguration

    args = [
        ('headless', 'false', 'Run Gazebo without GUI'),
        ('x_pose', '-2.0', 'Spawn x [m] (keep identical for experiments)'),
        ('y_pose', '-0.5', 'Spawn y [m] (keep identical for experiments)'),
        ('yaw', '0.0', 'Spawn yaw [rad] (keep identical for experiments)'),
        ('cmd_vel_stamped', 'false', 'Use geometry_msgs/TwistStamped on /cmd_vel'),
        ('slam_params_file',
         os.path.join(slam, 'config', 'mapper_params_online_async.yaml'),
         'slam_toolbox parameters (defaults: base_footprint, odom, /scan)'),
        ('use_rviz', 'true', 'Start RViz'),
    ]
    decl = [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in args]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')),
        launch_arguments={'scenario': 'nominal', 'headless': lc('headless'),
                          'x_pose': lc('x_pose'), 'y_pose': lc('y_pose'), 'yaw': lc('yaw'),
                          'cmd_vel_stamped': lc('cmd_vel_stamped')}.items())

    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam, 'launch', 'online_async_launch.py')),
        launch_arguments={'use_sim_time': 'true',
                          'slam_params_file': lc('slam_params_file')}.items())

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(nav2, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(lc('use_rviz')))

    return LaunchDescription(decl + [
        sim,
        TimerAction(period=5.0, actions=[slam_toolbox, rviz]),
    ])
