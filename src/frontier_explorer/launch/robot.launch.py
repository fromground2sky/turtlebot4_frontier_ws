"""
Real TurtleBot 4, PC side: Nav2 + RViz, SLAM optional (the explorer runs separately).

The usual way is scripts/real_robot_up.sh (see RUNNING.md): it starts SLAM on the PC itself
and then this file with rviz:=false. Nav2 runs on the PC because MPPI is too heavy for the Pi.
Run it alone on the PC (same ROS_DOMAIN_ID, RMW and discovery setup as the robot):
    ros2 launch frontier_explorer robot.launch.py   # Nav2 + RViz (SLAM elsewhere)
    ros2 launch frontier_explorer robot.launch.py slam:=true     # SLAM here as well
    ros2 launch frontier_explorer robot.launch.py rviz:=false

Then, in a second terminal (it waits for Nav2 by itself and starts once
the robot is undocked; U undocks):
    ros2 run frontier_explorer explorer_node

Nav2 and SLAM use the real-robot copies of the TB4 configs in src/frontier_explorer/config/
(nav2_real.yaml: RotationShim + MPPI with vx_min 0.0 and batch_size 1000,
slam_real.yaml: transform_timeout 1.0); override them
with nav2_params:= and slam_params:=.

The robot base, LiDAR and /dock_status come from the robot itself (turtlebot4 bringup
runs on the Raspberry Pi), so nothing is spawned here and use_sim_time is false.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# see sim_stack.launch.py: works with --symlink-install, otherwise pass rviz_config:=
WS_DIR = Path(os.path.realpath(__file__)).parents[3]
CONFIG_DIR = WS_DIR / 'src' / 'frontier_explorer' / 'config'


def generate_launch_description():
    pkg_tb4_nav = get_package_share_directory('turtlebot4_navigation')

    args = [
        DeclareLaunchArgument('slam', default_value='false', choices=['true', 'false'],
                              description='true = run SLAM here instead of on the robot'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=str(WS_DIR / 'gazibo_env' / 'turtlebot4_slam_nav.rviz')),
        # real-robot copies of the TB4 configs (see the comments inside them)
        DeclareLaunchArgument('nav2_params', default_value=str(CONFIG_DIR / 'nav2_real.yaml'),
                              description='Nav2 params (MPPI vx_min 0.0: no reversing)'),
        DeclareLaunchArgument('slam_params', default_value=str(CONFIG_DIR / 'slam_real.yaml'),
                              description='slam_toolbox params, used with slam:=true'),
    ]

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_tb4_nav, 'launch', 'slam.launch.py')),
        launch_arguments=[('use_sim_time', 'false'),
                          ('params', LaunchConfiguration('slam_params'))],
        condition=IfCondition(LaunchConfiguration('slam')))
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_tb4_nav, 'launch', 'nav2.launch.py')),
        launch_arguments=[('use_sim_time', 'false'),
                          ('params_file', LaunchConfiguration('nav2_params'))])

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': False}], output='log',
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription(args + [slam, nav2, rviz])
