"""
Simulation side: Gazebo + SLAM + Nav2 + RViz (the explorer runs separately).

    ros2 launch frontier_explorer sim.launch.py                    # TB4 maze
    ros2 launch frontier_explorer sim.launch.py world:=warehouse   # TB4 built-in
    ros2 launch frontier_explorer sim.launch.py world:=my_world    # tb4_worlds/my_world.sdf

Then, in a second terminal (it waits for Nav2 by itself and starts once
the robot is undocked; U undocks):
    ros2 run frontier_explorer explorer_node --ros-args -p use_sim_time:=true

The simulator (sim_stack.launch.py) runs as its own process and its output goes to a
log file; the launch prints the path (follow it with tail -f). sim_logs:=screen shows
it here instead.
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction,
                            UnsetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.logging import launch_config
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# see sim_stack.launch.py: works with --symlink-install, otherwise pass rviz_config:=
WS_DIR = Path(os.path.realpath(__file__)).parents[3]
CONFIG_DIR = WS_DIR / 'src' / 'frontier_explorer' / 'config'
STACK_ARGS = ('world', 'worlds_dir', 'model', 'nav2_params', 'slam_params', 'x', 'y', 'z', 'yaw')


def start_sim_stack(context):
    stack_args = [f'{a}:={LaunchConfiguration(a).perform(context)}' for a in STACK_ARGS]
    to_screen = LaunchConfiguration('sim_logs').perform(context) == 'screen'
    actions = [ExecuteProcess(
        cmd=['ros2', 'launch', 'frontier_explorer', 'sim_stack.launch.py'] + stack_args,
        name='sim_stack', output='screen' if to_screen else 'own_log',
        sigterm_timeout='20')]
    if not to_screen:
        log = os.path.join(launch_config.log_dir, 'sim_stack-1.log')
        actions.insert(0, LogInfo(msg=f'Simulator logs: tail -f {log}'))
    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument('world', default_value='maze',
                              description='TB4 world, tb4_worlds/ file name, or a path'),
        DeclareLaunchArgument('worlds_dir', default_value=str(WS_DIR / 'tb4_worlds')),
        # lite = no OAK-D camera: rendering it in Gazebo slowed the sim to ~8 % real time on
        # integrated graphics, and the real-robot runs keep the camera off anyway
        DeclareLaunchArgument('model', default_value='lite', choices=['standard', 'lite']),
        # same Nav2 / SLAM configs as the real robot (src/frontier_explorer/config/)
        DeclareLaunchArgument('nav2_params', default_value=str(CONFIG_DIR / 'nav2_real.yaml')),
        DeclareLaunchArgument('slam_params', default_value=str(CONFIG_DIR / 'slam_real.yaml')),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=str(WS_DIR / 'gazibo_env' / 'turtlebot4_slam_nav.rviz')),
        DeclareLaunchArgument('sim_logs', default_value='file', choices=['file', 'screen'],
                              description='Simulator output: log file or this terminal'),
    ]
    args += [DeclareLaunchArgument(p, default_value='0.0', description=f'robot spawn {p}')
             for p in ('x', 'y', 'z', 'yaw')]

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': True}], output='log',
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription(args + [
        # The simulation is local. A discovery server meant for the real robot
        # (ROS_DISCOVERY_SERVER in ~/.bashrc) hides the nodes from each other.
        UnsetEnvironmentVariable('ROS_DISCOVERY_SERVER'),
        UnsetEnvironmentVariable('ROS_SUPER_CLIENT'),
        OpaqueFunction(function=start_sim_stack),
        rviz,
    ])
