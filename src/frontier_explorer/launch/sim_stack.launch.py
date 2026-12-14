"""
Simulator part only: Gazebo with the world, robot and dock, bridges, SLAM and Nav2.

sim.launch.py starts this in its own process and sends its output to a log
file. Run it alone to see everything on screen:
    ros2 launch frontier_explorer sim_stack.launch.py world:=warehouse

world:= is a TB4 built-in world (maze, warehouse, depot), a file name from
tb4_worlds/ (with or without .world/.sdf; a local, untracked folder for your own
worlds), or a full path to a world file.
"""

import os
from pathlib import Path
import re
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable,
                            SetLaunchConfiguration)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# With --symlink-install this file resolves to src/frontier_explorer/launch/, so the
# workspace root is three levels up. Without it, pass worlds_dir:= and rviz_config:=.
WS_DIR = Path(os.path.realpath(__file__)).parents[3]
CONFIG_DIR = WS_DIR / 'src' / 'frontier_explorer' / 'config'

# Gazebo Harmonic needs these world systems; Gazebo Classic .world files don't have them.
# The robot model brings its own Sensors/IMU systems.
WORLD_SYSTEMS = {
    'gz-sim-physics-system': 'gz::sim::systems::Physics',
    'gz-sim-user-commands-system': 'gz::sim::systems::UserCommands',
    'gz-sim-scene-broadcaster-system': 'gz::sim::systems::SceneBroadcaster',
    'gz-sim-contact-system': 'gz::sim::systems::Contact',
    'gz-sim-imu-system': 'gz::sim::systems::Imu',
}
WORLD_EXTENSIONS = ('', '.world', '.sdf')


def find_world_file(world, worlds_dir):
    """Return the path of a custom world file, or None for a TB4 built-in world."""
    for ext in WORLD_EXTENSIONS:
        for candidate in (Path(world + ext), Path(worlds_dir) / (world + ext)):
            if candidate.is_file():
                return candidate.resolve()
    return None


def prepare_world(src):
    """
    Copy a world file so it runs in Harmonic; return (sdf path, world name).

    The ROS-Gazebo bridge subscribes to /world/<name>/..., where <name> is the world
    argument, so the <world name> inside the file is set to the file stem. Missing
    world systems are added.
    """
    name = src.stem.replace('.', '_').replace('-', '_')
    tree = ET.parse(src)
    world = tree.getroot().find('world')
    if world is None:
        raise RuntimeError(f'{src} has no <world> element')
    world.set('name', name)
    state = world.find('state')        # saved Gazebo Classic state, not needed
    if state is not None:
        world.remove(state)
    present = {p.get('filename', '').replace('lib', '', 1).replace('.so', '')
               for p in world.findall('plugin')}
    for filename, plugin_name in WORLD_SYSTEMS.items():
        if filename not in present:
            world.insert(0, ET.Element('plugin', filename=filename, name=plugin_name))
    out_dir = Path(tempfile.gettempdir()) / 'frontier_explorer_worlds'
    out_dir.mkdir(exist_ok=True)
    out = out_dir / f'{name}.sdf'
    tree.write(out, xml_declaration=True, encoding='utf-8')
    return out, name


def launch_gazebo(context):
    world_arg = LaunchConfiguration('world').perform(context)
    worlds_dir = LaunchConfiguration('worlds_dir').perform(context)
    model = LaunchConfiguration('model').perform(context)

    pkg_tb4_gz = get_package_share_directory('turtlebot4_gz_bringup')
    pkg_create_gz = get_package_share_directory('irobot_create_gz_bringup')
    pkg_tb4_desc = get_package_share_directory('turtlebot4_description')
    pkg_create_desc = get_package_share_directory('irobot_create_description')
    pkg_tb4_gui = get_package_share_directory('turtlebot4_gz_gui_plugins')
    pkg_create_plugins = get_package_share_directory('irobot_create_gz_plugins')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    src = find_world_file(world_arg, worlds_dir)
    if src is None:
        world_sdf, world_name = f'{world_arg}.sdf', world_arg    # TB4 built-in
    else:
        world_sdf, world_name = prepare_world(src)
        print(f'[sim] world {src} -> {world_sdf} (name "{world_name}")')

    # Same paths as turtlebot4_gz_bringup/sim.launch.py, plus tb4_worlds/ and
    # tb4_worlds/models/ (put downloaded models such as cpr_office there).
    resource_path = ':'.join([
        os.path.join(pkg_tb4_gz, 'worlds'),
        os.path.join(pkg_create_gz, 'worlds'),
        str(Path(pkg_tb4_desc).parent.resolve()),
        str(Path(pkg_create_desc).parent.resolve()),
        worlds_dir,
        os.path.join(worlds_dir, 'models'),
    ])
    gui_config = os.path.join(pkg_tb4_gz, 'gui', model, 'gui.config')
    gz_args = f'{world_sdf} -r -v 4 --gui-config {gui_config}'

    def stop_gazebo(_event, _context):
        # 'gz sim <world>' starts the server and GUI in their own process groups and stops
        # them on SIGINT. A terminal Ctrl-C reaches it directly, but a shutdown started by
        # launch itself does not, so Gazebo would keep running. Send the SIGINT here.
        subprocess.run(['pkill', '-INT', '-f', 'gz sim ' + re.escape(gz_args)], check=False)

    # The Create 3 IMU publishes only with the Imu world system (WORLD_SYSTEMS), and the TB4
    # bridges don't forward it, so bridge it to /imu here (custom worlds only).
    imu_gz = f'/world/{world_name}/model/turtlebot4/link/imu_link/sensor/imu/imu'

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=stop_gazebo)),
        # the bridge in turtlebot4_spawn reads 'world' to build /world/<name>/... topics
        SetLaunchConfiguration('world', world_name),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
        SetEnvironmentVariable('GZ_GUI_PLUGIN_PATH', ':'.join([
            os.path.join(pkg_tb4_gui, 'lib'), os.path.join(pkg_create_plugins, 'lib')])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments=[
                ('gz_args', gz_args)]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='imu_bridge',
             arguments=[f'{imu_gz}@sensor_msgs/msg/Imu[gz.msgs.IMU'],
             remappings=[(imu_gz, '/imu')], output='screen'),
        # robot, dock, bridges, SLAM and Nav2 (all with use_sim_time)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_tb4_gz, 'launch', 'turtlebot4_spawn.launch.py')),
            launch_arguments=[
                ('namespace', ''), ('rviz', 'false'), ('use_sim_time', 'true'),
                ('model', model), ('slam', 'true'), ('nav2', 'true'),
                # not arguments of turtlebot4_spawn: they are inherited by the slam.launch.py
                # ('params') and nav2.launch.py ('params_file') it includes
                ('params', LaunchConfiguration('slam_params')),
                ('params_file', LaunchConfiguration('nav2_params')),
                ('x', LaunchConfiguration('x')), ('y', LaunchConfiguration('y')),
                ('z', LaunchConfiguration('z')), ('yaw', LaunchConfiguration('yaw'))]),
    ]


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
    ]
    args += [DeclareLaunchArgument(p, default_value='0.0', description=f'robot spawn {p}')
             for p in ('x', 'y', 'z', 'yaw')]
    return LaunchDescription(args + [OpaqueFunction(function=launch_gazebo)])
