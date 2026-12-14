# Running the frontier explorer

Build once (from the workspace root), and after every change:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select frontier_explorer --symlink-install
source install/setup.bash
```

## Gazebo (everything on the PC)

**Terminal 1:** Gazebo, SLAM, Nav2 and RViz. Simulator logs go to a file; `sim_logs:=screen` shows them.

```bash
ros2 launch frontier_explorer sim.launch.py                    # maze world
ros2 launch frontier_explorer sim.launch.py world:=warehouse   # another TB4 world
```

The simulation uses the same Nav2 and SLAM configs as the real robot (`nav2_real.yaml`,
`slam_real.yaml`; override them with `nav2_params:=` / `slam_params:=`). It also uses the `lite`
robot model, which is the same base, LiDAR and dock without the OAK-D camera. Rendering the
camera on integrated graphics slowed Gazebo to about 8 % of real time, and the real runs keep the
camera off anyway. Add `model:=standard` if you need the camera.

**Terminal 2:** the explorer. It waits for Nav2. The simulated robot starts on its dock, so press
**U** to undock; exploration then starts by itself.

```bash
ros2 run frontier_explorer explorer_node --ros-args -p use_sim_time:=true
```

If `ROS_DISCOVERY_SERVER` is set for the real robot (in `~/.bashrc`), both commands ignore it in
simulation: `sim.launch.py` removes it, and so does the explorer when started with
`use_sim_time:=true`. Other `ros2` commands in a simulation terminal (`ros2 topic list`, a
separate `rviz2`) need `unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT` first.

## Real TurtleBot 4

The robot (Raspberry Pi 4) runs only its own bringup: base, LiDAR, dock and discovery server.
The PC runs SLAM, Nav2, RViz and the explorer.

**Once per PC:**
- Set the discovery server in `~/.bashrc`:
  `ROS_DISCOVERY_SERVER=<robot-ip>:11811`, `ROS_SUPER_CLIENT=True`.
- Sync the clock with `chrony`.
- Turn off `unattended-upgrades` on the Pi.

**Terminal 1:** SLAM and Nav2.

```bash
scripts/real_robot_up.sh            # add --record to record a bag to ~/tb4_bags/
```

The script does this, in order:
1. Cleans stale DDS state.
2. Asks before undocking.
3. Turns the camera off for this run.
4. Starts SLAM, then Nav2.
5. Prints **READY**.

Ctrl+C stops everything. Logs are in `~/tb4_bags/run_<time>_logs/`.

**Terminal 2 and 3:** RViz, then the explorer. The explorer starts by itself because the robot is already undocked.

```bash
rviz2 -d gazibo_env/turtlebot4_slam_nav.rviz
ros2 run frontier_explorer explorer_node
```

Don't run other `ros2` commands while the robot drives: each one loads the discovery server and
can delay Nav2.

### Why the real robot needs its own YAML files

The TB4 default configs work in Gazebo, but on the real robot with SLAM and Nav2 on a laptop they
failed. `src/frontier_explorer/config/` holds copies with these changes. `robot.launch.py` and the
script use them.

| File | Change | Reason |
|---|---|---|
| `slam_real.yaml` | `transform_timeout` 0.2 → 1.0 | Under laptop load, `map → odom` came up to 0.8 s late and Nav2 aborted goals with "extrapolation" errors. |
| `nav2_real.yaml` | `vx_min` -0.35 → 0.0 | The Create 3 refuses to drive backwards (no rear cliff sensors), so MPPI got stuck trying. |
| | RotationShim in front of MPPI | The robot first turns toward the path and then drives. Without it, MPPI circled around goals that were off to the side or behind. |
| | shim turn 0.5 rad/s, stop at 0.1 rad off | The Create 3 can't turn slower than about 0.27 rad/s, so turns overshot and drifted. |
| | `batch_size` 2000 → 1000, `visualize: false` | The laptop CPU couldn't keep the controller at its rate. |

## Explorer keys

| Key | Action |
|---|---|
| SPACE | pause / resume |
| W / S | speed +10 % / -10 % |
| N | skip the current goal and take the next one |
| G | go back to the garage (start pose) and dock |
| U | undock |
| R | reset exploration |
| M | save a map snapshot to `frontier_maps/` |

When a goal can't be reached (for example, behind a glass door), the robot stops and asks:
**R** = keep trying, **N** = next goal. It waits until you answer.
