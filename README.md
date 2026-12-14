# Frontier Explorer for TurtleBot 4

Autonomous frontier-based exploration for TurtleBot 4 (ROS 2, Nav2, slam_toolbox).
The robot picks the reachable frontier with the best gain/distance score (3:2), drives there, stops early when the
frontier around a visible goal is already explored, returns to the start pose when
nothing is left, and saves the final map as a PNG. On the real robot it asks the operator
what to do when a goal can't be reached (e.g. behind a glass door the LiDAR sees through),
and `G` drives it back to the dock.

**Quick start:** see [RUNNING.md](RUNNING.md) for Gazebo and the real robot.

This is a learning project: I'm exploring robotics step by step, on a real TurtleBot 4 and in
simulation. If you spot a mistake, know a better way, or have an idea, I'd be glad to hear it —
see [Feedback and contact](#feedback-and-contact).

## In action

**Simulation (Gazebo + RViz, `hallway_loop` world)**

<p align="left">
  <img src="docs/hallway_loop/gazebo_hallway_loop.png" alt="TurtleBot 4 in the hallway_loop world in Gazebo" height="300">
  <img src="docs/hallway_loop/rviz_hallway_loop.png" alt="The explorer's map, frontiers and goal in RViz" height="300">
</p>

*Left: the TurtleBot 4 in Gazebo in the `hallway_loop` world, with steps (orange), a ramp
(blue) and glass office doors. Right: the same run in RViz. The SLAM map is grey/black, the
frontiers cyan, candidate goals yellow, the chosen goal magenta, and the Nav2 path green.*

**Real TurtleBot 4**

<!-- real robot photo / GIF goes here: docs/real_robot.gif -->
*Photo and video of the real robot exploring: coming soon.*

## How it works

1. **Detect:** frontier detection on `/map` (`wave_front.py`); path costs avoid cells where the global costmap says the robot would touch an obstacle.
2. **Score:** each candidate gets `0.6 * gain/max - 0.4 * cost/max`, where gain = unknown area within 2.5 m of the goal and cost = path length.
3. **Check and navigate:** candidates are checked with the Nav2 planner (`compute_path_to_pose`) best score first; the first one with a path is sent to `navigate_to_pose`.
4. **Visibility:** each `/scan` checks whether the goal is inside the FOV window and not blocked by an obstacle (LiDAR line of sight).
5. **Goal check:** on every `/map` update, while the goal is visible, frontier cells around it are counted. If none are left, the goal is cancelled and a new frontier is selected.
6. **Stuck:** 1 Nav2 recovery, or less than 0.3 m of progress in 20 s, cancels the goal. The robot
   waits for the operator: `R` keeps trying, `N` skips it (and blacklists 1 m around it).
7. **Finish:** no frontiers left -> map PNG is saved -> robot returns to its start pose.

## Requirements

- ROS 2 Jazzy (Gazebo Harmonic) or Humble (Ignition Fortress)
- TurtleBot 4 simulator, navigation and desktop packages, Pillow

```bash
sudo apt update
sudo apt install ros-$ROS_DISTRO-turtlebot4-simulator \
                 ros-$ROS_DISTRO-turtlebot4-navigation \
                 ros-$ROS_DISTRO-turtlebot4-desktop \
                 python3-pil
```

## Build

```bash
cd turtlebot4_frontier_ws
colcon build --packages-select frontier_explorer --symlink-install
source install/setup.bash
```

## Run in simulation (everything on the PC)

**Terminal 1** - Gazebo + SLAM + Nav2 + RViz (simulator logs go to a file, `sim_logs:=screen` shows them):

```bash
source install/setup.bash
ros2 launch frontier_explorer sim.launch.py                    # maze world
ros2 launch frontier_explorer sim.launch.py world:=warehouse   # or another world
```

**Terminal 2** - explorer. Start it any time: it waits for Nav2 and starts by itself once the
robot is undocked (`U` undocks). Keys are listed under [Keyboard](#keyboard).

```bash
source install/setup.bash
ros2 run frontier_explorer explorer_node --ros-args -p use_sim_time:=true
# detailed logs:
ros2 run frontier_explorer explorer_node --ros-args -p use_sim_time:=true \
  --log-level frontier_explorer_node:=debug
```

## Run on the real TurtleBot 4

Split: the robot (Raspberry Pi 4) runs only its bringup (base, LiDAR, `/dock`); the PC runs
SLAM, Nav2, RViz and the explorer. Nav2's MPPI controller is too heavy for the Pi.

```
 TurtleBot 4 (RPi)                         PC
 ─────────────────                         ──────────────────────────────
 turtlebot4 bringup (base, LiDAR, /dock)   slam_toolbox, Nav2, RViz
 discovery server                   =>     explorer_node
                                     <=    /cmd_vel
```

**Before the first run**

- Robot and PC on the same network, same `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION`.
- The PC uses the robot's discovery server: `ROS_DISCOVERY_SERVER=<robot-ip>:11811` and
  `ROS_SUPER_CLIENT=True`. Check with `ros2 topic list`: you must see `/scan`.
- Sync the clocks with `chrony` on both machines. A skew of a few tenths of a second gives
  "extrapolation into the future" errors in Nav2.
- Disable `unattended-upgrades` on the Pi: it restarts the TB4 services in the middle of a run.

**PC, terminal 1** - `scripts/real_robot_up.sh` brings everything up in order: cleans stale
Fast DDS state, asks before undocking, stops the OAK-D camera for this run (it saves power and
CPU; it starts again on the next undock), starts SLAM, then Nav2, and waits until both are ready.
Ctrl+C stops everything. Logs go to `~/tb4_bags/run_<time>_logs/`; `--record` also records a bag.

```bash
scripts/real_robot_up.sh [--record]        # robot IP from ROS_DISCOVERY_SERVER, or ROBOT_IP=...
```

**Terminal 2** - RViz, **terminal 3** - explorer (it starts by itself, the robot is already undocked):

```bash
rviz2 -d gazibo_env/turtlebot4_slam_nav.rviz
ros2 run frontier_explorer explorer_node
```

Do not run extra `ros2` CLI commands while the robot drives: every new process hits the
discovery server and can delay Nav2's messages.

**Real-robot configs** (`src/frontier_explorer/config/`, used by `robot.launch.py`; override with
`nav2_params:=` / `slam_params:=`), copies of the TB4 defaults with:

| File | Change | Why |
|---|---|---|
| `slam_real.yaml` | `transform_timeout: 1.0` (was 0.2) | `map -> odom` lagged up to 0.8 s under PC load; goals aborted |
| `nav2_real.yaml` | `RotationShimController` in front of MPPI | MPPI circled around goals 60-150 deg off |
| | `vx_min: 0.0` (was -0.35) | the Create 3 refuses to reverse (no rear cliff sensors), MPPI got stuck |
| | `batch_size: 1000`, `visualize: false` | the controller loop fell to 8 Hz on a laptop CPU |
| | shim `rotate_to_heading_angular_vel: 0.5`, `angular_disengage_threshold: 0.1` | the Create 3 can't turn slower than ~0.27 rad/s; turns overshot |

`robot.launch.py` alone starts Nav2 + RViz (`slam:=true` adds SLAM, `rviz:=false` leaves RViz out).

## Sandbox (no ROS needed)

`frontier_alg_research/` is a pygame tool for trying the selection logic offline. It imports the
node's `wave_front.py`, so it always shows the current algorithm. It opens with the TB4 maze world,
half explored; paint free / occupied / unknown cells or move the robot, and the choice updates live.

```bash
cd frontier_alg_research && uv run main.py
```

<img src="docs/sandbox.png" alt="Sandbox on the maze world" width="640">

Cyan = reachable frontiers, pink = too close to a wall for the robot, numbers = rank by score.
Magenta ring = chosen goal (thin circle: 2.5 m gain area), green ring = what nearest-first would pick,
green/red circle = the 1 m goal check. Keys: `[` `]` gain weight, `C` costmap, `P` pin goal, `1-5` brush.
More in `frontier_alg_research/README.md`.

## Keyboard

| Key | Action |
|---|---|
| SPACE | pause / resume |
| W / S | speed +10 % / -10 % |
| N | skip the current goal (blacklist its area, take the next one) |
| G | go back to the garage (the pose where exploration first started) and dock |
| U | undock (exploration then starts by itself) |
| R | reset exploration (keeps the garage pose) |
| M | save a map snapshot now |

After a `[STUCK]` question the robot stands still until you answer: `R` = keep trying,
`N` = next goal. Without a terminal it takes `N` by itself.

## Output

The final map is saved to `./frontier_maps/explored_map_<timestamp>.png`, and `M` saves a
`snapshot_<timestamp>.png` at any time (grey = unknown, white = free, black = occupied,
blue = driven path, green = start, red = robot, cyan = frontiers, yellow = candidate goals,
magenta = current goal, magenta cross = failed goal).

<img src="docs/explored_map_example.png" alt="Snapshot of a warehouse run" width="360">
<img src="frontier_maps/example_map.png" alt="Snapshot of a real TurtleBot 4 run" width="260">

*Left: a snapshot (`M`) from a run in the warehouse world. Right: the real TurtleBot 4 in an
office; the long rays at the bottom are LiDAR beams passing through a glass door.*

## Settings

ROS parameter (set at launch with `-p`, or at runtime with `ros2 param set /frontier_explorer_node <name> <value>`):

| Parameter | Default | Meaning |
|---|---|---|
| `visibility_fov_deg` | 180.0 | FOV window around the heading for the goal-visibility check (1-360, 360 = no limit) |

Class constants in `explorer_node.py`:

| Constant | Default | Meaning |
|---|---|---|
| `DEFAULT_VEL_X` | 0.30 m/s | start speed (W/S keys change it, capped at `HARDWARE_SPEED_LIMIT` 0.306 m/s) |
| `XY_GOAL_TOL` / `YAW_GOAL_TOL` | 0.50 m / pi | Nav2 goal tolerances pushed to `controller_server` |
| `MAX_REPEAT_GOALS` | 2 | a frontier reached this many times but still open is blacklisted |
| `BLACKLIST_RADIUS` | 0.30 m | frontiers this close to a failed goal are skipped |
| `VISIBILITY_TOLERANCE` | 0.15 m | a return this close before the goal still counts as the goal |
| `VISIBILITY_WIDTH` | 0.10 m | half-width of the beam corridor checked around the goal |
| `VISIBILITY_CONFIRM_SCANS` | 3 | consecutive scans that must agree before the state flips |
| `FRONTIER_CHECK_RADIUS` | 1.0 m | area around the goal searched for frontiers |
| `FRONTIER_CHECK_INTERVAL` | 2.0 s | minimum time between two goal-check confirmations |
| `GAIN_WEIGHT` | 0.6 | score weight of gain vs distance (0.6 = 3:2, 0 = nearest first) |
| `GAIN_RADIUS` | 2.5 m | radius around a goal in which unknown area counts as gain |
| `FRONTIER_CHECK_MIN_CELLS` | 10 | smallest frontier group that counts (also the detector's minimum size) |
| `FRONTIER_CHECK_CONFIRMATIONS` | 4 | consecutive map updates without frontiers before cancelling |
| `USE_COSTMAP` | True | block cells where `/global_costmap/costmap` is ≥ `COSTMAP_BLOCKED_COST` (99 = robot body touches an obstacle) |
| `COSTMAP_MAX_AGE` | 5.0 s | older costmap is ignored (search on `/map` only) |
| `START_CLEARANCE` | 0.25 m | disk around the robot that is never blocked |
| `PATH_CHECK_MAX` | 10 | candidates checked with the Nav2 planner (`compute_path_to_pose`) per round, best score first |
| `PATH_CHECK_TIMEOUT` | 10.0 s | planner silent this long -> select again |
| `PATH_CHECK_MAX_ROUNDS` | 3 | rounds in a row without any path -> exploration complete |
| `STUCK_MAX_RECOVERIES` | 1 | Nav2 recoveries on one goal before the robot asks the operator |
| `STUCK_MIN_MOVE` / `STUCK_WINDOW` | 0.30 m / 20 s | less progress than this also counts as stuck |
| `STUCK_BLACKLIST_RADIUS` | 1.0 m | area skipped around a goal the operator gave up (`N`) |
| `STUCK_REMINDER_PERIOD` | 30 s | an unanswered `[STUCK]` question is repeated this often |
| `GARAGE_XY_TOL` / `GARAGE_YAW_TOL` | 0.15 m / 0.35 rad | goal tolerance for the drive back to the dock |
| `MAP_IMAGE_DIR` | `./frontier_maps` | output folder of the PNG |

## Notes

- Hard-coded names: topics `/map`, `/scan`, `/dock_status`, actions `navigate_to_pose`, `/dock`, `/undock`, frames `map` and `base_link`.
  For a namespaced robot remap them, e.g. `-r /map:=/robot1/map -r /scan:=/robot1/scan`.
- The goal check runs once per `/map` message, so its rate follows the map publish rate (`ros2 topic hz /map`).


## Layout

```
frontier_explorer/
├── explorer_node.py   # exploration node, visibility and goal check
├── wave_front.py      # occupancy grid helpers, frontier detection and scoring
├── markers.py         # RViz MarkerArray (/explorer/markers)
├── stuck.py           # progress watchdog (no ROS)
└── map_image.py       # PNG export
launch/
├── sim.launch.py      # Gazebo + SLAM + Nav2 + RViz
├── robot.launch.py    # real robot, PC side: Nav2 + RViz (slam:=true adds SLAM)
└── sim_stack.launch.py
config/
├── nav2_real.yaml     # Nav2 for the real robot
└── slam_real.yaml     # slam_toolbox for the real robot
scripts/
└── real_robot_up.sh   # real robot: SLAM + Nav2 in one terminal, camera off
```

See the sandbox section above for `frontier_alg_research/`.

## Current challenge: glass doors, a ramp and steps

I'm now working on `hallway_loop`, a world I built to recreate in simulation what the real robot
struggled with: glass doors the LiDAR sees through, and level changes it can't see (a ramp and
steps). [docs/hallway_loop/](docs/hallway_loop/README.md) has a top view, explains why it's
hard and how to run it, and how to share your result.

## Feedback and contact

Advice, corrections and questions are very welcome, whether it's about the exploration
algorithm, the Nav2/SLAM tuning for the real robot, or ROS 2 practice in general.

- Open an issue or a pull request on GitHub, or
- write to me at **sosicslavko8@gmail.com**.

Things I'd especially like input on:
- detecting glass doors and other surfaces the LiDAR sees through;
- handling stairs and drop-offs (beyond the Create 3 cliff sensors);
- better frontier scoring than gain vs. distance.
