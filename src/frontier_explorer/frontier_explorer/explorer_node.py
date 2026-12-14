"""Frontier exploration node: frontier selection, Nav2 goals, goal visibility and goal check."""

from datetime import datetime
from enum import Enum
import math
import os
import queue
import select
import sys
import termios
import threading
import time
import tty

from action_msgs.msg import GoalStatus
from frontier_explorer.map_image import save_map_png
from frontier_explorer.markers import (
    clear_goal_markers, frontier_markers, goal_markers)
from frontier_explorer.stuck import ProgressWatchdog
from frontier_explorer.wave_front import (
    costmap_blocked_mask, frontier_gain, frontier_mask, frontier_scores, OccupancyGridMap,
    RobotState, WavefrontDetector)
# TurtleBot 4 (Create 3) native actions and status for docking / undocking
from irobot_create_msgs.action import Dock, Undock
from irobot_create_msgs.msg import DockStatus
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy import ndimage
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import MarkerArray


def yaw_from_quaternion(q):
    """Return the yaw (rad) of a geometry_msgs Quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def path_length(path):
    """Return the length in metres of a nav_msgs/Path."""
    pts = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
    return sum(math.hypot(x1 - x0, y1 - y0) for (x0, y0), (x1, y1) in zip(pts, pts[1:]))


class State(Enum):
    """Exploration phase; exactly one is active at a time."""

    WAITING_UNDOCK = 'waiting_undock'  # Nav2 is up; starts once /dock_status says undocked
    IDLE = 'idle'                      # no goal: the next /map selects a frontier
    CHECKING_PATH = 'checking_path'    # asking the Nav2 planner which candidate is reachable
    NAVIGATING = 'navigating'          # a frontier goal is sent / active
    ASKING = 'asking'                  # goal was stuck: robot stopped, waiting for R / N
    RETURNING_HOME = 'returning_home'  # no frontiers left, driving to the start pose
    RETURNING_GARAGE = 'returning_garage'  # G: driving to the garage pose, then docking
    PAUSED = 'paused'                  # SPACE: goal cancelled, nothing is selected
    DONE = 'done'                      # mission finished, node only idles


class FrontierExplorerNode(Node):

    DEFAULT_VEL_X = 0.30
    MAX_VEL_X = DEFAULT_VEL_X
    HARDWARE_SPEED_LIMIT = 0.306  # Real Create 3 hardware limit (~0.306 m/s)
    MAX_VEL_THETA = 1.5
    XY_GOAL_TOL = 0.50        # m - frontier goals don't need to be precise
    YAW_GOAL_TOL = math.pi    # rad - orientation at a frontier doesn't matter
    MAX_REPEAT_GOALS = 2      # a frontier reached this many times but still open is skipped
    BLACKLIST_RADIUS = 0.30   # m - skip frontiers near goals that already failed
    # G (garage): tighter tolerance than for frontiers, so the Create 3 dock action starts
    # from about the pose where the robot left the dock (facing the same way)
    GARAGE_XY_TOL = 0.15      # m
    GARAGE_YAW_TOL = 0.35     # rad (~20 deg)

    # Goal visibility (LiDAR line of sight)
    VISIBILITY_FOV_DEG = 180.0  # default of the 'visibility_fov_deg' ROS parameter
    VISIBILITY_TOLERANCE = 0.15
    VISIBILITY_WIDTH = 0.10
    VISIBILITY_CONFIRM_SCANS = 3

    # Frontier re-check around a visible goal
    FRONTIER_CHECK_RADIUS = 1.0       # m - area around the goal searched for frontiers
    # size of a frontier group that still counts as a frontier (1 = any single cell)
    FRONTIER_CHECK_MIN_CELLS = 10
    FRONTIER_CHECK_CONFIRMATIONS = 4
    FRONTIER_CHECK_INTERVAL = 2.0     # s (ROS time) at least between two counted empty checks

    # Reachability: block cells where the global costmap says the robot body would
    # touch an obstacle (99 = inscribed, 100 = lethal), including live LiDAR obstacles.
    USE_COSTMAP = True
    COSTMAP_TOPIC = '/global_costmap/costmap'
    COSTMAP_BLOCKED_COST = 99
    COSTMAP_MAX_AGE = 5.0     # s - an older costmap is ignored (search on /map only)
    START_CLEARANCE = 0.25    # m - never blocked around the robot, so it can leave a wall

    # Path check: ask the Nav2 planner before committing to a frontier, in order
    PATH_CHECK_MAX = 10           # candidates checked per selection round
    PATH_CHECK_TIMEOUT = 10.0     # s - planner silent this long -> give up the round
    PATH_CHECK_MAX_ROUNDS = 3     # rounds in a row with no path -> treat as finished

    # Frontier ranking: GAIN_WEIGHT * gain - (1 - GAIN_WEIGHT) * cost, both scaled to 0..1.
    # 0.6 (3:2 for gain) drove 5-11 % less than nearest-first in simulated offices and
    # warehouses, with about half the goals. Gain = unknown area within GAIN_RADIUS.
    GAIN_WEIGHT = 0.6
    GAIN_RADIUS = 2.5         # m - about the costmap's obstacle range

    NAV_LOG_PERIOD = 10.0     # s (wall clock) between [NAV] progress lines

    # Stuck goals (e.g. a glass door: the LiDAR sees through it, SLAM marks the space
    # behind it free, and Nav2 keeps running recoveries in front of it). A frontier goal
    # is stuck after STUCK_MAX_RECOVERIES Nav2 recoveries, or when the robot moved less
    # than STUCK_MIN_MOVE within STUCK_WINDOW (wall clock). Values still to be tuned.
    STUCK_MAX_RECOVERIES = 1      # glass door run: 1 fired at the door, 3 only 25 s later
    STUCK_MIN_MOVE = 0.30         # m
    STUCK_WINDOW = 20.0           # s
    STUCK_BLACKLIST_RADIUS = 1.0  # m - larger than BLACKLIST_RADIUS: skip the whole area
    # The robot never decides on its own while a terminal is attached: it waits for R / N
    # as long as it takes, and repeats the question this often so it isn't lost in the log.
    STUCK_REMINDER_PERIOD = 30.0  # s

    MAP_IMAGE_DIR = './frontier_maps'  # PNGs are saved here with a timestamp

    # Candidate parameter names per controller plugin (first match wins).
    LINEAR_VEL_PARAMS = ['FollowPath.vx_max',              # MPPI
                         'FollowPath.max_vel_x',           # DWB
                         'FollowPath.desired_linear_vel']  # Regulated Pure Pursuit
    ANGULAR_VEL_PARAMS = ['FollowPath.wz_max',                            # MPPI
                          'FollowPath.max_vel_theta',                     # DWB
                          'FollowPath.rotate_to_heading_angular_vel']     # RPP

    def __init__(self):
        super().__init__('frontier_explorer_node')

        # Visibility FOV is a ROS parameter so it can be widened or narrowed per robot / run:
        #   --ros-args -p visibility_fov_deg:=120.0   or   ros2 param set ... at runtime
        self.declare_parameter(
            'visibility_fov_deg', self.VISIBILITY_FOV_DEG,
            ParameterDescriptor(
                description='FOV window around the heading for the goal-visibility check '
                            '(360 = no limit)',
                floating_point_range=[FloatingPointRange(
                    from_value=1.0, to_value=360.0, step=0.0)]))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.nav_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose')
        self.planner_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.undock_client = ActionClient(self, Undock, '/undock')
        self.dock_client = ActionClient(self, Dock, '/dock')
        self.param_client = AsyncParameterClient(self, '/controller_server')
        self.smoother_param_client = AsyncParameterClient(self, '/velocity_smoother')

        self.detector = WavefrontDetector(
            min_frontier_size=self.FRONTIER_CHECK_MIN_CELLS,
            start_clearance_m=self.START_CLEARANCE)
        self._goal_id = 0
        self._check_id = 0          # bumped per path-check round; stale replies are dropped
        self._check_started = None
        self.latest_costmap = None
        self._last_map_msg = None
        # RViz: frontiers, candidate goals and the current goal (see markers.py)
        self.marker_pub = self.create_publisher(MarkerArray, '/explorer/markers', 1)

        # Exploration phase (see State). R reset goes back to IDLE, not WAITING_UNDOCK.
        self.state = State.WAITING_UNDOCK
        self._resume_state = State.IDLE   # where SPACE resumes to (updated by goal results)

        # Dock state (not touched by the R reset)
        self.docked = None          # None until the first /dock_status message
        self._undocking = False
        self._docking = False
        # Garage = the first robot pose after exploration started (x, y, qz, qw). Unlike
        # start_pose it survives R, so G always drives back to where the robot left the dock.
        self.garage_pose = None

        self._watchdog = ProgressWatchdog(
            self.STUCK_WINDOW, self.STUCK_MIN_MOVE, self.STUCK_MAX_RECOVERIES)

        # Initialize state variables
        self._init_exploration_state()
        self.latest_scan = None

        self.pose_timer = self.create_timer(1.0, self._record_pose)

        self.get_logger().info('Waiting for Nav2 action server...')
        self.nav_client.wait_for_server()
        self.get_logger().info('Nav2 is fully operational!')

        self._goal_tol = (self.XY_GOAL_TOL, self.YAW_GOAL_TOL)   # (xy m, yaw rad)
        self.set_controller_speed()
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, 10)
        if self.USE_COSTMAP:
            self.costmap_sub = self.create_subscription(
                OccupancyGrid, self.COSTMAP_TOPIC, self._costmap_callback, 1)

        # best-effort QoS, the LiDAR driver publishes best effort
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.dock_sub = self.create_subscription(
            DockStatus, '/dock_status', self.dock_status_callback, qos_profile_sensor_data)

        # Print instructions once cleanly via standard output
        self.print_keyboard_instructions()
        # Exploration starts by itself in dock_status_callback once the robot is undocked
        # (scripts/real_robot_up.sh undocks it; U does it by hand). Same without a terminal.
        self.get_logger().info(
            '[START] Waiting for /dock_status - exploration starts as soon as the robot '
            'is undocked.')

        # Start the keyboard listener thread
        self._key_queue = queue.Queue()
        # 10 Hz is still instant for a key press; no timer at all without a terminal
        if sys.stdin.isatty():
            self.key_timer = self.create_timer(0.1, self._process_keys)

        self.keyboard_thread = threading.Thread(
            target=self.keyboard_listener, daemon=True)
        self.keyboard_thread.start()

    def _init_exploration_state(self):
        """Reset all exploration memory, flags, and goal tracking."""
        self.reached_goals = []
        self.failed_goals = []
        self.start_pose = None

        self._path_queue = []             # candidates waiting for the planner check
        self._check_rank = 0
        self._unreachable_rounds = 0

        self.stuck_goals = []             # (x, y) skipped with N: STUCK_BLACKLIST_RADIUS
        self._ask = None                  # pending [STUCK] question (see _on_stuck)

        self.current_goal = None
        self.current_goal_kind = None     # 'frontier', 'home' or 'garage'
        self.current_goal_handle = None
        self._manual_cancel_requested = False

        self.current_goal_visible = False
        self._last_visible = False
        self._pending_visible = False
        self._pending_count = 0
        self._empty_checks = 0

        self.trajectory = []
        self._last_search = None          # (grid_map, frontiers, goals_world, candidates)

    def _set_state(self, new_state):
        if new_state != self.state:
            msg = f'[STATE] {self.state.value} -> {new_state.value}'
            # the short planner-check phase on every goal is debug only. Two separate
            # calls on purpose: rclpy refuses one call site logging at two severities.
            if State.CHECKING_PATH in (self.state, new_state):
                self.get_logger().debug(msg)
            else:
                self.get_logger().info(msg)
            self.state = new_state

    def _clear_goal(self):
        """Forget the current goal (fields and RViz goal marker)."""
        self.marker_pub.publish(clear_goal_markers())
        self.current_goal = None
        self.current_goal_kind = None
        self.current_goal_handle = None
        self._manual_cancel_requested = False

    def _drop_goal(self):
        """
        Cancel the current Nav2 goal and forget it, without waiting for its result.

        _goal_id is bumped first, so the cancelled goal's result is ignored as stale, and a
        goal whose response has not arrived yet is cancelled in goal_response_callback.
        The caller decides the next state.
        """
        handle = self.current_goal_handle
        self._goal_id += 1
        if handle is not None:
            handle.cancel_goal_async()
        self._clear_goal()

    def _finish_goal(self, next_state):
        """Clear the current goal and move on; while paused, only remember where to resume."""
        self._clear_goal()
        if self.state == State.PAUSED:
            self._resume_state = next_state
        else:
            self._set_state(next_state)

    def _register_reached_goal(self):
        """Record a reached frontier goal; blacklist it if the same frontier keeps coming back."""
        if self.current_goal is None:
            return
        gx, gy = self.current_goal
        self.reached_goals.append((gx, gy))

        repeats = sum(1 for rx, ry in self.reached_goals
                      if math.hypot(gx - rx, gy - ry) < self.BLACKLIST_RADIUS)
        if repeats >= self.MAX_REPEAT_GOALS:
            self.failed_goals.append((gx, gy))
            self.get_logger().warn(
                f'[GOAL] Frontier ({gx:.2f}, {gy:.2f}) was reached {repeats} times '
                f'but is still open - skipping it from now on.')

    # ---------------- INTERACTIVE KEYBOARD LISTENER ----------------
    def print_keyboard_instructions(self):
        banner = (
            '\n=========================================================\n'
            '🤖 FRONTIER EXPLORATION COMMANDER\n'
            '---------------------------------------------------------\n'
            ' Exploration starts by itself once the robot is undocked.\n'
            ' [SPACE] : Pause / Resume exploration\n'
            ' [  W  ] : Increase speed by 10%\n'
            ' [  S  ] : Decrease speed by 10%\n'
            ' [  N  ] : Skip the current goal (blacklist its area, take the next)\n'
            ' [  G  ] : Go to the garage (where exploration started) and dock\n'
            ' [  U  ] : Undock (exploration then starts by itself)\n'
            ' [  R  ] : Reset exploration algorithm from beginning\n'
            ' [  M  ] : Save a map image now (map, robot, trajectory)\n'
            '---------------------------------------------------------\n'
            ' After a [STUCK] question (the robot waits until you answer):\n'
            '   R = keep trying to reach the goal,  N = next goal\n'
            '========================================================='
        )
        sys.stdout.write(banner + '\n')
        sys.stdout.flush()

    def keyboard_listener(self):
        """Background thread that listens to single keystrokes."""
        if not sys.stdin.isatty():
            self.get_logger().warn('stdin is not a terminal - keyboard control disabled.')
            return

        fd = sys.stdin.fileno()
        settings = termios.tcgetattr(fd)
        try:
            # single keys, no echo; output formatting and Ctrl-C stay normal
            tty.setcbreak(fd)
            while rclpy.ok():
                rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
                if rlist:
                    self._key_queue.put(sys.stdin.read(1))
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, settings)

    def _process_keys(self):
        """Handle queued keys on the executor thread (state is never touched from two threads)."""
        while not self._key_queue.empty():
            key = self._key_queue.get_nowait().lower()
            # while a [STUCK] question is open, R / N answer it (R is not "reset" there)
            if self.state == State.ASKING and key in ('n', 'r'):
                self._answer_stuck(key)
            elif key == ' ':
                self.toggle_pause()
            elif key == 'w':
                self.adjust_speed(1.10)
            elif key == 's':
                self.adjust_speed(0.90)
            elif key == 'n':
                self.skip_current_goal()
            elif key == 'g':
                self.go_to_garage()
            elif key == 'u':
                self.trigger_undock()
            elif key == 'r':
                self.reset_exploration()
            elif key == 'm':
                self.save_map_snapshot()

        # this timer also repeats an open [STUCK] question (no timeout: it only reminds)
        if (self.state == State.ASKING and self._ask is not None
                and time.monotonic() >= self._ask['next_reminder']):
            self._ask_question()

    def reset_exploration(self):
        """Cancel active navigation, wipe history/blacklists, and restart exploration."""
        if self._docking:
            self.get_logger().info('[RESET] Docking is in progress - try again afterwards.')
            return
        self.get_logger().info(
            '🔄 RESETTING: Clearing exploration memory and restarting from scratch...')

        # Cancel any active Nav2 goal cleanly
        if self.current_goal_handle is not None:
            self.current_goal_handle.cancel_goal_async()
        self._goal_id += 1      # replies to the old goal are ignored from now on
        self._check_id += 1     # ... and to an old path check

        # Reset speed and goal tolerance (G tightens it) to default
        self.MAX_VEL_X = self.DEFAULT_VEL_X
        self._goal_tol = (self.XY_GOAL_TOL, self.YAW_GOAL_TOL)
        self.set_controller_speed()

        # Wipe all state variables so the next /map message starts fresh. The garage
        # pose is kept on purpose (see __init__).
        self._init_exploration_state()
        if self.state != State.WAITING_UNDOCK:
            self._set_state(State.IDLE)

    def toggle_pause(self):
        if self.state == State.PAUSED:
            self.get_logger().info('▶️ RESUMED: Exploration is active.')
            self._watchdog.reset()            # paused time never counts as "stuck"
            if self._resume_state == State.RETURNING_GARAGE:
                self.go_to_garage()           # send the garage goal again
            elif self._resume_state == State.ASKING and self._ask is not None:
                self._set_state(State.ASKING)
                self._ask_question()          # ask again
            else:
                self._set_state(self._resume_state)
            return
        if self.state in (State.WAITING_UNDOCK, State.DONE):
            self.get_logger().info(f'[PAUSE] Nothing to pause (state: {self.state.value}).')
            return
        if self._docking:
            self.get_logger().info('[PAUSE] Docking is in progress - it cannot be paused.')
            return

        self.get_logger().info('⏸️ PAUSED: Halting robot and freezing exploration.')
        # A cancelled frontier goal resumes as IDLE: the next /map re-plans (and heads home
        # again if nothing is left). An open [STUCK] question and the drive to the garage
        # resume as they were.
        if self.state in (State.ASKING, State.RETURNING_GARAGE):
            self._resume_state = self.state
        else:
            self._resume_state = State.IDLE
        self._check_id += 1     # drop a path check in progress
        self._path_queue = []
        self._set_state(State.PAUSED)
        if self.current_goal_handle is not None:
            self._manual_cancel_requested = True
            self.current_goal_handle.cancel_goal_async()

    def adjust_speed(self, multiplier):
        new_speed = self.MAX_VEL_X * multiplier
        if new_speed > self.HARDWARE_SPEED_LIMIT:
            new_speed = self.HARDWARE_SPEED_LIMIT
            self.get_logger().warn(
                f'Speed capped at hardware maximum: {new_speed:.3f} m/s')
        elif new_speed < 0.05:
            new_speed = 0.05
            self.get_logger().warn(
                f'Speed floored at minimum safe limit: {new_speed:.3f} m/s')
        else:
            self.get_logger().info(f'Speed adjusted to: {new_speed:.3f} m/s')

        self.MAX_VEL_X = new_speed
        self.set_controller_speed()

    # ---------------- start / docking ----------------
    def _begin_exploration(self):
        if self.state != State.WAITING_UNDOCK:
            return
        self._set_state(State.IDLE)
        self.get_logger().info(
            '🚀 [START] Robot is undocked - exploration started '
            '(the first frontier is selected on the next map update).')

    def trigger_undock(self):
        """U key: undock; exploration then starts by itself (see dock_status_callback)."""
        if self.docked is False:
            self.get_logger().info(
                '[DOCK] Robot is not docked - nothing to undock.')
            return
        if self._undocking:
            self.get_logger().info('[DOCK] Undocking is already in progress.')
            return
        if not self.undock_client.server_is_ready():
            self.get_logger().error(
                '[DOCK] Undock action server not available. '
                'Are you running the TurtleBot 4 base nodes?')
            return
        if self.docked is None:
            self.get_logger().info(
                '[DOCK] Dock status unknown, sending undock anyway.')

        self.get_logger().info(
            '🔌 [DOCK] Undocking - the robot will back off the charger...')
        self._undocking = True
        self.undock_client.send_goal_async(Undock.Goal()).add_done_callback(
            self._on_undock_response)

    def _on_undock_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('[DOCK] Undock request was rejected.')
            self._undocking = False
            return
        handle.get_result_async().add_done_callback(self._on_undock_result)

    def _on_undock_result(self, future):
        self._undocking = False
        if future.result().status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(
                '[DOCK] Undock did not finish successfully - press U to try again.')
            return
        # exploration starts from dock_status_callback once /dock_status says undocked
        self.get_logger().info('[DOCK] Undock finished.')

    def dock_status_callback(self, msg):
        was_docked = self.docked
        self.docked = msg.is_docked

        if self.state == State.WAITING_UNDOCK:
            if not self.docked:
                self._begin_exploration()
            elif was_docked is not True:
                self.get_logger().warn(
                    '[DOCK] Robot is docked: undock first (scripts/real_robot_up.sh or '
                    'press U). Exploration starts by itself once it is undocked.')
        elif was_docked is True and not self.docked:
            self.get_logger().info('[DOCK] Robot is undocked.')
        elif was_docked is False and self.docked:
            self.get_logger().info('[DOCK] Robot is docked.')

    # ---------------- garage (G) ----------------
    def go_to_garage(self):
        """G key: drop whatever is running, drive to the garage pose and dock there."""
        if self.garage_pose is None:
            self.get_logger().warn(
                '[GARAGE] No garage pose yet - it is recorded when exploration starts.')
            return
        if self.docked:
            self.get_logger().info('[GARAGE] Robot is already docked.')
            return
        if self._docking:
            self.get_logger().info('[GARAGE] Docking is already in progress.')
            return

        # Drop everything that could still pick or drive to a frontier: a path check in
        # progress (stale _check_id), an open [STUCK] question, and the current goal
        # (stale _goal_id, so its "canceled" result is ignored).
        self._check_id += 1
        self._path_queue = []
        self._ask = None
        self._drop_goal()
        self._resume_state = State.IDLE

        # Nav2 normally stops within XY_GOAL_TOL and any heading of a frontier; the dock
        # action needs the pose where the robot left the dock, so tighten it for this goal.
        self._goal_tol = (self.GARAGE_XY_TOL, self.GARAGE_YAW_TOL)
        self.set_controller_speed()

        gx, gy, qz, qw = self.garage_pose
        self.get_logger().info(
            f'🏠 [GARAGE] Driving to the garage ({gx:.2f}, {gy:.2f}), then docking.')
        self._set_state(State.RETURNING_GARAGE)
        self.send_nav_goal(gx, gy, qz=qz, qw=qw, kind='garage')

    def _dock(self):
        """Call the Create 3 dock action; any failure ends the mission (no retry loop)."""
        if not self.dock_client.server_is_ready():
            self.get_logger().error(
                '[GARAGE] Dock action server (/dock) not available - stopping here.')
            self._set_state(State.DONE)
            return
        self.get_logger().info('🔌 [GARAGE] At the garage - docking...')
        self._docking = True
        self.dock_client.send_goal_async(Dock.Goal()).add_done_callback(
            self._on_dock_response)

    def _on_dock_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self._docking = False
            self.get_logger().error('[GARAGE] Dock request was rejected - stopping here.')
            self._set_state(State.DONE)
            return
        handle.get_result_async().add_done_callback(self._on_dock_result)

    def _on_dock_result(self, future):
        self._docking = False
        try:
            wrapped = future.result()
            status, is_docked = wrapped.status, wrapped.result.is_docked
        except Exception as e:
            status, is_docked = f'no result ({e})', False
        if status == GoalStatus.STATUS_SUCCEEDED and is_docked:
            self.get_logger().info('✅ [GARAGE] Docked. Mission complete.')
        else:
            self.get_logger().error(
                f'[GARAGE] Docking failed (status {status}, is_docked {is_docked}) - '
                'stopping here. Dock by hand or press G to try again.')
        self._set_state(State.DONE)

    # ---------------- stuck goals (N / R) ----------------
    def _on_stuck(self, reason):
        """Stop a frontier goal that makes no progress and ask the operator what to do."""
        gx, gy = self.current_goal
        self._ask = {'goal': (gx, gy), 'reason': reason, 'next_reminder': 0.0}
        # cancelling the goal makes Nav2 stop the robot (zero velocity); its result is
        # ignored (stale _goal_id) because the answer decides what comes next
        self._drop_goal()
        self._set_state(State.ASKING)
        if not sys.stdin.isatty():
            # nobody can answer without a terminal: the only safe default is N
            self.get_logger().warn(
                f'[STUCK] goal ({gx:.2f}, {gy:.2f}) - no progress ({reason}). '
                'No terminal to ask - taking N (next goal).')
            self._answer_stuck('n')
            return
        self._ask_question()

    def _ask_question(self):
        """Print the [STUCK] question; _process_keys repeats it every STUCK_REMINDER_PERIOD."""
        gx, gy = self._ask['goal']
        self._ask['next_reminder'] = time.monotonic() + self.STUCK_REMINDER_PERIOD
        self.get_logger().warn(
            f"[STUCK] goal ({gx:.2f}, {gy:.2f}) - no progress ({self._ask['reason']}). "
            '[R] keep trying to reach it  [N] next goal')

    def _answer_stuck(self, key):
        """Carry out the answer to the [STUCK] question: 'r' or 'n'."""
        ask, self._ask = self._ask, None
        if ask is None:
            self._set_state(State.IDLE)
            return
        gx, gy = ask['goal']
        if key == 'r':
            # send_nav_goal resets the watchdog, so the goal gets a full new stuck window
            self.get_logger().info(f'[STUCK] R: trying goal ({gx:.2f}, {gy:.2f}) again.')
            self._set_state(State.NAVIGATING)
            self.send_nav_goal(gx, gy, kind='frontier')
            return
        self.stuck_goals.append((gx, gy))
        self.get_logger().info(
            f'[STUCK] N: skipping goal ({gx:.2f}, {gy:.2f}) and every frontier '
            f'within {self.STUCK_BLACKLIST_RADIUS:.1f} m of it.')
        self._set_state(State.IDLE)

    def skip_current_goal(self):
        """N key outside a [STUCK] question: drop the frontier goal and blacklist its area."""
        if (self.state != State.NAVIGATING or self.current_goal is None
                or self.current_goal_kind != 'frontier'):
            self.get_logger().info(
                f'[SKIP] No frontier goal to skip (state: {self.state.value}).')
            return
        gx, gy = self.current_goal
        self.stuck_goals.append((gx, gy))
        self._drop_goal()
        self.get_logger().info(
            f'[SKIP] N: skipping goal ({gx:.2f}, {gy:.2f}) and every frontier within '
            f'{self.STUCK_BLACKLIST_RADIUS:.1f} m of it.')
        self._set_state(State.IDLE)

    # ---------------- goal visibility ----------------
    def scan_callback(self, msg):
        self.latest_scan = msg
        self.update_goal_visibility()

    def _goal_in_frame(self, frame):
        gx, gy = self.current_goal
        t = self.tf_buffer.lookup_transform(frame, 'map', Time())
        yaw = yaw_from_quaternion(t.transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        return (c * gx - s * gy + t.transform.translation.x,
                s * gx + c * gy + t.transform.translation.y)

    def evaluate_goal_visibility(self):
        scan = self.latest_scan
        if self.current_goal is None:
            return False, 'no_goal', {}
        if scan is None:
            return False, 'no_scan', {}

        try:
            bx, by = self._goal_in_frame('base_link')
            lx, ly = self._goal_in_frame(scan.header.frame_id)
        except Exception:
            return False, 'tf_unavailable', {}

        angle_diff = math.atan2(by, bx)
        details = {'angle_diff_deg': math.degrees(angle_diff)}
        fov_deg = self.get_parameter('visibility_fov_deg').value
        if abs(angle_diff) > math.radians(fov_deg) / 2.0:
            return False, 'outside_fov', details

        goal_dist = math.hypot(lx, ly)
        goal_angle = math.atan2(ly, lx)
        details['goal_distance'] = goal_dist
        if goal_dist > scan.range_max:
            return False, 'beyond_range', details
        if goal_dist <= self.VISIBILITY_TOLERANCE:
            return True, 'at_goal', details

        half = max(math.atan2(self.VISIBILITY_WIDTH,
                   goal_dist), scan.angle_increment)
        a = (goal_angle - scan.angle_min) % (2.0 * math.pi)
        i_center = int(round(a / scan.angle_increment))
        span = int(math.ceil(half / scan.angle_increment))
        n = len(scan.ranges)
        if not 0 <= i_center < n:
            return False, 'outside_scan', details

        valid = 0
        nearest = float('inf')
        for i in range(max(0, i_center - span), min(n, i_center + span + 1)):
            r = scan.ranges[i]
            if math.isnan(r) or r < scan.range_min:
                continue
            valid += 1
            nearest = min(nearest, r)

        details['obstacle_distance'] = nearest
        if valid == 0:
            return False, 'no_valid_beams', details
        if nearest < goal_dist - self.VISIBILITY_TOLERANCE:
            return False, 'occluded', details
        return True, 'visible', details

    def update_goal_visibility(self):
        visible, reason, d = self.evaluate_goal_visibility()

        if reason == 'no_goal':
            self.current_goal_visible = False
            self._pending_visible, self._pending_count = False, 0
        else:
            if visible == self._pending_visible:
                self._pending_count += 1
            else:
                self._pending_visible, self._pending_count = visible, 1

            if self._pending_count >= self.VISIBILITY_CONFIRM_SCANS:
                self.current_goal_visible = self._pending_visible

        nan = float('nan')
        if self.current_goal_visible and not self._last_visible:
            self.get_logger().debug(
                f'[VISIBILITY] Goal is now VISIBLE | '
                f"angle_diff={d.get('angle_diff_deg', nan):.1f} deg | "
                f"goal_dist={d.get('goal_distance', nan):.2f} m | "
                f"obstacle_dist={d.get('obstacle_distance', nan):.2f} m")
        self._last_visible = self.current_goal_visible

    # ---------------- goal still needed? ----------------
    def _grid_map_from_msg(self, msg):
        return OccupancyGridMap({
            'info': {
                'width': msg.info.width, 'height': msg.info.height,
                'resolution': msg.info.resolution,
                'origin': {'position': {'x': msg.info.origin.position.x,
                                        'y': msg.info.origin.position.y}},
            },
            'data': msg.data,
        })

    def check_goal_still_needed(self, msg):
        """Cancel the current goal once no frontier is left around it (runs on every /map)."""
        if (self.state != State.NAVIGATING
                or self.current_goal is None
                or self.current_goal_handle is None
                or self._manual_cancel_requested):
            return

        # only judge the goal while the robot can actually see it
        if not self.current_goal_visible:
            self._empty_checks = 0
            return

        grid_map = self._grid_map_from_msg(msg)
        gx, gy = self.current_goal
        clusters = self.detector.get_frontier_clusters_in_radius(
            grid_map, gx, gy, self.FRONTIER_CHECK_RADIUS)
        largest = max((len(c) for c in clusters), default=0)

        self.get_logger().debug(
            f'[GOAL CHECK] {len(clusters)} frontier groups within '
            f'{self.FRONTIER_CHECK_RADIUS:.1f} m '
            f'of the goal, largest {largest} cells (frontier = {self.FRONTIER_CHECK_MIN_CELLS}+)',
            throttle_duration_sec=2.0)

        # a frontier is still near the goal: keep driving
        if largest >= self.FRONTIER_CHECK_MIN_CELLS:
            self._empty_checks = 0
            return

        # no frontier near the goal: count it, cancel after enough consecutive checks.
        # Checks are spaced FRONTIER_CHECK_INTERVAL apart (no sleep: the executor must
        # keep running), so SLAM has time to update the map between them.
        now = self.get_clock().now()
        if (self._empty_checks > 0 and (now - self._last_empty_check).nanoseconds
                < self.FRONTIER_CHECK_INTERVAL * 1e9):
            return
        self._last_empty_check = now
        self._empty_checks += 1
        self.get_logger().debug(
            f'[GOAL CHECK] No frontier near the goal '
            f'({largest} < {self.FRONTIER_CHECK_MIN_CELLS} cells): '
            f'{self._empty_checks}/{self.FRONTIER_CHECK_CONFIRMATIONS}')
        if self._empty_checks < self.FRONTIER_CHECK_CONFIRMATIONS:
            return

        self.get_logger().info(
            f'[GOAL CHECK] No frontier left within {self.FRONTIER_CHECK_RADIUS:.1f} m of goal '
            f'({gx:.2f}, {gy:.2f}). Cancelling and selecting the next frontier.')
        self._manual_cancel_requested = True
        self.current_goal_handle.cancel_goal_async().add_done_callback(
            self._on_manual_cancel_response)

    def _on_manual_cancel_response(self, future):
        try:
            response = future.result()
            if response.goals_canceling:
                self.get_logger().debug(
                    '[GOAL CHECK] Nav2 accepted the cancellation.')
            else:
                self.get_logger().warn(
                    '[GOAL CHECK] Nav2 did not accept the cancellation.')
                self._manual_cancel_requested = False
        except Exception as e:
            self.get_logger().error(
                f'[GOAL CHECK] Cancellation request failed: {e}')
            self._manual_cancel_requested = False

    # ---------------- controller params ----------------
    def set_controller_speed(self):
        if not self.param_client.wait_for_services(timeout_sec=5.0):
            self.get_logger().warn(
                'controller_server param services not available; keeping defaults.')
            return

        self.param_client.list_parameters().add_done_callback(self._on_param_list)
        self._set_smoother_speed()

    def _set_smoother_speed(self):
        """
        Give the velocity smoother the same limits as the controller.

        It sits between the controller and /cmd_vel and clamps every command (TB4
        default 0.26 m/s, 1.0 rad/s), so without this a higher controller limit has no
        effect. Arrays are [x, y, theta]; reverse gets the same limit.
        """
        if not self.smoother_param_client.services_are_ready():
            self.get_logger().warn(
                'velocity_smoother param services not available; its limits stay as they are.')
            return
        vx, wz = float(self.MAX_VEL_X), float(self.MAX_VEL_THETA)
        params = [Parameter('max_velocity', Parameter.Type.DOUBLE_ARRAY, [vx, 0.0, wz]),
                  Parameter('min_velocity', Parameter.Type.DOUBLE_ARRAY, [-vx, 0.0, -wz])]

        def _done(fut):
            try:
                results = fut.result().results
            except Exception as e:
                self.get_logger().warn(f'velocity_smoother update failed: {e}')
                return
            for p, r in zip(params, results):
                if not r.successful:
                    self.get_logger().warn(f'Failed to set velocity_smoother {p.name}: {r.reason}')

        self.smoother_param_client.set_parameters(params).add_done_callback(_done)

    def _on_param_list(self, fut):
        try:
            names = set(fut.result().result.names)
        except Exception as e:
            self.get_logger().warn(
                f'Could not list controller_server params: {e}')
            return

        params = []

        def pick(candidates, value, label):
            match = next((n for n in candidates if n in names), None)
            if match:
                params.append(Parameter(match, Parameter.Type.DOUBLE, value))
            else:
                self.get_logger().warn(
                    f'No known {label} parameter found on controller_server.')

        pick(self.LINEAR_VEL_PARAMS, self.MAX_VEL_X, 'linear velocity')
        pick(self.ANGULAR_VEL_PARAMS, self.MAX_VEL_THETA, 'angular velocity')

        for n in names:
            if n.endswith('.xy_goal_tolerance'):
                params.append(
                    Parameter(n, Parameter.Type.DOUBLE, self._goal_tol[0]))
            elif n.endswith('.yaw_goal_tolerance'):
                params.append(
                    Parameter(n, Parameter.Type.DOUBLE, self._goal_tol[1]))

        if not params:
            return
        future = self.param_client.set_parameters(params)

        def _done(fut):
            try:
                for p, r in zip(params, fut.result().results):
                    if not r.successful:
                        self.get_logger().warn(
                            f'Failed to set {p.name}: {r.reason}')
            except Exception as e:
                self.get_logger().warn(f'Parameter update failed: {e}')

        future.add_done_callback(_done)

    # ---------------- frontier selection ----------------
    def is_blacklisted(self, x, y):
        return (any(math.hypot(x - fx, y - fy) < self.BLACKLIST_RADIUS
                    for fx, fy in self.failed_goals)
                or any(math.hypot(x - fx, y - fy) < self.STUCK_BLACKLIST_RADIUS
                       for fx, fy in self.stuck_goals))

    def _costmap_callback(self, msg):
        self.latest_costmap = msg

    def _costmap_blocked(self, grid_map):
        """Return the costmap's blocked cells on the map grid, or None to use /map only."""
        if not self.USE_COSTMAP:
            return None
        cm = self.latest_costmap
        if cm is None:
            self.get_logger().warn(
                f'No {self.COSTMAP_TOPIC} yet - searching on /map only.',
                throttle_duration_sec=30.0)
            return None
        age = (self.get_clock().now() - Time.from_msg(cm.header.stamp)).nanoseconds / 1e9
        if age > self.COSTMAP_MAX_AGE:
            self.get_logger().warn(
                f'{self.COSTMAP_TOPIC} is {age:.1f} s old - searching on /map only.',
                throttle_duration_sec=30.0)
            return None
        cost = np.array(cm.data, dtype=np.int8).reshape((cm.info.height, cm.info.width))
        return costmap_blocked_mask(
            grid_map, cost, cm.info.resolution,
            (cm.info.origin.position.x, cm.info.origin.position.y),
            self.COSTMAP_BLOCKED_COST)

    def map_callback(self, msg):
        self._last_map_msg = msg
        if self.state == State.WAITING_UNDOCK:
            if self.docked:
                self.get_logger().warn(
                    'Robot is docked: undock first (scripts/real_robot_up.sh or press U).',
                    throttle_duration_sec=15.0)
            else:
                self.get_logger().warn(
                    'Waiting for /dock_status before starting. If this does not end, the '
                    'explorer cannot see the robot or simulator: check that this terminal '
                    'and the robot/simulator use the same ROS_DOMAIN_ID and discovery '
                    'setup (ROS_DISCOVERY_SERVER).', throttle_duration_sec=15.0)
            return
        if self.state == State.NAVIGATING:
            self.check_goal_still_needed(msg)
            return
        if self.state == State.CHECKING_PATH:
            self._check_path_timeout()
            return
        if self.state != State.IDLE:      # PAUSED, ASKING, RETURNING_*, DONE
            return

        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except Exception as e:
            self.get_logger().warn(
                f'TF map->base_link not available: {e}', throttle_duration_sec=5.0)
            return

        if self.start_pose is None:
            self.start_pose = (
                tf.transform.translation.x,
                tf.transform.translation.y,
                tf.transform.rotation.z,
                tf.transform.rotation.w,
            )
            self.get_logger().info(
                f'Recorded start position: ({self.start_pose[0]:.3f}, {self.start_pose[1]:.3f})')
        if self.garage_pose is None:      # only once per run: R does not move the garage
            self.garage_pose = self.start_pose
            self.get_logger().info(
                f'[GARAGE] Garage pose recorded at ({self.garage_pose[0]:.3f}, '
                f'{self.garage_pose[1]:.3f}) - G drives back here and docks.')

        pose_dict = {'pose': {'position': {'x': tf.transform.translation.x,
                                           'y': tf.transform.translation.y}}}

        grid_map = self._grid_map_from_msg(msg)
        robot_state = RobotState(pose_dict, grid_map)
        blocked = self._costmap_blocked(grid_map)
        t0 = time.perf_counter()
        frontiers, goals_grid, goals_world, path_costs = self.detector.find_frontiers(
            grid_map, robot_state, blocked)
        search_ms = (time.perf_counter() - t0) * 1000.0
        self.get_logger().debug(
            f'[TIMING] find_frontiers: {search_ms:.1f} ms on a '
            f'{grid_map.width}x{grid_map.height} map, {len(frontiers)} frontiers')

        # find_frontiers returns reachable groups only, so just drop the blacklisted ones
        candidates = [i for i in range(len(frontiers))
                      if not self.is_blacklisted(*goals_world[i])]
        self._last_search = (grid_map, frontiers, goals_world, candidates)
        self.marker_pub.publish(frontier_markers(grid_map, frontiers, goals_world, candidates))
        if not candidates:
            self._exploration_complete(msg, self._no_candidates_reason(grid_map, len(frontiers)))
            return

        # rank by information gain against distance (3:2), not nearest-first
        res = grid_map.resolution
        costs = np.array([path_costs[i] * res for i in candidates])
        gains = frontier_gain(grid_map.grid, [goals_grid[i] for i in candidates],
                              self.GAIN_RADIUS / res) * res * res
        scores = frontier_scores(gains, costs, self.GAIN_WEIGHT)
        order = np.argsort(-scores, kind='stable')
        self._path_queue = [(goals_world[candidates[k]], costs[k], gains[k])
                            for k in order[:self.PATH_CHECK_MAX]]
        self._candidate_count = len(candidates)
        self.get_logger().debug(
            f'{len(candidates)} reachable frontiers (search {search_ms:.0f} ms, '
            f"costmap {'on' if blocked is not None else 'off'}). Top by score: " + ', '.join(
                f'({goals_world[candidates[k]][0]:.1f}, {goals_world[candidates[k]][1]:.1f}) '
                f'gain {gains[k]:.1f} m2 cost {costs[k]:.1f} m score {scores[k]:.2f}'
                for k in order[:3]))
        self._start_path_checks()

    def _no_candidates_reason(self, grid_map, reachable):
        """Explain an empty search: no frontiers at all, all unreachable, or all blacklisted."""
        # every frontier group big enough to count, reachable or not
        labels, n = ndimage.label(frontier_mask(grid_map.grid))
        sizes = np.bincount(labels.ravel())[1:] if n else np.array([])
        total = int((sizes >= self.detector.min_frontier_size).sum())
        if total == 0:
            return 'no frontiers left on the map'
        unreachable = total - reachable
        parts = []
        if unreachable:
            parts.append(f'{unreachable} unreachable (no free path / blocked by the costmap)')
        if reachable:
            parts.append(f'{reachable} blacklisted (failed, skipped with N or visited '
                         f'{self.MAX_REPEAT_GOALS}x)')
        return f'{total} frontiers found, ' + ', '.join(parts)

    def _exploration_complete(self, msg, reason):
        self.get_logger().info(f'[DONE] Exploration finished: {reason}.')
        if msg is not None:
            self.save_exploration_map(msg)
        if self.start_pose is not None:
            sx, sy, qz, qw = self.start_pose
            self.get_logger().info(
                f'Exploration Complete! Returning to start position: ({sx:.3f}, {sy:.3f})')
            self._set_state(State.RETURNING_HOME)
            self.send_nav_goal(sx, sy, qz=qz, qw=qw, kind='home')
        else:
            self.get_logger().info('Exploration Complete: no reachable frontiers left.')
            self._set_state(State.DONE)

    # ---------------- path check (Nav2 planner) ----------------
    def _start_path_checks(self):
        """Ask the planner about the candidates in order; the first with a path is sent."""
        if not self.planner_client.server_is_ready():
            self.get_logger().warn(
                'Nav2 planner (compute_path_to_pose) not available - '
                'sending the best-ranked frontier without a path check.',
                throttle_duration_sec=30.0)
            (x, y), cost_m, gain = self._path_queue[0]
            self._path_queue = []
            self.get_logger().info(
                f'Selected frontier ({x:.2f}, {y:.2f}) unchecked: '
                f'gain {gain:.1f} m2, grid path {cost_m:.2f} m.')
            self._set_state(State.NAVIGATING)
            self.send_nav_goal(x, y, kind='frontier')
            return

        self._check_id += 1
        self._check_rank = 0
        self._set_state(State.CHECKING_PATH)
        self._check_next_candidate(self._check_id)

    def _check_next_candidate(self, check_id):
        if not self._path_queue:
            self._all_candidates_failed()
            return
        cand = self._path_queue.pop(0)
        (x, y), _, _ = cand
        self._check_rank += 1

        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = 'map'
        goal.goal.header.stamp = self.get_clock().now().to_msg()
        goal.goal.pose.position.x = float(x)
        goal.goal.pose.position.y = float(y)
        goal.goal.pose.orientation.w = 1.0
        goal.use_start = False            # plan from the current robot pose

        self._check_started = self.get_clock().now()
        self.planner_client.send_goal_async(goal).add_done_callback(
            lambda f, cid=check_id, c=cand: self._on_check_response(f, cid, c))

    def _check_is_current(self, check_id):
        return check_id == self._check_id and self.state == State.CHECKING_PATH

    def _on_check_response(self, future, check_id, cand):
        if not self._check_is_current(check_id):
            return
        handle = future.result()
        if not handle.accepted:
            self._candidate_failed(cand, 'planner rejected the request')
            return
        handle.get_result_async().add_done_callback(
            lambda f, cid=check_id, c=cand: self._on_check_result(f, cid, c))

    def _on_check_result(self, future, check_id, cand):
        if not self._check_is_current(check_id):
            return
        try:
            wrapped = future.result()
            result = wrapped.result
        except Exception as e:
            self._candidate_failed(cand, f'no result ({e})')
            return
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED or not result.path.poses:
            self._candidate_failed(
                cand, f"no path (error {result.error_code}: {result.error_msg or '-'})")
            return

        (x, y), cost_m, gain = cand
        self.get_logger().info(
            f'Selected frontier #{self._check_rank} of {self._candidate_count} '
            f'({x:.2f}, {y:.2f}): gain {gain:.1f} m2, '
            f'path {path_length(result.path):.2f} m (grid {cost_m:.2f} m).')
        self._unreachable_rounds = 0
        self._path_queue = []
        self._set_state(State.NAVIGATING)
        self.send_nav_goal(x, y, kind='frontier')

    def _candidate_failed(self, cand, reason):
        (x, y), _, _ = cand
        self.get_logger().debug(
            f'[PATH CHECK] Frontier #{self._check_rank} ({x:.2f}, {y:.2f}) skipped: {reason}.')
        self._check_next_candidate(self._check_id)

    def _all_candidates_failed(self):
        self._unreachable_rounds += 1
        self.get_logger().warn(
            f'[PATH CHECK] Nav2 found no path to any checked frontier '
            f'(round {self._unreachable_rounds}/{self.PATH_CHECK_MAX_ROUNDS}).')
        if self._unreachable_rounds < self.PATH_CHECK_MAX_ROUNDS:
            self._set_state(State.IDLE)       # the next /map tries again
            return
        self._unreachable_rounds = 0
        self.get_logger().warn('[PATH CHECK] Treating the remaining frontiers as unreachable.')
        self._exploration_complete(
            self._last_map_msg,
            f'Nav2 found no path to any frontier in {self.PATH_CHECK_MAX_ROUNDS} rounds')

    def _check_path_timeout(self):
        if self._check_started is None:
            return
        elapsed = (self.get_clock().now() - self._check_started).nanoseconds / 1e9
        if elapsed > self.PATH_CHECK_TIMEOUT:
            self.get_logger().warn(
                f'[PATH CHECK] Planner gave no answer for {elapsed:.0f} s - '
                f'selecting again on the next map.')
            self._check_id += 1
            self._path_queue = []
            self._set_state(State.IDLE)

    # ---------------- navigation ----------------
    def send_nav_goal(self, x, y, qz=0.0, qw=1.0, kind='frontier'):
        self._goal_id += 1
        goal_id = self._goal_id
        goal = NavigateToPose.Goal()

        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = float(qz)
        goal.pose.pose.orientation.w = float(qw)

        self.current_goal = (x, y)
        self.current_goal_kind = kind
        self._manual_cancel_requested = False
        self.current_goal_handle = None
        self.current_goal_visible = False
        self._last_visible = False
        self._pending_visible = False
        self._pending_count = 0
        self._empty_checks = 0
        self._last_empty_check = None
        self._nav_recoveries = 0
        self._nav_log_time = 0.0
        self._watchdog.reset()            # a new goal gets a fresh stuck window

        # a frontier goal was just logged as "Selected frontier ...". Separate calls:
        # rclpy refuses one call site logging at two severities.
        if kind == 'frontier':
            self.get_logger().debug(f'Navigating to frontier: ({x:.3f}, {y:.3f})')
        else:
            label = 'start position' if kind == 'home' else 'garage'
            self.get_logger().info(f'Navigating to {label}: ({x:.3f}, {y:.3f})')
        self.marker_pub.publish(goal_markers(x, y, kind))

        self.nav_client.send_goal_async(
            goal,
            feedback_callback=lambda fb, gid=goal_id: self._nav_feedback(fb, gid),
        ).add_done_callback(
            lambda f, gid=goal_id: self.goal_response_callback(f, gid))

    def _nav_feedback(self, feedback_msg, goal_id):
        """Watch for a stuck frontier goal; log progress every NAV_LOG_PERIOD and on recoveries."""
        if goal_id != self._goal_id:
            return
        fb = feedback_msg.feedback

        # Stuck check, on every feedback message (cheap). Only for frontier goals, and not
        # while a cancel is already on its way. Feedback poses are in the map frame.
        if (self.state == State.NAVIGATING and self.current_goal_kind == 'frontier'
                and not self._manual_cancel_requested):
            p = fb.current_pose.pose
            reason = self._watchdog.update(
                time.monotonic(), (p.position.x, p.position.y), fb.number_of_recoveries)
            if reason is not None:
                self._on_stuck(reason)
                return

        # Nav2 sends feedback ~80 times a second: leave right away unless we'll log it
        recovery = fb.number_of_recoveries > self._nav_recoveries
        now = time.monotonic()
        if not recovery and now - self._nav_log_time < self.NAV_LOG_PERIOD:
            return
        self._nav_log_time = now
        elapsed = fb.navigation_time.sec + fb.navigation_time.nanosec / 1e9
        status = (f'{fb.distance_remaining:.2f} m left, {elapsed:.0f} s driving, '
                  f'recoveries {fb.number_of_recoveries}')
        if recovery:
            self._nav_recoveries = fb.number_of_recoveries
            self.get_logger().warn(f'[NAV] Nav2 started a recovery | {status}')
        else:
            self.get_logger().info(f'[NAV] {status}')

    def goal_response_callback(self, future, goal_id):
        handle = future.result()
        if goal_id != self._goal_id:        # goal from before a reset
            if handle.accepted:
                handle.cancel_goal_async()
            return

        if not handle.accepted:
            if self.current_goal_kind in ('home', 'garage'):
                self.get_logger().warn(
                    f'Nav2 rejected the {self.current_goal_kind} goal. Mission complete.')
                self._finish_goal(State.DONE)
            else:
                self.get_logger().warn('Nav2 rejected the goal - blacklisting it.')
                if self.current_goal is not None:
                    self.failed_goals.append(self.current_goal)
                self._finish_goal(State.IDLE)
            return

        self.current_goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f, gid=goal_id: self.get_result_callback(f, gid))

        if self.state == State.PAUSED:
            self._manual_cancel_requested = True
            handle.cancel_goal_async()

    def get_result_callback(self, future, goal_id):
        if goal_id != self._goal_id:
            return
        home = self.current_goal_kind == 'home'
        garage = self.current_goal_kind == 'garage'
        try:
            status = future.result().status
        except Exception as e:
            self.get_logger().error(
                f'Could not retrieve navigation result: {e}')
            self._finish_goal(State.DONE if home or garage else State.IDLE)
            return

        if status == GoalStatus.STATUS_CANCELED and self.state == State.PAUSED:
            self.get_logger().info('Robot stopped. Ready to resume when unpaused.')
            # resume -> IDLE: the next /map re-plans, and heads home again if nothing is
            # left. A garage goal resumes as a garage goal (toggle_pause sends it again).
            self._finish_goal(State.RETURNING_GARAGE if garage else State.IDLE)
        elif garage:
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info('[GARAGE] Reached the garage pose.')
                self._finish_goal(State.RETURNING_GARAGE)
                self._dock()
            else:
                self.get_logger().error(
                    f'[GARAGE] Could not reach the garage (status {status}) - stopping here.')
                self._finish_goal(State.DONE)
        elif home:
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info('Returned to start position! Mission complete.')
            else:
                self.get_logger().warn(
                    f'Return to start ended with status {status}. Mission complete.')
            self._finish_goal(State.DONE)
        else:
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info('Navigation succeeded! Frontier reached.')
                self._register_reached_goal()
            elif status == GoalStatus.STATUS_CANCELED:
                self.get_logger().info('Navigation canceled. Ready to select the next frontier.')
            else:
                self.get_logger().warn(
                    f'Navigation failed (status {status}) - blacklisting goal.')
                if self.current_goal is not None:
                    self.failed_goals.append(self.current_goal)
            self._finish_goal(State.IDLE)

    # ---------------- map image ----------------
    def _record_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except Exception:
            return
        p = (t.transform.translation.x, t.transform.translation.y)
        if not self.trajectory or math.hypot(
                p[0] - self.trajectory[-1][0], p[1] - self.trajectory[-1][1]) > 0.05:
            self.trajectory.append(p)

    def _robot_pose(self):
        """Return the robot pose (x, y, yaw) in the map frame, or None without TF."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except Exception:
            return None
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_from_quaternion(t.transform.rotation))

    def save_map_snapshot(self):
        """Save the latest /map as a PNG on demand (M key), without stopping exploration."""
        if self._last_map_msg is None:
            self.get_logger().warn('[MAP] No /map received yet - nothing to save.')
            return
        self.save_exploration_map(self._last_map_msg, prefix='snapshot')

    def save_exploration_map(self, msg, prefix='explored_map'):
        try:
            robot = self._robot_pose()

            frontier_cells, rejected_cells, candidate_goals = [], [], []
            if self._last_search is not None:
                search_map, frontiers, goals_world, candidates = self._last_search
                candidate_set = set(candidates)
                for i, frontier in enumerate(frontiers):
                    cells = frontier_cells if i in candidate_set else rejected_cells
                    cells.extend(search_map.grid_to_world(cx, cy) for cx, cy in frontier.cells)
                candidate_goals = [goals_world[i] for i in candidates]
            goal = None
            if self.current_goal is not None:
                goal = (*self.current_goal, self.current_goal_kind)

            grid = np.array(msg.data, dtype=np.int8).reshape(
                (msg.info.height, msg.info.width))

            os.makedirs(os.path.expanduser(self.MAP_IMAGE_DIR), exist_ok=True)

            path = os.path.join(
                os.path.expanduser(self.MAP_IMAGE_DIR),
                datetime.now().strftime(f'{prefix}_%Y%m%d_%H%M%S.png'))

            save_map_png(
                path, grid, msg.info.resolution,
                (msg.info.origin.position.x, msg.info.origin.position.y),
                robot=robot,
                start=self.start_pose[:2] if self.start_pose else None,
                trajectory=self.trajectory,
                failed_goals=self.failed_goals + self.stuck_goals,
                frontier_cells=frontier_cells,
                rejected_cells=rejected_cells,
                candidate_goals=candidate_goals,
                goal=goal)
            self.get_logger().info(f'Saved exploration map image: {path}')
        except Exception as e:
            self.get_logger().error(f'Could not save map image: {e}')


def _use_sim_discovery(argv):
    """
    Drop the real robot's discovery server when running against the simulator.

    ~/.bashrc points every terminal at the robot's Fast DDS Discovery Server, but
    sim.launch.py removes it for the simulator. With the two set differently, discovery
    is only partial (Nav2 may be found while /dock_status is not), so a node started with
    use_sim_time:=true uses the same plain discovery as the simulator. This must run
    before rclpy.init(), when the DDS participant reads the environment.
    """
    if not any(a.replace(' ', '').lower() == 'use_sim_time:=true' for a in argv):
        return
    dropped = [v for v in ('ROS_DISCOVERY_SERVER', 'ROS_SUPER_CLIENT') if os.environ.pop(v, None)]
    if dropped:
        print(f'[SIM] use_sim_time:=true - ignoring {", ".join(dropped)} '
              '(the simulator runs without the robot discovery server).', flush=True)


def main(args=None):
    _use_sim_discovery(sys.argv if args is None else args)
    rclpy.init(args=args)
    node = FrontierExplorerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        node.keyboard_thread.join(timeout=1.0)


if __name__ == '__main__':
    main()
