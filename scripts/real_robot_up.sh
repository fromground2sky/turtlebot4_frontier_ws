#!/usr/bin/env bash
# Real TurtleBot 4 exploration experiment, PC side (terminal 1).
#
# Starts everything the explorer needs, in the order that works on the real robot:
#   1. clean Fast DDS state, UDP-only transport
#   2. undock the robot if it is docked (asks first)
#   3. stop the OAK-D camera for this run only (the robot restarts it on the next undock)
#   4. optional: start a bag recording (--record)
#   5. SLAM with config/slam_real.yaml, waits until it is active and the map frame exists
#   6. Nav2 with config/nav2_real.yaml (via robot.launch.py), waits for "Managed nodes are active"
# Then it shows only errors/warnings from SLAM and Nav2 and keeps running until Ctrl+C,
# which stops everything (bag first, so it is closed cleanly).
#
# Usage:
#   scripts/real_robot_up.sh             # SLAM + Nav2
#   scripts/real_robot_up.sh --record    # also record a bag to ~/tb4_bags/
#
# Then:
#   T2: rviz2 -d gazibo_env/turtlebot4_slam_nav.rviz
#   T3: ros2 run frontier_explorer explorer_node      (starts by itself: the robot is already undocked)
# Don't run other ros2 commands while the robot drives (Discovery Server CPU spikes).

WS="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
# robot IP: ROBOT_IP=..., else the host part of ROS_DISCOVERY_SERVER (<ip>:11811 in ~/.bashrc)
ROBOT_IP="${ROBOT_IP:-${ROS_DISCOVERY_SERVER%%:*}}"
[[ -n "$ROBOT_IP" ]] || { echo 'Set ROS_DISCOVERY_SERVER=<robot-ip>:11811 or ROBOT_IP=<robot-ip>.'; exit 1; }
RECORD=false
[[ "${1:-}" == "--record" ]] && RECORD=true

# ROS setup scripts use unset variables, so source them before 'set -u'
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u

export ROS_DISCOVERY_SERVER="${ROS_DISCOVERY_SERVER:-$ROBOT_IP:11811}"
export ROS_SUPER_CLIENT="${ROS_SUPER_CLIENT:-True}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

RUN="run_$(date +%Y%m%d_%H%M%S)"
LOGS="$HOME/tb4_bags/${RUN}_logs"
mkdir -p "$LOGS"
PIDS=()          # process groups started here, stopped in reverse order on exit
VIEWER=""        # log viewer process group (stopped first)

say()  { echo -e "\033[1;36m[real_robot]\033[0m $*"; }
fail() { echo -e "\033[1;31m[real_robot] $*\033[0m"; exit 1; }

cleanup() {
    trap - INT TERM EXIT
    say 'Stopping...'
    [[ -n "$VIEWER" ]] && kill -TERM -- "-$VIEWER" 2>/dev/null
    for ((i = ${#PIDS[@]} - 1; i >= 0; i--)); do
        kill -INT -- "-${PIDS[i]}" 2>/dev/null
        for _ in {1..20}; do kill -0 "${PIDS[i]}" 2>/dev/null || break; sleep 0.5; done
        kill -KILL -- "-${PIDS[i]}" 2>/dev/null
    done
    fastdds shm clean >/dev/null 2>&1
    say "Done. Logs: $LOGS"
    say 'Dock: ros2 action send_goal /dock irobot_create_msgs/action/Dock {}'
}
trap cleanup EXIT
trap 'exit 130' INT TERM

# start "$@" in its own process group, output to a log file. A script's background jobs
# inherit SIGINT as ignored; reset it so ros2 launch / ros2 bag shut down cleanly on SIGINT.
start_bg() {
    local log="$1"; shift
    setsid env --default-signal=INT "$@" >"$log" 2>&1 &
    PIDS+=("$!")
}

# wait_for <seconds> <description> <command...>: retry the command until it succeeds
wait_for() {
    local secs="$1" what="$2"; shift 2
    local end=$((SECONDS + secs))
    until "$@" >/dev/null 2>&1; do
        ((SECONDS >= end)) && fail "Timed out after ${secs} s: $what"
        sleep 1
    done
}

# ---------------- 1. clean start ----------------
say "Workspace: $WS   robot: $ROBOT_IP   logs: $LOGS"
ping -c 1 -W 2 "$ROBOT_IP" >/dev/null || fail "Robot $ROBOT_IP does not answer ping."
fastdds shm clean >/dev/null 2>&1
ros2 daemon stop >/dev/null 2>&1

# ---------------- 2. undock ----------------
say 'Checking dock status...'
docked=""
for _ in {1..3}; do
    # first line that is exactly true/false (skips warnings and the '---' separator)
    docked=$(timeout 15 ros2 topic echo --once /dock_status --field is_docked 2>/dev/null \
        | tr -d '[:space:]-' | tr '[:upper:]' '[:lower:]' | grep -oE '^(true|false)' | head -1)
    [[ -n "$docked" ]] && break
done
[[ -z "$docked" ]] && fail 'No /dock_status from the robot (discovery / robot bringup?).'
say "Docked: $docked"

if [[ "$docked" == "true" ]]; then
    read -r -p "Robot is docked. Undock now? [y/N] " ans
    [[ "$ans" =~ ^[yY]$ ]] || fail 'Not undocking. Undock first, then run this again.'
    timeout 60 ros2 action send_goal /undock irobot_create_msgs/action/Undock '{}' >/dev/null \
        || fail 'Undock failed.'
    # the robot starts the lidar and the camera itself after undocking (power saver)
    say 'Undocked. Waiting for the robot to start the lidar and the camera...'
    sleep 8
fi

say 'Waiting for the lidar (/scan)...'
wait_for 45 'lidar (/scan). The robot stops the lidar while docked (power saver): if it was
             docked, undock it (ros2 action send_goal /undock irobot_create_msgs/action/Undock {})
             and run this again; never start the lidar motor by hand' \
    timeout 10 ros2 topic echo --once /scan --field header.stamp.sec

# ---------------- 3. camera off (this run only) ----------------
say 'Stopping the OAK-D camera (not used by SLAM/Nav2/explorer)...'
if timeout 40 ros2 service call /oakd/stop_camera std_srvs/srv/Trigger 2>/dev/null \
        | grep -q 'success=True'; then
    say 'Camera stopped. It starts again on the next undock or robot reboot.'
else
    say 'WARNING: could not stop the camera, continuing with it on.'
fi

# ---------------- 4. recording ----------------
if $RECORD; then
    start_bg "$LOGS/bag.log" ros2 bag record --include-hidden-topics -o "$HOME/tb4_bags/$RUN" \
        /scan /odom /tf /tf_static /map \
        /global_costmap/costmap /local_costmap/costmap \
        /plan /cmd_vel_nav /cmd_vel_smoothed /cmd_vel \
        /behavior_tree_log /rosout /explorer/markers /hazard_detection \
        /navigate_to_pose/_action/status /follow_path/_action/status \
        /compute_path_to_pose/_action/status
    say "Recording to ~/tb4_bags/$RUN"
fi

# ---------------- 5. SLAM ----------------
say 'Starting SLAM (config/slam_real.yaml)...'
start_bg "$LOGS/slam.log" ros2 launch turtlebot4_navigation slam.launch.py \
    "params:=$WS/src/frontier_explorer/config/slam_real.yaml"
wait_for 60 'slam_toolbox configured' grep -q 'Configuring' "$LOGS/slam.log"
sleep 5
state=$(timeout 15 ros2 lifecycle get /slam_toolbox 2>/dev/null)
if [[ "$state" == inactive* ]]; then
    say 'slam_toolbox did not activate by itself, activating...'
    timeout 20 ros2 lifecycle set /slam_toolbox activate >/dev/null
fi
wait_for 60 'map frame from SLAM' \
    bash -c "timeout 8 ros2 run tf2_ros tf2_echo map base_link 2>&1 | grep -q Translation"
say 'SLAM is running (map frame exists).'

# ---------------- 6. Nav2 ----------------
say 'Starting Nav2 (config/nav2_real.yaml)...'
start_bg "$LOGS/nav2.log" ros2 launch frontier_explorer robot.launch.py rviz:=false
end=$((SECONDS + 150))
until grep -q 'Managed nodes are active' "$LOGS/nav2.log"; do
    grep -q 'Aborting bringup' "$LOGS/nav2.log" && fail "Nav2 bringup aborted, see $LOGS/nav2.log"
    ((SECONDS >= end)) && fail "Nav2 not active after 150 s, see $LOGS/nav2.log"
    sleep 1
done

say '\033[1;32mREADY.\033[0m'
say "  T2: rviz2 -d $WS/gazibo_env/turtlebot4_slam_nav.rviz"
say '  T3: ros2 run frontier_explorer explorer_node   (starts by itself once undocked)'
say 'Showing SLAM/Nav2 errors below. Ctrl+C here stops everything.'

# log viewer in its own process group; 'wait' (unlike a foreground pipeline) lets the
# INT/TERM trap run immediately, and cleanup stops the viewer with the rest
setsid bash -c "tail -n 0 -F '$LOGS/slam.log' '$LOGS/nav2.log' 2>/dev/null \
    | grep --line-buffered -E 'ERROR|Aborting|Failed to make progress|extrapolation|process has died'" &
VIEWER="$!"
wait "$VIEWER"
