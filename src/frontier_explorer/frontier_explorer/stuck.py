"""
Stuck-goal helper: progress watchdog (pure Python, no ROS).

Kept out of the node so it can be reused offline.
"""

import math


class ProgressWatchdog:
    """
    Decide whether the robot is stuck on its current goal.

    Stuck means either Nav2 has run too many recoveries for this goal, or the robot has not
    moved `min_move` metres away from an anchor point within `window` seconds. The anchor
    moves to the current position every time the robot gets `min_move` away from it, so
    slow but steady progress never counts as stuck (same idea as Nav2's progress checker).

    Time is whatever clock the caller passes in (the node uses time.monotonic(), wall
    clock). Call reset() for every new goal and after a pause, so paused time never counts.
    """

    def __init__(self, window, min_move, max_recoveries):
        self.window = window
        self.min_move = min_move
        self.max_recoveries = max_recoveries
        self.reset()

    def reset(self):
        """Forget the anchor; the next update() starts a fresh window."""
        self._anchor_time = None
        self._anchor_xy = None

    def update(self, now, xy, recoveries=0):
        """Feed one sample; return None while making progress, else a short reason string."""
        if recoveries >= self.max_recoveries:
            return f'{recoveries} Nav2 recoveries'
        if self._anchor_time is None:
            self._anchor_time, self._anchor_xy = now, xy
            return None
        moved = math.hypot(xy[0] - self._anchor_xy[0], xy[1] - self._anchor_xy[1])
        if moved >= self.min_move:
            self._anchor_time, self._anchor_xy = now, xy
            return None
        elapsed = now - self._anchor_time
        if elapsed >= self.window:
            return f'moved {moved:.2f} m in {elapsed:.0f} s'
        return None
