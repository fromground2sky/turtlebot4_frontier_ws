"""Occupancy-grid helpers and wavefront frontier detection (numpy + scipy, no ROS)."""

from collections import deque

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

# 8-connected moves as (dy, dx, cost); the other four directions are the same edges
# reversed, since the graph is undirected.
_STEPS = ((0, 1, 1.0), (1, 0, 1.0), (1, 1, 1.414), (1, -1, 1.414))


def frontier_mask(grid):
    """Return a bool mask of free cells (0) with at least one unknown (-1) 8-neighbour."""
    h, w = grid.shape
    unknown = np.pad(grid == -1, 1)
    near_unknown = np.zeros((h, w), dtype=bool)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx or dy:
                near_unknown |= unknown[1 + dy:1 + dy + h, 1 + dx:1 + dx + w]
    return (grid == 0) & near_unknown


def grid_distances(grid, sx, sy, blocked=None):
    """
    Return Dijkstra path costs (in cells) from (sx, sy) to every cell.

    Moves are 8-connected through free cells (0), costing 1 straight and 1.414 diagonal.
    Cells set in the optional bool mask `blocked` are not entered (e.g. the costmap's
    inscribed zone, where the robot body would touch an obstacle). Unreachable cells are
    inf. The start cell is the source even if the map marks it occupied or unknown (the
    robot is standing there).
    """
    h, w = grid.shape
    nodes = grid == 0
    if blocked is not None:
        nodes &= ~blocked
    nodes[sy, sx] = True
    flat = np.flatnonzero(nodes)
    idx = np.full((h, w), -1, dtype=np.int64)
    idx.flat[flat] = np.arange(flat.size)

    rows, cols, weights = [], [], []
    for dy, dx, cost in _STEPS:
        ya, yb = slice(0, h - dy), slice(dy, h)
        if dx >= 0:
            xa, xb = slice(0, w - dx), slice(dx, w)
        else:
            xa, xb = slice(-dx, w), slice(0, w + dx)
        both = nodes[ya, xa] & nodes[yb, xb]
        rows.append(idx[ya, xa][both])
        cols.append(idx[yb, xb][both])
        weights.append(np.full(rows[-1].size, cost))

    n = flat.size
    graph = coo_matrix(
        (np.concatenate(weights), (np.concatenate(rows), np.concatenate(cols))),
        shape=(n, n)).tocsr()
    d = dijkstra(graph, directed=False, indices=idx[sy, sx])

    dist = np.full((h, w), np.inf)
    dist.flat[flat] = d
    return dist


def costmap_blocked_mask(grid_map, cost_grid, cost_resolution, cost_origin,
                         threshold=99):
    """
    Resample a Nav2 costmap onto the map grid and return where the robot centre can't be.

    cost_grid uses the OccupancyGrid scale Nav2 publishes: 100 = lethal (obstacle),
    99 = inscribed (robot body would touch an obstacle), 1..98 = inflation, 0 = free,
    -1 = unknown. Map cells with cost >= threshold are True. Map cells outside the
    costmap are False, so the search falls back to the map alone there.
    The costmap may have another resolution and origin (TurtleBot 4: 0.06 m vs 0.05 m).
    """
    ch, cw = cost_grid.shape
    cox, coy = cost_origin
    # costmap cell under the centre of every map column / row
    xs = (np.arange(grid_map.width) + 0.5) * grid_map.resolution + grid_map.origin_x
    ys = (np.arange(grid_map.height) + 0.5) * grid_map.resolution + grid_map.origin_y
    cx = np.floor((xs - cox) / cost_resolution).astype(np.int64)
    cy = np.floor((ys - coy) / cost_resolution).astype(np.int64)
    col_ok = np.flatnonzero((cx >= 0) & (cx < cw))
    row_ok = np.flatnonzero((cy >= 0) & (cy < ch))

    blocked = np.zeros((grid_map.height, grid_map.width), dtype=bool)
    if col_ok.size and row_ok.size:
        sub = cost_grid[np.ix_(cy[row_ok], cx[col_ok])] >= threshold
        blocked[np.ix_(row_ok, col_ok)] = sub
    return blocked


def clear_disk(mask, x, y, radius_cells):
    """Return a copy of mask with the disk of radius_cells around (x, y) set to False."""
    h, w = mask.shape
    yy, xx = np.ogrid[0:h, 0:w]
    out = mask.copy()
    out[(xx - x) ** 2 + (yy - y) ** 2 <= radius_cells ** 2] = False
    return out


def frontier_gain(grid, goals_grid, radius_cells):
    """
    Return the information gain of each goal: unknown (-1) cells within radius_cells.

    A plain disk count, walls are ignored (unknown space behind a wall counts too).
    goals_grid is a list of (x, y) cells; the result is an array of cell counts.
    """
    h, w = grid.shape
    r = int(np.ceil(radius_cells))
    yy, xx = np.ogrid[-r:r + 1, -r:r + 1]
    disk = xx * xx + yy * yy <= radius_cells * radius_cells
    unknown = grid == -1
    gains = np.zeros(len(goals_grid))
    for i, (gx, gy) in enumerate(goals_grid):
        y0, y1, x0, x1 = max(gy - r, 0), min(gy + r + 1, h), max(gx - r, 0), min(gx + r + 1, w)
        k = disk[y0 - gy + r:y1 - gy + r, x0 - gx + r:x1 - gx + r]
        gains[i] = np.count_nonzero(unknown[y0:y1, x0:x1] & k)
    return gains


def frontier_scores(gains, costs, gain_weight):
    """
    Return gain_weight * gain - (1 - gain_weight) * cost, both scaled to 0..1 by their max.

    Scaling happens within this set of candidates, so the units of gain and cost don't
    matter. gain_weight 0.6 (3:2) drove 5-11 % less than nearest-first in simulation.
    """
    gains = np.asarray(gains, dtype=float)
    costs = np.asarray(costs, dtype=float)
    g = gains / gains.max() if gains.size and gains.max() > 0 else np.zeros_like(gains)
    c = costs / costs.max() if costs.size and costs.max() > 0 else np.zeros_like(costs)
    return gain_weight * g - (1.0 - gain_weight) * c


class OccupancyGridMap:

    def __init__(self, msg):
        info = msg['info']
        self.width = info['width']
        self.height = info['height']
        self.resolution = info['resolution']
        self.origin_x = info['origin']['position']['x']
        self.origin_y = info['origin']['position']['y']
        self.grid = np.array(msg['data'], dtype=np.int8).reshape(
            (self.height, self.width))

    def is_in_bounds(self, x, y):
        return 0 <= x < self.width and 0 <= y < self.height

    def get_neighbors_4(self, x, y):
        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nx, ny = x + dx, y + dy
            if self.is_in_bounds(nx, ny):
                yield nx, ny

    def grid_to_world(self, x, y):
        # +0.5 -> centre of the cell instead of its corner
        return ((x + 0.5) * self.resolution + self.origin_x,
                (y + 0.5) * self.resolution + self.origin_y)


class RobotState:

    def __init__(self, pose_msg, grid_map):
        self.real_x = pose_msg['pose']['position']['x']
        self.real_y = pose_msg['pose']['position']['y']
        self.grid_x = int(
            (self.real_x - grid_map.origin_x) / grid_map.resolution)
        self.grid_y = int(
            (self.real_y - grid_map.origin_y) / grid_map.resolution)

    def get_grid_start(self):
        return self.grid_x, self.grid_y


class Frontier:

    def __init__(self):
        self.cells = []

    def get_size(self):
        return len(self.cells)


class WavefrontDetector:

    def __init__(self, min_frontier_size=3, start_clearance_m=0.25):
        self.min_frontier_size = min_frontier_size
        # with a blocked mask, this disk around the robot is never blocked, so a robot
        # that drifted into the inscribed zone (next to a wall) can still leave it
        self.start_clearance_m = start_clearance_m

    def find_frontiers(self, grid_map, robot_state, blocked=None):
        """
        Find the reachable frontiers and their goals.

        Returns (frontiers, goals_grid, goals_world, path_costs), ordered by distance
        from the robot. A frontier is a 4-connected group of frontier cells with at least
        min_frontier_size cells that the robot can reach through free cells. Its goal is
        the reachable cell closest to the group mean (ties: the one closest to the robot),
        and its cost is the path cost to that cell (in cells).

        blocked: optional bool mask (map-sized) of cells the robot centre may not enter,
        see costmap_blocked_mask. Frontiers are still detected on the map itself.
        """
        sx, sy = robot_state.get_grid_start()
        if not grid_map.is_in_bounds(sx, sy):
            return [], [], [], []

        grid = grid_map.grid
        if blocked is not None:
            blocked = clear_disk(
                blocked, sx, sy, self.start_clearance_m / grid_map.resolution)
        dist = grid_distances(grid, sx, sy, blocked)
        labels, n_labels = ndimage.label(frontier_mask(grid))  # 4-connected by default
        if n_labels == 0:
            return [], [], [], []

        # group the frontier cells by label
        ys, xs = np.nonzero(labels)
        lab = labels[ys, xs]
        order = np.argsort(lab, kind='stable')
        ys, xs, lab = ys[order], xs[order], lab[order]
        splits = np.cumsum(np.bincount(lab, minlength=n_labels + 1)[1:])[:-1]

        found = []   # (nearest cell distance, Frontier, goal cell)
        for gy, gx in zip(np.split(ys, splits), np.split(xs, splits)):
            if gy.size < self.min_frontier_size:
                continue
            d = dist[gy, gx]
            nearest = d.min()
            if not np.isfinite(nearest):    # the robot cannot reach this group
                continue
            fr = Frontier()
            fr.cells = list(zip(gx.tolist(), gy.tolist()))
            # goal: reachable cell closest to the group mean; ties go to the lowest path
            # cost (with a blocked mask, cells hugging a wall can be unreachable)
            to_mean = (gx - gx.mean()) ** 2 + (gy - gy.mean()) ** 2
            to_mean[~np.isfinite(d)] = np.inf
            tied = np.flatnonzero(to_mean <= to_mean.min() + 1e-9)
            k = tied[np.argmin(d[tied])]
            found.append((nearest, fr, (int(gx[k]), int(gy[k]))))
        found.sort(key=lambda item: item[0])

        frontiers, goals_grid, goals_world, path_costs = [], [], [], []
        for _, fr, (gx, gy) in found:
            frontiers.append(fr)
            goals_grid.append((gx, gy))
            goals_world.append(grid_map.grid_to_world(gx, gy))
            path_costs.append(float(dist[gy, gx]))

        return frontiers, goals_grid, goals_world, path_costs

    def get_frontiers_in_radius(self, grid_map, world_x, world_y, radius_m) -> list:
        """Frontier cells (x, y) inside the circle of radius_m metres around (world_x, world_y)."""
        res = grid_map.resolution
        center_x = int((world_x - grid_map.origin_x) // res)
        center_y = int((world_y - grid_map.origin_y) // res)
        r = int(radius_m / res)

        # bounding box of the circle plus a 1-cell border, so every cell inside
        # the circle still sees all of its 8 neighbours
        x0, x1 = max(center_x - r - 1, 0), min(center_x + r + 2, grid_map.width)
        y0, y1 = max(center_y - r - 1, 0), min(center_y + r + 2, grid_map.height)
        if x0 >= x1 or y0 >= y1:
            return []
        # the 1-cell border makes the mask exact for every cell inside the circle
        frontier = frontier_mask(grid_map.grid[y0:y1, x0:x1])

        yy, xx = np.ogrid[y0:y1, x0:x1]
        frontier &= (xx - center_x) ** 2 + (yy - center_y) ** 2 <= r * r

        ys, xs = np.nonzero(frontier)
        return list(zip((xs + x0).tolist(), (ys + y0).tolist()))

    def get_frontier_clusters_in_radius(self, grid_map, world_x, world_y, radius_m) -> list:
        """Group the frontier cells inside the circle (4-neighbour, like find_frontiers)."""
        cells = set(self.get_frontiers_in_radius(grid_map, world_x, world_y, radius_m))
        clusters = []
        while cells:
            start = cells.pop()
            cluster, queue = [start], deque([start])
            while queue:
                x, y = queue.popleft()
                for nx, ny in grid_map.get_neighbors_4(x, y):
                    if (nx, ny) in cells:
                        cells.remove((nx, ny))
                        cluster.append((nx, ny))
                        queue.append((nx, ny))
            clusters.append(cluster)
        return clusters
