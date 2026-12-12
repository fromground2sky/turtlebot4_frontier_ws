"""
RViz markers for the explorer (published on /explorer/markers).

Namespaces, so each layer can be switched on and off in the RViz MarkerArray display:
  frontiers   frontier cells; cyan = candidate, grey = unreachable or blacklisted
  candidates  goal point of each candidate frontier (yellow spheres)
  goal        the goal Nav2 is driving to (magenta = frontier, green = home,
              orange = garage) + label
"""

from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

CANDIDATE = ColorRGBA(r=0.0, g=0.9, b=1.0, a=0.9)
REJECTED = ColorRGBA(r=0.6, g=0.6, b=0.6, a=0.6)
CANDIDATE_GOAL = ColorRGBA(r=1.0, g=0.85, b=0.0, a=0.9)
GOAL_COLORS = {'frontier': ColorRGBA(r=1.0, g=0.0, b=1.0, a=0.9),
               'home': ColorRGBA(r=0.0, g=1.0, b=0.2, a=0.9),
               'garage': ColorRGBA(r=1.0, g=0.5, b=0.0, a=0.9)}
WHITE = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)


def _marker(ns, marker_id, marker_type, frame='map'):
    m = Marker()
    m.header.frame_id = frame       # stamp stays 0: RViz uses the latest transform
    m.ns = ns
    m.id = marker_id
    m.type = marker_type
    m.action = Marker.ADD
    m.pose.orientation.w = 1.0
    return m


def frontier_markers(grid_map, frontiers, goals_world, candidates):
    """Return a MarkerArray with all frontier cells and the candidate goal points."""
    # DELETEALL removes every marker of the display (also an old goal); it is sent
    # only while choosing a new goal, and the new goal markers follow afterwards
    clear = Marker(action=Marker.DELETEALL)

    cells = _marker('frontiers', 0, Marker.POINTS)
    cells.scale.x = cells.scale.y = grid_map.resolution
    goals = _marker('candidates', 0, Marker.SPHERE_LIST)
    goals.scale.x = goals.scale.y = goals.scale.z = 0.15

    candidate_set = set(candidates)
    for i, frontier in enumerate(frontiers):
        color = CANDIDATE if i in candidate_set else REJECTED
        for cx, cy in frontier.cells:
            wx, wy = grid_map.grid_to_world(cx, cy)
            cells.points.append(Point(x=float(wx), y=float(wy), z=0.02))
            cells.colors.append(color)
        if i in candidate_set:
            gx, gy = goals_world[i]
            goals.points.append(Point(x=float(gx), y=float(gy), z=0.05))
            goals.colors.append(CANDIDATE_GOAL)

    return MarkerArray(markers=[clear, cells, goals])


def goal_markers(x, y, kind):
    """Return a MarkerArray with a cylinder and a text label at the current goal."""
    pin = _marker('goal', 0, Marker.CYLINDER)
    pin.pose.position.x, pin.pose.position.y, pin.pose.position.z = float(x), float(y), 0.15
    pin.scale.x = pin.scale.y = 0.25
    pin.scale.z = 0.3
    pin.color = GOAL_COLORS.get(kind, GOAL_COLORS['frontier'])

    label = _marker('goal', 1, Marker.TEXT_VIEW_FACING)
    label.pose.position.x, label.pose.position.y, label.pose.position.z = float(x), float(y), 0.5
    label.scale.z = 0.2
    label.color = WHITE
    label.text = f'{kind} ({x:.2f}, {y:.2f})'
    return MarkerArray(markers=[pin, label])


def clear_goal_markers():
    """Return a MarkerArray that removes the goal markers."""
    markers = []
    for marker_id in (0, 1):
        m = Marker(action=Marker.DELETE)
        m.header.frame_id = 'map'
        m.ns = 'goal'
        m.id = marker_id
        markers.append(m)
    return MarkerArray(markers=markers)
