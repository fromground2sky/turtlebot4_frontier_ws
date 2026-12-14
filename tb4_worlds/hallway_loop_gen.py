"""
Generate hallway_loop.sdf: a square hallway loop with two levels and offices in the core.

    python3 tb4_worlds/hallway_loop_gen.py
    gz sim tb4_worlds/hallway_loop.sdf --gui-config /usr/share/gz/gz-sim8/gui/gui.config
    ros2 launch frontier_explorer sim.launch.py world:=hallway_loop

Top view (y up, x right). The hall is 3 m wide and runs around a 14 x 14 m core.
Sides: A = north, B = east, C = south, D = west. A and B are the upper level (3 steps,
0.45 m), C and D the lower level (z = 0).

                       A (upper)
     +-------------------------------------------+  y = 18.5
     |  T2 ramp/stairs | upper floor ...         |
     |   +-------------+-------------+-------+   |  y = 15.5
     |   | NW (low)    | N (up)  #   | NE (up)/  |
     |  /|             |             |       |   |
     |   +-------------+-------------+-------+   |  y = 10.9
   D |  #| W (low)     |  service    | E (up)|#  | B (upper)
     |   |             |  core       |       |   |
     |   +-------------+-------------+-------+T1 |  y = 6.1
     |   | SW (low)    | S (low)     | SE    |   |
     |   +------#------+------/------+---/---+   |  y = 1.5
     |      START [robot -> dock]  (0, 0)        |
     +-------------------------------------------+  y = -1.5
   x = -10           C (lower)                   x = 10

Start: the robot spawns docked at the origin, facing +x, with the dock 0.157 m in front
of it (the TB4 spawn default x = y = z = yaw = 0). A green outline on the floor marks it.

Offices: 8 rooms around a closed service block. Each office floor is level with the hall
it opens onto. Glass doors: # = closed, / = open (swung into the room). The glass is
invisible to the LiDAR, like real glass: Gazebo's GPU LiDAR sees transparent visuals, so
each pane has a thin slit at scan height (about 0.19 m), while the collision box covers
the whole door. The robot can see through a closed door but bumps into it. The metal
frame posts on both edges are visible to the LiDAR.

Each transition zone (T1, T2) is 6 m long and split lengthwise by a parapet: the lane next
to the core is a 1:13 ramp (wheelchair slope), the outer lane is a dead end with 3 steps.

Floors are real slabs. The ground level is a 0.1 m slab with its top at z = 0, and the
ground plane sits under it at z = -0.1, so no two surfaces share a height (coplanar
surfaces flicker as a grid-like pattern in Gazebo, called z-fighting).
Change the constants below and re-run to regenerate.
"""

import math
from pathlib import Path

OUT = Path(__file__).with_name('hallway_loop.sdf')

HALL_W = 3.0            # hallway width
OUTER = (-10.0, 10.0, -1.5, 18.5)   # inner face of the outer walls: x0, x1, y0, y1
WALL_T = 0.2            # outer and core wall thickness
PART_T = 0.1            # office partition thickness
STEP_H = 0.15           # riser height
STEP_D = 0.30           # tread depth
N_STEPS = 3
UPPER_Z = STEP_H * N_STEPS          # 0.45 m
WALL_H = 3.0 + UPPER_Z  # 3 m clear height on the upper level too
RAMP_RUN = 6.0          # 0.45 / 6.0 = 1:13.3 (about 4.3 degrees)
RAMP_W = 1.5            # ramp lane width (next to the core)
PARAPET_T = 0.1
PARAPET_H = UPPER_Z + 1.0           # 1 m above the upper floor
RAMP_T = 0.3            # ramp slab thickness (the underside goes into the base slab)
BASE_T = 0.1            # ground floor slab thickness (top at z = 0)
SERVICE = 4.8           # side of the closed service block in the middle of the core

DOOR_W = 1.0            # doorway width
DOOR_H = 2.1            # doorway height
FRAME = 0.04            # door frame profile (posts and rails)
GLASS_T = 0.012
LIDAR_Z = 0.19          # TB4 RPLidar height above the floor
LIDAR_SLIT = 0.065      # half height of the LiDAR-transparent band in the glass

START_BOX = (-0.45, 0.6, -0.45, 0.45)   # floor outline around the robot and dock

WALL = '0.85 0.85 0.82 1'
CORE = '0.75 0.78 0.82 1'
FLOOR = '0.96 0.96 0.96 1'
STEP = '0.90 0.55 0.20 1'
RAMP = '0.25 0.45 0.80 1'
PARAPET = '0.30 0.30 0.30 1'
DESK = '0.55 0.38 0.22 1'
METAL = '0.25 0.25 0.28 1'
CHAIR = '0.15 0.20 0.45 1'
SHELF = '0.70 0.70 0.65 1'
GLASS = '0.55 0.75 0.85 1'
START = '0.10 0.70 0.20 1'

X0, X1, Y0, Y1 = OUTER
CX0, CX1, CY0, CY1 = X0 + HALL_W, X1 - HALL_W, Y0 + HALL_W, Y1 - HALL_W   # core

models = {'building': []}
FRICTION = ('<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction>'
            '</surface>')


def box(model, name, center, size, rpy=(0.0, 0.0, 0.0), color=WALL, collide=True,
        visual=True, transparency=0.0, grip=False):
    """Add a static box to a model; grip=True gives the collision floor friction."""
    pose = ' '.join(f'{v:.4f}' for v in (*center, *rpy))
    dims = ' '.join(f'{v:.4f}' for v in size)
    geom = f'<geometry><box><size>{dims}</size></box></geometry>'
    xml = ''
    if collide:
        xml += (f"\n        <collision name='{name}_c'><pose>{pose}</pose>{geom}"
                f"{FRICTION if grip else ''}</collision>")
    if visual:
        xml += (f"\n        <visual name='{name}_v'><pose>{pose}</pose>{geom}"
                f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>'
                f'<transparency>{transparency}</transparency></visual>')
    models.setdefault(model, []).append(xml)


def slab(name, x0, x1, y0, y1, z0, z1, color=WALL, model='building', **kw):
    """Add an axis-aligned box given by its extents."""
    box(model, name, ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
        (x1 - x0, y1 - y0, z1 - z0), color=color, **kw)


def wall(name, x0, x1, y0, y1, doors=(), color=WALL):
    """Add a full-height wall along its long axis; doors are (center, floor_z) pairs."""
    along_x = (x1 - x0) >= (y1 - y0)
    a0, a1 = (x0, x1) if along_x else (y0, y1)

    def piece(tag, b0, b1, z0, z1):
        if b1 - b0 > 1e-6:
            if along_x:
                slab(f'{name}_{tag}', b0, b1, y0, y1, z0, z1, color)
            else:
                slab(f'{name}_{tag}', x0, x1, b0, b1, z0, z1, color)

    start = a0
    for i, (center, floor_z) in enumerate(sorted(doors)):
        g0, g1 = center - DOOR_W / 2, center + DOOR_W / 2
        piece(f'seg{i}', start, g0, 0, WALL_H)
        piece(f'lintel{i}', g0, g1, floor_z + DOOR_H, WALL_H)
        start = g1
    piece('end', start, a1, 0, WALL_H)


# ------------------------------------------------------ floors, outer walls, start mark
slab('floor_base', X0 - WALL_T, X1 + WALL_T, Y0 - WALL_T, Y1 + WALL_T, -BASE_T, 0,
     FLOOR, grip=True)
wall('outer_s', X0 - WALL_T, X1 + WALL_T, Y0 - WALL_T, Y0)
wall('outer_n', X0 - WALL_T, X1 + WALL_T, Y1, Y1 + WALL_T)
wall('outer_w', X0 - WALL_T, X0, Y0, Y1)
wall('outer_e', X1, X1 + WALL_T, Y0, Y1)

sx0, sx1, sy0, sy1 = START_BOX
w = 0.05
for tag, ext in (('s', (sx0, sx1, sy0, sy0 + w)), ('n', (sx0, sx1, sy1 - w, sy1)),
                 ('w', (sx0, sx0 + w, sy0, sy1)), ('e', (sx1 - w, sx1, sy0, sy1))):
    slab(f'start_{tag}', *ext, 0, 0.003, START, model='start_marker', collide=False)

# ------------------------------------------------------------- transitions (ramp + stairs)
theta = math.atan2(UPPER_Z, RAMP_RUN)
ramp_len = math.hypot(RAMP_RUN, UPPER_Z)
s, c = math.sin(theta), math.cos(theta)
stairs_run = STEP_D * N_STEPS

# T1: side B (east), climbing toward +y, starting at the core's south edge
t1_y0, t1_y1 = CY0, CY0 + RAMP_RUN                  # 1.5 .. 7.5
lane_x = CX1 + RAMP_W                                # ramp lane: CX1 .. lane_x
slab('upper_B', CX1, X1, t1_y1, Y1, 0, UPPER_Z, FLOOR, grip=True)
slab('parapet_T1', lane_x, lane_x + PARAPET_T, t1_y0, t1_y1, 0, PARAPET_H, PARAPET)
for i in range(N_STEPS):
    y = t1_y1 - stairs_run + i * STEP_D
    slab(f'step_T1_{i + 1}', lane_x + PARAPET_T, X1, y, y + STEP_D, 0,
         (i + 1) * STEP_H, STEP if i < N_STEPS - 1 else FLOOR, grip=True)
top_mid = (t1_y0 + t1_y1) / 2
box('building', 'ramp_T1',
    ((CX1 + lane_x) / 2, top_mid + RAMP_T / 2 * s, UPPER_Z / 2 - RAMP_T / 2 * c),
    (RAMP_W, ramp_len, RAMP_T), rpy=(theta, 0, 0), color=RAMP, grip=True)

# T2: side A (north), climbing toward +x, starting at the core's west edge
t2_x0, t2_x1 = CX0, CX0 + RAMP_RUN                  # -7 .. -1
lane_y = CY1 + RAMP_W                                # ramp lane: CY1 .. lane_y
slab('upper_A', t2_x1, CX1, CY1, Y1, 0, UPPER_Z, FLOOR, grip=True)
slab('parapet_T2', t2_x0, t2_x1, lane_y, lane_y + PARAPET_T, 0, PARAPET_H, PARAPET)
for i in range(N_STEPS):
    x = t2_x1 - stairs_run + i * STEP_D
    slab(f'step_T2_{i + 1}', x, x + STEP_D, lane_y + PARAPET_T, Y1, 0,
         (i + 1) * STEP_H, STEP if i < N_STEPS - 1 else FLOOR, grip=True)
top_mid = (t2_x0 + t2_x1) / 2
box('building', 'ramp_T2',
    (top_mid + RAMP_T / 2 * s, (CY1 + lane_y) / 2, UPPER_Z / 2 - RAMP_T / 2 * c),
    (ramp_len, RAMP_W, RAMP_T), rpy=(0, -theta, 0), color=RAMP, grip=True)

# -------------------------------------------------------------------------- offices
# The core interior is a 3 x 3 grid; the middle cell is the closed service block.
IX0, IX1, IY0, IY1 = CX0 + WALL_T, CX1 - WALL_T, CY0 + WALL_T, CY1 - WALL_T
mx, my = (CX0 + CX1) / 2, (CY0 + CY1) / 2
GX = (IX0, mx - SERVICE / 2, mx + SERVICE / 2, IX1)
GY = (IY0, my - SERVICE / 2, my + SERVICE / 2, IY1)

# name, grid column, grid row, door side, door center (None = middle), upper, door closed
OFFICES = [
    ('SW', 0, 0, 's', None, False, True),
    ('S', 1, 0, 's', None, False, False),
    ('SE', 2, 0, 's', None, False, False),
    ('W', 0, 1, 'w', None, False, True),
    ('E', 2, 1, 'e', GY[2] - 1.0, True, True),       # B is upper from y = 7.5
    ('NW', 0, 2, 'w', None, False, False),           # A next to it is the T2 ramp
    ('N', 1, 2, 'n', t2_x1 + 1.3, True, True),       # clear of the T2 ramp lane
    ('NE', 2, 2, 'n', None, True, False),
]

# core wall of each door side: mid-plane coordinate and direction into the office
CORE_WALL = {'s': (CY0 + WALL_T / 2, 1), 'n': (CY1 - WALL_T / 2, -1),
             'w': (CX0 + WALL_T / 2, 1), 'e': (CX1 - WALL_T / 2, -1)}
core_doors = {'s': [], 'n': [], 'w': [], 'e': []}


def furnish(name, x0, x1, y0, y1, side, fz):
    """Add two desks with chairs and a shelf, facing the door, as their own model."""
    if side in 'sn':
        width, depth = x1 - x0, y1 - y0
    else:
        width, depth = y1 - y0, x1 - x0
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2

    def put(tag, u, v, su, sv, z0, z1, color):
        # u: across the office, v: depth from the door wall
        if side == 's':
            px, py = cx + u, y0 + v
        elif side == 'n':
            px, py = cx - u, y1 - v
        elif side == 'w':
            px, py = x0 + v, cy - u
        else:
            px, py = x1 - v, cy + u
        sx, sy = (su, sv) if side in 'sn' else (sv, su)
        box(f'office_{name}', tag, (px, py, fz + (z0 + z1) / 2), (sx, sy, z1 - z0),
            color=color)

    desk_v = 0.55 * depth
    for k, u in enumerate((-width / 4, width / 4)):
        put(f'desk{k}_top', u, desk_v, 1.2, 0.6, 0.73, 0.77, DESK)
        for j, (du, dv) in enumerate(((-0.55, -0.25), (0.55, -0.25),
                                      (-0.55, 0.25), (0.55, 0.25))):
            put(f'desk{k}_leg{j}', u + du, desk_v + dv, 0.05, 0.05, 0, 0.73, METAL)
        chair_v = desk_v + 0.65
        put(f'chair{k}_seat', u, chair_v, 0.45, 0.45, 0.43, 0.47, CHAIR)
        put(f'chair{k}_back', u, chair_v + 0.2, 0.45, 0.04, 0.47, 0.92, CHAIR)
        for j, (du, dv) in enumerate(((-0.2, -0.2), (0.2, -0.2), (-0.2, 0.2), (0.2, 0.2))):
            put(f'chair{k}_leg{j}', u + du, chair_v + dv, 0.04, 0.04, 0, 0.43, METAL)
    put('shelf', 0, depth - PART_T / 2 - 0.2, 1.2, 0.4, 0, 1.8, SHELF)


def glass_door(name, side, center, fz, closed):
    """Add a framed glass door in a core doorway, closed or swung 90 deg into the room."""
    wmid, d = CORE_WALL[side]
    gap = 0.005                       # clearance to the wall
    length = DOOR_W - 2 * gap
    hinge_u = center - DOOR_W / 2 + gap

    def part(tag, a0, a1, t, z0, z1, color=METAL, **kw):
        # a: along the panel from the hinge, t: thickness, z: height above the door floor
        if closed:
            u0, u1, v0, v1 = hinge_u + a0, hinge_u + a1, -t / 2, t / 2
        else:
            u0, u1 = hinge_u + (FRAME - t) / 2, hinge_u + (FRAME + t) / 2
            v0, v1 = WALL_T / 2 + gap + a0, WALL_T / 2 + gap + a1
        w0, w1 = sorted((wmid + d * v0, wmid + d * v1))
        if side in 'sn':
            slab(f'{tag}', u0, u1, w0, w1, fz + z0, fz + z1, color, model=f'door_{name}', **kw)
        else:
            slab(f'{tag}', w0, w1, u0, u1, fz + z0, fz + z1, color, model=f'door_{name}', **kw)

    top = DOOR_H - 0.01
    part('panel', 0, length, FRAME, 0, top, visual=False)          # one collision box
    for tag, a0, a1 in (('post_hinge', 0, FRAME), ('post_free', length - FRAME, length)):
        part(tag, a0, a1, FRAME, 0, top, collide=False)
    part('rail_bottom', FRAME, length - FRAME, FRAME, 0, 0.10, collide=False)
    part('rail_top', FRAME, length - FRAME, FRAME, top - FRAME, top, collide=False)
    for tag, z0, z1 in (('glass_low', 0.10, LIDAR_Z - LIDAR_SLIT),
                        ('glass_high', LIDAR_Z + LIDAR_SLIT, top - FRAME)):
        part(tag, FRAME, length - FRAME, GLASS_T, z0, z1, GLASS, collide=False,
             transparency=0.6)


for name, col, row, side, door, upper, closed in OFFICES:
    x0, x1, y0, y1 = GX[col], GX[col + 1], GY[row], GY[row + 1]
    fz = UPPER_Z if upper else 0.0
    if door is None:
        door = (x0 + x1) / 2 if side in 'sn' else (y0 + y1) / 2
    core_doors[side].append((door, fz))
    if upper:
        # raised floor, stretched under the doorway to meet the upper hall floor
        ex0, ex1, ey0, ey1 = x0, x1, y0, y1
        if side == 'n':
            ey1 = CY1
        elif side == 'e':
            ex1 = CX1
        slab(f'floor_{name}', ex0, ex1, ey0, ey1, 0, UPPER_Z, FLOOR, grip=True)
    furnish(name, x0, x1, y0, y1, side, fz)
    glass_door(name, side, door, fz, closed)

# core walls (inside the core, so the hall stays HALL_W wide), with the office doors
wall('core_s', CX0, CX1, CY0, IY0, core_doors['s'], CORE)
wall('core_n', CX0, CX1, IY1, CY1, core_doors['n'], CORE)
wall('core_w', CX0, IX0, IY0, IY1, core_doors['w'], CORE)
wall('core_e', IX1, CX1, IY0, IY1, core_doors['e'], CORE)
# partitions along the grid lines (they also close off the service block)
h = PART_T / 2
for i, gx in enumerate(GX[1:3]):
    wall(f'part_x{i}', gx - h, gx + h, IY0, IY1, color=CORE)
for i, gy in enumerate(GY[1:3]):
    wall(f'part_y{i}', IX0, IX1, gy - h, gy + h, color=CORE)

# --------------------------------------------------------------------------- world file
model_xml = ''.join(f"""
    <model name='{name}'>
      <static>1</static>
      <link name='link'>{''.join(parts)}
      </link>
    </model>""" for name, parts in models.items())

WORLD = f"""<?xml version="1.0"?>
<!-- Generated by hallway_loop_gen.py; edit that script, not this file. -->
<sdf version='1.8'>
  <world name='hallway_loop'>
    <physics name='3ms' type='ignored'>
      <max_step_size>0.003</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <plugin name='gz::sim::systems::Physics' filename='gz-sim-physics-system'/>
    <plugin name='gz::sim::systems::UserCommands' filename='gz-sim-user-commands-system'/>
    <plugin name='gz::sim::systems::SceneBroadcaster' filename='gz-sim-scene-broadcaster-system'/>
    <plugin name='gz::sim::systems::Contact' filename='gz-sim-contact-system'/>

    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type='adiabatic'/>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>0</latitude_deg>
      <longitude_deg>0</longitude_deg>
      <elevation>0</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>
    <scene>
      <ambient>0.5 0.5 0.5 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <shadows>1</shadows>
    </scene>
    <light name='sun' type='directional'>
      <cast_shadows>1</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name='ground_plane'>
      <static>1</static>
      <pose>0 0 {-BASE_T} 0 0 0</pose>
      <link name='link'>
        <collision name='collision'>
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        </collision>
        <visual name='visual'>
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.7 0.7 0.7 1</ambient><diffuse>0.7 0.7 0.7 1</diffuse></material>
        </visual>
      </link>
    </model>{model_xml}
  </world>
</sdf>
"""

if __name__ == '__main__':
    OUT.write_text(WORLD)
    n_closed = sum(o[-1] for o in OFFICES)
    print(f'wrote {OUT} (ramp {math.degrees(theta):.1f} deg, upper level {UPPER_Z:.2f} m, '
          f'{len(OFFICES)} offices, {n_closed} closed glass doors)')
