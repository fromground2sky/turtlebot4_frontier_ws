"""
Frontier explorer sandbox: draw an occupancy grid and watch the explorer decide.

It runs the ROS node's own algorithm (src/frontier_explorer/frontier_explorer/wave_front.py,
imported, not copied) on the map you draw, live after every edit:
  - costmap   occupied cells grown by the robot radius are blocked (Nav2 cost >= 99)
  - frontiers cyan = candidate (only reachable groups are found)
  - ranking   score = w * gain/max - (1 - w) * cost/max, numbers = rank by score
  - goals     magenta ring = chosen goal, green ring = what nearest-first would choose
  - goal check is a frontier of 10+ cells left within 1 m of the goal? KEEP / CANCEL
              (pin the goal with P, then reveal the area around it and watch it flip)

Mouse: left = paint, right drag = pan, wheel = zoom.
Keys:  1-5 brush size, [ ] gain weight -/+ 0.1, C costmap on/off, P pin goal, ESC quit.
"""

import json
import logging
import math
from pathlib import Path
import sys

import map_storage
import maze_world
import numpy as np
import pygame
from scipy import ndimage

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'frontier_explorer'))
from frontier_explorer.wave_front import (  # noqa: E402  (path set up above)
    frontier_gain, frontier_scores, OccupancyGridMap, RobotState, WavefrontDetector)

logging.basicConfig(level=logging.INFO, format='%(asctime)s [%(levelname)s] %(message)s',
                    datefmt='%H:%M:%S')
logger = logging.getLogger('sandbox')

# --- explorer settings: the same values as FrontierExplorerNode ---
RESOLUTION = 0.05          # m per cell (slam_toolbox on the TB4)
ROBOT_RADIUS = 0.19        # m, inscribed radius = the costmap's cost >= 99 zone
MIN_FRONTIER_CELLS = 10    # FRONTIER_CHECK_MIN_CELLS
START_CLEARANCE = 0.25     # m, START_CLEARANCE
GAIN_RADIUS = 2.5          # m, GAIN_RADIUS
GAIN_WEIGHT = 0.6          # GAIN_WEIGHT (gain 3 : distance 2)
CHECK_RADIUS = 1.0         # m, FRONTIER_CHECK_RADIUS
PATH_CHECK_MAX = 10        # candidates the node would ask the Nav2 planner about

UNKNOWN, FREE, OCCUPIED, ROBOT_TOOL = -1, 0, 100, 3

# --- colours ---
BG, SIDEBAR_BG, LINE = (30, 30, 30), (45, 45, 45), (70, 70, 70)
C_UNKNOWN, C_FREE, C_OCC = (125, 125, 135), (255, 255, 255), (0, 0, 0)
C_BLOCKED = (255, 210, 210)          # free, but inside the inflated zone
C_CAND, C_UNREACH = (0, 220, 255), (255, 160, 60)
C_GOAL, C_BEST, C_NEAREST = (255, 215, 0), (255, 0, 255), (0, 200, 60)
C_ROBOT, C_SELECT, C_TEXT = (230, 40, 40), (0, 180, 255), (225, 225, 225)
C_KEEP, C_CANCEL, C_DIM = (90, 230, 90), (255, 90, 90), (140, 140, 140)

WIDTH, HEIGHT, SIDEBAR_W = 1280, 820, 340
MIN_CELL, MAX_CELL = 2, 60


# ---------------- explorer step (same calls as map_callback in the node) ----------------
def disk(radius_cells):
    n = int(math.ceil(radius_cells))
    yy, xx = np.ogrid[-n:n + 1, -n:n + 1]
    return xx * xx + yy * yy <= radius_cells * radius_cells


def analyse(grid, robot, use_costmap, gain_weight, pinned, origin=(0.0, 0.0)):
    """Run the node's frontier selection on the editor grid (editor row 0 = top)."""
    h, w = grid.shape
    ros = np.flipud(grid)                        # ROS grid: row 0 = bottom
    gm = OccupancyGridMap({
        'info': {'width': w, 'height': h, 'resolution': RESOLUTION,
                 'origin': {'position': {'x': origin[0], 'y': origin[1]}}},
        'data': ros.ravel()})
    col, row = robot
    rx = origin[0] + (col + 0.5) * RESOLUTION
    ry = origin[1] + (h - 1 - row + 0.5) * RESOLUTION
    rs = RobotState({'pose': {'position': {'x': rx, 'y': ry}}}, gm)

    blocked = None
    if use_costmap:
        blocked = ndimage.binary_dilation(ros == OCCUPIED, structure=disk(ROBOT_RADIUS / RESOLUTION))

    det = WavefrontDetector(min_frontier_size=MIN_FRONTIER_CELLS,
                            start_clearance_m=START_CLEARANCE)
    frontiers, goals_grid, goals_world, costs = det.find_frontiers(gm, rs, blocked)
    cand = [i for i in range(len(frontiers)) if math.isfinite(costs[i])]
    res = {'blocked': blocked, 'frontiers': frontiers, 'cand': set(cand),
           'rows': [], 'best': None, 'nearest': None, 'check': None}

    if cand:
        cost_m = np.array([costs[i] * RESOLUTION for i in cand])
        gain = frontier_gain(gm.grid, [goals_grid[i] for i in cand],
                             GAIN_RADIUS / RESOLUTION) * RESOLUTION ** 2
        score = frontier_scores(gain, cost_m, gain_weight)
        order = np.argsort(-score, kind='stable')
        res['rows'] = [{'world': goals_world[cand[k]], 'cost': cost_m[k], 'gain': gain[k],
                        'score': score[k], 'size': frontiers[cand[k]].get_size()}
                       for k in order]
        res['best'] = res['rows'][0]
        res['nearest'] = min(res['rows'], key=lambda r: r['cost'])

    # goal check, as while driving: largest frontier cluster within CHECK_RADIUS of the goal
    goal = pinned or (res['best']['world'] if res['best'] else None)
    if goal is not None:
        clusters = det.get_frontier_clusters_in_radius(gm, goal[0], goal[1], CHECK_RADIUS)
        largest = max((len(c) for c in clusters), default=0)
        res['check'] = {'goal': goal, 'largest': largest,
                        'keep': largest >= MIN_FRONTIER_CELLS}
    return res


def grid_rgb(grid, res):
    """Map colours plus the costmap and frontier overlays, as an (h, w, 3) image."""
    h = grid.shape[0]
    rgb = np.empty(grid.shape + (3,), np.uint8)
    rgb[:] = C_UNKNOWN
    rgb[grid == FREE] = C_FREE
    rgb[grid == OCCUPIED] = C_OCC
    if res is None:
        return rgb
    if res['blocked'] is not None:
        rgb[np.flipud(res['blocked']) & (grid == FREE)] = C_BLOCKED
    for i, f in enumerate(res['frontiers']):
        xs, ys = np.array(f.cells).T
        rgb[h - 1 - ys, xs] = C_CAND if i in res['cand'] else C_UNREACH
    return rgb


# ---------------- small pygame dialogs ----------------
def prompt_text(screen, title, prompt, default='', numbers_only=False):
    background = screen.copy()
    font, title_font = pygame.font.SysFont(None, 28), pygame.font.SysFont(None, 36)
    clock = pygame.time.Clock()
    box = pygame.Rect(0, 0, 450, 200)
    box.center = screen.get_rect().center
    text = default
    while True:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                sys.exit()
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_RETURN:
                    return text.strip()
                if event.key == pygame.K_ESCAPE:
                    return None
                if event.key == pygame.K_BACKSPACE:
                    text = text[:-1]
                elif event.unicode.isprintable() and (not numbers_only or event.unicode.isdigit()):
                    text += event.unicode
        screen.blit(background, (0, 0))
        pygame.draw.rect(screen, (50, 50, 50), box, border_radius=8)
        pygame.draw.rect(screen, (150, 150, 150), box, width=2, border_radius=8)
        screen.blit(title_font.render(title, True, C_TEXT), (box.x + 20, box.y + 20))
        screen.blit(font.render(prompt, True, (200, 200, 200)), (box.x + 20, box.y + 70))
        field = pygame.Rect(box.x + 20, box.y + 110, box.w - 40, 40)
        pygame.draw.rect(screen, (30, 30, 30), field, border_radius=4)
        pygame.draw.rect(screen, C_SELECT, field, width=2, border_radius=4)
        cursor = '_' if pygame.time.get_ticks() // 500 % 2 == 0 else ''
        screen.blit(font.render(text + cursor, True, C_TEXT), (field.x + 10, field.y + 10))
        screen.blit(font.render('ENTER = ok, ESC = cancel', True, C_DIM), (box.x + 20, box.y + 165))
        pygame.display.flip()
        clock.tick(60)


def prompt_list(screen, title, options):
    """Return the 'value' of the clicked option, or None."""
    if not options:
        return None
    background = screen.copy()
    font, title_font = pygame.font.SysFont(None, 26), pygame.font.SysFont(None, 36)
    clock = pygame.time.Clock()
    box = pygame.Rect(0, 0, 500, 500)
    box.center = screen.get_rect().center
    area = pygame.Rect(box.x + 20, box.y + 70, box.w - 40, box.h - 90)
    scroll, item_h = 0, 40
    while True:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                sys.exit()
            if event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                return None
            if event.type == pygame.MOUSEBUTTONDOWN:
                if event.button == 1:
                    if area.collidepoint(event.pos):
                        idx = int((event.pos[1] - area.y - scroll) // item_h)
                        if 0 <= idx < len(options):
                            return options[idx]['value']
                    elif not box.collidepoint(event.pos):
                        return None
                elif event.button == 4:
                    scroll = min(0, scroll + 30)
                elif event.button == 5:
                    scroll = max(min(0, area.h - len(options) * item_h), scroll - 30)
        screen.blit(background, (0, 0))
        pygame.draw.rect(screen, (50, 50, 50), box, border_radius=8)
        pygame.draw.rect(screen, (150, 150, 150), box, width=2, border_radius=8)
        screen.blit(title_font.render(title, True, C_TEXT), (box.x + 20, box.y + 20))
        screen.set_clip(area)
        for i, opt in enumerate(options):
            item = pygame.Rect(area.x, area.y + scroll + i * item_h, area.w, item_h)
            if item.collidepoint(pygame.mouse.get_pos()):
                pygame.draw.rect(screen, (80, 80, 80), item)
            screen.blit(font.render(opt['display'], True, C_TEXT), (item.x + 10, item.y + 11))
        screen.set_clip(None)
        pygame.display.flip()
        clock.tick(60)


# ---------------- application ----------------
class Sandbox:

    def __init__(self):
        map_storage.initialize_database()
        pygame.init()
        self.screen = pygame.display.set_mode((WIDTH, HEIGHT))
        pygame.display.set_caption('Frontier explorer sandbox')
        self.font = pygame.font.SysFont(None, 24)
        self.small = pygame.font.SysFont(None, 20)
        self.mono = pygame.font.SysFont('monospace', 14)
        self.view_w = WIDTH - SIDEBAR_W

        self.load_maze()
        self.tool = FREE
        self.brush = 3
        self.use_costmap = True
        self.gain_weight = GAIN_WEIGHT
        self.pinned = None
        self.res = None
        self.dirty = True
        self.painting = self.panning = False
        self.buttons = {}

    # --- map ---
    def load_maze(self):
        """Open the TB4 'maze' world (20 x 20 m), half explored by a simulated LiDAR."""
        grid, robot = maze_world.demo_grid(RESOLUTION, UNKNOWN, FREE, OCCUPIED)
        self.new_map(grid.shape[1], grid.shape[0], 'maze (TB4 world)')
        self.grid, self.robot, self.origin = grid, robot, maze_world.ORIGIN
        rows, cols = np.nonzero(grid != UNKNOWN)  # zoom in on the explored part, centred
        self.cell = 3
        self.off = [self.view_w // 2 - (cols.min() + cols.max()) // 2 * self.cell,
                    HEIGHT // 2 - (rows.min() + rows.max()) // 2 * self.cell]

    def new_map(self, cols, rows, name=None):
        self.grid = np.full((rows, cols), UNKNOWN, np.int8)
        self.robot = (cols // 2, rows // 2)
        r = int(1.0 / RESOLUTION)               # a 2 m free patch around the robot
        c, w = self.robot
        self.grid[max(w - r, 0):w + r, max(c - r, 0):c + r] = FREE
        self.name = name
        self.origin = (0.0, 0.0)
        self.cell = max(MIN_CELL, min(MAX_CELL, min(self.view_w // cols, HEIGHT // rows)))
        self.off = [10, 10]
        self.pinned = None
        self.dirty = True

    def to_cell(self, pos):
        return (pos[0] - self.off[0]) // self.cell, (pos[1] - self.off[1]) // self.cell

    def world_to_screen(self, wx, wy):
        h = self.grid.shape[0]
        return (self.off[0] + (wx - self.origin[0]) / RESOLUTION * self.cell,
                self.off[1] + (h - (wy - self.origin[1]) / RESOLUTION) * self.cell)

    def paint(self, pos):
        col, row = self.to_cell(pos)
        rows, cols = self.grid.shape
        if not (0 <= col < cols and 0 <= row < rows):
            return
        if self.tool == ROBOT_TOOL:
            if (col, row) != self.robot:
                self.robot = (col, row)
                self.dirty = True
            return
        r0, c0 = row - self.brush // 2, col - self.brush // 2
        patch = self.grid[max(r0, 0):r0 + self.brush, max(c0, 0):c0 + self.brush]
        if (patch != self.tool).any():
            patch[:] = self.tool
            self.dirty = True

    # --- actions ---
    def action(self, key):
        if key in (UNKNOWN, FREE, OCCUPIED, ROBOT_TOOL):
            self.tool = key
        elif key == 'new':
            cols = prompt_text(self.screen, 'New map', f'Columns ({RESOLUTION} m each):', '400', True)
            rows = cols and prompt_text(self.screen, 'New map', 'Rows:', '400', True)
            if rows:
                self.new_map(int(cols), int(rows))
        elif key == 'maze':
            self.load_maze()
        elif key == 'save':
            name = prompt_text(self.screen, 'Save map', 'Map name:', self.name or '')
            if name:
                map_storage.save_map(name, self.grid.tolist(), *self.robot)
                self.name = name
        elif key == 'load':
            opts = [{'display': f"{m['name']} ({m['cols']}x{m['rows']})", 'value': m}
                    for m in map_storage.list_maps()]
            rec = prompt_list(self.screen, 'Load map', opts)
            if rec:
                grid = np.array(json.loads(rec['grid_json']), np.int8)
                self.new_map(grid.shape[1], grid.shape[0], rec['name'])
                self.grid = grid
                self.robot = (rec['robot_x'], rec['robot_y'])
        elif key == 'delete':
            opts = [{'display': f"{m['name']} ({m['cols']}x{m['rows']})", 'value': m['name']}
                    for m in map_storage.list_maps()]
            name = prompt_list(self.screen, 'Delete map', opts)
            if name:
                map_storage.delete_map(name)
                self.name = None if name == self.name else self.name
        elif key == 'costmap':
            self.use_costmap = not self.use_costmap
            self.dirty = True
        elif key == 'pin':
            if self.pinned:
                self.pinned = None
            elif self.res and self.res['best']:
                self.pinned = self.res['best']['world']
            self.dirty = True

    def handle(self, event):
        if event.type == pygame.QUIT:
            return False
        if event.type == pygame.KEYDOWN:
            k = event.key
            if k == pygame.K_ESCAPE:
                return False
            if pygame.K_1 <= k <= pygame.K_5:
                self.brush = (1, 3, 5, 9, 15)[k - pygame.K_1]
            elif k in (pygame.K_LEFTBRACKET, pygame.K_RIGHTBRACKET):
                step = 0.1 if k == pygame.K_RIGHTBRACKET else -0.1
                self.gain_weight = round(min(1.0, max(0.0, self.gain_weight + step)), 1)
                self.dirty = True
            elif k == pygame.K_c:
                self.action('costmap')
            elif k == pygame.K_p:
                self.action('pin')
            elif k in (pygame.K_UP, pygame.K_DOWN, pygame.K_LEFT, pygame.K_RIGHT):
                dx = {pygame.K_LEFT: 40, pygame.K_RIGHT: -40}.get(k, 0)
                dy = {pygame.K_UP: 40, pygame.K_DOWN: -40}.get(k, 0)
                self.off[0] += dx
                self.off[1] += dy
        elif event.type == pygame.MOUSEBUTTONDOWN:
            if event.button == 1:
                hit = next((k for k, r in self.buttons.items() if r.collidepoint(event.pos)), None)
                if hit is not None:
                    self.action(hit)
                elif event.pos[0] < self.view_w:
                    self.painting = True
                    self.paint(event.pos)
            elif event.button == 3 and event.pos[0] < self.view_w:
                self.panning = True
            elif event.button in (4, 5) and event.pos[0] < self.view_w:
                old = self.cell
                self.cell = (min(MAX_CELL, old + max(1, old // 5)) if event.button == 4
                             else max(MIN_CELL, old - max(1, old // 5)))
                mx, my = event.pos
                self.off[0] = mx - (mx - self.off[0]) * self.cell // old
                self.off[1] = my - (my - self.off[1]) * self.cell // old
        elif event.type == pygame.MOUSEBUTTONUP:
            if event.button == 1:
                self.painting = False
            elif event.button == 3:
                self.panning = False
        elif event.type == pygame.MOUSEMOTION:
            if self.painting:
                self.paint(event.pos)
            elif self.panning:
                self.off[0] += event.rel[0]
                self.off[1] += event.rel[1]
        return True

    # --- drawing ---
    def draw_map(self):
        rows, cols = self.grid.shape
        cs, (ox, oy) = self.cell, self.off
        c0, r0 = max(0, -ox // cs), max(0, -oy // cs)
        c1, r1 = min(cols, (self.view_w - ox) // cs + 1), min(rows, (HEIGHT - oy) // cs + 1)
        if c1 > c0 and r1 > r0:
            rgb = grid_rgb(self.grid, self.res)[r0:r1, c0:c1]
            surf = pygame.surfarray.make_surface(np.ascontiguousarray(rgb.swapaxes(0, 1)))
            surf = pygame.transform.scale(surf, ((c1 - c0) * cs, (r1 - r0) * cs))
            self.screen.blit(surf, (ox + c0 * cs, oy + r0 * cs))
            if cs >= 12:
                for c in range(c0, c1 + 1):
                    x = ox + c * cs
                    pygame.draw.line(self.screen, (200, 200, 200), (x, oy + r0 * cs), (x, oy + r1 * cs))
                for r in range(r0, r1 + 1):
                    y = oy + r * cs
                    pygame.draw.line(self.screen, (200, 200, 200), (ox + c0 * cs, y), (ox + c1 * cs, y))

        res = self.res
        px_per_m = cs / RESOLUTION
        if res:
            for rank, row in reversed(list(enumerate(res['rows'], 1))):
                x, y = self.world_to_screen(*row['world'])
                r = max(4, cs * 0.6)
                pygame.draw.circle(self.screen, C_GOAL if rank <= PATH_CHECK_MAX else C_DIM,
                                   (x, y), r)
                pygame.draw.circle(self.screen, (0, 0, 0), (x, y), r, 1)
                if r >= 6 or rank <= 3:
                    label = self.small.render(str(rank), True, (0, 0, 0))
                    self.screen.blit(label, label.get_rect(center=(x, y)))
            if res['nearest'] and res['nearest'] is not res['best']:
                x, y = self.world_to_screen(*res['nearest']['world'])
                pygame.draw.circle(self.screen, C_NEAREST, (x, y), max(9, cs * 1.2), 3)
            if res['best']:
                x, y = self.world_to_screen(*res['best']['world'])
                pygame.draw.circle(self.screen, C_BEST, (x, y), max(11, cs * 1.5), 3)
                pygame.draw.circle(self.screen, C_BEST, (x, y), GAIN_RADIUS * px_per_m, 1)
                self.circle_label(f'gain area {GAIN_RADIUS} m', x, y, GAIN_RADIUS * px_per_m, C_BEST)
            if res['check']:
                x, y = self.world_to_screen(*res['check']['goal'])
                color = C_KEEP if res['check']['keep'] else C_CANCEL
                pygame.draw.circle(self.screen, color, (x, y), CHECK_RADIUS * px_per_m, 2)
                self.circle_label(f'goal check {CHECK_RADIUS} m', x, y, CHECK_RADIUS * px_per_m, color)
                if self.pinned:
                    pygame.draw.line(self.screen, color, (x - 8, y - 8), (x + 8, y + 8), 3)
                    pygame.draw.line(self.screen, color, (x - 8, y + 8), (x + 8, y - 8), 3)

        col, row = self.robot
        center = (self.off[0] + (col + 0.5) * cs, self.off[1] + (row + 0.5) * cs)
        pygame.draw.circle(self.screen, C_ROBOT, center, max(4, ROBOT_RADIUS * px_per_m))
        pygame.draw.circle(self.screen, (0, 0, 0), center, max(4, ROBOT_RADIUS * px_per_m), 1)

    def circle_label(self, s, x, y, radius, color):
        """Write s just above the top of a circle, on a dark box so it reads on any cell."""
        surf = self.small.render(s, True, color)
        rect = surf.get_rect(midbottom=(x, y - radius - 2))
        pygame.draw.rect(self.screen, (20, 20, 20), rect.inflate(6, 2))
        self.screen.blit(surf, rect)

    def button(self, key, rect, label, color=(60, 60, 60), text_color=(240, 240, 240),
               selected=False):
        self.buttons[key] = rect
        hover = rect.collidepoint(pygame.mouse.get_pos())
        pygame.draw.rect(self.screen, tuple(min(255, c + 20) for c in color) if hover else color,
                         rect, border_radius=4)
        pygame.draw.rect(self.screen, C_SELECT if selected else (100, 100, 100), rect,
                         width=3 if selected else 1, border_radius=4)
        surf = self.small.render(label, True, text_color)
        self.screen.blit(surf, surf.get_rect(center=rect.center))

    def text(self, s, x, y, color=C_TEXT, font=None):
        self.screen.blit((font or self.small).render(s, True, color), (x, y))

    def draw_sidebar(self):
        sx = self.view_w
        pygame.draw.rect(self.screen, SIDEBAR_BG, (sx, 0, SIDEBAR_W, HEIGHT))
        pygame.draw.line(self.screen, LINE, (sx, 0), (sx, HEIGHT), 2)
        self.buttons.clear()
        x, y, bw = sx + 15, 12, (SIDEBAR_W - 40) // 2

        self.text('PAINT', x, y, font=self.font)
        y += 24
        tools = [(UNKNOWN, 'Unknown', C_UNKNOWN, (20, 20, 20)),
                 (FREE, 'Free', C_FREE, (20, 20, 20)),
                 (OCCUPIED, 'Occupied', C_OCC, (230, 230, 230)),
                 (ROBOT_TOOL, 'Move robot', C_ROBOT, (240, 240, 240))]
        for i, (key, label, color, tc) in enumerate(tools):
            rect = pygame.Rect(x + (i % 2) * (bw + 10), y + (i // 2) * 32, bw, 26)
            self.button(key, rect, label, color, tc, self.tool == key)
        y += 70

        self.text('MAP', x, y, font=self.font)
        y += 24
        acts = [('maze', 'Maze world'), ('new', 'New empty'), ('save', 'Save'), ('load', 'Load'), ('delete', 'Delete'),
                ('costmap', f"Costmap: {'ON' if self.use_costmap else 'OFF'}  (C)"),
                ('pin', f"{'Unpin' if self.pinned else 'Pin'} goal  (P)")]
        for i, (key, label) in enumerate(acts):
            rect = pygame.Rect(x + (i % 2) * (bw + 10), y + (i // 2) * 32, bw, 26)
            self.button(key, rect, label)
        y += 136
        pygame.draw.line(self.screen, LINE, (x, y), (sx + SIDEBAR_W - 15, y))
        y += 10

        rows, cols = self.grid.shape
        w = self.gain_weight
        lines = [
            (f"Map: {self.name or 'unsaved'}   {cols}x{rows} cells "
             f"({cols * RESOLUTION:.1f} x {rows * RESOLUTION:.1f} m)", C_TEXT),
            (f'Brush {self.brush} cells (1-5)   gain weight {w:.1f} '
             f'= {w * 10:.0f}:{(1 - w) * 10:.0f} ([ ])', C_TEXT),
        ]
        res = self.res
        if res:
            n_all, n_cand = len(res['frontiers']), len(res['cand'])
            lines.append((f'Frontiers: {n_all} found, {n_cand} reachable '
                          f'(>= {MIN_FRONTIER_CELLS} cells)', C_TEXT))
            if res['best']:
                b, n = res['best'], res['nearest']
                lines.append((f"Chosen #1: ({b['world'][0]:.2f}, {b['world'][1]:.2f}) "
                              f"gain {b['gain']:.1f} m2, {b['cost']:.2f} m", C_BEST))
                same = n is b
                lines.append(('Nearest-first: same goal' if same else
                              f"Nearest-first: #{res['rows'].index(n) + 1} "
                              f"({n['world'][0]:.2f}, {n['world'][1]:.2f}), {n['cost']:.2f} m",
                              C_NEAREST))
            else:
                lines.append(('No reachable frontier: exploration complete', C_CANCEL))
            if res['check']:
                c = res['check']
                who = 'pinned goal' if self.pinned else 'chosen goal'
                verdict = 'KEEP driving' if c['keep'] else 'CANCEL goal'
                lines.append((f"Goal check ({who}, {CHECK_RADIUS:.1f} m): largest cluster "
                              f"{c['largest']} cells -> {verdict}",
                              C_KEEP if c['keep'] else C_CANCEL))
        for s, color in lines:
            for part in wrap(s, self.small, SIDEBAR_W - 30):
                self.text(part, x, y, color)
                y += 19
        y += 6

        if res and res['rows']:
            pygame.draw.line(self.screen, LINE, (x, y), (sx + SIDEBAR_W - 15, y))
            y += 8
            self.text(' #   score  gain m2  cost m  cells', x, y, C_DIM, self.mono)
            y += 18
            for rank, row in enumerate(res['rows'], 1):
                if y > HEIGHT - 40:
                    self.text(f" ... {len(res['rows']) - rank + 1} more", x, y, C_DIM, self.mono)
                    break
                color = C_BEST if rank == 1 else (C_NEAREST if row is res['nearest'] else
                                                  (C_TEXT if rank <= PATH_CHECK_MAX else C_DIM))
                self.text(f"{rank:2d}  {row['score']:6.2f}  {row['gain']:6.1f}  "
                          f"{row['cost']:6.2f}  {row['size']:5d}", x, y, color, self.mono)
                y += 17
        self.text('left paint | right drag pan | wheel zoom', x, HEIGHT - 22, C_DIM)

    def run(self):
        clock = pygame.time.Clock()
        while True:
            for event in pygame.event.get():
                if not self.handle(event):
                    pygame.quit()
                    return
            if self.dirty:
                self.res = analyse(self.grid, self.robot, self.use_costmap,
                                   self.gain_weight, self.pinned, self.origin)
                self.dirty = False
            self.screen.fill(BG)
            self.screen.set_clip(pygame.Rect(0, 0, self.view_w, HEIGHT))
            self.draw_map()
            self.screen.set_clip(None)
            self.draw_sidebar()
            pygame.display.flip()
            clock.tick(60)


def wrap(text, font, width):
    """Split text into lines that fit width pixels."""
    words, lines, line = text.split(' '), [], ''
    for word in words:
        trial = f'{line} {word}'.strip()
        if font.size(trial)[0] <= width or not line:
            line = trial
        else:
            lines.append(line)
            line = word
    return lines + [line]


if __name__ == '__main__':
    Sandbox().run()
