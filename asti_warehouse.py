"""
Realistic warehouse for CoppeliaSim (4.6 or newer) - robots: CoppeliaSim's built-in ASTI model

Workflow: 4 pickers feed a conveyor, ONE sorter robot takes each tote at the end of the belt and
puts it on the hand-off table of its destination (A/B/C), THREE carriers take it from there to
their own site, plan around static and pop-up obstacles with A*, yield to each other, and stack
the totes on a pallet (3 columns x 4 layers). No stopper or barrier on the belt.

ROBOT: every robot is a copy of the ASTI model from CoppeliaSim's model library, loaded with
sim.loadModel(). The script looks for the .ttm automatically; if it cannot find it, set
ASTI_MODEL_PATH below (model browser: robots > mobile > ASTI). The model's own scripts are
removed and its shapes made static, so this script drives it kinematically with limited
acceleration (smooth start / stop / turns) and spins the wheel joints to match. Totes ride on
top of the robot and are lifted over to / from tables, belt and pallet.

Run:
  pip install coppeliasim-zmqremoteapi-client
  open CoppeliaSim (empty scene), then:  python asti_warehouse.py
"""
import heapq
import math
import os
import random
import re
import time
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require('sim')

PI = math.pi
RNG = random.Random(11)
RNG_DYN = random.Random(5)

# ---------------- settings ----------------
PAYLOAD = 'tote'                # 'tote' or 'carton'
LANES = (-5.0, -3.0, -1.0, 1.0)             # x position of each picker's lane
START_DELAYS = (0.0, 4.0, 8.0, 12.0)        # seconds before each picker starts
RACK_CAPACITY = 4               # totes per flow rack
RESTOCK_BELOW = 1               # restock when the rack holds this many totes or fewer
PICKER_REST = 42.0              # seconds a picker rests between round trips (matches carrier throughput)
RESTOCK_DELAY = 10.0            # seconds before the replenishment arrives
BELT_MAX = 3                    # pickers hold back while this many totes are already on the belt
STATS_EVERY = 10.0              # seconds between console reports

LOGO_FILE = 'UCD_Logo_resized.jpg'   # picture on the back wall; keep it next to this script
LOGO_POS = (-10.5, 2.8)         # x and height of the logo centre on the back wall
LOGO_WIDTH = 3.4                # metres (height follows the picture's proportions)
DYN_OBSTACLES = True            # temporary obstacles that appear in the aisles
DYN_MAX = 2                     # max temporary obstacles at the same time
DYN_EVERY = (12.0, 20.0)        # seconds between new temporary obstacles
DYN_LIFE = (20.0, 35.0)         # how long a temporary obstacle stays

# ---------------- layout / dimensions (metres) ----------------
TOTE = (0.40, 0.30, 0.22)       # tote size: width (x), depth (y), height
BELT_Y = -0.90                  # main conveyor centre line
BELT_TOP = 0.95                 # conveyor surface height
BELT_SPEED = 0.5
BELT_X0, BELT_X1 = -6.5, 8.2    # conveyor extent
SHELF_TOP = 0.99                # top of the pick-shelf plate
HOLD_Z = BELT_TOP + 0.04 + TOTE[2] / 2      # centre height of a held tote
ON_BELT_Z = BELT_TOP + TOTE[2] / 2          # centre height on the belt
ON_SHELF_Z = SHELF_TOP + TOTE[2] / 2        # centre height on the shelf / hand-off table
HOLD_REACH = 0.55               # tote centre distance in front of the robot
PICK_Y = 3.00                   # where a picker stands to pick
BELT_STAND_Y = BELT_Y + 0.55            # where a picker stands to place on the belt
WAIT_Y = BELT_STAND_Y + 0.65    # where a picker waits if the belt is busy
SHELF_TOTE_Y = PICK_Y + HOLD_REACH + 0.12   # front tote slot on the rack
SLOT_PITCH = 0.34               # distance between tote slots in the rack
RACK_DEPTH = RACK_CAPACITY * SLOT_PITCH + 0.15

# sorting point (single sorter) and hand-off tables
PICK_X = 7.4                    # x where a tote parks at the end of the belt
SORT_Y = BELT_Y - 0.75                  # where the sorter stands (faces +y to take the tote)
TABLE_DIRS = ((-1, 0), (0, -1), (1, 0))     # table of A: west, B: south, C: east of the sorter
DEST_NAMES = ('A', 'B', 'C')
DEST_COL = ([0.90, 0.15, 0.15], [0.20, 0.75, 0.25], [0.95, 0.60, 0.10])

# destination sites (one pallet stack each)
SITE_X = (2.0, 7.4, 12.8)
SITE_Y = -8.0
PALLET_H = 0.45                 # height of the pallet / dolly deck
SITE_COLS = 3                   # totes side by side
SITE_LAYERS = 4                 # layers high
SITE_PITCH = 0.46
SITE_CAPACITY = SITE_COLS * SITE_LAYERS
STAND_OFF = 0.55                # carrier stands this far in front of the stack (+y side)

# navigation grid (carriers only walk in the aisle south of the belt)
GX0, GX1 = -1.0, 15.5
GY0, GY1 = -12.0, -1.35
RES = 0.10
R_INFL = 0.50                   # obstacle inflation = robot radius + carried tote + margin
WALK_SPEED = 0.95               # top walking speed, m/s
ACCEL = 0.70                    # m/s^2   (smooth start)
DECEL = 0.90                    # m/s^2   (smooth stop)
TURN_RATE = 1.20                # top turning speed, rad/s
ANG_ACCEL = 2.00                # rad/s^2
AVOID_DIST = 1.10               # robot-to-robot yield distance

# ASTI humanoid settings
ASTI_MODEL_PATH = ''            # full path to the ASTI .ttm - only needed if auto-search fails
ASTI_TARGET_HEIGHT = 1.55       # robots are scaled to this height (m); None = keep the model's size
ASTI_YAW_OFFSET = 0.0           # rad; add PI, PI/2 or -PI/2 if the robot walks backwards / sideways
ASTI_RADIUS = 0.30              # body radius (m) used for the sorter footprint
ASTI_DEBUG = True               # print the model's joints once (helps if the gait looks wrong)
ROBOT_HALF = 0.30               # half size of the square another robot occupies in the planner
CARRY_FWD = 0.30                # a held tote is this far in front of the robot's centre (m)
LEG_SWING = 0.30                # hip swing amplitude, rad
KNEE_BEND = 0.10                # knee bend while walking, rad
KNEE_LIFT = 0.55                # extra knee bend while the leg swings forward, rad

FLOOR_TOP = 0.0
WORLD = {}
STATIC_RECTS = []               # (x0, y0, x1, y1) footprints that robots must not enter


# ---------------- helpers ----------------
def setpos(h, p, rel=None):
    rel = sim.handle_world if rel is None else rel
    try:
        sim.setObjectPosition(h, p, rel)          # CoppeliaSim >= 4.6
    except Exception:
        sim.setObjectPosition(h, rel, p)


def setori(h, o, rel=None):
    rel = sim.handle_world if rel is None else rel
    try:
        sim.setObjectOrientation(h, o, rel)
    except Exception:
        sim.setObjectOrientation(h, rel, o)


def shape(kind, size, pos, color, parent=None):
    h = sim.createPrimitiveShape(kind, size, 0)
    setpos(h, pos)
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, color)
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)
    if parent is not None:
        sim.setObjectParent(h, parent, True)
    return h


def cuboid(size, pos, color, parent=None):
    return shape(sim.primitiveshape_cuboid, size, pos, color, parent)


def cyl(d, hgt, pos, color, parent=None):
    return shape(sim.primitiveshape_cylinder, [d, d, hgt], pos, color, parent)


def sphere(d, pos, color, parent=None):
    return shape(sim.primitiveshape_spheroid, [d, d, d], pos, color, parent)


def limb(d, p0, p1, color, parent=None):
    """Cylinder between two points that share the same x (a link in the y-z plane)."""
    x = p0[0]
    dy, dz = p1[1] - p0[1], p1[2] - p0[2]
    length = math.hypot(dy, dz)
    ay, az = (dy / length, dz / length) if dz >= 0 else (-dy / length, -dz / length)
    h = shape(sim.primitiveshape_cylinder, [d, d, length],
              [x, (p0[1] + p1[1]) / 2, (p0[2] + p1[2]) / 2], color)
    setori(h, [math.atan2(-ay, az), 0, 0])
    if parent is not None:
        sim.setObjectParent(h, parent, True)
    return h


def dummy(pos, name, parent=None):
    h = sim.createDummy(0.05)
    setpos(h, pos)
    sim.setObjectAlias(h, name)
    if parent is not None:
        sim.setObjectParent(h, parent, True)
    return h


def recolor(h, color):
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, color)


def remove_tree(h):
    """Delete an object together with everything attached to it."""
    ids = {h}
    try:
        ids.update(sim.getObjectsInTree(h, sim.handle_all, 0))
    except Exception:
        pass
    try:
        sim.removeObjects(list(ids))
    except Exception:
        for i in ids:
            try:
                sim.removeObject(i)
            except Exception:
                pass


def lerp(a, b, k):
    k = max(0.0, min(1.0, k))
    return [a[i] + (b[i] - a[i]) * k for i in range(len(a))]


def arc(a, b, k):
    """Slide from a to b with a small lift in the middle (the tote is lifted over)."""
    p = lerp(a, b, k)
    p[2] += 0.10 * math.sin(PI * max(0.0, min(1.0, k)))
    return p


def seg(t, t0, t1):
    k = max(0.0, min(1.0, (t - t0) / (t1 - t0)))
    return k * k * (3 - 2 * k)


def angdiff(a, b):
    """Smallest signed difference a - b, in (-pi, pi]."""
    return (a - b + PI) % (2 * PI) - PI


def add_rect(x, y, w, d):
    STATIC_RECTS.append((x - w / 2, y - d / 2, x + w / 2, y + d / 2))


GREY = [0.75, 0.75, 0.78]
STEEL = [0.50, 0.55, 0.60]
CARD = [0.76, 0.55, 0.32]
YELLOW_LINE = [0.95, 0.80, 0.05]
TOTE_YELLOW = [0.96, 0.80, 0.10]
DARK = [0.10, 0.10, 0.10]
WOOD = [0.72, 0.55, 0.34]


# ---------------- environment ----------------
def remove_default_floor():
    global FLOOR_TOP
    try:
        sim.removeObjects([sim.getObject('/Floor')])
    except Exception:
        FLOOR_TOP = 0.005


def build_environment():
    remove_default_floor()
    f = FLOOR_TOP
    cuboid([30, 26.5, 0.02], [1.5, -1.75, f - 0.01], [0.93, 0.93, 0.94])         # concrete floor
    cuboid([15, 7.4, 0.021], [0, 4.7, f - 0.0095], [0.40, 0.40, 0.42])           # storage zone
    for i in range(-7, 8):
        cuboid([0.5, 0.04, 0.022], [i, 4.7, f - 0.009], [0.2, 0.2, 0.2])
    for x in LANES:                                                              # picker walkways
        for s in (-1, 1):
            cuboid([0.06, 4.1, 0.004], [x + s * 0.7, 1.65, f + 0.002], YELLOW_LINE)
    # main transit aisle between the sorting point and the sites
    for yy in (-2.75, -7.0):
        cuboid([15.0, 0.05, 0.004], [7.2, yy, f + 0.002], YELLOW_LINE)
    # back wall with dock doors
    cuboid([30, 0.3, 5.0], [1.5, 10.2, 2.5], [0.84, 0.85, 0.88])
    for dx in (-5.0, 0.0, 5.0, 10.0):
        cuboid([2.4, 0.06, 2.8], [dx, 10.02, 1.4], [0.30, 0.33, 0.38])
        cuboid([2.6, 0.04, 0.12], [dx, 10.0, 2.86], YELLOW_LINE)
    for px in (-8.0, -2.5, 3.0, 8.5):
        cuboid([0.4, 0.4, 5.0], [px, 8.8, 2.5], [0.70, 0.72, 0.75])
    # south wall: dispatch dock doors, one per destination
    cuboid([30, 0.3, 5.0], [1.5, -13.6, 2.5], [0.84, 0.85, 0.88])
    add_logo()
    for d, dx in enumerate(SITE_X):
        cuboid([2.6, 0.06, 2.9], [dx, -13.42, 1.45], [0.30, 0.33, 0.38])
        cuboid([2.8, 0.04, 0.14], [dx, -13.40, 2.98], DEST_COL[d])


def add_logo():
    """UCD logo (a JPEG) as a textured picture on the back wall."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), LOGO_FILE)
    if not os.path.isfile(path):
        print('Logo file not found (%s) - put it next to the script to show it on the wall.' % path)
        return
    try:
        w = LOGO_WIDTH
        hgt = w * 278.0 / 390.0                       # proportions of UCD_Logo_resized.jpg
        res = sim.createTexture(path, 0, [w, hgt])
        h = res[0] if isinstance(res, (list, tuple)) else res
        setori(h, [PI / 2, 0, 0])                     # stand the picture up, facing the room (-y)
        setpos(h, [LOGO_POS[0], 10.04, LOGO_POS[1]])  # just in front of the back wall (wall face is y = 10.05)
        sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
        sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)
        sim.setObjectAlias(h, 'UCD_logo')
    except Exception as e:
        print('Could not add the logo:', e)


def build_rack(x, y, depth=0.6, w=0.8, boxes=True, skip_pick_level=False):
    pick_level = SHELF_TOP - 0.015
    levels = (0.35, pick_level, 1.60)
    rack = dummy([x, y, 0], 'rack')
    for sx in (-w / 2, w / 2):
        for sy in (-depth / 2, depth / 2):
            cuboid([0.04, 0.04, 1.75], [x + sx, y + sy, 0.875], GREY, rack)
    for z in levels:
        cuboid([w, depth, 0.03], [x, y, z], GREY, rack)
        if boxes and not (skip_pick_level and z == pick_level):
            for k, off in enumerate((-0.2, 0.2)):
                col = CARD if (k + int(z * 10)) % 2 == 0 else [0.95, 0.95, 0.95]
                cuboid([0.26, min(0.26, depth - 0.1), 0.22], [x + off, y, z + 0.125], col, rack)
    return rack


def build_storage():
    for x in range(-7, 8, 2):
        build_rack(float(x), 6.2)
    for x in range(-6, 8, 2):
        build_rack(float(x), 7.8)


def build_conveyor():
    """Conveyor without side rails or stoppers: nothing sticks up that could block a robot's arms."""
    length = BELT_X1 - BELT_X0
    cx = (BELT_X0 + BELT_X1) / 2
    cuboid([length, 0.64, 0.08], [cx, BELT_Y, BELT_TOP - 0.04], DARK)
    cuboid([length, 0.04, 0.10], [cx, BELT_Y - 0.30, BELT_TOP - 0.13], STEEL)
    cuboid([length, 0.04, 0.10], [cx, BELT_Y + 0.30, BELT_TOP - 0.13], STEEL)
    x = BELT_X0 + 0.3
    while x <= BELT_X1 - 0.2:
        for s in (-1, 1):
            cuboid([0.06, 0.06, BELT_TOP - 0.08], [x, BELT_Y + s * 0.30, (BELT_TOP - 0.08) / 2], GREY)
        x += 1.5
    for ex in (BELT_X0 - 0.12, BELT_X1 + 0.12):
        roller = cyl(0.20, 0.64, [ex, BELT_Y, BELT_TOP - 0.10], [0.4, 0.4, 0.45])
        setori(roller, [PI / 2, 0, 0])
    # barcode scanner gantry (posts stay inside the belt width)
    gx = 4.8
    for s in (-1, 1):
        cuboid([0.08, 0.08, 1.35], [gx, BELT_Y + s * 0.40, 0.675], [0.30, 0.33, 0.38])
        add_rect(gx, BELT_Y + s * 0.40, 0.10, 0.10)
    cuboid([0.10, 1.08, 0.10], [gx, BELT_Y, 1.40], [0.30, 0.33, 0.38])
    cuboid([0.10, 0.20, 0.05], [gx, BELT_Y, 1.33], [0.95, 0.10, 0.10])
    cuboid([0.06, 0.06, 0.06], [gx, BELT_Y + 0.40, 1.43], [0.15, 0.9, 0.3])


# ---------------- fixed obstacles in the transit aisle ----------------
def obs_boxes(x, y, w, d, tiers):
    """Pallet loaded with cartons."""
    cuboid([w, d, 0.14], [x, y, 0.07], WOOD)
    for k in range(tiers):
        cuboid([w - 0.05, d - 0.05, 0.34], [x, y, 0.14 + 0.17 + 0.34 * k],
               CARD if k % 2 == 0 else [0.82, 0.66, 0.42])
    add_rect(x, y, w, d)


def obs_forklift(x, y):
    yel = [0.97, 0.78, 0.08]
    cuboid([1.0, 0.8, 0.55], [x - 0.15, y, 0.55], yel)
    cuboid([0.45, 0.7, 0.10], [x - 0.35, y, 1.55], DARK)                       # cab roof
    for sx in (-1, 1):
        for sy in (-1, 1):
            cuboid([0.04, 0.04, 0.70], [x - 0.35 + sx * 0.2, y + sy * 0.3, 1.15], DARK)
    cuboid([0.08, 0.5, 1.6], [x + 0.55, y, 0.80], DARK)                        # mast
    for sy in (-1, 1):
        cuboid([0.75, 0.08, 0.05], [x + 0.95, y + sy * 0.2, 0.10], STEEL)      # forks
        for sx in (-1, 1):
            w = cyl(0.32, 0.12, [x - 0.15 + sx * 0.32, y + sy * 0.46, 0.16], DARK)
            setori(w, [PI / 2, 0, 0])
    STATIC_RECTS.append((x - 0.65, y - 0.52, x + 1.35, y + 0.52))


def obs_pillar(x, y):
    cuboid([0.5, 0.5, 5.0], [x, y, 2.5], [0.62, 0.64, 0.68])
    cuboid([0.52, 0.52, 0.5], [x, y, 0.25], YELLOW_LINE)
    add_rect(x, y, 0.5, 0.5)


def obs_barrels(x, y):
    for dx, dy in ((-0.2, -0.2), (0.2, -0.2), (0.0, 0.2)):
        cyl(0.50, 0.90, [x + dx, y + dy, 0.45], [0.15, 0.30, 0.65])
        cyl(0.52, 0.04, [x + dx, y + dy, 0.70], STEEL)
    add_rect(x, y, 0.95, 0.95)


def obs_cart(x, y, w, d):
    cuboid([w, d, 0.05], [x, y, 0.22], STEEL)
    for sx in (-1, 1):
        for sy in (-1, 1):
            cyl(0.12, 0.06, [x + sx * (w / 2 - 0.1), y + sy * (d / 2 - 0.1), 0.06], DARK)
    cuboid([0.04, d, 0.9], [x - w / 2 + 0.02, y, 0.67], STEEL)
    cuboid([w - 0.2, d - 0.1, 0.25], [x + 0.05, y, 0.37], [0.9, 0.9, 0.92])
    add_rect(x, y, w, d)


def build_obstacles():
    obs_boxes(3.6, -4.4, 1.3, 0.9, 3)
    obs_boxes(7.4, -4.9, 1.2, 1.0, 2)
    obs_forklift(10.0, -4.9)
    obs_pillar(9.7, -3.3)
    obs_barrels(5.4, -6.2)
    obs_cart(1.0, -3.4, 1.0, 0.6)
    obs_boxes(12.9, -3.7, 1.0, 0.8, 1)


# ---------------- totes ----------------
def build_payload(pos, dest):
    x, y, z = pos
    w, d, h = TOTE
    col = DEST_COL[dest]
    root = dummy(pos, 'payload')
    if PAYLOAD == 'carton':
        cuboid([w, d, h], [x, y, z], CARD, root)
        cuboid([w * 0.9, 0.05, h + 0.002], [x, y, z + 0.001], [0.85, 0.7, 0.45], root)
        cuboid([0.14, 0.004, 0.09], [x, y - d / 2 - 0.002, z + 0.02], col, root)
        cuboid([0.14, 0.004, 0.09], [x, y + d / 2 + 0.002, z + 0.02], col, root)
        return root
    t = 0.02
    cuboid([w, d, t], [x, y, z - h / 2 + t / 2], TOTE_YELLOW, root)
    for s in (-1, 1):
        cuboid([w, t, h], [x, y + s * (d / 2 - t / 2), z], TOTE_YELLOW, root)
        cuboid([t, d - 2 * t, h], [x + s * (w / 2 - t / 2), y, z], TOTE_YELLOW, root)
    cuboid([0.15, 0.12, 0.12], [x - 0.09, y, z - h / 2 + t + 0.06], CARD, root)
    cuboid([0.13, 0.12, 0.10], [x + 0.09, y + 0.02, z - h / 2 + t + 0.05], [0.95, 0.95, 0.95], root)
    cuboid([0.14, 0.004, 0.09], [x, y - d / 2 - 0.002, z + 0.02], col, root)
    cuboid([0.14, 0.004, 0.09], [x, y + d / 2 + 0.002, z + 0.02], col, root)
    return root


class Tote:
    def __init__(self, pos, dest):
        self.dest = dest
        self.h = build_payload(pos, dest)
        self.state = 'rack'
        self.yaw = 0.0
        self.x = pos[0]
        self.t_belt = 0.0
        self.last_x = pos[0]

    def move(self, p):
        setpos(self.h, p)

    def set_yaw(self, yaw):
        if abs(yaw - self.yaw) > 1e-3:
            setori(self.h, [0, 0, yaw])
            self.yaw = yaw


# ---------------- gravity-flow rack with stock lights ----------------
class FlowRack:
    def __init__(self, x):
        self.x = x
        cy = SHELF_TOTE_Y - 0.25 + RACK_DEPTH / 2
        self.rack = build_rack(x, cy, depth=RACK_DEPTH, boxes=True, skip_pick_level=True)
        front = cy - RACK_DEPTH / 2
        cuboid([0.8, 0.04, 0.04], [x, front, 1.80], STEEL)
        self.lights = []
        for i in range(RACK_CAPACITY):
            lx = x + (i - (RACK_CAPACITY - 1) / 2) * 0.16
            self.lights.append(cuboid([0.10, 0.03, 0.06], [lx, front - 0.02, 1.87], [0.2, 0.9, 0.3]))
        self._light_state = [True] * RACK_CAPACITY
        self.slots = [None] * RACK_CAPACITY
        self.reserved = False
        self.anims = []
        self.low_since = None
        self.last_spawn = -99.0
        self.picked = 0
        self.restocks = 0
        for k in range(RACK_CAPACITY):
            self.slots[k] = Tote(self.slot_p(k), RNG.randrange(3))

    def slot_p(self, k):
        return [self.x, SHELF_TOTE_Y + k * SLOT_PITCH, ON_SHELF_Z]

    def count(self):
        return sum(1 for s in self.slots if s is not None)

    def _moving(self, tote):
        return any(a['tote'] is tote for a in self.anims)

    def front_ready(self):
        t = self.slots[0]
        return t is not None and not self.reserved and not self._moving(t)

    def reserve_front(self):
        self.reserved = True
        return self.slots[0]

    def release_front(self, t):
        self.slots[0] = None
        self.reserved = False
        self.picked += 1
        self._compact(t)

    def _compact(self, t):
        for k in range(1, RACK_CAPACITY):
            tote = self.slots[k]
            if tote is None or self._moving(tote):
                continue
            j = next((i for i in range(k) if self.slots[i] is None), None)
            if j is None:
                continue
            self.slots[j], self.slots[k] = tote, None
            self.anims.append({'tote': tote, 'p0': self.slot_p(k), 'p1': self.slot_p(j),
                               't0': t, 'dur': 0.45 * (k - j) + 0.3})
        self._update_lights()

    def _update_lights(self):
        n = self.count()
        for i in range(RACK_CAPACITY):
            on = i < n
            if on != self._light_state[i]:
                self._light_state[i] = on
                recolor(self.lights[i], [0.2, 0.9, 0.3] if on else [0.85, 0.12, 0.12])

    def update(self, t):
        for a in list(self.anims):
            k = (t - a['t0']) / a['dur']
            a['tote'].move(lerp(a['p0'], a['p1'], seg(k, 0, 1)))
            if k >= 1.0:
                self.anims.remove(a)
        if self.count() <= RESTOCK_BELOW and self.low_since is None:
            self.low_since = t
        if self.low_since is not None and t - self.low_since >= RESTOCK_DELAY:
            if self.count() < RACK_CAPACITY:
                last = RACK_CAPACITY - 1
                if self.slots[last] is None and t - self.last_spawn >= 1.4:
                    self.slots[last] = Tote(self.slot_p(last), RNG.randrange(3))
                    self.last_spawn = t
                    self._update_lights()
            else:
                self.low_since = None
                self.restocks += 1
        if any(x is None for x in self.slots[:-1]) and any(x is not None for x in self.slots[1:]):
            self._compact(t)


# ---------------- ASTI humanoid (CoppeliaSim model library) ----------------
_ASTI_PATH = None
_ASTI_SHARED = {}          # measurements shared by all copies (scale, height, ground offset)
STEP_DT = [0.05]           # simulation time step, set in main()


def find_asti_model():
    global _ASTI_PATH
    if _ASTI_PATH:
        return _ASTI_PATH
    if ASTI_MODEL_PATH:
        if not os.path.isfile(ASTI_MODEL_PATH):
            raise RuntimeError('ASTI_MODEL_PATH does not exist: ' + ASTI_MODEL_PATH)
        _ASTI_PATH = ASTI_MODEL_PATH
        return _ASTI_PATH
    roots = []
    for name in ('stringparam_application_path', 'stringparam_modeldir'):
        try:
            roots.append(sim.getStringParam(getattr(sim, name)))
        except Exception:
            pass
    if os.environ.get('COPPELIASIM_ROOT_DIR'):
        roots.append(os.environ['COPPELIASIM_ROOT_DIR'])
    roots += ['C:\\Program Files\\CoppeliaRobotics', '/Applications', '/opt']
    seen = set()
    for root in roots:
        if not root or not isinstance(root, str) or root in seen or not os.path.isdir(root):
            continue
        seen.add(root)
        base = root.rstrip(os.sep).count(os.sep)
        generic = root in ('/Applications', '/opt')
        for dp, dn, fn in os.walk(root):
            depth = dp.count(os.sep) - base
            if depth > 7:
                dn[:] = []
            elif generic and depth == 0:
                dn[:] = [d for d in dn if 'coppelia' in d.lower()]
            for f in fn:
                stem = os.path.splitext(f)[0].lower()
                if f.lower().endswith('.ttm') and re.search(r'(^|[^a-z])asti([^a-z]|$)', stem):
                    _ASTI_PATH = os.path.join(dp, f)
                    print('ASTI model:', _ASTI_PATH)
                    return _ASTI_PATH
    raise RuntimeError('Could not find the ASTI model (.ttm). In CoppeliaSim open the model browser '
                       '(robots), find ASTI, and set ASTI_MODEL_PATH at the top of this script '
                       'to the full path of that .ttm file.')


# ---- tiny vector / quaternion helpers
def v_sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def v_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def v_cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def v_len(a):
    return math.sqrt(v_dot(a, a))


def v_norm(a):
    n = v_len(a) or 1.0
    return [a[0] / n, a[1] / n, a[2] / n]


def v_mean(vs):
    n = float(len(vs))
    return [sum(v[0] for v in vs) / n, sum(v[1] for v in vs) / n, sum(v[2] for v in vs) / n]


def qmul(a, b):
    x1, y1, z1, w1 = a
    x2, y2, z2, w2 = b
    return [w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2]


def getpos(h, rel=None):
    rel = sim.handle_world if rel is None else rel
    return list(sim.getObjectPosition(h, rel))


def setquat(h, q):
    try:
        sim.setObjectQuaternion(h, q, sim.handle_world)
    except Exception:
        sim.setObjectQuaternion(h, sim.handle_world, q)


def arm_ik_planar(sh_f, sh_u, reach, height, lu, lf):
    """Two-link arm IK in the (forward, up) plane. Angles from 'hanging straight down',
    positive = swinging forward. Returns (shoulder angle, elbow bend)."""
    dy, dz = reach - sh_f, height - sh_u
    r = min(math.hypot(dy, dz), lu + lf - 1e-3)
    r = max(r, abs(lu - lf) + 1e-3)
    c = (r * r - lu * lu - lf * lf) / (2 * lu * lf)
    bend = math.acos(max(-1.0, min(1.0, c)))
    alpha = math.atan2(dy, -dz)
    sh = alpha - math.atan2(lf * math.sin(bend), lu + lf * math.cos(bend))
    return sh, bend


def analyze_rig(joints, centers, base_pos, up, fwd_default):
    """Find the legs and arms of a humanoid from joint geometry only (no joint names needed).
    joints : list of dict(h, pos, axis, shapes)  - world pos / axis of every revolute joint and
             the world centres of all shapes below it in the hierarchy
    centers: world centres of all shapes of the model
    Returns a dict with legs / arms / forward direction, or None if no humanoid is recognised."""
    if len(joints) < 6 or not centers:
        return None
    zs = [c[2] for c in centers]
    foot_level = min(zs)
    height = max(zs) - foot_level
    tol = 0.10 * height
    legj = [j for j in joints if j['shapes'] and min(c[2] for c in j['shapes']) <= foot_level + tol]
    if len(legj) < 4:
        return None
    cand = []
    for j in legj:
        a = j['axis']
        a = [a[i] - up[i] * v_dot(a, up) for i in range(3)]
        if v_len(a) > 0.9:
            cand.append(v_norm(a))
    best, bc = None, 0
    for a in cand:
        cnt = sum(1 for b in cand if abs(v_dot(a, b)) > 0.95)
        if cnt > bc:
            best, bc = a, cnt
    if best is None:
        return None
    L = best                                           # lateral (left-right) axis
    A = v_norm(v_cross(up, L))                         # fore-aft axis, sign still unknown

    def lat(p):
        return v_dot(v_sub(p, base_pos), L)

    def is_pitch(j):
        return abs(v_dot(j['axis'], L)) > 0.9

    legp = [j for j in legj if is_pitch(j)]
    if len(legp) < 4:
        return None
    mid = sum(lat(j['pos']) for j in legp) / len(legp)
    groups = [[j for j in legp if lat(j['pos']) < mid], [j for j in legp if lat(j['pos']) >= mid]]
    legs = []
    for g in groups:
        g = sorted(g, key=lambda j: -j['pos'][2])
        if len(g) < 2:
            return None
        legs.append({'hip': g[0], 'knee': g[1], 'ankle': g[2] if len(g) > 2 else None})
    # which way is "forward": the foot extends ahead of the ankle
    offs = []
    for leg in legs:
        last = leg['ankle'] or leg['knee']
        if last['shapes']:
            offs.append(v_dot(v_sub(v_mean(last['shapes']), last['pos']), A))
    off = sum(offs) / len(offs) if offs else 0.0
    if abs(off) > 0.01:
        F = A if off > 0 else [-A[0], -A[1], -A[2]]
    else:
        F = A if v_dot(A, fwd_default) >= 0 else [-A[0], -A[1], -A[2]]
    for leg in legs:
        hip, knee, ank = leg['hip'], leg['knee'], leg['ankle']
        if ank is not None:
            ankp = ank['pos']
        else:
            ankp = min(knee['shapes'], key=lambda c: c[2]) if knee['shapes'] else v_sub(knee['pos'], [0, 0, 0.3])
        d = v_cross(hip['axis'], v_sub(ankp, hip['pos']))
        leg['s_hip'] = 1.0 if v_dot(d, F) >= 0 else -1.0           # + = foot swings forward
        d = v_cross(knee['axis'], v_sub(ankp, knee['pos']))
        leg['s_knee'] = 1.0 if v_dot(d, F) < 0 else -1.0           # + = knee flexes (foot goes back)
        leg['s_ank'] = 1.0
        if ank is not None and ank['shapes']:
            d = v_cross(ank['axis'], v_sub(v_mean(ank['shapes']), ank['pos']))
            if abs(v_dot(d, up)) > 1e-5:
                leg['s_ank'] = 1.0 if v_dot(d, up) < 0 else -1.0   # + = toe goes down
        leg['T'] = v_len(v_sub(knee['pos'], hip['pos']))
        leg['S'] = v_len(v_sub(ankp, knee['pos']))
    # arms: pitch joints well to the side of the body, above the knees
    armj = [j for j in joints if j not in legj and is_pitch(j) and abs(lat(j['pos'])) > 0.05 * height
            and j['pos'][2] > foot_level + 0.30 * height and j['shapes']]
    arms = []
    for sign in (-1, 1):
        g = [j for j in armj if (lat(j['pos']) < mid) == (sign < 0)]
        g = sorted(g, key=lambda j: -j['pos'][2])
        if len(g) < 2:
            continue
        sh, el = g[0], g[1]
        hand = max(el['shapes'] or sh['shapes'], key=lambda c: v_len(v_sub(c, el['pos'])))
        d = v_cross(sh['axis'], v_sub(el['pos'], sh['pos']))
        s_sh = 1.0 if v_dot(d, F) >= 0 else -1.0
        d = v_cross(el['axis'], v_sub(hand, el['pos']))
        s_el = 1.0 if v_dot(d, F) >= 0 else -1.0
        f_sh, u_sh = v_dot(v_sub(sh['pos'], base_pos), F), v_dot(v_sub(sh['pos'], base_pos), up)
        f_el, u_el = v_dot(v_sub(el['pos'], base_pos), F), v_dot(v_sub(el['pos'], base_pos), up)
        f_h, u_h = v_dot(v_sub(hand, base_pos), F), v_dot(v_sub(hand, base_pos), up)
        sig0 = math.atan2(f_el - f_sh, -(u_el - u_sh))
        sigf = math.atan2(f_h - f_el, -(u_h - u_el))
        arms.append({'sh': sh, 'el': el, 's_sh': s_sh, 's_el': s_el, 'sig0': sig0, 'eps0': sigf - sig0,
                     'f_sh': f_sh, 'u_sh': u_sh, 'lu': math.hypot(f_el - f_sh, u_el - u_sh),
                     'lf': math.hypot(f_h - f_el, u_h - u_el)})
    return {'legs': legs, 'arms': arms, 'F': F, 'L': L, 'height': height, 'foot_level': foot_level}


class AstiRobot:
    """One ASTI humanoid (a copy of the library model), driven kinematically:
       pose_xy(px, py, yaw, carry)  - yaw 0 = facing +y, carry 0..1 = arms holding a tote.
    The script walks it (legs swing, knees bend, feet stay flat, pelvis bobs, arms swing) and
    brings the arms forward to hold the tote. hand_point() is where the tote is held."""

    def __init__(self, x, color, name, y0=PICK_Y):
        h = sim.loadModel(find_asti_model())
        self.root = h
        try:
            sim.setObjectAlias(h, name)
        except Exception:
            pass
        t_script = self._const('sceneobject_script', 'object_script_type')
        t_shape = self._const('sceneobject_shape', 'object_shape_type')
        t_joint = self._const('sceneobject_joint', 'object_joint_type')

        def tree():
            try:
                return list(sim.getObjectsInTree(h, sim.handle_all, 0))
            except Exception:
                return [h]

        def otype(o):
            try:
                return sim.getObjectType(o)
            except Exception:
                return None
        objs = tree()
        for o in objs:                         # the model's own scripts would fight this one
            if t_script is not None and otype(o) == t_script:
                try:
                    sim.removeObjects([o])
                except Exception:
                    pass
        objs = tree()
        shapes = [o for o in objs if t_shape is not None and otype(o) == t_shape]
        joints = [o for o in objs if t_joint is not None and otype(o) == t_joint]
        for o in shapes:                       # static, non-dynamic
            try:
                sim.setObjectInt32Param(o, sim.shapeintparam_static, 1)
                sim.setObjectInt32Param(o, sim.shapeintparam_respondable, 0)
            except Exception:
                pass
        for o in joints:
            try:
                sim.setJointMode(o, sim.jointmode_kinematic, 0)
            except Exception:
                pass

        # ---- size: scale the model to a warehouse-worker height (once measured, shared)
        sh = _ASTI_SHARED
        if 'scale' not in sh:
            lo, hi = self._measure(h, shapes)
            native = (hi - lo) if lo is not None else None
            sc = 1.0
            if ASTI_TARGET_HEIGHT and native and 0.3 < native < 3.0:
                sc = ASTI_TARGET_HEIGHT / native
            sh['scale'] = sc
            sh['native'] = native
        if abs(sh['scale'] - 1.0) > 0.02:
            try:
                sim.scaleObjects(objs, sh['scale'], True)
            except Exception as e:
                print('ASTI: could not scale the model (%s) - using native size' % e)
                sh['scale'] = 1.0
        if 'drop' not in sh:
            lo, hi = self._measure(h, shapes)
            try:
                bz = getpos(h)[2]
            except Exception:
                bz = 0.8
            sh['drop'] = (bz - lo) if lo is not None else bz        # base height above the soles
            sh['height'] = (hi - lo) if lo is not None else 1.5
        self.drop = sh['drop']
        self.height = sh['height']
        self.z0 = FLOOR_TOP + self.drop
        self.x = x
        self.px, self.py, self.yaw = x, y0, 0.0
        setpos(h, [x, y0, self.z0])

        # ---- orientation: remember the loaded orientation, find which way the model faces
        self.q0 = None
        try:
            self.q0 = list(sim.getObjectQuaternion(h, sim.handle_world))
        except Exception:
            pass
        self.fwd0 = None
        try:
            m = sim.getObjectMatrix(h, sim.handle_world)
            self.fwd0 = [m[0], m[4], m[8]]                       # local +x of the base, in the world
        except Exception:
            pass

        # ---- recognise legs and arms from the joint geometry
        self.rig = None
        try:
            self.rig = self._probe(h, shapes, joints, objs)
        except Exception as e:
            print('ASTI: rig analysis failed (%s) - robots will glide instead of walking' % e)
        if self.rig is not None:
            F = self.rig['F']
            self.ang_f0 = math.atan2(F[1], F[0])
        elif self.fwd0 is not None:
            self.ang_f0 = math.atan2(self.fwd0[1], self.fwd0[0])
        else:
            self.ang_f0 = 0.0
        # carrying height of the tote (hands in front of the chest, never above the belt-level range)
        sh_ground = None
        if self.rig and self.rig['arms']:
            sh_ground = self.drop + max(a['u_sh'] for a in self.rig['arms'])
        self.carry_h = min(HOLD_Z, max(0.80, (sh_ground - 0.10) if sh_ground else 0.62 * self.height))
        self._last = None
        self._key = None
        self._jq = {}
        self.amp = 0.0
        self.phase = 0.0
        self.cycle_m = 1.0
        if self.rig and self.rig['legs']:
            ll = sum(l['T'] + l['S'] for l in self.rig['legs']) / len(self.rig['legs'])
            self.cycle_m = max(0.5, 4.0 * ll * math.sin(LEG_SWING))
        self.pose_xy(x, y0, 0.0, 0.0)
        if not sh.get('reported'):
            sh['reported'] = True
            rg = self.rig
            print('ASTI: scale x%.2f, height %.2f m, base %.2f m above soles | rig: %s' % (
                sh['scale'], self.height, self.drop,
                ('%d legs, %d arms recognised, gait cycle %.2f m' % (len(rg['legs']), len(rg['arms']), self.cycle_m))
                if rg else 'NOT recognised (check ASTI_DEBUG output)'))
            if ASTI_DEBUG:
                for j in joints:
                    try:
                        print('   joint %-28s pos %s' % (sim.getObjectAlias(j), [round(v, 2) for v in getpos(j)]))
                    except Exception:
                        pass
        # coloured marker above the head so the robots can be told apart
        cuboid([0.12, 0.12, 0.04], [x, y0, FLOOR_TOP + self.height + 0.06], color, h)

    @staticmethod
    def _const(*names):
        for n in names:
            try:
                return getattr(sim, n)
            except Exception:
                pass
        return None

    @staticmethod
    def _measure(h, shapes):
        """(lowest z, highest z) of the model geometry in the world."""
        lo, hi = None, None
        for s in shapes:
            try:
                m = sim.getObjectMatrix(s, sim.handle_world)
            except Exception:
                continue
            zs = None
            try:
                v = sim.getShapeMesh(s)[0]
                zs = [m[8] * v[i] + m[9] * v[i + 1] + m[10] * v[i + 2] + m[11] for i in range(0, len(v) - 2, 3)]
            except Exception:
                try:
                    bb = sim.getShapeBB(s)
                    zs = [m[11] - abs(bb[0] * m[8]) / 2 - abs(bb[1] * m[9]) / 2 - abs(bb[2] * m[10]) / 2,
                          m[11] + abs(bb[0] * m[8]) / 2 + abs(bb[1] * m[9]) / 2 + abs(bb[2] * m[10]) / 2]
                except Exception:
                    zs = [m[11]]
            if zs:
                lo = min(zs) if lo is None else min(lo, min(zs))
                hi = max(zs) if hi is None else max(hi, max(zs))
        return lo, hi

    def _probe(self, h, shapes, joints, objs):
        parent = {}
        for o in objs:
            try:
                parent[o] = sim.getObjectParent(o)
            except Exception:
                parent[o] = -1
        jset = {}
        for j in joints:
            try:
                jt = sim.getJointType(j)
                if jt != sim.joint_revolute_subtype:
                    continue
            except Exception:
                pass
            m = sim.getObjectMatrix(j, sim.handle_world)
            jset[j] = {'h': j, 'pos': [m[3], m[7], m[11]], 'axis': [m[2], m[6], m[10]], 'shapes': []}
        centers = []
        for s in shapes:
            c = getpos(s)
            centers.append(c)
            o = parent.get(s, -1)
            guard = 0
            while o not in (-1, None, h) and guard < 40:
                if o in jset:
                    jset[o]['shapes'].append(c)
                o = parent.get(o, -1)
                guard += 1
        base_pos = getpos(h)
        fwd = self.fwd0 or [1.0, 0.0, 0.0]
        rig = analyze_rig(list(jset.values()), centers, base_pos, [0.0, 0.0, 1.0], fwd)
        if rig is None:
            return None
        for leg in rig['legs']:
            for k in ('hip', 'knee', 'ankle'):
                if leg[k] is not None:
                    leg['q_' + k] = sim.getJointPosition(leg[k]['h'])
        for arm in rig['arms']:
            arm['q_sh'] = sim.getJointPosition(arm['sh']['h'])
            arm['q_el'] = sim.getJointPosition(arm['el']['h'])
        return rig

    def _joint(self, j, q):
        q = round(q, 3)
        if self._jq.get(j) != q:
            self._jq[j] = q
            try:
                sim.setJointPosition(j, q)
            except Exception:
                pass

    def pose_xy(self, px, py, yaw, carry=0.0):
        dt = STEP_DT[0]
        lin = w = 0.0
        if self._last is not None:
            lin = (px - self._last[0]) * (-math.sin(yaw)) + (py - self._last[1]) * math.cos(yaw)
            w = angdiff(yaw, self._last[2])
        self._last = (px, py, yaw)
        self.px, self.py, self.yaw = px, py, yaw
        speed = abs(lin) / dt
        if speed > 0.05:
            tgt = 1.0
            self.phase += abs(lin) / self.cycle_m
        elif abs(w) / dt > 0.15:
            tgt = 0.45
            self.phase += abs(w) * 0.30
        else:
            tgt = 0.0
        self.amp += (tgt - self.amp) * 0.25
        if self.amp < 0.01 and tgt == 0.0:
            self.amp = 0.0
        amp = self.amp
        dz = 0.012 * amp * math.cos(4 * PI * self.phase)

        rig = self.rig
        if rig:
            lowest = -1e9
            for i, leg in enumerate(rig['legs']):
                psi = 2 * PI * (self.phase + 0.5 * i)
                phi = LEG_SWING * amp * math.sin(psi)
                kap = amp * (KNEE_BEND + KNEE_LIFT * max(0.0, math.cos(psi)))
                self._joint(leg['hip']['h'], leg['q_hip'] + leg['s_hip'] * phi)
                self._joint(leg['knee']['h'], leg['q_knee'] + leg['s_knee'] * kap)
                if leg['ankle'] is not None:
                    self._joint(leg['ankle']['h'], leg['q_ankle'] + leg['s_ank'] * (phi - kap))
                ext = leg['T'] * (math.cos(phi) - 1) + leg['S'] * (math.cos(phi - kap) - 1)
                lowest = max(lowest, ext)
            dz += min(0.0, lowest)
            k = max(0.0, min(1.0, carry))
            for i, arm in enumerate(rig['arms']):
                psi = 2 * PI * (self.phase + 0.5 * i + 0.5)
                sig_free = arm['sig0'] + 0.35 * amp * math.sin(psi)
                eps_free = arm['eps0'] + 0.15 * amp
                if k > 0.0:
                    sig_c, eps_c = arm_ik_planar(arm['f_sh'], arm['u_sh'], CARRY_FWD,
                                                 self.carry_h - self.drop, arm['lu'], arm['lf'])
                else:
                    sig_c, eps_c = sig_free, eps_free
                sig = (1 - k) * sig_free + k * sig_c
                eps = (1 - k) * eps_free + k * eps_c
                self._joint(arm['sh']['h'], arm['q_sh'] + arm['s_sh'] * (sig - arm['sig0']))
                self._joint(arm['el']['h'], arm['q_el'] + arm['s_el'] * (eps - arm['eps0']))

        key = (round(px, 4), round(py, 4), round(yaw, 4), round(dz, 4))
        if key != self._key:
            self._key = key
            theta = yaw + PI / 2 - self.ang_f0 + ASTI_YAW_OFFSET
            if self.q0 is not None:
                try:
                    setquat(self.root, qmul([0.0, 0.0, math.sin(theta / 2), math.cos(theta / 2)], self.q0))
                except Exception:
                    setori(self.root, [0, 0, theta])
            else:
                setori(self.root, [0, 0, theta])
            setpos(self.root, [px, py, self.z0 + dz])

    def hand_point(self):
        return [self.px - math.sin(self.yaw) * CARRY_FWD, self.py + math.cos(self.yaw) * CARRY_FWD,
                FLOOR_TOP + self.carry_h]


# ---------------- picker robot work cycle (unchanged) ----------------
class Picker:
    """One humanoid with its own rack: rack -> walk -> conveyor -> walk back."""

    T_REACH = (0.0, 1.5)
    T_GRAB = (1.5, 2.5)
    T_RELEASE = 3.2
    T_TURN1 = (2.5, 4.0)
    T_WALK1 = (4.0, 9.2)
    T_APPROACH = (9.2, 10.6)
    T_PLACE = (10.6, 11.6)
    T_LOWER = (11.6, 12.6)
    T_TURN2 = (12.0, 13.5)
    T_WALK2 = (13.5, 19.0)

    def __init__(self, x, color, name, delay, rack, belt):
        self.x = x
        self.delay = delay
        self.rack = rack
        self.sorter = belt
        self.hum = AstiRobot(x, color, name)
        self.state = 'idle'
        self.lt = 0.0
        self.tote = None
        self.released = False
        self.placing = False
        self.placed = False
        self.delivered = 0
        self.waiting_for_belt = 0.0
        self.next_start = 0.0

    def update(self, t, dt):
        if self.state == 'idle':
            if (t >= self.delay and t >= self.next_start and self.rack.front_ready()
                    and len(self.sorter.totes) < BELT_MAX):
                self.tote = self.rack.reserve_front()
                self.state = 'cycle'
                self.lt = 0.0
                self.released = self.placing = self.placed = False
            else:
                return

        if not self.placing:
            nl = self.lt + dt
            if nl >= self.T_APPROACH[0]:
                self.lt = self.T_APPROACH[0]
                if self.sorter.clear_at(self.x):
                    self.placing = True
                else:
                    self.waiting_for_belt += dt
            else:
                self.lt = nl
        else:
            self.lt += dt
        lt = self.lt

        yaw = PI * seg(lt, *self.T_TURN1) - PI * seg(lt, *self.T_TURN2)
        ry = (PICK_Y + (WAIT_Y - PICK_Y) * seg(lt, *self.T_WALK1)
              + (BELT_STAND_Y - WAIT_Y) * seg(lt, *self.T_APPROACH)
              - (BELT_STAND_Y - PICK_Y) * seg(lt, *self.T_WALK2))

        self.hum.pose_xy(self.x, ry, yaw, seg(lt, *self.T_REACH) - seg(lt, *self.T_LOWER))

        tote = self.tote
        hand = self.hum.hand_point()
        shelf = self.rack.slot_p(0)
        belt_pos = [self.x, BELT_Y, ON_BELT_Z]
        if not self.placed:
            if lt < self.T_GRAB[0]:
                tote.move(shelf)
            elif lt < self.T_GRAB[1]:
                tote.move(arc(shelf, hand, seg(lt, *self.T_GRAB)))
            elif lt < self.T_PLACE[0]:
                tote.move(hand)
                tote.set_yaw(yaw)
            elif lt < self.T_PLACE[1]:
                tote.move(arc(hand, belt_pos, seg(lt, *self.T_PLACE)))
                tote.set_yaw(yaw)
            else:
                self.placed = True
                tote.set_yaw(0.0)
                self.sorter.add(tote, belt_pos)
                self.delivered += 1
        if lt >= self.T_RELEASE and not self.released:
            self.released = True
            self.rack.release_front(t)
        if lt >= self.T_WALK2[1]:
            self.state = 'idle'
            self.next_start = t + PICKER_REST


# ---------------- navigation: occupancy grid + A* ----------------
NBRS = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414))


class Planner:
    """Occupancy grid of the transit aisle. Obstacles are inflated by the robot size, so any
    path found for the robot's centre is collision-free for the robot and the tote it carries.
    Static footprints, temporary obstacles and the other robots are all included."""

    def __init__(self, rects):
        self.W = int(round((GX1 - GX0) / RES))
        self.H = int(round((GY1 - GY0) / RES))
        self.base = bytearray(self.W * self.H)
        for r in rects:
            self.mark(self.base, r, R_INFL)
        self.dyn = None
        self.robots = []

    def cell(self, x, y):
        return int(math.floor((x - GX0) / RES)), int(math.floor((y - GY0) / RES))

    def mark(self, g, r, infl):
        x0, y0, x1, y1 = r
        i0 = max(0, int(math.floor((x0 - infl - GX0) / RES)))
        i1 = min(self.W - 1, int(math.floor((x1 + infl - GX0) / RES)))
        j0 = max(0, int(math.floor((y0 - infl - GY0) / RES)))
        j1 = min(self.H - 1, int(math.floor((y1 + infl - GY0) / RES)))
        if i1 < i0 or j1 < j0:
            return
        row = b'\x01' * (i1 - i0 + 1)
        for j in range(j0, j1 + 1):
            g[j * self.W + i0:j * self.W + i1 + 1] = row

    def carve(self, g, x, y, rad):
        ci, cj = self.cell(x, y)
        n = int(rad / RES)
        for j in range(cj - n, cj + n + 1):
            for i in range(ci - n, ci + n + 1):
                if 0 <= i < self.W and 0 <= j < self.H and (i - ci) ** 2 + (j - cj) ** 2 <= n * n:
                    g[j * self.W + i] = 0

    def grid(self, exclude, carve, robots=True):
        g = bytearray(self.base)
        if self.dyn is not None:
            for r in self.dyn.rects():
                self.mark(g, r, R_INFL)
        if robots:
            for o in self.robots:
                if o is not exclude:
                    self.mark(g, (o.px - ROBOT_HALF, o.py - ROBOT_HALF, o.px + ROBOT_HALF, o.py + ROBOT_HALF), R_INFL)
        for (x, y) in carve:
            self.carve(g, x, y, 0.6)
        return g

    def blocked(self, g, x, y):
        i, j = self.cell(x, y)
        return not (0 <= i < self.W and 0 <= j < self.H) or g[j * self.W + i] != 0

    def los(self, g, a, b):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = int(d / (RES * 0.5)) + 1
        for s in range(n + 1):
            k = s / n
            if self.blocked(g, a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k):
                return False
        return True

    def plan(self, start, goal, exclude, robots=True):
        g = self.grid(exclude, [start, goal], robots)
        si, sj = self.cell(*start)
        gi, gj = self.cell(*goal)
        W, H = self.W, self.H
        if not (0 <= si < W and 0 <= sj < H and 0 <= gi < W and 0 <= gj < H):
            return None
        s, e = sj * W + si, gj * W + gi
        openq = [(0.0, s)]
        gc = {s: 0.0}
        came = {}
        closed = set()
        while openq:
            _, n = heapq.heappop(openq)
            if n == e:
                break
            if n in closed:
                continue
            closed.add(n)
            ni, nj = n % W, n // W
            for di, dj, c in NBRS:
                ai, aj = ni + di, nj + dj
                if not (0 <= ai < W and 0 <= aj < H):
                    continue
                a = aj * W + ai
                if g[a]:
                    continue
                if di and dj and (g[nj * W + ai] or g[aj * W + ni]):
                    continue
                ng = gc[n] + c
                if ng < gc.get(a, 1e18):
                    gc[a] = ng
                    came[a] = n
                    dx, dy = abs(ai - gi), abs(aj - gj)
                    h = (dx + dy) + (1.414 - 2) * min(dx, dy)
                    heapq.heappush(openq, (ng + h, a))
        if e != s and e not in came:
            return None
        cells = [e]
        while cells[-1] != s:
            cells.append(came[cells[-1]])
        cells.reverse()
        pts = [start] + [(GX0 + (c % W + 0.5) * RES, GY0 + (c // W + 0.5) * RES) for c in cells[1:-1]] + [goal]
        out, i = [], 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self.los(g, pts[i], pts[j]):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def path_ok(self, path, pos, exclude, goal):
        g = self.grid(exclude, [pos, goal])
        prev = pos
        for p in path:
            if not self.los(g, prev, p):
                return False
            prev = p
        return True


class DynObstacles:
    """Temporary obstacles (dropped crate / spill barrier) that appear in the aisle and later
    disappear. Carriers notice them and re-plan."""

    def __init__(self, planner, robots, keepouts):
        self.planner = planner
        self.robots = robots
        self.keepouts = keepouts
        self.items = []
        self.next = 15.0
        self.spawned = 0

    def rects(self):
        return [it['rect'] for it in self.items]

    def _try_spawn(self, t):
        x = RNG_DYN.uniform(1.0, 14.0)
        y = RNG_DYN.uniform(-6.8, -2.9)
        w, d = RNG_DYN.uniform(0.55, 0.9), RNG_DYN.uniform(0.55, 0.9)
        r = (x - w / 2, y - d / 2, x + w / 2, y + d / 2)
        for o in self.robots:
            if math.hypot(o.px - x, o.py - y) < 2.0:
                return False
        for (kx, ky) in self.keepouts:
            if math.hypot(kx - x, ky - y) < 1.8:
                return False
        for s in STATIC_RECTS + self.rects():          # keep clear of everything else
            if r[0] - 0.3 < s[2] and r[2] + 0.3 > s[0] and r[1] - 0.3 < s[3] and r[3] + 0.3 > s[1]:
                return False
        root = dummy([x, y, 0], 'temp_obstacle')
        cuboid([w, d, 0.45], [x, y, 0.225], [0.88, 0.15, 0.12], root)
        cuboid([w + 0.01, d + 0.01, 0.08], [x, y, 0.30], [0.95, 0.95, 0.95], root)
        cuboid([0.06, 0.06, 0.55], [x, y, 0.72], DARK, root)
        cuboid([0.30, 0.02, 0.22], [x, y, 1.05], YELLOW_LINE, root)
        self.items.append({'h': root, 'rect': r, 'until': t + RNG_DYN.uniform(*DYN_LIFE)})
        self.spawned += 1
        return True

    def update(self, t):
        for it in list(self.items):
            if t >= it['until']:
                remove_tree(it['h'])
                self.items.remove(it)
        if DYN_OBSTACLES and t >= self.next and len(self.items) < DYN_MAX:
            for _ in range(12):
                if self._try_spawn(t):
                    break
            self.next = t + RNG_DYN.uniform(*DYN_EVERY)


# ---------------- hand-off tables, destination sites ----------------
class Table:
    """Hand-off table next to the sorter: the sorter puts a tote down, the carrier takes it."""

    def __init__(self, dest):
        d = TABLE_DIRS[dest]
        self.dest = dest
        self.pos = [PICK_X + d[0] * HOLD_REACH, SORT_Y + d[1] * HOLD_REACH, ON_SHELF_Z]
        self.sorter_yaw = math.atan2(-d[0], d[1])       # sorter faces the table
        self.carrier_yaw = math.atan2(d[0], -d[1])      # carrier faces the table from the other side
        self.stand = (PICK_X + d[0] * 2 * HOLD_REACH, SORT_Y + d[1] * 2 * HOLD_REACH)
        self.state = 'free'                              # free / reserved / full / claimed
        self.tote = None
        x, y = self.pos[0], self.pos[1]
        cuboid([0.40, 0.40, 0.03], [x, y, SHELF_TOP - 0.015], STEEL)
        for sx in (-1, 1):
            for sy in (-1, 1):
                cuboid([0.03, 0.03, SHELF_TOP - 0.03], [x + sx * 0.17, y + sy * 0.17, (SHELF_TOP - 0.03) / 2], GREY)
        cuboid([0.40, 0.40, 0.012], [x, y, SHELF_TOP + 0.002], DEST_COL[dest])
        add_rect(x, y, 0.40, 0.40)


class Site:
    """Destination site: a pallet on a roll dolly where one carrier stacks totes of its
    destination (3 columns x 4 layers). A full pallet leaves through the dock door."""

    def __init__(self, cx, dest):
        self.cx = cx
        self.cy = SITE_Y
        self.dest = dest
        self.state = 'ready'
        self.t0 = 0.0
        self.reserved = 0
        self.count = 0
        self.dispatched = 0
        self.total = 0
        col = DEST_COL[dest]
        pale = [0.5 + 0.5 * c for c in col]
        f = FLOOR_TOP
        cuboid([2.9, 2.4, 0.004], [cx, self.cy + 0.25, f + 0.002], pale)              # coloured zone
        for sx in (-1, 1):
            cuboid([0.06, 2.4, 0.006], [cx + sx * 1.45, self.cy + 0.25, f + 0.003], YELLOW_LINE)
        for sy in (-1, 1):
            cuboid([2.96, 0.06, 0.006], [cx, self.cy + 0.25 + sy * 1.2, f + 0.003], YELLOW_LINE)
        px, py = cx - 1.35, self.cy                                                   # sign pole
        cuboid([0.06, 0.06, 2.1], [px, py, 1.05], STEEL)
        cuboid([0.60, 0.04, 0.45], [px, py, 2.05], col)
        cuboid([0.40, 0.045, 0.10], [px, py, 2.05], [0.95, 0.95, 0.95])
        add_rect(px, py, 0.20, 0.20)
        add_rect(cx, self.cy, SITE_COLS * SITE_PITCH + 0.12, 0.52)                   # pallet footprint
        self.root = self._build(self.cy)

    def _build(self, y):
        x = self.cx
        w = SITE_COLS * SITE_PITCH + 0.12
        root = dummy([x, y, 0], 'pallet_' + DEST_NAMES[self.dest])
        cuboid([w, 0.46, 0.04], [x, y, PALLET_H - 0.02], WOOD, root)                  # deck
        for k in range(-3, 4):
            cuboid([0.03, 0.46, 0.005], [x + k * w / 7.5, y, PALLET_H + 0.003], [0.62, 0.46, 0.28], root)
        cuboid([w, 0.46, 0.04], [x, y, 0.20], STEEL, root)                            # dolly frame
        for sx in (-1, 1):
            for sy in (-1, 1):
                cuboid([0.05, 0.05, PALLET_H - 0.24], [x + sx * (w / 2 - 0.04), y + sy * 0.19, 0.20 + (PALLET_H - 0.24) / 2 - 0.0], STEEL, root)
                cyl(0.12, 0.05, [x + sx * (w / 2 - 0.08), y + sy * 0.17, 0.06], DARK, root)
        cuboid([w, 0.012, 0.05], [x, y + 0.235, PALLET_H - 0.02], DEST_COL[self.dest], root)
        return root

    def slot(self, idx):
        layer, col = divmod(idx, SITE_COLS)
        x = self.cx + (col - (SITE_COLS - 1) / 2) * SITE_PITCH
        z = PALLET_H + layer * TOTE[2] + TOTE[2] / 2
        return {'pos': [x, self.cy, z], 'stand': (x, self.cy + STAND_OFF), 'hand_z': z + 0.04}

    def ready(self):
        return self.state == 'ready' and self.reserved < SITE_CAPACITY

    def reserve(self):
        info = self.slot(self.reserved)
        self.reserved += 1
        return info

    def arrived(self, tote, t):
        sim.setObjectParent(tote.h, self.root, True)
        tote.state = 'stacked'
        self.count += 1
        self.total += 1
        if self.count == SITE_CAPACITY:
            self.state = 'full'
            self.t0 = t

    def update(self, t):
        if self.state == 'full' and t - self.t0 >= 2.0:
            self.state = 'leaving'
            self.t0 = t
        elif self.state == 'leaving':
            k = seg(t, self.t0, self.t0 + 4.5)
            setpos(self.root, [self.cx, self.cy - 4.0 * k, 0])
            if k >= 1.0:
                remove_tree(self.root)
                self.dispatched += 1
                self.reserved = self.count = 0
                self.root = self._build(self.cy - 4.0)
                self.state = 'arriving'
                self.t0 = t
        elif self.state == 'arriving':
            k = seg(t, self.t0, self.t0 + 4.0)
            setpos(self.root, [self.cx, self.cy - 4.0 * (1 - k), 0])
            if k >= 1.0:
                self.state = 'ready'


# ---------------- conveyor (no stopper): totes park at the pick-off point ----------------
class Belt:
    MIN_GAP = 0.55

    def __init__(self):
        self.totes = []
        self.waiting = None            # tote parked at the pick-off point
        self.now = 0.0

    def add(self, tote, pos):
        tote.state = 'belt'
        tote.x = tote.last_x = pos[0]
        tote.t_belt = self.now
        self.totes.append(tote)

    def release(self, tote):
        if tote in self.totes:
            self.totes.remove(tote)
        if self.waiting is tote:
            self.waiting = None

    def clear_at(self, x):
        return all(not (-1.5 < t.x - x < 0.7) for t in self.totes)

    def update(self, dt):
        limit = PICK_X
        for t in sorted(self.totes, key=lambda q: -q.x):
            if t.state == 'belt':
                nx = min(t.x + BELT_SPEED * dt, limit)
                if abs(nx - t.last_x) > 1e-5:
                    t.last_x = nx
                    t.x = nx
                    t.move([nx, BELT_Y, ON_BELT_Z])
                if t.x >= PICK_X - 1e-6 and self.waiting is None:
                    t.state = 'waiting'
                    self.waiting = t
            limit = t.x - self.MIN_GAP


# ---------------- the single sorter robot ----------------
class Sorter:
    """Takes each tote at the end of the belt, reads its label and puts it on the hand-off
    table of its destination. It never leaves its spot."""

    T_REACH = (0.0, 1.0)
    T_GRAB = (1.0, 1.8)
    T_RELEASE = 2.2
    T_TURN1 = (1.8, 3.6)
    T_DROP = (3.6, 4.4)
    T_LOWER = (4.4, 5.4)
    T_TURN2 = (4.8, 6.6)

    def __init__(self, belt, tables):
        self.belt = belt
        self.tables = tables
        self.px, self.py = PICK_X, SORT_Y
        self.prio = -1
        self.hum = AstiRobot(PICK_X, [0.95, 0.95, 0.95], 'ASTI_sorter', y0=SORT_Y)
        self.state = 'idle'
        self.lt = 0.0
        self.tote = None
        self.table = None
        self.placed = self.released = False
        self.sorted = 0
        self.wait_sum = 0.0
        self.wait_max = 0.0

    def update(self, t, dt):
        if self.state == 'idle':
            w = self.belt.waiting
            if w is not None and w.state == 'waiting' and self.tables[w.dest].state == 'free':
                self.tote = w
                w.state = 'claimed'
                self.table = self.tables[w.dest]
                self.table.state = 'reserved'
                wait = t - w.t_belt
                self.wait_sum += wait
                self.wait_max = max(self.wait_max, wait)
                self.state = 'cycle'
                self.lt = 0.0
                self.placed = self.released = False
            else:
                return
        self.lt += dt
        lt = self.lt
        yt = self.table.sorter_yaw
        yaw = yt * (seg(lt, *self.T_TURN1) - seg(lt, *self.T_TURN2))
        self.hum.pose_xy(self.px, self.py, yaw, seg(lt, *self.T_REACH) - seg(lt, *self.T_LOWER))

        tote = self.tote
        hand = self.hum.hand_point()
        belt_pos = [PICK_X, BELT_Y, ON_BELT_Z]
        if not self.placed:
            if lt < self.T_GRAB[0]:
                pass
            elif lt < self.T_GRAB[1]:
                tote.move(arc(belt_pos, hand, seg(lt, *self.T_GRAB)))
            elif lt < self.T_DROP[0]:
                tote.move(hand)
                tote.set_yaw(yaw)
            elif lt < self.T_DROP[1]:
                tote.move(arc(hand, self.table.pos, seg(lt, *self.T_DROP)))
                tote.set_yaw(yaw)
            else:
                self.placed = True
                tote.set_yaw(0.0)
                tote.move(self.table.pos)
                tote.state = 'table'
                self.table.tote = tote
                self.table.state = 'full'
                self.sorted += 1
        if lt >= self.T_RELEASE and not self.released:
            self.released = True
            self.belt.release(tote)
        if lt >= self.T_TURN2[1]:
            self.state = 'idle'


# ---------------- carrier robots: table -> site, with obstacle / robot avoidance ----------------
class Carrier:
    def __init__(self, dest, table, site, planner, prio):
        self.dest = dest
        self.table = table
        self.site = site
        self.planner = planner
        self.prio = prio                        # lower number = higher priority
        self.px, self.py = table.stand
        self.yaw = table.carrier_yaw
        self.v = 0.0                            # forward speed
        self.w = 0.0                            # turning speed
        self.hum = AstiRobot(self.px, DEST_COL[dest], 'ASTI_carrier_' + DEST_NAMES[dest], y0=self.py)
        self.others = []
        self.state = 'wait'
        self.lt = 0.0
        self.tote = None
        self.slot = None
        self.placed = False
        self.path = []
        self.goal = None
        self.replan_t = 0.0
        self.fail_t = 0.0
        self.delivered = 0
        self.replans = 0
        self.yield_time = 0.0
        self.trip_len = 0.0
        self.carry = 0.0

    # --- motion primitives (acceleration limited -> smooth) ---
    def _steer(self, w_des, dt):
        self.w += max(-ANG_ACCEL * dt, min(ANG_ACCEL * dt, w_des - self.w))
        self.yaw += self.w * dt

    def turn_to(self, target, dt):
        """Smooth turn in place. Returns True when the heading is reached."""
        self.v = 0.0
        err = angdiff(target, self.yaw)
        if abs(err) < 0.02 and abs(self.w) < 0.3:
            self.yaw = target
            self.w = 0.0
            return True
        w_des = math.copysign(min(TURN_RATE, 0.9 * math.sqrt(2 * ANG_ACCEL * abs(err)) + 0.05), err)
        self._steer(w_des, dt)
        return False

    def must_yield(self):
        fx, fy = -math.sin(self.yaw), math.cos(self.yaw)
        for o in self.others:
            dx, dy = o.px - self.px, o.py - self.py
            d = math.hypot(dx, dy)
            if d < AVOID_DIST and o.prio < self.prio and (dx * fx + dy * fy) / max(d, 1e-6) > 0.2:
                return True
        return False

    def set_goal(self, goal):
        self.goal = goal
        self.path = []
        self.replan_t = 0.0
        self.fail_t = 0.0

    def drive(self, dt):
        """Follow the planned path with smooth acceleration / braking. True when the goal is reached."""
        self.replan_t -= dt
        if self.replan_t <= 0.0:
            self.replan_t = 0.5
            pos = (self.px, self.py)
            if (not self.path) or not self.planner.path_ok(self.path, pos, self, self.goal):
                p = self.planner.plan(pos, self.goal, self)
                if p is None and self.fail_t >= 3.0:
                    p = self.planner.plan(pos, self.goal, self, robots=False)
                if p is None:
                    self.path = []
                    self.fail_t += 0.5
                else:
                    if self.path:
                        self.replans += 1
                    self.path = p
                    self.fail_t = 0.0
        if not self.path:                         # no route right now: brake and wait
            self.v = max(0.0, self.v - DECEL * dt)
            self.w *= 0.8
            return False
        wx, wy = self.path[0]
        dx, dy = wx - self.px, wy - self.py
        d = math.hypot(dx, dy)
        last = len(self.path) == 1
        if (last and (d < 0.03 or (d < 0.08 and self.v < 0.06))) or (not last and d < 0.15):
            self.path.pop(0)
            if last:
                self.v = 0.0
                self.w = 0.0
                return True
            return False
        err = angdiff(math.atan2(-dx, dy), self.yaw)
        self._steer(max(-TURN_RATE, min(TURN_RATE, 3.0 * err)), dt)
        rem = d
        for a, b in zip(self.path, self.path[1:]):
            rem += math.hypot(b[0] - a[0], b[1] - a[1])
        v_t = WALK_SPEED * max(0.0, 1.0 - abs(err) / 0.7)         # slow down in corners
        v_t = min(v_t, math.sqrt(1.6 * DECEL * max(rem - 0.03, 0.0)), 1.5 * rem + 0.02)   # brake smoothly to the goal
        if self.must_yield():
            v_t = 0.0
            self.yield_time += dt
        acc = ACCEL if v_t > self.v else 1.5 * DECEL
        self.v += max(-acc * dt, min(acc * dt, v_t - self.v))
        step = min(self.v * dt, d)
        self.px += dx / d * step
        self.py += dy / d * step
        self.trip_len += step
        return False

    # --- work cycle ---
    def update(self, t, dt):
        s = self.state
        if s == 'wait':
            done = self.turn_to(self.table.carrier_yaw, dt)
            if done and self.table.state == 'full' and self.site.ready():
                self.tote = self.table.tote
                self.table.state = 'claimed'
                self.slot = self.site.reserve()
                self.state = 'reach'
                self.lt = 0.0
                self.placed = False
        elif s == 'reach':
            self.lt += dt
        elif s == 'go_site':
            if self.drive(dt):
                self.state = 'turn_site'
        elif s == 'turn_site':
            if self.turn_to(PI, dt):
                self.state = 'place'
                self.lt = 0.0
        elif s == 'place':
            self.lt += dt
        elif s == 'go_home':
            if self.drive(dt):
                self.state = 'wait'

        if s == 'reach':
            self.carry = seg(self.lt, 0.0, 1.0)
        elif s in ('go_site', 'turn_site'):
            self.carry = 1.0
        elif s == 'place':
            self.carry = 1.0 - seg(self.lt, 1.4, 2.0)
        else:
            self.carry = 0.0
        self.hum.pose_xy(self.px, self.py, self.yaw, self.carry)

        tote = self.tote
        hand = self.hum.hand_point()
        if s == 'reach':
            lt = self.lt
            if lt >= 0.3:
                tote.move(arc(self.table.pos, hand, seg(lt, 0.3, 1.4)))
            if lt >= 1.4:
                tote.move(hand)
                self.table.state = 'free'
                self.table.tote = None
                tote.state = 'carried'
                self.trip_len = 0.0
                self.set_goal(self.slot['stand'])
                self.state = 'go_site'
        elif s in ('go_site', 'turn_site'):
            tote.move(hand)
            tote.set_yaw(self.yaw)
        elif s == 'place':
            lt = self.lt
            if not self.placed:
                if lt < 0.2:
                    tote.move(hand)
                    tote.set_yaw(self.yaw)
                elif lt < 1.4:
                    tote.move(arc(hand, self.slot['pos'], seg(lt, 0.2, 1.4)))
                    tote.set_yaw(self.yaw)
                else:
                    self.placed = True
                    tote.set_yaw(0.0)
                    tote.move(self.slot['pos'])
                    self.site.arrived(tote, t)
                    self.delivered += 1
            if lt >= 2.0:
                self.tote = None
                self.set_goal(self.table.stand)
                self.state = 'go_home'


def report(t, racks, belt, sorter, sites, carriers, dyn):
    stock = ' '.join('%d' % r.count() for r in racks)
    picked = sum(r.picked for r in racks)
    per_site = ' '.join('%s:%d' % (DEST_NAMES[c.dest], c.total) for c in sites)
    disp = sum(c.dispatched for c in sites)
    avg_wait = sorter.wait_sum / sorter.sorted if sorter.sorted else 0.0
    replans = sum(c.replans for c in carriers)
    yields = sum(c.yield_time for c in carriers)
    print('t=%5.0fs | racks [%s] picked %d | belt %d | sorted %d (wait avg %.1fs max %.1fs) | '
          'stacked %s | pallets sent %d | temp obstacles %d (spawned %d) | re-plans %d | yield %.0fs'
          % (t, stock, picked, len(belt.totes), sorter.sorted, avg_wait, sorter.wait_max,
             per_site, disp, len(dyn.items), dyn.spawned, replans, yields))


def main():
    try:
        sim.stopSimulation()
        while sim.getSimulationState() != sim.simulation_stopped:
            time.sleep(0.1)
    except Exception:
        pass
    try:
        sim.closeScene()
    except Exception:
        pass

    print('Building warehouse (this takes a little while)...')
    del STATIC_RECTS[:]
    build_environment()
    build_storage()
    build_conveyor()
    build_obstacles()
    belt = Belt()
    tables = [Table(d) for d in range(3)]
    sites = [Site(x, d) for d, x in enumerate(SITE_X)]
    add_rect(PICK_X, SORT_Y, 2 * ASTI_RADIUS, 2 * ASTI_RADIUS)                     # the sorter's own footprint
    sorter = Sorter(belt, tables)

    planner = Planner(STATIC_RECTS)
    carriers = [Carrier(d, tables[d], sites[d], planner, d) for d in range(3)]
    for c in carriers:
        c.others = [sorter] + [o for o in carriers if o is not c]
    planner.robots = carriers
    keepouts = [(PICK_X, SORT_Y)] + [tb.stand for tb in tables] + [(s.cx, s.cy + STAND_OFF) for s in sites]
    dyn = DynObstacles(planner, carriers + [sorter], keepouts)
    planner.dyn = dyn

    colors = ([0.1, 0.8, 0.9], [0.95, 0.85, 0.05], [0.9, 0.25, 0.7], [0.95, 0.95, 0.95])
    racks, pickers = [], []
    for i, x in enumerate(LANES):
        rack = FlowRack(x)
        racks.append(rack)
        pickers.append(Picker(x, colors[i % len(colors)], 'ASTI_picker_%d' % (i + 1),
                              START_DELAYS[i % len(START_DELAYS)], rack, belt))
    WORLD.update(pickers=pickers, racks=racks, belt=belt, sorter=sorter, carriers=carriers,
                 sites=sites, tables=tables, planner=planner, dyn=dyn)

    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'humanoid_warehouse.ttt')
    try:
        sim.saveScene(path)
        print('Scene saved to', path)
    except Exception as e:
        print('Could not save scene:', e)

    client.setStepping(True)
    sim.startSimulation()
    dt = sim.getSimulationTimeStep()
    STEP_DT[0] = dt
    print('Running... press Stop in CoppeliaSim or Ctrl+C here to end.')
    next_report = STATS_EVERY
    try:
        while True:
            t = sim.getSimulationTime()
            belt.now = t
            for p in pickers:
                p.update(t, dt)
            for r in racks:
                r.update(t)
            sorter.update(t, dt)
            belt.update(dt)
            for c in carriers:
                c.update(t, dt)
            dyn.update(t)
            for s in sites:
                s.update(t)
            if t >= next_report:
                report(t, racks, belt, sorter, sites, carriers, dyn)
                next_report += STATS_EVERY
            client.step()
    except KeyboardInterrupt:
        pass
    sim.stopSimulation()


if __name__ == '__main__':
    try:
        main()
    except Exception as e:
        print('ERROR:', e)
        input('Copy the error above and send it to me. Press Enter to close.')