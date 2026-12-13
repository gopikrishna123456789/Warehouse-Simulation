"""
Realistic humanoid warehouse for CoppeliaSim (4.6 or newer)  -  revised workflow

Digit-style humanoid robots do ALL the work - no AGVs, no diverters, no belt barriers:

  PICK    four picker robots each have a gravity-flow rack. A picker walks to its rack,
          takes the front tote, carries it to the conveyor and places it on the belt.
  SORT    ONE sorter robot stands at the end of the belt. Totes ride to the pick-off
          point (no stopper / barrier - the belt simply parks the tote there), the sorter
          lifts it, reads the coloured destination label, turns and puts it on the hand-off
          table of its destination (A red / B green / C orange).
  CARRY   THREE carrier robots (one per destination) wait at their hand-off table. When a
          tote arrives the carrier takes it and WALKS it to its own designated site, using
          A* path planning on an obstacle grid:
            * static obstacles (pallets of boxes, forklift, pillar, barrels, cart) are
              avoided,
            * temporary obstacles pop up in the aisles from time to time; carriers notice
              them, re-plan and take a different way,
            * carriers never walk into each other (other robots are obstacles in the plan,
              and a priority rule makes the lower-priority robot yield).
  STACK   at its site the carrier stands in front of the pallet, crouches / reaches to the
          right level and stacks the tote: 3 columns x 4 layers (12 totes). A full pallet
          is rolled out through the dock door and an empty one rolls in.

The robot is built by this script (styled after Agility Robotics' Digit), no model files.

Run:
  pip install coppeliasim-zmqremoteapi-client
  open CoppeliaSim (empty scene), then:  python digit_warehouse.py
Progress is printed every 10 s. The scene is saved as humanoid_warehouse.ttt next to this script.
"""
import heapq
import math
import os
import random
import time
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require('sim')

PI = math.pi
RNG = random.Random(11)
RNG_DYN = random.Random(5)

# ---------------- settings ----------------
PAYLOAD = 'tote'                # 'tote' (what Digit really handles) or 'carton'
LANES = (-5.0, -3.0, -1.0, 1.0)             # x position of each picker's lane
START_DELAYS = (0.0, 4.0, 8.0, 12.0)        # seconds before each picker starts
RACK_CAPACITY = 4               # totes per flow rack
RESTOCK_BELOW = 1               # restock when the rack holds this many totes or fewer
PICKER_REST = 26.0              # seconds a picker rests between round trips (matches carrier throughput)
RESTOCK_DELAY = 10.0            # seconds before the replenishment arrives
BELT_MAX = 4                    # pickers hold back while this many totes are already on the belt
STATS_EVERY = 10.0              # seconds between console reports

DYN_OBSTACLES = False           # temporary obstacles that appear in the aisles
LOGO_FILE = 'UCD_Logo_resized.jpg'   # picture on the back wall; keep it next to this script
LOGO_POS = (-10.5, 2.8)         # x and height of the logo centre on the back wall
LOGO_WIDTH = 3.4                # metres (height follows the picture's proportions)
SOUTH_WALL = False              # False = no wall in front of the camera (for recording / presentation)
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
HOLD_REACH = 0.50               # tote centre distance in front of the robot
PICK_Y = 3.00                   # where a picker stands to pick
BELT_STAND_Y = -0.35            # where a picker stands to place on the belt
WAIT_Y = BELT_STAND_Y + 0.65    # where a picker waits if the belt is busy
SHELF_TOTE_Y = PICK_Y + HOLD_REACH + 0.12   # front tote slot on the rack
SLOT_PITCH = 0.34               # distance between tote slots in the rack
RACK_DEPTH = RACK_CAPACITY * SLOT_PITCH + 0.15

# sorting point (single sorter) and hand-off tables
PICK_X = 7.4                    # x where a tote parks at the end of the belt
SORT_Y = -1.65                  # where the sorter stands (faces +y to take the tote)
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
STAND_OFF = 0.50                # carrier stands this far in front of the stack (+y side)

# navigation grid (carriers only walk in the aisle south of the belt)
GX0, GX1 = -1.0, 15.5
GY0, GY1 = -12.0, -1.35
RES = 0.10
R_INFL = 0.50                   # obstacle inflation = robot radius + carried tote + margin
WALK_SPEED = 1.05               # m/s while walking
TURN_RATE = 2.2                 # rad/s
AVOID_DIST = 0.95               # robot-to-robot yield distance

# humanoid dimensions (Digit-like)
SHOULDER_Z = 1.36
SHOULDER_X = 0.23
L_UPPER = 0.30                  # shoulder -> elbow
L_FORE = 0.36                   # elbow -> hand centre

# gait
PELVIS_Z = 0.85
GAIT_CYCLE = 0.80
STANCE_FRACTION = 0.60
FOOT_LIFT = 0.09
FOOT_Y0 = 0.06
ANKLE_Z = 0.07
LEG_THIGH = (-0.10, 0.38)
LEG_SHIN = (0.18, 0.45)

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


def seg(t, t0, t1):
    k = max(0.0, min(1.0, (t - t0) / (t1 - t0)))
    return k * k * (3 - 2 * k)


def angdiff(a, b):
    """Smallest signed difference a - b, in (-pi, pi]."""
    return (a - b + PI) % (2 * PI) - PI


def add_rect(x, y, w, d):
    STATIC_RECTS.append((x - w / 2, y - d / 2, x + w / 2, y + d / 2))


def arm_ik(reach, height):
    dy, dz = reach, height - SHOULDER_Z
    r = math.hypot(dy, dz)
    r = min(r, L_UPPER + L_FORE - 1e-3)
    c = (r * r - L_UPPER ** 2 - L_FORE ** 2) / (2 * L_UPPER * L_FORE)
    bend = math.acos(max(-1.0, min(1.0, c)))
    alpha = math.atan2(dy, -dz)
    shoulder = alpha - math.atan2(L_FORE * math.sin(bend), L_UPPER + L_FORE * math.cos(bend))
    return shoulder, bend


ARM_SHOULDER, ARM_ELBOW = arm_ik(HOLD_REACH, HOLD_Z)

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
    add_logo()
    # south wall (dispatch dock doors, one per destination) - optional, removed for recording
    if SOUTH_WALL:
        cuboid([30, 0.3, 5.0], [1.5, -13.6, 2.5], [0.84, 0.85, 0.88])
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


# ---------------- Digit-style humanoid ----------------
L1_LEG = math.hypot(*LEG_THIGH)
L2_LEG = math.hypot(*LEG_SHIN)
TH1_REST = math.atan2(LEG_THIGH[0], LEG_THIGH[1])
TH2_REST = math.atan2(LEG_SHIN[0], LEG_SHIN[1])
TORSO_PIVOT_TO_SHOULDER = SHOULDER_Z - 0.90


def leg_ik(hip_y, hip_z, ank_y, ank_z):
    dy, dz = ank_y - hip_y, hip_z - ank_z
    d = min(max(math.hypot(dy, dz), abs(L1_LEG - L2_LEG) + 1e-3), L1_LEG + L2_LEG - 1e-3)
    cos_a = (L1_LEG ** 2 + d ** 2 - L2_LEG ** 2) / (2 * L1_LEG * d)
    alpha = math.acos(max(-1.0, min(1.0, cos_a)))
    th1 = math.atan2(dy, dz) - alpha
    ky = hip_y + L1_LEG * math.sin(th1)
    kz = hip_z - L1_LEG * math.cos(th1)
    th2 = math.atan2(ank_y - ky, kz - ank_z)
    return th1, th2


def arm_ik_at(sh_y, sh_z, reach, height):
    dy, dz = reach - sh_y, height - sh_z
    r = min(math.hypot(dy, dz), L_UPPER + L_FORE - 1e-3)
    r = max(r, abs(L_UPPER - L_FORE) + 1e-3)
    c = (r * r - L_UPPER ** 2 - L_FORE ** 2) / (2 * L_UPPER * L_FORE)
    bend = math.acos(max(-1.0, min(1.0, c)))
    alpha = math.atan2(dy, -dz)
    sh = alpha - math.atan2(L_FORE * math.sin(bend), L_UPPER + L_FORE * math.cos(bend))
    return sh, bend


def foot_trajectory(u, amp):
    stride = STANCE_FRACTION * GAIT_CYCLE * amp
    if u < STANCE_FRACTION:
        p = u / STANCE_FRACTION
        return stride * (0.5 - p), 0.0
    q = (u - STANCE_FRACTION) / (1.0 - STANCE_FRACTION)
    e = q * q * (3 - 2 * q)
    return stride * (-0.5 + e), FOOT_LIFT * amp * math.sin(PI * q)


class Humanoid:
    """Logistics humanoid modelled on Agility Robotics' Digit. Faces +y at yaw 0.
    The robot can be placed anywhere on the floor with pose_xy()."""

    def __init__(self, x, color, name, y0=PICK_Y):
        self.x = x                  # x where the model was built (the root dummy sits there)
        self.px = x
        self.py = y0
        self.yaw = 0.0
        self.hold_z = HOLD_Z
        self._cache = {}
        teal = [0.04, 0.58, 0.50]
        white = [0.90, 0.92, 0.94]
        black = [0.07, 0.07, 0.08]
        dark = [0.17, 0.18, 0.20]
        silver = [0.72, 0.74, 0.77]
        grey = [0.45, 0.47, 0.50]
        eye = [0.75, 0.95, 1.0]
        green = [0.2, 0.95, 0.35]

        root = dummy([x, 0, 0], name)
        self.root = root
        self.pelvis = dummy([x, 0, 0.90], name + '_pelvis', root)
        cuboid([0.30, 0.18, 0.12], [x, 0, 0.90], black, self.pelvis)
        self.torso = dummy([x, 0, 0.90], name + '_torso', self.pelvis)

        cuboid([0.34, 0.22, 0.46], [x, 0, 1.20], teal, self.torso)
        cuboid([0.12, 0.012, 0.14], [x, 0.116, 1.27], white, self.torso)
        cuboid([0.30, 0.012, 0.025], [x, 0.116, 1.40], color, self.torso)
        cuboid([0.26, 0.07, 0.30], [x, -0.145, 1.20], dark, self.torso)
        cyl(0.08, 0.06, [x, 0, 1.46], black, self.torso)
        cuboid([0.20, 0.17, 0.13], [x, 0, 1.57], white, self.torso)
        cuboid([0.17, 0.02, 0.07], [x, 0.088, 1.57], black, self.torso)
        for ex in (-0.04, 0.04):
            cuboid([0.045, 0.006, 0.03], [x + ex, 0.099, 1.57], eye, self.torso)
        cuboid([0.10, 0.006, 0.012], [x, 0.088, 1.632], green, self.torso)

        self.hips, self.knees, self.ankles = [], [], []
        for side in (-1, 1):
            hx = x + side * 0.11
            hip_p = (hx, 0, 0.90)
            knee_p = (hx, hip_p[1] + LEG_THIGH[0], hip_p[2] - LEG_THIGH[1])
            ank_p = (hx, knee_p[1] + LEG_SHIN[0], knee_p[2] - LEG_SHIN[1])
            hip = dummy(list(hip_p), name + '_hip', self.pelvis)
            shell = cyl(0.15, 0.10, list(hip_p), black, hip)
            setori(shell, [0, PI / 2, 0])
            limb(0.10, hip_p, knee_p, teal, hip)
            knee = dummy(list(knee_p), name + '_knee', hip)
            kcap = cyl(0.11, 0.09, list(knee_p), black, knee)
            setori(kcap, [0, PI / 2, 0])
            limb(0.045, knee_p, ank_p, silver, knee)
            ankle = dummy(list(ank_p), name + '_ankle', knee)
            sphere(0.06, list(ank_p), grey, ankle)
            cuboid([0.11, 0.27, 0.025], [hx, ank_p[1] + 0.06, 0.0125], silver, ankle)
            self.hips.append(hip)
            self.knees.append(knee)
            self.ankles.append(ankle)

        self.shoulders, self.elbows = [], []
        el_z = SHOULDER_Z - L_UPPER
        for side in (-1, 1):
            sx = x + side * SHOULDER_X
            sh = dummy([sx, 0, SHOULDER_Z], name + '_shoulder', self.torso)
            sphere(0.12, [sx, 0, SHOULDER_Z], black, sh)
            cyl(0.07, L_UPPER, [sx, 0, SHOULDER_Z - L_UPPER / 2], dark, sh)
            el = dummy([sx, 0, el_z], name + '_elbow', sh)
            sphere(0.085, [sx, 0, el_z], black, el)
            cyl(0.065, L_FORE - 0.06, [sx, 0, el_z - (L_FORE - 0.06) / 2], silver, el)
            cyl(0.07, 0.04, [sx, 0, el_z - L_FORE + 0.08], black, el)
            cuboid([0.025, 0.15, 0.11], [sx - side * 0.01, 0, el_z - L_FORE], silver, el)
            self.shoulders.append(sh)
            self.elbows.append(el)

        self.pose_xy(x, y0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    def _set(self, key, handle, ori, rel):
        val = tuple(round(v, 3) for v in ori)
        if self._cache.get(key) != val:
            self._cache[key] = val
            setori(handle, list(ori), rel)

    def pose(self, ry, yaw, arm_raise, phase, walk, march, crouch, dx=0.0, hold_z=HOLD_Z):
        """Lane-based pose used by the pickers (x fixed to the build x plus dx)."""
        self.pose_xy(self.x + dx, ry, yaw, arm_raise, phase, walk, march, crouch, hold_z)

    def pose_xy(self, px, py, yaw, arm_raise, phase, walk, march, crouch, hold_z=HOLD_Z):
        """px, py: world position; yaw: heading (0 = facing +y); arm_raise 0..1 (1 = holding a
        tote); phase: gait phase in cycles; walk: walking amplitude 0..1; march: stepping in
        place 0..1 (used while turning); crouch: extra knee bend in metres; hold_z: height of
        the hands when holding a tote."""
        self.yaw = yaw
        self.px = px
        self.py = py
        self.hold_z = hold_z
        self._set('root', self.root, [0, 0, yaw], sim.handle_world)
        key = (round(px, 4), round(py, 4))
        if self._cache.get('pos') != key:
            self._cache['pos'] = key
            setpos(self.root, [px, py, 0])

        k = max(0.0, min(1.0, arm_raise))
        active = max(walk, 0.6 * march)

        pel_z = PELVIS_Z - 0.05 * active - crouch + 0.012 * walk * math.cos(4 * PI * phase)
        pz = round(pel_z, 4)
        if self._cache.get('pelz') != pz:
            self._cache['pelz'] = pz
            setpos(self.pelvis, [0, 0, pz], self.root)
        lean = 0.06 * walk + 0.05 * march + 0.08 * k + 0.4 * crouch
        self._set('torso', self.torso, [-lean, 0, 0], sim.handle_parent)

        for i in range(2):
            u = (phase + 0.5 * i) % 1.0
            if walk > 1e-3:
                fy, fz = foot_trajectory(u, walk)
            else:
                fy, fz = 0.0, 0.0
            if march > 1e-3:
                fz += FOOT_LIFT * 0.8 * march * max(0.0, math.sin(2 * PI * u))
            th1, th2 = leg_ik(0.0, pel_z, FOOT_Y0 + fy, ANKLE_Z + fz)
            hip_rel = th1 - TH1_REST
            knee_rel = th2 - TH2_REST - hip_rel
            self._set('hip%d' % i, self.hips[i], [hip_rel, 0, 0], sim.handle_parent)
            self._set('kn%d' % i, self.knees[i], [knee_rel, 0, 0], sim.handle_parent)
            self._set('an%d' % i, self.ankles[i], [-(hip_rel + knee_rel), 0, 0], sim.handle_parent)

        th_t = -lean
        sh_y = -TORSO_PIVOT_TO_SHOULDER * math.sin(th_t)
        sh_z = pel_z + TORSO_PIVOT_TO_SHOULDER * math.cos(th_t)
        ik_sh, ik_el = arm_ik_at(sh_y, sh_z, HOLD_REACH, hold_z)
        for i in range(2):
            u = (phase + 0.5 * i) % 1.0
            free_sh = -0.45 * walk * math.cos(2 * PI * u) + 0.15 * march * math.sin(2 * PI * u)
            free_el = 0.15 + 0.35 * walk + 0.1 * march
            world_sh = (1 - k) * free_sh + k * ik_sh
            elbow = (1 - k) * free_el + k * ik_el
            self._set('sh%d' % i, self.shoulders[i], [world_sh - th_t, 0, 0], sim.handle_parent)
            self._set('el%d' % i, self.elbows[i], [elbow, 0, 0], sim.handle_parent)

    def hand_point(self):
        fx = -math.sin(self.yaw) * HOLD_REACH
        fy = math.cos(self.yaw) * HOLD_REACH
        return [self.px + fx, self.py + fy, self.hold_z]


# ---------------- picker robot work cycle (unchanged) ----------------
class Picker:
    """One humanoid with its own rack: rack -> walk -> conveyor -> walk back."""

    T_REACH = (0.0, 1.5)
    T_GRAB = (1.5, 2.5)
    T_RELEASE = 3.2
    T_TURN1 = (2.5, 4.0)
    T_WALK1 = (4.0, 9.2)
    T_APPROACH = (9.2, 10.2)
    T_PLACE = (10.2, 11.0)
    T_LOWER = (11.0, 12.0)
    T_TURN2 = (12.0, 13.5)
    T_WALK2 = (13.5, 19.0)

    def __init__(self, x, color, name, delay, rack, belt):
        self.x = x
        self.delay = delay
        self.rack = rack
        self.sorter = belt
        self.hum = Humanoid(x, color, name)
        self.state = 'idle'
        self.lt = 0.0
        self.tote = None
        self.released = False
        self.placing = False
        self.placed = False
        self.delivered = 0
        self.waiting_for_belt = 0.0
        self._prev_ry = PICK_Y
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

        raise_k = seg(lt, *self.T_REACH) - seg(lt, *self.T_LOWER)
        yaw = PI * seg(lt, *self.T_TURN1) - PI * seg(lt, *self.T_TURN2)
        ry = (PICK_Y + (WAIT_Y - PICK_Y) * seg(lt, *self.T_WALK1)
              + (BELT_STAND_Y - WAIT_Y) * seg(lt, *self.T_APPROACH)
              - (BELT_STAND_Y - PICK_Y) * seg(lt, *self.T_WALK2))

        speed = abs(ry - self._prev_ry) / dt if dt > 0 else 0.0
        self._prev_ry = ry
        walk = min(1.0, speed / 0.35)
        dist = (PICK_Y - ry) if lt < self.T_LOWER[0] else (ry - BELT_STAND_Y)
        march = 0.0
        for a, b in (self.T_TURN1, self.T_TURN2):
            if a <= lt < b:
                march = seg(lt, a + 0.1, a + 0.4) * (1 - seg(lt, b - 0.3, b))
        phase = dist / GAIT_CYCLE if walk > 0.02 else lt * 1.1
        crouch = (0.06 * (seg(lt, 0.2, 1.2) - seg(lt, 2.0, 3.0))
                  + 0.05 * (seg(lt, 9.8, 10.6) - seg(lt, 11.0, 11.8)))
        self.hum.pose(ry, yaw, raise_k, phase, walk, march, crouch)

        tote = self.tote
        hand = self.hum.hand_point()
        shelf = self.rack.slot_p(0)
        belt_pos = [self.x, BELT_Y, ON_BELT_Z]
        if not self.placed:
            if lt < self.T_GRAB[0]:
                tote.move(shelf)
            elif lt < self.T_GRAB[1]:
                tote.move(lerp(shelf, hand, seg(lt, *self.T_GRAB)))
            elif lt < self.T_PLACE[0]:
                tote.move(hand)
                tote.set_yaw(yaw)
            elif lt < self.T_PLACE[1]:
                tote.move(lerp(hand, belt_pos, seg(lt, *self.T_PLACE)))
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
                    self.mark(g, (o.px - 0.30, o.py - 0.30, o.px + 0.30, o.py + 0.30), R_INFL)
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
    T_TURN1 = (1.8, 3.0)
    T_DROP = (3.0, 3.6)
    T_LOWER = (3.6, 4.4)
    T_TURN2 = (4.4, 5.6)

    def __init__(self, belt, tables):
        self.belt = belt
        self.tables = tables
        self.px, self.py = PICK_X, SORT_Y
        self.prio = -1
        self.hum = Humanoid(PICK_X, [0.95, 0.95, 0.95], 'Digit_sorter', y0=SORT_Y)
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
        raise_k = seg(lt, *self.T_REACH) - seg(lt, *self.T_LOWER)
        yaw = yt * (seg(lt, *self.T_TURN1) - seg(lt, *self.T_TURN2))
        march = 0.0
        for a, b in (self.T_TURN1, self.T_TURN2):
            if a <= lt < b:
                march = seg(lt, a + 0.1, a + 0.4) * (1 - seg(lt, b - 0.3, b))
        phase = lt * 1.1
        crouch = 0.04 * (seg(lt, 0.1, 0.8) - seg(lt, 1.6, 2.3))
        self.hum.pose_xy(self.px, self.py, yaw, raise_k, phase, 0.0, march, crouch, HOLD_Z)

        tote = self.tote
        hand = self.hum.hand_point()
        belt_pos = [PICK_X, BELT_Y, ON_BELT_Z]
        if not self.placed:
            if lt < self.T_GRAB[0]:
                pass
            elif lt < self.T_GRAB[1]:
                tote.move(lerp(belt_pos, hand, seg(lt, *self.T_GRAB)))
            elif lt < self.T_DROP[0]:
                tote.move(hand)
                tote.set_yaw(yaw)
            elif lt < self.T_DROP[1]:
                tote.move(lerp(hand, self.table.pos, seg(lt, *self.T_DROP)))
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
        self.hum = Humanoid(self.px, DEST_COL[dest], 'Digit_carrier_' + DEST_NAMES[dest], y0=self.py)
        self.others = []
        self.state = 'wait'
        self.lt = 0.0
        self.tote = None
        self.slot = None
        self.placed = False
        self.phase = 0.0
        self.path = []
        self.goal = None
        self.replan_t = 0.0
        self.fail_t = 0.0
        self.raise_k = 0.0
        self.delivered = 0
        self.replans = 0
        self.yield_time = 0.0
        self.trip_len = 0.0

    # --- motion primitives ---
    def turn_to(self, target, dt):
        err = angdiff(target, self.yaw)
        step = max(-TURN_RATE * dt, min(TURN_RATE * dt, err))
        self.yaw += step
        return abs(err - step) < 0.03, abs(err) > 0.03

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
        """Walk along the planned path. Returns (walk, march, arrived)."""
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
        if not self.path:
            return 0.0, 0.0, False
        wx, wy = self.path[0]
        dx, dy = wx - self.px, wy - self.py
        d = math.hypot(dx, dy)
        if d < 0.06:
            self.path.pop(0)
            return 0.0, 0.0, (not self.path)
        err = angdiff(math.atan2(-dx, dy), self.yaw)
        step = max(-TURN_RATE * dt, min(TURN_RATE * dt, err))
        self.yaw += step
        if abs(err - step) > 0.5:
            self.phase += dt * 1.1
            return 0.0, 1.0, False
        if self.must_yield():
            self.yield_time += dt
            return 0.0, 0.0, False
        sp = min(WALK_SPEED * dt, d)
        self.px += dx / d * sp
        self.py += dy / d * sp
        self.trip_len += sp
        self.phase += sp / GAIT_CYCLE
        return 1.0, 0.0, False

    # --- work cycle ---
    def update(self, t, dt):
        walk = march = crouch = 0.0
        hold_z = HOLD_Z
        s = self.state

        if s == 'wait':
            done, turning = self.turn_to(self.table.carrier_yaw, dt)
            march = 1.0 if turning else 0.0
            if turning:
                self.phase += dt * 1.1
            self.raise_k = 0.0
            if done and self.table.state == 'full' and self.site.ready():
                self.tote = self.table.tote
                self.table.state = 'claimed'
                self.slot = self.site.reserve()
                self.state = 'reach'
                self.lt = 0.0
                self.placed = False
        elif s == 'reach':
            self.lt += dt
            lt = self.lt
            self.raise_k = seg(lt, 0.0, 1.0)
            crouch = 0.05 * (seg(lt, 0.1, 0.9) - seg(lt, 1.4, 1.8))
        elif s == 'go_site':
            self.raise_k = 1.0
            walk, march, arrived = self.drive(dt)
            crouch = 0.0
            if arrived:
                self.state = 'turn_site'
        elif s == 'turn_site':
            self.raise_k = 1.0
            done, turning = self.turn_to(PI, dt)
            march = 1.0 if turning else 0.0
            if turning:
                self.phase += dt * 1.1
            if done:
                self.state = 'place'
                self.lt = 0.0
        elif s == 'place':
            self.lt += dt
            lt = self.lt
            depth = seg(lt, 0.0, 0.8) - seg(lt, 1.4, 2.2)
            self.raise_k = 1.0 - seg(lt, 1.4, 2.2)
            hold_z = HOLD_Z + (self.slot['hand_z'] - HOLD_Z) * depth
            crouch = min(0.30, max(0.0, (HOLD_Z - self.slot['hand_z']) * 0.85)) * depth
        elif s == 'go_home':
            self.raise_k = 0.0
            walk, march, arrived = self.drive(dt)
            if arrived:
                self.state = 'wait'

        self.hum.pose_xy(self.px, self.py, self.yaw, self.raise_k, self.phase, walk, march, crouch, hold_z)

        tote = self.tote
        hand = self.hum.hand_point()
        if s == 'reach':
            lt = self.lt
            if lt >= 1.0:
                tote.move(lerp(self.table.pos, hand, seg(lt, 1.0, 1.8)))
            if lt >= 1.8:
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
                if lt < 0.8:
                    tote.move(hand)
                    tote.set_yaw(self.yaw)
                elif lt < 1.4:
                    tote.move(lerp(hand, self.slot['pos'], seg(lt, 0.8, 1.4)))
                    tote.set_yaw(self.yaw)
                else:
                    self.placed = True
                    tote.set_yaw(0.0)
                    tote.move(self.slot['pos'])
                    self.site.arrived(tote, t)
                    self.delivered += 1
            if lt >= 2.2:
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
    add_rect(PICK_X, SORT_Y, 0.60, 0.60)                     # the sorter's own footprint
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
        pickers.append(Picker(x, colors[i % len(colors)], 'Digit_%d' % (i + 1),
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