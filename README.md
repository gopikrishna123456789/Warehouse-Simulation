# Humanoid Warehouse Simulation (CoppeliaSim)

A fully scripted warehouse scene for [CoppeliaSim](https://www.coppeliarobotics.com/) (4.6 or newer)
in which humanoid robots do all of the work. Everything - the building, racks, conveyor, totes,
pallets and (for the Digit version) the robots themselves - is generated from Python through the
ZeroMQ remote API, so no model files are needed for the Digit version.

## Two versions

| Script | Robot | Needs extra model file? |
|---|---|---|
| `digit_warehouse.py` | Digit-style humanoid built from primitive shapes by the script, with IK walking gait and arm reach | No |
| `asti_warehouse.py` | CoppeliaSim's built-in **ASTI** humanoid, loaded with `sim.loadModel()` and driven kinematically | ASTI `.ttm` from the model library (auto-detected, or set `ASTI_MODEL_PATH`) |

Both versions share the same workflow and layout.

## Workflow

1. **Pick** - four picker robots each walk to their own gravity-flow rack, take the front tote,
   carry it to the conveyor and place it on the belt. Racks have stock lights and are restocked
   when nearly empty.
2. **Sort** - one sorter robot at the end of the belt lifts each tote, reads its colour label and
   places it on the hand-off table for its destination (A red / B green / C orange). There is no
   stopper or barrier on the belt; totes simply park at the pick-off point.
3. **Carry** - three carrier robots (one per destination) take totes from their table and walk
   them to their site using **A\* path planning** on an inflated-obstacle occupancy grid. They
   avoid static obstacles (pallets, forklift, pillar, barrels, cart) and temporary obstacles that
   pop up in the aisle (re-planning on the fly), and yield to each other by priority.
4. **Stack** - each carrier stacks totes on its pallet (3 columns x 4 layers = 12). A full pallet
   rolls out through the dock door and an empty one rolls in.

Progress is printed to the console every 10 simulated seconds (racks, picked, sorted, stacked,
pallets sent, re-plans, yield time).

## Requirements

- CoppeliaSim 4.6+ (the ZMQ remote API add-on is enabled by default)
- Python 3.8+
- `pip install -r requirements.txt`

## Running

1. Start CoppeliaSim with an **empty scene**.
2. Run one of the scripts:

   ```bash
   python digit_warehouse.py
   # or
   python asti_warehouse.py
   ```

3. The script builds the scene, saves it as `humanoid_warehouse.ttt` next to the script, and
   starts the simulation in stepping mode. Press **Stop** in CoppeliaSim or `Ctrl+C` in the
   terminal to end.

### ASTI version notes

The script searches your CoppeliaSim install for the ASTI model. If it can't find it, open the
model browser (robots > mobile > ASTI), locate the `.ttm`, and set `ASTI_MODEL_PATH` near the top
of `asti_warehouse.py`. If a robot walks backwards or sideways, adjust `ASTI_YAW_OFFSET`
(try `PI`, `PI/2` or `-PI/2`). `ASTI_DEBUG = True` prints the model's joints once, which helps
if the gait looks wrong.

## Configuration

All tunables are constants at the top of each script, for example:

| Setting | Meaning |
|---|---|
| `LANES`, `START_DELAYS` | picker lane positions and start offsets |
| `RACK_CAPACITY`, `RESTOCK_BELOW`, `RESTOCK_DELAY` | rack stock behaviour |
| `PICKER_REST`, `BELT_MAX` | throughput balancing |
| `DYN_OBSTACLES`, `DYN_MAX`, `DYN_EVERY`, `DYN_LIFE` | temporary aisle obstacles |
| `PAYLOAD` | `'tote'` or `'carton'` |
| `SOUTH_WALL` (Digit) | remove the front wall for recording/presentation |
| `WALK_SPEED`, `ACCEL`, `DECEL` | carrier motion (ASTI version) |
| `LOGO_FILE`, `LOGO_POS`, `LOGO_WIDTH` | optional picture on the back wall |

## Repository layout

```
.
├── digit_warehouse.py     # Digit-style humanoid version
├── asti_warehouse.py      # ASTI model version
├── requirements.txt
├── assets/                # optional logo goes here (see assets/README.md)
├── .gitignore
├── LICENSE
└── README.md
```

## License

MIT - see [LICENSE](LICENSE). Replace the copyright holder name before publishing.
Digit is a trademark of Agility Robotics; this project only imitates its general appearance and
is not affiliated with or endorsed by them.
