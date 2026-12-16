"""Runs the real Palletizer module against a STAND-IN cell (no Viam server, no physics).

The stand-in moves the gripper exactly where it is told. So this tests the module's
logic (slots, order, clearance, recovery), NOT real grasping or arm motion.
Usage, from the repo root: python tests/run_50.py .
"""
import asyncio, csv, logging, pathlib, random, sys
sys.path.insert(0, str(pathlib.Path(sys.argv[1]) / "src"))
from models import palletizer as P
logging.disable(logging.CRITICAL)

RUNS, TOL = 50, 1.0                 # a box is correct within 1 mm on x, y and z
C, R, L, H = 2, 2, 2, 100.0
W, D = P.BOX_W, P.BOX_L
real_sleep = asyncio.sleep
async def no_wait(_): await real_sleep(0)
P.asyncio = type("A", (), {"sleep": staticmethod(no_wait)})   # skip retry waits

class Cell:
    def __init__(s, rng, drop):
        s.rng, s.drop = rng, drop
        s.pallet = (rng.uniform(300, 700), rng.uniform(-300, 300), rng.uniform(0, 200))
        s.pickup = (rng.uniform(-200, 100), rng.uniform(500, 800), 300.0)
        s.tip, s.held, s.down, s.hits, s.drops = (0, 0, 900), False, [], 0, 0
    async def link(s):              # a call that may be lost before it is carried out
        await real_sleep(0)
        if s.rng.random() < s.drop:
            s.drops += 1; raise ConnectionError("dropped")
    def overlaps(s, tip):           # does the held box cut into a placed one?
        x, y, z = tip[0], tip[1], tip[2] - H / 2
        return any(abs(x-a) < W-TOL and abs(y-b) < D-TOL and abs(z-c) < H-TOL for a, b, c in s.down)

class Motion:
    def __init__(s, c): s.c = c
    async def move(s, component_name, destination, world_state=None, **k):
        await s.c.link(); p = destination.pose; end = (p.x, p.y, p.z)
        if s.c.held:
            # With obstacles given, the planner routes the path; check the end only.
            fr = [1.0] if world_state else [i / 50 for i in range(51)]
            if any(s.c.overlaps([a + (b-a)*f for a, b in zip(s.c.tip, end)]) for f in fr): s.c.hits += 1
        s.c.tip = end; return True
class Gripper:
    def __init__(s, c): s.c = c
    async def grab(s):
        await s.c.link(); x, y, z = s.c.pickup
        s.c.held = abs(s.c.tip[0]-x) < 5 and abs(s.c.tip[1]-y) < 5 and 0 <= z - s.c.tip[2] <= 20
        return s.c.held
    async def open(s):
        await s.c.link()
        if s.c.held: s.c.down.append((s.c.tip[0], s.c.tip[1], s.c.tip[2] - H / 2))
        s.c.held = False
class Dev:
    def __init__(s, c, kind): s.c, s.kind = c, kind
    async def do_command(s, cmd, **k):
        await s.c.link()
        if s.kind == "pallet":
            x, y, z = s.c.pallet
            return {"x": x, "y": y, "z": z - 10} if "get_visual_pose" in cmd else {"thickness_mm": 20}
        if s.kind == "pick" and "take" not in cmd:
            x, y, z = s.c.pickup
            return dict(x=x, y=y, z=z + (300 if "get_pick_home_pose" in cmd else 0), o_x=0, o_y=0, o_z=-1, theta=0)
        return {}

def build(cell):
    m = P.Palletizer("test")
    m.gripper, m.motion = Gripper(cell), Motion(cell)
    m.pallet, m.pick_station, m.sequencer = Dev(cell, "pallet"), Dev(cell, "pick"), Dev(cell, "seq")
    m.columns, m.rows, m.layers, m.box_h = C, R, L, H
    m.placed, m._top, m.box_detect, m.pallet_empty, m.tray_dock = [], None, None, None, None
    return m

def expected(cell):                 # worked out here, not taken from the module
    cx, cy, top = cell.pallet
    return [(cx + sx*W/2, cy + sy*D/2, top + lv*H + H/2) for lv in (0, 1) for sy in (-1, 1) for sx in (-1, 1)]

async def trial(seed, drop, sabotage=False):
    cell = Cell(random.Random(seed), drop); m = build(cell); err = ""
    if sabotage:
        good = m.place_pose
        m.place_pose = lambda *a: (lambda p: (p[0] + 5, p[1], p[2]))(good(*a))
    try: await m.do_command({"command": "pack"})
    except Exception as e: err = type(e).__name__
    ok = sum(all(abs(a-b) <= TOL for a, b in zip(g, w)) for g, w in zip(cell.down, expected(cell)))
    return dict(seed=seed, correct=ok, collisions=cell.hits, dropped_calls=cell.drops, error=err)

async def main():
    here = pathlib.Path(__file__).parent; rows = []
    for name, drop, bad in (("normal", 0, 0), ("1% calls dropped", .01, 0), ("checker test: 5 mm off", 0, 1)):
        rs = [await trial(i, drop, bad) for i in range(RUNS)]
        rows += [dict(test=name, **r) for r in rs]
        print(f"{name}: full pallets {sum(r['correct']==8 and not r['error'] for r in rs)}/{RUNS}, boxes correct "
              f"{sum(r['correct'] for r in rs)}/{RUNS*8}, collisions {sum(r['collisions'] for r in rs)}, "
              f"runs with a dropped call {sum(r['dropped_calls']>0 for r in rs)}, stopped with error {sum(bool(r['error']) for r in rs)}")
    with open(here / "results.csv", "w", newline="") as f:
        w = csv.DictWriter(f, rows[0]); w.writeheader(); w.writerows(rows)
    cell = Cell(random.Random(0), 0); m = build(cell)
    try: print("autopack 9:", await asyncio.wait_for(m.do_command({"command": "autopack", "max_boxes_to_pack": 9}), 5))
    except asyncio.TimeoutError: print(f"autopack 9: STUCK after {len(cell.down)} boxes (stopped after 5 s)")
asyncio.run(main())
