"""Writes worlds/garage.sdf: the owner's garage for the tool rover (2026-12-14, was a stand-in two-bay garage).

From the owner's measurements, four corner photos (phone 0.5x lens) and the owner's layout sketch (not to scale), all
2026-12-14. Each item says where its numbers came from: OWNER = measured or drawn by the owner, PHOTO = sized from
the photos, GUESS = still to check. Sizes come from the measurements, places and order from the sketch.

The garage is about 22 x 22 ft. Seen from above, with x east and y north (the sketch's top is north):
  north wall  maroon: tool chest (14 in off the west wall), sand blaster, leather chair, Levrack-style shelves
  east wall   grey block: metal shelves, the blue table; the engine hoist stands by the metal shelves
  south wall  the garage door behind the Mustang, the fridge behind the Alfa, the side door by the east corner
  west wall   white
  the 1966 Mustang (west) and the Alfa GTV (east), both nose north

What it tests, beyond mapping: the lidar scans at 116 mm, so it passes UNDER both cars (Mustang body 10 in up, Alfa
13 in) and sees only their tyres, while the rover's head is 384 mm up. The same goes for the shelves, the tool
chest on its casters, the table, the sand blaster on legs and the Levrack shelves (posts at the wall, shelves reaching
out over the floor). The hoist's legs sit below the scan.

Also writes, for sim.launch.py and rover_tour:
  worlds/garage_home.json    the rover's pose on its dock (world frame)
  worlds/garage_tour.json    waypoints for rover_tour, through the aisles of this layout
and docs/garage_plan.png, a top-down plan of the layout (needs matplotlib; skipped without it).

Run:  python tool-rover/ros2/src/garage_buddy_sim/tools/make_garage_world.py
"""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
OUT = os.path.join(PKG, "worlds", "garage.sdf")
HOME_JSON = os.path.join(PKG, "worlds", "garage_home.json")
TOUR_JSON = os.path.join(PKG, "worlds", "garage_tour.json")
PLAN = os.path.normpath(os.path.join(PKG, "..", "..", "docs", "garage_plan.png"))

IN = 0.0254
SIDE = 22 * 12                 # OWNER: about 22 x 22 ft inside
H, T = 2.6, 0.15               # PHOTO: wall height (open joists above), wall thickness
S = SIDE * IN                  # inside size, m; the world origin is the middle of the floor

CONCRETE = (0.62, 0.62, 0.60)
WHITE = (0.88, 0.88, 0.86)
MAROON = (0.42, 0.07, 0.20)
BLOCK = (0.72, 0.72, 0.70)
DOOR = (0.93, 0.93, 0.91)
STEEL = (0.35, 0.36, 0.38)
CHROME = (0.75, 0.76, 0.78)
RED = (0.70, 0.08, 0.07)
BLUE = (0.15, 0.30, 0.65)
LEATHER = (0.50, 0.25, 0.14)
GREEN = (0.45, 0.85, 0.15)
BLACK = (0.08, 0.08, 0.08)
TYRE = (0.05, 0.05, 0.05)
MUSTANG = (0.30, 0.07, 0.08)
ALFA = (0.72, 0.73, 0.74)
GLASS = (0.20, 0.25, 0.28)
ALU = (0.80, 0.81, 0.82)
ORANGE = (0.95, 0.45, 0.10)


def w(xi, yi):
    """Inches from the south-west inside corner -> world metres (origin mid-floor, x east, y north)."""
    return xi * IN - S / 2, yi * IN - S / 2


# ---------------------------------------------------------------------------------------------------------------
# The layout. rect = (x0, x1, y0, y1) in inches from the south-west inside corner; h = height in inches.
# ---------------------------------------------------------------------------------------------------------------
# Cars, both nose north. OWNER: Mustang about 16 x 6 ft, 10 in under it; Alfa about 12 x 5 ft, 13 in under it.
# OWNER sketch: where they stand (Mustang 24 in off the west wall; Alfa 29 in east of it, its tail 37 in from the
# fridge). Inches read off a sketch that is not to scale, so GUESSES within a foot or so.
# OWNER 2026-12-14: Mustang moved back to 16 in from the garage door, 38 in clear in front of the tool chest; the
# rover (8.7 in wide) can just squeeze behind it.
MUSTANG_RECT = (24, 96, 16, 208)
ALFA_RECT = (125, 185, 69, 213)
CARS = [
    # name, rect, clearance in, roof m, beltline m, tyre dia m, tyre width m, wheelbase m, front overhang m, colour
    ("mustang_1966", MUSTANG_RECT, 10, 1.30, 0.85, 0.66, 0.19, 2.74, 0.95, MUSTANG,
     "1966 Mustang coupe, 16 x 6 ft (OWNER), 10 in under it (OWNER)"),
    ("alfa_gtv_1972", ALFA_RECT, 13, 1.31, 0.80, 0.60, 0.165, 2.35, 0.62, ALFA,
     "1972 Alfa GTV, 12 x 5 ft (OWNER), 13 in under it (OWNER), bare body"),
]

# Things along the walls and on the floor.
# kind: box (solid to the floor), raised (solid box on casters or legs from z0), table, shelves, legs_cabinet,
#       cantilever (posts at the wall, shelves out over the floor), hoist, flat (on the wall, nothing to hit);
#       stand, dolly, stool, jack and panel are drawn too, for loose things (engine stand, dolly, ...) when wanted
ITEMS = [
    # north wall, west to east (OWNER: order, the tool chest's size and its 14 in gap, the depths off the wall)
    dict(name="tool_chest", rect=(14, 66, 246, 264), h=63, kind="raised", z0=5, color=RED,
         src="OWNER 52 x 18 x 63 in, 14 in off the west wall (storage behind), body about 5 in up on casters"),
    dict(name="sand_blaster", rect=(66, 108, 234, 264), h=62, kind="legs_cabinet", z0=30, color=STEEL,
         src="OWNER 30 in off the wall; 42 in wide, cabinet on legs from 30 in (GUESS)"),
    dict(name="chair", rect=(110, 150, 225, 264), h=34, kind="box", color=LEATHER,
         src="OWNER 39 in off the wall; leather club chair 40 in wide (GUESS)"),
    dict(name="levrack_shelves", rect=(156, 264, 225, 264), h=84, kind="cantilever", levels=(3.5, 30, 57, 84), color=BLACK,
         src="OWNER Levrack-style, 39 in off the wall, to the east corner (sketch), lowest shelf 2-3 in off the "
             "floor; posts at the wall every 36 in and the upper shelf heights a GUESS"),
    # east wall, north to south (OWNER sketch)
    dict(name="metal_shelves", rect=(240, 264, 156, 220), h=72, kind="shelves", levels=(5, 30, 54, 72), color=STEEL,
         src="OWNER sketch: under the corner of the Levrack shelves; 64 x 24 in, bottom shelf 5 in up (GUESS)"),
    dict(name="blue_table", rect=(230, 264, 82, 154), h=34, kind="table", color=BLUE,
         src="OWNER 6 ft x 34 in deep x 34 in tall, below the metal shelves (sketch)"),
    dict(name="engine_hoist", rect=(190, 224, 176, 210), h=66, kind="hoist", color=RED,
         src="OWNER sketch: by the metal shelves; legs about 3 in tall, pointing west (GUESS)"),
    # south wall, west to east (OWNER sketch)
    dict(name="garage_door", rect=(9, 135, 0, 1), h=84, kind="flat", color=DOOR,
         src="OWNER sketch: behind the Mustang, about 10.5 ft wide (GUESS from the sketch)"),
    dict(name="fridge", rect=(151, 186, 0, 32), h=70, kind="box", color=CHROME,
         src="OWNER 35 x 32 in deep, behind the Alfa (sketch); 70 in tall (GUESS)"),
    dict(name="side_door", rect=(215, 254, 0, 1), h=80, kind="flat", color=(0.45, 0.47, 0.48),
         src="OWNER sketch: by the east corner; keep clear"),
]

# The rover's dock: on the south wall between the fridge and the side door (the dock is 9.4 in wide), the rover
# facing north up the aisle east of the Alfa. OWNER: fine there (2026-12-14).
DOCK_OFF = 0.205               # rover centre to its wall when docked (the dock's CAD)
DOCK = (200, DOCK_OFF / IN, math.pi / 2)   # x in, y in, yaw

# Tour waypoints (inches): out of the dock, west between the fridge and the Alfa, up the aisle between the cars,
# round the Mustang's nose, down and back up the aisle west of it, back down between the cars, up the aisle east of
# the Alfa to the hoist and back, and home.
TOUR_IN = [(200, 50), (110, 50), (110, 218), (12, 218), (12, 20), (12, 218), (110, 218), (110, 50), (207, 50), (207, 164), (207, 50), (200, 50), (200, 16)]


# ---------------------------------------------------------------------------------------------------------------
# SDF
# ---------------------------------------------------------------------------------------------------------------
def mat(c):
    return (f"<material><ambient>{c[0]} {c[1]} {c[2]} 1</ambient><diffuse>{c[0]} {c[1]} {c[2]} 1</diffuse>"
            f"<specular>0.1 0.1 0.1 1</specular></material>")


def geom(kind, size):
    if kind == "box":
        return f"<box><size>{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}</size></box>"
    if kind == "cyl":
        return f"<cylinder><radius>{size[0]:.4f}</radius><length>{size[1]:.4f}</length></cylinder>"
    raise ValueError(kind)


def shape(name, kind, size, pose, color, collide=True):
    p = " ".join(f"{v:.4f}" for v in pose)
    g = geom(kind, size)
    s = f'      <visual name="{name}_v"><pose>{p}</pose><geometry>{g}</geometry>{mat(color)}</visual>\n'
    if collide:
        s += f'      <collision name="{name}_c"><pose>{p}</pose><geometry>{g}</geometry></collision>\n'
    return s


def model(name, pose, shapes):
    p = " ".join(f"{v:.4f}" for v in pose)
    return (f'    <model name="{name}"><static>true</static><pose>{p}</pose>\n      <link name="link">\n'
            f'{"".join(shapes)}      </link>\n    </model>\n')


def box_at(name, x0, x1, y0, y1, z0, z1, color, collide=True):
    """A box from local corner coordinates (m)."""
    return shape(name, "box", (x1 - x0, y1 - y0, z1 - z0), ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2, 0, 0, 0),
                 color, collide)


def legs(lx, ly, h, color, r=0.02, inset=0.04, z0=0.0):
    """Four round legs at the corners of an lx x ly footprint (local, centred)."""
    out = []
    for k, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        out.append(shape(f"leg{k}", "cyl", (r, h - z0), (sx * (lx / 2 - inset), sy * (ly / 2 - inset), z0 + (h - z0) / 2, 0, 0, 0), color))
    return out


def item_shapes(it):
    """Shapes in the item's own frame: origin at its footprint centre on the floor, x east, y north."""
    x0, x1, y0, y1 = it["rect"]
    lx, ly, h = (x1 - x0) * IN, (y1 - y0) * IN, it["h"] * IN
    c, k = it["color"], it["kind"]
    if k == "box":
        return [box_at("body", -lx / 2, lx / 2, -ly / 2, ly / 2, 0, h, c)]
    if k == "flat":
        return [box_at("face", -lx / 2, lx / 2, -ly / 2, ly / 2, 0, h, c, collide=False)]
    if k == "raised":                                    # body on four casters
        z0 = it["z0"] * IN
        out = [box_at("body", -lx / 2, lx / 2, -ly / 2, ly / 2, z0, h, c)]
        for n, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
            out.append(shape(f"caster{n}", "cyl", (0.035, z0), (sx * (lx / 2 - 0.06), sy * (ly / 2 - 0.05), z0 / 2, 0, 0, 0), STEEL))
        return out
    if k == "legs_cabinet":                              # cabinet on four legs, hopper under it
        z0 = it["z0"] * IN
        return ([box_at("cabinet", -lx / 2, lx / 2, -ly / 2, ly / 2, z0, h, c),
                 box_at("hopper", -0.15, 0.15, -0.12, 0.12, z0 - 0.25, z0, c)] + legs(lx, ly, z0, c))
    if k == "table":
        return [box_at("top", -lx / 2, lx / 2, -ly / 2, ly / 2, h - 0.04, h, c)] + legs(lx, ly, h - 0.04, STEEL)
    if k == "cantilever":                                # posts on the floor at the wall (north side), shelves reach out
        out, n_posts = [], max(2, round((x1 - x0) / 36) + 1)
        for n in range(n_posts):
            px = -lx / 2 + 0.03 + (lx - 0.06) * n / (n_posts - 1)
            out.append(box_at(f"post{n}", px - 0.03, px + 0.03, ly / 2 - 0.06, ly / 2, 0, h, c))
        for n, z in enumerate(it["levels"]):
            out.append(box_at(f"shelf{n}", -lx / 2, lx / 2, -ly / 2, ly / 2 - 0.06, z * IN - 0.03, z * IN, c))
        return out
    if k == "shelves":                                   # four posts, shelf boards
        out = legs(lx, ly, h, c, r=0.015, inset=0.02)
        for n, z in enumerate(it["levels"]):
            out.append(box_at(f"shelf{n}", -lx / 2, lx / 2, -ly / 2, ly / 2, z * IN - 0.02, z * IN, c))
        return out
    if k == "stand":                                     # engine stand: low H base, post, engine block on the head
        return [box_at("base_a", -lx / 2, lx / 2, -0.04, 0.04, 0, 0.07, c),
                box_at("base_b", -lx / 2, -lx / 2 + 0.07, -ly / 2, ly / 2, 0, 0.07, c),
                box_at("post", -lx / 2, -lx / 2 + 0.07, -0.04, 0.04, 0.07, 0.75, c),
                box_at("engine", -lx / 2 + 0.12, lx / 2, -ly / 2 + 0.08, ly / 2 - 0.08, 0.45, h, CHROME)]
    if k == "hoist":                                     # mast at the east end, two low legs pointing west
        return [box_at("leg_n", -lx / 2, lx / 2, ly / 2 - 0.08, ly / 2, 0, 0.08, c),
                box_at("leg_s", -lx / 2, lx / 2, -ly / 2, -ly / 2 + 0.08, 0, 0.08, c),
                box_at("cross", lx / 2 - 0.10, lx / 2, -ly / 2, ly / 2, 0, 0.10, c),
                box_at("mast", lx / 2 - 0.10, lx / 2, -0.05, 0.05, 0.10, h, c),
                box_at("boom", -lx / 2 + 0.2, lx / 2, -0.04, 0.04, h - 0.10, h, c)]
    if k == "dolly":
        return [box_at("deck", -lx / 2, lx / 2, -ly / 2, ly / 2, 0.05, 0.09, c),
                box_at("gearbox", -0.17, 0.17, -0.13, 0.13, 0.09, h, STEEL)]
    if k == "stool":
        r = lx / 2
        return [shape("base", "cyl", (r, 0.04), (0, 0, 0.02, 0, 0, 0), BLACK),
                shape("post", "cyl", (0.03, h - 0.08), (0, 0, (h - 0.04) / 2 + 0.02, 0, 0, 0), BLACK),
                shape("seat", "cyl", (0.19, 0.08), (0, 0, h - 0.04, 0, 0, 0), c)]
    if k == "jack":
        return [shape("foot", "cyl", (lx / 2, 0.05), (0, 0, 0.025, 0, 0, 0), c),
                shape("post", "cyl", (0.03, h - 0.05), (0, 0, 0.05 + (h - 0.05) / 2, 0, 0, 0), c)]
    if k == "panel":                                     # a sheet leaning on the wall: foot out, top on the wall
        lean = math.atan2(lx, h)
        return [shape("sheet", "box", (0.004, ly, h / math.cos(lean)), (lx / 2, 0, h / 2, 0, -lean, 0), c)]
    raise ValueError(k)


def car_shapes(name, rect, clear_in, roof, belt, tyre_d, tyre_w, wheelbase, front_oh, color):
    """A car along y (nose north): body from its clearance up to the beltline, a cabin, bumpers, four tyres."""
    x0, x1, y0, y1 = rect
    wd, ln = (x1 - x0) * IN, (y1 - y0) * IN
    cl = clear_in * IN
    out = [box_at("body", -wd / 2, wd / 2, -ln / 2 + 0.08, ln / 2 - 0.08, cl, belt, color),
           box_at("cabin", -wd / 2 + 0.10, wd / 2 - 0.10, -ln * 0.22, ln * 0.18, belt, roof, color),
           box_at("glass_f", -wd / 2 + 0.12, wd / 2 - 0.12, ln * 0.18, ln * 0.18 + 0.01, belt + 0.06, roof - 0.04, GLASS, False),
           box_at("bumper_f", -wd / 2 + 0.05, wd / 2 - 0.05, ln / 2 - 0.08, ln / 2, cl + 0.05, cl + 0.20, CHROME),
           box_at("bumper_r", -wd / 2 + 0.05, wd / 2 - 0.05, -ln / 2, -ln / 2 + 0.08, cl + 0.05, cl + 0.20, CHROME)]
    yf = ln / 2 - front_oh                  # front axle
    for n, (sx, yy) in enumerate(((1, yf), (-1, yf), (1, yf - wheelbase), (-1, yf - wheelbase))):
        xt = sx * (wd / 2 - tyre_w / 2 - 0.03)
        out.append(shape(f"tyre{n}", "cyl", (tyre_d / 2, tyre_w), (xt, yy, tyre_d / 2, 0, math.pi / 2, 0), TYRE))
    return out


def main():
    m = []
    m.append(model("floor", (0, 0, 0, 0, 0, 0), [shape("slab", "box", (S + 2 * T, S + 2 * T, 0.1), (0, 0, -0.05, 0, 0, 0), CONCRETE)]))
    walls = [shape("north", "box", (S + 2 * T, T, H), (0, S / 2 + T / 2, H / 2, 0, 0, 0), MAROON),
             shape("south_garage_door", "box", (S + 2 * T, T, H), (0, -S / 2 - T / 2, H / 2, 0, 0, 0), DOOR),
             shape("west", "box", (T, S, H), (-S / 2 - T / 2, 0, H / 2, 0, 0, 0), WHITE),
             shape("east", "box", (T, S, H), (S / 2 + T / 2, 0, H / 2, 0, 0, 0), BLOCK)]
    m.append(model("walls", (0, 0, 0, 0, 0, 0), walls))

    for name, rect, clear_in, roof, belt, td, tw, wb, foh, color, _ in CARS:
        cx, cy = w((rect[0] + rect[1]) / 2, (rect[2] + rect[3]) / 2)
        m.append(model(name, (cx, cy, 0, 0, 0, 0), car_shapes(name, rect, clear_in, roof, belt, td, tw, wb, foh, color)))
    for it in ITEMS:
        x0, x1, y0, y1 = it["rect"]
        cx, cy = w((x0 + x1) / 2, (y0 + y1) / 2)
        m.append(model(it["name"], (cx, cy, 0, 0, 0, 0), item_shapes(it)))

    dx, dy = w(DOCK[0], DOCK[1])
    dyaw = DOCK[2]
    lights = "".join(
        f'    <light type="point" name="strip_{n}"><pose>{x:.2f} {y:.2f} {H - 0.1:.2f} 0 0 0</pose><diffuse>0.55 0.55 0.52 1</diffuse>\n'
        f'      <attenuation><range>8</range><constant>0.5</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation></light>\n'
        for n, (x, y) in enumerate(((-1.7, -1.7), (1.7, -1.7), (-1.7, 1.7), (1.7, 1.7))))
    sdf = f"""<?xml version="1.0"?>
<!-- GENERATED by tools/make_garage_world.py from the owner's measurements and photos (2026-12-14). Do not edit: rerun the script. -->
<sdf version="1.9">
  <world name="garage">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene><ambient>0.5 0.5 0.5 1</ambient><background>0.7 0.7 0.7 1</background><grid>false</grid></scene>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.7 0.7 0.7 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.3 0.2 -0.9</direction></light>
{lights}{"".join(m)}    <include><uri>model://rover_dock</uri><name>rover_dock</name><pose>{dx:.4f} {dy:.4f} 0 0 0 {dyaw:.5f}</pose></include>
  </world>
</sdf>
"""
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w", newline="\n") as f:
        f.write(sdf)
    home = dict(x=round(dx, 4), y=round(dy, 4), yaw=round(dyaw, 5), note="GENERATED by tools/make_garage_world.py")
    with open(HOME_JSON, "w", newline="\n") as f:
        json.dump(home, f, indent=1)
    tour = dict(note="GENERATED by tools/make_garage_world.py: world-frame waypoints (m) for rover_tour",
                waypoints=[[round(v, 3) for v in w(x, y)] for x, y in TOUR_IN])
    with open(TOUR_JSON, "w", newline="\n") as f:
        json.dump(tour, f, indent=1)
    print(f"wrote {OUT}\n  rover home x={dx:.3f} y={dy:.3f} yaw={dyaw:.4f}; {len(TOUR_IN)} tour waypoints")
    check_tour()
    plan()


def footprints():
    """(name, label, rect in inches, colour, low) for the plan and the tour check."""
    out = [(n, n, r, c, False) for n, r, *_, c, _ in CARS]
    out += [(it["name"], it["name"], it["rect"], it["color"], it["kind"] in ("hoist", "dolly", "cantilever")) for it in ITEMS
            if it["kind"] != "flat"]
    return out


def check_tour(half=0.13):
    """Every tour leg against every footprint, with the rover's half-width plus a little; tyres-only gaps ignored."""
    bad = []
    pts = [DOCK[:2]] + TOUR_IN
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        n = max(2, int(math.hypot(bx - ax, by - ay) / 2))
        for k in range(n + 1):
            px, py = ax + (bx - ax) * k / n, ay + (by - ay) * k / n
            for name, _, (x0, x1, y0, y1), _, _ in footprints():
                h = half / IN
                if x0 - h < px < x1 + h and y0 - h < py < y1 + h:
                    bad.append((name, round(px), round(py)))
            if not (half / IN < px < SIDE - half / IN and half / IN < py < SIDE - half / IN):
                bad.append(("wall", round(px), round(py)))
    print("  tour clashes:", sorted(set((b[0] for b in bad))) or "none")
    fp = footprints()
    hits = [(a[0], b[0]) for i, a in enumerate(fp) for b in fp[i + 1:]
            if a[2][0] < b[2][1] and b[2][0] < a[2][1] and a[2][2] < b[2][3] and b[2][2] < a[2][3]]
    print("  layout overlaps:", hits or "none")


def plan():
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle
    except ImportError:
        print("  no matplotlib: plan skipped")
        return
    fig, ax = plt.subplots(figsize=(9, 9), dpi=110)
    ax.add_patch(Rectangle((0, 0), SIDE, SIDE, fill=False, lw=3, ec="k"))
    for name, label, (x0, x1, y0, y1), c, low in footprints():
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=c, ec="k", lw=0.8, alpha=0.75, hatch="//" if low else None))
        light = sum(c) > 1.6
        ax.text((x0 + x1) / 2, (y0 + y1) / 2, label.replace("_", "\n", 1), ha="center", va="center", fontsize=7,
                color="k" if light else "w")
    for it in ITEMS:
        if it["kind"] == "flat":
            x0, x1, y0, y1 = it["rect"]
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=it["color"], ec=it["color"], lw=3))
    pts = [DOCK[:2]] + TOUR_IN
    ax.plot([p[0] for p in pts], [p[1] for p in pts], "--", color="tab:blue", lw=1.2, label="rover_tour path")
    ax.plot(DOCK[0], DOCK[1], "o", color="tab:blue", ms=9, label="dock")
    ax.text(SIDE / 2, -9, "south wall: garage door, fridge, side door", ha="center", fontsize=9)
    ax.text(SIDE / 2, SIDE + 4, "north wall (maroon)", ha="center", fontsize=9)
    ax.text(-6, SIDE / 2, "west wall", rotation=90, va="center", ha="right", fontsize=9)
    ax.text(SIDE + 6, SIDE / 2, "east wall", rotation=90, va="center", fontsize=9)
    ax.set_xlim(-24, SIDE + 24)
    ax.set_ylim(-20, SIDE + 14)
    ax.set_aspect("equal")
    ax.set_xticks(range(0, SIDE + 1, 24))
    ax.set_yticks(range(0, SIDE + 1, 24))
    ax.tick_params(labelsize=7)
    ax.grid(alpha=0.25)
    ax.set_title("Garage plan for the sim (inches from the south-west corner). Hatched: below the lidar's 116 mm scan;\nlined edge: shelves off the floor, posts only at the wall", fontsize=9)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.04), ncol=2, fontsize=8, frameon=False)
    os.makedirs(os.path.dirname(PLAN), exist_ok=True)
    fig.savefig(PLAN, bbox_inches="tight")
    print(f"  plan -> {PLAN}")


if __name__ == "__main__":
    main()
