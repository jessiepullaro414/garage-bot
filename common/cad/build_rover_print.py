"""Tool rover, print-ready body (2026-12-14).

The concept model (build_concepts.py key "rover") is the look; this is the body to print on the owner's Bambu Lab
X1C. The owner wants it MODULAR, so a new lidar, brain, motor or wheel never means a new body, and a repair is one
small reprint:

  The BODY is the part that stays: a shell in two prints, a tray lid, and a floor (the "sled").
  Everything inside is a MODULE: a small plate that bolts to a 20 mm grid of M3 heat-set inserts on the floor. A new
  part gets a new module plate, not a new body. Inserts go only where a module needs them.
  The whole sled comes out: six screws from below, then lift the body off. The sled stays on its wheels and casters
  with everything on it, because the axle holes in the walls are slots open at the bottom. Cables between the sled
  and the body (speaker, switch, jack, charge plates, lid buttons, turret) meet at plugs.

Prints, all ASA (the owner's choice, 2026-12-14), in the orientation each STL is written in, no supports:

  shell_bottom   z 25-105, printed upside down. Cream, dark for the first 5 mm on the bed (the lidar band's bottom)
  shell_top      z 105-150, printed upside down: cream for 22 mm, then dark (the band and its four corner posts)
                 Both shells carry snap-off anchor pads in their print files (see PAD_T); slicer brim off.
  tray_lid       the tool tray and its rim, printed as it sits: dark 3 mm floor, then orange rim
  sled           floor plate with the module grid; the biggest flat print, so use a brim against warping
  caster_front, caster_rear   ball caster cups under the sled (the first two modules)

Joints: four M3 x 50 through the corner posts into inserts in the bottom shell; four M3 x 8 countersunk through the
lid; six M3 x 8 countersunk up through the sled into the floor bosses; two M3 x 10 per caster.

Inserts: the owner's M3 inserts, 5 mm across, 4, 6 and 8 mm long; the 6 mm ones go everywhere here. The 4.0 mm hole
is the one in the owner's scanner (Project/Scan, scanner.scad ins_d), where these inserts worked well in ASA. The
coupon (coupon_grid, coupon_post, coupon_column) is optional now.

Frame: X forward, Y left, Z up, mm, origin on the floor under the axle (the same as the concept and the sim).

Run:  python common/cad/build_rover_print.py
Writes common/cad/out/rover_print/print/*.stl (laid out to print), out/rover_print/report.json and the viewer model.
"""
import math
import os
import sys

import cadquery as cq

from cad import *  # noqa: F401,F403

HERE = os.path.dirname(os.path.abspath(__file__))
OUT, VIEWER = os.path.join(HERE, "out"), os.path.join(HERE, "viewer")
PRINT = os.path.join(OUT, "rover_print", "print")

CREAM = (0.96, 0.92, 0.83)
CHAR = (0.20, 0.21, 0.23)
HEAD_ORANGE = (0.94, 0.55, 0.24)

# --- the concept's outline, unchanged so the sim and the concept still match ----------------------------------
LX, LY, R = 240.0, 170.0, 25.0               # base length, width, corner radius
W = 2.4                                      # wall: six 0.4 mm lines
Z0, BAND0, SLOT0, SLOT1, BAND1, ZD = 25.0, 100.0, 105.0, 124.0, 128.0, 150.0
DT, RIM = 153.0, 171.0                       # tray floor top, rim top
WR, WW, WY, WZ = 55.0, 22.0, 99.0, 55.0      # wheel radius, width, y, axle z
TX = -60.0                                   # turret x
MOTOR_RPM = 280.0                            # GUESS, as in the concept
ix, iy = LX / 2 - W, LY / 2 - W              # inside half-sizes: 117.6, 82.6

# --- the new parts of the design ------------------------------------------------------------------------------
INSERT_D, INSERT_DEPTH = 4.0, 7.0            # OWNER: worked with their 5 mm M3 inserts in the scanner; 6 mm inserts
M3_CLEAR = 3.4
FLOOR_T, DOT_R, DOT_H, PITCH = 3.0, 4.0, 4.0, 20.0   # sled plate, grid dots (modules sit on them), grid pitch
FIT = 0.3                                    # sled to wall gap, each side
POST_R, POST_C = 5.0, 19.0                   # corner post radius, its centre's distance from the corner arc centre: 1 mm
                                             # inside the outer skin (touching it made the STLs non-manifold)
COL_Z0 = 45.0                                # where the corner columns stop in the bottom shell
TOF = ((104.0, 66.0), (104.0, -66.0), (-110.0, 36.0))   # cliff sensor windows (rear one moved off the caster)
CASTERS = ((100.0, 0.0), (-100.0, 1.5))      # x, lift: the rear one rides 1.5 mm high as a tip stop
LID_SCREWS = [(sx * 60.0, sy * (iy - 5.5)) for sx in (1, -1) for sy in (1, -1)]
# Anchor pads ("mouse ears"), print files only: the shells stand on a 2.4 mm wall rim, about 2,100 mm2 of plate
# contact for a 240 mm ring, and the first shell_bottom came off the plate whole (2026-12-14). Thin discs fused to
# the rim on the plate side; bend them off after the print and deburr the edge.
PAD_T = 0.6                                  # three 0.2 mm layers
PAD_CORNER_R, PAD_WALL_R = 15.0, 12.0
PAD_X_MAX = 127.0                            # keeps the print inside the X1C's 256 mm bed


def caster_cup(x, floor_under, lift=0.0, ball_r=SMALL_BALL_R):
    """cad.caster(), but the ball pocket's sphere lies on its side with its poles in two of the four slits. Upright,
    its top pole sat on the pocket's surface, and that point meshed into a non-manifold STL."""
    zc = ball_r + lift
    z0 = zc - ball_r * 0.37
    pocket = cq.Workplane("XY").sphere(ball_r + 0.25).rotate((0, 0, 0), (-1, 1, 0), 90).translate((x, 0, zc))
    cup = cyl_z(ball_r + 4.5, z0, floor_under, x, 0).cut(pocket)
    for k in range(4):
        cup = cup.cut(rbox(45 + 90 * k, ball_r * 0.5, ball_r + 6, 1.2, z0 - 1, zc + 2).translate((x, 0, 0)))
    return cup, sphere(ball_r, (x, 0, zc))


def corner_posts():
    c45 = math.cos(math.radians(45))
    return [(sx * (LX / 2 - R + POST_C * c45), sy * (LY / 2 - R + POST_C * c45)) for sx in (1, -1) for sy in (1, -1)]


def outer(z0, z1):
    return rrect(LX, LY, R, z0, z1)


def wall_boss(d, z0, z1, depth=11.0, half=6.0, gusset_up=0.0):
    """A block on the inside of the +Y wall at distance d from the centre, x = 0, from z0 to z1. With gusset_up it
    goes on as a 45 degree wedge into the wall above z1, so it prints without support upside down."""
    pts = [(d - depth, z0), (d + 0.5, z0), (d + 0.5, z1 + gusset_up), (d - depth, z1)] if gusset_up else \
          [(d - depth, z0), (d + 0.5, z0), (d + 0.5, z1), (d - depth, z1)]
    return cq.Workplane("YZ").workplane(offset=-half).polyline(pts).close().extrude(2 * half)


def anchor_pads(z_face, holes):
    """Pads on the shell face at z_face (the face that goes on the plate), PAD_T into the part. Discs centred on
    the wall's middle line: four corners, three on each long wall, one on each end, clipped to the bed. holes:
    (x, y, r) to keep open through the pads."""
    zc = z_face - PAD_T if z_face > Z0 + 1 else z_face
    mid = R - W / 2                              # corner arc of the wall's middle line
    c45 = math.cos(math.radians(45))
    spots = [(sx * (LX / 2 - R + mid * c45), sy * (LY / 2 - R + mid * c45), PAD_CORNER_R) for sx in (1, -1) for sy in (1, -1)]
    spots += [(x, sy * (LY / 2 - W / 2), PAD_WALL_R) for x in (-45.0, 0.0, 45.0) for sy in (1, -1)]
    spots += [(sx * (LX / 2 - W / 2), 0.0, PAD_WALL_R) for sx in (1, -1)]
    pads = None
    for x, y, r in spots:
        d = cyl_z(r, zc, zc + PAD_T, x, y)
        pads = d if pads is None else pads.union(d)
    pads = pads.intersect(box(-PAD_X_MAX, PAD_X_MAX, -LY, LY, zc - 1, zc + PAD_T + 1))
    for x, y, r in holes:
        pads = pads.cut(cyl_z(r, zc - 1, zc + PAD_T + 1, x, y))
    return pads


def placed(shape, deg, dx=0.0):
    return shape.rotate((0, 0, 0), (0, 0, 1), deg).translate((dx, 0, 0))


def floor_bosses():
    """The six places the sled screws to the body: two on each long wall, one on each end. (x, y of the hole, deg)."""
    out = []
    for sx in (1, -1):
        for sy, deg in ((1, 0), (-1, 180)):
            out.append((sx * 70.0, sy * (iy - 5.5), deg, iy, sx * 70.0))
    out.append((ix - 5.5, 0.0, -90, ix, 0.0))
    out.append((-(ix - 5.5), 0.0, 90, ix, 0.0))
    return out


def grid_points():
    bos = [(x, y) for x, y, *_ in floor_bosses()]
    pts = []
    for i in range(-5, 6):
        for j in range(-3, 4):
            x, y = i * PITCH, j * PITCH
            if abs(x) > ix - 7 or abs(y) > iy - 7:
                continue
            if any(math.hypot(x - bx, y - by) < 13 for bx, by in bos):
                continue
            if any(math.hypot(x - tx, y - ty) < 11 for tx, ty in TOF):
                continue
            pts.append((x, y))
    return pts


def build():
    m = Model("rover_print", "Tool rover: print-ready body")
    posts = corner_posts()

    # --- bottom shell, z 25-105 --------------------------------------------------------------------------------
    sb = rtube(LX, LY, R, W, Z0, SLOT0)
    for s in (1, -1):                                # axle slots, open at the bottom so the sled drops out
        y0, y1 = sorted((s * (iy - 3), s * (LY / 2 + 3)))
        sb = sb.cut(box(-9.5, 9.5, y0, y1, Z0 - 1, WZ)).cut(cyl_y(9.5, y0, y1, z=WZ))
    for j in range(-3, 4):                           # speaker grille, front
        for k in range(-3, 4):
            if j * j + k * k <= 10:
                sb = sb.cut(cyl_x(1.8, ix - 2, LX / 2 + 2, y=6 * j, z=78 + 6 * k))
    sb = sb.cut(box(-LX / 2 - 2, -ix + 2, -56.6, -43.4, 56.4, 75.6)).cut(cyl_x(6.0, -LX / 2 - 2, -ix + 2, y=50, z=66))   # switch, jack
    for x, y in ((-LX / 2, 28.0), (-LX / 2, -28.0)):  # charge plate wires
        sb = sb.cut(cyl_x(2.0, x - 2, x + W + 2, y=y, z=42))
    for x, y in posts:                               # corner columns, an insert in the top of each
        col = cyl_z(POST_R, COL_Z0, SLOT0, x, y).intersect(outer(COL_Z0, SLOT0))
        sb = sb.union(col).cut(cyl_z(INSERT_D / 2, SLOT0 - INSERT_DEPTH, SLOT0 + 1, x, y))
    for hx, hy, deg, d, dx in floor_bosses():        # floor bosses, inserts from below, wedge above
        b = placed(wall_boss(d, Z0 + FLOOR_T, 40.0, gusset_up=11.0), deg, dx)
        sb = sb.union(b.intersect(outer(Z0, SLOT0)))
        sb = sb.cut(cyl_z(INSERT_D / 2, Z0, Z0 + FLOOR_T + INSERT_DEPTH, hx, hy))
    m.add("shell_bottom", "Shell, bottom: walls, speaker grille, switch, jack, axle slots", "body", sb, CREAM, "print", "ASA",
          note="Print upside down. Dark for the first 5 mm (the band), then cream. Six inserts from below, four in the column tops.", ex=(0, 0, 40))
    m.parts[-1]["flip"] = True
    m.parts[-1]["pads"] = anchor_pads(SLOT0, [(x, y, INSERT_D / 2) for x, y in posts])

    # --- top shell, z 105-150: the band's four corner posts carry it --------------------------------------------
    st = rtube(LX, LY, R, W, SLOT1, ZD)
    for x, y in posts:
        st = st.union(cyl_z(POST_R, SLOT0, ZD, x, y).intersect(outer(SLOT0, ZD)))
        st = st.cut(cyl_z(M3_CLEAR / 2, SLOT0 - 1, ZD + 1, x, y)).cut(cyl_z(3.0, ZD - 3.2, ZD + 1, x, y))
    for hx, hy in LID_SCREWS:
        sy = 1 if hy > 0 else -1
        b = placed(wall_boss(iy, ZD - 12, ZD), 0 if sy > 0 else 180, hx)
        st = st.union(b.intersect(outer(SLOT1, ZD))).cut(cyl_z(INSERT_D / 2, ZD - INSERT_DEPTH, ZD + 1, hx, hy))
    m.add("shell_top", "Shell, top: the lidar band's corner posts and the top of the walls", "body", st, CHAR, "print", "ASA",
          note="Print upside down: cream for 22 mm, then dark. M3 x 50 through each post; inserts for the lid from the top.", ex=(0, 0, 90))
    m.parts[-1]["flip"] = True
    m.parts[-1]["pads"] = anchor_pads(ZD, [(x, y, 3.0) for x, y in posts] + [(x, y, INSERT_D / 2) for x, y in LID_SCREWS])

    m.add("lidar_window", "Lidar window: open for now (smoked strip only after a lidar test)", "sensors",
          rtube(LX - 2 * W - 1, LY - 2 * W - 1, R - W - 0.5, 0.6, SLOT0 + 0.5, SLOT1 - 0.5), (0.07, 0.07, 0.09), "show",
          note="Not printed; shows where a strip would go.", ex=(0, 0, 90))

    # --- tray lid ------------------------------------------------------------------------------------------------
    lid = rrect(LX, LY, R, ZD, DT).union(rtube(LX, LY, R, 3.0, DT, RIM))
    lid = lid.cut(cyl_z(12.0, ZD - 1, DT + 1, TX, 0))                     # turret cables
    for y in (62.0, -62.0):
        lid = lid.cut(cyl_z(12.8, ZD - 1, DT + 1, -100.0, y))             # talk and home buttons
    for x, y in LID_SCREWS:
        lid = lid.cut(cyl_z(M3_CLEAR / 2, ZD - 1, DT + 1, x, y))
        lid = lid.cut(cq.Workplane("XY").workplane(offset=DT - 1.7).center(x, y).circle(M3_CLEAR / 2).workplane(offset=1.71).circle(3.2).loft())
    m.add("tray_lid", "Tray lid: the tool tray and its rim; the turret bolts through it", "body", lid, HEAD_ORANGE, "print", "ASA",
          note="Prints as it sits: dark for the 3 mm floor, then orange for the rim.", ex=(0, 0, 140))

    # --- sled: the floor every module bolts to -------------------------------------------------------------------
    sled = rrect(LX - 2 * W - 2 * FIT, LY - 2 * W - 2 * FIT, R - W - FIT, Z0, Z0 + FLOOR_T)
    pts = grid_points()
    for x, y in pts:
        sled = sled.union(cyl_z(DOT_R, Z0 + FLOOR_T, Z0 + FLOOR_T + DOT_H, x, y))
    for x, y in pts:
        sled = sled.cut(cyl_z(INSERT_D / 2, Z0 - 1, Z0 + FLOOR_T + DOT_H + 1, x, y))
    for x, y in TOF:
        sled = sled.cut(cyl_z(5.0, Z0 - 1, Z0 + FLOOR_T + 1, x, y))
    for hx, hy, *_ in floor_bosses():
        sled = sled.cut(cyl_z(M3_CLEAR / 2, Z0 - 1, Z0 + FLOOR_T + 1, hx, hy))
        sled = sled.cut(cq.Workplane("XY").workplane(offset=Z0 - 0.01).center(hx, hy).circle(3.2).workplane(offset=1.71).circle(M3_CLEAR / 2).loft())
    m.add("sled", f"Sled: the floor, {len(pts)} grid dots on a 20 mm pitch for M3 inserts; everything inside bolts to it", "body",
          sled, DARK, "print", "ASA", note="Inserts only where a module needs one. Lifts out with the wheels on.", ex=(0, 0, -20))

    # --- the first two modules: ball casters, bolted up into the grid -----------------------------------------
    for nm, (x, lift) in zip(("front", "rear"), CASTERS):
        cup, ball = caster_cup(x, Z0, lift)
        fl = box(x - 12, x + 12, -26, 26, Z0 - 3, Z0)
        for y in (-20.0, 20.0):
            fl = fl.cut(cyl_z(M3_CLEAR / 2, Z0 - 4, Z0 + 1, x, y)).cut(cyl_z(3.1, Z0 - 4, Z0 - 1.5, x, y))
        m.add(f"caster_{nm}", f"Caster module, {nm}: cup and flange, two M3 x 10 up into the grid" + (" (1.5 mm high: tip stop)" if lift else ""),
              "drive", cup.union(fl), PETG, "print", "ASA", note="Print flange down.", ex=(0, 0, -50))
        m.parts[-1]["flip"] = True
        m.add(f"caster_ball_{nm}", f"Caster ball, {nm}: 3/4 in steel", "drive", ball, METAL, mass=28.2, ex=(0, 0, -50))

    # --- bought parts drawn where they go, to check the body around them (their modules come next) ------------
    face = motor_face_y(WY, WW)
    for side, sgn in (("left", 1), ("right", -1)):
        f = (lambda w: w) if sgn > 0 else mirror_y
        hub, tyre = wheel_left(WR, WW, WY, WZ)
        m.add(f"wheel_hub_{side}", f"Wheel {side}, 110 mm (hub and TPU tyre, from the concept)", "drive", f(hub.union(tyre)), TPU, mass=60, ex=(0, 0, -20))
        m.add(f"motor_{side}", f"Gearmotor {side}: 25GA370 (module to come)", "drive", f(motor_left(face, WZ)), METAL, mass=100, ex=(0, 0, -20))
    m.add("lidar", "RPLIDAR C1 at the sim's height (module to come)", "sensors", lidar_at(0, 0, 86.0), (0.18, 0.19, 0.21), mass=110, ex=(0, 0, -20))
    return m


def coupon():
    """Small test prints, about half an hour: insert fit, grid pitch, the corner post joint, the countersinks."""
    c = Model("rover_coupon", "Tool rover: test coupon")
    g = box(-30, 30, -20, 20, 0, FLOOR_T)
    for i, d in enumerate((3.9, 4.0, 4.1)):
        x = (i - 1) * PITCH
        for y in (-10.0, 10.0):
            g = g.union(cyl_z(DOT_R, FLOOR_T, FLOOR_T + DOT_H, x, y)).cut(cyl_z(d / 2, -1, FLOOR_T + DOT_H + 1, x, y))
        for k in range(i + 1):                       # 1, 2 or 3 nubs say which hole size it is
            g = g.union(cyl_z(1.0, FLOOR_T, FLOOR_T + 1.0, x - 3 + 3 * k, -17.5))
    g = g.cut(cq.Workplane("XY").workplane(offset=-0.01).center(24, 14).circle(3.2).workplane(offset=1.71).circle(M3_CLEAR / 2).loft())
    g = g.cut(cyl_z(M3_CLEAR / 2, -1, FLOOR_T + 1, 24, 14))
    c.add("coupon_grid", "Grid patch: 3.9 / 4.0 / 4.1 mm insert holes (1, 2, 3 nubs), 20 mm pitch, a countersink", "test", g, DARK, "print", "ASA")
    p = cyl_z(POST_R, 0, 20, 0, 0).union(box(-8, 8, -8, 8, 0, 3)).cut(cyl_z(M3_CLEAR / 2, -1, 21, 0, 0)).cut(cyl_z(3.0, -1, 3.2, 0, 0))
    c.add("coupon_post", "Corner post, 20 mm (the real one is 45): counterbore on the bed side, M3 clearance", "test", p, CHAR, "print", "ASA")
    k = cyl_z(POST_R, 0, 14, 0, 0).union(box(-8, 8, -8, 8, 0, 3)).cut(cyl_z(INSERT_D / 2, 14 - INSERT_DEPTH, 15, 0, 0))
    c.add("coupon_column", "Column top with a 4.0 mm insert hole: M3 x 25 through the post into it", "test", k, CREAM, "print", "ASA")
    return c


def export_print(parts):
    os.makedirs(PRINT, exist_ok=True)
    for d in parts:
        if d["kind"] != "print":
            continue
        s = cq.Shape.cast(d["shape"])
        if d.get("pads") is not None:
            s = s.fuse(d["pads"].val()).clean()
        if d.get("flip"):
            s = s.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180)
        bb = s.BoundingBox()
        s = s.translate(cq.Vector(-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))
        cq.exporters.export(s, os.path.join(PRINT, d["name"] + ".stl"), tolerance=0.05, angularTolerance=0.1)


if __name__ == "__main__":
    m = build()
    sup = dict(wheels=[(0, WY), (0, -WY)], front=(CASTERS[0][0], 0), rear=(CASTERS[1][0], 0))
    rep = m.check(sup, (0.0, 0.0), 86.0 + LIDAR_PLANE, MOTOR_RPM / 60 * math.pi * 2 * WR / 1000)
    c = coupon()
    rc = c.check(dict(wheels=[(0, 1), (0, -1)], front=(1, 0), rear=(-1, 0)), (0.0, 0.0), 1.0, clash=False)
    export_print(m.parts + c.parts)
    m.write(OUT, VIEWER)
    print(f"  grid dots: {len(grid_points())}")
    for b in rep["bed_fit"] + rc["bed_fit"]:
        print(f"  {b['name']:14s} {b['material']:4s} {b['size']} mm  {b['grams']} g  {'fits' if b['fits'] else 'TOO BIG'}")
    print("  overlaps:", rep["overlaps"] or "none")
    print("  lidar:", rep["lidar"])
    print("  mass:", rep["mass"])
    print("  print files ->", PRINT)
    if rep["overlaps"] or not all(b["fits"] for b in rep["bed_fit"] + rc["bed_fit"]):
        sys.exit(1)
