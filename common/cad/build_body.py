"""Garage Buddy: printed body and charging dock, first version (2026-12-06).

A round robot, 250 mm across so the base deck and shell each print in one piece on the owner's Bambu Lab X1C
(256 x 256 x 256 mm). Wheels on the centre line inside the circle, so it turns in place without catching on
anything, the way robot vacuums do. A caster front and back; the back one sits 1.5 mm high as a tip stop.
Battery low and forward, Jetson in the middle, lidar on top, two round GC9A01 screens as eyes, camera between
them, bumper across the front. It backs into a dock whose curved wall centres it and whose spring contacts
touch two plates on its back.

Every number says where it came from:
  DATASHEET  a maker's drawing (RPLIDAR C1 datasheet v1.0 figure 4-1, X1C build volume)
  LISTING    a seller's listing, which differ: measure the part when it comes
  GUESS      my own choice or estimate, to be checked
Bought parts are stand-ins: plain shapes at their outline. The Jetson's hole pattern in particular is a GUESS
until the board is in hand (NVIDIA's pages give no hole positions).

Frame: X forward, Y to the robot's left, Z up, millimetres. Origin on the floor under the robot's centre.

Run:  python common/cad/build_body.py         (--no-step skips the STEP file, --no-clash skips the overlap check)
Writes:
  common/cad/out/garage_buddy.step   whole assembly, robot docked
  common/cad/out/stl/*.stl           one file per printed part, in the position it is modelled (lay flat in Bambu Studio)
  common/cad/out/report.json         bed fit, overlaps, clearances, mass, balance, tip limits
  common/cad/viewer/model-vacuum.js  mesh for common/cad/viewer/index.html
"""
import base64
import gzip
import json
import math
import os
import sys

import cadquery as cq
import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_REVERSED
from OCP.TopLoc import TopLoc_Location

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
STL = os.path.join(OUT, "stl")
VIEWER = os.path.join(HERE, "viewer")
for d in (OUT, STL, VIEWER):
    os.makedirs(d, exist_ok=True)
WRITE_STEP = "--no-step" not in sys.argv
CLASH = "--no-clash" not in sys.argv

# ---------------------------------------------------------------------------
# Inputs
# ---------------------------------------------------------------------------
BED = 256.0             # DATASHEET: X1C build volume 256 x 256 x 256 mm
R_BODY = 125.0          # GUESS: 250 mm across, fits the bed with 6 mm to spare
WALL = 2.4              # GUESS: six 0.4 mm lines, stiff enough in ASA
R_IN = R_BODY - WALL

DECK_Z0, DECK_Z1 = 26.0, 30.0    # GUESS: 26 mm under the deck clears cords and floor cracks
R_DECK = 122.0
MID_Z0, MID_Z1 = 74.0, 78.0      # GUESS: above the battery and motors
TOP_Z0, TOP_Z1 = 128.0, 131.0    # GUESS: top cap

# Drive. Wheels on the centre line so it spins in place inside its own circle.
WHEEL_R = 50.0          # GUESS: 100 mm wheels, printed hub + TPU tyre
WHEEL_W = 22.0
WHEEL_Y = 95.0          # wheel centre plane
TYRE_IN = 43.0
MOTOR_Z = WHEEL_R       # axle height
# 25GA370 / JGA25-370 12 V gearmotor with hall encoder. LISTING (rcdrone, robotshop): gearbox 25 mm, 17-27 mm
# long by ratio; motor can 24 mm x 31 mm; 4 mm D shaft 11.5-17 mm; two M3 at 17 mm on the face. Shortest
# shaft used here, so a longer one only goes deeper into the hub.
GB_R, GB_L = 12.5, 21.0
CAN_R, CAN_L = 12.2, 31.0
ENC_R, ENC_L = 12.5, 13.0     # GUESS: encoder disc and board
SHAFT_R, SHAFT_L, BOSS_R, BOSS_L = 2.0, 11.5, 3.5, 2.5
M3_PITCH = 17.0
MOTOR_FACE_Y = 72.0
MOTOR_RPM = 280.0       # GUESS: a common 12 V ratio; picks top speed

CASTER_X = 85.0
BALL_R = 12.7           # DATASHEET-ish: a 1 in steel ball
REAR_LIFT = 1.5         # GUESS: rear caster as a tip stop, so four points never fight on an uneven floor

# Battery: 4S LiFePO4 from 32700 cells, lying across the robot.
CELL_R, CELL_L = 16.1, 70.5     # LISTING: 32700 cells are about 32.2 x 70.5 mm
CELL_YS = (-48.3, -16.1, 16.1, 48.3)
CELL_X0 = 24.0
CELL_Z = DECK_Z1 + 2.5 + CELL_R

# Jetson Orin Nano Super dev kit. Outline 100 x 79 x 21 mm is NVIDIA's published size, quoted from memory: GUESS
# until measured. Hole pattern 86 x 58 mm is the old Jetson Nano carrier's, also a GUESS.
JET_X0, JET_L, JET_W, JET_H = -20.0, 100.0, 79.0, 21.0
JET_HOLES = (86.0, 58.0)
STANDOFF = 4.0

# RPLIDAR C1, DATASHEET figure 4-1: base 55.6 square x 23.1, dome to 41.3, 4 x M2.5 at 43 x 43 (4 mm deep max),
# laser plane 29.8 mm above the base's underside.
LIDAR_SQ, LIDAR_BASE_H, LIDAR_H, LIDAR_HOLES, LIDAR_PLANE = 55.6, 23.1, 41.3, 43.0, 29.8
LIDAR_DOME_R = 23.0     # GUESS from the drawing's proportions
LIDAR_RISE = 15.0       # GUESS: posts lift it so the mic holes under it hear clearly

# ReSpeaker XVF3800: LISTING 99 mm round board; mics on a 66 mm circle (Seeed wiki). Mic angles are a GUESS.
MIC_R, MIC_RING = 49.5, 33.0

EYE_ANG, EYE_Z = 20.0, 102.0     # GUESS: two GC9A01 1.28 in round screens, 32.4 mm glass, ~38 mm board
CAM_Z = 92.0                     # IMX219 160 deg camera, LISTING 25 x 24 mm board
BUMP_ANG = 60.0                  # bumper covers the front 120 degrees
BUMP_Z0, BUMP_Z1 = 28.0, 72.0
PILLARS = [(62.0, 76.0), (62.0, -76.0), (-62.0, 76.0), (-62.0, -76.0)]
PILLAR_R = 5.0

# Dock (robot frame, robot sitting in it).
DOCK_RI, DOCK_T, DOCK_H, DOCK_SPAN = 126.5, 6.0, 110.0, 55.0
PLATE_Z0, PLATE_Z1, PLATE_ANG = 36.0, 52.0, 12.6   # charge plates, centred 28 mm either side of the back
TAG = 80.0              # GUESS: AprilTag 36h11, 80 mm, readable from a couple of metres by a wide camera

DENS = dict(ASA=1.07, PETG=1.27, TPU=1.21)   # g/cm3, maker typical
FILL = 0.75             # GUESS: walls plus 20-25 % infill, as a share of solid

# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
parts = []


def add(name, label, group, shape, color, kind="buy", material=None, mass=None, note="", ex=(0, 0, 0)):
    """kind: print (we print it) or buy. ex: where it moves in the exploded view, mm."""
    s = shape.val().wrapped if isinstance(shape, cq.Workplane) and len(shape.vals()) == 1 else \
        (cq.Compound.makeCompound([v for v in shape.vals()]).wrapped if isinstance(shape, cq.Workplane) else shape.wrapped)
    parts.append(dict(name=name, label=label, group=group, shape=s, color=color, kind=kind,
                      material=material, mass=mass, note=note, ex=ex))


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl_z(r, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(r).extrude(z1 - z0)


def ring_z(ro, ri, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(ro).circle(ri).extrude(z1 - z0)


def cyl_ax(r, p0, p1):
    a, b = cq.Vector(*p0), cq.Vector(*p1)
    d = b - a
    return cq.Workplane("XY").add(cq.Solid.makeCylinder(r, d.Length, a, d.normalized()))


def cyl_y(r, y0, y1, x=0.0, z=0.0):
    return cyl_ax(r, (x, y0, z), (x, y1, z))


def cyl_x(r, x0, x1, y=0.0, z=0.0):
    return cyl_ax(r, (x0, y, z), (x1, y, z))


def polar(r, deg):
    a = math.radians(deg)
    return r * math.cos(a), r * math.sin(a)


def radial_cyl(r, deg, z, r0, r1):
    """A cylinder of radius r pointing out from the centre at angle deg, from radius r0 to r1, at height z."""
    return cyl_ax(r, (*polar(r0, deg), z), (*polar(r1, deg), z))


def rbox(deg, r0, r1, w, z0, z1):
    """A box from radius r0 to r1, w wide across, turned to angle deg."""
    return box(r0, r1, -w / 2, w / 2, z0, z1).rotate((0, 0, 0), (0, 0, 1), deg)


def sector(r, a0, a1, z0, z1):
    m = (a0 + a1) / 2
    return (cq.Workplane("XY").workplane(offset=z0).moveTo(0, 0).lineTo(*polar(r, a0))
            .threePointArc(polar(r, m), polar(r, a1)).close().extrude(z1 - z0))


def mirror_y(wp):
    return wp.mirror("XZ")


def volume(shape):
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, g)
    return g.Mass()


def centroid(shape):
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, g)
    c = g.CentreOfMass()
    return np.array([c.X(), c.Y(), c.Z()])


def bbox(shape):
    b = cq.Shape.cast(shape).BoundingBox()
    return (b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax)


# Colours (sRGB 0-1)
SHELL = (0.86, 0.85, 0.81)      # warm grey ASA
DARK = (0.16, 0.17, 0.18)       # charcoal ASA
ORANGE = (0.93, 0.45, 0.12)     # bumper and accents
PETG = (0.30, 0.42, 0.52)       # inner parts
TPU = (0.08, 0.08, 0.08)
METAL = (0.62, 0.63, 0.65)
PCB = (0.10, 0.36, 0.20)
BLACK = (0.05, 0.05, 0.06)
COPPER = (0.80, 0.48, 0.25)
GLASS = (0.10, 0.12, 0.16)
CELL = (0.20, 0.45, 0.80)

# ---------------------------------------------------------------------------
# 1. Base deck, casters, wheels, motors
# ---------------------------------------------------------------------------
tof_angles = (0.0, 45.0, -45.0, 180.0)
deck = cyl_z(R_DECK, DECK_Z0, DECK_Z1)
for y0, y1 in ((80, 130), (-130, -80)):              # wheel wells, open to the edge
    deck = deck.cut(box(-54, 54, y0, y1, DECK_Z0 - 1, DECK_Z1 + 1))
for a in tof_angles:
    deck = deck.cut(cyl_z(5.0, DECK_Z0 - 1, DECK_Z1 + 1, *polar(110.5, a)))
deck = deck.cut(cyl_z(10.0, DECK_Z0 - 1, DECK_Z1 + 1, -40.0, 0.0))     # cable pass to the tray side
for x in (CASTER_X, -CASTER_X):
    deck = deck.cut(cyl_z(9.0, DECK_Z0 - 1, DECK_Z0 + 1.5, x, 0))     # dimple over the ball
    for dy in (-13.0, 13.0):
        deck = deck.cut(cyl_z(1.7, DECK_Z0 - 1, DECK_Z1 + 1, x, dy))
add("base_deck", "Base deck: carries motors, battery, casters, electronics", "body", deck, DARK, "print", "PETG",
    note="244 mm round, 4 mm. Wheel wells open to the edge.", ex=(0, 0, -60))


def caster_cup(x, lift):
    zc = BALL_R + lift
    z0 = zc - 4.7                       # the lip comes 4.7 mm below the ball's middle and holds it
    cup = cyl_z(18.0, z0, DECK_Z0, x, 0).cut(cq.Workplane("XY").add(cq.Solid.makeSphere(BALL_R + 0.25, cq.Vector(x, 0, zc), angleDegrees1=-90, angleDegrees2=90)))
    for dy in (-13.0, 13.0):
        cup = cup.cut(cyl_z(1.7, z0 - 1, DECK_Z0 + 1, x, dy))
    for k in range(4):                  # four slits so the lip flexes when the ball is pushed in
        cup = cup.cut(rbox(45 + 90 * k, 6, 19, 1.2, z0 - 1, zc + 2).translate((x, 0, 0)))
    ball = cq.Workplane("XY").add(cq.Solid.makeSphere(BALL_R, cq.Vector(x, 0, zc), angleDegrees1=-90, angleDegrees2=90))
    return cup, ball


for nm, x, lift in (("front", CASTER_X, 0.0), ("rear", -CASTER_X, REAR_LIFT)):
    cup, ball = caster_cup(x, lift)
    add(f"caster_cup_{nm}", f"{nm.title()} caster cup" + (" (sits 1.5 mm high: a tip stop)" if lift else ""), "drive", cup, PETG, "print", "PETG",
        note="Holds a 1 in steel ball; four slits let the lip snap over it.", ex=(0, 0, -95))
    add(f"caster_ball_{nm}", f"{nm.title()} caster ball, 1 in steel", "drive", ball, METAL, mass=66.8, ex=(0, 0, -95))


def motor_left():
    y = MOTOR_FACE_Y
    m = cyl_y(GB_R, y - GB_L, y, z=MOTOR_Z)
    m = m.union(cyl_y(BOSS_R, y, y + BOSS_L, z=MOTOR_Z))
    m = m.union(cyl_y(SHAFT_R, y + BOSS_L, y + BOSS_L + SHAFT_L, z=MOTOR_Z))
    m = m.union(cyl_y(CAN_R, y - GB_L - CAN_L, y - GB_L, z=MOTOR_Z))
    m = m.union(cyl_y(ENC_R, y - GB_L - CAN_L - ENC_L, y - GB_L - CAN_L, z=MOTOR_Z))
    return m


def bracket_left():
    y = MOTOR_FACE_Y
    b = box(-17, 17, y, y + 4, DECK_Z1, MOTOR_Z + 20)
    b = b.union(box(-17, 17, y - 14, y + 4, DECK_Z1, DECK_Z1 + 4))
    saddle = box(-14, 14, y - GB_L - CAN_L + 5, y - GB_L - 5, DECK_Z1, MOTOR_Z - 6).cut(cyl_y(CAN_R + 0.2, 0, 80, z=MOTOR_Z))
    b = b.union(saddle)
    b = b.cut(cyl_y(BOSS_R + 0.7, y - 1, y + 5, z=MOTOR_Z))
    for x in (-M3_PITCH / 2, M3_PITCH / 2):
        b = b.cut(cyl_y(1.7, y - 1, y + 5, x=x, z=MOTOR_Z))
    for x in (-11.0, 11.0):
        b = b.cut(cyl_z(1.7, DECK_Z1 - 1, DECK_Z1 + 5, x, y - 7))
    b = b.cut(box(-15, 15, y - GB_L - 18, y - GB_L - 14, DECK_Z1 + 3, DECK_Z1 + 6))   # zip-tie slot: the tie wraps the can
    return b


def wheel_left():
    y0, y1 = WHEEL_Y - WHEEL_W / 2, WHEEL_Y + WHEEL_W / 2
    hub = cyl_y(TYRE_IN, y0, y1, z=MOTOR_Z).union(cyl_y(7.0, y0 - 7, y0, z=MOTOR_Z))
    hub = hub.cut(cyl_y(SHAFT_R + 0.1, y0 - 8, y1 + 1, z=MOTOR_Z))
    for k in range(5):
        cx, cz = polar(26.0, 72 * k + 18)
        hub = hub.cut(cyl_y(8.5, y0 - 1, y1 + 1, x=cx, z=MOTOR_Z + cz))
    hub = hub.cut(cyl_ax(1.5, (0, y0 - 3.5, MOTOR_Z), (0, y0 - 3.5, MOTOR_Z + 8)))     # M3 set screw onto the D flat
    tyre = cyl_y(WHEEL_R, y0, y1, z=MOTOR_Z).cut(cyl_y(TYRE_IN, y0 - 1, y1 + 1, z=MOTOR_Z))
    return hub, tyre


for side, sgn in (("left", 1), ("right", -1)):
    f = (lambda w: w) if sgn > 0 else mirror_y
    hub, tyre = wheel_left()
    add(f"wheel_hub_{side}", f"Wheel hub, {side}", "drive", f(hub), PETG, "print", "PETG",
        note="Push-fit on the 4 mm D shaft, M3 set screw.", ex=(0, 70 * sgn, 0))
    add(f"tyre_{side}", f"Tyre, {side}: 100 mm, TPU", "drive", f(tyre), TPU, "print", "TPU", ex=(0, 70 * sgn, 0))
    add(f"motor_{side}", f"Gearmotor {side}: 25GA370 12 V with hall encoder", "drive", f(motor_left()), METAL, mass=100,
        note="LISTING sizes; gearbox length changes with ratio.", ex=(0, 30 * sgn, 0))
    add(f"motor_bracket_{side}", f"Motor bracket, {side}", "drive", f(bracket_left()), PETG, "print", "PETG",
        note="Two M3 into the gearbox face, saddle under the can, two M3 into the deck.", ex=(0, 30 * sgn, 0))

# ---------------------------------------------------------------------------
# 2. Battery, power and base electronics
# ---------------------------------------------------------------------------
holder = box(CELL_X0 - 3, CELL_X0 + CELL_L + 3, -67, 67, DECK_Z1, CELL_Z + 7.5)
cells = None
for y in CELL_YS:
    holder = holder.cut(cyl_x(CELL_R + 0.3, CELL_X0 - 1.5, CELL_X0 + CELL_L + 1.5, y=y, z=CELL_Z))
    c = cyl_x(CELL_R, CELL_X0, CELL_X0 + CELL_L, y=y, z=CELL_Z)
    cells = c if cells is None else cells.union(c)
for x in (CELL_X0 + 15, CELL_X0 + CELL_L - 15):
    holder = holder.cut(box(x - 6, x + 6, -68, 68, CELL_Z + 3.5, CELL_Z + 8))     # strap slots
add("battery_holder", "Battery cradle with strap slots", "power", holder, PETG, "print", "PETG", ex=(0, 0, 40))
add("battery_cells", "Battery: 4S LiFePO4, four 32700 cells, 12.8 V 6 Ah", "power", cells, CELL, mass=4 * 142,
    note="LISTING: about 142 g a cell.", ex=(0, 0, 40))
add("bms", "4S LiFePO4 BMS board", "power", box(CELL_X0 + CELL_L + 3.5, CELL_X0 + CELL_L + 6.5, -25, 25, DECK_Z1 + 2, DECK_Z1 + 32), PCB, mass=25, ex=(0, 0, 40))

tray = box(-100, -22, -45, 45, DECK_Z1, DECK_Z1 + 3)
add("electronics_tray", "Electronics tray", "power", tray, PETG, "print", "PETG", ex=(0, 0, 25))
for nm, lab, b, m in (
        ("buck_boost", "12 V buck-boost for the Jetson, about 5 A", (-96, -48, 4, 40, 33, 55), 40),
        ("charger", "LiFePO4 4S charger board, fed from the dock", (-96, -56, -40, -4, 33, 48), 30),
        ("pico", "Raspberry Pi Pico 2: motors, sensors, eyes, watchdog", (-46, -25, -42, 9, 33, 40), 4),
        ("motor_driver", "Dual H-bridge motor driver", (-46, -25, 14, 40, 33, 42), 8)):
    add(nm, lab, "power", box(*b), PCB, mass=m, ex=(0, 0, 25))

for a, nm in zip(tof_angles, ("front", "front_left", "front_right", "rear")):
    add(f"tof_{nm}", f"Cliff sensor {nm.replace('_', ' ')}: VL53L1X looking down", "sensors",
        rbox(a, 104, 117, 18, DECK_Z1, DECK_Z1 + 3), PCB, mass=2, ex=(0, 0, 25))

pillar_all = None
for x, y in PILLARS:
    p = cyl_z(PILLAR_R, DECK_Z1, MID_Z0, x, y).cut(cyl_z(1.4, DECK_Z1 - 1, MID_Z0 + 1, x, y))
    pillar_all = p if pillar_all is None else pillar_all.union(p)
add("pillars", "Four pillars, base deck to mid deck (M3 at each end)", "body", pillar_all, PETG, "print", "PETG", ex=(0, 0, 60))

# ---------------------------------------------------------------------------
# 3. Bumper
# ---------------------------------------------------------------------------
bumper = ring_z(R_BODY, R_IN, BUMP_Z0, BUMP_Z1).intersect(sector(R_BODY + 5, -BUMP_ANG, BUMP_ANG, BUMP_Z0 - 1, BUMP_Z1 + 1))
guides = None
for s in (1, -1):
    bumper = bumper.union(rbox(25 * s, 100, R_IN + 0.3, 8, 66.4, 70.6))     # arms run in over the cells
    g = rbox(25 * s, 98, 110, 18, 65.4, MID_Z0).cut(rbox(25 * s, 97, 111, 9.2, 66.0, 71.0))
    guides = g if guides is None else guides.union(g)
    add(f"bump_switch_{'left' if s > 0 else 'right'}", "Bumper microswitch", "sensors",
        rbox(12 * s, 106, 113, 20, 31, 41).union(rbox(12 * s, 113, 121.5, 4, 34, 38)), BLACK, mass=3, ex=(70, 0, 0))
add("bumper", "Front bumper (presses two microswitches)", "body", bumper, ORANGE, "print", "ASA",
    note="Slides back about 3 mm on two arms; printed leaf springs or foam push it out.", ex=(110, 0, 0))
add("bumper_guides", "Bumper arm guides, under the mid deck", "body", guides, PETG, "print", "PETG", ex=(70, 0, 0))

# ---------------------------------------------------------------------------
# 4. Mid deck: Jetson, speaker, eyes, camera
# ---------------------------------------------------------------------------
mid = cyl_z(118.0, MID_Z0, MID_Z1).cut(cyl_z(15.0, MID_Z0 - 1, MID_Z1 + 1, -40.0, 0.0))
for y0, y1 in ((80, 130), (-130, -80)):              # the wheels come up through it (tops at 100 mm)
    mid = mid.cut(box(-54, 54, y0, y1, MID_Z0 - 1, MID_Z1 + 1))
for x, y in PILLARS:
    mid = mid.cut(cyl_z(1.7, MID_Z0 - 1, MID_Z1 + 1, x, y))
mid = mid.cut(box(20, 70, -60, -48, MID_Z0 - 1, MID_Z1 + 1)).cut(box(20, 70, 48, 60, MID_Z0 - 1, MID_Z1 + 1))   # cable slots
add("mid_deck", "Mid deck: Jetson, speaker, eyes, camera", "body", mid, DARK, "print", "PETG", ex=(0, 0, 120))

jx = JET_X0 + JET_L / 2
stand = None
for sx in (-1, 1):
    for sy in (-1, 1):
        c = cyl_z(3.0, MID_Z1, MID_Z1 + STANDOFF, jx + sx * JET_HOLES[0] / 2, sy * JET_HOLES[1] / 2)
        stand = c if stand is None else stand.union(c)
add("jetson_standoffs", "Jetson standoffs (hole pattern a GUESS until measured)", "body", stand, PETG, "print", "PETG", ex=(0, 0, 120))
jet_z0 = MID_Z1 + STANDOFF
add("jetson", "Jetson Orin Nano Super dev kit (outline only)", "brain",
    box(JET_X0, JET_X0 + JET_L, -JET_W / 2, JET_W / 2, jet_z0, jet_z0 + JET_H), (0.12, 0.13, 0.14), mass=200,
    note="100 x 79 x 21 mm, GUESS until measured.", ex=(0, 0, 120))

sp_x0, sp_x1, sp_y = -110.0, -52.0, 29.0
spk_c = (sp_x0 + sp_x1) / 2
spbox = box(sp_x0, sp_x1, -sp_y, sp_y, MID_Z1, 124.0).cut(box(sp_x0 + 2.5, sp_x1 - 2.5, -sp_y + 2.5, sp_y - 2.5, MID_Z1 + 2.5, 121.5))
spbox = spbox.cut(cyl_z(23.0, 120, 125, spk_c, 0))
add("speaker_box", "Sealed speaker box, fires up through the top cap", "body", spbox, PETG, "print", "PETG", ex=(0, 0, 120))
add("speaker", "50 mm full-range speaker", "brain",
    cyl_z(25.5, 124.0, 126.0, spk_c, 0).union(cyl_z(15.0, 106.0, 124.0, spk_c, 0)), BLACK, mass=60, ex=(0, 0, 120))

for s in (1, -1):
    a = EYE_ANG * s
    nm = "left" if s > 0 else "right"
    eye = radial_cyl(16.2, a, EYE_Z, 119.5, 122.0).union(radial_cyl(19.0, a, EYE_Z, 117.0, 119.5))
    add(f"eye_{nm}", f"Eye, {nm}: GC9A01 1.28 in round screen", "brain", eye, GLASS, mass=10, ex=(70, 25 * s, 120))
    holder_e = rbox(a, 106, 117, 30, MID_Z1, EYE_Z - 19).union(rbox(a, 113.5, 117, 30, EYE_Z - 19, EYE_Z + 12))
    holder_e = holder_e.cut(radial_cyl(19.3, a, EYE_Z, 116.9, 120))
    add(f"eye_mount_{nm}", f"Eye mount, {nm}", "body", holder_e, PETG, "print", "PETG", ex=(70, 25 * s, 120))

add("camera", "Camera: IMX219 160 deg wide (CSI)", "sensors",
    rbox(0, 112.5, 114, 25, CAM_Z - 12, CAM_Z + 12).union(radial_cyl(7.0, 0, CAM_Z, 114, 121.5)), BLACK, mass=6, ex=(70, 0, 120))
add("camera_mount", "Camera mount", "body", rbox(0, 107, 112.5, 25, MID_Z1, CAM_Z + 12), PETG, "print", "PETG", ex=(70, 0, 120))

# ---------------------------------------------------------------------------
# 5. Shell, top cap, mic array, lidar, switches
# ---------------------------------------------------------------------------
shell = ring_z(R_BODY, R_IN, DECK_Z0, TOP_Z0)
shell = shell.cut(sector(R_BODY + 6, -BUMP_ANG - 2, BUMP_ANG + 2, DECK_Z0 - 1, BUMP_Z1 + 1))
for s in (1, -1):
    shell = shell.cut(radial_cyl(16.5, EYE_ANG * s, EYE_Z, 115, 130))
shell = shell.cut(radial_cyl(7.5, 0, CAM_Z, 115, 130))
for base in (90.0, -90.0):                          # side vents: hot air out of the Jetson's fan
    for k in range(-5, 6):
        shell = shell.cut(rbox(base + 5 * k, 118, 130, 3, 86, 118))
add("shell", "Shell: one ASA tube, 250 mm across", "body", shell, SHELL, "print", "ASA",
    note="Eye windows, camera hole, side vents. Nothing on the back: the dock wall wraps it.", ex=(0, 0, 210))
plates = None
for s in (1, -1):
    a = 180 + PLATE_ANG * s
    p = ring_z(R_BODY + 0.6, R_BODY, PLATE_Z0, PLATE_Z1).intersect(sector(R_BODY + 5, a - 3.2, a + 3.2, PLATE_Z0 - 1, PLATE_Z1 + 1))
    plates = p if plates is None else plates.union(p)
add("charge_plates", "Charge plates: two copper strips on the back", "power", plates, COPPER, mass=4, ex=(0, 0, 210))
add("dock_magnet", "Magnet: tells the dock the robot is home", "power", radial_cyl(5.0, 180.0, 62.0, 120.0, R_IN - 0.1), METAL, mass=3, ex=(0, 0, 210))

ES = (-85.0, 62.0)          # rear of the top cap: e-stop, power switch and DC jack, clear of the dock wall
SW = (-90.0, -58.0)
JACK = (-100.0, 40.0)
cap = cyl_z(R_BODY, TOP_Z0, TOP_Z1).union(ring_z(R_IN - 0.2, R_IN - 2.2, TOP_Z0 - 6, TOP_Z0))
for k in range(4):                                    # mic holes
    cap = cap.cut(cyl_z(1.2, TOP_Z0 - 1, TOP_Z1 + 1, *polar(MIC_RING, 90 * k)))
for x in (54.0, 61.0, 68.0, 75.0):                    # air in, over the Jetson's fan
    cap = cap.cut(box(x, x + 3, -40, 40, TOP_Z0 - 1, TOP_Z1 + 1))
for i in range(-3, 4):                                # speaker grille
    for j in range(-3, 4):
        x, y = spk_c + 6 * i, 6 * j
        if math.hypot(x - spk_c, y) < 21:
            cap = cap.cut(cyl_z(1.8, TOP_Z0 - 1, TOP_Z1 + 1, x, y))
cap = cap.cut(cyl_z(11.0, TOP_Z0 - 1, TOP_Z1 + 1, *ES))
cap = cap.cut(box(SW[0] - 6.6, SW[0] + 6.6, SW[1] - 9.6, SW[1] + 9.6, TOP_Z0 - 1, TOP_Z1 + 1))
cap = cap.cut(cyl_z(6.0, TOP_Z0 - 1, TOP_Z1 + 1, *JACK))
cap = cap.cut(cyl_z(6.0, TOP_Z0 - 1, TOP_Z1 + 1, 0, 55))     # lidar cable
for sx in (-1, 1):
    for sy in (-1, 1):
        x, y = sx * LIDAR_HOLES / 2, sy * LIDAR_HOLES / 2
        cap = cap.union(cyl_z(3.5, TOP_Z1, TOP_Z1 + LIDAR_RISE, x, y)).cut(cyl_z(1.25, TOP_Z1, TOP_Z1 + LIDAR_RISE + 1, x, y))
for k in range(4):
    x, y = polar(MIC_R - 5.5, 45 + 90 * k)
    cap = cap.union(cyl_z(2.5, 124.0, TOP_Z0, x, y))
add("top_cap", "Top cap: lidar posts, mic holes, vents, speaker grille, e-stop", "body", cap, DARK, "print", "ASA", ex=(0, 0, 290))

add("mic_array", "ReSpeaker XVF3800 4-mic array (99 mm board)", "sensors",
    cyl_z(MIC_R, 122.4, 124.0).union(box(-MIC_R + 2, -MIC_R + 12, -6, 6, 118.5, 122.4)), PCB, mass=30, ex=(0, 0, 270))
add("estop", "Emergency stop button", "power",
    cyl_z(13.0, 94.0, TOP_Z0, *ES).union(cyl_z(18.0, TOP_Z1, TOP_Z1 + 16, *ES)), (0.80, 0.10, 0.08), mass=40, ex=(0, 0, 290))

add("power_switch", "Power switch (rocker)", "power",
    box(SW[0] - 6.5, SW[0] + 6.5, SW[1] - 9.5, SW[1] + 9.5, TOP_Z0 - 24, TOP_Z0).union(
        box(SW[0] - 8.5, SW[0] + 8.5, SW[1] - 11.5, SW[1] + 11.5, TOP_Z1, TOP_Z1 + 2)), BLACK, mass=6, ex=(0, 0, 290))
add("dc_jack", "DC jack: plug-in charging without the dock", "power",
    cyl_z(5.5, TOP_Z0 - 20, TOP_Z0, *JACK).union(cyl_z(7.5, TOP_Z1, TOP_Z1 + 2, *JACK)), METAL, mass=5, ex=(0, 0, 290))

lz = TOP_Z1 + LIDAR_RISE
lidar = box(-LIDAR_SQ / 2, LIDAR_SQ / 2, -LIDAR_SQ / 2, LIDAR_SQ / 2, lz, lz + LIDAR_BASE_H).union(cyl_z(LIDAR_DOME_R, lz + LIDAR_BASE_H, lz + LIDAR_H))
add("lidar", "Lidar: Slamtec RPLIDAR C1 (datasheet outline)", "sensors", lidar, (0.18, 0.19, 0.21), mass=110, ex=(0, 0, 340))

# ---------------------------------------------------------------------------
# 6. Dock (robot frame, robot in it)
# ---------------------------------------------------------------------------
wall = ring_z(DOCK_RI + DOCK_T, DOCK_RI, 0, DOCK_H).intersect(sector(DOCK_RI + DOCK_T + 5, 180 - DOCK_SPAN, 180 + DOCK_SPAN, -1, DOCK_H + 1))
plate = box(-215, -DOCK_RI - 2, -110, 110, 0, 5).cut(cyl_z(DOCK_RI, -1, 6))
base = wall.union(plate)
base = base.cut(box(-146, -140, -56, 56, 4, 6))                     # socket for the tag tower
for s in (1, -1):                                                   # holes for the contact springs' wires
    base = base.cut(radial_cyl(2.0, 180 + PLATE_ANG * s, 44.0, DOCK_RI - 1, DOCK_RI + DOCK_T + 1))
base = base.cut(radial_cyl(2.5, 180.0, 62.0, DOCK_RI - 1, DOCK_RI + DOCK_T + 1))
for s in (1, -1):
    base = base.cut(cyl_z(3.0, -1, 6, -190, 85 * s))                # screw it down
add("dock_base", "Dock: curved wall that centres the robot, and floor plate", "dock", base, DARK, "print", "ASA",
    note="Screw to the floor or wall so the robot can't push it away.", ex=(-160, 0, 0))
tower = box(-146, -140, -55, 55, 5, 240)
add("dock_tower", "Dock tag tower (AprilTag the camera finds)", "dock", tower, DARK, "print", "ASA", ex=(-200, 0, 0))
add("dock_tag", "AprilTag 36h11, 80 mm: print it on paper or in two colours", "dock",
    box(-140, -139.6, -TAG / 2, TAG / 2, 140, 140 + TAG), (0.95, 0.95, 0.95), mass=2, ex=(-200, 0, 0))
springs = None
for s in (1, -1):
    sp = rbox(180 + PLATE_ANG * s, R_BODY + 0.7, DOCK_RI - 0.4, 8, 40, 48)
    springs = sp if springs is None else springs.union(sp)
add("dock_contacts", "Dock spring contacts, live only when the robot is home", "dock", springs, COPPER, mass=6, ex=(-160, 0, 0))
add("dock_hall", "Hall sensor behind the wall: sees the robot's magnet", "dock",
    rbox(180, DOCK_RI + DOCK_T, DOCK_RI + DOCK_T + 2, 6, 58, 66), PCB, mass=1, ex=(-160, 0, 0))
add("dock_board", "Dock switch board: turns the contacts on when the robot is home", "dock",
    box(-200, -160, -30, 30, 5, 20), PCB, mass=20, ex=(-160, 0, 0))
cover = box(-205, -152, -35, 35, 5, 28).cut(box(-203, -154, -33, 33, 4, 26))
cover = cover.cut(cyl_x(5.5, -206, -202, y=0, z=15))                # DC jack from the 20 V brick
add("dock_cover", "Dock electronics cover", "dock", cover, DARK, "print", "ASA", ex=(-160, 0, 60))

# ---------------------------------------------------------------------------
# 7. Checks
# ---------------------------------------------------------------------------
print(f"{len(parts)} parts", flush=True)
for d in parts:
    d["bb"] = bbox(d["shape"])
    d["vol"] = volume(d["shape"])
    if d["kind"] == "print":
        d["mass"] = round(d["vol"] / 1000 * DENS[d["material"]] * FILL, 1)

clashes = []
if CLASH:
    print("overlap check", flush=True)

    def bb_hit(a, b):
        return not (a[3] < b[0] or b[3] < a[0] or a[4] < b[1] or b[4] < a[1] or a[5] < b[2] or b[5] < a[2])

    for i, a in enumerate(parts):
        for b in parts[i + 1:]:
            if not bb_hit(a["bb"], b["bb"]):
                continue
            v = volume(BRepAlgoAPI_Common(a["shape"], b["shape"]).Shape())
            if v > 0.5:
                clashes.append(dict(a=a["name"], b=b["name"], mm3=round(v, 1)))
    print(f"  {len(clashes)} overlaps", flush=True)
    for c in clashes:
        print("   ", c, flush=True)

bed = []
for d in parts:
    if d["kind"] != "print":
        continue
    x0, y0, z0, x1, y1, z1 = d["bb"]
    dims = sorted([x1 - x0, y1 - y0, z1 - z0], reverse=True)
    # On the bed the two biggest sizes lie flat, so it fits if they fit and the third is under the height.
    fits = dims[0] <= BED - 3 and dims[1] <= BED - 3 and dims[2] <= BED - 3
    bed.append(dict(name=d["name"], material=d["material"], size=[round(v, 1) for v in dims], grams=d["mass"], fits=fits))

robot = [d for d in parts if d["group"] != "dock"]
M = sum(d["mass"] for d in robot)
com = sum(centroid(d["shape"]) * d["mass"] for d in robot) / M
floor_parts = {"tyre_left", "tyre_right", "wheel_hub_left", "wheel_hub_right", "caster_ball_front", "caster_ball_rear", "caster_cup_front", "caster_cup_rear"}
clear = min(d["bb"][2] for d in robot if d["name"] not in floor_parts)
cup_clear = min(d["bb"][2] for d in robot if d["name"].startswith("caster_cup"))

# Support: two wheels and the front caster. The rear caster is a tip stop 1.5 mm up.
g = 9.81
h = com[2]
fwd = CASTER_X - com[0]           # distance to the front caster, for braking while driving forward
back = com[0] - 0.0               # until the rear caster touches it rocks back about the wheel axle
side_pts = [(0.0, WHEEL_Y), (CASTER_X, 0.0), (0.0, -WHEEL_Y), (-CASTER_X, 0.0)]


def edge_dist(p, a, b):
    a, b, p = np.array(a), np.array(b), np.array(p)
    t = b - a
    q = p - a
    return abs(t[0] * q[1] - t[1] * q[0]) / np.linalg.norm(t)


side = min(edge_dist(com[:2], side_pts[0], side_pts[1]), edge_dist(com[:2], side_pts[0], side_pts[3]))
lidar_plane = lz + LIDAR_PLANE
others_top = max(d["bb"][5] for d in robot if d["name"] not in ("lidar",))
v_top = MOTOR_RPM / 60 * math.pi * 2 * WHEEL_R / 1000

report = dict(
    when="2026-12-06",
    sizes=dict(diameter=2 * R_BODY, height_to_top_cap=TOP_Z1, height_to_lidar_top=round(lz + LIDAR_H, 1),
               lidar_scan_plane=round(lidar_plane, 1), highest_other_part=round(others_top, 1),
               ground_clearance_body=round(clear, 1), ground_clearance_caster_cups=round(cup_clear, 1),
               wheel_track=2 * WHEEL_Y, wheel_diameter=2 * WHEEL_R),
    mass=dict(robot_g=round(M), printed_g=round(sum(d["mass"] for d in robot if d["kind"] == "print")),
              com_mm=[round(float(v), 1) for v in com], note="printed parts at 75 % of solid; bought parts from listings or guesses"),
    balance=dict(
        rests_on="two wheels and the front caster" if com[0] > 0 else "two wheels and the rear caster (tip stop): move weight forward",
        max_braking_g=round(float(fwd / h), 2), max_side_g=round(float(side / h), 2),
        static_tip_deg_forward=round(math.degrees(math.atan(fwd / h)), 1),
        static_tip_deg_side=round(math.degrees(math.atan(side / h)), 1),
        note="g that tips it over pitching forward (hard stop going forward) and sideways (sharp turn). Under 0.3 g is a real limit."),
    speed=dict(top_m_s=round(v_top, 2), note=f"{MOTOR_RPM:.0f} rpm GUESS on 100 mm wheels"),
    bed_fit=bed,
    overlaps=clashes,
    bought=[dict(name=d["name"], label=d["label"], grams=d["mass"]) for d in parts if d["kind"] == "buy"],
)
with open(os.path.join(OUT, "report.json"), "w") as f:
    json.dump(report, f, indent=1)
print(json.dumps({k: report[k] for k in ("sizes", "mass", "balance", "speed")}, indent=1), flush=True)
bad = [b for b in bed if not b["fits"]]
print("bed misfits:", bad, flush=True)

# ---------------------------------------------------------------------------
# 8. Files: STL per printed part, STEP of the lot
# ---------------------------------------------------------------------------
for d in parts:
    if d["kind"] == "print":
        cq.exporters.export(cq.Shape.cast(d["shape"]), os.path.join(STL, d["name"] + ".stl"), tolerance=0.05, angularTolerance=0.1)
if WRITE_STEP:
    asm = cq.Assembly(name="garage_buddy")
    for d in parts:
        asm.add(cq.Shape.cast(d["shape"]), name=d["name"], color=cq.Color(*d["color"]))
    asm.save(os.path.join(OUT, "garage_buddy.step"))

# ---------------------------------------------------------------------------
# 9. Mesh for the viewer: float32 positions, int8 normals, uint32 indices, gzipped, base64 in a script file.
# ---------------------------------------------------------------------------
print("mesh", flush=True)


def mesh(shape, tol=0.12, ang=0.3):
    BRepMesh_IncrementalMesh(shape, tol, False, ang, False)
    P, N, I, base_i = [], [], [], 0
    for f in cq.Shape.cast(shape).Faces():
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f.wrapped, loc)
        if tri is None:
            continue
        tf = loc.Transformation()
        n = tri.NbNodes()
        p = np.empty((n, 3))
        for i in range(n):
            q = tri.Node(i + 1).Transformed(tf)
            p[i] = (q.X(), q.Y(), q.Z())
        m = tri.NbTriangles()
        t = np.empty((m, 3), dtype=np.int64)
        for i in range(m):
            tr = tri.Triangle(i + 1)
            t[i] = (tr.Value(1) - 1, tr.Value(2) - 1, tr.Value(3) - 1)
        if f.wrapped.Orientation() == TopAbs_REVERSED:
            t = t[:, [0, 2, 1]]
        fn = np.cross(p[t[:, 1]] - p[t[:, 0]], p[t[:, 2]] - p[t[:, 0]])
        vn = np.zeros((n, 3))
        for k in range(3):
            np.add.at(vn, t[:, k], fn)
        L = np.linalg.norm(vn, axis=1, keepdims=True)
        L[L == 0] = 1
        P.append(p)
        N.append(vn / L)
        I.append(t + base_i)
        base_i += n
    return np.vstack(P), np.vstack(N), np.vstack(I)


blob, meta = bytearray(), []
for d in parts:
    P, N, I = mesh(d["shape"])
    o = len(blob)
    blob += P.astype("<f4").tobytes()
    nb = np.clip(np.round(N * 127), -127, 127).astype(np.int8).tobytes()
    blob += nb + b"\0" * ((-len(nb)) % 4)
    blob += I.astype("<u4").tobytes()
    meta.append(dict(n=d["name"], l=d["label"], g=d["group"], k=d["kind"], m=d["material"], col=[round(c, 3) for c in d["color"]],
                     w=d["mass"], note=d["note"], ex=list(d["ex"]), v=len(P), t=len(I), o=o))
z = base64.b64encode(gzip.compress(bytes(blob), 9)).decode()
# Same file layout as build_concepts.py, so the viewer shows this body beside the character ones.
rep = dict(title="First draw (vacuum style)",
           sizes=dict(length=2 * R_BODY, width=2 * R_BODY, height=report["sizes"]["height_to_lidar_top"],
                      lidar_scan_plane=report["sizes"]["lidar_scan_plane"], ground_clearance=report["sizes"]["ground_clearance_body"]),
           mass=report["mass"], balance=report["balance"], speed=report["speed"], lidar=dict(blocked=[], blocked_deg=0.0),
           bed_fit=report["bed_fit"], overlaps=report["overlaps"])
with open(os.path.join(VIEWER, "model-vacuum.js"), "w") as f:
    f.write("(window.GB_MODELS = window.GB_MODELS || {}).vacuum = {parts: " + json.dumps(meta, separators=(",", ":"))
            + ", report: " + json.dumps(rep, separators=(",", ":")) + ', mesh: "' + z + '"};\n')
print(f"mesh {len(blob) / 1e6:.1f} MB raw, {len(z) / 1e6:.1f} MB in model-vacuum.js", flush=True)
