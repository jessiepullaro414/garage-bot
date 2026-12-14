"""Shared CAD helpers for the Garage Buddy body scripts: shapes, the bought parts drawn at their outlines,
and the checks every body gets (overlaps, bed fit, mass and balance, what the lidar can't see).

Frame: X forward, Y to the robot's left, Z up, millimetres, origin on the floor under the drive axle.
Source tags on numbers: DATASHEET (maker drawing), LISTING (seller page, varies), GUESS (my choice, to check).
"""
import base64
import gzip
import json
import math
import os

import cadquery as cq
import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_REVERSED
from OCP.TopLoc import TopLoc_Location

BED = 256.0             # DATASHEET: Bambu Lab X1C, 256 x 256 x 256 mm
DENS = dict(ASA=1.07, PETG=1.27, TPU=1.21)
FILL = 0.75             # GUESS: walls plus 20-25 % infill, as a share of solid

# Colours (sRGB 0-1)
DARK = (0.16, 0.17, 0.18)
ORANGE = (0.93, 0.45, 0.12)
PETG = (0.30, 0.42, 0.52)
TPU = (0.08, 0.08, 0.08)
METAL = (0.62, 0.63, 0.65)
PCB = (0.10, 0.36, 0.20)
BLACK = (0.05, 0.05, 0.06)
COPPER = (0.80, 0.48, 0.25)
GLASS = (0.10, 0.12, 0.16)
CELL = (0.20, 0.45, 0.80)
WHITE = (0.93, 0.93, 0.91)

# Bought parts. Motor: 25GA370 / JGA25-370 12 V with hall encoder (LISTING: gearbox 25 mm x 17-27 mm by ratio,
# can 24 x 31 mm, 4 mm D shaft 11.5-17 mm, two M3 at 17 mm on the face).
GB_R, GB_L, CAN_R, CAN_L, ENC_R, ENC_L = 12.5, 21.0, 12.2, 31.0, 12.5, 13.0
SHAFT_R, SHAFT_L, BOSS_R, BOSS_L, M3_PITCH = 2.0, 11.5, 3.5, 2.5, 17.0
MOTOR_LEN = GB_L + CAN_L + ENC_L
CELL_R, CELL_L = 16.1, 70.5           # LISTING: 32700 LiFePO4, about 32.2 x 70.5 mm, 142 g
JET = (100.0, 79.0, 21.0)             # Jetson Orin Nano Super dev kit, GUESS until measured
JET_HOLES = (86.0, 58.0)              # GUESS: the old Nano carrier's pattern
LIDAR_SQ, LIDAR_BASE_H, LIDAR_H, LIDAR_HOLES, LIDAR_PLANE = 55.6, 23.1, 41.3, 43.0, 29.8   # DATASHEET RPLIDAR C1
LIDAR_DOME_R = 23.0                   # GUESS from the drawing's proportions
MIC_R, MIC_RING = 49.5, 33.0          # LISTING: XVF3800 99 mm board, mics on a 66 mm circle
SCREEN5 = (121.0, 77.0, 10.0)         # LISTING-ish GUESS: 5 in 800 x 480 HDMI panel; visible area about 108 x 65
SCREEN5_VIEW = (108.0, 65.0)
SERVO = (40.7, 19.7, 42.9)            # LISTING: MG996R-size servo body
SMALL_BALL_R = 9.525                  # 3/4 in steel ball


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cbox(cx, cy, cz, dx, dy, dz):
    return box(cx - dx / 2, cx + dx / 2, cy - dy / 2, cy + dy / 2, cz - dz / 2, cz + dz / 2)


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


def sphere(r, c):
    return cq.Workplane("XY").add(cq.Solid.makeSphere(r, cq.Vector(*c), angleDegrees1=-90, angleDegrees2=90))


def polar(r, deg):
    a = math.radians(deg)
    return r * math.cos(a), r * math.sin(a)


def radial_cyl(r, deg, z, r0, r1, c=(0.0, 0.0)):
    (x0, y0), (x1, y1) = polar(r0, deg), polar(r1, deg)
    return cyl_ax(r, (c[0] + x0, c[1] + y0, z), (c[0] + x1, c[1] + y1, z))


def rbox(deg, r0, r1, w, z0, z1):
    return box(r0, r1, -w / 2, w / 2, z0, z1).rotate((0, 0, 0), (0, 0, 1), deg)


def sector(r, a0, a1, z0, z1):
    m = (a0 + a1) / 2
    return (cq.Workplane("XY").workplane(offset=z0).moveTo(0, 0).lineTo(*polar(r, a0))
            .threePointArc(polar(r, m), polar(r, a1)).close().extrude(z1 - z0))


def rrect(lx, ly, r, z0, z1, cx=0.0, cy=0.0):
    """Rounded rectangle prism, lx along X, ly along Y."""
    return cq.Workplane("XY").workplane(offset=z0).center(cx, cy).rect(lx, ly).extrude(z1 - z0).edges("|Z").fillet(r)


def rtube(lx, ly, r, wall, z0, z1, cx=0.0, cy=0.0):
    return rrect(lx, ly, r, z0, z1, cx, cy).cut(rrect(lx - 2 * wall, ly - 2 * wall, max(r - wall, 0.5), z0 - 1, z1 + 1, cx, cy))


def along(r, d, c, r0, r1):
    """Cylinder of radius r along unit direction d from centre c, between distances r0 and r1."""
    d = np.array(d, float) / np.linalg.norm(d)
    c = np.array(c, float)
    return cyl_ax(r, tuple(c + d * r0), tuple(c + d * r1))


def mirror_y(wp):
    return wp.mirror("XZ")


def mirror_x(wp):
    return wp.mirror("YZ")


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


def wrapped(shape):
    if isinstance(shape, cq.Workplane):
        vals = shape.vals()
        return vals[0].wrapped if len(vals) == 1 else cq.Compound.makeCompound(vals).wrapped
    return shape.wrapped if hasattr(shape, "wrapped") else shape


# ---------------------------------------------------------------------------
# Drive parts, built for the left side (+Y) and mirrored for the right
# ---------------------------------------------------------------------------
def motor_face_y(wheel_y, wheel_w):
    return wheel_y - wheel_w / 2 - 12.0


def motor_left(face_y, z):
    m = cyl_y(GB_R, face_y - GB_L, face_y, z=z)
    m = m.union(cyl_y(BOSS_R, face_y, face_y + BOSS_L, z=z))
    m = m.union(cyl_y(SHAFT_R, face_y + BOSS_L, face_y + BOSS_L + SHAFT_L, z=z))
    m = m.union(cyl_y(CAN_R, face_y - GB_L - CAN_L, face_y - GB_L, z=z))
    return m.union(cyl_y(ENC_R, face_y - MOTOR_LEN, face_y - GB_L - CAN_L, z=z))


def bracket_left(face_y, z, floor):
    y = face_y
    b = box(-17, 17, y, y + 4, floor, z + 16).union(box(-17, 17, y - 14, y + 4, floor, floor + 4))
    saddle = box(-14, 14, y - GB_L - CAN_L + 5, y - GB_L - 5, floor, z - 6).cut(cyl_y(CAN_R + 0.2, y - 80, y, z=z))
    b = b.union(saddle).cut(cyl_y(BOSS_R + 0.7, y - 1, y + 5, z=z))
    for x in (-M3_PITCH / 2, M3_PITCH / 2):
        b = b.cut(cyl_y(1.7, y - 1, y + 5, x=x, z=z))
    return b


def wheel_left(r, w, yc, z):
    y0, y1 = yc - w / 2, yc + w / 2
    tin = r - 7.0
    hub = cyl_y(tin, y0, y1, z=z).union(cyl_y(7.0, y0 - 7, y0, z=z)).cut(cyl_y(SHAFT_R + 0.1, y0 - 8, y1 + 1, z=z))
    for k in range(5):
        cx, cz = polar(tin * 0.6, 72 * k + 18)
        hub = hub.cut(cyl_y(tin * 0.2, y0 - 1, y1 + 1, x=cx, z=z + cz))
    tyre = cyl_y(r, y0, y1, z=z).cut(cyl_y(tin, y0 - 1, y1 + 1, z=z))
    return hub, tyre


def caster(x, floor_under, lift=0.0, ball_r=SMALL_BALL_R):
    zc = ball_r + lift
    z0 = zc - ball_r * 0.37
    cup = cyl_z(ball_r + 4.5, z0, floor_under, x, 0).cut(sphere(ball_r + 0.25, (x, 0, zc)))
    for k in range(4):
        cup = cup.cut(rbox(45 + 90 * k, ball_r * 0.5, ball_r + 6, 1.2, z0 - 1, zc + 2).translate((x, 0, 0)))
    return cup, sphere(ball_r, (x, 0, zc))


def lidar_at(cx, cy, z0):
    s = LIDAR_SQ / 2
    return box(cx - s, cx + s, cy - s, cy + s, z0, z0 + LIDAR_BASE_H).union(cyl_z(LIDAR_DOME_R, z0 + LIDAR_BASE_H, z0 + LIDAR_H, cx, cy))


def jetson_at(x0, cy, z0):
    return box(x0, x0 + JET[0], cy - JET[1] / 2, cy + JET[1] / 2, z0, z0 + JET[2])


def jetson_standoffs(x0, cy, floor, h=4.0):
    cx = x0 + JET[0] / 2
    s = None
    for sx in (-1, 1):
        for sy in (-1, 1):
            c = cyl_z(3.0, floor, floor + h, cx + sx * JET_HOLES[0] / 2, cy + sy * JET_HOLES[1] / 2)
            s = c if s is None else s.union(c)
    return s


def cells_pair_y(x0, z_floor):
    """Two 32700 cells lying along Y, side by side in X from x0 (toward +X), and their cradle."""
    zc = z_floor + 2.5 + CELL_R
    cells, holder = None, box(x0 - 3, x0 + 4 * CELL_R + 3.5, -CELL_L / 2 - 3, CELL_L / 2 + 3, z_floor, zc + 8)
    for k in range(2):
        xc = x0 + CELL_R + k * (2 * CELL_R + 0.5)
        c = cyl_y(CELL_R, -CELL_L / 2, CELL_L / 2, x=xc, z=zc)
        cells = c if cells is None else cells.union(c)
        holder = holder.cut(cyl_y(CELL_R + 0.3, -CELL_L / 2 - 1.5, CELL_L / 2 + 1.5, x=xc, z=zc))
    holder = holder.cut(box(x0 + 2 * CELL_R - 5, x0 + 2 * CELL_R + 5, -CELL_L / 2 - 4, CELL_L / 2 + 4, zc + 3, zc + 9))  # strap
    return cells, holder


def screen5(face_x, cy, cz):
    """5 in panel facing +X, its front face at face_x."""
    return box(face_x - SCREEN5[2], face_x, cy - SCREEN5[0] / 2, cy + SCREEN5[0] / 2, cz - SCREEN5[1] / 2, cz + SCREEN5[1] / 2)


def speaker_x(face_x, cy, cz):
    """50 mm driver firing +X, frame front at face_x."""
    return cyl_x(25.5, face_x - 2.5, face_x, y=cy, z=cz).union(cyl_x(15.0, face_x - 20.5, face_x - 2.5, y=cy, z=cz))


def camera_x(face_x, cy, cz):
    """IMX219 wide camera facing +X: 25 x 24 board, lens 14 mm through the wall to face_x."""
    return box(face_x - 9.5, face_x - 8.0, cy - 12.5, cy + 12.5, cz - 12, cz + 12).union(cyl_x(7.0, face_x - 8.0, face_x, y=cy, z=cz))


def mic_board(cx, cy, z0):
    return cyl_z(MIC_R, z0, z0 + 1.6, cx, cy)


def gc9a01(c, d, rface):
    """Round 1.28 in screen whose glass face sits rface from c along d."""
    return along(16.2, d, c, rface - 2.5, rface).union(along(19.0, d, c, rface - 5.0, rface - 2.5))


# ---------------------------------------------------------------------------
# A model: parts plus the checks
# ---------------------------------------------------------------------------
class Model:
    def __init__(self, key, title):
        self.key, self.title, self.parts = key, title, []

    def add(self, name, label, group, shape, color, kind="buy", material=None, mass=None, note="", ex=(0, 0, 0)):
        self.parts.append(dict(name=name, label=label, group=group, shape=wrapped(shape), color=color, kind=kind,
                               material=material, mass=mass, note=note, ex=ex))

    def check(self, support, lidar_c, lidar_plane, speed=None, clash=True):
        """support: dict(wheels=[(x, y)], front=(x, y), rear=(x, y) tip stop)."""
        P = self.parts
        for d in P:
            d["bb"] = bbox(d["shape"])
            d["vol"] = volume(d["shape"])
            if d["kind"] == "print":
                d["mass"] = round(d["vol"] / 1000 * DENS[d["material"]] * FILL, 1)
        over = []
        if clash:
            for i, a in enumerate(P):
                for b in P[i + 1:]:
                    if a["kind"] == "show" or b["kind"] == "show":     # pictures on the screen, not parts
                        continue
                    A, B = a["bb"], b["bb"]
                    if A[3] < B[0] or B[3] < A[0] or A[4] < B[1] or B[4] < A[1] or A[5] < B[2] or B[5] < A[2]:
                        continue
                    v = volume(BRepAlgoAPI_Common(a["shape"], b["shape"]).Shape())
                    if v > 0.5:
                        over.append(dict(a=a["name"], b=b["name"], mm3=round(v, 1)))
        bed = []
        for d in P:
            if d["kind"] != "print":
                continue
            x0, y0, z0, x1, y1, z1 = d["bb"]
            dims = sorted([x1 - x0, y1 - y0, z1 - z0], reverse=True)
            bed.append(dict(name=d["name"], material=d["material"], size=[round(v, 1) for v in dims],
                            grams=d["mass"], fits=all(v <= BED - 3 for v in dims)))
        robot = [d for d in P if d["group"] != "dock" and d["kind"] != "show"]
        M = sum(d["mass"] for d in robot)
        com = sum(centroid(d["shape"]) * d["mass"] for d in robot) / M
        floor_ok = ("tyre", "wheel_hub", "caster", "track_", "sprocket_", "idler_", "road_wheels_")
        clear = min(d["bb"][2] for d in robot if not d["name"].startswith(floor_ok))
        h = com[2]
        fx = support["front"][0]
        wl = support["wheels"][0]

        def edge(p, a, b):
            t, q = np.array(b) - np.array(a), np.array(p) - np.array(a)
            return abs(t[0] * q[1] - t[1] * q[0]) / np.linalg.norm(t)

        side = min(edge(com[:2], wl, support["front"]), edge(com[:2], wl, support["rear"]))
        blocked, blocked_deg = self.lidar_shadow(lidar_c, lidar_plane)
        rx = [d["bb"] for d in robot]
        size = dict(length=round(max(b[3] for b in rx) - min(b[0] for b in rx)), width=round(max(b[4] for b in rx) - min(b[1] for b in rx)),
                    height=round(max(b[5] for b in rx)), lidar_scan_plane=round(lidar_plane, 1), ground_clearance=round(clear, 1))
        com = [float(v) for v in com]
        self.report = dict(
            key=self.key, title=self.title, sizes=size,
            mass=dict(robot_g=round(M), printed_g=round(sum(d["mass"] for d in robot if d["kind"] == "print")), com_mm=[round(v, 1) for v in com]),
            balance=dict(rests_on="wheels and front caster" if com[0] > 0 else "wheels and rear caster: move weight forward",
                         max_braking_g=round(float((fx - com[0]) / h), 2), max_side_g=round(float(side / h), 2)),
            speed=speed, lidar=dict(blocked=blocked, blocked_deg=blocked_deg),
            bed_fit=bed, overlaps=over,
            bought=[dict(name=d["name"], label=d["label"], grams=d["mass"]) for d in P if d["kind"] == "buy"])
        return self.report

    def lidar_shadow(self, c, z):
        """Angular sectors the lidar cannot see at its scan plane, from robot parts cut by that plane."""
        slab = box(-900, 900, -900, 900, z - 0.6, z + 0.6).val().wrapped
        out = []
        for d in self.parts:
            if d["group"] == "dock" or d["name"] == "lidar" or d["kind"] == "show" or d.get("window"):   # a window it sees through
                continue
            b = d["bb"]
            if b[2] > z + 0.6 or b[5] < z - 0.6:
                continue
            s = BRepAlgoAPI_Common(d["shape"], slab).Shape()
            if volume(s) < 0.1:
                continue
            for piece in cq.Shape.cast(s).Solids():
                r = self._sector(piece.wrapped, c, d["name"])
                if r:
                    out.append(r)
        bins = np.zeros(3600, bool)
        for o in out:
            a0 = int(round(o["from_deg"] * 10))
            bins[np.arange(a0, a0 + int(round(o["deg"] * 10))) % 3600] = True
        return out, round(bins.sum() / 10, 1)

    def _sector(self, s, c, name):
        if True:
            BRepMesh_IncrementalMesh(s, 0.5, False, 0.5, False)
            pts = []
            for f in cq.Shape.cast(s).Faces():
                loc = TopLoc_Location()
                tri = BRep_Tool.Triangulation_s(f.wrapped, loc)
                if tri is None:
                    continue
                for i in range(tri.NbNodes()):
                    q = tri.Node(i + 1).Transformed(loc.Transformation())
                    pts.append((q.X() - c[0], q.Y() - c[1]))
            if not pts:
                return None
            p = np.array(pts)
            r = np.hypot(p[:, 0], p[:, 1])
            if r.min() < LIDAR_SQ / 2:     # the lidar's own mount, below the window
                return None
            a = np.sort(np.degrees(np.arctan2(p[:, 1], p[:, 0])) % 360)
            gaps = np.diff(np.concatenate([a, [a[0] + 360]]))
            k = int(np.argmax(gaps))
            start, width = a[(k + 1) % len(a)], 360 - gaps[k]
            if width > 300:                 # it surrounds the lidar: a wall with no slot
                return dict(part=name, from_deg=0.0, deg=360.0, at_mm=round(float(r.min())))
            return dict(part=name, from_deg=round(float(start), 1), deg=round(float(width), 1), at_mm=round(float(r.min())))

    def write(self, out_dir, viewer_dir, step=False):
        stl = os.path.join(out_dir, self.key, "stl")
        os.makedirs(stl, exist_ok=True)
        for d in self.parts:
            if d["kind"] == "print":
                cq.exporters.export(cq.Shape.cast(d["shape"]), os.path.join(stl, d["name"] + ".stl"), tolerance=0.05, angularTolerance=0.1)
        with open(os.path.join(out_dir, self.key, "report.json"), "w") as f:
            json.dump(self.report, f, indent=1)
        if step:
            asm = cq.Assembly(name=self.key)
            for d in self.parts:
                asm.add(cq.Shape.cast(d["shape"]), name=d["name"], color=cq.Color(*d["color"]))
            asm.save(os.path.join(out_dir, self.key, self.key + ".step"))
        blob, meta = bytearray(), []
        for d in self.parts:
            P, N, I = mesh(d["shape"])
            o = len(blob)
            blob += P.astype("<f4").tobytes()
            nb = np.clip(np.round(N * 127), -127, 127).astype(np.int8).tobytes()
            blob += nb + b"\0" * ((-len(nb)) % 4)
            blob += I.astype("<u4").tobytes()
            meta.append(dict(n=d["name"], l=d["label"], g=d["group"], k=d["kind"], m=d["material"], col=[round(c, 3) for c in d["color"]],
                             w=d["mass"], note=d["note"], ex=list(d["ex"]), v=len(P), t=len(I), o=o))
        z = base64.b64encode(gzip.compress(bytes(blob), 9)).decode()
        rep = {k: self.report[k] for k in ("title", "sizes", "mass", "balance", "speed", "lidar", "bed_fit", "overlaps")}
        with open(os.path.join(viewer_dir, f"model-{self.key}.js"), "w") as f:
            f.write("(window.GB_MODELS = window.GB_MODELS || {})[" + json.dumps(self.key) + "] = {parts: "
                    + json.dumps(meta, separators=(",", ":")) + ", report: " + json.dumps(rep, separators=(",", ":"))
                    + ', mesh: "' + z + '"};\n')
        return len(z)


def mesh(shape, tol=0.15, ang=0.3):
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
