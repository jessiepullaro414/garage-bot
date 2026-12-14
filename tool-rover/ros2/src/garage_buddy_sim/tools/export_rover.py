"""Tool rover CAD -> simulator files (2026-12-12).

Builds the tool rover from common/cad/build_concepts.py and writes what the ROS 2 package needs, so the robot in
Gazebo and RViz is the robot we drew, not a stand-in:

  meshes/rover/<link>_<n>.stl       one STL per (moving link, colour), in that link's own frame, millimetres
  urdf/rover_generated.xacro        joint origins, masses, centres of mass, inertias and visuals of every link
  config/arm_poses.yaml             the arm poses from the CAD (folded, holding out, the tray targets), as joint angles
  models/rover_dock/                the dock (wall, rails, tag tower) as a static Gazebo model

The links: base_link (everything that does not move), wheel_left/right, turret (turns head and arm together),
head (tilts). The arm links are drawn as plain boxes in the URDF; this script gives them their CAD masses.

Run on Windows from anywhere (needs CadQuery):  python ros2/src/garage_buddy_sim/tools/export_rover.py
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
MECH = os.path.normpath(os.path.join(PKG, "..", "..", "..", "..", "common", "cad"))   # tool-rover/ros2/src/<pkg> -> common/cad
sys.path.insert(0, MECH)
sys.argv = sys.argv[:1]                     # build_concepts reads its own arguments at import

import cadquery as cq                       # noqa: E402
import build_concepts as bc                 # noqa: E402
from cad import DENS, FILL, bbox, volume    # noqa: E402

TOL, ATOL = 0.25, 0.3                       # coarser than the print STLs: enough for a simulator, fast to draw

# --- frames, in the CAD frame (mm, ground at z = 0, x forward), from the same constants the CAD uses ----------
LX, LY, _ = bc.R_BASE
Z0, B0, B1, ZD = bc.R_Z
WR, WW, WY, WZ = bc.R_WHEEL
TX, TR = bc.R_TURRET
DT = ZD + 3.0                               # tray floor top
T0 = DT + 8.0                               # turret floor: the pan joint
SX, SZ = bc.ARM_S
HD = 80.0                                   # head depth (build_rover: HD)
FRAMES = dict(
    base_link=(0.0, 0.0, 0.0),
    wheel_left=(0.0, WY, WZ),
    wheel_right=(0.0, -WY, WZ),
    turret=(TX, 0.0, T0),
    head=(TX, 0.0, bc.R_TILT),
)
LIDAR = (0.0, 0.0, 86.0 + bc.LIDAR_PLANE)   # shelf top + the C1's scan plane
CAMERAS = dict(left=(TX + HD / 2, 44.0, 334.0), right=(TX + HD / 2, -44.0, 334.0))

TURRET = {"turret", "mic_array", "neck", "yoke", "shoulder_pod", "shoulder_servo", "pan_motor", "pan_pinion"}
HEAD = ("head", "eye_", "camera_", "tilt_servo", "estop")
ARM = dict(arm_upper="upper_arm", arm_elbow_servo="upper_arm", arm_forearm="forearm", arm_claw="claw")


def link_of(name):
    if name.startswith("dock_"):
        return "dock"
    if name in ARM:
        return ARM[name]
    if name.startswith("reach_") or name == "lidar_window":   # a second picture of the arm; the window is IR-clear
        return None
    for side in ("left", "right"):
        if name in (f"wheel_hub_{side}", f"tyre_{side}"):
            return f"wheel_{side}"
    if name in TURRET:
        return "turret"
    if name.startswith(HEAD):
        return "head"
    return "base_link"


def mass_g(d):
    if d["kind"] == "print":
        return volume(d["shape"]) / 1000 * DENS[d["material"]] * FILL
    if d["mass"] is None:
        print(f"  no mass for bought part {d['name']}: counted as PETG", flush=True)
        return volume(d["shape"]) / 1000 * DENS["PETG"]
    return float(d["mass"])


def inertial(parts, origin):
    """Mass (kg), centre of mass and inertia (SI, about the COM, link axes) from each part as a solid box of its
    bounding box with the part's mass. Good enough for a simulator; the real robot gets weighed."""
    M = sum(p["g"] for p in parts) / 1000
    cs = [((b[0] + b[3]) / 2 - origin[0], (b[1] + b[4]) / 2 - origin[1], (b[2] + b[5]) / 2 - origin[2]) for b in (p["bb"] for p in parts)]
    com = [sum(p["g"] * c[k] for p, c in zip(parts, cs)) / 1000 / M for k in range(3)]
    I = [[0.0] * 3 for _ in range(3)]
    for p, c in zip(parts, cs):
        m = p["g"] / 1000
        b = p["bb"]
        a = [(b[3] - b[0]) / 1000, (b[4] - b[1]) / 1000, (b[5] - b[2]) / 1000]
        r = [(c[k] - com[k]) / 1000 for k in range(3)]
        own = [m * (a[1] ** 2 + a[2] ** 2) / 12, m * (a[0] ** 2 + a[2] ** 2) / 12, m * (a[0] ** 2 + a[1] ** 2) / 12]
        rr = sum(v * v for v in r)
        for i in range(3):
            for j in range(3):
                I[i][j] += (own[i] if i == j else 0.0) + m * ((rr if i == j else 0.0) - r[i] * r[j])
    return M, [v / 1000 for v in com], I


def hexcol(c):
    return "".join(f"{round(v * 255):02x}" for v in c)


def export_group(parts, origin, path):
    shapes = [cq.Shape.cast(p["shape"]).translate(cq.Vector(-origin[0], -origin[1], -origin[2])) for p in parts]
    cq.exporters.export(cq.Compound.makeCompound(shapes), path, tolerance=TOL, angularTolerance=ATOL)


def mm(v):
    return " ".join(f"{x / 1000:.4f}" for x in v)


def main():
    m, *_ = bc.build_rover()
    links = {}
    for d in m.parts:
        ln = link_of(d["name"])
        if ln is None:
            continue
        d["bb"], d["g"] = bbox(d["shape"]), mass_g(d)
        links.setdefault(ln, []).append(d)

    mesh_dir = os.path.join(PKG, "meshes", "rover")
    os.makedirs(mesh_dir, exist_ok=True)
    for f in os.listdir(mesh_dir):
        if f.endswith(".stl"):
            os.remove(os.path.join(mesh_dir, f))

    x = ['<?xml version="1.0"?>',
         "<!-- GENERATED by tools/export_rover.py from common/cad/build_concepts.py (build_rover). Do not edit: rerun the script. -->",
         '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">']
    for name, o in FRAMES.items():
        x.append(f'  <xacro:property name="cad_{name}_xyz" value="{mm(o)}"/>')
    x.append(f'  <xacro:property name="cad_lidar_xyz" value="{mm(LIDAR)}"/>')
    for side, c in CAMERAS.items():
        rel = [c[k] - FRAMES["head"][k] for k in range(3)]
        x.append(f'  <xacro:property name="cad_camera_{side}_xyz" value="{mm(rel)}"/>')
    x.append(f'  <xacro:property name="cad_shoulder_xyz" value="{mm((SX - TX, 0, SZ - T0))}"/>')
    x.append(f'  <xacro:property name="cad_tilt_xyz" value="{mm((0, 0, bc.R_TILT - T0))}"/>')
    for k, v in (("wheel_radius", WR), ("wheel_width", WW), ("wheel_separation", 2 * WY), ("arm_l1", bc.ARM_L1),
                 ("arm_l2", bc.ARM_L2), ("arm_grip", bc.ARM_GRIP), ("base_length", LX), ("base_width", LY),
                 ("base_bottom", Z0), ("deck_top", DT), ("turret_radius", TR), ("turret_height", 62.0 - 8.0)):
        x.append(f'  <xacro:property name="cad_{k}" value="{v / 1000:.4f}"/>')
    x.append(f'  <xacro:property name="cad_tilt_down" value="{math.radians(bc.R_TILT_DOWN):.4f}"/>')
    x.append(f'  <xacro:property name="cad_tilt_up" value="{math.radians(bc.R_TILT_UP):.4f}"/>')

    poses = [("folded", bc.ARM_FOLDED), ("holding_out", bc.ARM_REACH)] + \
            [(t[0].replace(" ", "_"), bc.arm_ik(*t[1:])) for t in bc.ARM_TARGETS]
    for nm, (a1, a2) in poses:
        x.append(f'  <xacro:property name="cad_pose_{nm}_shoulder" value="{math.radians(a1):.4f}"/>')
        x.append(f'  <xacro:property name="cad_pose_{nm}_elbow" value="{math.radians(a2 - a1):.4f}"/>')

    dock = links.pop("dock")
    report = []
    for ln, parts in links.items():
        if ln in ARM.values():
            g = sum(p["g"] for p in parts)
            x.append(f'  <xacro:property name="cad_{ln}_mass" value="{g / 1000:.4f}"/>')
            report.append((ln, g, len(parts), 0))
            continue
        o = FRAMES[ln]
        M, com, I = inertial(parts, o)
        x.append(f'  <xacro:macro name="cad_{ln}_body">')
        x.append(f'    <inertial><origin xyz="{com[0]:.4f} {com[1]:.4f} {com[2]:.4f}"/><mass value="{M:.4f}"/>'
                 f'<inertia ixx="{I[0][0]:.6f}" ixy="{I[0][1]:.6f}" ixz="{I[0][2]:.6f}" iyy="{I[1][1]:.6f}" iyz="{I[1][2]:.6f}" izz="{I[2][2]:.6f}"/></inertial>')
        bycol = {}
        for p in parts:
            bycol.setdefault(hexcol(p["color"]), []).append(p)
        for n, (col, ps) in enumerate(sorted(bycol.items())):
            fn = f"{ln}_{n}.stl"
            export_group(ps, o, os.path.join(mesh_dir, fn))
            r, g_, b = (int(col[i:i + 2], 16) / 255 for i in (0, 2, 4))
            x.append(f'    <visual name="{ln}_{n}"><geometry><mesh filename="package://garage_buddy_sim/meshes/rover/{fn}" scale="0.001 0.001 0.001"/></geometry>'
                     f'<material name="gb_{col}"><color rgba="{r:.3f} {g_:.3f} {b:.3f} 1"/></material></visual>')
        x.append("  </xacro:macro>")
        report.append((ln, M * 1000, len(parts), len(bycol)))
    x.append("</robot>")
    with open(os.path.join(PKG, "urdf", "rover_generated.xacro"), "w", newline="\n") as f:
        f.write("\n".join(x) + "\n")

    # --- arm poses: the CAD's named poses as joint angles (shoulder from +X, elbow relative to the upper arm) ----
    y = ["# GENERATED by tools/export_rover.py from common/cad/build_concepts.py (ARM_FOLDED, ARM_REACH, ARM_TARGETS + arm_ik).",
         "# Radians. shoulder: upper arm from straight forward, up is positive. elbow: forearm relative to the upper arm."]
    for nm, (a1, a2) in poses:
        y.append(f"{nm}: {{shoulder: {math.radians(a1):.4f}, elbow: {math.radians(a2 - a1):.4f}}}")
    os.makedirs(os.path.join(PKG, "config"), exist_ok=True)
    with open(os.path.join(PKG, "config", "arm_poses.yaml"), "w", newline="\n") as f:
        f.write("\n".join(y) + "\n")

    # --- dock: a static model whose frame is where the robot stands when it is home --------------------------
    dd = os.path.join(PKG, "models", "rover_dock")
    os.makedirs(os.path.join(dd, "meshes"), exist_ok=True)
    vis = []
    for p in dock:
        p["bb"] = bbox(p["shape"])
        fn = f"{p['name']}.stl"
        export_group([p], (0, 0, 0), os.path.join(dd, "meshes", fn))
        r, g_, b = p["color"]
        uri = f"model://rover_dock/meshes/{fn}"
        vis.append(f'      <visual name="{p["name"]}"><geometry><mesh><uri>{uri}</uri><scale>0.001 0.001 0.001</scale></mesh></geometry>'
                   f'<material><ambient>{r:.3f} {g_:.3f} {b:.3f} 1</ambient><diffuse>{r:.3f} {g_:.3f} {b:.3f} 1</diffuse></material></visual>')
        vis.append(f'      <collision name="{p["name"]}"><geometry><mesh><uri>{uri}</uri><scale>0.001 0.001 0.001</scale></mesh></geometry></collision>')
    with open(os.path.join(dd, "model.sdf"), "w", newline="\n") as f:
        f.write('<?xml version="1.0"?>\n<!-- GENERATED by tools/export_rover.py. The model frame is where the rover stands when docked. -->\n'
                '<sdf version="1.9">\n  <model name="rover_dock">\n    <static>true</static>\n    <link name="dock">\n'
                + "\n".join(vis) + "\n    </link>\n  </model>\n</sdf>\n")
    with open(os.path.join(dd, "model.config"), "w", newline="\n") as f:
        f.write('<?xml version="1.0"?>\n<model>\n  <name>rover_dock</name>\n  <version>1.0</version>\n  <sdf version="1.9">model.sdf</sdf>\n'
                '  <description>Tool rover dock: wall, rails outside the wheels, AprilTag tower (generated from the CAD)</description>\n</model>\n')

    for ln, g, n, c in report:
        print(f"  {ln:12s} {g:7.0f} g  {n:3d} parts  {c} meshes", flush=True)
    print(f"  total {sum(r[1] for r in report):.0f} g; arm poses: {', '.join(p[0] for p in poses)}")


if __name__ == "__main__":
    main()
