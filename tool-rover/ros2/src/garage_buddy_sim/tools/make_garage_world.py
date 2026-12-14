"""Writes worlds/garage.sdf: a stand-in two-bay garage for the tool rover (2026-12-12).

NOT the owner's garage: sizes are typical (6.6 x 6.0 m inside, 2.4 m walls) until it is measured. What is in it
is chosen to test the rover, especially things its lidar (scan plane 116 mm up) sees badly:
  - a car in the left bay: the lidar sees only the four tyres; the body (250 mm up) is above the scan but below
    the rover's 384 mm head, so the rover could drive into the sill
  - a workbench on legs, a rolling tool chest on casters, jack stands, a floor jack, a shop vac
  - the rover's dock against the back wall of the right bay (generated from the CAD by export_rover.py)
Run:  python ros2/src/garage_buddy_sim/tools/make_garage_world.py
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "worlds", "garage.sdf")

L, W, H, T = 6.6, 6.0, 2.4, 0.12          # inside length (x), width (y), wall height, wall thickness
DOCK = (0.9, W / 2 - 0.205, -math.pi / 2)  # rover pose when home: its back to the back wall, facing into the room

CONCRETE = (0.62, 0.62, 0.60)
WALL = (0.85, 0.84, 0.80)
STEEL = (0.35, 0.36, 0.38)
RED = (0.65, 0.10, 0.08)
WOOD = (0.55, 0.40, 0.25)
TYRE = (0.06, 0.06, 0.06)
PAINT = (0.15, 0.30, 0.45)
YELLOW = (0.90, 0.70, 0.10)


def mat(c):
    return (f"<material><ambient>{c[0]} {c[1]} {c[2]} 1</ambient><diffuse>{c[0]} {c[1]} {c[2]} 1</diffuse>"
            f"<specular>0.1 0.1 0.1 1</specular></material>")


def geom(kind, size):
    if kind == "box":
        return f"<box><size>{size[0]} {size[1]} {size[2]}</size></box>"
    if kind == "cyl":
        return f"<cylinder><radius>{size[0]}</radius><length>{size[1]}</length></cylinder>"
    raise ValueError(kind)


def shape(name, kind, size, pose, color):
    p = " ".join(f"{v:.4f}" for v in pose)
    g = geom(kind, size)
    return (f'      <visual name="{name}_v"><pose>{p}</pose><geometry>{g}</geometry>{mat(color)}</visual>\n'
            f'      <collision name="{name}_c"><pose>{p}</pose><geometry>{g}</geometry></collision>\n')


def model(name, pose, shapes):
    p = " ".join(f"{v:.4f}" for v in pose)
    return f'    <model name="{name}"><static>true</static><pose>{p}</pose>\n      <link name="link">\n{"".join(shapes)}      </link>\n    </model>\n'


def main():
    m = []
    # floor and walls (the garage door is a closed wall at +x)
    m.append(model("floor", (0, 0, 0, 0, 0, 0), [shape("slab", "box", (L + 2 * T, W + 2 * T, 0.1), (0, 0, -0.05, 0, 0, 0), CONCRETE)]))
    walls = [shape("back", "box", (T, W + 2 * T, H), (-L / 2 - T / 2, 0, H / 2, 0, 0, 0), WALL),
             shape("door", "box", (T, W + 2 * T, H), (L / 2 + T / 2, 0, H / 2, 0, 0, 0), (0.92, 0.92, 0.90)),
             shape("left", "box", (L, T, H), (0, -W / 2 - T / 2, H / 2, 0, 0, 0), WALL),
             shape("right", "box", (L, T, H), (0, W / 2 + T / 2, H / 2, 0, 0, 0), WALL)]
    m.append(model("walls", (0, 0, 0, 0, 0, 0), walls))

    # car in the left bay, nose to the door: tyres 660 mm, sills 250 mm up
    cx, cy = 0.3, -1.45
    car = [shape("body", "box", (4.5, 1.72, 0.55), (0, 0, 0.525, 0, 0, 0), PAINT),
           shape("cabin", "box", (2.2, 1.45, 0.45), (-0.3, 0, 1.025, 0, 0, 0), PAINT)]
    for k, (x, y) in enumerate(((1.37, 0.72), (1.37, -0.72), (-1.37, 0.72), (-1.37, -0.72))):
        car.append(shape(f"tyre{k}", "cyl", (0.33, 0.19), (x, y, 0.33, math.pi / 2, 0, 0), TYRE))
    m.append(model("car", (cx, cy, 0, 0, 0, 0), car))

    # workbench along the back wall of the right bay: 2.0 x 0.6 m top at 0.9 m, four legs, a shelf 200 mm up
    bench = [shape("top", "box", (0.6, 2.0, 0.04), (0, 0, 0.88, 0, 0, 0), WOOD),
             shape("shelf", "box", (0.55, 1.9, 0.02), (0, 0, 0.20, 0, 0, 0), WOOD)]
    for k, (x, y) in enumerate(((0.26, 0.96), (0.26, -0.96), (-0.26, 0.96), (-0.26, -0.96))):
        bench.append(shape(f"leg{k}", "box", (0.05, 0.05, 0.86), (x, y, 0.43, 0, 0, 0), STEEL))
    m.append(model("workbench", (-L / 2 + 0.32, 1.6, 0, 0, 0, 0), bench))

    # rolling tool chest: body 100 mm up on four casters
    chest = [shape("body", "box", (0.46, 0.70, 0.90), (0, 0, 0.55, 0, 0, 0), RED)]
    for k, (x, y) in enumerate(((0.18, 0.30), (0.18, -0.30), (-0.18, 0.30), (-0.18, -0.30))):
        chest.append(shape(f"caster{k}", "cyl", (0.04, 0.10), (x, y, 0.05, 0, 0, 0), STEEL))
    m.append(model("tool_chest", (-L / 2 + 0.35, -0.1, 0, 0, 0, 0.0), chest))

    # jack stands beside the car, a floor jack, a shop vac
    for k, (x, y) in enumerate(((1.8, -0.35), (-1.2, -0.35))):
        m.append(model(f"jack_stand_{k}", (x, y, 0, 0, 0, 0),
                       [shape("foot", "cyl", (0.12, 0.04), (0, 0, 0.02, 0, 0, 0), RED),
                        shape("post", "cyl", (0.03, 0.42), (0, 0, 0.25, 0, 0, 0), RED)]))
    m.append(model("floor_jack", (2.2, 0.6, 0, 0, 0, 0.4),
                   [shape("body", "box", (0.9, 0.34, 0.14), (0, 0, 0.09, 0, 0, 0), RED),
                    shape("handle", "box", (0.9, 0.03, 0.03), (-0.85, 0, 0.35, 0, -0.55, 0), STEEL)]))
    m.append(model("shop_vac", (-1.9, 2.6, 0, 0, 0, 0), [shape("drum", "cyl", (0.2, 0.5), (0, 0, 0.27, 0, 0, 0), YELLOW)]))

    dx, dy, dyaw = DOCK
    sdf = f"""<?xml version="1.0"?>
<!-- GENERATED by tools/make_garage_world.py. A stand-in garage, not the owner's: sizes are typical until measured. -->
<sdf version="1.9">
  <world name="garage">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene><ambient>0.5 0.5 0.5 1</ambient><background>0.7 0.7 0.7 1</background><grid>false</grid></scene>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.3 0.2 -0.9</direction></light>
    <light type="point" name="shop_light_1"><pose>-1.5 1.5 2.3 0 0 0</pose><diffuse>0.6 0.6 0.55 1</diffuse>
      <attenuation><range>8</range><constant>0.5</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation></light>
    <light type="point" name="shop_light_2"><pose>1.5 -1.5 2.3 0 0 0</pose><diffuse>0.6 0.6 0.55 1</diffuse>
      <attenuation><range>8</range><constant>0.5</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation></light>
{"".join(m)}    <include><uri>model://rover_dock</uri><name>rover_dock</name><pose>{dx} {dy} 0 0 0 {dyaw:.5f}</pose></include>
  </world>
</sdf>
"""
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w", newline="\n") as f:
        f.write(sdf)
    print(f"wrote {OUT}; rover home pose x={dx} y={dy:.3f} yaw={dyaw:.4f}")


if __name__ == "__main__":
    main()
