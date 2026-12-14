# Tool rover in ROS 2

Started 2026-12-12. The **tool rover** (common/cad/build_concepts.py key `rover`) as a simulated robot: ROS 2 Jazzy +
Gazebo Harmonic, in a WSL distro of its own (`ros2-jazzy`, Ubuntu 24.04, user `ros`, stored in
`C:\Users\root\WSL\ros2-jazzy`). The MoE engine's `Ubuntu-24.04` is untouched.

## What is in it

`src/garage_buddy_sim/`

| Path | What | Made by |
|---|---|---|
| `meshes/rover/` | the rover's parts, one STL per moving link and colour | `tools/export_rover.py` |
| `urdf/rover_generated.xacro` | joint places, masses, centres of mass, inertias, visuals from the CAD | `tools/export_rover.py` |
| `config/arm_poses.yaml` | the CAD's arm poses (folded, holding out, tray back/middle/front, show the eyes, hand out low) | `tools/export_rover.py` |
| `models/rover_dock/` | the dock as a static Gazebo model | `tools/export_rover.py` |
| `worlds/garage.sdf` | a stand-in two-bay garage (NOT the real one: typical sizes until measured) | `tools/make_garage_world.py` |
| `urdf/tool_rover.urdf.xacro` | joints, collision shapes, lidar, two eye cameras, Gazebo plugins | by hand |
| `launch/sim.launch.py` | Gazebo + spawn on the dock + robot_state_publisher + bridge + RViz (+ SLAM) | by hand |
| `scripts/rover_pose` | arm poses, head tilt, turret turn, a demo routine | by hand |
| `scripts/rover_tour` | drives a fixed 12 m tour on /odom so SLAM maps the garage; `--snap DIR` saves the map and a left-eye frame | by hand |

After changing the CAD, rerun the exporter (Windows Python with CadQuery), then rebuild:

```powershell
python ros2\src\garage_buddy_sim\tools\export_rover.py
```

## The robot in the sim

- Diff drive on the two 110 mm wheels (`/cmd_vel`, `/odom`), casters as frictionless balls, rear one 1.5 mm up (tip stop).
  Speed capped at 1.0 m/s; the CAD's 1.61 m/s rests on a GUESSED 280 rpm motor.
- RPLIDAR C1 inside the base at 116 mm, 500 samples, 10 Hz, 0.05-12 m (`/scan`). It scans out through the band's
  slot, so the four corner posts show up 133 mm out, as on the real robot. SLAM skips anything closer than 160 mm.
- Two Camera Module 3 Wide eyes, 640 x 360 at 15 Hz (`/camera/left/image`, `/camera/right/image`); `cameras:=false` to save GPU.
- Servos as position controllers: `/turret/cmd`, `/head_tilt/cmd`, `/shoulder/cmd`, `/elbow/cmd` (radians, std_msgs/Float64).
- The arm is plain boxes with the CAD's masses; the claw does not open yet.
- Wheels collide as spheres, not cylinders: with cylinders, Gazebo's DART engine let them slip 4.5 m over the 12 m
  tour and SLAM drew a ghost garage turned 15 degrees. With spheres: 0.3 m and 13 degrees off, real-robot odometry drift,
  which SLAM corrects (docs/first_map_2026-12-12.png).
- Gazebo's diff drive keeps the last /cmd_vel until a new one comes: send a stop (teleop `k`). The real rover's Pico
  watchdog should stop on silence.
- base_link is the root (on the floor under the axle); there is no base_footprint, because Gazebo's converter drops
  surface settings on merged links (the casters lost their zero friction).

## First run, 2026-12-12

- Lidar: the four band posts show as 5 rays each at +-34 and +-145 degrees (CAD: 3.8 degrees each), and on the dock the
  tag tower fills 157-180 degrees at 0.13 m. Both are inside SLAM's 0.16 m cut.
- The arm reaches the CAD's tray targets: `rover_pose tray_middle` puts the grip at x 65, z 172 mm, as `ARM_TARGETS` says.
- The left eye (102 degrees wide) sees the folded arm at the edge of its view (docs/left_eye_2026-12-12.png).
- The stand-in car shows to the lidar as four tyres only; its sill (250 mm) is above the scan plane but below the
  rover's 384 mm head, so the lidar alone would let the rover drive into it. Same for the bench shelf and the tool
  chest body. The cliff ToF sensors look down, not forward: the rover needs a forward depth sensor or the stereo eyes.

## Run it

Build (from Windows):

```powershell
wsl -d ros2-jazzy -- bash /mnt/c/Users/root/Project/garage-bot/tool-rover/ros2/build.sh
```

Then in a `wsl -d ros2-jazzy` shell:

```bash
ros2 launch garage_buddy_sim sim.launch.py slam:=true     # Gazebo + RViz, maps as you drive
ros2 run teleop_twist_keyboard teleop_twist_keyboard       # second shell: drive with i j k l
ros2 run garage_buddy_sim rover_pose demo                  # third shell: head and arm routine
ros2 run garage_buddy_sim rover_tour                       # or let it drive itself round and map
```

Or start it from Windows with `wsl -d ros2-jazzy -- bash /mnt/c/Users/root/Project/garage-bot/tool-rover/ros2/run_sim.sh`
(any `name:=value` after it goes to the launch file).

Known: RViz logs one shader error (`indexed_8bit_image.vert`) under WSLg; harmless, the map still draws (seen on screen 2026-12-13).
