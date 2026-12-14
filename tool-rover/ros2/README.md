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
| `worlds/garage.sdf` | the owner's garage, 22 x 22 ft, both cars and what stands round the walls (see below) | `tools/make_garage_world.py` |
| `worlds/garage_home.json`, `worlds/garage_tour.json` | the rover's dock pose and the tour's aisle waypoints, for the launch file and `rover_tour` | `tools/make_garage_world.py` |
| `urdf/tool_rover.urdf.xacro` | joints, collision shapes, lidar, two eye cameras, Gazebo plugins | by hand |
| `launch/sim.launch.py` | Gazebo + spawn on the dock + robot_state_publisher + bridge + RViz (+ SLAM) | by hand |
| `scripts/rover_pose` | arm poses, head tilt, turret turn, a demo routine | by hand |
| `scripts/rover_tour` | drives the aisles of the garage on the sim's true pose so SLAM maps it; `--snap DIR` saves the map and a left-eye frame | by hand |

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

## First run, 2026-12-12 (in the old stand-in garage)

- Lidar: the four band posts show as 5 rays each at +-34 and +-145 degrees (CAD: 3.8 degrees each), and on the dock the
  tag tower fills 157-180 degrees at 0.13 m. Both are inside SLAM's 0.16 m cut.
- The arm reaches the CAD's tray targets: `rover_pose tray_middle` puts the grip at x 65, z 172 mm, as `ARM_TARGETS` says.
- The left eye (102 degrees wide) sees the folded arm at the edge of its view (docs/left_eye_2026-12-12.png).
- The stand-in car shows to the lidar as four tyres only; its sill (250 mm) is above the scan plane but below the
  rover's 384 mm head, so the lidar alone would let the rover drive into it. Same for the bench shelf and the tool
  chest body. The cliff ToF sensors look down, not forward: the rover needs a forward depth sensor or the stereo eyes.

## The garage (2026-12-14)

The world is the owner's garage, from their measurements, four corner photos and their layout sketch (not to scale).
`tools/make_garage_world.py` holds the layout as a table in inches, each item marked OWNER (measured or drawn by the
owner) or GUESS, and draws a plan of it (`docs/garage_plan.png`). Change a number there and rerun it; it checks the
tour against the layout and the layout against itself.

- 22 x 22 ft. North wall: tool chest (14 in off the west wall), sand blaster, leather chair, Levrack-style shelves to
  the east corner. East wall: metal shelves, the blue table, the engine hoist by the shelves. South wall: the garage
  door behind the Mustang, the fridge behind the Alfa, the side door by the east corner.
- The 1966 Mustang (16 x 6 ft, 10 in under it, its tail 16 in from the garage door) and the Alfa GTV (12 x 5 ft,
  13 in under it), both nose north. The SLAM map in docs/ is from before the Mustang moved back 20 in.
- From the owner since: the Levrack shelves' lowest shelf is 2-3 in off the floor, the tool chest's body about 5 in.
- GUESSES to check: where exactly the cars stand (read off the sketch), the blaster's and chair's widths, the
  Levrack posts' spacing and upper shelf heights, the doors' widths.
- The dock: on the south wall between the fridge and the side door, facing north up the aisle east of the Alfa (the
  owner is fine with it there). It needs an outlet.

`rover_tour` drives the aisles (between the cars, west of the Mustang, east of the Alfa up to the hoist) steering on
`/ground_truth`, the sim's true pose, which only the sim has; SLAM still works from `/odom` and `/scan` alone. Wheel
odometry drifted 0.02 m and 0.5 degrees over the tour. `tools/map_overlay.py DIR` draws the map over the plan.

What the lidar found, scanning at 116 mm (`docs/garage_map_2026-12-14.png`):
- **The cars are four tyres each.** Everything between the tyres maps as free floor, but the rover's head is 384 mm
  up and the Mustang's body 254 mm, the Alfa's 330 mm. A planner on this map would drive the rover under a car and
  into its sill.
- **The Levrack shelves are a row of posts at the wall.** Their lowest shelf (2-3 in up, its top about 90 mm) is
  under the scan and the shelves above are over it, so the lidar sees nothing in front; the rover's base, 25 mm off
  the floor, would hit the bottom shelf's edge.
- **The table, the sand blaster and the tool chest are only their legs or casters.** The chest's body, 5 in up
  (127 mm), clears the scan by only 11 mm: a real lidar's beam may catch it or not, so don't count on either.
- **The metal shelves show their bottom shelf's front edge**, because that shelf (5 in, a GUESS) sits right at the
  scan height.
- **The hoist is only its mast**: its legs (about 3 in) are under the scan and the rover's 25 mm ground clearance
  can't climb them.
- The chair, the fridge and the walls map solid.

So the lidar alone is not enough in this garage. Next: put the parked cars and the shelves in as keep-out areas
(Nav2 keepout filter), and add a forward-looking depth source (the stereo eyes or a small depth camera) as a 3D
obstacle layer.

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
ros2 run garage_buddy_sim rover_tour                       # or let it drive the aisles itself and map
```

Or start it from Windows with `wsl -d ros2-jazzy -- bash /mnt/c/Users/root/Project/garage-bot/tool-rover/ros2/run_sim.sh`
(any `name:=value` after it goes to the launch file).

Graphics: under WSL the launch file sets `GALLIUM_DRIVER=d3d12` and `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA`, so
Gazebo and RViz draw on the RTX card. Without it Mesa drew on the CPU (llvmpipe): 8 cores full, the sim at 0.6x real
time, RViz frozen (2026-12-14). Unnamed, D3D12 picks the Intel iGPU. Set either variable yourself to override.

Known: RViz logs one shader error (`indexed_8bit_image.vert`) under WSLg; harmless, the map still draws (seen on screen 2026-12-13).
