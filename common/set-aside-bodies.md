# Bodies we drew and set aside

These are kept for comparison. `common/cad/build_concepts.py console droid` and `common/cad/build_body.py`
still draw them, and the viewer still shows them.

## The first character bodies (drawn 2026-12-06)

`python common/cad/build_concepts.py` draws all three (add `--step` for STEP files). Each
writes its STLs and report to `common/cad/out/<shape>/` and a model to `common/cad/viewer/`; the
viewer switches between them (private artifact "Garage Buddy Bodies"). Same parts in
all three: Jetson, 4 x 32700 cells, 25GA370 motors, RPLIDAR C1, XVF3800 mics, 50 mm
speaker, Pico 2, cliff sensors. All three have 0 overlaps.

| | Console buddy | Dome droid |
|---|---|---|
| Look | One cream box from floor to top, leaning back 7 degrees, 7 in screen face, chunky buttons, wheels hidden (third draw, below) | Barrel body, turning dome head, one round screen eye |
| Size (L x W x H) | 206 x 236 x 356 mm | 251 x 240 x 353 mm |
| Mass, estimated | 2.79 kg | 2.92 kg |
| Braking before it tips | 0.62 g | 0.65 g |
| Sideways before it tips | 0.48 g | 0.51 g |
| Lidar scan height | 97 mm, through a slot | 97 mm, through a slot |
| Lidar view hidden | 12.0 degrees (4 posts) | 20.4 degrees (3 posts) |
| Extra moving parts | none | head motor, 120 mm bearing, ring gear |

The third sketch, a rover with a screen face on a pan-tilt neck, was redrawn on 2026-12-06 as the
tool rover (below); `build_concepts.py rover` now draws that.

A lidar near the floor sees shins, jack stands and floor jacks; one up on a deck misses
low things and needs the cliff and ToF sensors to cover them.

## The console buddy, third draw (set aside)

The owner picked the console and asked for it friendlier, pointing at a hand-held console
character figure as inspiration: playful, interactive, fun. A second draw (apricot body on a
dark base, servo arms, feet as bumpers) came out scary, so the owner asked for one cream
body, no dark bottom, and no arms or feet for now. We take the feel, not the look: own
colours, own button layout, no logo, since pictures of it may go on the site.

- **One cream body** from 20 mm off the floor to the top, 236 wide, soft corners seen from
  the front (34 mm at the top, 14 mm at the bottom so the wheels clear). It leans back
  7 degrees above the lidar window so the face looks up at a standing person.
- **Face:** a 7 in 1024 x 600 screen high on a lighter face plate, with a raised rim round it
  and the camera as a small forehead eye. Panel not picked yet: 165 x 107 x 14 mm is a GUESS.
- **Buttons that do things:** big red 30 mm arcade button stops the motors, green 24 mm
  starts listening, blue 24 mm sends it home, a printed cross pad nudges it or picks from the
  screen, two keys set the volume. The arcade buttons light up. The speaker sits behind a
  round grille in the middle. The real emergency stop stays on the top at the back.
- **Lidar window:** a 20 mm band all the way round at 90-110 mm, held by four slim corner
  posts with ribs aimed at the lidar (12 degrees hidden). Check the posts are stiff enough.
- **No front bumper for now** (the feet were the bumper): the lidar, cliff sensors and the
  stop button cover it. One could hide in the lower front later.
- Prints: upper body about 200 x 236 x 230 mm and lower body about 200 x 236 x 90 mm, both
  fit the X1C bed; only the dock tower and the wider dock wall don't.
- Balance: 0.62 g braking and 0.48 g sideways before it tips, so turns stay gentle.

## The first body (round, set aside)

The owner set this one aside on 2026-12-06: it reads too much like a robot vacuum.
Kept for comparison ("First draw" in the viewer).


The CAD is a script: `python common/cad/build_body.py`. It writes one STL per printed part
(`common/cad/out/stl/`, lay each flat in Bambu Studio), a STEP of the whole thing, a report
(`common/cad/out/report.json`) and a 3D viewer (`common/cad/viewer/index.html`, also published as
the private artifact, now "Garage Buddy Bodies").

What it is:
- **Round, 250 mm across**, so the base deck, shell and top cap each print in one piece
  on the X1C's 256 mm bed. Wheels on the centre line, inside the circle, so it spins in
  place without catching on anything, like a robot vacuum.
- **Height** 131 mm to the top cap, 187 mm to the top of the lidar. The lidar scans at
  176 mm; nothing else on the robot reaches that high.
- **Layers:** base deck (motors, battery low and forward, casters, the Pico and power
  boards on a tray at the back, cliff sensors), mid deck on four pillars (Jetson, a
  sealed speaker box that fires up through the top cap, eye and camera mounts), shell,
  top cap (mic holes, Jetson air intake, speaker grille, e-stop, power switch, DC jack),
  lidar on four posts 15 mm above the cap so the mics under it hear clearly.
- **Face:** two GC9A01 1.28 in round screens as eyes, the wide camera between them as a
  nose. The Pico drives the eyes, so they blink even while the Jetson boots.
- **Bumper:** orange ASA arc over the front 120 degrees, sliding back on two arms over the
  battery into two microswitches.
- **Drive:** 25GA370 gearmotors (smaller than the JGB37 first picked: two JGB37s don't
  fit end to end between 100 mm wheels in a 250 mm body), printed hubs, TPU tyres. A 1 in
  steel ball caster front and back; the back one sits 1.5 mm high as a tip stop.
- **26 mm** under the deck, 8 mm under the caster cups.
- **Nothing on the back of the shell:** the dock's curved wall wraps it, so the switches
  and jack live on the top cap.

What the model checks (report.json): every pair of parts for overlap (none), every
printed part against the bed (all fit), mass and balance. About 2.5 kg, 1.0 kg of it
printed; centre of mass 66 mm up and 12 mm ahead of the axle, so it rests on the wheels
and front caster and takes about 1.1 g of braking or 0.8 g sideways before tipping.
Top speed about 1.5 m/s with 280 rpm motors (ratio still to pick). Filament for robot
and dock: about 1.4 kg.

Still to check or draw:
- The Jetson's hole pattern (drawn as the old Nano's 86 x 58 mm; NVIDIA publishes none).
- Gearmotor gearbox and shaft lengths, which change with ratio.
- Mic positions on the XVF3800 board.
- Bumper return springs, wire routing, screw holes in the tray and camera mount.
- Print orientation and supports per part (the eye windows and vents are on a vertical
  wall, which prints fine; the dock tower is a plain plate).
