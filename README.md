# Garage Bot

A family of small 3D-printed garage robots that are characters, not appliances. Each one has its own
job, and they share the same insides where they can.

| Droid | Job | Folder |
|---|---|---|
| Shop droid | Work light, parts tray, info screen; the one that talks | [shop-droid/](shop-droid/) |
| Tread friend | Shop cameraman and air watch, on tank tracks | [tread-friend/](tread-friend/) |
| Tool rover | Finds tools in its own tray and hands them to you | [tool-rover/](tool-rover/) |

## How the repo is laid out

- **One folder per droid**, and inside it **one folder per part** of that droid: head, drive, brain,
  power, sensors, dock and so on. Each part folder's README lists what is printed and what is bought
  for it, made from the CAD.
- **[common/](common/)** holds what the droids share: the CAD scripts that draw all of them, the 3D
  viewer, and the bodies that were drawn and set aside.
- **[tool-rover/ros2/](tool-rover/ros2/)** is the tool rover in ROS 2 (Jazzy): its ROS 2 package, simulated in Gazebo with SLAM.

```
python common/cad/build_concepts.py [shop tread rover]   # draw, check and export the droids
python common/cad/part_folders.py                        # refresh the parts lists in the part folders
```

Status (2026-12-14): drawn and checked in CAD (0 overlaps for all three), the tool rover simulated in
ROS 2. A Pixel 6 is on order to try as a brain. Nothing else bought, nothing printed.

Owner's choices so far:
- Keep the cost kind of low.
- 3D-printed body, on the owner's Bambu Lab X1C (256 x 256 x 256 mm build volume).
- A brain stronger than a Pi: a Jetson or similar.
- Battery inside the robot, and a dock it drives back to on its own.
- The garage has Wi-Fi.
- It should look like a character, a little console friend or a droid, not a robot
  vacuum. Our own design, not a copy of any film or show character.
- The AI runs on the robot first; the Linux LLM laptop is only an optional bigger brain.
- Size is not tied to the printer: big parts can be split and joined.

## What it should do

- Follow one person (you) around the garage at a set distance, and stop when you stop.
- Hear you from across the garage, turn toward your voice, and talk back.
- Run the conversation on the robot itself, using the Linux LLM laptop over Wi-Fi only
  as an optional bigger brain.
- Know the garage: build a map, avoid cars, tools, cords and jack stands, and never
  drive off an edge.
- Go back to the dock when told, when idle, or when the battery runs low, and charge.

## The plan in one picture

```
   [mic array] [speaker] [camera]   [2D lidar on top]
          \        |        /          /
           +--- brain: Jetson Orin Nano 8GB ----+    voice, AI, vision, maps
                        | USB serial
           +--- base MCU: Pi Pico 2 ------------+    motors, encoders, bumpers,
                        |                             cliff sensors, watchdog, battery
   [2 gearmotors + encoders] [caster] [4S LiFePO4 pack] [charger] [rear charge plates]
                                                                        ||
                                                            [dock: spring contacts,
                                                             AprilTag, power supply]
```

The base MCU owns safety. If the brain crashes or stops talking to it for a fraction of
a second, the motors stop. Bumpers and cliff sensors stop the wheels in the MCU, not in
Linux.

## The brain (shared plan, written for the shop droid)

### Pick: Jetson Orin Nano Super 8GB developer kit

It runs speech, a 3-4B language model, person detection and ROS 2 at the same time on
its GPU, at 7-25 W. NVIDIA's own numbers in Super mode (INT4, MLC): Llama 3.2 3B about
43 tokens a second, Qwen 2.5 7B about 22, Llama 3.1 8B about 19. That is
fast enough to talk naturally. Its 8 GB is shared by everything, so plan on a 3-4B model
onboard and keep the 7-8B ones for when nothing else is running.

### What it costs now (checked 2026-12-06)

- NVIDIA raised Jetson prices in July 2026 because of memory costs. The Orin Nano Super
  kit went from $249 to **$399 list**. Some shops still show $249 but on backorder.
- Used kits have mostly sold for about **$300-400**, with outliers from $200 to $620.
  Under $350 used is a good buy.

### Buying used: what to look for

- **Good:** "Jetson Orin Nano Super Developer Kit", or the older "Jetson Orin Nano
  Developer Kit" without "Super". Same 8GB hardware; the older one gets Super speed from
  the JetPack 6.2 update.
- **Make sure the module is in it.** Some listings are the carrier board only.
- **Avoid:** the 2019 "Jetson Nano" (2GB or 4GB, cheap, too weak, stuck on old
  software), the Orin Nano 4GB, and Xavier NX / TX2 (older software).
- Ask the seller for a photo of it booted, or of the module label.

eBay was not searched by tool; its user agreement bans robots. The owner checks listings.

### Other options looked at

| Option | Verdict |
|---|---|
| Pi 5 + AI HAT+ 2 (Hailo-10H, 40 TOPS, 8 GB) | No. Reviewers measured about 6.5 tokens/s, and one found the Pi's own CPU faster for language models. Good for vision, not for talking. |
| Used AMD mini PC (Ryzen 7 7840HS / 8845HS, Radeon 780M) | Backup if no Jetson turns up. More RAM and easy x86 software, roughly 8-12 tokens/s on an 8B model (estimate, not measured), but 35-65 W, bigger, and no CUDA for vision. Needs a bigger battery. |
| Jetson Orin NX 16GB | Twice the memory, but the module alone is $999 now (1000-unit price). Too much. |
| Jetson Thor (T4000, T2000/T3000) | Far too expensive for this (T4000 module $2,999). |
| Board out of an ARM laptop (Snapdragon X) | No. Linux on these is not ready: the GPU falls back to software drawing, language models run on the CPU only (about 23 tokens/s for an 8B model, measured on Windows), and the board wants 20 V USB-C power plus the laptop's own cooling, lid sensor and power button. |
| Mac mini M1 or M2 board, running Asahi Linux | The only real alternative. One internal 12 V feed, about 7 W idle and 39 W flat out (M1), llama.cpp runs on its GPU through Vulkan. Against it: no camera ports, no CUDA for vision, and ROS 2 is not fully supported on Fedora. Worth it only if a Jetson can't be found. |

A research note (not checked) says a second-generation Orin Nano with about twice the
memory speed may come in the first half of 2027. If true, the robot's mounts should take
either; the dev kit's outline is the thing to keep.

### Software on the Jetson

JetPack 6.2 is Ubuntu 22.04, so ROS 2 Humble runs natively (supported to May 2027).
Jazzy needs Ubuntu 24.04: run it in a container, or check first whether a newer JetPack
for Orin has moved to 24.04.

## Battery and charging

- **Pack:** 4S LiFePO4, 12.8 V, 6-10 Ah (77-128 Wh), with its own BMS. 4 x 32700 cells
  (6 Ah each) make a compact 6 Ah pack. LiFePO4, not LiPo: it lives near fuel and
  solvents and gets bumped.
- **Jetson power:** the dev kit's DC jack takes about 9-20 V (forum posts differ on the
  low end; check the carrier board spec). A LiFePO4 pack sags to about 10 V when empty,
  too close, so the Jetson gets a buck-boost regulator at a fixed 12 V. Motors run from
  the pack.
- **Run time guess:** Jetson 15-25 W, sensors and audio about 5 W, driving about 10 W
  on average. About 2 hours on 6 Ah, about 3.5 hours on 10 Ah. With a dock, 6 Ah is
  probably enough. To be measured.
- **Charger on the robot:** a LiFePO4 charger board inside the robot, fed from the dock,
  so the robot can stay on and listen while it charges, like a vacuum. The base MCU
  measures charge current and tells ROS when it is charging.

## The dock

Like a robot vacuum's:
- Two spring contacts on the dock touch two metal plates on the robot's back.
- **The contacts are dead until the robot is there.** A garage has loose wrenches and
  sockets; a live pair of contacts on the floor is a short waiting to happen. The dock
  switches power on only when it sees the robot (a magnet in the robot and a hall
  sensor in the dock, plus a check that the load looks right), and off when it leaves.
- Power from a 19-20 V laptop-style supply inside or behind the dock.
- An 80 mm AprilTag on a tower above the dock wall. The robot drives up facing it (the
  camera is at the front), lines up, turns round and backs in; the curved wall centres
  it. The dock's place on the map gets it close first.
- Nav2's docking server (opennav_docking, in Jazzy) does this: drive to a staging point
  in front of the dock, find the tag, back in slowly, confirm charging.
- Printed on the X1C, weighted or screwed down so the robot can't push it away.


### Brains looked at since (2026-12-07 to 12-14)

- **Pi 5 16GB:** more memory but no faster at talking than the 8GB; memory speed (about 17 GB/s)
  limits a language model, not size. The 8GB is enough for the tread friend and the tool rover.
- **Orange Pi Zero 3W (Allwinner A733):** small, two camera ports, probably a video encoder, but
  Pi-class memory speed and a vendor kernel. Possible for the tread friend; not a talker.
- **RK3588 boards** (Orange Pi 5 Max, Radxa Rock 5C): double the Pi's memory speed, a video encoder,
  a 6 TOPS AI chip that runs small chat models, a big community. The suggested pick for the tread
  friend and the tool rover; not decided.
- **Radxa Dragon Q6A (Qualcomm QCS6490):** three camera ports, 12 TOPS; newer software, ROS 2 untried.
- **Orange Pi 6 Plus (CIX P1):** Jetson-like memory speed and up to 64 GB, but 15-16 W idle.
- **An Android phone:** strong chip, camera, mics, speaker, screen and battery in one, very little
  power. Awkward: one camera cluster (no spread-out eyes), no pins (a Pico drives the motors), a
  battery that swells if kept full, heat in a closed shell. Real Linux (postmarketOS) mostly runs on
  older phones and rarely the camera; Linux on top of Android (a chroot or Droidian) keeps the
  camera. **A Pixel 6 is on order (2026-12-14)** to try as the shop droid's brain and chest screen.

## Parts, first guess

Prices are rough; check on the day.

| Job | Part | Rough cost |
|---|---|---|
| Brain | Jetson Orin Nano Super 8GB dev kit (used or new) + NVMe SSD | $300-400 + $30 |
| Lidar | LDRobot LD19 or Slamtec RPLIDAR C1 (C1 has the official ROS 2 driver) | $70-90 |
| Camera | Wide-angle CSI or USB camera | $15-35 |
| Bump | 2 microswitches behind a printed ASA bumper | $2 |
| Microphones | ReSpeaker XVF3800 4-mic array (echo cancelling, voice direction) | about $55 |
| Speaker | 50 mm driver + small class-D amp, in a printed sealed box | about $10 |
| Eyes | 2 x GC9A01 1.28 in round screens | about $10 |
| Cliff sensors | 4 x VL53L1X (3 front, 1 rear) | about $20 |
| Motors | 2 x 25GA370 (JGA25-370) 12 V gearmotors with hall encoders, printed hubs, 100 mm wheels | about $30 |
| Casters | 2 x 1 in steel balls in printed cups | $5 |
| Motor driver | Dual H-bridge (TB6612FNG or 2 x DRV8871) | $5-10 |
| Base MCU | Raspberry Pi Pico 2 | $5 |
| Battery | 4S LiFePO4 6-10 Ah with BMS | $50-80 |
| Power | 12 V buck-boost for the Jetson, fuse, power switch, e-stop button | about $25 |
| Charging | LiFePO4 charger board, charge plates, dock contacts, hall sensor, 20 V supply | about $40 |
| Body and dock | ASA, PETG and TPU filament, heat-set inserts, M3 screws | about $40 |

Rough total: about $700-850 with the Jetson. The Jetson is about half of it.
Deferred: depth camera, UWB tag following.

## Software

- ROS 2 (see the Jetson note above). Mapping: slam_toolbox. Driving: Nav2 with the
  lidar and cliff sensors. Docking: opennav_docking with the AprilTag.
- Following: person detection on the GPU (YOLO class), keep the lock on one person,
  goal about 1.2 m behind you; lidar leg tracking as a backup when the camera loses you.
- Voice: openWakeWord -> whisper.cpp on the GPU -> llama.cpp (3-4B, Q4) -> Piper TTS.
  The mic array's voice direction turns the robot toward you.
- Bigger brain: when asked something hard, the same loop can send it to the Linux LLM
  laptop (192.168.1.9) over the garage Wi-Fi, and fall back to the onboard model when
  the laptop is busy or off.
- The language model can call a few tools (stop, follow me, go home, battery level, the
  time) but never drives the motors directly.

## Build order

1. **Talking box on the bench.** Jetson + mic array + speaker, no wheels. Get the voice
   loop fast (aim: under 1.5 s from end of speech to first word back) and measure
   memory, power and heat.
2. **Base.** Printed base deck, motors, Pico, battery, gamepad driving, the safety
   watchdog, bumpers and cliff sensors.
3. **Map.** Lidar + slam_toolbox, map the garage, Nav2 goals.
4. **Dock.** Charger, plates, the dock with its switched contacts, docking with the tag.
5. **Follow me.** Camera and lidar following.
6. **Friend.** Shell and face, personality, a short memory of what you talked about.

## Open questions for the owner

- Shop droid details: the head bearing to buy, eye colour moods, a name.
- Garage floor: smooth concrete, cracks, a floor drain, a pit or a step anywhere?
- Where the dock goes (needs an outlet, and somewhere it won't get run over).
- A name.
