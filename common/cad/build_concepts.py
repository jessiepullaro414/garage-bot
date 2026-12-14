"""Garage Buddy: three character bodies to choose between (2026-12-06).

The owner found the first body (build_body.py) too much like a robot vacuum and wants a character, in the
spirit of BMO or a Star Wars droid. These are our own characters, not copies:

  shop      (picked 2026-12-06) round cream body, orange belt, a turning dome head with one big lens eye in an LED
            ring, a work lamp that shines where it looks, a parts tray with magnets round the neck
  tread     (2026-12-06) the shop droid's friend: cream hull on two tank tracks, a frustum neck with the lidar
            inside, an orange frustum head that turns, two camera eyes, a flat top to carry things
  console   one cream soft-cornered box leaning back so its 7 in face looks up at you, chunky buttons
            (third draw, 2026-12-06: the first was too plain, the second, with arms and feet, too scary)
  droid     a barrel body with a dome head that turns, one round screen eye with the camera under it
  rover     (2026-12-06, was a screen-face rover) the tool rover: cream base on two big wheels, tools loose in a dark
            tray on its back, a turret with a tilting orange head (two lens eyes) and an arm that hands you tools

Same insides in all three: Jetson Orin Nano Super, four 32700 LiFePO4 cells, two 25GA370 gearmotors, RPLIDAR C1,
XVF3800 mic array, 50 mm speaker, Pico 2 and power boards, cliff sensors, a dock it backs into. Parts may be
bigger than the X1C bed now (the owner is fine splitting them); the report says which ones need splitting.

In the console and the droid the lidar sits low inside the body and looks out through a slot all the way
round, so it sees shins, jack stands and floor jacks instead of skimming over them. The rover carries it on
the front of its deck.

Run:  python common/cad/build_concepts.py [tread shop console droid rover] [--step] [--no-clash]
Writes common/cad/out/<key>/ (STLs, report.json, optional STEP) and common/cad/viewer/model-<key>.js
"""
import os
import sys

from cad import *  # noqa: F401,F403

HERE = os.path.dirname(os.path.abspath(__file__))
OUT, VIEWER = os.path.join(HERE, "out"), os.path.join(HERE, "viewer")
ARGS = [a for a in sys.argv[1:] if not a.startswith("--")]
STEP = "--step" in sys.argv
CLASH = "--no-clash" not in sys.argv

YELLOW = (0.95, 0.74, 0.16)
CHAR = (0.20, 0.21, 0.23)
GREY = (0.80, 0.80, 0.78)
MOTOR_RPM = 280.0       # GUESS: ratio still to pick

# ---------------------------------------------------------------------------
# Shared lower body for the console and the droid: 90 mm wheels under the body, battery split front and back,
# boards round the sides, lidar on a shelf over the lot.
# ---------------------------------------------------------------------------
LW_R, LW_W, LW_Y, LW_Z = 45.0, 18.0, 88.0, 45.0       # GUESS: hidden 90 mm wheels
DECK0, DECK1 = 20.0, 24.0                             # 20 mm under the skirt
SHELF0, SHELF1 = 64.0, 67.0
FLOOR0, FLOOR1 = 110.0, 113.0
CASTER_X = 72.0
SLOT0, SLOT1 = 90.0, 104.0                            # the lidar's window band
LIDAR_Z = SHELF1
TOF_XY = ((78.0, 58.0), (78.0, -58.0), (-80.0, -58.0))


def lower_common(m, deck_plate, shelf_plate):
    face = motor_face_y(LW_Y, LW_W)
    deck = deck_plate
    for x in (CASTER_X, -CASTER_X):
        deck = deck.cut(cyl_z(7.0, DECK0 - 1, DECK0 + 1.5, x, 0))     # dimple over the ball
    for y0, y1 in ((76, 200), (-200, -76)):
        deck = deck.cut(box(-48, 48, y0, y1, DECK0 - 1, DECK1 + 1))
    for x, y in TOF_XY:
        deck = deck.cut(cyl_z(5.0, DECK0 - 1, DECK1 + 1, x, y))
    m.add("base_deck", "Base deck: motors, battery, casters, boards", "body", deck, DARK, "print", "PETG", ex=(0, 0, -50))
    for nm, x, lift in (("front", CASTER_X, 0.0), ("rear", -CASTER_X, 1.5)):
        cup, ball = caster(x, DECK0, lift)
        m.add(f"caster_cup_{nm}", f"{nm.title()} caster cup" + (" (1.5 mm high: tip stop)" if lift else ""), "drive", cup, PETG, "print", "PETG", ex=(0, 0, -80))
        m.add(f"caster_ball_{nm}", f"{nm.title()} caster ball, 3/4 in steel", "drive", ball, METAL, mass=28.2, ex=(0, 0, -80))
    for side, sgn in (("left", 1), ("right", -1)):
        f = (lambda w: w) if sgn > 0 else mirror_y
        hub, tyre = wheel_left(LW_R, LW_W, LW_Y, LW_Z)
        m.add(f"wheel_hub_{side}", f"Wheel hub, {side}", "drive", f(hub), PETG, "print", "PETG", ex=(0, 60 * sgn, 0))
        m.add(f"tyre_{side}", f"Tyre, {side}: 90 mm TPU", "drive", f(tyre), TPU, "print", "TPU", ex=(0, 60 * sgn, 0))
        m.add(f"motor_{side}", f"Gearmotor {side}: 25GA370 12 V with encoder", "drive", f(motor_left(face, LW_Z)), METAL, mass=100, ex=(0, 30 * sgn, 0))
        m.add(f"motor_bracket_{side}", f"Motor bracket, {side}", "drive", f(bracket_left(face, LW_Z, DECK1)), PETG, "print", "PETG", ex=(0, 30 * sgn, 0))
    for nm, sgn in (("front", 1), ("rear", -1)):
        f = (lambda w: w) if sgn > 0 else mirror_x
        cells, holder = cells_pair_y(18.5, DECK1)
        m.add(f"cells_{nm}", f"Battery cells, {nm} pair (2 of the 4S 32700 pack)", "power", f(cells), CELL, mass=2 * 142, ex=(60 * sgn, 0, 20))
        m.add(f"battery_holder_{nm}", f"Battery cradle, {nm}", "power", f(holder), PETG, "print", "PETG", ex=(60 * sgn, 0, 20))
    for nm, lab, b, w in (("pico", "Pi Pico 2: motors, sensors, watchdog", (-80, -29, 45, 66, DECK1, DECK1 + 7), 4),
                          ("motor_driver", "Dual H-bridge motor driver", (20, 45, 45, 70, DECK1, DECK1 + 9), 8),
                          ("buck_boost", "12 V buck-boost for the Jetson", (-70, -22, -76, -40, DECK1, DECK1 + 22), 40),
                          ("charger", "LiFePO4 4S charger board", (30, 70, -76, -40, DECK1, DECK1 + 15), 30)):
        m.add(nm, lab, "power", box(*b), PCB, mass=w, ex=(0, 0, 20))
    for k, (x, y) in enumerate(TOF_XY):
        m.add(f"tof_{k}", "Cliff sensor: VL53L1X looking down", "sensors", cbox(x, y, DECK1 + 1.5, 13, 18, 3), PCB, mass=2, ex=(0, 0, 20))
    shelf = shelf_plate
    for y0, y1 in ((76, 200), (-200, -76)):
        shelf = shelf.cut(box(-50, 50, y0, y1, SHELF0 - 1, SHELF1 + 1))
    shelf = shelf.cut(cyl_z(8.0, SHELF0 - 1, SHELF1 + 1, -45, 0)).cut(cyl_z(8.0, SHELF0 - 1, SHELF1 + 1, 45, 0))
    m.add("lidar_shelf", "Lidar shelf over the drive and battery", "body", shelf, PETG, "print", "PETG", ex=(0, 0, 60))
    m.add("lidar", "Lidar: RPLIDAR C1, looking out through the slot", "sensors", lidar_at(0, 0, LIDAR_Z), (0.18, 0.19, 0.21), mass=110, ex=(0, 0, 60))


def slot_cutter(posts):
    """Everything in the slot band except the posts that carry the upper body."""
    c = box(-300, 300, -300, 300, SLOT0, SLOT1)
    for p in posts:
        c = c.cut(p)
    return c


# ---------------------------------------------------------------------------
# Console buddy, third draw (2026-12-06). The owner liked the console but found the first one too plain and
# pointed at a hand-held-console character figure as inspiration: playful, interactive, fun. The second draw
# (apricot, dark base, arms and feet) read as scary, so: one cream body from the floor to the top, soft
# corners seen from the front, a big face screen high up, a panel of chunky buttons that each do something.
# Arms and feet are set aside for now. Our own: it leans back 7 degrees so the face looks up at you, its own
# colours and button layout, no logo.
# ---------------------------------------------------------------------------
APRICOT = (0.96, 0.62, 0.40)
CREAM = (0.96, 0.92, 0.83)
RED, GREEN, BLUE = (0.86, 0.17, 0.13), (0.27, 0.70, 0.36), (0.22, 0.46, 0.86)
SCREEN7 = (165.0, 107.0, 14.0)        # GUESS until the panel is picked: 7 in 1024 x 600 HDMI module, outline
SCREEN7_VIEW = (155.0, 87.0)          # GUESS: its visible area
SERVO9 = (22.8, 12.2, 22.7)           # LISTING: MG90S metal-gear micro servo body (tabs 32.5 mm across)
C_LX, C_LY, C_R = 184.0, 214.0, 28.0  # the deck and lidar shelf outline inside the lower body
C_W, C_ZB, C_TOP, C_RF = 236.0, 110.0, 340.0, 34.0   # body width, bottom of the upper body, top, top corner radius seen from the front
C_RB = 14.0                                          # bottom corner radius seen from the front (clears the wheels)
C_XB, C_XF, LEAN = -100.0, 100.0, 7.0               # back, front at the bottom edge, lean of the face
C_SLOT = (90.0, C_ZB)                               # lidar window band
WALL = 2.4


def face(wp):
    """Place a shape drawn in the face frame: x = depth (0 = front of the face plate, negative inward), y across,
    z up the face from its bottom edge. The face leans back LEAN degrees, pivoting on the front bottom edge."""
    return wp.rotate((0, 0, 0), (0, 1, 0), -LEAN).translate((C_XF, 0, C_ZB))


def rr_x(x0, x1, w, h, r, cy=0.0, cz=0.0):
    """Rounded rectangle seen from the front (corners rounded in Y-Z), running from x0 to x1."""
    return box(x0, x1, cy - w / 2, cy + w / 2, cz - h / 2, cz + h / 2).edges("|X").fillet(r)


def build_console():
    m = Model("console", "Console buddy")
    H = C_TOP - C_ZB
    FH = H / math.cos(math.radians(LEAN))           # face height along its slope
    ix = C_LX / 2 - WALL

    # --- lower body: the same cream body carries on down to 20 mm off the floor; wheels, battery and lidar inside.
    lower_common(m, rrect(C_LX - 2 * WALL - 0.5, C_LY - 2 * WALL - 0.5, C_R - 3, DECK0, DECK1),
                 rrect(C_LX - 2 * WALL - 0.5, C_LY - 2 * WALL - 0.5, C_R - 3, SHELF0, SHELF1))

    def soft(wp, r_back):
        try:
            return wp.faces("<X").edges("|Z").fillet(r_back)
        except Exception:
            return wp
    lo = soft(box(C_XB, C_XF, -C_W / 2, C_W / 2, DECK0, C_ZB).edges("|X").edges("<Z").fillet(C_RB), 10)
    li = soft(box(C_XB + WALL, C_XF - WALL, -C_W / 2 + WALL, C_W / 2 - WALL, DECK0 + WALL, C_ZB + 1).edges("|X").edges("<Z").fillet(C_RB - WALL), 10 - WALL)
    base = lo.cut(li).cut(rrect(C_LX - 2 * WALL + 0.5, C_LY - 2 * WALL + 0.5, C_R - 2.5, DECK0 - 1, DECK0 + WALL + 1))
    # The lidar window: a band all the way round, kept only at four slim corner posts with ribs aimed at the lidar.
    posts, ribs = [], None
    for sx in (1, -1):
        for sy in (1, -1):
            ang = math.degrees(math.atan2(sy * C_W / 2, sx * C_XF))
            rib = rbox(ang, 128, 152 if sx > 0 else 149.5, 5, C_SLOT[0] - 6, C_ZB)
            ribs = rib if ribs is None else ribs.union(rib)
            posts.append(box(min(sx * 94, sx * 101), max(sx * 94, sx * 101), min(sy * 112, sy * 119), max(sy * 112, sy * 119), C_SLOT[0] - 1, C_ZB + 1)
                         .union(rbox(ang, 120, 160, 5.2, C_SLOT[0] - 1, C_ZB + 1)))
    band = box(-300, 300, -300, 300, *C_SLOT)
    for p in posts:
        band = band.cut(p)
    base = base.union(ribs).cut(band)
    m.add("shell_lower", "Lower body, with the lidar window and its four slim corner posts", "body", base, CREAM, "print", "ASA",
          note="Wheels, battery and lidar live in here. About 200 x 236 x 90 mm.", ex=(0, 0, -20))

    # --- upper body: the character, a soft-cornered box leaning back --------------------------------------
    outer = soft(box(C_XB, C_XF + 60, -C_W / 2, C_W / 2, C_ZB, C_TOP).edges("|X").edges(">Z").fillet(C_RF), 10)
    inner = box(C_XB + WALL, C_XF + 60, -C_W / 2 + WALL, C_W / 2 - WALL, C_ZB + WALL, C_TOP - WALL).edges("|X").edges(">Z").fillet(C_RF - WALL)
    inner = soft(inner, 10 - WALL)
    front = face(box(-3, 200, -300, 300, -100, 400))
    shell = outer.cut(inner).cut(front)
    shell = shell.cut(box(15, 62, -32, 32, C_ZB - 1, C_ZB + WALL + 1))                     # cable way down to the base
    for y in range(-60, 61, 12):                                                         # back vents by the Jetson
        shell = shell.cut(box(C_XB - 1, C_XB + WALL + 1, y - 2.5, y + 2.5, 124, 168))
    shell = shell.cut(box(C_XB - 1, C_XB + WALL + 1, -56.6, -43.4, 250.4, 269.6)).cut(cyl_x(6.0, C_XB - 1, C_XB + WALL + 1, y=50, z=260))
    MX = -15.0
    for k in range(4):
        shell = shell.cut(cyl_z(1.2, C_TOP - WALL - 1, C_TOP + 1, *(np.array(polar(MIC_RING, 90 * k)) + (MX, 0))))
    shell = shell.cut(cyl_z(11.0, C_TOP - WALL - 1, C_TOP + 1, -75, 50))
    m.add("shell_upper", "Upper body: back, sides, top and floor in one print", "body", shell, CREAM, "print", "ASA",
          note="About 200 x 236 x 230 mm: fits the X1C bed standing up.", ex=(0, 0, 120))

    # --- face plate --------------------------------------------------------------------------------------
    plate = outer.intersect(face(box(-3, 0, -300, 300, -100, 400)))
    SV, CAMV = 150.0, 217.0                          # screen centre and camera, up the face
    rim = rr_x(0, 1.6, SCREEN7_VIEW[0] + 14, SCREEN7_VIEW[1] + 14, 10, cz=SV).cut(rr_x(-1, 3, SCREEN7_VIEW[0], SCREEN7_VIEW[1], 6, cz=SV))
    plate = plate.union(face(rim))
    cut = rr_x(-4, 4, SCREEN7_VIEW[0], SCREEN7_VIEW[1], 6, cz=SV).union(cyl_x(7.5, -4, 4, z=CAMV))
    DP, SPK, PILLS = (-66.0, 58.0), (0.0, 50.0), ((-80.0, 22.0), (-56.0, 22.0))
    BUT = (("stop", "Stop button: big red 30 mm arcade, stops the motors", RED, 15.0, 17.0, (64.0, 64.0)),
           ("talk", "Talk button: green 24 mm arcade, starts listening", GREEN, 12.0, 14.0, (44.0, 29.0)),
           ("home", "Home button: blue 24 mm arcade, goes back to the dock", BLUE, 12.0, 14.0, (86.0, 29.0)))
    cut = cut.union(box(-4, 4, DP[0] - 18, DP[0] + 18, DP[1] - 6.5, DP[1] + 6.5)).union(box(-4, 4, DP[0] - 6.5, DP[0] + 6.5, DP[1] - 18, DP[1] + 18))
    for u, v in PILLS:
        cut = cut.union(rr_x(-4, 4, 17, 7.5, 3.5, cy=u, cz=v))
    for _, _, _, rh, _, (u, v) in BUT:
        cut = cut.union(cyl_x(rh, -4, 4, y=u, z=v))
    for rr, n in ((0, 1), (7, 6), (14, 12), (21, 18)):
        for k in range(n):
            a = 2 * math.pi * k / n
            cut = cut.union(cyl_x(1.6, -4, 4, y=SPK[0] + rr * math.cos(a), z=SPK[1] + rr * math.sin(a)))
    plate = plate.cut(face(cut))
    m.add("shell_front", "Face plate: screen window, camera, buttons, speaker grille", "body", plate, (0.98, 0.96, 0.90), "print", "ASA",
          note="Screws onto the body; take it off to get inside.", ex=(70, 0, 30))

    # --- what goes behind the face plate -------------------------------------------------------------------
    m.add("screen", "Face: 7 in 1024 x 600 screen (HDMI; DP adapter on the Jetson). Size a GUESS until picked", "brain",
          face(box(-3 - SCREEN7[2], -3, -SCREEN7[0] / 2, SCREEN7[0] / 2, SV - SCREEN7[1] / 2, SV + SCREEN7[1] / 2)), GLASS, mass=200, ex=(110, 0, 30))
    m.add("camera", "Camera: IMX219 160 deg, a forehead eye over the screen", "sensors",
          face(box(-9.5 - 3, -8.0 - 3, -12.5, 12.5, CAMV - 12, CAMV + 12).union(cyl_x(7.0, -11, 0, z=CAMV))), BLACK, mass=6, ex=(110, 0, 30))
    m.add("speaker", "50 mm speaker behind the grille", "brain",
          face(cyl_x(25.5, -5.5, -3, y=SPK[0], z=SPK[1]).union(cyl_x(15.0, -23.5, -5.5, y=SPK[0], z=SPK[1]))), BLACK, mass=60, ex=(110, 0, 30))
    for nm, lab, col, rh, rb, (u, v) in BUT:
        b = cyl_x(rb, 0, 3, y=u, z=v).union(cyl_x(rh - 1.5, 3, 6.5, y=u, z=v)).union(cyl_x(rh - 0.6, -3, 0, y=u, z=v))
        b = b.union(cyl_x(rh - 2.5, -28, -3, y=u, z=v)).union(box(-36, -28, u - 6, u + 6, v - 5, v + 5))
        m.add(f"button_{nm}", lab + " (lit inside)", "brain", face(b), col, mass=25 if rh > 13 else 18, ex=(110, 0, 30))
    dpad = box(1, 6, DP[0] - 16.5, DP[0] + 16.5, DP[1] - 5, DP[1] + 5).union(box(1, 6, DP[0] - 5, DP[0] + 5, DP[1] - 16.5, DP[1] + 16.5))
    dpad = dpad.union(box(-3, 1, DP[0] - 17.4, DP[0] + 17.4, DP[1] - 5.9, DP[1] + 5.9)).union(box(-3, 1, DP[0] - 5.9, DP[0] + 5.9, DP[1] - 17.4, DP[1] + 17.4))
    dpad = dpad.union(box(-3.8, -3, DP[0] - 21, DP[0] + 21, DP[1] - 21, DP[1] + 21))
    m.add("dpad", "Cross pad: nudge it around, or pick from the screen", "body", face(dpad), CHAR, "print", "ASA", ex=(110, 0, 30))
    m.add("dpad_board", "Four tact switches on a small board behind the cross pad", "brain",
          face(box(-5.6, -4.0, DP[0] - 20, DP[0] + 20, DP[1] - 20, DP[1] + 20)), PCB, mass=6, ex=(110, 0, 30))
    pills = None
    for u, v in PILLS:
        p = rr_x(-3, 3, 15.5, 6, 2.9, cy=u, cz=v).union(rr_x(-3.8, -3, 20, 10, 4, cy=u, cz=v))
        pills = p if pills is None else pills.union(p)
    m.add("volume_keys", "Volume keys, quieter and louder", "body", face(pills), CHAR, "print", "ASA", ex=(110, 0, 30))
    m.add("volume_board", "Tact switch board behind the volume keys", "brain", face(box(-5.6, -4.0, -94, -42, 15, 29)), PCB, mass=3, ex=(110, 0, 30))

    # What the screen shows: drawn so the face reads in the model. Not parts.
    show = [("screen_on", "What the screen shows: lit background", (0.98, 0.95, 0.84),
             box(-3.0, -2.95, -SCREEN7_VIEW[0] / 2 + 0.5, SCREEN7_VIEW[0] / 2 - 0.5, SV - SCREEN7_VIEW[1] / 2 + 0.5, SV + SCREEN7_VIEW[1] / 2 - 0.5))]
    eyes = rr_x(-2.95, -2.9, 15, 25, 7.4, cy=-32, cz=SV + 10).union(rr_x(-2.95, -2.9, 15, 25, 7.4, cy=32, cz=SV + 10))
    eyes = eyes.union(cyl_x(2.6, -2.9, -2.87, y=-29, z=SV + 16)).union(cyl_x(2.6, -2.9, -2.87, y=35, z=SV + 16))
    smile = cyl_x(14, -2.95, -2.9, z=SV - 12).cut(cyl_x(10.5, -3, -2.8, z=SV - 12)).cut(box(-3, -2.8, -20, 20, SV - 12, SV + 10))
    cheeks = cyl_x(6.5, -2.95, -2.9, y=-52, z=SV - 6).union(cyl_x(6.5, -2.95, -2.9, y=52, z=SV - 6))
    show += [("screen_eyes", "What the screen shows: eyes", (0.10, 0.10, 0.12), eyes),
             ("screen_smile", "What the screen shows: a smile", (0.10, 0.10, 0.12), smile),
             ("screen_cheeks", "What the screen shows: cheeks", (0.96, 0.55, 0.55), cheeks)]
    for nm, lab, col, shp in show:
        m.add(nm, lab, "brain", face(shp), col, "show", note="A picture on the screen, drawn so the face reads. Not a part.", ex=(110, 0, 30))

    # --- inside the body -------------------------------------------------------------------------------
    fl = C_ZB + WALL
    m.add("jetson_standoffs", "Jetson standoffs (hole pattern a GUESS)", "body", jetson_standoffs(-92, 0, fl), PETG, "print", "PETG", ex=(0, 0, 120))
    m.add("jetson", "Jetson Orin Nano Super dev kit (outline), fan towards the back vents", "brain", jetson_at(-92, 0, fl + 4), (0.12, 0.13, 0.14), mass=200, ex=(0, 0, 120))
    m.add("mic_array", "XVF3800 mic array under the top", "sensors", mic_board(MX, 0, C_TOP - WALL - 1.7), PCB, mass=30, ex=(0, 0, 180))
    m.add("estop", "Emergency stop on the top, at the back", "power", cyl_z(13, 300, C_TOP - WALL, -75, 50).union(cyl_z(18, C_TOP, C_TOP + 16, -75, 50)),
          (0.8, 0.1, 0.08), mass=40, ex=(0, 0, 180))
    bx = C_XB + WALL
    m.add("power_switch", "Power switch, on the back", "power",
          box(bx, bx + 24, -56.5, -43.5, 250.5, 269.5).union(box(C_XB - 2, C_XB, -58.5, -41.5, 248.5, 271.5)), BLACK, mass=6, ex=(-50, 0, 120))
    m.add("dc_jack", "DC jack, on the back", "power", cyl_x(5.5, bx, bx + 20, y=50, z=260).union(cyl_x(7.5, C_XB - 2, C_XB, y=50, z=260)), METAL, mass=5, ex=(-50, 0, 120))

    plates = box(C_XB - 0.6, C_XB, 24, 32, 30, 44).union(box(C_XB - 0.6, C_XB, -32, -24, 30, 44))
    m.add("charge_plates", "Charge plates on the back of the base", "power", plates, COPPER, mass=4, ex=(-50, 0, 0))

    # --- dock: flat wall, side rails, tag tower -----------------------------------------------------------
    wx = C_XB - 2.4
    m.add("dock_wall", "Dock wall with rails either side", "dock",
          box(wx - 6, wx, -130, 130, 0, 80).union(box(wx - 6, -20, C_W / 2 + 3, C_W / 2 + 9, 0, 40)).union(box(wx - 6, -20, -C_W / 2 - 9, -C_W / 2 - 3, 0, 40))
          .union(box(wx - 80, wx - 6, -100, 100, 0, 5)), CHAR, "print", "ASA", ex=(-150, 0, 0))
    m.add("dock_tower", "Dock tag tower", "dock", box(wx - 24, wx - 18, -55, 55, 5, 350), CHAR, "print", "ASA", ex=(-190, 0, 0))
    m.add("dock_tag", "AprilTag, 80 mm", "dock", box(wx - 18, wx - 17.6, -40, 40, 250, 330), WHITE, mass=2, ex=(-190, 0, 0))
    m.add("dock_contacts", "Dock spring contacts (live only when it's home)", "dock",
          box(wx, C_XB - 0.8, 24, 32, 33, 41).union(box(wx, C_XB - 0.8, -32, -24, 33, 41)), COPPER, mass=6, ex=(-150, 0, 0))
    sup = dict(wheels=[(0, LW_Y), (0, -LW_Y)], front=(CASTER_X, 0), rear=(-CASTER_X, 0))
    return m, sup, (0.0, 0.0), LIDAR_Z + LIDAR_PLANE, MOTOR_RPM / 60 * math.pi * 2 * LW_R / 1000


# ---------------------------------------------------------------------------
# Droid: barrel body, turning dome head
# ---------------------------------------------------------------------------
def build_droid():
    m = Model("droid", "Dome droid")
    RB, WALL, TOP = 120.0, 2.4, 226.0
    RI = RB - WALL
    lower_common(m, cyl_z(RI - 0.4, DECK0, DECK1), cyl_z(RI - 0.4, SHELF0, SHELF1))
    shell = ring_z(RB, RI, DECK0, TOP)
    posts = [rbox(a, RI - 8, RB + 8, 14, SLOT0 - 1, SLOT1 + 1) for a in (60.0, 180.0, 300.0)]
    shell = shell.cut(slot_cutter(posts))
    for j in range(-3, 4):
        for k in range(-3, 4):
            if j * j + k * k <= 10:
                shell = shell.cut(cyl_x(1.8, 105, 125, y=6 * j, z=170 + 6 * k))
    for base in (90.0, -90.0):
        for k in range(-4, 5):
            shell = shell.cut(rbox(base + 5 * k, 110, 125, 3, 120, 150))
    shell = shell.cut(rbox(180, 110, 125, 13.2, 190.4, 209.6)).cut(radial_cyl(6.0, 205, 200, 110, 125)).cut(radial_cyl(11.0, 155, 200, 110, 125))
    m.add("shell_lower", "Lower barrel (skirt and three lidar posts)", "body", shell.intersect(box(-300, 300, -300, 300, 0, 97)), GREY, "print", "ASA", ex=(0, 0, 0))
    m.add("shell_upper", "Upper barrel", "body", shell.intersect(box(-300, 300, -300, 300, 97, 400)), GREY, "print", "ASA", ex=(0, 0, 140))
    m.add("upper_floor", "Upper floor: Jetson", "body", cyl_z(RI - 0.4, FLOOR0, FLOOR1).cut(cyl_z(10, FLOOR0 - 1, FLOOR1 + 1, 50, 0)), PETG, "print", "PETG", ex=(0, 0, 100))
    m.add("jetson_standoffs", "Jetson standoffs (hole pattern a GUESS)", "body", jetson_standoffs(-60, 0, FLOOR1), PETG, "print", "PETG", ex=(0, 0, 100))
    m.add("jetson", "Jetson Orin Nano Super dev kit (outline)", "brain", jetson_at(-60, 0, FLOOR1 + 4), (0.12, 0.13, 0.14), mass=200, ex=(0, 0, 100))
    m.add("speaker", "50 mm speaker, behind the chest grille", "brain", speaker_x(114.5, 0, 170), BLACK, mass=60, ex=(60, 0, 140))
    m.add("power_switch", "Power switch, on the back", "power",
          rbox(180, 95, RI - 0.1, 13, 190.5, 209.5).union(rbox(180, RB, RB + 2, 17, 188.5, 211.5)), BLACK, mass=6, ex=(-50, 0, 140))
    m.add("dc_jack", "DC jack", "power", radial_cyl(5.5, 205, 200, 97, RI - 0.1).union(radial_cyl(7.5, 205, 200, RB, RB + 2)), METAL, mass=5, ex=(-50, 0, 140))
    m.add("estop", "Emergency stop, on the back", "power", radial_cyl(10.5, 155, 200, 85, RB + 0.5).union(radial_cyl(18, 155, 200, RB + 0.5, RB + 16)), (0.8, 0.1, 0.08), mass=40, ex=(-50, 0, 140))
    m.add("top_plate", "Top plate: carries the head bearing", "body", cyl_z(RB, TOP, TOP + 4).cut(cyl_z(40, TOP - 1, TOP + 5)).cut(cyl_z(8, TOP - 1, TOP + 5, 0, -102)),
          CHAR, "print", "ASA", ex=(0, 0, 180))
    # Head: a 120 mm lazy-susan bearing, a printed ring gear turned by a small gearmotor, the dome over it.
    m.add("head_motor", "Head motor: N20 gearmotor with encoder", "drive", box(-6, 6, -107, -97, 192, TOP), METAL, mass=12, ex=(0, -40, 180))
    m.add("head_pinion", "Head pinion", "drive", cyl_z(6, TOP + 4.5, 238, 0, -102), PETG, "print", "PETG", ex=(0, -40, 200))
    m.add("head_bearing", "120 mm lazy-susan bearing", "drive", box(-60, 60, -60, 60, TOP + 4, 238), METAL, mass=150, ex=(0, 0, 200))
    base = cyl_z(112, 238, 241).union(ring_z(96, 88, TOP + 4.5, 238)).union(ring_z(112, 109.6, TOP + 5, 238))
    m.add("dome_base", "Dome base: ring gear and skirt", "body", base, ORANGE, "print", "PETG", ex=(0, 0, 230))
    C = (0.0, 0.0, 241.0)
    deye = (math.cos(math.radians(28)), 0.0, math.sin(math.radians(28)))
    dcam = (math.cos(math.radians(8)), 0.0, math.sin(math.radians(8)))
    dome = sphere(112, C).intersect(box(-200, 200, -200, 200, 241, 400)).cut(sphere(109.6, C))
    dome = dome.cut(along(16.5, deye, C, 95, 120)).cut(along(7.5, dcam, C, 95, 120))
    for k in range(4):
        x, y = polar(MIC_RING, 90 * k)
        dome = dome.cut(cyl_z(1.2, 330, 360, x, y))
    for k in range(4):
        x, y = polar(44.0, 45 + 90 * k)
        dome = dome.union(cyl_z(2.5, 301.6, 342.5, x, y))
    m.add("dome", "Dome head (turns about +-170 degrees)", "body", dome, WHITE, "print", "ASA", ex=(0, 0, 260))
    bezel = along(23, deye, C, 110.5, 115).cut(along(16.5, deye, C, 109, 116)).cut(sphere(112.05, C))
    m.add("eye_bezel", "Eye ring", "body", bezel, ORANGE, "print", "ASA", ex=(40, 0, 260))
    m.add("eye", "Eye: GC9A01 1.28 in round screen", "brain", gc9a01(C, deye, 110.0), GLASS, mass=10, ex=(40, 0, 260))
    cam = along(7.0, dcam, C, 99, 111).union(along(13.0, dcam, C, 97.5, 99))
    m.add("camera", "Camera: IMX219 160 deg, under the eye", "sensors", cam, BLACK, mass=6, ex=(40, 0, 260))
    m.add("mic_array", "XVF3800 mic array in the dome", "sensors", mic_board(0, 0, 300.0), PCB, mass=30, ex=(0, 0, 260))
    pl = None
    for s in (1, -1):
        a = 180 + 13.0 * s
        p = ring_z(RB + 0.6, RB, 30, 44).intersect(sector(RB + 5, a - 3.2, a + 3.2, 29, 45))
        pl = p if pl is None else pl.union(p)
    m.add("charge_plates", "Charge plates on the back", "power", pl, COPPER, mass=4, ex=(-50, 0, 0))
    DRI = RB + 1.5
    wall = ring_z(DRI + 6, DRI, 0, 110).intersect(sector(DRI + 12, 125, 235, -1, 111)).union(box(-205, -DRI - 2, -100, 100, 0, 5).cut(cyl_z(DRI, -1, 6)))
    m.add("dock_wall", "Dock: curved wall and floor plate", "dock", wall, CHAR, "print", "ASA", ex=(-150, 0, 0))
    m.add("dock_tower", "Dock tag tower", "dock", box(-DRI - 18, -DRI - 12, -55, 55, 5, 340), CHAR, "print", "ASA", ex=(-190, 0, 0))
    m.add("dock_tag", "AprilTag, 80 mm", "dock", box(-DRI - 12, -DRI - 11.6, -40, 40, 250, 330), WHITE, mass=2, ex=(-190, 0, 0))
    sp = None
    for s in (1, -1):
        q = rbox(180 + 13.0 * s, RB + 0.7, DRI - 0.4, 8, 33, 41)
        sp = q if sp is None else sp.union(q)
    m.add("dock_contacts", "Dock spring contacts", "dock", sp, COPPER, mass=6, ex=(-150, 0, 0))
    sup = dict(wheels=[(0, LW_Y), (0, -LW_Y)], front=(CASTER_X, 0), rear=(-CASTER_X, 0))
    return m, sup, (0.0, 0.0), LIDAR_Z + LIDAR_PLANE, MOTOR_RPM / 60 * math.pi * 2 * LW_R / 1000


# ---------------------------------------------------------------------------
# Tool rover (2026-12-06, replaces the screen-face rover). Its whole job is handing you tools. Tools ride loose in a
# dark tray on its back; its head sits on a turret behind the tray, so it can tilt and LOOK DOWN into the tray:
# it sees where each tool lies, picks it with the arm, holds it up close to its eyes to read the size, and holds it
# out to you. The turret turns head and arm together, so the arm always works where the eyes look. The lidar sits
# low inside the base behind a smoked band, the family look. Sibling colours: cream base, orange head and arm.
# ---------------------------------------------------------------------------
R_BASE = (240.0, 170.0, 25.0)                # length, width, corner radius
R_Z = (25.0, 100.0, 128.0, 150.0)            # floor bottom, band bottom, band top, deck bottom
R_SLOT = (105.0, 124.0)                      # lidar slot in the band
R_WHEEL = (55.0, 22.0, 99.0, 55.0)           # radius, width, y, axle z: 110 mm wheels outside the base
R_TURRET = (-60.0, 55.0)                     # turret x, radius
R_TILT = 330.0                               # head tilt axis height
R_TILT_DOWN, R_TILT_UP = 45.0, 20.0          # head tilt range, degrees: down into the tray, up to your face
ARM_S = (-20.0, 246.0)                       # shoulder axis x, z
ARM_L1, ARM_L2, ARM_GRIP = 110.0, 100.0, 45.0    # upper arm, forearm, wrist to the middle of the grip
ARM_FOLDED, ARM_REACH = (60.0, -100.0), (30.0, 10.0)
ARM_TARGETS = (("tray back", 20.0, 172.0), ("tray middle", 65.0, 172.0), ("tray front", 105.0, 175.0),
               ("show the eyes", 90.0, 330.0, False), ("hand out low", 230.0, 262.0))   # False: elbow down, clear of the head
SERVO20 = (40.0, 20.0, 40.5)                 # LISTING: DS3218 20 kg cm servo body, about the MG996R's size


def arm_ik(x, z, up=True):
    """Joint angles (from +X, degrees) that put the middle of the grip at (x, z), elbow up or down."""
    sx, sz = ARM_S
    lf = ARM_L2 + ARM_GRIP
    dx, dz = x - sx, z - sz
    d = math.hypot(dx, dz)
    assert d < ARM_L1 + lf, (x, z)
    a1 = math.atan2(dz, dx) + (1 if up else -1) * math.acos((ARM_L1 ** 2 + d * d - lf ** 2) / (2 * ARM_L1 * d))
    ex, ez = sx + ARM_L1 * math.cos(a1), sz + ARM_L1 * math.sin(a1)
    return math.degrees(a1), math.degrees(math.atan2(z - ez, x - ex))


def build_rover():
    m = Model("rover", "Tool rover")
    W = WALL
    LX, LY, R = R_BASE
    Z0, B0, B1, ZD = R_Z
    WR, WW, WY, WZ = R_WHEEL
    TX, TR = R_TURRET
    ix, iy = LX / 2 - W, LY / 2 - W
    DT = ZD + 3.0                                    # deck (tray floor) top

    # --- base: cream walls, a dark band round the lidar, the deck on top is the tool tray -----------------------
    shell = rtube(LX, LY, R, W, Z0, ZD)
    for s in (1, -1):
        shell = shell.cut(cyl_y(9.5, min(s * (iy - 3), s * (LY / 2 + 3)), max(s * (iy - 3), s * (LY / 2 + 3)), z=WZ))
    for j in range(-3, 4):
        for k in range(-3, 4):
            if j * j + k * k <= 10:
                shell = shell.cut(cyl_x(1.8, ix - 2, LX / 2 + 2, y=6 * j, z=78 + 6 * k))
    shell = shell.cut(box(-LX / 2 - 2, -ix + 2, -56.6, -43.4, 56.4, 75.6)).cut(cyl_x(6.0, -LX / 2 - 2, -ix + 2, y=50, z=66))
    corners = [(sx * (LX / 2 - R + (R - W / 2) * math.cos(math.radians(45))), sy * (LY / 2 - R + (R - W / 2) * math.sin(math.radians(45))))
               for sx in (1, -1) for sy in (1, -1)]
    cutter = box(-300, 300, -300, 300, *R_SLOT)
    for x, y in corners:                              # four thin corner posts carry the top
        cutter = cutter.cut(cyl_z(4.5, R_SLOT[0] - 1, R_SLOT[1] + 1, x, y))
    shell = shell.cut(cutter)
    m.add("base_lower", "Base, bottom: wheels, battery, boards", "body", shell.intersect(box(-300, 300, -300, 300, Z0 - 1, B0)), CREAM, "print", "ASA",
          note="240 x 170 mm.", ex=(0, 0, -30))
    m.add("lidar_band", "Lidar band: dark ring with the slot and four thin corner posts", "body", shell.intersect(box(-300, 300, -300, 300, B0, B1)), CHAR, "print", "ASA", ex=(0, 0, 30))
    m.add("base_upper", "Base, top", "body", shell.intersect(box(-300, 300, -300, 300, B1, ZD)), CREAM, "print", "ASA", ex=(0, 0, 60))
    m.add("lidar_window", "Lidar window: 1 mm IR-pass smoked polycarbonate strip inside the slot. A TEST until the lidar is tried through it",
          "sensors", rtube(LX - 2 * W, LY - 2 * W, R - W, 1.0, R_SLOT[0] - 1, R_SLOT[1] + 1), (0.07, 0.07, 0.09), mass=12, ex=(0, 0, 30))
    m.parts[-1]["window"] = True
    floor = rrect(LX - 2 * W - 0.5, LY - 2 * W - 0.5, R - 3, Z0, Z0 + 4)
    TOF = ((104.0, 66.0), (104.0, -66.0), (-108.0, 0.0))
    for x, y in TOF:
        floor = floor.cut(cyl_z(5.0, Z0 - 1, Z0 + 5, x, y))
    m.add("base_floor", "Base floor", "body", floor, DARK, "print", "PETG", ex=(0, 0, -60))
    BUT = (("talk", "Talk button: green 24 mm low arcade, starts listening", GREEN, 62.0),
           ("home", "Home button: blue 24 mm low arcade, goes back to the dock", BLUE, -62.0))
    deck = rrect(LX, LY, R, ZD, DT).cut(cyl_z(12.0, ZD - 1, DT + 1, TX, 0))
    for _, _, _, y in BUT:
        deck = deck.cut(cyl_z(12.8, ZD - 1, DT + 1, -100, y))
    m.add("tray", "Tool tray floor: matt dark, so tools stand out to the cameras", "body", deck, CHAR, "print", "ASA",
          note="Loose tools ride here; no pockets. 240 x 170 mm: fits the bed.", ex=(0, 0, 90))
    m.add("tray_rim", "Tray rim, 18 mm: tools stay on when it drives", "body", rtube(LX, LY, R, 3.0, DT, DT + 18), HEAD_ORANGE, "print", "ASA", ex=(0, 0, 100))
    for nm, lab, col, y in BUT:
        b = cyl_z(14.0, DT, DT + 2.5, -100, y).union(cyl_z(11.0, DT + 2.5, DT + 7, -100, y)).union(cyl_z(10.9, B1 + 2, DT, -100, y))
        m.add(f"button_{nm}", lab + " (lit inside)", "brain", b, col, mass=15, ex=(0, 0, 90))

    # --- drive -------------------------------------------------------------------------------------------------
    face = motor_face_y(WY, WW)
    for nm, x, lift in (("front", 100.0, 0.0), ("rear", -100.0, 1.5)):
        cup, ball = caster(x, Z0, lift)
        m.add(f"caster_cup_{nm}", f"{nm.title()} caster cup" + (" (1.5 mm high: tip stop)" if lift else ""), "drive", cup, PETG, "print", "PETG", ex=(0, 0, -80))
        m.add(f"caster_ball_{nm}", f"{nm.title()} caster ball, 3/4 in steel", "drive", ball, METAL, mass=28.2, ex=(0, 0, -80))
    for side, sgn in (("left", 1), ("right", -1)):
        f = (lambda w: w) if sgn > 0 else mirror_y
        hub, tyre = wheel_left(WR, WW, WY, WZ)
        m.add(f"wheel_hub_{side}", f"Wheel hub, {side}", "drive", f(hub), HEAD_ORANGE, "print", "PETG", ex=(0, 60 * sgn, 0))
        m.add(f"tyre_{side}", f"Tyre, {side}: 110 mm TPU", "drive", f(tyre), TPU, "print", "TPU", ex=(0, 60 * sgn, 0))
        m.add(f"motor_{side}", f"Gearmotor {side}: 25GA370 12 V with encoder", "drive", f(motor_left(face, WZ)), METAL, mass=100, ex=(0, 30 * sgn, 0))
        m.add(f"motor_bracket_{side}", f"Motor bracket, {side}", "drive", f(bracket_left(face, WZ, Z0 + 4)), PETG, "print", "PETG", ex=(0, 30 * sgn, 0))

    # --- inside: battery in front, Pi 5 and boards behind, the lidar on a shelf over the middle -----------------
    zc = Z0 + 4 + 2.5 + CELL_R
    holder, cells = box(18, 94.5, -67, 67, Z0 + 4, zc + 8), None
    for y in (-48.3, -16.1, 16.1, 48.3):
        holder = holder.cut(cyl_x(CELL_R + 0.3, 19.5, 93, y=y, z=zc))
        c = cyl_x(CELL_R, 21, 91.5, y=y, z=zc)
        cells = c if cells is None else cells.union(c)
    m.add("battery_cells", "Battery: 4S LiFePO4, four 32700 cells", "power", cells, CELL, mass=4 * 142, ex=(0, 0, 30))
    m.add("battery_holder", "Battery cradle", "power", holder, PETG, "print", "PETG", ex=(0, 0, 30))
    m.add("lidar_shelf", "Lidar shelf, wall to wall over the motors", "body", box(-32, 32, -iy + 0.1, iy - 0.1, 83, 86), PETG, "print", "PETG", ex=(0, 0, 50))
    m.add("lidar", "Lidar: RPLIDAR C1, inside the base, looking out through the band", "sensors", lidar_at(0, 0, 86), (0.18, 0.19, 0.21), mass=110, ex=(0, 0, 50))
    PX0 = -110.0
    so = None
    for sx in (-1, 1):
        for sy in (-1, 1):
            c = cyl_z(3.0, Z0 + 4, Z0 + 10, PX0 + 3.5 + 29 + sx * 29, sy * 24.5)
            so = c if so is None else so.union(c)
    m.add("pi_standoffs", "Pi 5 standoffs (58 x 49 mm holes)", "body", so, PETG, "print", "PETG", ex=(0, 0, 30))
    m.add("pi5", "Raspberry Pi 5 8GB with active cooler: drives, finds tools in the tray, runs the arm",
          "brain", box(PX0, PX0 + 85, -28, 28, Z0 + 10, Z0 + 30), (0.12, 0.42, 0.22), mass=75, ex=(0, 0, 30))
    for nm, lab, b, w in (("pico", "Pi Pico 2: motors, servos, sensors, watchdog", (-112, -61, 40, 61, Z0 + 4, Z0 + 11), 4),
                          ("motor_driver", "Dual H-bridge motor driver", (-56, -24, 40, 65, Z0 + 4, Z0 + 13), 8),
                          ("buck_5v", "5 V 5 A buck for the Pi 5", (-108, -76, -76, -46, Z0 + 4, Z0 + 16), 20),
                          ("servo_buck", "6 V 8 A buck for the arm and head servos", (-72, -36, -78, -46, Z0 + 4, Z0 + 18), 30),
                          ("charger", "LiFePO4 4S charger board", (96, 116, -20, 20, Z0 + 4, Z0 + 19), 30)):
        m.add(nm, lab, "power", box(*b), PCB, mass=w, ex=(0, 0, 30))
    for k, (x, y) in enumerate(TOF):
        m.add(f"tof_{k}", "Cliff sensor: VL53L1X looking down", "sensors", cbox(x, y, Z0 + 5.5, 13, 18, 3), PCB, mass=2, ex=(0, 0, 30))
    m.add("speaker", "50 mm speaker behind the front grille", "brain", speaker_x(ix, 0, 78), BLACK, mass=60, ex=(60, 0, 0))
    m.add("power_switch", "Power switch, on the back", "power",
          box(-ix, -ix + 22, -56.5, -43.5, 56.5, 75.5).union(box(-LX / 2 - 2, -LX / 2, -58.5, -41.5, 54.5, 77.5)), BLACK, mass=6, ex=(-50, 0, 0))
    m.add("dc_jack", "DC jack, on the back", "power", cyl_x(5.5, -ix, -ix + 20, y=50, z=66).union(cyl_x(7.5, -LX / 2 - 2, -LX / 2, y=50, z=66)), METAL, mass=5, ex=(-50, 0, 0))
    m.add("charge_plates", "Charge plates on the back", "power",
          box(-LX / 2 - 0.6, -LX / 2, 24, 32, 35, 49).union(box(-LX / 2 - 0.6, -LX / 2, -32, -24, 35, 49)), COPPER, mass=4, ex=(-50, 0, 0))

    # --- turret: turns head and arm together, about +-170 degrees. The motor rides in the turret and walks round a
    # fixed ring gear on the deck, so nothing hangs down into the lidar's band.
    T0, T1 = DT + 8.0, DT + 62.0                     # turret floor bottom, top
    m.add("turret_bearing", "Turret bearing, about 90 mm round (GUESS until picked)", "drive", ring_z(45, 32, DT, T0, TX, 0), METAL, mass=80, ex=(0, 0, 110))
    m.add("pan_ring_gear", "Fixed ring gear on the deck (teeth not drawn)", "drive", ring_z(29.5, 24.5, DT, T0 - 1, TX, 0), PETG, "print", "PETG", ex=(0, 0, 110))
    m.add("pan_pinion", "Turret pinion", "drive", cyl_z(5.8, DT + 1, T0 - 0.5, TX + 18, 0), PETG, "print", "PETG", ex=(0, 0, 115))
    m.add("pan_motor", "Turret motor: N20 gearmotor with encoder, rides in the turret", "drive", box(TX + 12, TX + 24, -5, 5, T0 + 3.5, T0 + 33.5), METAL, mass=12, ex=(0, 0, 130))
    tur = cyl_z(TR, T0, T1, TX, 0).cut(cyl_z(TR - W, T0 + 3, T1 - W, TX, 0))
    tur = tur.cut(cyl_z(10, T0 - 1, T0 + 4, TX, 0)).cut(cyl_z(2.5, T0 - 1, T0 + 4, TX + 18, 0))
    for kk in range(4):
        x, y = polar(MIC_RING, 45 + 90 * kk)
        tur = tur.cut(cyl_z(1.2, T1 - W - 1, T1 + 1, TX + x, y))
    m.add("turret", "Turret: carries the head and the arm, mics in its top", "body", tur, CREAM, "print", "ASA", ex=(0, 0, 130))
    m.add("mic_array", "XVF3800 mic array in the turret top: turns to face you", "sensors", mic_board(TX, 0, T1 - W - 9), PCB, mass=30, ex=(0, 0, 140))

    # --- neck and yoke: a short dark neck, a U yoke outside the head --------------------------------------------
    NT = T1 + 51.0
    m.add("neck", "Neck", "body", cyl_z(13, T1, NT - 4, TX, 0), CHAR, "print", "PETG", ex=(0, 0, 170))
    YW = 85.0
    yoke = box(TX - 10, TX + 10, -YW - 4, YW + 4, NT - 4, NT)
    for s in (1, -1):
        yoke = yoke.union(box(TX - 10, TX + 10, min(s * YW, s * (YW + 4)), max(s * YW, s * (YW + 4)), NT - 4, R_TILT))
        yoke = yoke.union(cyl_y(10, min(s * YW, s * (YW + 4)), max(s * YW, s * (YW + 4)), x=TX, z=R_TILT))
    m.add("yoke", "Head yoke", "body", yoke, CHAR, "print", "PETG", ex=(0, 0, 180))

    # --- head: tilts on the yoke; two lens eyes that are both cameras, the e-stop on top to slap --------------
    HD, HW_, HZ0, HZ1 = 80.0, 168.0, 292.0, 368.0      # wide set eyes: the folded arm passes between the lenses
    hx0 = TX + HD / 2                                # front face
    outer = rrect(HD, HW_, 18, HZ0, HZ1, cx=TX).faces(">Z or <Z").edges().fillet(9.0)
    inner = rrect(HD - 2 * W, HW_ - 2 * W, 18 - W, HZ0 + W, HZ1 - W, cx=TX).faces(">Z or <Z").edges().fillet(7.0)
    head = outer.cut(inner).cut(cyl_y(6.5, YW - 10, YW + 1, x=TX, z=R_TILT)).cut(cyl_y(6.5, -YW - 1, -YW + 10, x=TX, z=R_TILT))
    head = head.cut(cyl_z(13.2, HZ1 - 10, HZ1 + 1, TX, 0))
    eyes = []
    for nm, y in (("left", 44.0), ("right", -44.0)):
        d, P = (1.0, 0.0, 0.0), (hx0, y, 334.0)
        eyes.append((nm, d, P))
        head = head.cut(along(22.2, d, P, -30, 30))
    hp = [("head", "Head: tilts 45 degrees down to look into the tray, 20 up to find your face", head, HEAD_ORANGE, "print", "ASA", None)]
    for nm, d, P in eyes:
        hp += [(f"eye_bezel_{nm}", f"Eye barrel, {nm}", along(22.0, d, P, -9, 5).cut(along(17.6, d, P, -10, 6)), (0.10, 0.10, 0.11), "print", "ASA", None),
               (f"eye_iris_{nm}", f"Eye iris, {nm}: frosted blue diffuser", along(17.4, d, P, -4, -1.5).cut(along(7.2, d, P, -5, -1)), LIGHT_BLUE, "print", "PETG", None),
               (f"eye_leds_{nm}", f"LED ring behind the {nm} iris: 8 x WS2812B, 32 mm", along(16.0, d, P, -5.6, -4).cut(along(9.0, d, P, -6, -3.5)), PCB, None, None, 3),
               (f"camera_{nm}", f"Camera {nm}: Camera Module 3 Wide (autofocus), the pupil. Two let it judge depth and grip", along(7.0, d, P, -13, -0.5).union(along(13.0, d, P, -14.5, -13)), BLACK, None, None, 6)]
    hp += [("tilt_servo", "Head tilt servo: MG996R, horn on the left yoke arm", box(TX - 28.0, TX + 12.7, 46.0, 80.0, R_TILT - 9.85, R_TILT + 9.85)
            .union(cyl_y(6, 80.0, YW - 0.2, x=TX, z=R_TILT)), (0.15, 0.25, 0.55), None, None, 55),
           ("estop", "Emergency stop on top of the head: slap it", cyl_z(13, HZ1 - 26, HZ1, TX, 0).union(cyl_z(18, HZ1, HZ1 + 16, TX, 0)), (0.8, 0.1, 0.08), None, None, 40)]
    a0, a1 = (TX, -100.0, R_TILT), (TX, 100.0, R_TILT)
    m.door_moves = []
    for nm, lab, shp, col, kind, mat, w in hp:
        if kind == "print":
            m.add(nm, lab, "body", shp, col, kind, mat, ex=(30, 0, 220))
        else:
            grp = "sensors" if nm.startswith("camera") else "drive" if nm == "tilt_servo" else "power" if nm == "estop" else "brain"
            m.add(nm, lab, grp, shp, col, mass=w, ex=(30, 0, 220))
        m.door_moves += [(nm, shp, a0, a1, R_TILT_DOWN), (nm, shp, a0, a1, -R_TILT_UP)]

    # --- arm: shoulder in a pod on the turret top, in front of the neck. DS3218 shoulder, MG996R elbow, MG90S claw.
    SX, SZ = ARM_S
    pod = box(SX - 14, SX + 14, -24, 24, T1, SZ + 15).edges("|Z").fillet(8).faces(">Z").edges().fillet(4)
    pod = pod.cut(box(SX - 11.6, SX + 11.6, -21.6, 21.6, T1 - 1, SZ + 12.6)).cut(cyl_y(7, 19, 26, x=SX, z=SZ)).cut(cyl_y(4, -26, -19, x=SX, z=SZ))
    m.add("shoulder_pod", "Shoulder pod on the turret", "body", pod, HEAD_ORANGE, "print", "ASA", ex=(40, 0, 160))
    m.add("shoulder_servo", "Shoulder servo: DS3218, about 20 kg cm", "drive",
          box(SX - SERVO20[1] / 2, SX + SERVO20[1] / 2, -21.5, 16.9, SZ - 30.5, SZ + 10).union(cyl_y(6, 16.9, 21.4, x=SX, z=SZ)), (0.15, 0.25, 0.55), mass=60, ex=(40, 0, 160))

    def link(P, a, L, r, y0, y1):
        s_ = box(0, L, y0, y1, -r, r).union(cyl_y(r, y0, y1)).union(cyl_y(r, y0, y1, x=L))
        return s_.rotate((0, 0, 0), (0, 1, 0), -a).translate((P[0], 0, P[1]))

    def along_xz(P, a, wp):
        return wp.rotate((0, 0, 0), (0, 1, 0), -a).translate((P[0], 0, P[1]))

    def arm(a1, a2):
        ra1, ra2 = math.radians(a1), math.radians(a2)
        E = (SX + ARM_L1 * math.cos(ra1), SZ + ARM_L1 * math.sin(ra1))
        Wp = (E[0] + ARM_L2 * math.cos(ra2), E[1] + ARM_L2 * math.sin(ra2))
        up_ = link((SX, SZ), a1, ARM_L1, 10, 25, 28).union(link((SX, SZ), a1, ARM_L1, 10, -28, -25))
        el = along_xz((SX, SZ), a1, box(ARM_L1 - SERVO[0] + 10, ARM_L1 + 10, -12, 12, -SERVO[1] / 2, SERVO[1] / 2))
        fo = link(E, a2, ARM_L2, 8, 13.5, 17.5)
        cl = along_xz(Wp, a2, box(8.2, 34, -2, 26, -9, 9).union(box(34, 56, -1, 3, -6, 6)).union(box(34, 56, 21, 25, -6, 6)))
        return dict(upper=up_, elbow_servo=el, forearm=fo, claw=cl)
    ARMP = (("upper", "Upper arm: two side plates, 110 mm", HEAD_ORANGE, "print", None),
            ("elbow_servo", "Elbow servo: MG996R", (0.15, 0.25, 0.55), "buy", 55),
            ("forearm", "Forearm, 100 mm", HEAD_ORANGE, "print", None),
            ("claw", "Claw: TPU-padded fingers on an MG90S, holds about 250 g", (0.10, 0.10, 0.11), "buy", 45))
    A = arm(*ARM_FOLDED)
    for k_, lab, col, kind, w in ARMP:
        if kind == "print":
            m.add(f"arm_{k_}", lab, "drive", A[k_], col, "print", "PETG", ex=(40, 0, 200))
        else:
            m.add(f"arm_{k_}", lab, "drive", A[k_], col, mass=w, ex=(40, 0, 200))
    Rr = arm(*ARM_REACH)
    for k_, lab, col, kind, w in ARMP:
        m.add(f"reach_{k_}", lab + ", holding a tool out", "drive", Rr[k_], col, "show", note="The arm held out to you. Not a second part.", ex=(40, 0, 200))
    poses = [("folded", ARM_FOLDED), ("holding out", ARM_REACH)] + [(t[0], arm_ik(*t[1:])) for t in ARM_TARGETS]
    for nm, (p1, p2) in poses:
        print(f"  arm pose {nm}: shoulder {p1:.0f}, elbow {p2:.0f}", flush=True)
    m.arm_poses = [(nm, list(arm(*a).values())) for nm, a in poses]

    # --- dock: flat wall with rails outside the wheels ---------------------------------------------------------
    wx = -LX / 2 - 2.4
    m.add("dock_wall", "Dock wall with rails outside the wheels", "dock",
          box(wx - 6, wx, -95, 95, 0, 70).union(box(wx - 6, -60, WY + WW / 2 + 3, WY + WW / 2 + 9, 0, 45)).union(box(wx - 6, -60, -WY - WW / 2 - 9, -WY - WW / 2 - 3, 0, 45))
          .union(box(wx - 70, wx - 6, -90, 90, 0, 5)), CHAR, "print", "ASA", ex=(-150, 0, 0))
    m.add("dock_tower", "Dock tag tower", "dock", box(wx - 12, wx - 6, -55, 55, 5, 300), CHAR, "print", "ASA", ex=(-190, 0, 0))
    m.add("dock_tag", "AprilTag, 80 mm", "dock", box(wx - 6, wx - 5.6, -40, 40, 200, 280), WHITE, mass=2, ex=(-190, 0, 0))
    m.add("dock_contacts", "Dock spring contacts (live only when it's home)", "dock",
          box(wx, -LX / 2 - 0.8, 24, 32, 38, 46).union(box(wx, -LX / 2 - 0.8, -32, -24, 38, 46)), COPPER, mass=6, ex=(-150, 0, 0))
    sup = dict(wheels=[(0, WY), (0, -WY)], front=(100.0, 0), rear=(-100.0, 0))
    return m, sup, (0.0, 0.0), 86 + LIDAR_PLANE, MOTOR_RPM / 60 * math.pi * 2 * WR / 1000


# ---------------------------------------------------------------------------
# Shop droid (fourth direction, picked 2026-12-06). After three screen faces that did not land, the owner asked
# for something in the spirit of the space-robot droids people love. What those share: eyes that are lenses or
# lights rather than a drawn face, a head that turns on its own, beeps and lights for talk, and a shape that
# suits a job. Our own character: a stout cream body with an orange belt, a dome head that turns, ONE big lens
# eye (the camera, inside a ring of LEDs behind a blue diffuser that can squint, blink and change colour), a
# small work lamp that shines wherever it looks, a little orange status light, and a parts tray round the head
# with magnets under it for nuts and bolts.
# ---------------------------------------------------------------------------
S_RB, S_TOP, S_RH = 125.0, 226.0, 98.0       # body radius, top of the body, dome radius
S_BELT = (112.0, 126.0)                      # orange belt, also the joint between the lower and upper prints
S_FILLET = 14.0                              # round on the bottom edge of the body
S_DECK_R = 110.0
RIM_H = 10.0                                 # the rounded rim stands this far above the tray ledge
TRAY_R, TRAY_LEDGE = 116.0, 113.0            # tray floor radius (the rim's inner face) and the ledge under it
BAND = (86.0, S_BELT[0])                     # dark lidar band, from under the window to the belt
WIN = ((119.6, 89.0), (122.4, 105.0), 1.0)    # smoked window: outer radius at bottom and top (z), thickness
LIGHT_BLUE = (0.30, 0.60, 0.96)
LAMP_WARM = (1.0, 0.93, 0.70)
DOOR_COL = (0.86, 0.82, 0.72)
HATCH_A, HATCH_Z = 30.0, (136.0, 216.0)      # chest opening: +-30 degrees, 80 mm tall
HINGE = (125.5, 131.0)                       # hinge pin axis (x, z), along Y, just outside the wall under the opening
DOOR_OPEN = 90.0                             # open, the door is a level shelf
GEAR_R, PINION_R = 10.0, 6.0                 # pitch radii: 150 degrees of servo opens the door 90
SCR_X, SCR_Z, SCR_TILT = 94.0, 178.0, 12.0   # info screen glass centre and lean back


def unit(az, el):
    a, e = math.radians(az), math.radians(el)
    return (math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e))


def build_shop():
    m = Model("shop", "Shop droid")
    RB, TOP, RH, W = S_RB, S_TOP, S_RH, WALL
    RI = RB - W
    lower_common(m, cyl_z(S_DECK_R, DECK0, DECK1), cyl_z(RI - 0.4, SHELF0, SHELF1))

    # --- body: one round shell with a soft bottom edge, split at the belt -------------------------------------
    # Rounded at the bottom and the top. At the top the wall thickens into a solid rolled rim round the tray,
    # so it prints upright with no overhang; a ledge inside carries the tray floor.
    outer = cyl_z(RB, DECK0, TOP + RIM_H).faces("<Z").edges().fillet(S_FILLET).faces(">Z").edges().fillet(S_FILLET)
    inner = cyl_z(RI, DECK0 + W, TOP - 4).faces("<Z").edges().fillet(S_FILLET - W)
    inner = inner.union(cyl_z(TRAY_LEDGE, TOP - 5, TOP + 1)).union(cyl_z(TRAY_R, TOP, TOP + RIM_H + 1))
    shell = outer.cut(inner).cut(cyl_z(S_DECK_R + 0.5, DECK0 - 1, DECK0 + W + 1))
    posts = [rbox(a, RI - 8, RB + 8, 10, SLOT0 - 1, SLOT1 + 1) for a in (60.0, 180.0, 300.0)]
    shell = shell.cut(slot_cutter(posts))
    lower = shell.intersect(box(-300, 300, -300, 300, 0, BAND[0]))
    m.add("shell_lower", "Lower body: the skirt round the wheels and battery", "body", lower, CREAM, "print", "ASA",
          note="250 mm across: just fits the X1C bed.", ex=(0, 0, -20))
    band = shell.intersect(box(-300, 300, -300, 300, BAND[0], S_BELT[0]))
    (rb0, zb0), (rb1, zb1), wt = WIN
    band = band.union(ring_z(RI + 0.1, rb0 - wt - 1.5, BAND[0], zb0)).union(ring_z(RI + 0.1, rb1 - wt - 0.4, zb1, zb1 + 3))   # lips that hold it
    m.add("lidar_band", "Lidar band: a dark ring with the lidar's window and three thin posts", "body", band, CHAR, "print", "ASA",
          note="Printed dark so the window, the posts and the dark inside read as one stripe under the belt.", ex=(0, 0, 20))
    # The window: a strip of 1 mm IR-pass smoked polycarbonate, cut flat as an arc and rolled into a shallow cone
    # leaning out 10 degrees, so the lidar's own light reflects off it downward instead of straight back in.
    win = (cq.Workplane("XZ").polyline([(rb0, zb0), (rb1, zb1), (rb1 - wt, zb1), (rb0 - wt, zb0)]).close()
           .revolve(360, (0, 0, 0), (0, 1, 0)))
    m.add("lidar_window", "Lidar window: 1 mm IR-pass smoked polycarbonate strip, rolled into a 10 degree cone. A TEST until the lidar is tried through it",
          "sensors", win, (0.07, 0.07, 0.09), mass=15, ex=(0, 0, 20),
          note="The lidar works at 905 nm; Slamtec asks to be contacted before covering it. If range or noise suffer, leave it out.")
    m.parts[-1]["window"] = True
    for d in m.parts:
        if d["name"] == "lidar_shelf":
            d["color"] = CHAR                                                 # dark inside the window too

    # --- upper body: a chest door that swings down to show the info screen ---------------------------------------
    # The door is a piece of the wall, hinged on a steel pin just outside the wall under the opening. It swings
    # down 90 degrees into a little level shelf. A micro servo inside turns it through a pinion and a gear on the
    # door's middle knuckle. The screen stays fixed behind the opening, so its cable never moves.
    HX, HZ = HINGE
    hp0, hp1 = (HX, 0.0, HZ), (HX, 1.0, HZ)
    up = shell.intersect(box(-300, 300, -300, 300, S_BELT[1], 400))
    up = up.cut(sector(RB + 5, -HATCH_A, HATCH_A, HATCH_Z[0], HATCH_Z[1]))          # the chest opening
    up = up.cut(cyl_y(5.4, -8.5, 8.5, x=HX, z=HZ)).cut(box(119, 127, -8.5, 8.5, HZ - 5.4, HATCH_Z[0]))   # room for the door knuckle
    up = up.cut(cyl_y(GEAR_R + 1.2, 0.5, 8.5, x=HX, z=HZ))                          # and for its gear
    up = up.cut(cyl_y(1.6, -25, 25, x=HX, z=HZ))
    knuckles = None
    for y0, y1 in ((9.1, 24.0), (-24.0, -9.1)):                                     # the body's two knuckles
        k = cyl_y(3.5, y0, y1, x=HX, z=HZ).union(box(121.5, HX, y0, y1, HZ - 3.5, HZ + 1))
        knuckles = k if knuckles is None else knuckles.union(k)
    knuckles = knuckles.cut(cyl_y(1.6, -25, 25, x=HX, z=HZ))
    knuckles = knuckles.cut(up)
    SPK_AZ = -78.0
    grille = None
    for j in range(-3, 4):                                                    # grille over the speaker, right side
        for k in range(-3, 4):
            if j * j + k * k <= 10:
                g = cyl_x(1.8, RB - 15, RB + 5, y=6 * j, z=180 + 6 * k)
                grille = g if grille is None else grille.union(g)
    up = up.cut(grille.rotate((0, 0, 0), (0, 0, 1), SPK_AZ))
    BUT = (("talk", "Talk button: green 24 mm arcade, starts listening", GREEN, 196.0),
           ("home", "Home button: blue 24 mm arcade, goes back to the dock", BLUE, 162.0))
    BA = -48.0
    for _, _, _, z in BUT:
        up = up.cut(radial_cyl(12.8, BA, z, RI - 5, RB + 5))
    for base in (128.0, -128.0):                                              # vents by the Jetson, at the back
        for k in range(-4, 5):
            up = up.cut(rbox(base + 4 * k, RI - 5, RB + 5, 3, 140, 172))
    up = up.cut(rbox(180, RI - 5, RB + 5, 13.2, 190.4, 209.6)).cut(radial_cyl(6.0, 205, 200, RI - 5, RB + 5))
    up = up.cut(radial_cyl(11.0, 155, 200, RI - 5, RB + 5))
    m.add("shell_upper", "Upper body: chest opening and hinge knuckles, buttons and speaker on the right, vents, back panel", "body", up, CREAM, "print", "ASA",
          note="250 x 250 x 100 mm: just fits the X1C bed.", ex=(0, 0, 120))
    belt = ring_z(RB + 1.2, RI, *S_BELT).cut(cyl_y(GEAR_R + 1.2, 0.5, 8.5, x=HX, z=HZ))
    m.add("belt", "Orange belt: the joint ring between the lower and upper body", "body", belt, ORANGE, "print", "ASA", ex=(0, 0, 60))
    m.add("upper_floor", "Upper floor: Jetson", "body", cyl_z(RI - 0.4, FLOOR0, FLOOR1).cut(cyl_z(10, FLOOR0 - 1, FLOOR1 + 1, 60, 0)),
          PETG, "print", "PETG", ex=(0, 0, 100))
    m.add("jetson_standoffs", "Jetson standoffs (hole pattern a GUESS)", "body", jetson_standoffs(-60, 0, FLOOR1), PETG, "print", "PETG", ex=(0, 0, 100))
    m.add("jetson", "Jetson Orin Nano Super dev kit (outline), fan by the back vents", "brain", jetson_at(-60, 0, FLOOR1 + 4), (0.12, 0.13, 0.14), mass=200, ex=(0, 0, 100))
    m.add("speaker", "50 mm speaker on the right side: beeps, chirps and its voice", "brain",
          speaker_x(RB - 5.5, 0, 180).rotate((0, 0, 0), (0, 0, 1), SPK_AZ), BLACK, mass=60, ex=(20, -60, 140))
    for nm, lab, col, z in BUT:
        b = radial_cyl(14.0, BA, z, RB + 0.3, RB + 3).union(radial_cyl(11.0, BA, z, RB + 3, RB + 7.5))
        b = b.union(radial_cyl(12.4, BA, z, RI - 24, RB + 0.3))
        m.add(f"button_{nm}", lab + " (lit inside)", "brain", b, col, mass=18, ex=(40, -40, 140))

    # The info screen stands fixed behind the opening, leaning back 12 degrees so it faces up at you. Local frame:
    # u = depth (0 = glass, negative behind), v = up the screen, centre of the glass at (SCR_X, 0, SCR_Z).
    def scr(wp):
        return wp.rotate((0, 0, 0), (0, 1, 0), -SCR_TILT).translate((SCR_X, 0, SCR_Z))
    sw, sh, st = SCREEN5
    m.add("screen", "Info screen: 5 in 800 x 480 (HDMI; DP adapter on the Jetson). Size a GUESS until picked", "brain",
          scr(box(-st, 0, -sw / 2, sw / 2, -sh / 2, sh / 2)), GLASS, mass=110, ex=(60, 0, 40))
    stand = scr(box(-st - 3, -st, -sw / 2, sw / 2, -sh / 2, sh / 2))
    for y0 in (42.0, -52.0):
        stand = stand.union(box(76, 86, y0, y0 + 10, FLOOR1, 150))
    m.add("screen_stand", "Screen stand: back plate and two legs to the floor", "body", stand, PETG, "print", "PETG", ex=(30, 0, 40))
    m.add("screen_on", "What the screen shows: lit, for battery, task, what it heard", "brain",
          scr(box(0.0, 0.1, -SCREEN5_VIEW[0] / 2, SCREEN5_VIEW[0] / 2, -SCREEN5_VIEW[1] / 2 + 4, SCREEN5_VIEW[1] / 2 + 4)),
          (0.55, 0.78, 0.98), "show", note="The screen lit up. Not a part.", ex=(60, 0, 40))

    # The door, its pin, and what turns it.
    door = ring_z(RB, RI, HATCH_Z[0] + 0.6, HATCH_Z[1] - 0.6).intersect(sector(RB + 5, -HATCH_A + 0.3, HATCH_A - 0.3, 100, 250))
    door = door.union(cyl_y(3.5, -8.0, 8.0, x=HX, z=HZ)).union(box(RI, HX, -8.0, 8.0, HZ, HATCH_Z[0] + 1.5))
    gear = cyl_y(GEAR_R, 1.0, 8.0, x=HX, z=HZ).intersect(box(HX - GEAR_R - 1, HX, 1.0, 8.0, HZ - GEAR_R - 1, HZ))   # the quarter that meshes
    door = door.union(gear).cut(cyl_y(1.6, -9, 9, x=HX, z=HZ))
    m.add("chest_door", "Chest door: swings down into a little shelf", "body", door, DOOR_COL, "print", "ASA",
          note="Hinged on a 3 mm steel pin; its middle knuckle carries a gear quarter (pitch circle drawn, teeth not).", ex=(60, 0, 40))
    m.add("hinge_knuckles", "Hinge knuckles, screwed to the wall under the opening", "body", knuckles, CREAM, "print", "ASA", ex=(60, 0, 40))
    m.add("hinge_pin", "Hinge pin: 3 mm steel rod, 50 mm", "body", cyl_y(1.5, -25, 25, x=HX, z=HZ), METAL, mass=3, ex=(60, 0, 40))
    PX = HX - GEAR_R - PINION_R                                                # pinion centre, meshing with the door gear
    m.add("door_pinion", "Door pinion on the servo horn (pitch circle drawn)", "drive", cyl_y(PINION_R, 1.0, 9.0, x=PX, z=HZ), PETG, "print", "PETG", ex=(30, 0, 40))
    l0, l1 = PX - SERVO9[0] + 5.9, PX + 5.9                                  # shaft 5.9 mm from one end (GUESS)
    servo = box(l0, l1, 9.0, 9.0 + SERVO9[2], HZ - SERVO9[1] / 2, HZ + SERVO9[1] / 2)
    servo = servo.union(box(l0 - 4.85, l1 + 4.85, 13.5, 16.0, HZ - SERVO9[1] / 2, HZ + SERVO9[1] / 2))
    m.add("door_servo", "Door servo: MG90S micro servo on its side; 150 degrees of horn opens the door 90", "drive", servo, (0.15, 0.25, 0.55), mass=14, ex=(30, 0, 40))
    cradle = box(l0 - 6.5, l0 - 0.2, 16.2, 21.0, FLOOR1, HZ + SERVO9[1] / 2).union(box(l1 + 0.2, l1 + 5.1, 16.2, 20.0, FLOOR1, HZ + SERVO9[1] / 2))
    m.add("servo_cradle", "Servo cradle: two posts on the floor, the tabs screw to them", "body", cradle, PETG, "print", "PETG", ex=(30, 0, 40))
    m.add("open_door", f"Chest door, open: swung down {DOOR_OPEN:.0f} degrees into a shelf", "body",
          door.rotate(hp0, hp1, DOOR_OPEN), DOOR_COL, "show", note="Where it goes when open. Not a second part.", ex=(60, 0, 40))
    m.door_moves = [("chest_door", door, hp0, hp1, DOOR_OPEN)]
    m.add("power_switch", "Power switch, on the back", "power",
          rbox(180, 95, RI - 0.1, 13, 190.5, 209.5).union(rbox(180, RB, RB + 2, 17, 188.5, 211.5)), BLACK, mass=6, ex=(-50, 0, 140))
    m.add("dc_jack", "DC jack, on the back", "power", radial_cyl(5.5, 205, 200, 97, RI - 0.1).union(radial_cyl(7.5, 205, 200, RB, RB + 2)), METAL, mass=5, ex=(-50, 0, 140))
    m.add("estop", "Emergency stop, on the back", "power", radial_cyl(10.5, 155, 200, 85, RB + 0.5).union(radial_cyl(18, 155, 200, RB + 0.5, RB + 16)),
          (0.8, 0.1, 0.08), mass=40, ex=(-50, 0, 140))

    # --- the tray round the head: dark floor, cream lip, magnets underneath -------------------------------------
    PIN = (0.0, -66.0)
    top = cyl_z(TRAY_R, TOP, TOP + 4).cut(cyl_z(30, TOP - 1, TOP + 5)).cut(cyl_z(7.5, TOP - 1, TOP + 5, *PIN))
    m.add("tray", "Parts tray floor, inside the rounded rim", "body", top, CHAR, "print", "ASA",
          note=f"A {TRAY_R - RH:.0f} mm wide ring, {RIM_H - 4:.0f} mm deep at the rim, for nuts, bolts and sockets. Magnets underneath hold steel.", ex=(0, 0, 180))
    mags = None
    for k in range(6):
        x, y = polar(102.0, 30 + 60 * k)
        c = cyl_z(10.0, TOP - 3, TOP, x, y)
        mags = c if mags is None else mags.union(c)
    m.add("tray_magnets", "Six 20 x 3 mm magnets glued under the tray", "body", mags, METAL, mass=6 * 7, ex=(0, 0, 160))

    # --- head drive: round turntable bearing, ring gear in the dome base, small gearmotor under the tray ----------
    m.add("head_motor", "Head motor: N20 gearmotor with encoder", "drive", box(-6, 6, PIN[1] - 5, PIN[1] + 5, TOP - 30, TOP), METAL, mass=12, ex=(0, -40, 180))
    m.add("head_pinion", "Head pinion", "drive", cyl_z(6, TOP + 4.5, TOP + 11.5, *PIN), PETG, "print", "PETG", ex=(0, -40, 200))
    m.add("head_bearing", "Turntable bearing, about 104 mm round (GUESS until picked)", "drive", ring_z(52, 34, TOP + 4, TOP + 12), METAL, mass=120, ex=(0, 0, 200))
    Z = TOP + 25                                  # the head stands on a 14 mm orange neck above the tray lip
    base = cyl_z(RH, Z - 3, Z).cut(cyl_z(25, Z - 4, Z + 1))
    base = base.union(ring_z(80, 72.5, TOP + 4.5, Z - 3)).union(ring_z(RH, RH - W, TOP + 5, Z - 3))
    m.add("dome_base", "Neck: ring gear inside, orange collar outside", "body", base, ORANGE, "print", "PETG", ex=(0, 0, 230))

    # --- dome head ---------------------------------------------------------------------------------------------
    C = (0.0, 0.0, Z)
    de, dl, ds = unit(0, 24), unit(-37, 30), unit(35, 34)
    dome = sphere(RH, C).intersect(box(-200, 200, -200, 200, Z, 400)).cut(sphere(RH - W, C))
    dome = dome.cut(along(33.2, de, C, 60, 120)).cut(along(14.2, dl, C, 60, 120)).cut(along(6.2, ds, C, 60, 120))
    for k in range(4):
        x, y = polar(MIC_RING, 90 * k)
        dome = dome.cut(cyl_z(1.2, Z + 70, Z + 100, x, y))
    zi = Z + math.sqrt((RH - W) ** 2 - 44.0 ** 2) + 1.0
    for k in range(4):
        x, y = polar(44.0, 45 + 90 * k)
        dome = dome.union(cyl_z(2.5, Z + 60 + 1.6, zi, x, y))
    m.add("dome", "Dome head: turns about +-170 degrees", "body", dome, CREAM, "print", "ASA",
          note="196 mm across: fits the X1C bed whole, printed top up.", ex=(0, 0, 260))
    bezel = along(33.0, de, C, RH - 12, RH + 6).cut(along(24.6, de, C, RH - 13, RH + 7))
    m.add("eye_bezel", "Eye barrel: the dark ring round the big eye", "body", bezel, (0.10, 0.10, 0.11), "print", "ASA", ex=(50, 0, 270))
    m.add("eye_iris", "Eye iris: frosted blue diffuser over the LED ring", "body",
          along(24.4, de, C, RH - 4.4, RH - 1.5).cut(along(8.2, de, C, RH - 5, RH - 1)), LIGHT_BLUE, "print", "PETG",
          note="Print in translucent PETG. The ring behind it lights it any colour: blink, squint, look happy or worried.", ex=(70, 0, 270))
    m.add("eye_leds", "LED ring behind the iris: 16 x WS2812B, 44 mm", "brain",
          along(22.0, de, C, RH - 6, RH - 4.4).cut(along(11.0, de, C, RH - 7, RH - 4)), PCB, mass=4, ex=(70, 0, 270))
    m.add("camera", "Camera: IMX219 160 deg, the pupil of the eye", "sensors",
          along(7.0, de, C, RH - 13, RH - 0.5).union(along(13.0, de, C, RH - 14.5, RH - 13)), BLACK, mass=6, ex=(70, 0, 270))
    m.add("lamp_housing", "Work lamp cup", "body", along(14.0, dl, C, RH - 10, RH + 4).cut(along(10.6, dl, C, RH - 8.5, RH + 5)), ORANGE, "print", "ASA", ex=(40, -40, 270))
    m.add("lamp_led", "Work lamp: 3 W warm-white LED on an aluminium star", "brain", along(10.0, dl, C, RH - 8.5, RH - 6.5), METAL, mass=4, ex=(40, -40, 270))
    m.add("lamp_lens", "Work lamp lens: lights wherever it looks", "brain", along(10.4, dl, C, RH + 1, RH + 2.5), LAMP_WARM, mass=2, ex=(40, -40, 270))
    m.add("status_light", "Status light: orange, blinks while it thinks", "brain", along(6.0, ds, C, RH - 8, RH + 3), ORANGE, mass=2, ex=(40, 40, 270))
    m.add("mic_array", "XVF3800 mic array in the top of the dome", "sensors", mic_board(0, 0, Z + 60), PCB, mass=30, ex=(0, 0, 290))

    # --- charging and the dock -----------------------------------------------------------------------------
    pl = None
    for s in (1, -1):
        a = 180 + 12.0 * s
        p = ring_z(RB + 0.6, RB, 40, 54).intersect(sector(RB + 5, a - 3.0, a + 3.0, 39, 55))
        pl = p if pl is None else pl.union(p)
    m.add("charge_plates", "Charge plates on the back", "power", pl, COPPER, mass=4, ex=(-50, 0, 0))
    DRI = RB + 1.5
    wall = ring_z(DRI + 6, DRI, 0, 105).intersect(sector(DRI + 12, 125, 235, -1, 106)).union(box(-DRI - 80, -DRI - 2, -100, 100, 0, 5).cut(cyl_z(DRI, -1, 6)))
    m.add("dock_wall", "Dock: curved wall and floor plate", "dock", wall, CHAR, "print", "ASA", ex=(-150, 0, 0))
    m.add("dock_tower", "Dock tag tower", "dock", box(-DRI - 18, -DRI - 12, -55, 55, 5, 350), CHAR, "print", "ASA", ex=(-190, 0, 0))
    m.add("dock_tag", "AprilTag, 80 mm", "dock", box(-DRI - 12, -DRI - 11.6, -40, 40, 260, 340), WHITE, mass=2, ex=(-190, 0, 0))
    sp = None
    for s in (1, -1):
        q = rbox(180 + 12.0 * s, RB + 0.7, DRI - 0.4, 8, 43, 51)
        sp = q if sp is None else sp.union(q)
    m.add("dock_contacts", "Dock spring contacts", "dock", sp, COPPER, mass=6, ex=(-150, 0, 0))
    sup = dict(wheels=[(0, LW_Y), (0, -LW_Y)], front=(CASTER_X, 0), rear=(-CASTER_X, 0))
    return m, sup, (0.0, 0.0), LIDAR_Z + LIDAR_PLANE, MOTOR_RPM / 60 * math.pi * 2 * LW_R / 1000


# ---------------------------------------------------------------------------
# Tread friend (2026-12-06): a friend for the shop droid. The owner showed a tracked droid with a frustum head on a
# frustum neck; we take those ideas, not its paint or panels: our own sibling colours (orange head, cream body,
# dark lidar band), two lens eyes that are both cameras (the Pi 5 has two camera ports, so it can judge depth),
# chunky buttons on the front deck. His job since the arm moved to the tool rover (2026-12-06): shop cameraman and
# air watch. Tracks take him over cords, hoses and creeper wheels; he follows you and films builds and time-lapses
# for the build log, and on rounds he sniffs for CO from a running engine and fuel or solvent vapour.
# ---------------------------------------------------------------------------
HEAD_ORANGE = (0.94, 0.55, 0.24)
T_TX, T_TZ, T_TRO, T_TRI = 95.0, 37.0, 34.0, 29.0      # track: sprocket/idler x, axle z, belt outer and inner radius
T_TY0, T_TY1 = 84.0, 116.0                              # track belt across Y
T_HULL = (244.0, 160.0, 8.0, 10.0, 82.0)                # hull: length, width, corner radius, bottom, top
T_DECK = (250.0, 232.0, 30.0, 82.0, 86.0)               # deck over hull and tracks (fits the bed)
T_NECK = (80.0, 92.0, 86.0, 176.0)                      # neck frustum: bottom r, top r, bottom z, top z
T_HEAD = (115.0, 86.0, 191.0, 301.0)                    # head frustum: bottom r, top r, bottom z, top z
T_SLOT = (105.0, 124.0)                                 # lidar window in the neck


def cone(r0, r1, z0, z1):
    return cq.Workplane("XY").add(cq.Solid.makeCone(r0, r1, z1 - z0, cq.Vector(0, 0, z0), cq.Vector(0, 0, 1)))


def build_tread():
    m = Model("tread", "Tread friend")
    W = WALL
    HL, HW, HR, HZ0, HZ1 = T_HULL
    FL = HZ0 + 4.0                                       # hull floor top

    # --- hull and deck ------------------------------------------------------------------------------------------
    hull = rrect(HL, HW, HR, HZ0, HZ1).cut(rrect(HL - 2 * W, HW - 2 * W, HR - W, FL, HZ1 + 1))
    TOF = ((106.0, 50.0), (106.0, -50.0), (-108.0, 0.0))
    for x, y in TOF:
        hull = hull.cut(cyl_z(5.0, HZ0 - 1, FL + 1, x, y))
    for s in (1, -1):
        hull = hull.cut(cyl_y(4.0, min(s * 76, s * 82), max(s * 76, s * 82), x=-T_TX, z=T_TZ))
    hull = hull.cut(box(-HL / 2 - 1, -HL / 2 + W + 1, -56.6, -43.4, 56.4, 75.6)).cut(cyl_x(6.0, -HL / 2 - 1, -HL / 2 + W + 1, y=50, z=66))
    m.add("hull", "Hull between the tracks: motors, battery, Pi 5", "body", hull, CREAM, "print", "ASA",
          note="244 x 160 x 72 mm, open on top under the deck.", ex=(0, 0, -30))
    BUT = (("talk", "Talk button: green 24 mm arcade, starts listening", GREEN, 30.0),
           ("home", "Home button: blue 24 mm arcade, goes back to the dock", BLUE, -30.0))
    DL, DW, DR, DZ0, DZ1 = T_DECK
    deck = rrect(DL, DW, DR, DZ0, DZ1)
    deck = deck.edges(">Z").fillet(3.0)
    for _, _, _, y in BUT:
        deck = deck.cut(cyl_z(12.8, DZ0 - 1, DZ1 + 1, 100, y))
    deck = deck.cut(cyl_z(11.0, DZ0 - 1, DZ1 + 1, -100, 0)).cut(cyl_z(8.0, DZ0 - 1, DZ1 + 1, 0, -42))
    m.add("deck", "Deck: over the hull and both tracks, buttons in front", "body", deck, CREAM, "print", "ASA",
          note="250 x 232 mm: just fits the X1C bed.", ex=(0, 0, 40))
    for nm, lab, col, y in BUT:
        b = cyl_z(14.0, DZ1, DZ1 + 2.5, 100, y).union(cyl_z(11.0, DZ1 + 2.5, DZ1 + 7, 100, y)).union(cyl_z(10.9, 58, DZ1, 100, y))
        m.add(f"button_{nm}", lab + " (lit inside)", "brain", b, col, mass=18, ex=(0, 0, 40))
    m.add("estop", "Emergency stop on the deck, at the back", "power", cyl_z(13, 62, DZ0, -100, 0).union(cyl_z(18, DZ1, DZ1 + 16, -100, 0)),
          (0.8, 0.1, 0.08), mass=40, ex=(0, 0, 40))

    # --- tracks: a TPU belt round a rear sprocket, a front idler and two road wheels ----------------------------
    def stadium(r, z0, z1, y0, y1):
        return box(-T_TX, T_TX, y0, y1, z0, z1).union(cyl_y(r, y0, y1, x=-T_TX, z=T_TZ)).union(cyl_y(r, y0, y1, x=T_TX, z=T_TZ))
    belt = stadium(T_TRO, T_TZ - T_TRO, T_TZ + T_TRO, T_TY0, T_TY1).cut(stadium(T_TRI, T_TZ - T_TRI, T_TZ + T_TRI, T_TY0 - 1, T_TY1 + 1))
    for x in range(-90, 91, 12):
        belt = belt.union(box(x - 2, x + 2, T_TY0 + 2, T_TY1 - 2, T_TZ + T_TRO, T_TZ + T_TRO + 3))
        belt = belt.union(box(x - 2, x + 2, T_TY0 + 2, T_TY1 - 2, T_TZ - T_TRO - 3, T_TZ - T_TRO))
    TZ = T_TZ                                                                # bottom cleats stand on the floor
    face = 73.6
    for side, sgn in (("left", 1), ("right", -1)):
        f = (lambda w: w) if sgn > 0 else mirror_y
        m.add(f"track_{side}", f"Track, {side}: TPU belt with cleats, 32 mm wide", "drive", f(belt), TPU, "print", "TPU", ex=(0, 60 * sgn, 0),
              note="A 580 mm loop: print it as pinned TPU links (any length fits the bed), or buy a rubber track this size.")
        spr = cyl_y(T_TRI - 1, T_TY0 + 2, T_TY1 - 2, x=-T_TX, z=TZ).cut(cyl_y(SHAFT_R + 0.1, T_TY0, T_TY1, x=-T_TX, z=TZ))
        for k in range(12):
            a = math.radians(30 * k)
            spr = spr.cut(cyl_y(2.2, T_TY0 + 1, T_TY1 - 1, x=-T_TX + (T_TRI - 1) * math.cos(a), z=TZ + (T_TRI - 1) * math.sin(a)))
        m.add(f"sprocket_{side}", f"Drive sprocket, {side}", "drive", f(spr), CHAR, "print", "PETG", ex=(0, 50 * sgn, 0))
        m.add(f"idler_{side}", f"Front idler, {side}", "drive", f(cyl_y(T_TRI - 1, T_TY0 + 2, T_TY1 - 2, x=T_TX, z=TZ)), CHAR, "print", "PETG", ex=(0, 50 * sgn, 0))
        rw = cyl_y(21.0, T_TY0 + 4, T_TY1 - 4, x=-32, z=3 + 5 + 21).union(cyl_y(21.0, T_TY0 + 4, T_TY1 - 4, x=32, z=3 + 5 + 21))
        m.add(f"road_wheels_{side}", f"Road wheels, {side}", "drive", f(rw), CHAR, "print", "PETG", ex=(0, 50 * sgn, 0))
        mot = motor_left(face, TZ).translate((-T_TX, 0, 0))
        m.add(f"motor_{side}", f"Gearmotor {side}: 25GA370 12 V with encoder, drives the rear sprocket", "drive", f(mot), METAL, mass=100, ex=(0, 30 * sgn, 0))
        m.add(f"motor_bracket_{side}", f"Motor bracket, {side}", "drive", f(bracket_left(face, TZ, FL).translate((-T_TX, 0, 0))), PETG, "print", "PETG", ex=(0, 30 * sgn, 0))

    # --- inside the hull ----------------------------------------------------------------------------------------
    for nm, sgn in (("front", 1), ("rear", -1)):
        f = (lambda w: w) if sgn > 0 else mirror_x
        cells, holder = cells_pair_y(8.0, FL)
        m.add(f"cells_{nm}", f"Battery cells, {nm} pair (2 of the 4S 32700 pack)", "power", f(cells), CELL, mass=2 * 142, ex=(60 * sgn, 0, 20))
        m.add(f"battery_holder_{nm}", f"Battery cradle, {nm}", "power", f(holder), PETG, "print", "PETG", ex=(60 * sgn, 0, 20))
    MF = 50.0
    m.add("mid_floor", "Middle floor over the battery: Pi 5 and power boards", "body", rrect(188, 152, 15, MF, MF + 3, cx=18), PETG, "print", "PETG", ex=(0, 0, 60))
    PX0 = -50.0                                          # Raspberry Pi 5 8GB with its active cooler
    so = None
    for sx in (-1, 1):
        for sy in (-1, 1):
            c = cyl_z(3.0, MF + 3, MF + 7, PX0 + 3.5 + 29 + sx * 29, sy * 24.5)
            so = c if so is None else so.union(c)
    m.add("pi_standoffs", "Pi 5 standoffs (58 x 49 mm holes)", "body", so, PETG, "print", "PETG", ex=(0, 0, 60))
    m.add("pi5", "Raspberry Pi 5 8GB with active cooler: drives, films, sniffs and talks; the shop droid's Jetson or the laptop does the heavy AI over Wi-Fi",
          "brain", box(PX0, PX0 + 85, -28, 28, MF + 7, MF + 27), (0.12, 0.42, 0.22), mass=75, ex=(0, 0, 60))
    for nm, lab, b, w in (("pico", "Pi Pico 2: motors, sensors, watchdog", (82, 98, -70, -19, FL, FL + 7), 4),
                          ("motor_driver", "Dual H-bridge motor driver", (82, 98, 20, 45, FL, FL + 9), 8),
                          ("buck_5v", "5 V 5 A buck for the Pi 5", (40, 80, -72, -42, MF + 3, MF + 15), 20),
                          ("charger", "LiFePO4 4S charger board", (50, 90, 36, 72, MF + 3, MF + 18), 30)):
        m.add(nm, lab, "power", box(*b), PCB, mass=w, ex=(0, 0, 20))
    for k, (x, y) in enumerate(TOF):
        m.add(f"tof_{k}", "Cliff sensor: VL53L1X looking down", "sensors", cbox(x, y, FL + 1.5, 13, 18, 3), PCB, mass=2, ex=(0, 0, 20))
    m.add("power_switch", "Power switch, on the back", "power",
          box(-HL / 2 + W, -HL / 2 + W + 24, -56.5, -43.5, 56.5, 75.5).union(box(-HL / 2 - 2, -HL / 2, -58.5, -41.5, 54.5, 77.5)), BLACK, mass=6, ex=(-50, 0, 0))
    m.add("dc_jack", "DC jack, on the back", "power", cyl_x(5.5, -HL / 2 + W, -HL / 2 + W + 20, y=50, z=66).union(cyl_x(7.5, -HL / 2 - 2, -HL / 2, y=50, z=66)), METAL, mass=5, ex=(-50, 0, 0))
    m.add("charge_plates", "Charge plates on the back, between the tracks", "power",
          box(-HL / 2 - 0.6, -HL / 2, 24, 32, 26, 40).union(box(-HL / 2 - 0.6, -HL / 2, -32, -24, 26, 40)), COPPER, mass=4, ex=(-50, 0, 0))

    # --- neck: a frustum widening upward, the lidar inside behind a dark band and a smoked window ---------------
    NR0, NR1, NZ0, NZ1 = T_NECK
    k = (NR1 - NR0) / (NZ1 - NZ0)
    rin = lambda z: NR0 - W + (z - NZ0) * k
    neck = cone(NR0, NR1, NZ0, NZ1).cut(cone(NR0 - W, NR1 - W, NZ0 - 0.01, NZ1 + 0.01))
    posts = [rbox(a, 60, 100, 8, T_SLOT[0] - 1, T_SLOT[1] + 1) for a in (60.0, 180.0, 300.0)]
    cut = box(-200, 200, -200, 200, *T_SLOT)
    for p in posts:
        cut = cut.cut(p)
    neck = neck.cut(cut)
    for j in range(-3, 4):
        for kk in range(-3, 4):
            if j * j + kk * kk <= 10:
                neck = neck.cut(cyl_x(1.8, 70, 100, y=6 * j, z=150 + 6 * kk)).cut(cyl_x(1.8, -100, -70, y=6 * j, z=150 + 6 * kk))
    B0, B1 = 102.0, 128.0
    (wr0, wz0), (wr1, wz1), wt = (79.6, T_SLOT[0]), (82.27, T_SLOT[1]), 1.0
    band = neck.intersect(box(-200, 200, -200, 200, B0, B1))
    band = band.union(ring_z(rin(T_SLOT[0]) + 0.1, wr0 - wt - 1.5, B0, wz0)).union(ring_z(rin(wz1 + 3) + 0.1, wr1 - wt - 0.4, wz1, wz1 + 3))
    m.add("neck_lower", "Neck, bottom ring", "body", neck.intersect(box(-200, 200, -200, 200, NZ0, B0)), CREAM, "print", "ASA", ex=(0, 0, 70))
    m.add("lidar_band", "Lidar band: dark ring with the window and three thin posts", "body", band, CHAR, "print", "ASA", ex=(0, 0, 80))
    m.add("neck_upper", "Neck, top: speaker grille in front, air vent behind", "body", neck.intersect(box(-200, 200, -200, 200, B1, NZ1)), CREAM, "print", "ASA", ex=(0, 0, 90))
    win = (cq.Workplane("XZ").polyline([(wr0, wz0), (wr1, wz1), (wr1 - wt, wz1), (wr0 - wt, wz0)]).close().revolve(360, (0, 0, 0), (0, 1, 0)))
    m.add("lidar_window", "Lidar window: 1 mm IR-pass smoked polycarbonate cone, 8 degrees. A TEST until the lidar is tried through it",
          "sensors", win, (0.07, 0.07, 0.09), mass=10, ex=(0, 0, 80))
    m.parts[-1]["window"] = True
    m.add("lidar", "Lidar: RPLIDAR C1 on the deck, inside the neck", "sensors", lidar_at(0, 0, DZ1), (0.18, 0.19, 0.21), mass=110, ex=(0, 0, 60))
    m.add("speaker", "50 mm speaker behind the neck grille", "brain", speaker_x(80.0, 0, 150), BLACK, mass=60, ex=(40, 0, 90))
    m.add("air_board", "Air watch board behind the rear vent: CO (electrochemical), fuel and solvent vapour (SGP41), temperature, humidity (GUESS until picked)",
          "sensors", box(-82, -74, -15, 15, 138, 162), PCB, mass=10, ex=(-40, 0, 90))
    PIN = (0.0, -66.0)
    m.add("neck_top", "Neck top plate: carries the head bearing", "body",
          cyl_z(NR1, NZ1, NZ1 + 4).cut(cyl_z(25, NZ1 - 1, NZ1 + 5)).cut(cyl_z(7.5, NZ1 - 1, NZ1 + 5, *PIN)), CREAM, "print", "ASA", ex=(0, 0, 100))
    m.add("head_motor", "Head motor: N20 gearmotor with encoder", "drive", box(-6, 6, PIN[1] - 5, PIN[1] + 5, NZ1 - 30, NZ1), METAL, mass=12, ex=(0, -40, 100))
    m.add("head_pinion", "Head pinion", "drive", cyl_z(6, NZ1 + 4.5, NZ1 + 11.5, *PIN), PETG, "print", "PETG", ex=(0, -40, 120))
    m.add("head_bearing", "Turntable bearing, about 104 mm round (GUESS until picked)", "drive", ring_z(52, 34, NZ1 + 4, NZ1 + 12), METAL, mass=120, ex=(0, 0, 120))

    # --- head: a frustum narrowing upward, turns on the neck ------------------------------------------------------
    HB0, HB1, HZb, HZt = T_HEAD
    hb = cyl_z(HB0 - 3, NZ1 + 12, HZb).cut(cyl_z(25, NZ1 + 11, HZb + 1))
    hb = hb.union(ring_z(80, 72.5, NZ1 + 4.5, NZ1 + 12)).union(ring_z(NR1 + 3, NR1 + 0.6, NZ1 + 4.5, NZ1 + 12))
    m.add("head_base", "Head floor: ring gear and a skirt over the bearing", "body", hb, CREAM, "print", "PETG", ex=(0, 0, 140))
    outer = cone(HB0, HB1, HZb, HZt).faces(">Z").edges().fillet(12.0)
    inner = cone(HB0 - 2.5, HB1 - 2.5, HZb - 1, HZt - W).faces(">Z").edges().fillet(9.6)
    head = outer.cut(inner)
    beta = math.atan((HB0 - HB1) / (HZt - HZb))
    EZ = HZb + 60.0
    er = HB0 - (EZ - HZb) * math.tan(beta)
    eyes = []
    for nm, az in (("left", 17.0), ("right", -17.0)):
        a = math.radians(az)
        d = (math.cos(a) * math.cos(beta), math.sin(a) * math.cos(beta), math.sin(beta))
        P = (er * math.cos(a), er * math.sin(a), EZ)
        eyes.append((nm, d, P))
        head = head.cut(along(22.2, d, P, -30, 30))
    for kk in range(4):
        x, y = polar(MIC_RING, 45 + 90 * kk)
        head = head.cut(cyl_z(1.2, HZt - 10, HZt + 5, x, y))
    for kk in range(4):
        x, y = polar(44.0, 45 + 90 * kk)
        head = head.union(cyl_z(2.5, HZt - W - 7.4, HZt - W + 1, x, y))
    BR = HZb + 12.0
    m.add("head_brim", "Head brim: a cream ring round the bottom of the head", "body", head.intersect(box(-200, 200, -200, 200, HZb - 1, BR)), CREAM, "print", "ASA", ex=(0, 0, 150))
    m.add("head", "Head: turns about +-170 degrees to follow you with both eyes", "body", head.intersect(box(-200, 200, -200, 200, BR, 400)), HEAD_ORANGE, "print", "ASA",
          note="230 mm across at the bottom: just fits the X1C bed, printed top down.", ex=(0, 0, 170))

    m.add("mic_array", "XVF3800 mic array under the head top", "sensors", mic_board(0, 0, HZt - W - 9), PCB, mass=30, ex=(0, 0, 190))
    for nm, d, P in eyes:
        m.add(f"eye_bezel_{nm}", f"Eye barrel, {nm}", "body", along(22.0, d, P, -9, 5).cut(along(17.6, d, P, -10, 6)), (0.10, 0.10, 0.11), "print", "ASA", ex=(40, 0, 170))
        m.add(f"eye_iris_{nm}", f"Eye iris, {nm}: frosted blue diffuser", "body", along(17.4, d, P, -4, -1.5).cut(along(7.2, d, P, -5, -1)), LIGHT_BLUE, "print", "PETG",
              note="Translucent PETG; the LED ring behind lights it any colour.", ex=(50, 0, 170))
        m.add(f"eye_leds_{nm}", f"LED ring behind the {nm} iris: 8 x WS2812B, 32 mm", "brain", along(16.0, d, P, -5.6, -4).cut(along(9.0, d, P, -6, -3.5)), PCB, mass=3, ex=(50, 0, 170))
        m.add(f"camera_{nm}", f"Camera {nm}: Camera Module 3 Wide, the pupil. Two cameras let it judge depth; one films", "sensors",
              along(7.0, d, P, -13, -0.5).union(along(13.0, d, P, -14.5, -13)), BLACK, mass=6, ex=(50, 0, 170))

    # --- dock: flat wall with rails outside the tracks -----------------------------------------------------------
    wx = -HL / 2 - 13.0
    m.add("dock_wall", "Dock wall with rails outside the tracks", "dock",
          box(wx - 6, wx, -126, 126, 0, 70).union(box(wx - 6, -40, T_TY1 + 4, T_TY1 + 10, 0, 40)).union(box(wx - 6, -40, -T_TY1 - 10, -T_TY1 - 4, 0, 40))
          .union(box(wx - 80, wx - 6, -100, 100, 0, 5)), CHAR, "print", "ASA", ex=(-150, 0, 0))
    m.add("dock_tower", "Dock tag tower", "dock", box(wx - 24, wx - 18, -55, 55, 5, 330), CHAR, "print", "ASA", ex=(-190, 0, 0))
    m.add("dock_tag", "AprilTag, 80 mm", "dock", box(wx - 18, wx - 17.6, -40, 40, 240, 320), WHITE, mass=2, ex=(-190, 0, 0))
    m.add("dock_contacts", "Dock spring contacts (live only when it's home)", "dock",
          box(wx, -HL / 2 - 0.8, 24, 32, 29, 37).union(box(wx, -HL / 2 - 0.8, -32, -24, 29, 37)), COPPER, mass=6, ex=(-150, 0, 0))
    ty = (T_TY0 + T_TY1) / 2
    sup = dict(wheels=[(0, ty), (0, -ty)], front=(T_TX, ty), rear=(-T_TX, ty))
    return m, sup, (0.0, 0.0), DZ1 + LIDAR_PLANE, MOTOR_RPM / 60 * math.pi * 2 * (T_TRO - 2.5) / 1000


BUILD = dict(tread=build_tread, shop=build_shop,console=build_console, droid=build_droid, rover=build_rover)
if __name__ == "__main__":   # importing (ros2 export_rover.py) only defines the builders
    for key in ARGS or list(BUILD):
        print(f"== {key}", flush=True)
        m, sup, lc, lp, v = BUILD[key]()
        r = m.check(sup, lc, lp, speed=dict(top_m_s=round(v, 2), note=f"{MOTOR_RPM:.0f} rpm GUESS"), clash=CLASH)
        print(f"  {len(m.parts)} parts, {len(r['overlaps'])} overlaps", flush=True)
        for o in r["overlaps"]:
            print("   ", o, flush=True)
        print("  sizes", r["sizes"], "\n  mass", r["mass"], "\n  balance", r["balance"], "\n  lidar blocked", r["lidar"]["blocked_deg"], r["lidar"]["blocked"], flush=True)
        print("  too big for the bed:", [(b["name"], b["size"]) for b in r["bed_fit"] if not b["fits"]], flush=True)
        if hasattr(m, "door_moves") and CLASH:                   # the door's whole swing, not just shut and open
            from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
            names = {mv[0] for mv in m.door_moves}
            others = [d for d in m.parts if d["kind"] != "show" and d["group"] != "dock" and d["name"] not in names]
            hits = []
            for nm, shp, a0, a1, full in m.door_moves:
                for k in range(1, 10):
                    ang = full * k / 9
                    moved = wrapped(shp.rotate(a0, a1, ang))
                    for d in others:
                        v = volume(BRepAlgoAPI_Common(moved, d["shape"]).Shape())
                        if v > 0.5:
                            hits.append((round(ang), nm, d["name"], round(v, 1)))
            print("  moving part clashes (door swing, head tilt):", hits or "none", flush=True)
            r["door_swing_clashes"] = hits
        if hasattr(m, "arm_poses") and CLASH:                    # the arm in other poses against everything that doesn't move with it
            from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
            others = [d for d in m.parts if d["kind"] != "show" and d["group"] != "dock" and not d["name"].startswith("arm_")]
            hits = []
            for pose, shapes in m.arm_poses:
                for shp in shapes:
                    ws = wrapped(shp)
                    for d in others:
                        v = volume(BRepAlgoAPI_Common(ws, d["shape"]).Shape())
                        if v > 0.5:
                            hits.append((pose, d["name"], round(v, 1)))
            print("  arm pose clashes:", hits or "none", flush=True)
            r["arm_pose_clashes"] = hits
        n = m.write(OUT, VIEWER, step=STEP)
        print(f"  viewer file {n / 1e6:.2f} MB", flush=True)
