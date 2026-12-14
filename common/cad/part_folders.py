"""Make each droid's part folders and keep their parts lists in step with the CAD (2026-12-14).

The repo is laid out by droid, then by part of the droid:

  shop-droid/   head chest tray body drive brain power sensors dock
  tread-friend/ head neck hull tracks brain power sensors dock
  tool-rover/   head turret arm tray base drive brain power sensors dock   (+ ros2/, its ROS 2 workspace: Gazebo sim, SLAM)

Every part in build_concepts.py belongs to exactly one folder (FOLDERS below; the first pattern that
matches wins). This script builds each droid's model (geometry only, no checks, a few seconds each) and
writes the list of printed and bought parts into each folder's README.md, between the PARTS markers,
plus the folder list into the droid's README.md. Anything outside the markers is hand-written and kept.
It stops with an error if a part matches no folder or a folder gets no parts, so a new part in the CAD
can't go unlisted.

Run:  python common/cad/part_folders.py [shop tread rover]
"""
import fnmatch
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
ARGS = [a for a in sys.argv[1:] if not a.startswith("--")]
sys.argv = sys.argv[:1]                       # build_concepts reads its own arguments at import
sys.path.insert(0, HERE)

START, END = "<!-- PARTS:START", "<!-- PARTS:END -->"

# key in build_concepts.py -> (repo folder, title, [(folder, what it is, [name patterns])])
FOLDERS = {
    "shop": ("shop-droid", "Shop droid", [
        ("head", "The dome that turns: the big lens eye with its LED ring and camera, the work lamp, the mics and the head drive.",
         ["dome", "dome_base", "eye_*", "camera", "lamp_*", "status_light", "mic_array", "head_*"]),
        ("chest", "The swing-down chest door, its hinge and servo, and the info screen behind it.",
         ["chest_door", "hinge_*", "door_*", "servo_cradle", "open_door", "screen", "screen_*"]),
        ("tray", "The parts tray round the neck and its magnets.",
         ["tray", "tray_magnets"]),
        ("body", "The shells, belt, lidar band and the floors inside.",
         ["shell_*", "belt", "lidar_band", "lidar_shelf", "base_deck", "upper_floor"]),
        ("drive", "Wheels, gearmotors, brackets, casters and the motor driver.",
         ["wheel_hub_*", "tyre_*", "motor_left", "motor_right", "motor_bracket_*", "caster_*", "motor_driver"]),
        ("brain", "The computer and what it talks through: speaker, buttons, the Pico.",
         ["jetson", "jetson_standoffs", "pico", "speaker", "button_*"]),
        ("power", "Battery, charger, regulators, switch, e-stop and the charge plates.",
         ["cells_*", "battery_holder_*", "buck_boost", "charger", "power_switch", "dc_jack", "estop", "charge_plates"]),
        ("sensors", "The lidar, its smoked window and the cliff sensors.",
         ["lidar", "lidar_window", "tof_*"]),
        ("dock", "The dock it backs into to charge.",
         ["dock_*"]),
    ]),
    "tread": ("tread-friend", "Tread friend", [
        ("head", "The frustum head that turns: both lens eyes with their cameras and LED rings, the mics and the head drive.",
         ["head", "head_base", "head_brim", "eye_*", "camera_*", "mic_array", "head_motor", "head_pinion", "head_bearing"]),
        ("neck", "The frustum neck round the lidar: lidar band, speaker grille, air vent, the plate the head turns on.",
         ["neck_*", "lidar_band"]),
        ("hull", "The hull between the tracks, the deck over them and the floor inside.",
         ["hull", "deck", "mid_floor", "pi_standoffs"]),
        ("tracks", "Both tank tracks: belts, sprockets, idlers, road wheels, gearmotors and the motor driver.",
         ["track_*", "sprocket_*", "idler_*", "road_wheels_*", "motor_left", "motor_right", "motor_bracket_*", "motor_driver"]),
        ("brain", "The computer and what it talks through: speaker, buttons, the Pico.",
         ["pi5", "pico", "speaker", "button_*"]),
        ("power", "Battery, charger, regulator, switch, e-stop and the charge plates.",
         ["cells_*", "battery_holder_*", "buck_5v", "charger", "power_switch", "dc_jack", "estop", "charge_plates"]),
        ("sensors", "The lidar, its smoked window, the cliff sensors and the air watch board.",
         ["lidar", "lidar_window", "tof_*", "air_board"]),
        ("dock", "The dock it backs into to charge.",
         ["dock_*"]),
    ]),
    "rover": ("tool-rover", "Tool rover", [
        ("head", "The tilting head: both lens eyes with their cameras and LED rings, and the tilt servo.",
         ["head", "eye_*", "camera_*", "tilt_servo"]),
        ("turret", "The turret that turns head and arm together: drum, neck, yoke, bearing, ring gear, motor and the mics.",
         ["turret", "turret_bearing", "pan_*", "neck", "yoke", "mic_array"]),
        ("arm", "The arm that hands you tools: shoulder pod, servos, upper arm, forearm and claw.",
         ["shoulder_*", "arm_*", "reach_*"]),
        ("tray", "The tool tray on its back and the rim that keeps tools on.",
         ["tray", "tray_rim"]),
        ("base", "The base shells, lidar band and the floors inside.",
         ["base_*", "lidar_band", "lidar_shelf", "pi_standoffs"]),
        ("drive", "Wheels, gearmotors, brackets, casters and the motor driver.",
         ["wheel_hub_*", "tyre_*", "motor_left", "motor_right", "motor_bracket_*", "caster_*", "motor_driver"]),
        ("brain", "The computer and what it talks through: speaker, buttons, the Pico.",
         ["pi5", "pico", "speaker", "button_*"]),
        ("power", "Battery, charger, regulators, switch, e-stop and the charge plates.",
         ["battery_*", "buck_5v", "servo_buck", "charger", "power_switch", "dc_jack", "estop", "charge_plates"]),
        ("sensors", "The lidar, its smoked window and the cliff sensors.",
         ["lidar", "lidar_window", "tof_*"]),
        ("dock", "The dock it backs into to charge.",
         ["dock_*"]),
    ]),
}


def sort_parts(key, parts):
    """{folder: [part]} for one droid; every part in exactly one folder ("show" parts are viewer-only poses)."""
    out = {f: [] for f, _, _ in FOLDERS[key][2]}
    missing = []
    for p in parts:
        if p["kind"] == "show":
            continue
        for folder, _, pats in FOLDERS[key][2]:
            if any(fnmatch.fnmatchcase(p["name"], pat) for pat in pats):
                out[folder].append(p)
                break
        else:
            missing.append(p["name"])
    empty = [f for f, ps in out.items() if not ps]
    if missing or empty:
        sys.exit(f"{key}: parts in no folder {missing}, folders with no parts {empty}: fix FOLDERS in part_folders.py")
    return out


def put_block(path, title, intro, block):
    """Write block between the markers in path; make the file if it isn't there, keep everything else."""
    body = f"{START} generated by common/cad/part_folders.py; edit outside the markers -->\n{block}\n{END}\n"
    if os.path.exists(path):
        s = open(path, encoding="utf-8").read()
        a, b = s.find(START), s.find(END)
        if a < 0 or b < 0:
            sys.exit(f"{path} has no PARTS markers; add them where the list should go")
        s = s[:a] + body + s[b + len(END) + 1:]
    else:
        s = f"# {title}\n\n{intro}\n\n{body}"
    open(path, "w", encoding="utf-8", newline="\n").write(s)


def cell(t):
    return t.replace("|", "/").replace("\n", " ")


def main():
    import build_concepts as bc
    for key in ARGS or list(FOLDERS):
        repo_dir, title, folders = FOLDERS[key]
        m = bc.BUILD[key]()[0]
        by_folder = sort_parts(key, m.parts)
        index = ["| Folder | What is in it | Printed | Bought |", "|---|---|---|---|"]
        for folder, what, _ in folders:
            ps = by_folder[folder]
            n_print = sum(p["kind"] == "print" for p in ps)
            n_buy = len(ps) - n_print
            index.append(f"| [{folder}/]({folder}/) | {what} | {n_print} | {n_buy} |")
            rows = ["| Part | Print or buy | What it is |", "|---|---|---|"]
            rows += [f"| `{p['name']}` | {p['kind']} | {cell(p['label'])} |" for p in ps]
            rows += ["", f"Printed parts come out as `common/cad/out/{key}/stl/<part>.stl` after "
                         f"`python common/cad/build_concepts.py {key}`."]
            d = os.path.join(ROOT, repo_dir, folder)
            os.makedirs(d, exist_ok=True)
            put_block(os.path.join(d, "README.md"), f"{title}: {folder}", what, "\n".join(rows))
            print(f"  {repo_dir}/{folder}: {n_print} printed, {n_buy} bought")
        put_block(os.path.join(ROOT, repo_dir, "README.md"), title, "", "\n".join(index))


if __name__ == "__main__":
    main()
