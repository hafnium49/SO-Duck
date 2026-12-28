"""The whole SO-Duck as one list of parts, read from this repository's own models and documents.

Nothing here is measured on hardware: nothing has been built. Every place and size comes from one of
- hollow/robot.xml: the robot as it will be built (trunk, legs, three printed parts, the trunk's two brackets, arm, gripper, parking pad);
- stock/robot.xml: upstream's own places for the seven electronics parts in the trunk, which hollow/robot.xml leaves out,
  and crosswise/robot.xml: the Duck's neck, which comes off;
- hollow/cad: where the servos sit, and so where their plugs are and where the screws go;
- spikes/stand/stand.txt, spikes/cables/cables.json, spikes/mount_access/route.txt and spikes/handoff/handoff.json.

A part that the repository gives only a provisional place, a bare envelope or a mass point is marked `approx`,
with the reason in its note. A part without any size gets a marker, not an invented shape.

Millimetres throughout. The trunk's frame has x forward, y left and z up, with the neck socket at the origin.
"""

import csv
import hashlib
import json
import re
import sys
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for folder in ("hollow", "hollow/cad"):
    if str(ROOT / folder) not in sys.path:
        sys.path.insert(0, str(ROOT / folder))

MODEL = "hollow/robot.xml"
UPSTREAM = "stock/robot.xml"
NECK = "crosswise/robot.xml"
INPUTS = (MODEL, UPSTREAM, NECK, "hollow/cad/params.py", "hollow/cad/parts.py", "hollow/cad/stock.py", "hollow/cad/placements.json",
          "hollow/parts/neck_socket_mount.stl", "hollow/parts/elbow_to_forearm_roll.stl", "hollow/parts/forearm_roll_to_wrist.stl",
          "crosswise/park_pad.stl", "hollow/park.csv", "hollow/overhead.csv", "hollow/pickup.csv", "hollow/template/floor_template.txt", "robot/soduck/data/motions.json",
          "spikes/stand/stand.txt", "spikes/cables/cables.json", "spikes/mount_access/route.txt", "spikes/handoff/handoff.json")

GROUPS = (
    ("shell", "Duck body", "The Duck's shell and trunk frame. They stay."),
    ("legs", "Duck legs", "Both legs without their servos. They stay."),
    ("printed", "New printed parts", "The three parts, the trunk's two brackets and the parking pad that are printed for the SO-Duck."),
    ("arm", "SO-101 arm and gripper", "Stock SO-101 follower parts."),
    ("servos", "Servos", "Seventeen STS3215: ten in the legs, seven in the arm."),
    ("screws", "Screws of the new parts", "The 40 screws of hollow/BUILD.md. Shanks only: the heads are not drawn."),
    ("electronics", "Electronics in the body", "Places from upstream's CAD or provisional. The owner's Duck was bought and may differ."),
    ("wiring", "Cables and the stop", "Plugs and the arm lead's first 111 mm are computed. The rest is schematic."),
    ("links", "Connections", "Which part is wired to which (WIRING.md). Straight lines, not cable runs."),
    ("stand", "Stand and foot blocks", "The wooden stand of bring-up stages 1 to 3."),
    ("off", "Comes off the Duck", "The neck as far as the repository has its meshes. The head is not in it."),
)

ARM_SERVOS = (
    ("shoulder_yaw_case", 40, "shoulder yaw"), ("shoulder_pitch_case", 41, "shoulder pitch"), ("forearm_pitch_case", 42, "elbow"),
    ("forearm_roll_case", 43, "forearm roll"), ("wrist_flex_case", 44, "wrist flex"), ("wrist_roll_case", 45, "wrist roll"),
    ("gripper_sts3215_03a_v1", 46, "gripper"),
)
# Model body that carries each leg servo: the servo's ID and the joint it drives (WIRING.md, bus map).
LEG_SERVOS = {
    "hip_roll_assembly": (21, "left hip roll"), "left_roll_to_pitch_assembly": (22, "left hip pitch"),
    "knee_and_ankle_assembly": (23, "left knee"), "knee_and_ankle_assembly_2": (24, "left ankle"),
    "hip_roll_assembly_2": (11, "right hip roll"), "right_roll_to_pitch_assembly": (12, "right hip pitch"),
    "knee_and_ankle_assembly_3": (13, "right knee"), "knee_and_ankle_assembly_4": (14, "right ankle"),
}
DUCK_SERVO = {"wj-wk00-0123middlecase_56", "wj-wk00-0124bottomcase_45", "wj-wk00-0122topcabinetcase_95", "drive_palonier", "passive_palonier"}
# Mesh name: what it is, in plain words. The names of upstream's files are kept as part numbers.
DUCK_NAMES = {
    "body_front": "Front shell", "body_back": "Rear shell", "body_middle_bottom": "Lower shell", "body_middle_top": "Upper shell (roof)",
    "battery_pack_lid": "Battery lid", "roll_bearing": "Hip yaw bearing", "trunk_bottom": "Trunk frame, lower",
    "trunk_top": "Trunk frame, upper, with the neck socket", "roll_motor_bottom": "Hip roll servo holder, lower",
    "roll_motor_top": "Hip roll servo holder, upper", "left_roll_to_pitch": "Hip bracket, left", "right_roll_to_pitch": "Hip bracket, right",
    "left_cache": "Thigh cover, left", "right_cache": "Thigh cover, right", "leg_spacer": "Leg spacer",
    "left_knee_to_ankle_right_sheet": "Leg plate, horn side", "left_knee_to_ankle_left_sheet": "Leg plate, idler side",
    "foot_side": "Foot, side", "foot_top": "Foot, top", "foot_bottom_tpu": "Sole, TPU", "foot_bottom_pla": "Sole plate, PLA",
}
ARM_NAMES = {
    "shoulder_pitch_link": ("Shoulder bracket, printed anew: not the kit's", "Rotation_Pitch_SO101"), "shoulder_collar": ("Shoulder servo holder", "Motor_holder_SO101_Base"),
    "forearm_pitch_link": ("Upper arm", "Upper_arm_SO101"), "wrist_roll_link": ("Wrist bracket", "Wrist_Roll_Pitch_SO101"),
    "wrist_roll_follower_so101_v1": ("Gripper body with the fixed jaw", "Wrist_Roll_Follower_SO101"),
    "moving_jaw_so101_v1": ("Moving jaw", "Moving_Jaw_SO101"),
}
PRINTED = {
    "shoulder_mount": ("Neck socket mount", "neck_socket_mount", "upper_mount"),
    "forearm_roll_link": ("Elbow-to-forearm-roll link", "elbow_to_forearm_roll", "forearm_pitch_linkage"),
    "wrist_flex_link": ("Forearm-roll-to-wrist link", "forearm_roll_to_wrist", "forearm_roll_linkage"),
}
BRACKETS = {"trunk_bracket_left": ("Trunk bracket, left", 1), "trunk_bracket_right": ("Trunk bracket, right", -1)}  # hollow/robot.xml counts them into the trunk
# The seven electronics parts of upstream's trunk that hollow/robot.xml leaves out: name, and what WIRING.md calls it.
UPSTREAM_PARTS = {
    "cell": ("18650 cell", "Two in series, 7.4 V nominal."),
    "holder": ("Battery holder", "Drawn as upstream's plain block."),
    "bms": ("2S protection board", "Cuts the battery off on over-current and under-voltage."),
    "usb_c_charger": ("USB-C charger", ""),
    "power_switch": ("Power switch", ""),
    "board": ("Servo board (bus servo adapter A)", "Upstream's file is only named \"board\". Taken for the servo board from its place over the IMU."),
    "bno055": ("IMU, BNO055", "Stays where it is."),
}
MAY_DIFFER = "Place from upstream's CAD. The owner's Duck was bought and differs from upstream's in places, so this place is not confirmed."


def text(name):
    return (ROOT / name).read_text(encoding="utf-8")


def sha(name):
    return hashlib.sha256((ROOT / name).read_bytes()).hexdigest()


def numbers(words):
    return np.array([float(v) for v in words.split()])


def rotation(quat):
    w, x, y, z = np.asarray(quat, float) / np.linalg.norm(quat)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def frame(element):
    """4x4 transform of a body or geom in its parent, millimetres."""
    T = np.eye(4)
    T[:3, 3] = 1000 * numbers(element.get("pos", "0 0 0"))
    T[:3, :3] = rotation(numbers(element.get("quat", "1 0 0 0")))
    return T


def turn(axis, angle):
    """Rotation about a unit axis."""
    x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K
    return T


@lru_cache(maxsize=None)
def mesh_mm(path, scale):
    """A repository STL as (vertices, faces) in millimetres, its doubled vertices joined."""
    import trimesh

    raw = trimesh.load(ROOT / path, process=False)
    mesh = trimesh.Trimesh(np.asarray(raw.vertices) * scale, raw.faces, process=True)
    return np.asarray(mesh.vertices), np.asarray(mesh.faces)


def assets(model):
    """Mesh name to (path from the root, millimetres a unit) for a model file."""
    folder = (ROOT / model).parent
    out = {}
    for mesh in ET.fromstring(text(model)).iter("mesh"):
        path = (folder / mesh.get("file")).resolve().relative_to(ROOT).as_posix()
        out[mesh.get("name", Path(path).stem)] = (path, 1000 * float(mesh.get("scale", "1").split()[0]))
    return out


def box(low, high):
    low, high = np.asarray(low, float), np.asarray(high, float)
    v = np.array([[(low, high)[i >> k & 1][k] for k in range(3)] for i in range(8)])
    f = np.array([[0, 2, 3], [0, 3, 1], [4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4], [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5]])
    return v, f


def rod(a, b, radius, sides=16):
    """A closed cylinder from a to b."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = (b - a) / np.linalg.norm(b - a)
    u = np.cross(d, [1, 0, 0] if abs(d[0]) < 0.9 else [0, 1, 0])
    u /= np.linalg.norm(u)
    ring = np.array([np.cos(t) * u + np.sin(t) * np.cross(d, u) for t in np.arange(sides) * 2 * np.pi / sides]) * radius
    v = np.vstack([a + ring, b + ring, a, b])
    n = sides
    f = [t for i in range(n) for t in ((i, (i + 1) % n, n + i), ((i + 1) % n, n + (i + 1) % n, n + i),
                                       ((i + 1) % n, i, 2 * n), (n + i, n + (i + 1) % n, 2 * n + 1))]
    return v, np.array(f)


def marker(at, size=7.0):
    """An octahedron: a place without a size."""
    at = np.asarray(at, float)
    v = at + size * np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]])
    return v, np.array([[0, 2, 4], [2, 1, 4], [1, 3, 4], [3, 0, 4], [2, 0, 5], [1, 2, 5], [3, 1, 5], [0, 3, 5]])


class Robot:
    """The model's bodies and joints, and where they are for a posture."""

    def __init__(self):
        root = ET.fromstring(text(MODEL))
        self.bodies, self.elements = [], {}
        trunk = root.find(".//body[@name='trunk_assembly']")

        def add(element, parent):
            joint = element.find("joint")
            at = len(self.bodies)
            self.bodies.append(dict(name=element.get("name"), parent=parent, frame=frame(element) if parent >= 0 else np.eye(4),
                                    joint=joint.get("name") if joint is not None else None,
                                    axis=numbers(joint.get("axis")) if joint is not None else None,
                                    range=numbers(joint.get("range")) if joint is not None else None,
                                    grams=1000 * float(element.find("inertial").get("mass")) if element.find("inertial") is not None else 0.0))
            self.elements[element.get("name")] = element
            for child in element.findall("body"):
                add(child, at)

        add(trunk, -1)
        self.index = {b["name"]: i for i, b in enumerate(self.bodies)}
        self.joints = [b["joint"] for b in self.bodies if b["joint"]]
        self.tool = 1000 * numbers(root.find(".//site[@name='gripperframe']").get("pos"))

    def frames(self, q):
        """Each body's 4x4 in the trunk's frame, for a dict of joint angles in radians."""
        out = []
        for b in self.bodies:
            T = b["frame"] if b["parent"] < 0 else out[b["parent"]] @ b["frame"]
            if b["joint"]:
                T = T @ turn(b["axis"], q.get(b["joint"], 0.0))
            out.append(T)
        return out


def on_floor(robot, frames, planted=None):
    """The trunk's 4x4 over a level floor at z = 0 on which the left sole lies flat.

    x points to the robot's front and the origin lies under the trunk's, unless `planted` says where the left foot stands.
    """
    if planted is not None:
        return planted @ np.linalg.inv(frames[robot.index["left_foot"]])
    foot = frames[robot.index["left_foot"]]
    up = foot[:3, 2]
    x = np.array([1.0, 0, 0]) - up[0] * up
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, :3] = np.array([x, np.cross(up, x), up])
    path, scale = assets(MODEL)["foot_bottom_tpu"]
    sole = mesh_mm(path, scale)[0]
    geom = next(g for g in robot.elements["foot_assembly"].findall("geom") if g.get("mesh") == "foot_bottom_tpu")
    F = frames[robot.index["foot_assembly"]] @ frame(geom)
    T[2, 3] = -((sole @ F[:3, :3].T + F[:3, 3]) @ up).min()
    return T


def stands(robot, posture):
    """Every body's frame in the trunk's, and the trunk's over the floor. The study's postures all stand on the same two footprints."""
    frames = robot.frames(posture["q"])
    if posture.get("planted") is None:
        return frames, on_floor(robot, frames)
    return frames, on_floor(robot, frames, posture["planted"])


def postures(robot):
    """The stored postures the blueprint can show."""
    data = json.loads(text("robot/soduck/data/motions.json"))
    names, sets = data["joints"], data["sets"]

    def stored(row, jaw=0.0):
        return dict(zip(names, map(float, row)), gripper=float(jaw))

    hub = stored(sets["study"]["hub"])
    legs = {k: v for k, v in hub.items() if k in names[:10]}
    first = robot.frames(legs)
    planted = on_floor(robot, first) @ first[robot.index["left_foot"]]
    overhead = next(csv.DictReader(text("hollow/overhead.csv").splitlines()))
    parked = next(csv.DictReader(text("hollow/park.csv").splitlines()))
    rows = list(csv.DictReader(text("hollow/pickup.csv").splitlines()))
    low = min(rows, key=lambda r: (tool_height(robot, r), float(r["gripper_rad"])))
    out = [
        dict(id="assembly", name="Assembly", q={**legs, **{n: 0.0 for n in names[10:]}, "gripper": 0.0},
             note="Every arm servo at 2048, the pose in which the horns are fitted. The legs are at the stored standing posture.",
             source="hollow/BUILD.md, Indexing the horns"),
        dict(id="ready", name="Ready", q=hub, note="The hub that every stored motion starts from. The arm is in its carry posture.",
             source="robot/soduck/data/motions.json, study hub"),
        dict(id="walking", name="Walking stance", q=stored(sets["walking"]["hub"]), note="The hub for walking, near where the first walk's policy stops.",
             source="robot/soduck/data/motions.json, walking hub"),
        dict(id="parked", name="Parked", q={**legs, **{k[:-4]: float(v) for k, v in parked.items()}, "gripper": 0.0},
             note="The fixed fingertip rests on the parking pad.", source="hollow/park.csv"),
        dict(id="overhead", name="Overhead", q={**legs, **{k[:-4]: float(v) for k, v in overhead.items()}, "gripper": 0.0},
             note="The highest reach that passes on the centre line, 200 mm ahead of the trunk.", source="hollow/overhead.csv"),
        dict(id="pickup", name="Floor pickup", q={k[:-4]: float(v) for k, v in low.items() if k != "frame"}, cube=True,
             note="The grasp of the 20 mm cube, from the replay.", source="hollow/pickup.csv, frame " + low["frame"]),
    ]
    for p in out:
        p["planted"] = None if p["id"] == "walking" else planted
    return out


def cube():
    """The 20 mm test cube on the floor template: its middle, and its turn from forward in degrees."""
    lines = text("hollow/template/floor_template.txt")
    size, turned = re.search(r"cube: a (\d+) mm square turned ([-+\d.]+) deg", lines).groups()
    middle = re.search(r"cube:.*?centre +x +([-\d.]+), y +([-\d.]+)", lines, re.S).groups()
    return float(size), [float(v) for v in middle], float(turned)


def tool_height(robot, row):
    frames = robot.frames({k[:-4]: float(v) for k, v in row.items() if k != "frame"})
    T = on_floor(robot, frames) @ frames[robot.index["gripper"]]
    return round(float((T @ np.r_[robot.tool, 1])[2]), 2)


def grams(value):
    return f"{value:.1f} g" if value < 100 else f"{value:.0f} g"


def screws():
    """(what, head end, tip) of every screw of the new printed parts, in its body's frame, and the thread.

    The seats of the heads are found on the printed parts' own meshes: a ray beside each screw's axis, inside the head's recess.
    """
    import build_parts
    import params
    import parts
    import trimesh

    servo = build_parts.servo_frames()
    meshes = {name: trimesh.load(ROOT / f"hollow/parts/{name}.stl") for name in ("neck_socket_mount", "elbow_to_forearm_roll", "forearm_roll_to_wrist", *BRACKETS)}

    def seated(part, at, inward, radius):
        """Where a head coming along `inward` onto the axis through `at` meets plastic."""
        d = np.asarray(inward, float) / np.linalg.norm(inward)
        u = np.cross(d, [1, 0, 0] if abs(d[0]) < 0.9 else [0, 1, 0])
        u /= np.linalg.norm(u)
        start = np.asarray(at, float) + radius * u
        hits = meshes[part].ray.intersects_location([start], [d], multiple_hits=True)[0]
        return np.asarray(at, float) + d * min((h - start) @ d for h in hits)

    out = []
    for x, y, z in params.NECK_SCREWS_MM:
        side = np.sign(y)
        out.append(("M2", 10, "trunk_assembly", "Neck screw, through the socket's wall into the mount", [x, side * 19.6, z], [x, side * 9.6, z],
                    "thread-forming; the tip reaches 9.6 mm from the middle (hollow/BUILD.md)"))
    for name, (_, side) in BRACKETS.items():
        for x, z in parts.BRACKET_SCREWS_MM:
            head = seated(name, [x, side * 60, z], [0, -side, 0], 1.7)
            out.append(("M2", 12, "trunk_assembly", "Bracket screw, into the mount's side", head, head - [0, side * 12, 0], "thread-forming; draws the bracket against the mount"))
        for x, y in parts.BRACKET_SERVO_SCREWS_MM:
            length, where = (12, "inner") if y == parts.HIP_SERVO_HOLES_MM[1][0] else (10, "outer")
            head = seated(name, [x, side * y, 120], [0, 0, -1], 1.7)
            out.append(("M2", length, "trunk_assembly", f"Bracket screw, {where}, through the trunk's plate into the hip yaw servo", head, head - [0, 0, length],
                        "in place of the servo's own screw, which is too short for the bracket"))
    for at in parts.YAW_SERVO_SCREWS_MM:
        head = seated("neck_socket_mount", np.array(at) - [0, 0, 8], [0, 0, 1], 1.7)
        out.append(("M2", 8, "upper_mount", "Lower screw of the shoulder yaw servo, up through the shelf", head, head + [0, 0, 8], ""))
    for at in parts.YAW_SERVO_TOP_SCREWS_MM:
        head = seated("neck_socket_mount", np.array(at) + [0, 0, 8], [0, 0, -1], 1.7)
        out.append(("M2", 6, "upper_mount", "Upper screw of the shoulder yaw servo, down through the holder's rear", head, head - [0, 0, 6], ""))
    for part, body, case, what in (("elbow_to_forearm_roll", "forearm_pitch_linkage", "forearm_roll_case", "Seat screw of the forearm roll servo"),
                                   ("forearm_roll_to_wrist", "forearm_roll_linkage", "wrist_flex_case", "Seat screw of the wrist flex servo")):
        for at, outward in parts.seat_screws(servo[case]):
            outward = np.array(outward, float)
            head = seated(part, np.array(at) + 20 * outward, -outward, 1.6)
            out.append(("M2", 6, body, what, head, head - 6 * outward, ""))
    for x, y in parts.HORN_HOLES_MM:
        for z, d, what in ((-40, 1, "Elbow screw, horn side"), (90, -1, "Elbow screw, idler side")):
            head = seated("elbow_to_forearm_roll", [x, y, z], [0, 0, d], 2.2)
            out.append(("M3", 6, "forearm_pitch_linkage", what, head, head + [0, 0, 6 * d], ""))
        head = seated("forearm_roll_to_wrist", [x, y, 35], [0, 0, -1], 2.2)
        out.append(("M3", 6, "forearm_roll_linkage", "Roll screw, onto the horn of the forearm roll servo", head, head - [0, 0, 6], ""))
    return out


def plug_exits():
    """Servo ID to its two plugs' exits and their direction, in the servo's body frame, at the servo's place in the model.

    spikes/cables places the servos 43 and 44 where they sat before the arm was shortened. Here they are where hollow/robot.xml has them.
    """
    import build_parts
    import stock

    robot = Robot()
    servo = build_parts.servo_frames()
    geom = next(g for g in robot.elements["gripper"].findall("geom") if g.get("name") == "gripper_sts3215_03a_v1")
    servo["gripper_sts3215_03a_v1"] = frame(geom)
    straight = json.loads(text("spikes/cables/cables.json"))["assumed"]["straight_mm"]
    out = {}
    for case, number, _ in ARM_SERVOS:
        F = servo[case]
        ends = [np.array([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, a[2] - straight]) for a, b in stock.SERVO_CONNECTORS]
        out[number] = ([F[:3, :3] @ e + F[:3, 3] for e in ends], -F[:3, 2])
    return out


def stand_pieces():
    found = re.findall(r"^  (\S.*?) +x +([-\d.]+) to +([-\d.]+)  y +([-\d.]+) to +([-\d.]+)  z +([-\d.]+) to +([-\d.]+) ", text("spikes/stand/stand.txt"), re.M)
    return {name: (np.array([float(v) for v in v[0::2]]), np.array([float(x) for x in v[1::2]])) for name, *v in found}


def route():
    """The computed corners of the arm lead between the yaw servo's plug and z = 38 mm inside the trunk."""
    part = text("spikes/mount_access/route.txt")
    return np.array([[float(v) for v in row] for row in re.findall(r"^ +\( *([-\d.]+), *([-\d.]+), *([-\d.]+)\)$", part, re.M)])


def build():
    """Every part of the blueprint, with the robot, the postures and the cables."""
    import params
    import trimesh

    robot, files = Robot(), assets(MODEL)
    upstream, neck = assets(UPSTREAM), assets(NECK)
    trunk_of_stock = ET.fromstring(text(UPSTREAM)).find(".//body[@name='trunk_assembly']")
    items = []
    exits = plug_exits()

    def add(id, name, group, body, meshes, **more):
        items.append(dict(dict(id=id, name=name, group=group, body=body, meshes=meshes, number="", material="", mass="", source="", note="",
                               approx=False, colour=None), **more))

    def piece(element, table):
        path, scale = table[element.get("mesh")]
        colour = [round(float(v), 3) for v in element.get("rgba", ".7 .7 .7 1").split()[:3]]
        return dict(file=path, scale=scale, frame=frame(element), colour=colour)

    link = {b["name"]: b["grams"] for b in robot.bodies}
    count = {}
    for b in robot.bodies:
        element, inside = robot.elements[b["name"]], f"In its link's {grams(b['grams'])}, servos included. Not given alone."
        geoms = element.findall("geom")
        servo, seen = [g for g in geoms if g.get("mesh") in DUCK_SERVO], 0
        while servo:                                              # five meshes to a leg servo, horns last
            five, servo = servo[:5], servo[5:]
            if b["name"] == "trunk_assembly":
                number, joint = ((10, "right hip yaw"), (20, "left hip yaw"))[seen]
                assert (frame(five[0])[1, 3] > 0) == (number == 20)
            else:
                number, joint = LEG_SERVOS[b["name"]]
            seen += 1
            add(f"servo-{number}", f"Servo {number}, {joint}", "servos", b["name"], [piece(g, files) for g in five], number=f"ID {number}",
                bom="Servo with its horns, STS3215, in the legs", material="Feetech STS3215, 7.4 V, 1/345", mass="55 g (hollow/cad/params.py)", source=f"{MODEL}; IDs: WIRING.md", note="Stays, with its ID.")
        for g in geoms:
            mesh, name = g.get("mesh"), g.get("name")
            if mesh in DUCK_SERVO:
                continue
            source = files[mesh][0]
            count[mesh] = count.get(mesh, 0) + 1
            id = mesh.replace("_", "-") + (f"-{count[mesh]}" if count[mesh] > 1 else "")
            if name in PRINTED:
                title, file, carrier = PRINTED[name]
                assert carrier == b["name"]
                add(id, title, "printed", b["name"], [piece(g, files)], number=file, material="PLA, printed",
                    mass=f"{link[carrier] - 55:.1f} g as printed", source=f"hollow/parts/{file}.step and .stl", note="Settings: hollow/parts/print_project.3mf.")
            elif name in BRACKETS:
                title, side = BRACKETS[name]
                volume = trimesh.load(ROOT / f"hollow/parts/{name}.stl").volume
                add(id, title, "printed", b["name"], [piece(g, files)], number=name, material="PLA, printed solid", mass=f"{params.DENSITY * 1e-6 * volume:.1f} g as printed",
                    source=f"hollow/parts/{name}.step and .stl", note="Takes the arm's load round the neck socket (hollow/TRUNK_BRACKETS.md). Settings: hollow/parts/print_project.3mf.")
            elif mesh == "park_pad":
                add(id, "Parking pad", "printed", b["name"], [piece(g, files)], number="park_pad", material="PLA, printed", mass=f"{link['park_pad']:.1f} g in the model",
                    source="crosswise/park_pad.stl", note="Glued to the roof, 105 mm behind the shoulder yaw axis and 23 mm to its left.")
            elif name in dict((c, 0) for c, _, _ in ARM_SERVOS):
                _, number, joint = next(s for s in ARM_SERVOS if s[0] == name)
                add(f"servo-{number}", f"Servo {number}, {joint}", "servos", b["name"], [piece(g, files)], number=f"ID {number}",
                    bom="Servo with its horn, STS3215, in the arm (five also with an idler)", material="Feetech STS3215, 7.4 V, 1/345", mass="55 g (hollow/cad/params.py)", source="hollow/BUILD.md; IDs: WIRING.md",
                    note="Bought: the arm's seventh servo." if number == 43 else "From the SO-101 follower.")
            elif mesh in ARM_NAMES:
                title, file = ARM_NAMES[mesh]
                alone = {"forearm_pitch_link": link["shoulder_pitch_linkage"], "wrist_roll_link": link["wrist_flex_linkage"], "wrist_roll_follower_so101_v1": link["gripper"]}
                mass = (f"{alone[mesh] - 55:.0f} g: its link in the model, less the 55 g servo" if mesh in alone else f"{link['moving_jaw_so101_v1']:.0f} g in the model" if mesh == "moving_jaw_so101_v1"
                        else f"{link['shoulder_yaw_linkage'] - 55:.0f} g for the shoulder bracket and its holder together, less the servo")
                anew = file in params.REPRINT_ADDS  # the kit's own shape, printed solid where a walk works it
                add(id, title, "arm", b["name"], [piece(g, files)], number=file, material="PLA, printed anew, solid in its neck" if anew else "Printed, stock SO-101", mass=mass,
                    source=f"hollow/parts/{file}.step and .stl" if anew else "TheRobotStudio/SO-ARM100, " + file, note="Not the kit's own part (hollow/LINK_STRENGTH.md). Settings: hollow/parts/print_second.3mf." if anew else "")
            else:
                foot = "foot" in mesh
                add(id, DUCK_NAMES[mesh], "shell" if b["name"] == "trunk_assembly" else "legs", b["name"], [piece(g, files)], number=mesh,
                    material="TPU, by its file name" if mesh.endswith("tpu") else "PLA, by its file name" if mesh.endswith("pla") else "Not stated in the repository",
                    mass=inside, source=source, note="Goes back straight down over the fitted mount, before the arm goes on." if mesh == "body_middle_top" else "One in each thigh and each shin." if "ankle" in mesh and not foot else "")

    seen = {}
    for g in trunk_of_stock.findall("geom"):
        mesh = g.get("mesh")
        if mesh in UPSTREAM_PARTS:
            title, words = UPSTREAM_PARTS[mesh]
            seen[mesh] = seen.get(mesh, 0) + 1
            id = mesh.replace("_", "-") + (f"-{seen[mesh]}" if seen[mesh] > 1 else "")
            add(id, title, "electronics", "trunk_assembly", [piece(g, upstream)], number=mesh, mass="Not given alone. It is inside the trunk's mass.",
                source=f"{UPSTREAM}, {upstream[mesh][0]}", note=(words + " " + MAY_DIFFER).strip(), confirm=True)

    points = {a["what"]: a for a in json.loads(text("spikes/handoff/handoff.json"))["additions"]}

    def point(start):
        return next(a for what, a in points.items() if what.startswith(start))

    pi, board, speaker, regulator, plugs = (point(w) for w in ("Raspberry Pi", "the seller's expansion", "speaker", "5 V regulator", "the stop's"))
    centre = np.array(pi["pos_mm"])
    half = np.array([32.0, 67.0, 12.0]) / 2                       # WIRING.md, the Pi's place
    add("pi", "Raspberry Pi Zero 2 W with its expansion board", "electronics", "trunk_assembly", [dict(shape=box(centre - half, centre + half))], approx=True,
        number="Provisional place", mass=f"{pi['grams'] + board['grams']:.0f} g, assumed", source="WIRING.md, The Pi's place", size="32 × 67 × 12 mm: the free pocket, not the board",
        note="The box is the pocket that is kept free for them. Whether both fit is tried at the conversion's step 3.")
    add("speaker", "Speaker with its amplifier", "electronics", "trunk_assembly", [dict(shape=marker(np.array(speaker["pos_mm"]) + [0, -16, 14]))], approx=True,
        number="Marker, no size", mass=f"{speaker['grams']:.0f} g, assumed", source="WIRING.md; spikes/handoff/handoff.json", size="No size in the repository",
        note="Goes beside the Pi on an adhesive pad. The place is not settled: the marker stands over the pocket that it shares in the mass model.")
    add("regulator", "5 V regulator", "electronics", "trunk_assembly", [dict(shape=marker(np.array(pi["pos_mm"]) + [0, 16, 14]))], approx=True, number="Marker, no size",
        mass=f"{regulator['grams']:.0f} g, assumed", source="CONVERSION.md, step 5", size="No size in the repository",
        note="Beside the Pi, as the conversion's step 5 says. An optional place is in front of the neck socket: the reach of its wires there is not checked.")
    for side, body, pin in (("left", "left_foot", ""), ("right", "right_foot", "")):
        add(f"foot-switch-{side}", f"Foot switch, {side}", "electronics", body, [dict(shape=marker([0, 0, 6], 5.0))], approx=True, number="Marker, no size", mass="Not given",
            bom="Foot switch", source="WIRING.md; DESIGN.md section 4", size="No size in the repository", note="Stays where it is. Its exact place in the foot is not in the repository.")

    for thread, length, body, what, head, tip, words in screws():
        n = sum(i["group"] == "screws" for i in items) + 1
        add(f"screw-{n}", what, "screws", body, [dict(shape=rod(head, tip, float(thread[1]) / 2, 10))], number=f"{thread} × {length}", material="Steel, bought", mass="Not counted in the model",
            source="hollow/BUILD.md, Screws for the printed parts", size=f"{thread} × {length} mm", note=words, bom=f"Screw {thread} × {length}" + (", thread-forming" if thread == "M2" else ""))

    for name, (low, high) in stand_pieces().items():
        title = {"board": "Stand's board", "post": "Stand's post", "beam": "Beam, from the post to the belly", "belly plate": "Belly plate", "tail shelf": "Tail shelf",
                 "left foot's block": "Block under the left foot", "right foot's block": "Block under the right foot"}[name]
        add("stand-" + name.replace("'", "").replace(" ", "-"), title, "stand", "trunk_assembly", [dict(shape=box(low, high))], number="Four 2×4 offcuts for both feet" if "block" in name else "",
            bom="Foot block, two layers of 2×4" if "block" in name else title, material="Plywood or MDF" if name in ("board", "belly plate") else "2×2 timber" if name == "beam" else "2×4 timber", mass="Not given",
            source="spikes/stand/REPORT.md and stand.txt", note="Loose. In place at stage 2 only, so that the feet set the leg angles." if "block" in name else "")

    connectors = np.array(plugs["pos_mm"])
    add("connectors", "Lever connectors of the stop and the arm's lead, and the two fuses", "wiring", "trunk_assembly", [dict(shape=marker(connectors, 8.0))], approx=True, number="WAGO 221-612, -613, -413; blade fuses, 5 and 10 A",
        mass=f"{plugs['grams']:.0f} g with their wires, estimated", source="WIRING.md, The independent stop, step 5", size="No size in the repository", note="Tied within 40 mm fore and aft of the neck socket. The marker is the mass model's point.")
    roof = np.array([-110.0, -40.0, 100.0])                       # spikes/electrical/extra_mass.py, "the roof's right rear"
    add("xt60", "XT60 plug of the stop", "wiring", "trunk_assembly", [dict(shape=marker(roof + [0, 0, 14], 6.0))], approx=True, number="XT60, 12 AWG", mass="In the connectors' 45 g",
        source="WIRING.md, The independent stop, step 6", size="No size in the repository", note="Outside, lying over the roof's right rear. The robot's half has the sockets.")
    stop = np.array([-250.0, -120.0, 60.0])
    add("stop", "Independent stop", "wiring", "trunk_assembly", [dict(shape=box(stop - [40.5, 24, 0.4], stop + [40.5, 24, 0.4]))], approx=True, number="Blue Sea Systems 7182", mass="Not given; not carried by the robot",
        material="Circuit breaker, 40 A, push to open", source="WIRING.md, The independent stop and Purchase list", size="81 × 48 mm; the depth is not in the repository",
        note="Held by the person behind the robot on a 2 m lead. It is drawn close by so that it fits the sheet, as a flat outline.")

    off = ET.fromstring(text(NECK))
    base = frame(off.find(".//body[@name='neck_pitch_assembly']"))
    head = base @ frame(off.find(".//body[@name='head_pitch_to_yaw']"))
    socket = [g for g in trunk_of_stock.findall("geom") if g.get("mesh") in DUCK_SERVO and float(g.get("pos").split()[0]) > -0.005]
    gone = "Comes off with the head and is kept whole, so that the conversion can be undone."
    add("servo-30", "Servo 30, neck pitch", "off", "trunk_assembly", [piece(g, upstream) for g in socket], number="ID 30", material="Feetech STS3215", mass="55 g (hollow/cad/params.py)", source=UPSTREAM, note=gone)
    for body, at in (("neck_pitch_assembly", base), ("head_pitch_to_yaw", head)):
        for g in off.find(f".//body[@name='{body}']").findall("geom"):
            if g.get("mesh") in ("neck_left_sheet", "neck_right_sheet", "head_pitch_to_yaw"):
                one = piece(g, neck)
                one["frame"] = at @ one["frame"]
                add(g.get("mesh").replace("_", "-"), {"neck_left_sheet": "Neck plate, left", "neck_right_sheet": "Neck plate, right", "head_pitch_to_yaw": "Head bracket"}[g.get("mesh")],
                    "off", "trunk_assembly", [one], number=g.get("mesh"), mass="Part of the 582 g of head and neck", source=neck[g.get("mesh")][0], note=gone)

    ids = [i["id"] for i in items]
    assert len(ids) == len(set(ids)), "two parts share a name"
    hops = json.loads(text("spikes/cables/cables.json"))["hops"]
    names = {number: joint for _, number, joint in ARM_SERVOS}
    bodies = dict(zip((n for _, n, _ in ARM_SERVOS), ("upper_mount", "shoulder_yaw_linkage", "shoulder_pitch_linkage", "forearm_pitch_linkage", "forearm_roll_linkage", "wrist_flex_linkage", "gripper")))
    cables = []
    for h in hops:
        (a, b), (i, j) = h["ids"], h["plugs"]
        cables.append(dict(id=f"cable-{a}-{b}", name=f"Servo cable {a} to {b}", bodies=(bodies[a], bodies[b]), ends=(exits[a][0][i], exits[b][0][j]), out=(exits[a][1], exits[b][1]),
                           number="200 mm, 26 AWG" if h["hop"] == 2 else "150 mm, 26 AWG", source="WIRING.md, Purchase list; spikes/cables", size=f"At least {h['order_mm']:.0f} mm (hollow/BUILD.md)", mass=f"{h['grams']:.1f} g at the least length, assumed",
                           note=f"Crosses the {names[b]} joint. Both plugs are at their computed places. The path between them is drawn, not computed, and the slack is not shown."
                           if h["joint"] != "forearm_pitch" else "Crosses the elbow. Both plugs are at their computed places. The path between them is drawn, not computed, and the slack is not shown."))
    lead = route()
    return dict(robot=robot, items=items, cables=cables, lead=lead, lead_to=connectors, stop_run=(connectors, np.array([-55.0, -18.0, 100.0]), roof + [0, 0, 10], stop + [40, 10, 0]),
                postures=postures(robot))


# Each connection of WIRING.md's diagram: kind, and the parts at its ends.
CONNECTIONS = (
    ("power", "cell", "cell-2"), ("power", "cell", "bms"), ("power", "bms", "power-switch"), ("power", "usb-c-charger", "bms"), ("power", "power-switch", "xt60"), ("power", "xt60", "stop"),
    ("power", "xt60", "connectors"), ("power", "connectors", "board"), ("power", "power-switch", "regulator"), ("power", "regulator", "pi"), ("power", "pi", "speaker"),
    ("data", "pi", "board"), ("data", "pi", "bno055"), ("data", "pi", "foot-switch-left"), ("data", "pi", "foot-switch-right"), ("data", "pi", "speaker"), ("data", "board", "connectors"),
    ("bus", "board", "servo-20"), ("bus", "servo-20", "servo-21"), ("bus", "servo-21", "servo-22"), ("bus", "servo-22", "servo-23"), ("bus", "servo-23", "servo-24"),
    ("bus", "board", "servo-10"), ("bus", "servo-10", "servo-11"), ("bus", "servo-11", "servo-12"), ("bus", "servo-12", "servo-13"), ("bus", "servo-13", "servo-14"),
    ("bus", "connectors", "servo-40"),
)


def geometry(part):
    """(vertices in the body's frame, faces, colour) of each of a part's meshes, in full detail."""
    for m in part["meshes"]:
        if "shape" in m:
            v, f = m["shape"]
            yield v, f, m.get("colour")
        else:
            v, f = mesh_mm(m["file"], m["scale"])
            yield v @ m["frame"][:3, :3].T + m["frame"][:3, 3], f, m["colour"]


# What a drawing of the robot itself contains: not the stand, what comes off, or anything with only a provisional place.
def of_robot(part):
    return part["group"] in ("shell", "legs", "printed", "arm", "servos", "screws")


def extent(scene, posture):
    """Low and high corner of the robot over the floor, from the full meshes."""
    robot = scene["robot"]
    frames, base = stands(robot, posture)
    low, high = np.full(3, np.inf), np.full(3, -np.inf)
    for part in scene["items"]:
        if of_robot(part):
            T = base @ frames[robot.index[part["body"]]]
            for v, _, _ in geometry(part):
                p = v @ T[:3, :3].T + T[:3, 3]
                low, high = np.minimum(low, p.min(0)), np.maximum(high, p.max(0))
    return low, high


# How far each body, and each part on it, moves in the exploded view. Millimetres in the trunk's frame, at the assembly posture.
APART_BODY = {
    "hip_roll_assembly": (0, 60, -45), "left_roll_to_pitch_assembly": (0, 110, -55), "knee_and_ankle_assembly": (0, 150, -85),
    "knee_and_ankle_assembly_2": (0, 150, -135), "foot_assembly": (0, 150, -190), "left_foot": (0, 150, -225),
    "upper_mount": (0, 0, 150), "shoulder_yaw_linkage": (0, 0, 245), "shoulder_pitch_linkage": (0, 0, 285), "forearm_pitch_linkage": (0, 0, 345),
    "forearm_roll_linkage": (0, 0, 420), "wrist_flex_linkage": (-60, 0, 420), "gripper": (-120, 0, 420), "moving_jaw_so101_v1": (-150, 0, 475),
    "park_pad": (-45, 20, 115),
}
APART_BODY |= {right: (x, -y, z) for left, right in (("hip_roll_assembly", "hip_roll_assembly_2"), ("left_roll_to_pitch_assembly", "right_roll_to_pitch_assembly"),
               ("knee_and_ankle_assembly", "knee_and_ankle_assembly_3"), ("knee_and_ankle_assembly_2", "knee_and_ankle_assembly_4"),
               ("foot_assembly", "foot_assembly_2"), ("left_foot", "right_foot")) for x, y, z in (APART_BODY[left],)}
APART = {
    "body-front": (150, 0, 0), "body-back": (-170, 0, 0), "body-middle-bottom": (0, 0, -120), "body-middle-top": (0, 0, 95), "battery-pack-lid": (-210, 0, 0),
    "trunk-top": (0, 0, 35), "trunk-bracket-left": (0, 80, 62), "trunk-bracket-right": (0, -80, 62), "roll-bearing": (0, 45, -45), "roll-bearing-2": (0, -45, -45), "servo-10": (0, -80, 25), "servo-20": (0, 80, 25),
    "cell": (-75, -12, 0), "cell-2": (-75, 12, 0), "holder": (-110, 0, 0), "usb-c-charger": (-75, -50, 0), "power-switch": (-85, 0, 60), "bms": (-10, -85, 0), "bno055": (-10, 85, -30),
    "board": (-10, 115, 25), "pi": (-50, 0, -55), "speaker": (-50, 60, -55), "regulator": (-50, -60, -55), "connectors": (75, -40, -15), "xt60": (-40, -50, 40), "stop": (0, 0, 40),
    "servo-30": (130, 0, 210), "neck-left-sheet": (185, 30, 210), "neck-right-sheet": (185, -30, 210), "head-pitch-to-yaw": (185, 0, 245),
    "servo-40": (0, 0, 55), "servo-41": (55, 0, 0), "shoulder-collar": (0, 60, 0), "servo-42": (0, 65, 0), "servo-43": (65, 0, 0), "servo-44": (0, 0, 60), "servo-45": (-10, 0, 65), "servo-46": (0, 60, 0),
}
# On each leg body, the parts that move out sideways (left leg; the right one mirrors it): from its servo outward.
APART_LEG = {"servo": (45, 0, 0), "roll-motor-top": (0, 0, 25), "left-cache": (0, 65, 0), "leg-spacer": (-45, 0, 0), "left-knee-to-ankle-right-sheet": (0, -30, 0),
             "left-knee-to-ankle-left-sheet": (0, 30, 0), "foot-side": (0, 35, 0), "foot-bottom-pla": (0, 0, -20), "foot-bottom-tpu": (0, 0, -42)}


def explode(scene):
    """Part id to its move in the exploded view, in its body's frame, millimetres. Screws leave along their own axes."""
    robot = scene["robot"]
    frames = robot.frames(scene["postures"][0]["q"])
    out = {}
    for part in scene["items"]:
        T = frames[robot.index[part["body"]]]
        move = np.array(APART_BODY.get(part["body"], (0, 0, 0)), float)
        id = part["id"]
        if part["group"] == "legs" or part["body"] in LEG_SERVOS:
            key = re.sub(r"-\d+$", "", id).replace("right-cache", "left-cache")
            side = 1 if T[1, 3] > 0 else -1
            move += np.array(APART_LEG.get(key, (0, 0, 0))) * [1, side, 1]
        elif id in APART:
            move += np.array(APART[id], float)
        if part["group"] == "screws":
            v = part["meshes"][0]["shape"][0]
            head, tip = v[-2], v[-1]
            axis = T[:3, :3] @ (head - tip) / np.linalg.norm(head - tip)
            move = (np.array(APART_BODY["upper_mount"], float) if part["body"] == "trunk_assembly" else move) + 25 * axis
        if part["group"] == "stand":
            move += [0, 0, -320]
        out[id] = T[:3, :3].T @ move
    return out


if __name__ == "__main__":
    scene = build()
    for group, title, _ in GROUPS:
        print(title, sum(i["group"] == group for i in scene["items"]))
    for p in scene["postures"]:
        low, high = extent(scene, p)
        print(p["id"], p["source"], low.round(1), high.round(1), (high - low).round(1))
