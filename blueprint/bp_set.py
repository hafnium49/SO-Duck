"""The set of drawing sheets: what each shows, where its views lie, and its dimensions, worked out from the scene."""

import hashlib

import numpy as np

import bp_scene as bp
from bp_sheets import APPROX, LINE, SOFT, VIEWS, Sheet, isometric, picture, raster, rgb_png, shaded

FOOT = "Nothing has been built. Every figure is from CAD and simulation, in millimetres. Coral and dashed: approximate or provisional."
ISO = isometric()


class Posed:
    """The scene's parts in one posture, as light meshes over the floor."""

    def __init__(self, scene, light, posture=0, apart=0.0):
        self.scene, self.light, self.k = scene, light, apart
        self.frames, self.base = bp.stands(scene["robot"], scene["postures"][posture])
        self.moves = bp.explode(scene) if apart else None
        self.parts = {p["id"]: p for p in scene["items"]}

    def place(self, part, k=None):
        T = (self.base @ self.frames[self.scene["robot"].index[part["body"]]]).copy()
        if self.moves:
            T[:3, 3] += T[:3, :3] @ self.moves[part["id"]] * (self.k if k is None else k)
        return T

    def mesh(self, part):
        T, vs, fs, n = self.place(part), [], [], 0
        for m in part["meshes"]:
            if "shape" in m:
                v, f = m["shape"]
            else:
                v, f = self.light[m["file"], m["scale"]]
                v = v @ m["frame"][:3, :3].T + m["frame"][:3, 3]
            vs.append(np.asarray(v))
            fs.append(np.asarray(f) + n)
            n += len(v)
        return np.vstack(vs) @ T[:3, :3].T + T[:3, 3], np.vstack(fs)

    def meshes(self, keep):
        return [self.mesh(p) for p in self.scene["items"] if keep(p)]

    def at(self, body, point=(0, 0, 0)):
        return (self.base @ self.frames[self.scene["robot"].index[body]] @ np.r_[np.asarray(point, float), 1])[:3]

    def middle(self, id):
        v = self.mesh(self.parts[id])[0]
        return (v.min(0) + v.max(0)) / 2


def drawn_from(scene):
    """What the README's picture hangs on, as one checksum: the model, the posture and the meshes of the printed parts."""
    names = {bp.MODEL, "hollow/overhead.csv", "robot/soduck/data/motions.json", *(m["file"] for p in scene["items"] if bp.of_robot(p) for m in p["meshes"] if m.get("file", "").startswith(("hollow/parts/", "crosswise/")))}
    return hashlib.sha256("".join(bp.sha(n) for n in sorted(names)).encode()).hexdigest()


def look(scene, posture="overhead"):
    """The whole robot in its colours, from its front right: the README's picture. Green: printed new, the shoulder part too."""
    green = next(m["colour"] for p in scene["items"] if p["id"] == "shoulder-mount" for m in p["meshes"])
    k = next(i for i, p in enumerate(scene["postures"]) if p["id"] == posture)
    pose, meshes, colours = Posed(scene, None, k), [], []
    for part in filter(bp.of_robot, scene["items"]):
        T = pose.place(part)
        for v, f, colour in bp.geometry(part):
            meshes.append((np.asarray(v) @ T[:3, :3].T + T[:3, 3], np.asarray(f)))
            colours.append(green if part["number"] == "Rotation_Pitch_SO101" else colour or (0.7, 0.7, 0.7))
    view = isometric(-40.0, 14.0)
    _, part, normal, depth = raster(meshes, view, 1.0, 3.4, 30.0)
    return rgb_png(shaded(part, normal, depth, colours, 3.4)[::-1], drawn_from(scene))


def mm(value):
    return f"{value:.0f}" if abs(value - round(value)) < 0.05 or value >= 100 else f"{value:.1f}"


def hull(points):
    """The convex outline of sheet points."""
    points = sorted(set((round(x, 3), round(y, 3)) for x, y in points))
    out = []
    for run in (points, points[::-1]):
        start = len(out)
        for p in run:
            while len(out) - start >= 2 and (out[-1][0] - out[-2][0]) * (p[1] - out[-2][1]) - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0]) <= 0:
                out.pop()
            out.append(p)
        out.pop()
    return out


def general(scene, light, draw):
    pose = Posed(scene, light)
    robot = pose.meshes(bp.of_robot)
    s, scale = Sheet(1, "General arrangement", "Assembly posture: every arm servo at 2048, legs at the stored standing posture. Scale 1:4 on A3", FOOT), 0.25
    floor = 214.0
    low, high = bp.extent(scene, scene["postures"][0])
    ends = {k: pose.at(b, p) for k, b, p in (("elbow", "forearm_pitch_linkage", (0, 0, 0)), ("tool", "gripper", scene["robot"].tool), ("yaw", "shoulder_yaw_linkage", (0, 0, 0)),
                                             ("roof", "trunk_assembly", (-60, 50, 107.8909)), ("left", "left_foot", (0, 0, 0)), ("right", "right_foot", (0, 0, 0)))}
    shell = np.vstack([pose.mesh(pose.parts[i])[0] for i in ("body-front", "body-back", "body-middle-bottom", "body-middle-top", "battery-pack-lid")])
    front = s.view(draw(robot, VIEWS["front"], scale), VIEWS["front"], scale, ((0, 0, 0), (62, floor)))
    side = s.view(draw(robot, VIEWS["side"], scale), VIEWS["side"], scale, ((0, 0, 0), (176, floor)))
    top = s.view(draw(robot, VIEWS["top"], scale), VIEWS["top"], scale, ((0, 0, 0), (366, 245)))
    s.view(draw(robot, ISO, scale), ISO, scale, ((0, 0, 0), (270, 213)))
    s.line((22, floor), (222, floor), SOFT, 0.25)
    for x, y, words in ((62, 36.8, "Front"), (176, 36.8, "Right side"), (258, 36.8, "From the front left"), (322, 226, "Top")):
        s.text(x, y, words, 4.2, LINE, "middle", 700)
    s.across(front((0, low[1], 60)), front((0, high[1], 60)), floor + 16, mm(high[1] - low[1]))
    s.across(front(ends["right"]), front(ends["left"]), floor + 8, "feet " + mm(np.linalg.norm(ends["left"] - ends["right"])))
    s.across(front((0, shell[:, 1].min(), shell[:, 2].max())), front((0, shell[:, 1].max(), shell[:, 2].max())), front((0, 0, shell[:, 2].max()))[1] - 7, mm(np.ptp(shell[:, 1])))
    s.upright(front((0, low[1], 0)), front((0, ends["tool"][1], high[2])), 22, mm(high[2]))
    s.upright(side((low[0], 0, 0)), side((shell[:, 0].min(), 0, shell[:, 2].min())), 126, mm(shell[:, 2].min()))
    s.upright(side((high[0], 0, 0)), side((shell[:, 0].max(), 0, ends["roof"][2])), 205, "roof " + mm(ends["roof"][2]))
    s.upright(side((high[0], 0, 0)), side(ends["elbow"]), 213, "elbow " + mm(ends["elbow"][2]))
    s.upright(side((high[0], 0, 0)), side(ends["tool"]), 221, "tool point " + mm(ends["tool"][2]))
    s.across(side(ends["tool"]), side((ends["yaw"][0], 0, high[2])), 41.5, mm(ends["yaw"][0] - ends["tool"][0]))
    x = side(ends["yaw"])[0]
    s.line((x, 39), (x, 197), SOFT, 0.16, "4 1 1 1")
    s.across(top((low[0], low[1], 0)), top((high[0], low[1], 0)), 281, mm(high[0] - low[0]))
    s.text(x + 1.2, 201, "shoulder yaw axis", 3, SOFT)

    s.text(316, 48, "Postures", 5, weight=700)
    s.text(316, 54, "The robot's box over the floor, from the model's meshes", 3.3, SOFT)
    for x, words in ((366, "high"), (384, "long"), (402, "wide")):
        s.text(x, 61, words, 3.3, SOFT, "end")
    for k, p in enumerate(scene["postures"]):
        a, b = bp.extent(scene, p)
        s.text(316, 67 + 6 * k, p["name"], 3.8)
        for x, v in zip((366, 384, 402), (b - a)[[2, 0, 1]]):
            s.text(x, 67 + 6 * k, f"{v:.0f}", 3.8, anchor="end")
    grams = sum(b["grams"] for b in scene["robot"].bodies)
    s.text(316, 114, "Robot", 5, weight=700)
    for k, (a, b) in enumerate((("Mass in the model", f"{grams / 1000:.3f} kg"), ("Actuators", "17, on one bus"), ("Legs", "10: IDs 10 to 14, 20 to 24"), ("Arm and gripper", "7: IDs 40 to 46"),
                                ("Supply", "2 cells in series, 7.4 V"), ("Printed", "3 parts, 2 brackets, shoulder, pad"))):
        s.text(316, 121 + 6 * k, a, 3.6, SOFT)
        s.text(402, 121 + 6 * k, b, 3.6, anchor="end")
    s.text(316, 163, "The mass leaves out screws, cables and the moved electronics.", 3, SOFT)
    s.text(316, 176, "Sources", 5, weight=700)
    for k, words in enumerate(("Robot: hollow/robot.xml", "Duck: Open Duck Mini v2, Apache-2.0", "Arm: TheRobotStudio SO-ARM100, Apache-2.0", "Postures: hollow/ and robot/soduck/data/", "Drawn by blueprint/build.py")):
        s.text(316, 183 + 5.4 * k, words, 3.4)
    return s


def exploded(scene, light, draw, rows):
    pose = Posed(scene, light, apart=1.0)
    s = Sheet(2, "Exploded view", "The arm is drawn beside the body it stands on. Numbers are the items of the parts list, sheet 3. Not to scale", FOOT + " The stand is on sheet 4.")
    turned = isometric(33, 16)
    keep = lambda p: p["group"] not in ("stand", "wiring") and not p["approx"]      # noqa: E731
    robot = scene["robot"]
    arm = {b["name"] for i, b in enumerate(robot.bodies) if i > robot.index["upper_mount"]}
    for part in scene["items"]:                                    # the arm beside the body, not over it, so that both are larger
        if part["body"] in arm:
            R = (pose.base @ pose.frames[robot.index[part["body"]]])[:3, :3]
            pose.moves[part["id"]] = pose.moves[part["id"]] + R.T @ (turned.T @ [330, -470, 0])
    every = np.vstack([v for v, _ in pose.meshes(keep)]) @ turned.T
    low, high = every.min(0), every.max(0)
    scale = min(236 / (high[1] - low[1]), 300 / (high[0] - low[0]))
    mid = turned.T @ np.r_[(low[:2] + high[:2]) / 2, 0]
    to = s.view(draw(pose.meshes(keep), turned, scale), turned, scale, (mid, (210, 158)))
    for part in scene["items"]:                                    # where each came from
        if keep(part) and part["group"] != "screws" and np.linalg.norm(pose.moves[part["id"]]) > 1:
            v = pose.mesh(part)[0].mean(0)
            home = v - (pose.place(part)[:3, 3] - pose.place(part, 0.55)[:3, 3])
            if part["body"] in arm:
                continue
            s.line(to(v), to(home), SOFT, 0.08, "1 1")
    middle = {}
    for row in rows:
        them = [i for i in row["ids"] if i in pose.parts and keep(pose.parts[i])]
        if them:
            middle[row["item"]] = (them, [to(pose.middle(i)) for i in them], row)
    left, right = [], []
    for item, (them, spots, row) in middle.items():
        lefts, rights = [p for p in spots if p[0] < 210], [p for p in spots if p[0] >= 210]
        goes_left = bool(lefts) and (not rights or len(left) <= len(right))
        spot = min(lefts) if goes_left else max(rights)
        (left if goes_left else right).append((spot, item, row))
    for column, x, anchor in ((left, 16, "start"), (right, 404, "end")):
        column.sort(key=lambda c: c[0][1])
        step = min(9.0, 240 / max(1, len(column)))
        ys, y = [], 38.0
        for spot, _, _ in column:
            y = max(y, spot[1])
            ys.append(y)
            y += step
        over = ys[-1] - 279
        for k in range(len(ys) - 1, -1, -1):
            cap = 279 - (len(ys) - 1 - k) * step
            ys[k] = min(ys[k], cap) if over > 0 else ys[k]
        for (spot, item, row), y in zip(column, ys):
            words = f"{item} {row['name']}" + (f" (×{row['count']})" if row["count"] > 1 else "")
            wide = 1.62 * len(words) * 0.98
            edge = x + wide + 1.5 if anchor == "start" else x - wide - 1.5
            s.text(x, y + 1.1, words, 3.5, anchor=anchor)
            s.line((edge, y), spot, LINE, 0.13)
            s.add(f'<circle cx="{spot[0]:.2f}" cy="{spot[1]:.2f}" r="0.55" fill="{LINE}"/>')
    return s


def parts_list(rows):
    s = Sheet(3, "Parts list", "Item numbers are those of the exploded view and of the 3D page", FOOT)
    half = (len(rows) + 11) // 2 + 1
    x, y, group, shown = 16.0, 40.0, None, 0
    for row in rows:
        if row["group"] != group:
            if shown > half and x < 100:
                x, y = 214.0, 40.0
            group = row["group"]
            y += 2.2 if y > 41 else 0
            s.text(x, y, group, 4, SOFT, weight=700)
            y += 4.9
            shown += 1
        colour = APPROX if row["place"].startswith("approx") else LINE
        s.text(x + 5, y, row["item"], 3.3, colour, "end")
        s.text(x + 8, y, f"{row['count']} ×", 3.3, colour)
        s.text(x + 17, y, row["name"], 3.3, colour)
        number = row["number"] if len(row["number"]) < 42 else row["number"][:40] + "…"
        s.text(x + 190, y, number, 2.9, SOFT, "end")
        y += 4.35
        shown += 1
    return s


def on_stand(scene, light, draw):
    pose = Posed(scene, light)
    keep = lambda p: bp.of_robot(p) or p["group"] == "stand"      # noqa: E731
    pieces = {k: tuple(v + pose.base[:3, 3] for v in ends) for k, ends in bp.stand_pieces().items()}
    s, scale = Sheet(4, "On the stand", "Bring-up stage 2: the feet on their blocks, which sets the leg angles. Scale 1:5 on A3", FOOT), 0.2
    meshes, wood = pose.meshes(keep), pose.meshes(lambda p: p["group"] == "stand")
    ground = pieces["board"][0][2]
    side = s.view(draw(meshes, VIEWS["side"], scale), VIEWS["side"], scale, ((0, 0, ground), (112, 236)))
    front = s.view(draw(meshes, VIEWS["front"], scale), VIEWS["front"], scale, ((0, 0, ground), (222, 236)))
    top = s.view(draw(wood, VIEWS["top"], scale), VIEWS["top"], scale, ((-50, 0, 0), (340, 235)))
    s.view(draw(wood, ISO, scale), ISO, scale, ((-50, 0, ground), (332, 170)))
    for x, y, words in ((112, 66, "Right side"), (222, 66, "Front"), (340, 197, "The stand from above"), (332, 112, "The stand and its blocks")):
        s.text(x, y, words, 4.2, LINE, "middle", 700)
    b, post, beam, lf = (pieces[k] for k in ("board", "post", "beam", "left foot's block"))
    size = {k: hi - lo for k, (lo, hi) in pieces.items()}
    s.across(side((b[0][0], 0, ground)), side((b[1][0], 0, ground)), 246, mm(size["board"][0]))
    s.across(front((0, b[0][1], ground)), front((0, b[1][1], ground)), 246, mm(size["board"][1]))
    s.upright(side((b[0][0], 0, post[0][2])), side((b[0][0], 0, post[1][2])), 50, "post " + mm(size["post"][2]))
    s.upright(side((b[1][0], 0, ground)), side((0, 0, bp.extent(scene, scene["postures"][0])[1][2])), 156, mm(bp.extent(scene, scene["postures"][0])[1][2] - ground))
    s.across(top((lf[0][0], b[0][1], 0)), top((lf[1][0], b[0][1], 0)), 272, "blocks " + mm(size["left foot's block"][0]))
    s.across(top((beam[0][0], b[0][1], 0)), top((beam[1][0], b[0][1], 0)), 280, "beam " + mm(size["beam"][0]))
    s.text(286, 50, "Cut list", 5, weight=700)
    for k, (name, words) in enumerate((("board", "Board"), ("post", "Post, 2×4"), ("beam", "Beam, 2×2"), ("belly plate", "Belly plate, as the board"), ("tail shelf", "Tail shelf, 2×4"),
                                       ("left foot's block", "Each foot block, two layers of 2×4"))):
        s.text(286, 57 + 5.6 * k, words, 3.6)
        s.text(404, 57 + 5.6 * k, " × ".join(mm(v) for v in size[name]), 3.6, anchor="end")
    s.text(286, 96, "Two strips of hook-and-loop tape and a 5 mm cord over the roof hold the robot down.", 3, SOFT)
    s.text(286, 101, "A strip of loops cushions the tail.", 3, SOFT)
    s.text(286, 106, "Details and clearances: spikes/stand/REPORT.md", 3, SOFT)
    return s


def inside(scene, light, draw):
    pose = Posed(scene, light)
    s, scale = Sheet(5, "Inside the body", "Shell, legs and arm taken away; the lower mount stays. Scale 1:2 on A3", FOOT + " Boards and cells: upstream's CAD."), 0.5
    keep = lambda p: (p["group"] == "electronics" and not p["approx"]) or p["id"] in ("trunk-top", "trunk-bottom", "shoulder-mount", "servo-10", "servo-20", "servo-40", "roll-bearing", "roll-bearing-2",
                                                                                      "trunk-bracket-left", "trunk-bracket-right")  # noqa: E731
    meshes = pose.meshes(keep)
    top_keep = pose.meshes(lambda p: keep(p) and p["id"] not in ("trunk-top", "shoulder-mount", "servo-40", "trunk-bracket-left", "trunk-bracket-right"))
    outline = np.vstack([pose.mesh(pose.parts[i])[0] for i in ("body-front", "body-back", "body-middle-bottom", "body-middle-top", "battery-pack-lid")])
    origin = pose.base[:3, 3]
    side = s.view(draw(meshes, VIEWS["side"], scale, 8), VIEWS["side"], scale, (origin, (122, 157)))
    top = s.view(draw(top_keep, VIEWS["top"], scale, 8), VIEWS["top"], scale, (origin, (122, 236)))
    s.text(122, 44, "Right side", 4.2, LINE, "middle", 700)
    s.text(122, 199, "Top, upper frame and mount away", 4.2, LINE, "middle", 700)
    for to in (side, top):
        s.shape(hull([to(v) for v in outline]), SOFT, 0.2, "3 1.2")

    def world(p):
        return np.asarray(p, float) + origin

    for id in ("pi", "speaker", "regulator", "connectors", "xt60"):
        v = pose.mesh(pose.parts[id])[0]
        for to in (side, top):
            s.shape(hull([to(p) for p in v]), APPROX, 0.35, "1.6 0.9", APPROX + "33")
    for to in (side, top):
        for a, b in zip(scene["lead"][:-1], scene["lead"][1:]):
            s.line(to(world(a)), to(world(b)), LINE, 0.7)
        s.line(to(world(scene["lead"][-1])), to(world(scene["lead_to"])), APPROX, 0.45, "1.6 0.9")
        run = scene["stop_run"][:3]
        for a, b in zip(run[:-1], run[1:]):
            s.line(to(world(a)), to(world(b)), APPROX, 0.45, "1.6 0.9")
    m = pose.middle
    right = 214
    for id, y, words, colour, to in (
            ("servo-40", 60, "Shoulder yaw servo, ID 40", LINE, side), ("shoulder-mount", 72, "Neck socket mount: plug in the socket,\nsaddle on the block behind it", LINE, side),
            (None, 88, "The arm's lead: 111 mm computed from the\nservo's plug to 38 mm over the trunk's origin", LINE, side), ("trunk-bracket-right", 101, "Trunk brackets, one a side:\n4 screws down, 2 into the mount", LINE, side), ("trunk-top", 113, "Trunk frame, upper", LINE, side),
            ("speaker", 122, "Beside the Pi, 5 V regulator, speaker\nand its amplifier", APPROX, side), ("connectors", 140, "Lever connectors: within 40 mm fore and aft\nof the neck socket", APPROX, side),
            ("pi", 158, "Pi and expansion board: the pocket kept free,\n32 × 67 × 12 mm, provisional", APPROX, side)):
        at = to(m(id)) if id else to(world(scene["lead"][2]))
        s.call(at, (right, y), words, colour)
    for id, y, words, colour, to in (("xt60", 62, "XT60 plug of the stop,\nover the roof", APPROX, side), ("power-switch", 82, "Power switch", LINE, side), ("board", 100, "Servo board", LINE, side),
                                     ("bno055", 118, "IMU", LINE, side), ("usb-c-charger", 134, "USB-C charger", LINE, side), ("cell", 150, "Two 18650 cells", LINE, side)):
        s.call(to(m(id)), (46, y), words, colour)
    for id, y, words, colour in (("servo-20", 206, "Left hip yaw servo, ID 20", LINE), ("board", 216, "Servo board, over the IMU", LINE), ("pi", 232, "The Pi's pocket, the regulator and the speaker beside it", APPROX), ("connectors", 246, "Lever connectors", APPROX), ("servo-10", 262, "Right hip yaw servo, ID 10", LINE), ("bms", 272, "2S protection board", LINE)):
        s.call(top(m(id)), (right, y), words, colour)
    lo, hi = outline.min(0), outline.max(0)
    s.across(top((lo[0], lo[1], 0)), top((hi[0], lo[1], 0)), 276, mm(hi[0] - lo[0]))
    s.upright(top((lo[0], lo[1], 0)), top((lo[0], hi[1], 0)), 34, mm(hi[1] - lo[1]))
    s.text(300, 48, "What is wired to what", 5, weight=700)
    rows = ("Cells, protection board, power switch", "  to the stop, then the lever connectors", "    to the servo board, a 10 A fuse: legs 10 to 24", "    to the arm, on a lead with a 5 A fuse: 40 to 46", "  to the 5 V regulator, before the stop", "    to the Pi",
            "Servo board to the arm: its signal, joined at one leg's cable", "Pi to the servo board: USB", "Pi to the IMU: I2C", "Pi to the two foot switches: GPIO", "Pi to the speaker's amplifier: its own five wires")
    for k, words in enumerate(rows):
        s.text(300 + 3.2 * (len(words) - len(words.lstrip())) / 2, 55 + 5.2 * k, words.strip(), 3.5)
    s.text(300, 112, "The stop cuts all 17 servos and nothing else.", 3.4, SOFT)
    s.text(300, 126, "Not confirmed on the owner's Duck", 5, APPROX, weight=700)
    for k, words in enumerate(("The places of the cells and boards are upstream's.", "The Duck was bought and differs from upstream", "in places. Whether the Pi fits its pocket is", "tried at step 3 of the conversion.")):
        s.text(300, 133 + 5 * k, words, 3.5)
    return s


def printed(scene, light, draw):
    pose = Posed(scene, light)
    s, scale = Sheet(6, "The new printed parts", "Scale 1:2 on A3, the bracket 1:1. Printed anew too, not drawn: Rotation_Pitch_SO101. Settings: hollow/parts/print_project.3mf, print_second.3mf", FOOT), 0.5
    for row, id in enumerate(("shoulder-mount", "forearm-roll-link", "wrist-flex-link", "trunk-bracket-left")):
        scale = 1.0 if row == 3 else 0.5
        part = pose.parts[id]
        v, f = pose.mesh(part)
        v = v - (v.min(0) + v.max(0)) / 2
        half = np.ptp(v, axis=0) / 2
        y = (73, 145, 203, 252)[row]
        for x, name in ((64, "front"), (146, "side"), (228, "top")):
            view = VIEWS[name]
            to = s.view(draw([(v, f)], view, scale, 8), view, scale, ((0, 0, 0), (x, y)))
            if row == 0:
                s.text(x, 38.5, {"front": "Front", "side": "Right side", "top": "Top"}[name], 4.2, LINE, "middle", 700)
            if name == "front":
                s.across(to((0, -half[1], -half[2])), to((0, half[1], -half[2])), to((0, 0, -half[2]))[1] + 5, mm(2 * half[1]))
                s.upright(to((0, -half[1], -half[2])), to((0, -half[1], half[2])), to((0, -half[1], 0))[0] - 6, mm(2 * half[2]))
            if name == "side":
                s.across(to((-half[0], 0, -half[2])), to((half[0], 0, -half[2])), to((0, 0, -half[2]))[1] + 5, mm(2 * half[0]))
        s.view(draw([(v, f)], ISO, 0.86 * scale, 8), ISO, 0.86 * scale, ((0, 0, 0), (292, y)))  # smaller, so that they stay apart
        s.text(328, y - 14, part["name"], 4, weight=700)
        holds = {"shoulder-mount": ("Goes into the neck socket, 4 × M2 × 10.", "Carries a bracket each side, 2 × M2 × 12.", "Holds the shoulder yaw servo,", "2 × M2 × 8 and 2 × M2 × 6."),
                 "forearm-roll-link": ("Sits on the elbow servo, 8 × M3 × 6.", "Holds the forearm roll servo, 4 × M2 × 6."),
                 "wrist-flex-link": ("Sits on the forearm roll servo's horn, 4 × M3 × 6.", "Holds the wrist flex servo, 4 × M2 × 6."),
                 "trunk-bracket-left": ("On the trunk, 2 × M2 × 12 and 2 × M2 × 10.", "Two of them: the right one is its mirror image.")}[id]
        for k, words in enumerate((part["mass"] + ", PLA", *holds, part["number"] + ".stl")):
            s.text(328, y - 7.5 + 5 * k, words, 3.1, SOFT if words.endswith(".stl") else LINE)
    s.text(16, 281, "Drawn as they stand on the robot in the assembly posture. The parking pad, 10 × 10 × 4 mm, is glued to the roof and is not drawn here. The slanted views are not to scale.", 3.1, SOFT)
    return s


def sheets(scene, light, rows, pool=None):
    """The finished sheets. The views are rasterised in the pool: the first pass collects them, the second places them."""
    wanted, done = [], []

    def collect(meshes, view, scale, dots=10.0):
        wanted.append((meshes, view, scale, dots))
        return (0, 0, 1, 1), b""

    def placed(meshes, view, scale, dots=10.0):
        return done.pop(0)

    def every(draw):
        return (("general", general(scene, light, draw)), ("exploded", exploded(scene, light, draw, rows)), ("parts-list", parts_list(rows)), ("on-the-stand", on_stand(scene, light, draw)),
                ("inside", inside(scene, light, draw)), ("printed-parts", printed(scene, light, draw)))

    every(collect)
    done = list((pool.imap if pool else map)(picture, wanted))
    return [dict(file=f"{s.number}-{name}.svg", title=s.title, svg=s.svg()) for name, s in every(placed)]
