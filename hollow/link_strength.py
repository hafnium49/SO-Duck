"""The forearm link and the shoulder part Rotation_Pitch_SO101 in falls and in walking: the record is LINK_STRENGTH.md, the figures link_strength.txt.

    python spikes/walking/mount_loads.py <Open_Duck_Playground> <policy.onnx> --limits 0.12,0.15,0.8 --out loads.npz
    python hollow/link_strength.py loads.npz            # about half an hour; without the file the falls alone
    python hollow/link_strength.py --part elbow_to_forearm_roll --element 0.5

The cubes, the solver, the average over a small ball and the fatigue curve are those of fine_strength.py and walk_strength.py, which judge the neck mount.
What is different here:

- **Loads in a fall.** The falls are fine_strength.py's ordinary and harder ones: twelve directions, three stances, three pushes, two answers of the
  program. What each joint of the arm carries is read in the joint's own frame. The printed parts are springs in the simulation (GIVE_DEG): between
  rigid links the blows come out half as large again.
- **Loads in a walk.** mount_loads.py keeps each joint's load, read the same way, beside the mount's. An arm that flies free and is driven by the mount's
  load alone gives the same within 2 % (rms), which checks both.
- **How a part is held.** Its horn's side by a stiff disc of 20 mm on the face of the round end. The far side by a disc of the same size that takes no torque
  about the joint, because the idler turns on a bearing. Nothing is judged within 2 mm of the discs.
- **How it goes on.** Its round ends open over the servo as it is pushed on. For that it is held at its seat alone, and the two ends are pushed apart and may lean.
- **How a part is loaded.** The servo in its seat is a solid block that sticks to the plastic it touches, and carries the load of the joint.

Each fall and each walk is judged at the places that all of them together stress most.
"""

import argparse
import multiprocessing
import os
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE / "cad"), str(HERE.parent / "spikes" / "falls")]

import falls  # noqa: E402
import fine_strength as fine  # noqa: E402
import params  # noqa: E402
import parts  # noqa: E402
import stock  # noqa: E402
import strength  # noqa: E402
import walk_strength as walk  # noqa: E402

s = fine.s
OUT = HERE / "link_strength.txt"
CUBES_MM = (0.5, 0.4)
PLACES = 4000
BODIES = ("upper_mount", "shoulder_yaw_linkage", "shoulder_pitch_linkage", "forearm_pitch_linkage", "forearm_roll_linkage", "wrist_flex_linkage", "gripper")
# How far each printed part turns about its body's x, y and z, degrees per N m, between the servo's horn that holds it and the servo it holds.
# The mount: about the trunk's block and with its screwed foot (fine_strength.py). The others: this program, and for the upper arm the stock part as printed.
GIVE_DEG = {
    "upper_mount": (0.157, 0.200, 0.175),
    "shoulder_yaw_linkage": (0.101, 0.077, 0.118),
    "shoulder_pitch_linkage": (0.211, 0.282, 0.397),
    "forearm_pitch_linkage": (0.283, 0.118, 0.317),
    "forearm_roll_linkage": (0.216, 0.327, 0.245),
}
MOUNT_FOOT_M = (0.0, 0.0, 0.09)
DAMPING = 0.05  # of critical, as in spikes/walking
DISC_RADIUS_MM, DISC_DEPTH_MM, DISC_EDGE_MM = 10.0, 8.0, 2.0
DISC_MPA, SERVO_MPA = 30000.0, 2500.0
OPEN_RADIUS_MM = 9.0  # where the horn and the idler push the round ends apart
FORCE_N = 20.0  # the force that counts as much as 1 N m where loads are sorted by size
"""The two parts: the joint whose load each carries, its solid, the servo in its seat, and the faces of its round ends at the horn and at the idler (z mm)."""
LINKS = {
    "elbow_to_forearm_roll": ("forearm_pitch_linkage", lambda h: stock.tessellate(parts.forearm_link(), min(0.05, h / 10), 0.2), lambda: placed(stock.servo_mesh(), parts.roll_servo_frame()), (0.0, 36.4)),
    "Rotation_Pitch_SO101": ("shoulder_yaw_linkage", lambda h: stock.mesh("shoulder_pitch_link"), lambda: stock.mesh("shoulder_pitch_case"), (0.0, -36.4)),
}


def placed(mesh, frame):
    out = mesh.copy()
    out.apply_transform(frame)
    return out


# --- the loads ---------------------------------------------------------------------------------------------------------


def joint_loads(m, d, ids):
    """(bodies, 6): the force N and the moment N m that each body gets from the one before it, in its own frame about its joint."""
    out = np.empty((len(ids), 6))
    for row, body in zip(out, ids):
        turn = d.xmat[body].reshape(3, 3)
        force = d.cfrc_int[body, 3:]
        row[:] = np.r_[turn.T @ force, turn.T @ (d.cfrc_int[body, :3] + np.cross(d.subtree_com[m.body_rootid[body]] - d.xpos[body], force))]
    return out


def below(m, body):
    """The body and all that hangs on it."""
    out = []
    for b in range(m.nbody):
        up = b
        while up not in (0, body):
            up = m.body_parentid[up]
        if up == body != 0:
            out.append(b)
    return out


def giving_robot(give=1.0):
    """The model of spikes/falls with every printed part of the arm as a spring about three axes. give: how many times GIVE_DEG; 0 leaves the links rigid."""
    stiff = falls.load()
    if not give:
        return stiff
    d = mujoco.MjData(stiff)
    mujoco.mj_forward(stiff, d)
    here = os.getcwd()
    os.chdir(falls.MODEL.parent)  # as falls.load() does, for the meshes
    try:
        spec = mujoco.MjSpec.from_file(falls.MODEL.name)
        for name, degrees in GIVE_DEG.items():
            body = stiff.body(name).id
            inertia = sum(stiff.body_mass[b] * np.sum((d.xipos[b] - d.xpos[body]) ** 2) for b in below(stiff, body))
            for axis, degree in zip(np.eye(3), degrees):
                stiffness = 1 / np.radians(give * degree)
                joint = spec.body(name).add_joint()
                joint.name, joint.type, joint.axis = f"give_{name}_{'xyz'[int(axis.argmax())]}", mujoco.mjtJoint.mjJNT_HINGE, axis
                joint.pos = MOUNT_FOOT_M if name == "upper_mount" else (0, 0, 0)
                joint.stiffness, joint.damping = [stiffness, 0, 0], [2 * DAMPING * np.sqrt(stiffness * inertia), 0, 0]
        m = spec.compile()
    finally:
        os.chdir(here)
    m.geom_contype[np.arange(m.ngeom) != m.geom("floor").id] = 2  # the robot meets the floor, not itself
    return m


def _fall(task):
    """One fall's loads in every joint, or None where falls.py does not call it one."""
    contact, stance, k, option, push, give = task
    m = giving_robot(give)
    m.geom_solref[:, 0] = falls.CONTACTS[contact]
    turn = 2 * np.pi * k / fine.ROUND["directions"]
    direction = f"{np.degrees(turn):.0f} deg"
    ids, record, usual = [m.body(b).id for b in BODIES], [], (falls.PUSH_N, falls.DIRECTIONS)

    def observe(m, d):
        if d.time >= falls.SETTLE_S - 1e-9:
            mujoco.mj_rnePostConstraint(m, d)
            record.append(joint_loads(m, d, ids))

    falls.PUSH_N, falls.DIRECTIONS = push * usual[0], {direction: (np.cos(turn), np.sin(turn))}
    try:
        result = falls.run(m, (falls.stances() | {"carry": falls.carry_stance()})[stance], option, direction, falls.torque_limits(), observe=observe)
    finally:
        falls.PUSH_N, falls.DIRECTIONS = usual
    if "error" in result:
        raise ValueError(f"{stance} {contact}: {result['error']}")
    return (contact, stance, direction, f"{option}, {push:.2f} of the push"), np.array(record, np.float32) if result["fell"] else None


def fall_loads(give=1.0):
    """{fall: (times, bodies, 6)} for every fall that fine_strength.all_round() judges the mount in, but for its stiffest contacts."""
    tasks = [(contact, stance, k, option, push, give) for contact in falls.CONTACTS for stance in ("walking", "reaching", "carry")
             for k in range(fine.ROUND["directions"]) for option in ("hold_low", "limp") for push in fine.ROUND["pushes"]]
    with multiprocessing.get_context("fork").Pool(os.cpu_count()) as pool:
        return {fall: rows for fall, rows in pool.imap(_fall, tasks, chunksize=4) if rows is not None}


def read_walks(path):
    """{robot: [each walk's load in every joint, (times, bodies, 6)]}, as mount_loads.py keeps them beside the mount's."""
    data, out = np.load(path), {}
    for key in data.files:
        if key.startswith("walk; ") and key.endswith("|arm"):
            out.setdefault(key[6:].split(",")[0], []).append(data[key])
    if not out:
        raise ValueError(f"{path} holds no loads of the arm's joints")
    return out


def steps_of(path):
    """{robot: rows of a foot's step in its walks}, fewer at a quicker gait, as mount_loads.py says beside each walk."""
    data = np.load(path)
    return {key[6:].split(",")[0]: int(data[key][0]) for key in data.files if key.startswith("walk; ") and key.endswith("|step")}


# --- the parts ---------------------------------------------------------------------------------------------------------


def discs(points, faces):
    """Which points lie in the stiff discs on the round ends' faces, seen from outside the part: beyond the horn's, and from the idler's back toward it."""
    horn, idler = faces
    toward = np.sign(idler - horn)
    z = points[:, 2]
    beside = np.hypot(points[:, 0], points[:, 1]) < DISC_RADIUS_MM
    on_horn = (toward * (z - horn) >= -1e-6) & (toward * (z - horn) <= DISC_DEPTH_MM + 1e-6)
    on_idler = (toward * (idler - z) >= -1e-6) & (toward * (idler - z) <= DISC_DEPTH_MM + 1e-6)
    return beside & on_horn, beside & on_idler


class Link:
    """A printed part between two servos: its stresses under a unit load on the servo in its seat, and how far that turns."""

    def __init__(self, name, h, solid_zones=None):
        self.name, self.h = name, h
        self.body_index = BODIES.index(LINKS[name][0])
        _, mesh, servo, faces = LINKS[name]
        mesh, servo, infill = mesh(h), servo(), params.part_infill(name)
        layers = params.part_layers(name)
        if layers[0] != 1:
            raise ValueError("fine_strength.py takes the layers across y")
        low, cells, skin, core = fine.grid(mesh, h, params.part_wall_mm(name), layers)
        centres = low + h * (cells + 0.5)
        solid = in_zones(centres, params.link_zones(name) if solid_zones is None else solid_zones)
        skin[solid] += core[solid]
        core[solid] = 0
        self.grams = params.DENSITY * 1e-6 * h**3 * float((skin + infill * core).sum())
        modulus = s.E_PLASTIC_MPA * (skin + infill**2 * core)
        # the discs and the servo, on the same grid, where the part is not
        corners = np.minimum(servo.bounds[0], (-DISC_RADIUS_MM, -DISC_RADIUS_MM, min(faces))), np.maximum(servo.bounds[1], (DISC_RADIUS_MM, DISC_RADIUS_MM, max(faces)))
        first, last = np.floor((corners[0] - low) / h).astype(int) - 1, np.ceil((corners[1] - low) / h).astype(int) + 1
        there = np.zeros(last - first, bool)
        inside = np.all((cells >= first) & (cells < last), axis=1)
        there[tuple((cells[inside] - first).T)] = True
        block = np.argwhere(~there) + first
        on_disc = np.any(discs(low + h * (block + 0.5), faces), axis=0)
        in_servo = s.cells_inside(servo, h, low + h * first, last - first)[~there] & ~on_disc
        more = [(cells, skin, core, modulus, False), *((block[some], 0.0, 0.0, stiffness, which) for some, stiffness, which in ((on_disc, DISC_MPA, False), (in_servo, SERVO_MPA, True)))]
        cells = np.vstack([row[0] for row in more])
        skin, core, modulus, is_servo = (np.concatenate([np.broadcast_to(row[k], len(row[0])) for row in more]) for k in (1, 2, 3, 4))
        shift = np.minimum(cells.min(axis=0), 0)
        shift -= shift % 2
        low, cells = low + h * shift, cells - shift
        order = np.lexsort(cells.T[::-1])  # as fine_strength.grid gives them
        cells, skin, core, modulus, is_servo = (row[order] for row in (cells, skin, core, modulus, is_servo))
        centres = low + h * (cells + 0.5)

        def held(nodes):
            behind = [np.abs(nodes[:, 2] - face) >= DISC_EDGE_MM - 0.01 for face in faces]
            on_horn, on_idler = discs(nodes, faces)
            return (on_horn & behind[0]) | (on_idler & behind[1])

        body = fine.Cubes(h, low, cells, modulus, held)
        body.weight = np.bincount(body.corners.ravel(), np.repeat(is_servo / 8, 8), len(body.nodes)) * ~body.fixed
        zero = np.zeros(3)
        moves = body.solve([fine.spread(body, force, zero, zero) for force in np.eye(3)] + [fine.spread(body, zero, moment, zero) for moment in 1000 * np.eye(3)])
        moves = self.let_turn(body, moves, faces)
        self.give = seat_turn(body, moves)
        edge = body.nodes[(np.hypot(*body.nodes[:, :2].T) < DISC_RADIUS_MM + 0.3) & np.any([np.abs(body.nodes[:, 2] - face) < 0.6 for face in faces], axis=0)]
        pick = np.flatnonzero((skin > 0) & strength.judged_cubes(Judged(skin, core), layers, 0))
        leave = fine.cKDTree(edge).query(centres[pick], distance_upper_bound=DISC_EDGE_MM)[0] < DISC_EDGE_MM
        self.judge = fine.Judge(body.stress(moves, pick), centres[pick], skin[pick], h, leave=leave)
        body.free()
        self.part = (h, low, cells, skin, core, modulus, is_servo, pick, leave)
        self.faces = faces

    def opened(self):
        """(force N, share of the strength used) when the two round ends are opened by 1 mm in all, as the horn and the idler do when the part goes on.
        The part is held by the servo in its seat, and its ends are free to lean."""
        h, low, cells, skin, core, modulus, is_servo, pick, leave = self.part
        plastic = skin + core > 0
        servo = fine.cKDTree(low + h * (cells[is_servo] + 0.5))
        kept = plastic | is_servo
        body = fine.Cubes(h, low, cells[kept], modulus[kept], lambda nodes: servo.query(nodes, distance_upper_bound=0.9 * h)[0] < 0.9 * h)
        toward = np.sign(self.faces[1] - self.faces[0])
        ends = [np.flatnonzero((np.hypot(*body.nodes[:, :2].T) < OPEN_RADIUS_MM) & (np.abs(body.nodes[:, 2] - face) < 0.6 * h) & ~body.fixed) for face in self.faces]
        if not all(len(end) for end in ends):
            raise ValueError("no plastic on a round end's face")
        push = [(end, np.tile((0, 0, way * toward / len(end)), (len(end), 1))) for end, way in zip(ends, (-1.0, 1.0))]
        moves = body.solve([tuple(np.concatenate(both) for both in zip(*push))])
        gap = toward * (moves[ends[1], 2, 0].mean() - moves[ends[0], 2, 0].mean())
        renumbered = np.cumsum(kept) - 1
        judge = fine.Judge(body.stress(moves, renumbered[pick]), low + h * (cells[pick] + 0.5), skin[pick], h, leave=leave)
        body.free()
        return 1 / gap, 1 / judge.weakest([[1 / gap]])[1][0]

    @staticmethod
    def let_turn(body, moves, faces):
        """The same moves with the idler's disc turned so far about the joint that it takes no torque."""
        toward = np.sign(faces[1] - faces[0])
        idler = np.flatnonzero(body.fixed & (toward * (body.nodes[:, 2] - np.mean(faces)) > 0))
        given = np.zeros((len(body.nodes), 3, 1))
        given[idler, :, 0] = np.cross((0, 0, 1.0), body.nodes[idler]) / 100
        turned, forces = fine.moved(body, idler, given)
        arm = body.nodes[idler]
        torque = lambda acting: np.cross(arm[:, :, None], acting, axis=1).sum(axis=0)[2]  # noqa: E731
        return (moves - turned * (torque(forces_on(body, idler, moves)) / torque(forces))).astype(np.float32)


class Judged:
    """What strength.judged_cubes asks of a mesh."""

    def __init__(self, skin, core):
        self.skin, self.core = skin, core


def forces_on(body, tied, moves):
    """The forces N that hold these nodes under the given moves, (tied, 3, cases)."""
    stiffness = s.element_stiffness(1.0) * body.h
    touched = np.flatnonzero(np.isin(body.corners, tied).any(axis=1))
    freedoms = (3 * body.corners[touched][:, :, None] + np.arange(3)).reshape(-1, 24)
    cases = moves.shape[2]
    each = np.einsum("ij,mjk->mik", stiffness, moves.reshape(-1, cases)[freedoms].astype(float)) * body.modulus[touched][:, None, None]
    out = np.zeros((3 * len(body.nodes), cases))
    for k in range(cases):
        np.add.at(out[:, k], freedoms.ravel(), each[:, :, k].ravel())
    return out.reshape(-1, 3, cases)[tied]


def seat_turn(body, moves):
    """How far the servo turns about x, y and z, degrees per N m of a moment about the same axis."""
    rows = np.flatnonzero(body.weight)
    weight = body.weight[rows] / body.weight.sum()
    arm = body.nodes[rows] - weight @ body.nodes[rows]
    turned = np.einsum("n,nik->ik", weight, np.cross(arm[:, :, None], moves[rows, :, 3:].astype(float), axis=1))
    return np.degrees(np.diag(np.linalg.solve((weight @ (arm**2).sum(axis=1)) * np.eye(3) - (arm * weight[:, None]).T @ arm, turned)))


def in_zones(points, zones):
    """Which points lie in one of these boxes (x0, x1, y0, y1, z0, z1). A point on a face belongs to the box above it, so that two boxes that
    touch leave no slit: on cubes of 0.4 mm whole rows of centres lie on faces."""
    out, points = np.zeros(len(points), bool), points + 1e-6
    for x0, x1, y0, y1, z0, z1 in zones:
        out |= np.all((points >= (x0, y0, z0)) & (points < (x1, y1, z1)), axis=1)
    return out


# --- the judgement -----------------------------------------------------------------------------------------------------


def extremes(rows, directions=150):
    """The rows that are the largest in some direction, a force of FORCE_N counting as 1 N m."""
    sized = rows / ([FORCE_N] * 3 + [1.0] * 3)
    return rows[np.unique((sized @ np.random.default_rng(0).normal(size=(directions, 6)).T).argmax(axis=0))]


def judge_falls(link, histories):
    """{fall: (factor, its place)}: each fall at the places that all of them together stress most."""
    loads = {fall: rows[:, link.body_index] for fall, rows in histories.items()}
    loads = {fall: rows[strength.fall_vertices(rows.astype(float))].astype(np.float32) for fall, rows in loads.items()}
    judge, worst = link.judge, extremes(np.vstack(list(loads.values()))).astype(np.float32)
    used = np.concatenate([np.maximum(*judge.use(judge.stress[some], worst)).max(axis=0) for some in np.array_split(judge.judged, len(judge.judged) // 20000 + 1)])
    points = judge.centres[judge.judged[np.argsort(-used)[:PLACES]]]
    stress, filled = judge.average(points)
    stress, points = stress[filled >= fine.LEAST_WALL], points[filled >= fine.LEAST_WALL]
    out = {}
    for fall, rows in loads.items():
        use = np.maximum(*judge.use(stress, rows)).max(axis=0)
        out[fall] = 1 / float(use.max()), points[int(use.argmax())]
    return out


def fall_lines(found, title):
    lines = [title, "", "| Part | Contacts | Falls | Lowest factor | One in ten under | Half under | Under 1 | Weakest at (x, y, z mm) |", "| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |"]
    for name, judged in found.items():
        for contact in dict.fromkeys(fall[0] for fall in judged):
            its = {fall: value for fall, value in judged.items() if fall[0] == contact}
            factors = np.array([factor for factor, _ in its.values()])
            _, place = min(its.values(), key=lambda value: value[0])
            lines.append(f"| {name} | {contact} | {len(its)} | {factors.min():.2f} | {np.quantile(factors, 0.1):.2f} | {np.median(factors):.2f} | {(factors < 1).sum()} | {np.round(place, 1).tolist()} |")
    return lines


def walk_lines(found, walks):
    """found: {(part, cube size): judge_walks(...)}."""
    sizes = list(dict.fromkeys(h for _, h in found))
    lines = [f"Walking at full stick, the arm at fold_waypoint: hours until the fatigue life is used up, on cubes of {' and '.join(f'{h:g}' for h in sizes)} mm.", "",
             "| Part | Robot | Nine in ten last longer | Half last longer | Weakest at (x, y, z mm) |", "| --- | --- | ---: | ---: | --- |"]
    for name in dict.fromkeys(name for name, _ in found):
        for robot in walks:
            both = lambda curve: " / ".join(walk.two_digits(found[name, h][robot, curve][0]) for h in sizes)  # noqa: E731
            lines.append(f"| {name} | {robot} | {both('design')} | {both('half')} | {np.round(found[name, sizes[-1]][robot, 'design'][1], 1).tolist()} |")
    return lines


def judge_walks(link, walks, step):
    """{(robot, curve): (hours, its place)}. step: {robot: rows of a foot's step}."""
    lives = {}
    for robot, its in walks.items():
        rows = [each[:, link.body_index] for each in its]
        of_a_step = step.get(robot, walk.STEP)
        read = walk.places(link.judge, rows, of_a_step)
        lives.update({(robot, curve): walk.hours(rows, *read, curve, of_a_step) for curve in walk.CURVES})
    return lives


def study(name, h, histories, walks, step, first):
    """All that is asked of one part on one size of cubes: (its line or None, its falls, its walks). Nothing of the solve is kept."""
    link = Link(name, h)
    line = None
    if first:
        line = (f"{name}: {link.grams:.1f} g by its cubes, turns {', '.join(f'{v:.3f}' for v in link.give)} degrees per N m about its x, y and z. "
                "Its round ends open by 1 mm in all under {:.0f} N, at {:.2f} of its strength.".format(*link.opened()))
    return line, judge_falls(link, histories), judge_walks(link, walks, step)


def report(found, walks, rigid=False):
    """found: {(part, cube size): study(...)}."""
    names, sizes = (list(dict.fromkeys(key[k] for key in found)) for k in (0, 1))
    lines = ["The forearm link and the shoulder part, the cautious model of the print. Simulation only.", "", *(found[name, sizes[0]][0] for name in names)]
    for h in sizes:
        lines += ["", *fall_lines({name: found[name, h][1] for name in names}, f"Falls, cubes of {h:g} mm, the arm {'rigid' if rigid else 'giving as its parts do'}:")]
    if walks:
        lines += ["", *walk_lines({key: its for key, (_, _, its) in found.items()}, walks)]
    return lines


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("loads", type=Path, nargs="?", help="the walks, by spikes/walking/mount_loads.py")
    ap.add_argument("--part", choices=LINKS, action="append")
    ap.add_argument("--element", type=float, action="append", help="cubes of this edge, mm")
    ap.add_argument("--rigid", action="store_true", help="falls of an arm that gives nowhere, for comparison")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args()
    names, sizes = args.part or list(LINKS), args.element or CUBES_MM
    histories, walks = fall_loads(0.0 if args.rigid else 1.0), read_walks(args.loads) if args.loads else {}
    step = steps_of(args.loads) if args.loads else {}
    found = {(name, h): study(name, h, histories, walks, step, h == sizes[0]) for name in names for h in sizes}
    walk.write(args.out, report(found, walks, args.rigid))


if __name__ == "__main__":
    main()
