"""The Duck's own trunk under the arm, with the two brackets that lead its load round the neck socket: TRUNK_BRACKETS.md, the figures trunk_brackets.txt.

    python hollow/trunk_brackets.py loads.npz [more.npz]     # an hour and a half on four cores, 8 GB of memory
    python hollow/trunk_brackets.py loads.npz --units u.npz  # the same, the unit loads kept in u_*.npz or taken from there: a quarter of an hour

with OMP_NUM_THREADS=1 and OPENBLAS_NUM_THREADS=1 before it: four processes with four threads each take thirty times as long.

loads.npz is what walk_strength.py reads: spikes/walking/mount_loads.py makes it from the owner's private walking policy, so it is not
in this repository. The falls are fine_strength.py's, all round.

Three bodies are solved for unit loads on cubes: the mount's foot, held at the yaw servo; upstream's `trunk_top` with both brackets on it,
the hip yaw servos screwed under them and held in their middle; and one bracket alone, held under its four servo screws. Mount and trunk
press on each other only where they touch (saddle_loads.py's patches, and the saddle's sides against the brackets) and are joined by the
four neck screws and the brackets' four. For every load the forces there are solved with both sides giving, contacts that only push, and
screws that yield at saddle_loads.ALLOWANCE_N. Stress is judged as fine_strength.py and walk_strength.py judge the mount's: averaged
within 0.45 mm, weaker across the layers, each step of a foot one cycle.

What is assumed of the trunk: printed flat, two walls of 0.45 mm, 15 % infill and three end layers, upstream's "standard PLA with 15 %
infill". What is left out: friction, the screws' preload, the plastic within CLAMPED_MM of a servo screw's axis, which its head clamps, and under
the heads the pull across the plate's layers that a screwed joint cannot pass on (Pressed).
"""

import argparse
import multiprocessing
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE / "cad")]

import fine_strength as fine  # noqa: E402
import params  # noqa: E402
import parts  # noqa: E402
import saddle_loads as saddle  # noqa: E402
import strength  # noqa: E402
import walk_strength as walk  # noqa: E402

OUT = HERE / "trunk_brackets.txt"
CUBE_MM = {"mount": 0.5, "trunk": 0.75, "bracket": 0.5}
TRUNK_PRINT = {"wall": 0.9, "infill": 0.15, "caps": 0.6}
BRACKET_WALL_MM = 9.0  # solid
CLAMP_FADE_MM = (1.9, 4.3)  # a screw's head presses bracket, plate and servo into one under itself, and less and less out to here: 30 degrees through the seat
CLAMPED_MM = 2.5
STACK_MM = (4.5, 80.0, 86.5)  # how far from a servo screw's axis, and between which heights, the plate lies pressed between bracket and servo
HEAD_MM = 1.9
STEEL = 60.0  # stiffness of a screw, in solid PLA's: 200 GPa, on the four cubes that stand for its core
CASE = 0.83  # of a servo's case
SERVO_TOP_MM = 81.0  # its top, under the plate
CASE_DEEP_MM = 4.0
CASE_MM = ((-54.1, -8.9), (22.8, 47.4), (49.8, 80.2))  # a hip yaw servo in the trunk, left side
CASE_HOLES_MM = (((-48.0, -27.5), 45.5, 50.5), ((-51.8, -27.5), 79.0, 84.0))  # x of its screws below and above, and the heights they join it to the trunk over
HELD_MM = ((-45.0, -18.0), (29.0, 41.0), (52.0, 66.0))  # where a servo is held: its middle, which carries the leg
FLANK_MM = (-57.0, -36.0, 87.0, 98.5)  # where a bracket's upright faces the saddle's side: x and z
SCREWS = np.vstack([saddle.SCREWS, [(x, side * parts.SADDLE_HALF_MM, z) for side in (1, -1) for x, z in parts.BRACKET_SCREWS_MM]])
NECK_SCREWS = len(saddle.SCREWS)
PLACES = (*saddle.PLACES, "flank")
# The bracket's screws are turned home with the saddle on its block, so there is no gap there. The rest as drawn, or all closed but the
# plug's underside, which stands clear.
GAPS_MM = {title: tuple({"heel": 0.0, "floor": saddle.GAPS_MM["as drawn"][1]}.get(place, gap) for place, gap in zip(saddle.PLACES, saddle.GAPS_MM[name])) + (0.0,)
           for title, name in (("gaps as drawn", "as drawn"), ("gaps closed", "no gaps"))}
UP = {"z": np.array([[0, 1.0, 0], [0, 0, 1], [1, 0, 0]]), "x": np.array([[0, 0, 1.0], [1, 0, 0], [0, 1, 0]])}  # turns a part so that its layers lie across y, as fine_strength.py takes them


def contacts():
    """saddle_loads.patches() and the two sides of the saddle against the brackets, four patches each."""
    yield from saddle.patches()
    x0, x1, z0, z1 = FLANK_MM
    half = np.array([(x1 - x0) / 4, 0, (z1 - z0) / 4])
    for side in (1, -1):
        for i in (0.25, 0.75):
            for j in (0.25, 0.75):
                yield "flank", 1, -side, np.array([x0 + i * (x1 - x0), side * parts.SADDLE_HALF_MM, z0 + j * (z1 - z0)]), half


def solve_units(body, loads, pick, tol):
    """Stress of the picked cubes under each load, and how far each load's own nodes move under every other."""
    stress, gives = [], np.zeros((len(loads),) * 2)
    for start in range(0, len(loads), 2 * fine.LOADS_AT_ONCE):
        moves = body.solve(loads[start : start + 2 * fine.LOADS_AT_ONCE], tol=tol, limit=1500)
        for i, (rows, force) in enumerate(loads):
            gives[i, start : start + moves.shape[2]] = np.einsum("nd,ndk->k", force, moves[rows])
        stress.append(body.stress(moves, pick))
        print(f"  {min(start + 2 * fine.LOADS_AT_ONCE, len(loads))} of {len(loads)}", end="", flush=True)
    print()
    return np.concatenate(stress, axis=2), (gives + gives.T) / 2


def evenly(rows, weight, direction):
    return rows, (weight / weight.sum())[:, None] * direction


def mount_units(h):
    """fine_strength.Foot with the brackets' contacts and screws as well."""
    body = fine.mount(h, True, plug_held=False)
    nodes, stiff = body.nodes, np.bincount(body.corners.ravel(), np.repeat(body.skin + body.infill**2 * body.core, 8), len(body.nodes))
    patches, loads, areas, at, pushes, places = list(contacts()), [], [], [], [], []

    def add(place, area, rows, push, share):
        loads.append(evenly(rows, share * stiff[rows], push))
        places.append(place), areas.append(area), at.append((share * stiff[rows]) @ nodes[rows] / (share * stiff[rows]).sum()), pushes.append(push)

    for (place, axis, push, centre, size), share in zip(patches, fine.slopes(patches)):
        near = np.flatnonzero((np.abs(nodes[:, axis] - centre[axis]) <= 1.01 * h) & (share(nodes) > 0) & (stiff > 0))
        outward = -push * nodes[near][:, axis]
        near = near[outward >= outward.max() - 1e-6]
        add(place, float(np.prod(2 * size[size > 0])), near, push * np.eye(3)[axis], share(nodes[near]))
    for k, (x, y, z) in enumerate(SCREWS):
        middle = np.array([x, np.sign(y) * (parts.PLUG_HALF_MM - parts.PLUG_TAB_MM / 2 if k < NECK_SCREWS else (parts.BRACKET_PILOT_TO_MM + parts.SADDLE_HALF_MM) / 2), z])
        rows = np.flatnonzero(np.all(np.abs(nodes - middle) <= (1.1 + 0.6 * h, 2.6, 1.1 + 0.6 * h), axis=1))
        for axis in (0, 2):
            add("screw", 1.0, rows, np.eye(3)[axis], np.ones(len(rows)))
    pick = np.flatnonzero((body.skin > 0) & (body.centres[:, 2] < fine.FOOT_BELOW_MM))
    stress, gives = solve_units(body, loads, pick, 2e-5)
    centres = body.centres[pick]
    leave = fine.under_a_push(centres) | np.any([(np.hypot(centres[:, 0] - x, centres[:, 2] - z) < fine.HOLE_ROUND_MM) & (centres[:, 1] * y > 0) for x, y, z in SCREWS[NECK_SCREWS:]], axis=0)
    out = dict(stress=stress, centres=centres, skin=body.skin[pick], leave=leave, h=h, gives=gives, places=np.array(places), areas=np.array(areas), points=np.array(at), pushes=np.array(pushes))
    body.free()
    return out


def servo_screws():
    """x, |y| and the height of the head's seat of the four screws through each bracket."""
    inner = parts.HIP_SERVO_HOLES_MM[1][0]
    return [(x, y, parts.BLOCK_TOP_MM + (parts.BRACKET_SEAT_MM if y == inner else parts.BRACKET_BASE_MM)) for x, y in parts.BRACKET_SERVO_SCREWS_MM]


def faded(r):
    """How much of the full stiffness a screw's head gives the joint under it at this distance from its axis."""
    return np.clip((CLAMP_FADE_MM[1] - r) / np.ptp(CLAMP_FADE_MM), 0.01, 1)


def duck_part(name):
    """One of the trunk's meshes in the trunk's frame, mm."""
    import trimesh

    root = ET.parse(HERE / "robot.xml").getroot()
    geom = root.find(f".//body[@name='trunk_assembly']/geom[@mesh='{name}']")
    if geom.get("quat"):
        raise ValueError(f"{name} is turned in the model")
    mesh = trimesh.load(HERE / root.find(f".//asset/mesh[@name='{name}']").get("file"))
    mesh.apply_scale(1000.0)
    mesh.apply_translation(1000 * np.array(geom.get("pos").split(), float))
    return mesh


def printed(solid):
    import trimesh

    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "part.stl"
        solid.exportStl(str(path), 0.03, 0.2)
        return trimesh.load(path)


def inside_box(o, box):
    mirrored = np.c_[o[:, 0], np.abs(o[:, 1]), o[:, 2]]
    return np.all([(mirrored[:, k] > low) & (mirrored[:, k] < high) for k, (low, high) in enumerate(box)], axis=0)


def more_cubes(low, h, turn, first, last, wanted):
    """The cells of the grid `low`, h whose middles, turned back, lie in the box first..last and are `wanted`."""
    ends = np.array([(np.array(first) + np.array(k) * (np.array(last) - first)) @ turn.T for k in np.ndindex(2, 2, 2)])
    base = np.floor((ends.min(axis=0) - low) / h).astype(int)
    cells = base + np.array(list(np.ndindex(*(np.ceil(np.ptp(ends, axis=0) / h).astype(int) + 2))))
    return cells[wanted((low + h * (cells + 0.5)) @ turn)]


def trunk_units(h):
    """trunk_top with the brackets, their steel screws and the hip yaw servos. The right servo is also let go, for the robot on its left leg."""
    turn, mesh = UP["z"], duck_part("trunk_top")
    matrix = np.eye(4)
    matrix[:3, :3] = turn
    mesh.apply_transform(matrix)
    low, cells, skin, core = fine.grid(mesh, h, TRUNK_PRINT["wall"], (1, TRUNK_PRINT["caps"]))
    at = (low + h * (cells + 0.5)) @ turn
    keep = at[:, 0] > -63.0  # nothing behind the block carries this load
    cells, skin, core = cells[keep], skin[keep], core[keep]
    bracket, screws = printed(parts.trunk_bracket(1)), servo_screws()
    off = lambda o: np.min([np.hypot(o[:, 0] - x, np.abs(o[:, 1]) - y) for x, y, _ in screws], axis=0)

    def steel(o):
        out = np.zeros(len(o), bool)
        for x, y, seat in screws:
            r = np.hypot(o[:, 0] - x, np.abs(o[:, 1]) - y)
            out |= ((r < 0.93) & (o[:, 2] > seat - 9.9) & (o[:, 2] < seat + 1.2)) | ((r < HEAD_MM) & (o[:, 2] > seat) & (o[:, 2] < seat + 1.2))
        return out

    def in_bracket(o):  # joined to the plate where the heads clamp it, and nowhere else
        here, r = bracket.contains(np.c_[o[:, 0], np.abs(o[:, 1]), o[:, 2]]), off(o)
        top = parts.BLOCK_TOP_MM
        return (here & ((o[:, 2] > top + 0.9) | (r < CLAMP_FADE_MM[1]))) | ((r < CLAMP_FADE_MM[1]) & (r > 0.9) & (o[:, 2] > top - 1.0) & (o[:, 2] < top + 1.1))

    def in_servo(o):
        out = inside_box(o, CASE_MM) | steel(o)
        for reach, (xs, bottom, top) in zip((2.0, 3.5), CASE_HOLES_MM):
            out |= np.any([np.hypot(o[:, 0] - x, np.abs(o[:, 1]) - y) < reach for x in xs for y in parts.HIP_SERVO_HOLES_MM[1]], axis=0) & (o[:, 2] > bottom) & (o[:, 2] < top)
        return out

    key, trunk = (lambda c: c @ np.array([10**8, 10**4, 1])), np.ones(len(cells), bool)
    for wanted, share, first, last in ((in_bracket, 1.0, (-60, -50, 84), (-21, 50, 101)), (in_servo, CASE, (-56, -49, 45), (-8, 49, 92))):
        new = more_cubes(low, h, turn, first, last, wanted)
        new = new[~np.isin(key(new), key(cells))]
        cells, skin, core, trunk = np.vstack([cells, new]), np.r_[skin, np.full(len(new), share)], np.r_[core, np.zeros(len(new))], np.r_[trunk, np.zeros(len(new), bool)]
    order = np.lexsort(cells.T[::-1])
    cells, skin, core, trunk = cells[order], skin[order], core[order], trunk[order]
    at = (low + h * (cells + 0.5)) @ turn
    joint = ~trunk & (at[:, 2] > parts.BLOCK_TOP_MM - 1.0) & (at[:, 2] < parts.BLOCK_TOP_MM + 0.9)
    skin[joint] *= faded(off(at[joint]))
    metal = steel(at)
    skin[metal], core[metal] = STEEL, 0
    trunk &= ~metal
    given = skin + TRUNK_PRINT["infill"] ** 2 * core
    body = fine.Cubes(h, low, cells, fine.s.E_PLASTIC_MPA * given, lambda n: inside_box(n @ turn, HELD_MM))
    nodes = body.nodes @ turn
    stiff = np.bincount(body.corners.ravel(), np.repeat(given, 8), len(nodes)) * ~body.fixed
    patches, loads = list(contacts()), []
    for (place, axis, push, centre, size), share in zip(patches, fine.slopes(patches)):
        there = (share(nodes) > 0) & (stiff > 0)
        if place == "flank":
            rows = np.flatnonzero(there & (np.abs(nodes[:, 1] - centre[1]) < 1.4 * h) & (nodes[:, 2] > 86.7))
            rows = rows[np.abs(nodes[rows][:, 1]) <= np.abs(nodes[rows][:, 1]).min() + 1e-6]
        else:  # the trunk's face lies up to 0.45 mm beyond the mount's
            rows = np.flatnonzero(there & (push * (centre[axis] - nodes[:, axis]) > -0.6 * h) & (push * (centre[axis] - nodes[:, axis]) < 0.45 + 1.01 * h))
            outward = push * nodes[rows][:, axis]
            rows = rows[outward >= outward.max() - 1e-6]
        loads.append(evenly(rows, share(nodes[rows]) * stiff[rows], -push * np.eye(3)[axis] @ turn.T))
    for k, (x, y, z) in enumerate(SCREWS):
        wall = (15.0, 23.0) if k < NECK_SCREWS else (16.9, 21.1)
        side = np.sign(y) * nodes[:, 1]
        rows = np.flatnonzero((np.hypot(nodes[:, 0] - x, nodes[:, 2] - z) < 1.3 + h) & (side > wall[0]) & (side < wall[1]) & (stiff > 0))
        for axis in (0, 2):
            loads.append(evenly(rows, stiff[rows], -np.eye(3)[axis] @ turn.T))
    if min(len(rows) for rows, _ in loads) < 2:
        raise ValueError("a contact without plastic behind it")
    pick = np.flatnonzero((skin > 0) & trunk & (at[:, 0] > -62) & (np.abs(at[:, 1]) < 51))
    stress, gives = solve_units(body, loads, pick, 2e-4)
    # the right servo's clamp moved as a rigid box
    tied, middle, box = np.flatnonzero(body.fixed & (nodes[:, 1] < 0)), np.array([-31.5, -35.0, 59.0]) @ turn.T, np.zeros((len(nodes), 3, 6))
    for k, axis in enumerate(np.eye(3)):
        box[tied, :, k], box[tied, :, 3 + k] = axis, np.cross(axis, body.nodes[tied] - middle) / 100
    usual = body.solve
    body.solve = lambda some: usual(some, tol=1e-4, limit=1500)
    moves, acting = fine.moved(body, tied, box)
    hold = np.einsum("ndj,ndk->jk", box[tied], acting)
    pulls = np.array([np.einsum("nd,ndk->k", force, moves[rows]) for rows, force in loads])
    let_go = np.linalg.solve((hold + hold.T) / 2, pulls.T)
    one_leg = stress + np.einsum("nij,jk->nik", body.stress(moves.astype(np.float32), pick), let_go.astype(np.float32))
    where, centres = at[pick], (low + h * (cells + 0.5))[pick]
    leave = np.any([(np.hypot(where[:, 0] - x, where[:, 2] - z) < 3.2) & (where[:, 1] * y > 15 * abs(y)) for x, y, z in SCREWS[:NECK_SCREWS]], axis=0)
    leave |= (np.min([np.hypot(where[:, 0] - x, np.abs(where[:, 1]) - y) for x in parts.HIP_SERVO_HOLES_MM[0] for y in parts.HIP_SERVO_HOLES_MM[1]], axis=0) < CLAMPED_MM) & (where[:, 2] > 79) | inside_box(where, tuple((a - 3, b + 3) for a, b in HELD_MM))
    out = dict(stress=stress, one_leg=one_leg, centres=centres, skin=skin[pick], leave=leave, h=h, gives=gives, one_leg_gives=gives + pulls @ let_go)
    body.free()
    return out


def bracket_units(h):
    """The left bracket as its four screws clamp it: 1 N along x and z at each screw into the mount, 1 N outward on each quarter of its flank.

    Under each head the bracket, a column of the plate and the top of the servo's case are one, round a steel screw; the case is held
    CASE_DEEP_MM further down. The head's pressure fades outward, so the column gets softer from CLAMP_FADE_MM[0] to [1]: with
    a sharp edge there the bracket would be judged at a corner that it does not have, and each size of cube would say something else. Between the screws the bracket is free of the plate, which can only push it up."""
    turn = UP["x"]
    mesh, matrix = printed(parts.trunk_bracket(1)), np.eye(4)
    matrix[:3, :3] = turn
    mesh.apply_transform(matrix)
    low, cells, skin, core = fine.grid(mesh, h, BRACKET_WALL_MM, (1, 0.8))
    screws, inner, (case_top, top) = servo_screws(), parts.SADDLE_HALF_MM + parts.BRACKET_GAP_MM, (SERVO_TOP_MM, parts.BLOCK_TOP_MM)
    bottom = case_top - CASE_DEEP_MM

    def steel(o):
        out = np.zeros(len(o), bool)
        for x, y, seat in screws:
            r = np.hypot(o[:, 0] - x, o[:, 1] - y)
            out |= ((r < 0.93) & (o[:, 2] > seat - 9.9) & (o[:, 2] < seat + 1.2)) | ((r < HEAD_MM) & (o[:, 2] > seat) & (o[:, 2] < seat + 1.2))
        return out

    def below(o):
        r = np.min([np.hypot(o[:, 0] - x, o[:, 1] - y) for x, y, _ in screws], axis=0)
        case = np.all([(o[:, k] > a) & (o[:, k] < b) for k, (a, b) in enumerate((*CASE_MM[:2], (bottom, case_top)))], axis=0)
        return case | (r < CLAMP_FADE_MM[1]) & (o[:, 2] > case_top - 0.5) & (o[:, 2] < top) | steel(o)

    def given(o):
        r = np.min([np.hypot(o[:, 0] - x, o[:, 1] - y) for x, y, _ in screws], axis=0)
        return CASE * np.where(o[:, 2] > case_top, faded(r), 1)

    key, own = (lambda c: c @ np.array([10**8, 10**4, 1])), np.ones(len(cells), bool)
    new = more_cubes(low, h, turn, (-56, 20, bottom - 1), (-7, 50, top + 7), below)
    new = new[~np.isin(key(new), key(cells))]
    cells, skin, own = np.vstack([cells, new]), np.r_[skin + core, given((low + h * (new + 0.5)) @ turn)], np.r_[own, np.zeros(len(new), bool)]
    low, cells = low + h * cells.min(axis=0), cells - cells.min(axis=0)
    order = np.lexsort(cells.T[::-1])
    cells, skin, own = cells[order], skin[order], own[order]
    o = (low + h * (cells + 0.5)) @ turn
    metal = steel(o)
    skin[metal] = STEEL
    own &= ~metal
    body = fine.Cubes(h, low, cells, fine.s.E_PLASTIC_MPA * skin, lambda points: (points @ turn)[:, 2] < bottom + 0.6 * h)
    nodes, loads = body.nodes @ turn, []
    plastic = np.bincount(body.corners.ravel(), np.repeat(own, 8), len(nodes)) > 0
    for x, z in parts.BRACKET_SCREWS_MM:
        rows = np.flatnonzero(plastic & (np.hypot(nodes[:, 0] - x, nodes[:, 2] - z) < parts.BRACKET_HOLE_RADIUS_MM + h) & (nodes[:, 1] < inner + parts.BRACKET_UPRIGHT_MM))
        loads += [evenly(rows, np.ones(len(rows)), np.eye(3)[axis] @ turn.T) for axis in (0, 2)]
    for place, _, push, centre, size in contacts():
        if place == "flank" and push < 0:
            rows = np.flatnonzero(plastic & (nodes[:, 1] < inner + 0.6 * h) & (np.abs(nodes[:, 0] - centre[0]) <= size[0]) & (np.abs(nodes[:, 2] - centre[2]) <= size[2]))
            loads.append(evenly(rows, np.ones(len(rows)), np.eye(3)[1] @ turn.T))
    pick = np.flatnonzero(own & (skin > 0))
    stress, _ = solve_units(body, loads, pick, 1e-4)
    centres, o = (low + h * (cells + 0.5))[pick], o[pick]
    leave = np.any([(np.hypot(o[:, 0] - x, o[:, 1] - y) < CLAMPED_MM) & (o[:, 2] < seat + 0.1) for x, y, seat in screws], axis=0)
    leave |= np.any([np.hypot(o[:, 0] - x, o[:, 2] - z) < HEAD_MM for x, z in parts.BRACKET_SCREWS_MM], axis=0) & (o[:, 1] < inner + parts.BRACKET_UPRIGHT_MM + 0.1)
    body.free()
    return dict(stress=stress, centres=centres, skin=skin[pick], leave=leave, h=h)


def on_bracket(forces, places, pushes, side):
    """The forces between mount and trunk as bracket_units' eight for the bracket of one side: it gets the mount's, turned round."""
    pairs = np.flatnonzero(places == "screw").reshape(-1, 2)[NECK_SCREWS:]
    pairs = pairs[: len(pairs) // 2] if side > 0 else pairs[len(pairs) // 2 :]
    flank = np.flatnonzero((places == "flank") & (pushes[:, 1] * side < 0))
    return np.concatenate([-forces[..., pairs.ravel()], forces[..., flank]], axis=-1)


def _one(load):
    return saddle.flexible_contact(load, *_joint[0], allowance=_joint[1])[0]


def between(loads, mount, trunk_gives, gaps, allowance):
    """The forces between mount and trunk under each load, both sides giving."""
    global _joint
    usual = saddle.PLACES
    saddle.PLACES = PLACES  # flexible_contact looks a gap up by its place in this list
    try:
        _joint = (mount["gives"] + trunk_gives, mount["places"], mount["points"], mount["pushes"], mount["areas"], gaps), np.full(len(SCREWS), allowance) if np.isscalar(allowance) else allowance
        with multiprocessing.get_context("fork").Pool(saddle.WORKERS) as pool:
            return np.array(pool.map(_one, loads, chunksize=8), np.float32)
    finally:
        saddle.PLACES = usual


class Pressed(fine.Judge):
    """The plate under a servo screw's head. Bracket, plate and servo lie on each other there, held together by the screw and glued nowhere:
    where the bracket lifts, the steel pulls and the plate is only pressed less. The solver joins the three, so it shows a pull across the
    plate's layers that no screwed joint can pass on. Here that pull is left out, and all else that the plate bears stays."""

    def use(self, stress, loads):
        borne = np.einsum("lk,nik->lni", loads, stress)
        borne[..., 1] = np.minimum(borne[..., 1], 0)
        return fine.indices(borne, False)


def judge_of(units, stress="stress", squeeze_parts=True):
    return fine.Judge(units[stress], units["centres"], units["skin"], float(units["h"]), squeeze_parts, units["leave"])


def judges_of_trunk(units, stress="stress"):
    """The trunk away from the servos' screws, and what lies pressed under them."""
    where = units["centres"] @ UP["z"]
    off = np.min([np.hypot(where[:, 0] - x, np.abs(where[:, 1]) - y) for x in parts.HIP_SERVO_HOLES_MM[0] for y in parts.HIP_SERVO_HOLES_MM[1]], axis=0)
    under = (off < STACK_MM[0]) & (where[:, 2] > STACK_MM[1]) & (where[:, 2] < STACK_MM[2])
    given = units[stress], units["centres"], units["skin"], float(units["h"])
    return fine.Judge(*given, leave=units["leave"] | under), Pressed(*given, leave=units["leave"] | ~under)


def wear(judge, rows, stress, curve, step):
    """walk_strength.wear() as this judge reads the stresses."""
    limit, slope = walk.CURVES[curve]
    out = np.zeros(len(stress))
    for start in range(0, len(rows), 8 * step):
        used = np.maximum(*judge.use(stress, rows[start : start + 8 * step]))
        out += ((used.reshape(-1, step, len(stress)).max(axis=1) * strength.YIELD_XY_MPA / limit) ** slope).sum(axis=0)
    return out / walk.CYCLES


def hours(judge, forces, turn=np.eye(3), step=walk.STEP):
    """(design hours, hours half would last, where) for forces (steps, rows kept of a step, contacts). step: the rows that a foot's step has in the walk."""
    rows = forces.reshape(-1, forces.shape[2])
    top = rows[np.r_[np.argsort(-np.abs(rows).max(axis=1))[:150], np.linspace(0, len(rows) - 1, 200).astype(int)]]
    used = np.concatenate([np.maximum(*judge.use(judge.stress[some], top)).max(axis=0) for some in np.array_split(judge.judged, len(judge.judged) // 8000 + 1)])
    first = judge.judged[np.argsort(-used)[: 80 * walk.PLACES]]
    _, one = np.unique((judge.centres[first] // 0.7).astype(int), axis=0, return_index=True)
    middles = judge.centres[first[np.sort(one)][: walk.PLACES]]
    points = np.vstack([middles, (middles[:, None] + judge.h * (np.array(list(np.ndindex(2, 2, 2))) - 0.5)).reshape(-1, 3)])
    stress, filled = judge.average(points)
    stress, points = stress[filled >= fine.LEAST_WALL], points[filled >= fine.LEAST_WALL]
    shares = [wear(judge, rows, stress, curve, forces.shape[1]) for curve in ("design", "half")]
    lasted = len(forces) * step * walk.ROW_S / 3600
    return lasted / shares[0].max(), lasted / shares[1].max(), points[int(np.argmax(shares[0]))] @ turn


def units_of(path):
    units = {}
    for part, make in (("bracket", bracket_units), ("mount", mount_units), ("trunk", trunk_units)):
        kept = path and path.with_name(f"{path.stem}_{part}.npz")
        if kept and kept.exists():
            stored = np.load(kept)
            if str(stored["shape"]) == shape_of(part):
                units[part] = {key: stored[key] for key in stored.files if key != "shape"}
                continue
        print(part, flush=True)
        units[part] = make(CUBE_MM[part])
        if kept:
            np.savez(kept, shape=shape_of(part), **units[part])
    return units


def shape_of(part):
    """What the unit loads of a part hang on. The robot's weights are not among it: they only change the loads."""
    whole = shape_judged()
    mount, bracket = whole[: whole.index("; robot.xml")], whole[whole.index("Bracket:"):]
    return mount if part == "mount" else bracket


def shape_judged():
    """Which mount and brackets an output is of."""
    solid = parts.trunk_bracket(1)
    return f"{strength.shape_judged()} Bracket: {solid.Volume():.1f} mm3, {solid.Area():.1f} mm2, centre {np.round(solid.Center().toTuple(), 2).tolist()}."


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("loads", type=Path, nargs="+", help="walks, as walk_strength.py takes them")
    parser.add_argument("--units", type=Path)
    parser.add_argument("--robots", help="only these robots of the files, separated by commas")
    parser.add_argument("--no-falls", action="store_true", help="does not write trunk_brackets.txt")
    args = parser.parse_args()
    lines = []

    def say(text=""):
        print(text, flush=True)
        lines.append(text)

    walks, step = {}, {}                                         # step: rows of a foot's step, fewer at a quicker gait
    for path in args.loads:
        data = np.load(path)
        for key in data.files:
            if key.startswith("walk; ") and key.endswith("|walk"):
                robot, command = key.split("|")[0][6:].split(", ", 1)
                if not args.robots or robot in args.robots.split(","):
                    step[robot] = int(data[key[:-4] + "step"][0]) if key[:-4] + "step" in data.files else walk.STEP
                    walks.setdefault(robot, []).append(walk.worst_of_each_step(data[key], step=step[robot]))
    units = units_of(args.units)
    mount, trunk, bracket = units["mount"], units["trunk"], units["bracket"]
    places, pushes = mount["places"], mount["pushes"]
    pairs = np.flatnonzero(places == "screw").reshape(-1, 2)
    judges = {"trunk": judges_of_trunk(trunk), "trunk on one leg": judges_of_trunk(trunk, "one_leg"), "mount's foot": judge_of(mount, squeeze_parts=False), "bracket": judge_of(bracket)}
    loose = np.r_[np.full(NECK_SCREWS, 1e-3), np.full(len(SCREWS) - NECK_SCREWS, saddle.ALLOWANCE_N)]
    apart = tuple(9.0 if place in ("back", "floor", "side") else gap for place, gap in zip(PLACES, GAPS_MM["gaps as drawn"]))
    say("The Duck's trunk_top under the arm with the two brackets, the brackets, and the mount's foot between them. Simulation only.")
    say(shape_judged())
    say(f"trunk_top as {TRUNK_PRINT['wall']:g} mm of wall, {100 * TRUNK_PRINT['infill']:.0f} % infill and {TRUNK_PRINT['caps']:g} mm of end layers, printed flat. Cubes of {CUBE_MM['trunk']:g} mm, the others of {CUBE_MM['mount']:g} mm.")
    say()
    say("Walking at full stick, all commands together: design hours, which nine in ten outlast, then those that half outlast")
    say(f"| Robot | How it is held | The trunk's plate and socket | at | Its plate under the servo screws' heads | at | The brackets | The mount's foot | A neck screw's mean and largest shear N | A bracket screw's into the mount |")
    say("| --- | --- | --- | --- | --- | --- | --- | --- | ---: | ---: |")
    two = lambda read: f"{walk.two_digits(read[0])}, {walk.two_digits(read[1])}"  # noqa: E731
    at = lambda point: "[" + ", ".join(f"{v:.0f}" for v in point) + "]"  # noqa: E731
    for robot, its in walks.items():
        steps = np.vstack(its)
        cases = [(f"both legs, {name}", "trunk", trunk["gives"], gaps, saddle.ALLOWANCE_N) for name, gaps in GAPS_MM.items()]
        cases += [(f"one leg in every step, {name}", "trunk on one leg", trunk["one_leg_gives"], gaps, saddle.ALLOWANCE_N) for name, gaps in GAPS_MM.items()]
        cases += [("both legs, the socket cracked: neither it nor the neck screws hold", "trunk", trunk["gives"], apart, loose)]
        for title, which, gives, gaps, allowance in cases:
            forces = between(steps.reshape(-1, 6), mount, gives, gaps, allowance).reshape(*steps.shape[:2], -1)
            plate, under = (hours(judge, forces, UP["z"], step[robot]) for judge in judges[which])
            each = min((hours(judges["bracket"], on_bracket(forces, places, pushes, side), UP["x"], step[robot]) for side in (1, -1)), key=lambda read: read[0])
            foot = hours(judges["mount's foot"], forces, step=step[robot])
            shear = np.linalg.norm(forces[:, :, pairs], axis=3).reshape(-1, len(pairs))
            say(f"| {robot} | {title} | {two(plate)} | {at(plate[2])} | {two(under)} | {at(under[2])} | {two(each)} | {two(foot)} | {shear[:, :NECK_SCREWS].mean(axis=0).max():.0f}, {shear[:, :NECK_SCREWS].max():.0f} "
                f"| {shear[:, NECK_SCREWS:].mean(axis=0).max():.0f}, {shear[:, NECK_SCREWS:].max():.0f} |")
    if args.no_falls:
        return
    histories, _ = fine.all_round()
    few = {}
    for fall, trace in fine.about(histories, saddle.CENTRE).items():
        if fall[0] in ("default", "stiffer"):
            loads = saddle.hull(trace[:, 1:7] / (1, 1, 1, *[saddle.SCALE_MM] * 3))
            few[fall] = loads[np.argsort(-np.linalg.norm(loads, axis=1))[: fine.SAMPLES_A_FALL]]
    forces = between(np.vstack(list(few.values())), mount, trunk["gives"], GAPS_MM["gaps as drawn"], saddle.ALLOWANCE_N)
    ends = np.cumsum([len(loads) for loads in few.values()])[:-1]
    say()
    say("Falls all round, one by one, both legs, gaps as drawn")
    say("| Contacts | Part | Falls | Under 1 | Lowest factor | at | One in ten under | Half under | Largest shear on a neck screw N, on a bracket's |")
    say("| --- | --- | ---: | ---: | ---: | --- | ---: | ---: | --- |")
    for part, turn, seen in (("trunk", UP["z"], (forces,)), ("bracket", UP["x"], tuple(on_bracket(forces, places, pushes, side) for side in (1, -1))), ("mount's foot", np.eye(3), (forces,))):
        judging = judges[part] if part == "trunk" else (judges[part],)
        found = [fine.one_by_one(judge, dict(zip(few, np.split(rows, ends)))) for rows in seen for judge in judging]
        for contact in ("default", "stiffer"):
            names = [k for k, fall in enumerate(few) if fall[0] == contact]
            lowest = [min((reads[fall] for reads in found), key=lambda read: read[0]) for fall in few if fall[0] == contact]
            factors = np.array([read[0] for read in lowest])
            shear = np.linalg.norm(np.vstack([np.split(forces, ends)[k] for k in names])[:, pairs], axis=2).max(axis=0)
            say(f"| {contact} | {part} | {len(factors)} | {(factors < 1).sum()} | {factors.min():.2f} | {at(lowest[int(np.argmin(factors))][1] @ turn)} | {np.quantile(factors, 0.1):.2f} | {np.median(factors):.2f} "
                f"| {shear[:NECK_SCREWS].max():.0f}, {shear[NECK_SCREWS:].max():.0f} |")
    OUT.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
