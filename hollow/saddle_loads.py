"""What the saddle does for the four neck screws in the simulated falls: the record is SOCKET_LOADS.md, the figures saddle_loads.txt.

    python hollow/saddle_loads.py                 # about 75 minutes on four cores; writes saddle_loads.txt
    python hollow/saddle_loads.py --quick         # the limit loads alone, about a minute, not written

The mount touches the Duck's trunk on the socket's back wall, floor and side walls, on top of
the block behind the socket, and behind that block with its hook (parts.py). Contacts only
push, and friction and screw preload are left out. The loads are those of every fall of falls.py,
taken at the corners of their convex hull. Three questions:

1. Limit load. Can the contacts and the screws carry the load together with no screw above its
   allowance, strength.NECK_SHEAR_N? A linear program finds the smallest share of the allowance
   that balances all six components. That is what matters if the plastic round a screw gives
   before it breaks. The corners cover every load in between. It is asked without the saddle as well.
2. Flexible mount. The mount bends, and the gaps close first. The mount is a finite-element
   model (strength.StressVoxels, layers counted apart) held at the yaw servo's seat, a screw is a
   spring that yields at its allowance, and the trunk's plastic gives under each contact. The
   answer is how far a screw's hole is stretched beyond its elastic part before the block has
   taken the load, for a mount without gaps, with those of the drawing, and with wider ones.
3. The mount's stress below z = 118 mm under those contacts. strength.py holds the plug fast
   instead and judges the rest.

For 2 and 3 a load inside the hull can in principle be worse than its corners, so the 40 largest
samples of each group are added. They are samples, not bounds.

Simulation only. No mount has been printed, and the trunk's strength is not judged: its material
and infill are not known.
"""

import argparse
import multiprocessing
import os
from pathlib import Path

import numpy as np
from scipy.optimize import linprog, nnls
from scipy.spatial import ConvexHull

import strength
from strength import params, parts, stock

s = strength.s
SCREWS = np.array(params.NECK_SCREWS_MM)
CENTRE = SCREWS.mean(axis=0)
SOCKET_TOP_MM = 72.5
ALLOWANCE_N = strength.NECK_SHEAR_N
CRUSH_MPA = strength.YIELD_XY_MPA / 2  # pressure allowed on a contact in question 1: half the yield strength
WORKERS = min(4, os.cpu_count() or 1)
SCREW_N_PER_MM = 2500.0  # an M2 screw bearing in 5 mm of printed plastic on one side and 3.5 mm on the other; estimated
TRUNK_MPA = 1200.0  # stiffness of the trunk's printed plastic, assumed at 40 % of solid PLA
SCALE_MM = 20.0  # moments are divided by this, to weigh like forces
DIRECTIONS = 16
PLACES = ("back", "floor", "side", "rib", "hook", "heel")
DRAWN_MM = (0.26, 0.41, 0.20, parts.HOOK_RIB_GAP_MM, parts.SADDLE_GAP_MM, 0.18)  # to trunk_top's mesh; tests measure them
GAPS_MM = {"no gaps": (0.0,) * 6, "as drawn": DRAWN_MM, "wide": tuple(g + 0.15 for g in DRAWN_MM)}
# Where the socket's side walls stand close to the plug: (side, |y| of the plug, x from, to, z from, to). Between
# the strips both walls are recessed, and there the plug's two pads stand (parts.PLUG_PADS_MM).
SIDE_STRIPS_MM = (
    *((side, parts.PLUG_HALF_MM, *strip) for side, strip in (
        (1, (-11.2, -6.0, parts.PLUG_Z_MM[0], 72.5)), (1, (9.0, 15.5, parts.PLUG_Z_MM[0], 72.5)),
        (-1, (-11.2, 15.5, parts.PLUG_Z_MM[0], 59.5)), (-1, (-11.2, -9.0, 59.5, 72.5)), (-1, (12.0, 15.5, 59.5, 72.5)))),
    *((side, y, a, b, z, SOCKET_TOP_MM) for side, a, b, y, z in parts.PLUG_PADS_MM),
)
JUDGED_BELOW_MM = 118.0
RIB_SPOT_MM = (2.5, 5.0, 5.0)  # half the box round a rib in which the plastic is meant to give
OUT = Path(__file__).with_name("saddle_loads.txt")


def patches():
    """The contact faces cut into rectangles: (place, axis, coordinate, sign of the push on the mount, centre, half-sizes)."""
    x0, x1 = parts.PLUG_X_MM
    y, z0 = parts.PLUG_HALF_MM, parts.PLUG_Z_MM[0]
    half, hook = parts.SADDLE_HALF_MM, parts.BLOCK_REAR_MM - parts.SADDLE_GAP_MM
    heel = parts.BLOCK_TOP_MM + parts.SADDLE_GAP_MM
    hook_end = parts.HOOK_TO_MM + parts.HOOK_LEAD_MM
    ribs = parts.HOOK_RIBS_MM
    between = ((-half, ribs[0][0]), (ribs[0][1], ribs[1][0]), (ribs[1][1], half))
    faces = [
        ("back", 0, x0, 1, (-y, y), (z0, SOCKET_TOP_MM), 2, 3),
        ("floor", 2, z0, 1, (x0, x1), (-y, y), 3, 2),
        *(("side", 1, side * at, -side, (a, b), (low, high), 2, 2) for side, at, a, b, low, high in SIDE_STRIPS_MM),
        *(("rib", 0, parts.BLOCK_REAR_MM - parts.HOOK_RIB_GAP_MM, -1, rib, (hook_end, parts.HOOK_FACE_TOP_MM), 1, 1) for rib in ribs),
        *(("hook", 0, hook, -1, span, (hook_end, parts.HOOK_FACE_TOP_MM), n, 1) for span, n in zip(between, (1, 2, 1))),
        ("heel", 2, heel, 1, (parts.HEEL_REAR_MM, parts.BLOCK_CHAMFER_X_MM - 0.6), (-half, half), 4, 6),
    ]
    for place, axis, at, push, first, second, n, m in faces:
        across = [a for a in range(3) if a != axis]
        for low, high in zip(np.linspace(*first, n + 1)[:-1], np.linspace(*first, n + 1)[1:]):
            for low2, high2 in zip(np.linspace(*second, m + 1)[:-1], np.linspace(*second, m + 1)[1:]):
                centre, size = np.zeros(3), np.zeros(3)
                centre[axis], centre[across[0]], centre[across[1]] = at, (low + high) / 2, (low2 + high2) / 2
                size[across[0]], size[across[1]] = (high - low) / 2, (high2 - low2) / 2
                yield place, axis, push, centre, size


def hook_bending_mpa(newtons):
    """The hook as a cantilever off the saddle: bending stress at its root, along the layers, for a pull at the
    middle of the face that bears on the block, and at worst at that face's lower end."""
    root = parts.BLOCK_TOP_MM + parts.SADDLE_GAP_MM
    face = parts.HOOK_TO_MM + parts.HOOK_LEAD_MM, parts.HOOK_FACE_TOP_MM
    section = 2 * parts.SADDLE_HALF_MM * parts.HOOK_MM**2 / 6
    return newtons * (root - sum(face) / 2) / section, newtons * (root - face[0]) / section


def wrench(point, force):
    """Force and moment about the screws' centre, the moment in units of SCALE_MM."""
    return np.r_[force, np.cross(np.asarray(point) - CENTRE, force) / SCALE_MM]


def hull(rows):
    """The samples that bound all others; a load balance feasible at each of them is feasible between them."""
    span = np.ptp(rows, axis=0)
    return rows[ConvexHull((rows - rows.min(axis=0)) / span, qhull_options="Qt QJ").vertices]


LARGEST = 40  # samples added to the corners for the questions that are not convex


def fall_groups(histories, largest=0):
    """{(contact, posture group): corner loads}, N and N mm / SCALE_MM about the screws' centre, and the largest samples if asked."""
    rows = {}
    for (contact, posture, _, _), trace in histories.items():
        rows.setdefault((contact, "walking hub" if posture == "carry" else "parked or reaching"), []).append(trace[:, 1:7])
    out = {}
    for group, traces in rows.items():
        samples = np.vstack(traces) / np.r_[1, 1, 1, SCALE_MM, SCALE_MM, SCALE_MM]
        biggest = np.argsort(np.linalg.norm(samples, axis=1))[len(samples) - largest :]
        out[group] = np.vstack([hull(samples), samples[biggest]])
    return out


SADDLE = ("rib", "hook", "heel")


def limit_problem(without=()):
    """The linear program of question 1, without its load and without the contacts at the named places."""
    columns, limits = [], []
    for screw in SCREWS:
        columns += [wrench(screw, (1, 0, 0)), wrench(screw, (0, 0, 1))]
    for place, axis, push, centre, size in patches():
        if place not in without:
            columns.append(wrench(centre, push * np.eye(3)[axis]))
            limits.append((0, CRUSH_MPA * np.prod(2 * size[size > 0])))
    free = 2 * len(SCREWS)
    columns.append(np.zeros(6))
    angles = 2 * np.pi * np.arange(DIRECTIONS) / DIRECTIONS
    around = np.column_stack((np.cos(angles), np.sin(angles))) / np.cos(np.pi / DIRECTIONS)  # inside the circle: never optimistic
    bound = np.zeros((DIRECTIONS * len(SCREWS), len(columns)))
    bound[:, :free], bound[:, -1] = np.kron(np.eye(len(SCREWS)), around), -ALLOWANCE_N
    cost = np.zeros(len(columns))
    cost[-1] = 1
    return dict(c=cost, A_eq=np.array(columns).T, A_ub=bound, b_ub=np.zeros(len(bound)), bounds=[(None, None)] * free + limits + [(0, None)])


def limit_share(load, problem):
    """The largest screw shear as a share of the allowance, when the load is shared as well as it can be."""
    result = linprog(**problem, b_eq=load, method="highs")
    return result.fun if result.success else np.inf


def solve_all(body, loads):
    """Displacements under every load. The loads are independent, so they share out over the processor's cores."""
    global _body
    _body = body
    with multiprocessing.get_context("fork").Pool(min(WORKERS, len(loads))) as pool:
        return np.array(pool.map(_solve, loads, chunksize=1))


def _solve(load):
    return _body.solve(load, tol=1e-6)


class Mount:
    """The mount held at the yaw servo's seat, loaded where it touches the trunk."""

    def __init__(self, h=1.0, layers=True):
        name = "neck_socket_mount"
        mesh = stock.tessellate(parts.neck_mount(), 0.05, 0.2)
        self.h = h
        layers = params.part_layers(name) if layers else None
        self.body = body = strength.StressVoxels(mesh, h, params.part_wall_mm(name), params.part_infill(name), "print", layers)
        yaw = stock.mesh("shoulder_yaw_case")
        body.clamp(np.all((body.nodes > yaw.bounds[0] - s.SEAT_PAD_MM) & (body.nodes < yaw.bounds[1] + s.SEAT_PAD_MM), axis=1))
        stiff = np.zeros(len(body.nodes))
        np.add.at(stiff, (body.freedoms[:, ::3] // 3).ravel(), np.repeat(body.skin + body.infill**2 * body.core, 8))
        self.places, self.areas, self.points, self.pushes, loads = [], [], [], [], []
        for place, axis, push, centre, size in patches():
            near = np.all(np.abs(body.nodes - centre) <= np.where(np.arange(3) == axis, 1.01 * h, size + 0.1), axis=1)
            if not near.any():
                raise ValueError(f"no plastic at the {place} contact {centre}")
            outward = -push * body.nodes[near][:, axis]
            region = near.copy()
            region[near] = outward >= outward.max() - 1e-6
            loads.append(self.share(region, stiff, push * np.eye(3)[axis]))
            self.note(place, float(np.prod(2 * size[size > 0])), stiff, region, push * np.eye(3)[axis])
        for x, y, z in SCREWS:
            centre = np.array([x, np.sign(y) * (parts.PLUG_HALF_MM - parts.PLUG_TAB_MM / 2), z])
            region = np.all(np.abs(body.nodes - centre) <= (1.1 + 0.6 * h, 2.6, 1.1 + 0.6 * h), axis=1)
            for axis in (0, 2):
                loads.append(self.share(region, stiff, np.eye(3)[axis]))
                self.note("screw", 1.0, stiff, region, np.eye(3)[axis])
        loads = np.array(loads)
        moved = solve_all(body, loads)
        self.flexibility = np.einsum("ink,jnk->ij", loads, moved)
        self.flexibility = (self.flexibility + self.flexibility.T) / 2
        self.places = np.array(self.places)
        bores = np.any([np.all(np.abs(body.centres - self.points[k]) < (3.5, 9.0, 3.5), axis=1) for k in np.flatnonzero(self.places == "screw")], axis=0)
        judged = strength.judged_cubes(body, layers) & (body.centres[:, 2] < JUDGED_BELOW_MM) & ~bores  # the screws' own holes are question 2
        strain = strength.b_centre(h)
        self.stress = np.array([(u.ravel()[body.freedoms[judged]] @ strain.T) @ strength.hooke().T for u in moved])
        self.centres = body.centres[judged]

    @staticmethod
    def share(region, stiff, force):
        """A force on the region's nodes in proportion to the plastic behind each."""
        out = np.zeros((len(region), 3))
        out[region] = (stiff[region] / stiff[region].sum())[:, None] * force
        return out

    def note(self, place, area, stiff, region, push):
        self.places.append(place)
        self.areas.append(area)
        self.points.append((stiff[region][:, None] * self.body.nodes[region]).sum(axis=0) / stiff[region].sum())
        self.pushes.append(push)


def flexible_contact(load, flexibility, places, points, pushes, areas, gaps, *, allowance=ALLOWANCE_N, screw=SCREW_N_PER_MM):
    """Forces at every contact and screw for one load, and the stretch of the worst screw hole beyond its elastic part, mm.

    The forces make the elastic energy plus the work done across the gaps as small as it can be
    (least complementary energy) while they balance the load, contacts only push and no screw
    passes the allowance. The balance and the caps enter as stiff equations of a non-negative
    least-squares problem; their residuals are the rigid motion and the plastic slip.
    """
    count = len(places)
    is_screw = np.asarray(places) == "screw"
    balance = np.array([wrench(p, f) for p, f in zip(points, pushes)]).T
    soft = np.where(is_screw, 1 / screw, (1 - s.POISSON**2) / (TRUNK_MPA * np.sqrt(areas)))
    contacts, screws = np.flatnonzero(~is_screw), np.flatnonzero(is_screw).reshape(-1, 2)
    angles = 2 * np.pi * np.arange(DIRECTIONS) / DIRECTIONS
    turn = np.zeros((count, len(contacts) + DIRECTIONS * len(screws)))
    turn[contacts, np.arange(len(contacts))] = 1
    for k, pair in enumerate(screws):
        turn[pair, len(contacts) + DIRECTIONS * k : len(contacts) + DIRECTIONS * (k + 1)] = np.cos(angles), np.sin(angles)
    work = np.r_[[gaps[PLACES.index(places[i])] for i in contacts], np.zeros(DIRECTIONS * len(screws))]
    energy = turn.T @ (flexibility + np.diag(soft)) @ turn
    energy += 1e-8 * np.trace(energy) / len(energy) * np.eye(len(energy))
    root = np.linalg.cholesky(energy).T
    stiff = 30 * np.linalg.norm(root)
    caps = np.zeros((len(screws), turn.shape[1]))
    for k in range(len(screws)):
        caps[k, len(contacts) + DIRECTIONS * k : len(contacts) + DIRECTIONS * (k + 1)] = 1
    spare = np.eye(len(screws))
    matrix = np.vstack([
        np.hstack([root, np.zeros((len(root), len(screws)))]),
        stiff * np.hstack([balance @ turn, np.zeros((6, len(screws)))]),
        stiff * np.hstack([caps, spare]),
    ])
    wanted = np.r_[-np.linalg.solve(root.T, work), stiff * load, np.full(len(screws), stiff * allowance)]
    force = turn @ nnls(matrix, wanted, maxiter=50000)[0][: turn.shape[1]]
    missing = load - balance @ force
    if np.linalg.norm(missing) > 0.02 * np.linalg.norm(load) + 1:
        return force, np.inf  # nothing holds the mount
    moved = balance.T @ (stiff**2 * missing) - flexibility @ force
    slip = moved[screws] - force[screws] / screw
    return force, float(np.linalg.norm(slip, axis=1).max())


def judge(forces, stress, centres):
    """Lowest factors along and across the layers over all loads, and the place of the lower of the two."""
    found = np.vstack([strength.judge(row[None], stress) for row in forces])
    worst = np.argmax(found[:, 2:4].max(axis=1))
    return 1 / found[:, 2].max(), 1 / found[:, 3].max(), np.round(centres[int(found[worst, 4])], 1).tolist()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--quick", action="store_true", help="question 1 alone; does not write saddle_loads.txt")
    args = parser.parse_args()
    lines = []

    def say(text=""):
        print(text, flush=True)
        lines.append(text)

    falls = strength.fall_loads(CENTRE, carry=True)
    groups = fall_groups(falls)
    say(f"The neck screws in the simulated falls. Allowance {ALLOWANCE_N:.0f} N of shear a screw. Friction and preload left out.")
    say(strength.shape_judged())
    say()
    say("Screw shear as a share of the allowance. The hook first touches with its two ribs. If they press flat by 0.10 mm, its whole face bears.")
    say("| Contacts | Falls | Corner loads | Socket alone | With the saddle, the hook's ribs alone | With the saddle, the hook's whole face |")
    say("| --- | --- | ---: | ---: | ---: | ---: |")
    problems = limit_problem(SADDLE), limit_problem(("hook",)), limit_problem()
    for (contact, posture), loads in groups.items():
        shares = [max(limit_share(load, problem) for load in loads) for problem in problems]
        say(f"| {contact} | {posture} | {len(loads)} | " + " | ".join(f"{share:.2f}" for share in shares) + " |")
    if args.quick:
        return
    groups = fall_groups(falls, LARGEST)
    mounts = {"layers apart, 1 mm": {}, "layers apart, 0.75 mm": {"h": 0.75}, "uniform skin, 1 mm": {"layers": False}}  # the edge of the cubes
    say()
    say("A flexible mount, screws that yield at the allowance:")
    say(f"The last two columns leave out the spots within {RIB_SPOT_MM} mm of the middle of a rib of the hook.")
    say("| Model | Gaps | Contacts | Falls | Largest stretch of a screw hole, mm | Hook N | Heel N | Back wall N | Factor along layers | Factor across layers | Place of the lowest (x, y, z mm) | Across, away from the ribs | Place |")
    say("| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- | ---: | --- |")
    for model, how in mounts.items():
        mount = Mount(**how)
        ribs = np.array(mount.points)[mount.places == "rib"]
        away = ~np.any([np.all(np.abs(mount.centres - rib) < RIB_SPOT_MM, axis=1) for rib in ribs], axis=0)
        for label, gaps in GAPS_MM.items():
            for (contact, posture), loads in groups.items():
                solved = [flexible_contact(load, mount.flexibility, mount.places, mount.points, mount.pushes, mount.areas, gaps) for load in loads]
                forces = np.array([f for f, _ in solved])
                largest = [forces[:, np.isin(mount.places, place)].sum(axis=1).max() for place in (("rib", "hook"), "heel", "back")]
                along, across, place = judge(forces, mount.stress, mount.centres)
                _, across_away, place_away = judge(forces, mount.stress[:, away], mount.centres[away])
                say(f"| {model} | {label} | {contact} | {posture} | {max(slip for _, slip in solved):.2f} | " + " | ".join(f"{n:.0f}" for n in largest) + f" | {along:.2f} | {across:.2f} | {place} | {across_away:.2f} | {place_away} |")
    OUT.write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
