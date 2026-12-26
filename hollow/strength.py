"""Strength of the neck socket mount, from simulation: the record is STRENGTH.md, the figures strength.txt.

The mount is meshed as stiffness.py meshes it (1 mm cubes, the mount's own wall of solid PLA
and its own infill inside: params.part_wall_mm and params.part_infill), clamped where the
plug sits in the neck socket, and loaded at the yaw servo's seat. Nine unit cases are solved
once (a force and a moment along each axis at the seat, the mount's own weight along each
axis); every load below is a sum of them.

Stress is read in the wall, at each cube's centre, as solid PLA strained as the cube is. It is
judged two ways: von Mises against the yield strength along the layers, and the normal and
shear stress on the layer planes against the yield strength across them. The mount prints
lying on its side (BUILD.md), so its layers are planes of constant y in the trunk frame.

The loads:
- gravity in every reached posture of targets.csv, pickup.csv, the fold path, park and
  overhead, empty and with 100 g at the tool, times 2 for motion;
- the same postures with a stalled push at the tool: in every direction, as hard as the
  program's torque limits (robot/soduck/data/torque_limits.json) allow at the most loaded
  joint, and no harder than the robot's weight;
- falls: spikes/falls/falls.py, rerun recording the force the trunk puts into the mount.

Run from the repository root: python hollow/strength.py [--element 1.0] [--layers]. About 15 minutes.
Without --wall, --infill and --modifier it judges the mount as it is printed (params.PRINT_PROFILE
and MOUNT_ZONES_MM). What the socket and the saddle do is in saddle_loads.py.
"""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE / "cad"), str(HERE.parent / "spikes" / "falls")]

import params  # noqa: E402
import parts  # noqa: E402
import stiffness as s  # noqa: E402
import stock  # noqa: E402

# Prusament PLA, printed (Prusa's technical data sheet): tensile yield along the layers and across them.
YIELD_XY_MPA = 50.8
YIELD_Z_MPA = 27.0
# Fatigue: the design curve of Ezeh and Susmel (2019) for printed PLA, a largest stress in each cycle of 0.1 of
# the tensile strength (42.6 MPa) at two million cycles, whatever the mean. Across the layers, scaled by the yield ratio.
FATIGUE_XY_MPA = 0.1 * 42.6
FATIGUE_Z_MPA = FATIGUE_XY_MPA * YIELD_Z_MPA / YIELD_XY_MPA
DYNAMIC = 2.0  # motion on top of gravity
STALL_NM = 19.5 * 0.0980665  # STS3215 at 12 V, as spikes/falls/falls.py
CLAMP_BELOW_MM = parts.PLUG_Z_MM[1] - 3.0  # nodes below this sit in the socket
JUDGED_ABOVE_MM = parts.PLUG_Z_MM[1]  # stresses at the clamp are the clamp's, not the part's


def b_centre(h):
    """Strain at a cube's centre from its eight corners' moves, (6, 24), Voigt order xx yy zz xy yz zx."""
    sign = 2 * s.CORNERS - 1
    out = np.zeros((6, 24))
    for n in range(8):
        dx, dy, dz = sign[n] / 8 * (2 / h)
        c = 3 * n
        out[0, c], out[1, c + 1], out[2, c + 2] = dx, dy, dz
        out[3, c], out[3, c + 1] = dy, dx
        out[4, c + 1], out[4, c + 2] = dz, dy
        out[5, c], out[5, c + 2] = dz, dx
    return out


# Solid infill modifiers, in the mount's trunk coordinates in mm. Clipped
# to the core. The shelf, servo seat and screw bores retain their original surfaces.
SHELF = (-42, -25, 141, 153)
TAIL = (-45, -24, 137, 155)
UPRIGHT = (-33, -21, 117, 131)
BANDS = {f"band{gap}": gap for gap in (6, 9, 11)}
MODIFIERS = {
    **{name: (SHELF,) for name in BANDS},
    "shelf": (SHELF,), "tail": (TAIL,), "collar": ((-49, -20, 132, 161),),
    "paired": (SHELF, UPRIGHT), "extended": (TAIL, UPRIGHT),
    "print": params.MOUNT_ZONES_MM,  # what the mount is printed with; the others are the studies' trials
}


def modifier_boxes(name, low=-np.inf, high=np.inf):
    """Common half-open boxes for the slicer and the element model, in trunk mm."""
    if name == "print":
        for x0, x1, y0, y1, z0, z1 in params.MOUNT_ZONES_MM:
            yield from ((x0, x1, y0, y1, z0, z1), (x0, x1, -y1, -y0, z0, z1))
        return
    gap = BANDS.get(name)
    spans = [(low, -gap), (gap, high)] if gap else [(low, high)]
    for x0, x1, z0, z1 in MODIFIERS[name]:
        for y0, y1 in spans:
            yield x0, x1, y0, y1, z0, z1


def extra_material(centres, core, h, infill, modifier):
    """Additional grams per element. Count neither the existing skin nor the original infill."""
    x, y, z = centres.T
    selected = np.zeros(len(x), dtype=bool)
    for x0, x1, y0, y1, z0, z1 in modifier_boxes(modifier):
        selected |= (x >= x0) & (x < x1) & (y >= y0) & (y < y1) & (z >= z0) & (z < z1)
    grams = selected * core * h**3 * (1 - infill) * params.DENSITY * 1e-6
    if not grams.sum() > 0:
        raise ValueError("empty solid core modifier")
    return grams


def grid(mesh, h, wall, layers=None):
    """Use identical clipping, grid placement and wall fractions for mass and stress. layers: stiffness.layered_skin."""
    pitch = h / s.CELLS
    low = np.floor(mesh.bounds[0] - 2 * h)
    count = np.ceil((mesh.bounds[1] + 2 * h - low) / h).astype(int)
    inside = s.cells_inside(mesh, pitch, low, count * s.CELLS)
    if layers is None:
        skin = s.Voxels.wall_cells(inside, pitch, wall)
        core = inside & ~skin
    else:
        skin = s.layered_skin(inside, pitch, wall, *layers)
        core = inside - skin
    blocks = (count[0], s.CELLS, count[1], s.CELLS, count[2], s.CELLS)
    skin, core = skin.reshape(blocks).mean(axis=(1, 3, 5)), core.reshape(blocks).mean(axis=(1, 3, 5))
    active = skin + core >= 0.2
    label, pieces = ndimage.label(active)
    if pieces > 1:
        active = label == 1 + int(np.argmax(ndimage.sum(active, label, range(1, pieces + 1))))
    cells = np.argwhere(active)
    return low, count, cells, skin[active], core[active]


def added_mass(solid, h, wall, infill, modifier):
    low, _, cells, _, core = grid(stock.tessellate(solid, 0.05, 0.2), h, wall)
    centres = low + h * (cells + 0.5)
    extra = extra_material(centres, core, h, infill, modifier)
    return extra.sum(), np.average(centres, axis=0, weights=extra)


# With the layers counted apart a cube on the inner edge of a wall can hold a sliver of it, down to
# a hundredth. Such a cube strains as the infill in it does, not as the wall beside it, so its stress is
# not read. (In the other model walls are whole cells, and every cube with any wall is read.)
SLIVER = 0.1


class StressVoxels(s.Voxels):
    """stiffness.Voxels that also keeps each cube's centre and wall fraction, to read stress."""

    def __init__(self, mesh, h, wall=None, infill=None, modifier=None, layers=None):
        wall = params.PRINT_WALL_MM if wall is None else wall
        infill = params.PRINT_INFILL if infill is None else infill
        low, count, cells, skin, core = grid(mesh, h, wall, layers)
        self.centres = low + h * (cells + 0.5)
        self.density = skin + infill * core
        self.extra = np.zeros_like(core)
        if modifier:
            self.extra = extra_material(self.centres, core, h, infill, modifier)
            filled = self.extra > 0
            skin[filled] += core[filled]
            core[filled] = 0.
        self.skin, self.core, self.infill = skin, core, infill
        modulus = s.E_PLASTIC_MPA * (skin + infill**2 * core)
        stride = np.array([1, count[0] + 1, (count[0] + 1) * (count[1] + 1)])
        used, where = np.unique((cells[:, None, :] + s.CORNERS[None]) @ stride, return_inverse=True)
        k, j, i = used // stride[2], (used % stride[2]) // stride[1], used % stride[1]
        self.nodes = low + h * np.c_[i, j, k]
        self.freedoms = (3 * where.reshape(-1, 8)[:, :, None] + np.arange(3)).reshape(-1, 24)
        self.h = h
        self.assemble(self.freedoms, modulus, h)


def hooke(E=s.E_PLASTIC_MPA, nu=s.POISSON):
    lam, mu = E * nu / ((1 + nu) * (1 - 2 * nu)), E / (2 * (1 + nu))
    out = np.zeros((6, 6))
    out[:3, :3] = lam
    out[range(3), range(3)] += 2 * mu
    out[range(3, 6), range(3, 6)] = mu
    return out


def fit_weight(centres, initial, grams, centre):
    """Adjust local gravity loads to the sliced mass and first moment, retaining positive weights."""
    centre = np.asarray(centre, float)
    if centre.shape != (3,) or not np.isfinite(centre).all() or not (np.isfinite(grams) and grams > 0):
        raise ValueError("invalid sliced mass or centre")
    weights = np.asarray(initial, float) / np.sum(initial)
    origin = weights @ centres
    x = centres - origin
    covariance = x.T @ (weights[:, None] * x)
    slope = np.linalg.solve(covariance, centre - origin)
    adjusted = grams * weights * (1 + x @ slope)
    if not np.all(np.isfinite(adjusted) & (adjusted > 0)):
        raise ValueError("sliced mass distribution cannot be represented by positive element weights")
    return adjusted


def judged_cubes(body, layers, sliver=SLIVER):
    """The cubes whose stress is read as that of solid plastic: with the layers apart, those with more than `sliver` of wall."""
    return body.skin > (0 if layers is None else sliver)


def unit_cases(h, wall=None, infill=None, modifier=None, sliced=None, layers=None, sliver=SLIVER, tol=1e-7):
    """Wall stress of the nine unit cases (9, n, 6) MPa, the judged cubes' centres, the seat centre, the grams."""
    solid = parts.neck_mount()
    wall = params.part_wall_mm("neck_socket_mount") if wall is None else wall
    infill = params.part_infill("neck_socket_mount") if infill is None else infill
    body = StressVoxels(stock.tessellate(solid, 0.05, 0.2), h, wall, infill, modifier, layers)
    yaw = stock.mesh("shoulder_yaw_case")
    seat = (yaw.bounds[0] - s.SEAT_PAD_MM, yaw.bounds[1] + s.SEAT_PAD_MM)
    fixed = body.nodes[:, 2] < CLAMP_BELOW_MM
    region = np.all((body.nodes > seat[0]) & (body.nodes < seat[1]), axis=1) & ~fixed
    body.clamp(fixed)
    centre = body.nodes[region].mean(axis=0)
    grams = params.printed_grams(solid.Volume(), solid.Area(), wall, infill)
    cube_grams = grams * body.density / body.density.sum() + body.extra
    grams += body.extra.sum()
    if sliced is not None:
        cube_grams = fit_weight(body.centres, cube_grams, *sliced)
        grams = cube_grams.sum()
    cases = []
    for axis in range(3):
        cases.append(body.spread(region, force=np.eye(3)[axis]))  # 1 N
    for axis in range(3):
        cases.append(body.spread(region, moment=1000.0 * np.eye(3)[axis]))  # 1 N m
    for axis in range(3):  # the mount's own weight, at 1 g along the axis
        per_cube = cube_grams / 1000 * 9.81
        loads = np.zeros(3 * len(body.nodes))
        np.add.at(loads, body.freedoms[:, axis::3].ravel(), np.repeat(per_cube / 8, 8))
        cases.append(loads.reshape(-1, 3))
    judged = judged_cubes(body, layers, sliver) & (body.centres[:, 2] > JUDGED_ABOVE_MM)
    strain = b_centre(h)
    stress = np.array([(body.solve(f, tol=tol).ravel()[body.freedoms[judged]] @ strain.T) @ hooke().T for f in cases])
    return stress, body.centres[judged], centre, grams


def impact_cases(falls):
    """Group seat load histories with their labels, keeping the walking hub separate."""
    fall_rows, fall_tags = {}, {}
    for (contact, stance, direction, option), trace in falls.items():
        # The observed moment is already about the seat. Convert N mm to N m once.
        loads = np.column_stack((trace[:, 1:4], trace[:, 4:7] / 1000, np.zeros((len(trace), 3))))
        group = contact if stance != "carry" else "carry " + contact
        fall_rows.setdefault(group, []).append(loads)
        fall_tags.setdefault(group, []).extend(
            f"{stance} {direction} {option}, t {t:.3f} s" for t in trace[:, 0])
    return {group: (np.vstack(rows), fall_tags[group]) for group, rows in fall_rows.items()}


def fall_vertices(loads):
    """Indices sufficient for maxima of convex failure indices on linear stress responses.

    Input rows contain three force and three moment components about the same seat.
    All gravitational acceleration coefficients are zero in the impact analysis.
    """
    from scipy.spatial import ConvexHull, QhullError

    if loads.ndim != 2 or loads.shape[1] != 6 or not len(loads) or not np.isfinite(loads).all():
        raise ValueError("expected finite force and moment histories")
    span = np.ptp(loads, axis=0)
    if len(loads) > 6 and np.all(span > 0):
        # Scale axes separately so the hull is insensitive to the choice of force and moment units.
        try:
            return np.sort(ConvexHull((loads - loads.min(axis=0)) / span).vertices)
        except QhullError:
            pass
    return np.arange(len(loads))


def judge(coefficients, stress):
    """Per load (rows of 9 unit-case coefficients): von Mises max, its 99.9th percentile, the two failure indices, the worst cube."""
    out = []
    for start in range(0, len(coefficients), 50):
        sig = np.einsum("pk,kej->pej", coefficients[start : start + 50], stress)
        xx, yy, zz, xy, yz, zx = np.moveaxis(sig, -1, 0)
        mises = np.sqrt(0.5 * ((xx - yy) ** 2 + (yy - zz) ** 2 + (zz - xx) ** 2) + 3 * (xy**2 + yz**2 + zx**2))
        shear = np.hypot(xy, yz)  # on the layer planes, normal y
        across = np.sqrt((np.abs(yy) / YIELD_Z_MPA) ** 2 + (shear / (YIELD_Z_MPA / np.sqrt(3))) ** 2)  # either sign of the load
        along = mises / YIELD_XY_MPA
        out.append(np.c_[mises.max(1), np.percentile(mises, 99.9, axis=1), along.max(1), across.max(1), np.maximum(along, across).argmax(1)])
    return np.vstack(out)


def coefficient(force, moment_nmm, centre, gravity=None):
    """Unit-case coefficients from forces (N) and moments (N mm) about the trunk origin, in the trunk frame."""
    gravity = np.zeros_like(force) if gravity is None else gravity / 9.81
    return np.c_[force, (moment_nmm - np.cross(centre, force)) / 1000.0, gravity]


def gravity_loads(robot):
    """{name: (force N, moment N mm about the trunk origin, gravity in the trunk frame)} for every posture set, empty and with the payload."""
    import postures

    m = robot.model
    root = m.body("shoulder_yaw_linkage").id
    carried = [b for b in range(m.nbody) if root in _ancestors(m, b)]
    names = {v: k for k, v in robot.body.items()}
    q, _ = postures.read_targets()
    sets = {
        "targets": q[[t for t in range(len(q)) if t not in postures.UNREACHED]],
        "pickup": postures.read_pickup(),
        "fold": postures.fold_path(),
        "park": postures.at_reference(postures.read_arm("park")),
        "overhead": postures.at_reference(postures.read_arm("overhead")),
    }
    yaw = stock.mesh("shoulder_yaw_case").center_mass
    out = {}
    for name, qq in sets.items():
        frames, _ = postures.place(robot, qq)
        trunk = frames["trunk_assembly"]
        back = np.transpose(trunk[:, :3, :3], (0, 2, 1))
        gravity = back @ np.array([0.0, 0.0, -9.81])
        tool = postures.tool(frames)[:, :3, 3]
        for payload in (0.0, params.PAYLOAD_KG):
            force, moment = np.zeros((len(qq), 3)), np.zeros((len(qq), 3))

            def add(kg, world):
                at = 1000 * np.einsum("nij,nj->ni", back, world - trunk[:, :3, 3])
                force[:] += kg * gravity
                moment[:] += np.cross(at, kg * gravity)

            for b in carried:
                add(m.body_mass[b], (frames[names[b]] @ np.r_[m.body_ipos[b], 1.0])[:, :3])
            if payload:
                add(payload, tool)
            force[:] += params.SERVO_KG * gravity  # the yaw servo, carried by the mount
            moment[:] += np.cross(np.tile(yaw, (len(qq), 1)), params.SERVO_KG * gravity)
            out[(name, payload)] = (force, moment, gravity)
    return out, sets["targets"], [t for t in range(len(q)) if t not in postures.UNREACHED]


def _ancestors(m, b):
    out = []
    while b > 0:
        out.append(b)
        b = m.body_parentid[b]
    return out


def stalled_pushes(robot, q, gravity, centre, directions=3000, keep=30):
    """Per target, the pushes at the tool with the largest moment at the seat, added to that posture's gravity load."""
    import mujoco

    import postures
    from replay import JOINTS

    limits = json.loads((HERE.parent / "robot" / "soduck" / "data" / "torque_limits.json").read_text(encoding="utf-8"))["joints"]
    limit = STALL_NM * np.array([limits[j]["torque_limit"] for j in JOINTS]) / 1000.0
    m = robot.model
    weight = m.body_subtreemass[1] * 9.81
    frames, _ = postures.place(robot, q)
    trunk, tool = frames["trunk_assembly"], postures.tool(frames)[:, :3, 3]
    ways = np.random.default_rng(0).normal(size=(directions, 3))
    ways /= np.linalg.norm(ways, axis=1)[:, None]
    site, jac = m.site("gripperframe").id, np.zeros((3, m.nv))
    dofs = [m.joint(name).dofadr[0] for name in JOINTS]
    out = []
    for i, row in enumerate(q):
        robot.placements(np.c_[np.rad2deg(row[None, 10:16]), [0.0]], row[None, :10])
        mujoco.mj_forward(m, robot.data)
        mujoco.mj_jacSite(m, robot.data, jac, None, site)
        torque_per_newton = np.abs(ways @ jac[:, dofs])
        newtons = np.minimum(weight, 1.0 / np.maximum((torque_per_newton / limit).max(1), 1e-9))
        back = trunk[i, :3, :3].T
        at = 1000 * back @ (tool[i] - trunk[i, :3, 3])
        force = (newtons[:, None] * ways) @ back.T
        rows = coefficient(force, np.cross(at, force), centre)
        top = np.argsort(-np.linalg.norm(rows[:, 3:6], axis=1))[:keep]
        out.append(gravity[i] + rows[top])
    return np.vstack(out)


def fall_loads(centre, carry=False):
    """{case: (time, force N, moment N mm about the seat centre)} in the trunk frame, for every fall of spikes/falls/falls.py."""
    import mujoco

    import falls

    record = []

    def observe(m, d):
        mujoco.mj_rnePostConstraint(m, d)
        turn = d.xmat[trunk].reshape(3, 3)
        about = d.subtree_com[m.body_rootid[mount]]  # cfrc_int is about the subtree's centre of mass
        torque, force = d.cfrc_int[mount, :3].copy(), d.cfrc_int[mount, 3:].copy()
        seat = d.xpos[trunk] + turn @ (centre / 1000)
        record.append(np.r_[d.time, turn.T @ force, 1000 * turn.T @ (torque + np.cross(about - seat, force))])

    m = falls.load()
    mount, trunk = m.body("upper_mount").id, m.body("trunk_assembly").id
    limits = falls.torque_limits()
    out = {}
    stances = falls.stances()
    if carry:
        stances["carry"] = falls.carry_stance()
    for contact, timeconst in falls.CONTACTS.items():
        m.geom_solref[:, 0] = timeconst
        for stance_name, stance in stances.items():
            for direction in falls.DIRECTIONS:
                for option in ("hold_low", "limp"):
                    record.clear()
                    result = falls.run(m, stance, option, direction, limits, observe=observe)
                    if "error" in result:
                        raise ValueError(f"{stance_name} {contact}: {result['error']}")
                    a = np.array(record)
                    out[(contact, stance_name, direction, option)] = a[a[:, 0] >= falls.SETTLE_S - 1e-9]
    return out


def screws(rows, centre):
    """Bounds on the screws, the arm's whole load on them alone: (neck screw pull, neck screw shear, pull of the yaw
    servo's lower screws, pull of its upper screws) N, each pair of the yaw servo's screws taken as if it held the servo alone."""
    plug = np.array([sum(parts.PLUG_X_MM) / 2, 0.0, sum(parts.NECK_SCREW_ROWS_MM) / 2])
    xs = sorted({x for x, _, _ in params.NECK_SCREWS_MM})
    x_span, y_span = xs[1] - xs[0], 2 * abs(params.NECK_SCREWS_MM[0][1])

    def at(point):
        force = rows[:, :3]
        return force, 1000 * rows[:, 3:6] + np.cross(centre - point, force)

    f, mo = at(plug)
    pull = np.abs(mo[:, 2]) / (2 * x_span) + np.abs(f[:, 1]) / 2
    shear = np.hypot(np.abs(f[:, 0]) / 4, np.abs(f[:, 2]) / 4 + np.abs(mo[:, 0]) / (2 * y_span) + np.abs(mo[:, 1]) / (2 * x_span))
    held = []
    # Lift pulls the lower pair and a push down the upper one. The pitch moment is shared by the two screws of a pair;
    # a roll moment is a couple across them, so the screw in tension carries all of it.
    for pair, way in ((parts.YAW_SERVO_SCREWS_MM, 1), (parts.YAW_SERVO_TOP_SCREWS_MM, -1)):
        f, mo = at(np.mean(pair, axis=0))
        across = abs(pair[0][1] - pair[1][1])
        held.append((np.maximum(way * f[:, 2], 0) + np.abs(mo[:, 1]) / SERVO_LEVER_MM) / 2 + np.abs(mo[:, 0]) / across)
    return pull.max(), shear.max(), held[0].max(), held[1].max()


# Screw capacities, from hand calculation (STRENGTH.md): an M2 thread formed 4.9 mm deep pulls out
# across the layers; the 1.05 mm ligament behind the rear neck holes tears out; an M2 head
# punches through the plastic under it, as thick as the servo's way in leaves it (under_head_mm).
# Each is taken at half the strength it is computed from.
NECK_PULL_N = 0.5 * np.pi * 2.0 * parts.PLUG_TAB_MM * YIELD_Z_MPA / np.sqrt(3)
NECK_SHEAR_N = 0.5 * 2 * 1.05 * parts.PLUG_TAB_MM * YIELD_XY_MPA / np.sqrt(3)  # two tear-out planes
def under_head_mm(screw, head_z):
    """Plastic between a yaw servo screw's head and the servo's way in, the mean round the edge of a 3.8 mm head."""
    side = np.sign(screw[2] - head_z)  # from the head towards the servo
    turn = np.linspace(0, 2 * np.pi, 360, endpoint=False)
    x, y = screw[0] + 1.9 * np.cos(turn), np.abs(screw[1] + 1.9 * np.sin(turn))
    ends = np.full(len(turn), np.inf)
    for half, z0, z1, end in parts.SERVO_WAY_MM:
        ends = np.where((y < half) & (x < end), np.minimum(ends, (z0 - head_z) if side > 0 else (head_z - z1)), ends)
    if side > 0:  # the round grooves along the lower corners of that way
        for (across, z, radius), end in zip(parts.SERVO_WAY_ROUND_MM, [parts.SERVO_WAY_MM[0][3]] * 2):
            reach = np.sqrt(np.maximum(radius**2 - (y - across) ** 2, 0))
            ends = np.where((reach > 0) & (x < end), np.minimum(ends, z - reach - head_z), ends)
    return float(ends.mean())


def shape_judged():
    """What an output is of: the mount's shape, how it is printed, and the robot and the pushes whose falls load it.
    tests/test_strength_records.py stops outputs that are not of today's."""
    import falls

    name = "neck_socket_mount"
    settings = (params.part_wall_mm(name), params.part_layers(name), params.part_infill(name), params.MOUNT_ZONES_MM, YIELD_XY_MPA, YIELD_Z_MPA)
    pushes = (falls.PUSH_N, falls.PUSH_S, falls.SETTLE_S, falls.FALL_S, falls.LOW_LIMIT, falls.FALL_DEG, falls.CONTACTS, falls.DIRECTIONS)
    short = lambda data: hashlib.sha256(data).hexdigest()[:16]
    text = lambda path: path.read_bytes().replace(b"\r\n", b"\n")
    return (f"Of parts/{name}.stl, SHA-256 {short((HERE / 'parts' / f'{name}.stl').read_bytes())}; its print settings, {short(repr(settings).encode())}; "
            f"robot.xml, {short(text(HERE / 'robot.xml'))}; the pushes, {short(repr(pushes).encode())}")


LOWER_HEAD_Z_MM = parts.YAW_SERVO_SCREWS_MM[0][2] - parts.YAW_SERVO_GAP_MM - parts.SHELF_SCREW_MM
UPPER_HEAD_Z_MM = parts.BRIDGE_FROM_MM + parts.BRIDGE_SCREW_MM
LOWER_PUNCH_N, UPPER_PUNCH_N = (
    0.5 * np.pi * 3.8 * min(under_head_mm(screw, z) for screw in pair) * YIELD_Z_MPA / np.sqrt(3)
    for pair, z in ((parts.YAW_SERVO_SCREWS_MM, LOWER_HEAD_Z_MM), (parts.YAW_SERVO_TOP_SCREWS_MM, UPPER_HEAD_Z_MM)))
SERVO_LEVER_MM = 20.0  # from the yaw servo's screws to where it would tip, taken short


def main():
    import model

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--element", type=float, default=s.ELEMENT_MM, help="cube size, mm")
    ap.add_argument("--wall", type=float, default=None, help="wall thickness, mm (default the mount's, params.part_wall_mm)")
    ap.add_argument("--infill", type=float, default=None, help="infill fraction (default the mount's, params.part_infill)")
    ap.add_argument("--modifier", choices=MODIFIERS, help="use via mount_profiles.py with matching mass properties")
    ap.add_argument("--layers", action="store_true", help="count the solid end layers apart from the perimeters: the cautious model")
    ap.add_argument("--sliver", type=float, default=SLIVER, help=f"with --layers, the share of wall up to which a cube is not read (default {SLIVER:g}; 0 reads all)")
    ap.add_argument("--carry", action="store_true", help="add the exported stationary walking hub")
    ap.add_argument("--sliced", type=Path, help="mass properties from print_replay.py in the reweighted copy")
    ap.add_argument("--out", default=str(HERE / "strength.txt"))
    args = ap.parse_args()

    name = "neck_socket_mount"
    sliced = json.loads(args.sliced.read_text())[name] if args.sliced else None
    if args.wall is args.infill is args.modifier is sliced is None:  # the mount as it is printed
        solid = parts.neck_mount()
        args.modifier, sliced = "print", (params.part_grams(name, solid), params.part_centre_mm(name, solid))
    layers = params.part_layers(name) if args.layers else None
    stress, cubes, centre, grams = unit_cases(args.element, args.wall, args.infill, args.modifier, sliced, layers, args.sliver)
    robot = model.robot_model()
    if args.modifier or sliced is not None:
        mass = robot.model.body("upper_mount").mass[0]
        if abs(mass - params.SERVO_KG - grams / 1000) > 1e-6:
            raise ValueError("strength study requires the matching reweighted model")
    gravity, targets, target_ids = gravity_loads(robot)
    lines = [
        f"Neck socket mount, {grams:.1f} g printed, cubes of {args.element} mm, wall {args.wall or params.part_wall_mm('neck_socket_mount'):.2f} mm, infill {100 * (args.infill or params.part_infill('neck_socket_mount')):.0f} %. Simulation; no part has been printed.",
        f"Seat centre (trunk frame, mm): {np.round(centre, 2).tolist()}",
        f"Strength: {YIELD_XY_MPA} MPa along the layers, {YIELD_Z_MPA} MPa across them. Factor = strength / stress at the worst cube.",
        "",
        "| Load | Worst case | Von Mises on that load, max (99.9th pct) MPa | Factor along layers | Factor across layers | Worst place (x, y, z mm) |",
        "| --- | --- | --- | --- | --- | --- |",
    ]

    if layers is not None:
        read = f"Cubes with less than {args.sliver:.3g} of wall are not read." if args.sliver > 0 else "Every cube with any wall is read."
        lines.insert(1, f"The perimeters and {layers[1]:g} mm of solid end layers are counted apart. {read}")
    if sliced is not None:
        lines.insert(1, "Sliced mass and first moment, idealized stiffness. Equipment omitted.")
    if args.modifier:
        bounds = "x, y and z, on both sides of y = 0" if args.modifier == "print" else "x and z"
        lines.insert(1, f"Solid core modifier: {args.modifier}, bounds {bounds} (mm) {MODIFIERS[args.modifier]}")

    if args.modifier in BANDS:
        lines.insert(2, f"Sparse central strip between y = +-{BANDS[args.modifier]} mm")

    def row(title, coefficients, tags, scale=1.0):
        found = judge(coefficients, stress)
        k = int(np.argmax(np.maximum(found[:, 2], found[:, 3])))
        place = np.round(cubes[int(found[k, 4])], 1).tolist()
        precision = 5 if title.startswith("falls,") else 2
        lines.append(
            f"| {title} | {tags[k]} | {scale * found[k, 0]:.1f} ({scale * found[k, 1]:.1f}) | {1 / (scale * found[:, 2].max()):.{precision}f} | {1 / (scale * found[:, 3].max()):.{precision}f} | {place} |"
        )
        return found

    rows, tags = [], []
    for (name, payload), (force, moment, g) in gravity.items():
        rows.append(coefficient(force, moment, centre, g))
        ids = target_ids if name == "targets" else range(len(force))
        tags += [f"{name} {i}, {round(1000 * payload)} g" for i in ids]
    rows = np.vstack(rows)
    row("gravity", rows, tags)
    found = row(f"gravity x {DYNAMIC:g} (motion)", rows, tags, DYNAMIC)
    park = [i for i, t in enumerate(tags) if t.startswith("park")]
    worst_park = found[park].max(0)  # per 1 g, unscaled
    target_rows = coefficient(*gravity[("targets", params.PAYLOAD_KG)][:2], centre, gravity[("targets", params.PAYLOAD_KG)][2])
    pushes = stalled_pushes(robot, targets, target_rows, centre)
    row("gravity + stalled push at the tool", pushes, [f"target {target_ids[i // 30]}" for i in range(len(pushes))])
    impacts = impact_cases(fall_loads(centre, args.carry))
    counts = []
    for contact, (loads, labels) in impacts.items():
        indices = fall_vertices(loads[:, :6])
        row(f"falls, {contact} contacts", loads[indices], [labels[i] for i in indices])
        counts.append(f"{contact}: {len(indices)} of {len(loads)} loads evaluated for peak stress")
    lines += ["", *counts, "", shape_judged()]

    lines += [
        "",
        f"Parked, the sustained load: von Mises at most {worst_park[0]:.2f} MPa (99.9th pct {worst_park[1]:.2f}).",
        f"Walking at park: a vertical bounce of +-{FATIGUE_XY_MPA / worst_park[0] - 1:.1f} g along the layers, "
        f"+-{FATIGUE_Z_MPA / (YIELD_Z_MPA * worst_park[3]) - 1:.1f} g across them, on top of the arm's weight, reaches the fatigue design stress "
        f"({FATIGUE_XY_MPA:.1f} and {FATIGUE_Z_MPA:.1f} MPa at two million cycles).",
        "",
        f"Screws, the whole load on them alone, and on each pair of the yaw servo's alone (capacity: neck pull {NECK_PULL_N:.0f} N, neck shear {NECK_SHEAR_N:.0f} N, lower {LOWER_PUNCH_N:.0f} N, upper {UPPER_PUNCH_N:.0f} N):",
        "| Load | Neck screw pull N | Neck screw shear N | Yaw servo, lower screw pull N | Yaw servo, upper screw pull N |",
        "| --- | --- | --- | --- | --- |",
    ]
    for title, r in [(f"gravity x {DYNAMIC:g}", DYNAMIC * rows), ("gravity + stalled push", pushes)] + [
        (f"falls, {c} contacts", loads) for c, (loads, _) in impacts.items()
    ]:
        lines.append(f"| {title} | " + " | ".join(f"{n:.0f}" for n in screws(r, centre)) + " |")
    Path(args.out).write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
