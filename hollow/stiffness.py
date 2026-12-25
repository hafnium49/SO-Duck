"""Stiffness of the three printed parts, next to the stock SO-101 links.

    python hollow/stiffness.py           # compute every row and write stiffness.csv
    python hollow/stiffness.py --check   # compute again and compare with stiffness.csv
    python hollow/stiffness.py --contact # the two links held and loaded only where plastic touches metal

Each part is clamped where it is fastened and loaded where it holds its servo. A moment
of 1 N m about each axis in turn turns the servo seat; the table gives those rotations
and the largest rotation that any moment of 1 N m gives. For a printed part the weight
of everything it carries, with 100 g in the gripper and the arm in its zero pose, is
also applied along each axis in turn, and the largest movement of the tool point is kept.

The model is a finite-element model on a grid of 1 mm cubes, each averaged from 27 cells.
Solid PLA lies near the surface; deeper cells are infill, whose modulus falls with the
square of its density. For the three printed parts the perimeters and the solid end layers
are counted apart, each at its real thickness (layered_skin): that is the cautious one of
two models; on this grid what the slicer lays down falls between them (LINK_STIFFNESS.md). For the stock
links, whose settings are not known, the skin is as thick as the print wall on every face.
Walls thinner than about 3 mm come out up to 30 % too stiff on this grid, so the
thin-walled stock links look stiffer here than they are. Servos, horns, screws and the
play of the gears are left out, and nothing has been measured on a printed part. Compare
the rows with each other; do not read them as forecasts.

It needs pyamg. Run from the repository root after hollow/cad/build_parts.py --stock.
"""

import argparse
import csv
import sys

import numpy as np
import scipy.sparse as sp
from scipy import ndimage

from model import HERE, robot_model

sys.path[:0] = [str(HERE / "cad")]
import params
import parts
import stock

E_PLASTIC_MPA = 3000.0
POISSON = 0.35
ELEMENT_MM = 1.0
CELLS = 3  # cells along each edge of an element
SEAT_PAD_MM = 2.0  # the seat is the plastic within this distance of the servo's box
AXIS_RADIUS_MM = 10.0  # a round end is held within this radius of its joint axis
G = 9.81
OUT = HERE / "stiffness.csv"
FIELDS = ["part", "kind", "grams", "deg_per_Nm_x", "deg_per_Nm_y", "deg_per_Nm_z", "deg_per_Nm_worst", "tool_mm"]
PRINTED = {"neck_socket_mount": parts.neck_mount, "elbow_to_forearm_roll": parts.forearm_link, "forearm_roll_to_wrist": parts.wrist_link}

CORNERS = np.array([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)])


def cells_inside(mesh, pitch, low, count):
    """Which cells of a grid have their centre inside a closed mesh."""
    import vtk
    from vtk.util import numpy_support

    surface = vtk.vtkPolyData()
    points = vtk.vtkPoints()
    points.SetData(numpy_support.numpy_to_vtk(np.ascontiguousarray(mesh.vertices, dtype=float), deep=True))
    surface.SetPoints(points)
    triangles = vtk.vtkCellArray()
    flat = np.hstack([np.full((len(mesh.faces), 1), 3), mesh.faces]).astype(np.int64).ravel()
    triangles.SetCells(len(mesh.faces), numpy_support.numpy_to_vtkIdTypeArray(flat, deep=True))
    surface.SetPolys(triangles)
    image = vtk.vtkImageData()
    image.SetSpacing(pitch, pitch, pitch)
    image.SetOrigin(*(low + pitch / 2))
    image.SetDimensions(*[int(n) for n in count])
    image.AllocateScalars(vtk.VTK_UNSIGNED_CHAR, 1)
    numpy_support.vtk_to_numpy(image.GetPointData().GetScalars())[:] = 1
    stencil = vtk.vtkPolyDataToImageStencil()
    stencil.SetInputData(surface)
    stencil.SetOutputOrigin(image.GetOrigin())
    stencil.SetOutputSpacing(image.GetSpacing())
    stencil.SetOutputWholeExtent(image.GetExtent())
    stencil.SetTolerance(1e-6)
    stencil.Update()
    cut = vtk.vtkImageStencil()
    cut.SetInputData(image)
    cut.SetStencilConnection(stencil.GetOutputPort())
    cut.ReverseStencilOff()
    cut.SetBackgroundValue(0)
    cut.Update()
    filled = numpy_support.vtk_to_numpy(cut.GetOutput().GetPointData().GetScalars())
    return filled.reshape(int(count[2]), int(count[1]), int(count[0])).transpose(2, 1, 0) > 0


def element_stiffness(h, poisson=POISSON):
    """Stiffness matrix of a cube of edge h with eight nodes, for a modulus of one."""
    lam, mu = poisson / ((1 + poisson) * (1 - 2 * poisson)), 1 / (2 * (1 + poisson))
    material = np.zeros((6, 6))
    material[:3, :3] = lam
    material[np.arange(3), np.arange(3)] += 2 * mu
    material[np.arange(3, 6), np.arange(3, 6)] = mu
    sign = 2 * CORNERS - 1
    gauss = 1 / np.sqrt(3)
    out = np.zeros((24, 24))
    for at in np.array(np.meshgrid(*[(-gauss, gauss)] * 3)).reshape(3, -1).T:
        strain = np.zeros((6, 24))
        for node in range(8):
            other = [np.prod([1 + sign[node, e] * at[e] for e in range(3) if e != d]) for d in range(3)]
            dx, dy, dz = sign[node] * other / 8 * (2 / h)
            c = 3 * node
            strain[0, c], strain[1, c + 1], strain[2, c + 2] = dx, dy, dz
            strain[3, c], strain[3, c + 1] = dy, dx
            strain[4, c + 1], strain[4, c + 2] = dz, dy
            strain[5, c], strain[5, c + 2] = dz, dx
        out += strain.T @ material @ strain * (h / 2) ** 3
    return out


def rigid_columns(points):
    """The six rigid motions of a set of points, as columns: three shifts, then three small turns about the origin."""
    out = np.zeros((3 * len(points), 6))
    for d in range(3):
        out[d::3, d] = 1
    out[1::3, 3], out[2::3, 3] = -points[:, 2], points[:, 1]
    out[0::3, 4], out[2::3, 4] = points[:, 2], -points[:, 0]
    out[0::3, 5], out[1::3, 5] = -points[:, 1], points[:, 0]
    return out


def layered_skin(inside, pitch, wall, axis, ends):
    """Share of each cell that is solid when the perimeters and the end layers are counted apart.

    The perimeters are wall thick in the plane of the layers. Along axis, across the layers,
    only ends mm at either face are solid. A cell that a boundary cuts counts by its share, so
    neither thickness is rounded to the grid. Where the skins of two faces meet in one cell, the
    larger share counts and not their sum, so a section under twice the skin comes out a little soft.
    """
    out = np.zeros(inside.shape, np.float32)
    for plane, share in zip(np.moveaxis(inside, axis, 0), np.moveaxis(out, axis, 0), strict=True):
        if plane.any():
            near = ndimage.distance_transform_edt(plane) - 1  # cells between this one and the surface
            share[...] = np.clip(wall / pitch - near, 0, 1)
    along, solid = np.moveaxis(inside, axis, 0), np.moveaxis(out, axis, 0)
    for step in range(int(np.ceil(ends / pitch - 1e-9))):
        share = min(1.0, ends / pitch - step)
        open_above, open_below = np.ones_like(along), np.ones_like(along)
        open_above[: -step - 1], open_below[step + 1 :] = ~along[step + 1 :], ~along[: -step - 1]
        np.maximum(solid, share * (open_above | open_below), out=solid)
    return out * inside


class Voxels:
    """A printed part as cubic elements: plastic near the surface, infill inside.

    layers, if given, is (axis, mm): see layered_skin. Otherwise the skin is as thick as the
    wall on every face.
    """

    def __init__(self, mesh, wall=None, infill=None, h=ELEMENT_MM, layers=None):
        wall = params.PRINT_WALL_MM if wall is None else wall
        infill = params.PRINT_INFILL if infill is None else infill
        pitch = h / CELLS
        low = np.floor(mesh.bounds[0] - 2 * h)
        count = np.ceil((mesh.bounds[1] + 2 * h - low) / h).astype(int)
        inside = cells_inside(mesh, pitch, low, count * CELLS)
        if layers is None:
            skin = self.wall_cells(inside, pitch, wall)
            core = inside & ~skin
        else:
            skin = layered_skin(inside, pitch, wall, *layers)
            core = inside - skin
        blocks = (count[0], CELLS, count[1], CELLS, count[2], CELLS)
        skin, core = skin.reshape(blocks).mean(axis=(1, 3, 5)), core.reshape(blocks).mean(axis=(1, 3, 5))
        active = skin + core >= 0.2
        label, pieces = ndimage.label(active)
        if pieces > 1:  # crumbs of the grid that touch nothing
            active = label == 1 + int(np.argmax(ndimage.sum(active, label, range(1, pieces + 1))))
        cells = np.argwhere(active)
        modulus = (E_PLASTIC_MPA * (skin + infill**2 * core))[active]
        stride = np.array([1, count[0] + 1, (count[0] + 1) * (count[1] + 1)])
        used, where = np.unique((cells[:, None, :] + CORNERS[None]) @ stride, return_inverse=True)
        k, j, i = used // stride[2], (used % stride[2]) // stride[1], used % stride[1]
        self.nodes = low + h * np.c_[i, j, k]
        freedoms = (3 * where.reshape(-1, 8)[:, :, None] + np.arange(3)).reshape(-1, 24)
        self.assemble(freedoms, modulus, h)

    @staticmethod
    def wall_cells(inside, pitch, wall):
        """Solid skin on all faces. A print study can also model extra perimeters or end layers."""
        depth = ndimage.distance_transform_edt(inside) * pitch - pitch / 2
        return inside & (depth <= wall)

    def assemble(self, freedoms, modulus, h):
        """Accumulate the element matrices without keeping the grid in memory after assembly."""
        one = element_stiffness(h).ravel()
        size = 3 * len(self.nodes)
        self.stiffness = sp.csr_matrix((size, size))
        for start in range(0, len(freedoms), 20000):
            f = freedoms[start : start + 20000]
            values = (modulus[start : start + 20000, None] * one[None]).ravel()
            self.stiffness = self.stiffness + sp.coo_matrix((values, (np.repeat(f, 24, axis=1).ravel(), np.tile(f, (1, 24)).ravel())), shape=(size, size)).tocsr()

    def clamp(self, fixed):
        """Hold the given nodes and prepare the solver for the rest."""
        import pyamg

        self.free = np.flatnonzero(~np.repeat(fixed, 3))
        matrix = self.stiffness[self.free][:, self.free].tobsr(blocksize=(3, 3))
        np.random.seed(0)  # pyamg estimates a spectral radius from a random vector
        self.solver = pyamg.smoothed_aggregation_solver(matrix, B=rigid_columns(self.nodes[~fixed]), max_coarse=300)

    def spread(self, region, force=None, at=None, moment=None):
        """Forces on the region's nodes that add up to a force at a point (N, mm) and a moment (N mm)."""
        arm = self.nodes[region] - self.nodes[region].mean(axis=0)
        force = np.zeros(3) if force is None else np.asarray(force, float)
        moment = np.zeros(3) if moment is None else np.asarray(moment, float)
        if at is not None:
            moment = moment + np.cross(np.asarray(at) - self.nodes[region].mean(axis=0), force)
        turn = np.linalg.solve((arm**2).sum() * np.eye(3) - arm.T @ arm, moment)
        out = np.zeros((len(self.nodes), 3))
        out[region] = force / len(arm) + np.cross(turn, arm)
        return out

    def solve(self, forces, tol=1e-9):
        """Displacements of all nodes in mm."""
        out = np.zeros(3 * len(self.nodes))
        out[self.free] = self.solver.solve(forces.ravel()[self.free], tol=tol, accel="cg", maxiter=600)
        return out.reshape(-1, 3)

    def carried(self, region, moved, point=None):
        """The rigid motion closest to the region's displacements: its turn in degrees about x, y, z, and the shift of a point."""
        centre = self.nodes[region].mean(axis=0)
        fit = np.linalg.lstsq(rigid_columns(self.nodes[region] - centre), moved[region].ravel(), rcond=None)[0]
        shift = None if point is None else fit[:3] + np.cross(fit[3:], np.asarray(point) - centre)
        return np.degrees(fit[3:]), shift


def measure(solid, clamped, seat, load=None, wall=None, infill=None, *, grid=Voxels, layers=None):
    """Seat rotation in degrees per N m about x, y and z, the largest for any axis, and the tool's movement in mm under a load.

    clamped(nodes) marks the held nodes. seat is the box (low, high) whose plastic holds
    the servo, or marks its nodes as clamped does. load is (kg, centre of mass, tool point), both points in the part's frame.
    layers is as for Voxels.
    """
    body = grid(stock.tessellate(solid, 0.05, 0.2), wall, infill, **({} if layers is None else {"layers": layers}))
    fixed = clamped(body.nodes)
    region = (seat(body.nodes) if callable(seat) else np.all((body.nodes > seat[0]) & (body.nodes < seat[1]), axis=1)) & ~fixed
    body.clamp(fixed)
    turns = np.zeros((3, 3))
    for axis in range(3):
        moment = np.zeros(3)
        moment[axis] = 1000.0
        turns[:, axis] = body.carried(region, body.solve(body.spread(region, moment=moment)))[0]
    worst = float(np.sqrt(np.linalg.eigvalsh(turns.T @ turns).max()))
    tool = None
    if load is not None:
        kg, centre, point = load
        pulls = [body.carried(region, body.solve(body.spread(region, kg * G * direction, at=centre)), point)[1] for direction in np.eye(3)]
        tool = float(max(np.linalg.norm(pull) for pull in pulls))
    return np.diag(turns), worst, tool


def servo_box(frame):
    """The box round a servo placed by a 4x4 frame, with the seat's pad."""
    servo = stock.servo_mesh().copy()
    servo.apply_transform(frame)
    return servo.bounds[0] - SEAT_PAD_MM, servo.bounds[1] + SEAT_PAD_MM


def near_axis(nodes):
    return np.hypot(nodes[:, 0], nodes[:, 1]) < AXIS_RADIUS_MM


def contact_only(name, clamped, frame):
    """The same part held only by the 1 mm layer on the horn and the idler, and loaded only by the plastic within 1 mm of the servo's
    faces. The table takes everything near them as joined: the two are the bounds of what the screws and the fit give."""
    import trimesh

    faces = {"elbow_to_forearm_roll": (0.0, 36.4), "forearm_roll_to_wrist": (0.0,)}[name]
    servo = stock.servo_mesh().copy()
    servo.apply_transform(frame)

    def held(nodes):
        return clamped(nodes) & np.any([np.abs(nodes[:, 2] - z) < 1.01 for z in faces], axis=0)

    def touching(nodes):
        low, high = servo_box(frame)
        near = np.flatnonzero(np.all((nodes > low) & (nodes < high), axis=1))
        out = np.zeros(len(nodes), bool)
        out[near] = trimesh.proximity.ProximityQuery(servo).on_surface(nodes[near])[1] < 1.0
        return out
    return held, touching


def carried_load(robot, root, into, servo_centre):
    """What hangs on a part: (kg, centre of mass, tool point) of every body from root outward, the payload and the part's own servo.

    The arm stands in its zero pose. Points are in mm in the frame of body into.
    """
    import mujoco

    model, data = robot.model, robot.data
    data.qpos[:] = model.qpos0
    mujoco.mj_forward(model, data)
    first = model.body(root).id
    outward = [b for b in range(model.nbody) if first in _ancestors(model, b)]
    tool = data.site_xpos[model.site("gripperframe").id]
    mass = np.r_[model.body_mass[outward], params.PAYLOAD_KG]
    at = np.vstack([data.xipos[outward], tool])
    base = model.body(into).id
    local = lambda p: 1000 * data.xmat[base].reshape(3, 3).T @ (p - data.xpos[base])
    total = mass.sum() + params.SERVO_KG
    centre = (mass.sum() * local(mass @ at / mass.sum()) + params.SERVO_KG * np.asarray(servo_centre)) / total
    return total, centre, local(tool)


def _ancestors(model, body):
    out = {body}
    while body > 0:
        body = model.body_parentid[body]
        out.add(body)
    return out


def cases(robot):
    """Every row of the table: name, kind, solid, clamp, seat box and load."""
    place = lambda part, body, mesh: stock.moved(params.donor(part), parts.so101(body, mesh))
    lower = parts._join("lower arm", place("Under_arm_SO101", "lower_arm", "under_arm_so101_v1"), place("Motor_holder_SO101_Wrist", "lower_arm", "motor_holder_so101_wrist_v1"))
    yield "Under_arm_SO101 with Motor_holder_SO101_Wrist", "stock", lower, near_axis, servo_box(parts.so101("lower_arm", "sts3215_03a_v1")), None
    yield "Upper_arm_SO101", "stock", place("Upper_arm_SO101", "upper_arm", "upper_arm_so101_v1"), near_axis, servo_box(parts.so101("upper_arm", "sts3215_03a_v1")), None
    yield "Wrist_Roll_Pitch_SO101", "stock", place("Wrist_Roll_Pitch_SO101", "wrist", "wrist_roll_pitch_so101_v2"), near_axis, servo_box(parts.so101("wrist", "sts3215_03a_no_horn_v1")), None

    centre = lambda frame: (frame @ np.r_[stock.servo_mesh().center_mass, 1.0])[:3]
    yaw = stock.mesh("shoulder_yaw_case")
    in_socket = lambda nodes: nodes[:, 2] < parts.PLUG_Z_MM[1] - 3.0  # the plug, up to the top of the socket's walls
    load = carried_load(robot, "shoulder_yaw_linkage", "trunk_assembly", yaw.center_mass)
    yield "neck_socket_mount", "printed", parts.neck_mount(), in_socket, (yaw.bounds[0] - SEAT_PAD_MM, yaw.bounds[1] + SEAT_PAD_MM), load
    frame = parts.roll_servo_frame()
    load = carried_load(robot, "forearm_roll_linkage", "forearm_pitch_linkage", centre(frame))
    yield "elbow_to_forearm_roll", "printed", parts.forearm_link(), near_axis, servo_box(frame), load
    frame = parts.wrist_servo_frame()
    on_horn = lambda nodes: near_axis(nodes) & (nodes[:, 2] < 6.0)
    load = carried_load(robot, "wrist_flex_linkage", "forearm_roll_linkage", centre(frame))
    yield "forearm_roll_to_wrist", "printed", parts.wrist_link(), on_horn, servo_box(frame), load


def table(robot, only=None):
    rows = []
    for name, kind, solid, clamped, seat, load in cases(robot):
        if only and name not in only:
            continue
        settings = (params.part_wall_mm(name), params.part_infill(name)) if kind == "printed" else (None, None)
        turns, worst, tool = measure(solid, clamped, seat, load, *settings, layers=params.part_layers(name) if kind == "printed" else None)
        row = [name, kind, f"{params.part_grams(name, solid):.1f}", *(f"{abs(t):.3f}" for t in turns), f"{worst:.3f}", "" if tool is None else f"{tool:.2f}"]
        rows.append(dict(zip(FIELDS, row)))
        print("  ".join(row), flush=True)
    return rows


def read():
    with open(OUT, newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true", help="compare with stiffness.csv instead of writing it")
    parser.add_argument("--contact", action="store_true", help="print the two links as if only touching plastic held them; nothing is written")
    args = parser.parse_args()
    if args.contact:
        for name, _, solid, clamped, _, load in cases(robot_model()):
            if name in ("elbow_to_forearm_roll", "forearm_roll_to_wrist"):
                held, touching = contact_only(name, clamped, parts.roll_servo_frame() if name.startswith("elbow") else parts.wrist_servo_frame())
                _, worst, tool = measure(solid, held, touching, load, params.part_wall_mm(name), params.part_infill(name), layers=params.part_layers(name))
                print(f"{name}: {worst:.3f} deg per N m, {tool:.2f} mm at the tool", flush=True)
        return
    rows = table(robot_model())
    if not args.check:
        with open(OUT, "w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, FIELDS, lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
        print(f"Wrote {OUT.relative_to(HERE.parent)}")
        return
    stored = read()
    assert [row["part"] for row in stored] == [row["part"] for row in rows], "stiffness.csv lists other parts"
    for new, old in zip(rows, stored):
        for field in FIELDS[2:]:
            if new[field] or old[field]:
                a, b = float(new[field]), float(old[field])
                assert abs(a - b) <= 0.02 * abs(b) + 0.005, f"{new['part']}: {field} is {a}, stiffness.csv has {b}"
    print("stiffness.csv agrees with the parts")


if __name__ == "__main__":
    main()
