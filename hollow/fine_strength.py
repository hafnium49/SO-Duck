"""The neck mount's strength in the simulated falls on fine cubes, as a figure that stops falling: the record is
STRENGTH.md, the figures fine_strength.txt.

    python hollow/fine_strength.py                       # 0.5 mm cubes and finer, both models of the print; writes fine_strength.txt
    python hollow/fine_strength.py --quick               # 0.5 mm cubes and the cautious model alone, not written
    python hollow/fine_strength.py --repo <checkout>     # the mount of another checkout, for a comparison, not written

About two hours on four cores and 15 GB of memory. It needs gcc: fine_solver.c is compiled into a temporary folder.

strength.py reads the stress at the one most stressed cube. Beside an inside corner that stress has no limit: it rises as
the cubes get smaller, so its factor never settles. A crack does not start on a point. Under the theory of critical distances
(Taylor) a brittle or nearly brittle plastic breaks when the stress averaged over a length of the material itself reaches the
strength, whatever the corner's shape. Here the average is taken over the solid plastic within AVERAGE_MM of a point.

- Printed PLA pulled along its layers: Ahmed and Susmel, Fatigue Fract. Eng. Mater. Struct. 42 (2019) 883, found the method right
  to about 20 %, with a toughness of 3.7 MPa m^0.5. With the strength used here that is a length of 1.7 mm.
- Between layers the toughness is lower, and no test of the method there was found. LENGTH_MM is the length L = (K / strength)^2 / pi for
  the weakest bond between PLA layers that was found measured: K 1.18 MPa m^0.5 (Bolat and Eker, Front. Mater. 13 (2026) 2049073, compact
  tension, parts of half infill). With 27 MPa that is 0.6 mm. Another study's 0.74 to 3.9 kJ/m2 (Int. J. Adv. Manuf. Technol. 2023,
  doi 10.1007/s00170-023-12223-1) is 1.6 MPa m^0.5 and more, or 1.1 mm and more, and a longer length gives a higher factor.
- The method reads the stress at a point L / 2 from the corner, or its average along 2 L. Neither names a direction in a part of many
  corners, so here the average is over the plastic in a ball round a point of the surface. Its radius, AVERAGE_MM, is three quarters of L:
  in the field round the tip of a crack, on the cubes used for the falls, that reads what the point reads or a little more
  (tests/test_fine_strength.py); a ball of radius L would read 11 to 15 % less stress. A ball that is mostly air would be a single
  cube again, so only points whose ball is at least LEAST_WALL solid plastic are judged: a flat face fills it by half, a square outer
  edge by a quarter.
- The theory wants a part much thicker than L. The mount's wall is 1.35 mm.

How a fall goes hangs on its direction and on small things: a push a few per cent stronger turns the robot over another edge. So
besides the four directions of falls.py, whose loads are judged together on several meshes, the falls of twelve directions, both
answers of the program and pushes 5 % weaker and stronger (ROUND) are judged one by one, on the finest cubes and the cautious model. There
the contacts are halved in softness once more, to see what a harder floor does: a real floor of wood or tile gives less than any of these.
Whether the lowest factor above the foot still falls on finer cubes is seen in a cut-out of the mount round its place (cut_out).

The mesh, the skin, the infill, the solid zones, the two models of the print, the loads and the strengths are strength.py's.
Two parts are judged:

- above z = 92 mm, with the plug held fast below z = 69.5 mm, as strength.py does;
  Besides, on 0.5 mm cubes, with the yaw servo as a rigid box clamped to the mount at its four screws alone, in place of
  forces spread over all plastic within 2 mm of it: away from the screws that should come to the same, and at them it shows what their heads press on;
- the foot, below z = 118 mm, with the socket and the saddle in contact and the screws yielding at their allowance, by the
  contact calculation of saddle_loads.py. There a squeeze across the layers does not count as pulling them apart; von Mises
  still judges it. Averaged over but not judged themselves are the skin of the hook's two ribs, where the plastic is meant to give,
  the plastic within 2 mm of a neck screw's axis, whose holes saddle_loads.py judges by their stretch, and cubes with less than a tenth of wall.

Simulation only. No mount has been printed.
"""

import argparse
import ast
import ctypes
import hashlib
import io
import multiprocessing
import os
import subprocess
import sys
import tempfile
import tokenize
from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
if "--repo" in sys.argv:  # judge that checkout's mount, with its falls
    REPO = Path(sys.argv[sys.argv.index("--repo") + 1]).resolve()
    sys.path[:0] = [str(REPO / "hollow"), str(REPO / "hollow" / "cad")]
    os.chdir(REPO)

import strength  # noqa: E402
from strength import params, parts, s, stock  # noqa: E402

NAME = "neck_socket_mount"
LENGTH_MM = 0.6
AVERAGE_MM = 0.45
LEAST_WALL = 0.3  # of the ball's volume
CELLS_AT_ONCE = 1.2e8  # that the grid is worked out from in one slab
LOADS_AT_ONCE = 8  # right-hand sides the solver takes together
OUT = HERE / "fine_strength.txt"
FOOT_BELOW_MM = 118.0
UPPER_ABOVE_MM = 92.0  # the two parts overlap; below, the plug held fast would stand in for the contacts, and the edge of the clamp for the foot
RIB_DEPTH_MM = 1.5
HOLE_ROUND_MM = 2.0
SERVO_HEAD_MM = 2.25  # round a yaw servo screw, the plastic between its head and the servo, which the screw clamps
NEAR_SERVO_SCREW_MM = 4.0  # within this of a screw's axis counts as at the screw
ROUND_CUBES_MM = {"upper": 0.3, "foot": 0.375}  # the finest that 15 GB of memory hold
ROUND = {"directions": 12, "pushes": (0.95, 1.0, 1.05), "contacts": {"stiffest": 0.005}}  # pushes of falls.PUSH_N, contacts beside falls.CONTACTS
CUT_FROM_MM = 0.5  # cubes of the whole mount that say how the cut-out below moves at its faces
CUT_CUBES_MM = (0.3, 0.2, 0.15, 0.12)  # of the cut-out round the weakest place above the foot
CUT_REACH_MM = 6.0  # from that place to the faces of the cut-out, a whole number of each of those cubes
CUT_EDGE_MM = 2.0  # next to those faces nothing is judged
SAMPLES_A_FALL = 12  # loads of one fall for which the foot's contacts are solved
SEAT_CENTRE_MM = np.array([-11.17, 1.52, 154.42])  # about which the falls' moments are given; any fixed point near the seat does

_folder = None
_library = None


def solver():
    """fine_solver.c, compiled once for this processor."""
    global _folder, _library
    if _library is None:
        _folder = tempfile.TemporaryDirectory(prefix="fine_solver_")
        built = Path(_folder.name) / "fine_solver.so"
        subprocess.run(["gcc", "-O3", "-march=native", "-ffast-math", "-fopenmp", "-shared", "-fPIC", "-Wno-psabi", f"-DNR={LOADS_AT_ONCE}",
                        str(HERE / "fine_solver.c"), "-o", str(built), "-lm"], check=True)
        _library = ctypes.CDLL(str(built))
        _library.power.restype = ctypes.c_double
    return _library


def at(array):
    return None if array is None else array.ctypes.data_as(ctypes.c_void_p)


Long = ctypes.c_int64


# --- the cubes ---------------------------------------------------------------------------------------------------------


def grid(mesh, h, wall, layers=None, bottom=None, window=None):
    """strength.grid, worked out in slabs along z so that a fine grid fits in memory. `bottom`: leave out what is below this z.
    `window`: (low, high), give only the cubes in this box; its walls are still those of the whole mesh."""
    pitch = h / s.CELLS
    low = np.floor(mesh.bounds[0] - 2 * h)
    if bottom is not None:
        low[2] = bottom  # a plane of nodes at the clamp
    count = np.ceil((mesh.bounds[1] + 2 * h - low) / h).astype(int)
    halo = int(np.ceil((max(wall, layers[1] if layers else 0) + 0.3) / h)) + 1
    if window is not None:
        low, count = window[0] - halo * h, np.round((window[1] - window[0]) / h).astype(int) + 2 * halo
    step = max(8, int(CELLS_AT_ONCE / (count[0] * count[1] * s.CELLS**3)))
    skin, core = np.zeros(count, np.float32), np.zeros(count, np.float32)
    for first in range(0, count[2], step):
        last = min(count[2], first + step)
        size = np.array([count[0], count[1], last - first + 2 * halo])
        inside = s.cells_inside(mesh, pitch, low + [0, 0, (first - halo) * h], size * s.CELLS)
        if layers is None:
            walls = s.Voxels.wall_cells(inside, pitch, wall)
            rest = inside & ~walls
        else:
            walls = s.layered_skin(inside, pitch, wall, *layers)
            rest = inside - walls
        blocks = (size[0], s.CELLS, size[1], s.CELLS, size[2], s.CELLS)
        keep = slice(halo, halo + last - first)
        skin[:, :, first:last] = walls.reshape(blocks).mean(axis=(1, 3, 5))[:, :, keep]
        core[:, :, first:last] = rest.reshape(blocks).mean(axis=(1, 3, 5))[:, :, keep]
    if window is not None:
        (skin, core), low = (part[(slice(halo, -halo),) * 3] for part in (skin, core)), window[0]
    active = skin + core >= 0.2
    label, pieces = ndimage.label(active)
    if window is not None:  # what no face of the window holds would float
        inner = label[1:-1, 1:-1, 1:-1]
        active &= ~np.isin(label, np.setdiff1d(np.unique(inner), np.unique(np.concatenate([np.take(label, (0, -1), axis=k).ravel() for k in range(3)]))))
    elif pieces > 1:
        active = label == 1 + int(np.argmax(np.bincount(label.ravel())[1:]))
    return low, np.argwhere(active), skin[active].astype(float), core[active].astype(float)


def children():
    """P[c]: the 24 freedoms of child c of a cube twice as large, from the freedoms of that cube."""
    out = np.zeros((8, 24, 24))
    for c, offset in enumerate(np.ndindex(2, 2, 2)):
        for a, point in enumerate((np.array(offset) + s.CORNERS) / 2):
            for b, corner in enumerate(s.CORNERS):
                out[c, 3 * a : 3 * a + 3, 3 * b : 3 * b + 3] = np.prod(np.where(corner == 1, point, 1 - point)) * np.eye(3)
    return out


def split(stiffness):
    """A cube's stiffness as eight 3 x 3 blocks in sums and differences over its corners, as fine_solver.c takes it."""
    signs = np.array([[(-1) ** bin(a & b).count("1") for b in range(8)] for a in range(8)])
    turn = np.zeros((24, 24))
    for a, pattern in enumerate((0, 1, 3, 2, 4, 5, 7, 6)):  # s.CORNERS as x + 2 y + 4 z
        for d in range(3):
            turn[8 * d + np.arange(8), 3 * a + d] = signs[:, pattern]
    whole = turn @ stiffness @ turn.T / 64
    out, left = np.zeros((8, 3, 3)), whole.copy()
    for g in range(8):
        rows = np.ix_(*[[8 * d + (g ^ (1 << d)) for d in range(3)]] * 2)
        out[g], left[rows] = whole[rows], 0
    if abs(left).max() > 1e-12 * abs(whole).max():
        raise ValueError("this element's stiffness does not split into eight blocks")
    return np.ascontiguousarray(out)


def number(cells):
    """The cubes' nodes, sorted by i, then j, then k: each cube's eight, their indices, and a look-up by index."""
    top = cells.max(axis=0) + 2
    stride = np.array([top[1] * top[2], top[2], 1])
    ids = (cells[:, None, :] + s.CORNERS[None]) @ stride
    flag = np.zeros(int(np.prod(top)), bool)
    flag[ids.ravel()] = True
    used = np.flatnonzero(flag)
    look = np.zeros(len(flag), np.int32)
    look[used] = np.arange(len(used))
    return look[ids].astype(np.int32), np.c_[used // stride[0], used % stride[0] // top[2], used % top[2]], look, stride


def slabs(first, want=24):
    """Where to cut the cubes, sorted by their first index, so that every other slab shares no node with the next."""
    layers = np.flatnonzero(np.r_[True, np.diff(first) > 0])
    pick = np.unique(np.linspace(0, len(layers), min(want, len(layers)) + 1).astype(int)[:-1])
    return np.r_[layers[pick], len(first)].astype(np.int64)


class Cubes:
    """Cubes of side h, each with its own modulus, some of whose nodes are held; solved without ever writing the matrix down."""

    def __init__(self, h, low, cells, modulus, held, coarsest=1500):
        """held: a function of node positions that says which are fixed."""
        self.h, self.modulus = h, np.ascontiguousarray(modulus, float)
        lib = solver()
        lib.reset()
        stiffness = np.ascontiguousarray(s.element_stiffness(1.0)) * h
        blocks, inherit = split(stiffness), np.ascontiguousarray(children())
        seen_from_above = np.ascontiguousarray([p.T @ stiffness @ p for p in inherit])
        self.kept = [blocks]  # the solver holds pointers into these
        matrices, level, side = None, 0, h  # the finest level needs no matrices: they are its moduli times one cube's
        self.corners, index, look, stride = number(cells)
        self.nodes = low + h * index
        corners = self.corners
        while True:
            n, m = len(index), len(corners)
            fixed = held(low + side * index).astype(np.uint8)
            if level == 0:
                self.fixed = fixed.astype(bool)
            diagonal, cut = np.zeros(3 * n, np.float32), slabs(cells[:, 0])
            if matrices is None:
                lib.diag_fine(Long(m), at(corners), at(self.modulus), at(stiffness), Long(n), at(diagonal))
            else:
                lib.diag_coarse(Long(m), at(corners), at(matrices), Long(n), at(diagonal))
            inverse = np.where(np.repeat(fixed, 3) == 1, 0, 1 / np.maximum(diagonal, 1e-30)).astype(np.float32)
            common = (Long(n), Long(m), Long(len(cut) - 1), at(cut), at(corners), at(matrices), at(self.modulus) if matrices is None else None, at(blocks), at(fixed), at(inverse))
            self.kept += [corners, matrices, fixed, inverse, cut]
            if level > 0 and ((fixed == 0).sum() <= coarsest or level >= 8):
                lib.set_level(level, *common, None, None)
                self.direct(lib, corners, matrices, fixed)
                return
            owner_index = cells // 2
            child = (cells % 2 @ np.array([4, 2, 1])).astype(np.int8)
            top = owner_index.max(axis=0) + 1
            unique, owner = np.unique(owner_index @ np.array([top[1] * top[2], top[2], 1]), return_inverse=True)
            above = np.c_[unique // (top[1] * top[2]), unique % (top[1] * top[2]) // top[2], unique % top[2]]
            owner, next_matrices = owner.astype(np.int32), np.zeros((len(unique), 576), np.float32)
            if matrices is None:
                lib.galerkin_from_mod(Long(m), at(owner), at(child), at(self.modulus), at(seen_from_above), at(next_matrices))
            else:
                lib.galerkin_from_mat(Long(m), at(owner), at(child), at(matrices), at(inherit), at(next_matrices))
            # What is held may fall on no node of a coarser level, which would then float: it feels the held nodes as springs.
            touching = np.flatnonzero(fixed[corners].any(axis=1))
            for start in range(0, len(touching), 20000):
                rows = touching[start : start + 20000]
                moved = inherit[child[rows]] * np.repeat(fixed[corners[rows]], 3, axis=1)[:, :, None]
                springs = self.modulus.max() * h * np.einsum("nai,naj->nij", moved, moved)
                np.add.at(next_matrices, owner[rows], springs.reshape(-1, 576).astype(np.float32))
            next_corners, next_index, look, stride = number(above)
            parents, weights, filled = np.zeros((n, 8), np.int32), np.zeros((n, 8), np.float32), np.zeros(n, np.int8)
            half, odd = index // 2, index % 2
            for corner in s.CORNERS:
                rows = np.flatnonzero(np.all((corner == 0) | (odd == 1), axis=1))
                parents[rows, filled[rows]] = look[(half[rows] + corner) @ stride]
                weights[rows, filled[rows]] = 0.5 ** odd[rows].sum(axis=1)
                filled[rows] += 1
            lib.set_level(level, *common, at(parents), at(weights))
            self.kept += [parents, weights]
            lib.power(level, 12)
            matrices, cells, corners, index, side, level = next_matrices, above, next_corners, next_index, 2 * side, level + 1

    def direct(self, lib, corners, matrices, fixed):
        """The coarsest level is small enough to invert."""
        whole = np.zeros((3 * len(fixed),) * 2)
        freedoms = (3 * corners[:, :, None] + np.arange(3)).reshape(-1, 24)
        for rows, matrix in zip(freedoms, matrices):
            whole[np.ix_(rows, rows)] += matrix.reshape(24, 24)
        free = np.flatnonzero(np.repeat(fixed, 3) == 0)
        whole = whole[np.ix_(free, free)]
        whole = (whole + whole.T) / 2
        whole[np.diag_indices(len(whole))] *= 1 + 1e-6
        inverse, free = np.ascontiguousarray(np.linalg.inv(whole)), free.astype(np.int64)
        lib.set_direct(at(inverse), Long(len(free)), at(free))
        self.kept += [inverse, free]

    def solve(self, loads, tol=1e-6, limit=1000):
        """loads: a list of (nodes, the force on each (n, 3)). The moves, (nodes, 3, loads)."""
        out = np.zeros((len(self.nodes), 3, len(loads)), np.float32)
        right, moves = np.zeros((3 * len(self.nodes), LOADS_AT_ONCE)), np.zeros((3 * len(self.nodes), LOADS_AT_ONCE))
        for start in range(0, len(loads), LOADS_AT_ONCE):
            some = loads[start : start + LOADS_AT_ONCE]
            right[:] = 0
            for k, (where, force) in enumerate(some):
                right.reshape(-1, 3, LOADS_AT_ONCE)[where, :, k] = force
            left = np.zeros(LOADS_AT_ONCE)
            solver().solve(at(right), at(moves), ctypes.c_double(tol), limit, at(left))
            if not left.max() <= tol:  # not a number counts as unsettled
                raise RuntimeError(f"the solution did not settle: {left.max():.1e} left")
            out[:, :, start : start + len(some)] = moves.reshape(-1, 3, LOADS_AT_ONCE)[:, :, : len(some)]
        return out

    def free(self):
        solver().reset()
        self.kept = []

    def stress(self, moves, pick):
        """Stress at the centres of the picked cubes, (cubes, 6, loads) MPa, as that of solid plastic strained as the cube is."""
        turn = (strength.hooke() @ strength.b_centre(self.h)).astype(np.float32)
        out = np.empty((len(pick), 6, moves.shape[2]), np.float32)
        for start in range(0, len(pick), 40000):
            rows = pick[start : start + 40000]
            out[start : start + 40000] = np.einsum("ij,njk->nik", turn, moves[self.corners[rows]].reshape(len(rows), 24, -1))
        return out


def seat_box():
    yaw = stock.mesh("shoulder_yaw_case")
    return yaw.bounds[0] - s.SEAT_PAD_MM, yaw.bounds[1] + s.SEAT_PAD_MM


def mount(h, layered, plug_held=True, tied=None, window=None):
    """The printed mount's cubes: held at the plug and loaded at the yaw servo's seat, or held at that seat and loaded below.

    tied: a function of node positions, more nodes to hold (a rigid servo's, whose moves are then given).
    window: (low, high), only what lies in this box, held at the box's faces (whose moves are then given)."""
    layers = params.part_layers(NAME) if layered else None
    mesh = stock.tessellate(parts.neck_mount(), min(0.05, h / 10), 0.2)
    infill = params.part_infill(NAME)
    low, cells, skin, core = grid(mesh, h, params.part_wall_mm(NAME), layers, strength.CLAMP_BELOW_MM if plug_held else None, window)
    centres = low + h * (cells + 0.5)
    filled = strength.extra_material(centres, core, h, infill, "print") > 0
    skin[filled] += core[filled]
    core[filled] = 0
    first, last = seat_box()
    if window is not None:
        held = lambda nodes: np.any((nodes < window[0] + 1e-6) | (nodes > window[1] - 1e-6), axis=1)
    elif plug_held:
        held = lambda nodes: (nodes[:, 2] < strength.CLAMP_BELOW_MM + 1e-6) | (False if tied is None else tied(nodes))
    else:
        held = lambda nodes: np.all((nodes > first) & (nodes < last), axis=1)
    body = Cubes(h, low, cells, s.E_PLASTIC_MPA * (skin + infill**2 * core), held)
    body.centres, body.skin, body.core, body.infill = centres, skin, core, infill
    # by volume and not by which nodes lie in the box: that would jump with the grid
    in_seat = np.prod(np.clip((np.minimum(centres + h / 2, last) - np.maximum(centres - h / 2, first)) / h, 0, 1), axis=1) * (skin + core)
    body.weight = np.bincount(body.corners.ravel(), np.repeat(in_seat / 8, 8), len(body.nodes)) * ~body.fixed
    return body


def spread(body, force, moment, centre, whole=None):
    """Forces on the nodes round the servo that add up to a force (N) at `centre` and a moment (N mm).
    whole: the mount that `body` is cut out of; the forces are then its share of the whole mount's."""
    whole = whole or body
    rows = np.flatnonzero(whole.weight)
    weight = whole.weight[rows] / whole.weight.sum()
    middle = weight @ whole.nodes[rows]
    arm = whole.nodes[rows] - middle
    moment = moment + np.cross(centre - middle, force)
    turn = np.linalg.solve((weight @ (arm**2).sum(axis=1)) * np.eye(3) - (arm * weight[:, None]).T @ arm, moment)
    if whole is not body:
        rows = np.flatnonzero(body.weight)
        weight, arm = body.weight[rows] * body.h**3 / (whole.weight.sum() * whole.h**3), body.nodes[rows] - middle
    return rows, weight[:, None] * (force + np.cross(turn, arm))


def seat_units(body, whole=None):
    """1 N along each axis at SEAT_CENTRE_MM, then 1 N m about each, spread over the servo's seat."""
    units = [spread(body, force, np.zeros(3), SEAT_CENTRE_MM, whole) for force in np.eye(3)]
    return units + [spread(body, np.zeros(3), moment, SEAT_CENTRE_MM, whole) for moment in 1000 * np.eye(3)]


def moves_at(body, moves, points):
    """The moves of a solved body at other points: from the cube nearest to each, or carried on from it."""
    cubes = cKDTree(body.centres).query(points)[1]
    inside = (points - body.nodes[body.corners[cubes, 0]]) / body.h
    return sum(np.prod(np.where(corner == 1, inside, 1 - inside), axis=1)[:, None, None] * moves[body.corners[cubes, k]] for k, corner in enumerate(s.CORNERS))


def round_servo_screws(points, radius, beyond=0.0):
    """Which points lie within `radius` of a yaw servo screw's axis, between its head and the servo's face."""
    out = np.zeros(len(points), bool)
    ends = [(screw, strength.LOWER_HEAD_Z_MM, screw[2] - parts.YAW_SERVO_GAP_MM) for screw in parts.YAW_SERVO_SCREWS_MM]
    ends += [(screw, parts.BRIDGE_FROM_MM, strength.UPPER_HEAD_Z_MM) for screw in parts.YAW_SERVO_TOP_SCREWS_MM]
    for (x, y, _), low, high in ends:
        out |= (np.hypot(points[:, 0] - x, points[:, 1] - y) < radius) & (points[:, 2] > low - beyond - 1e-6) & (points[:, 2] < high + beyond + 1e-6)
    return out


def moved(body, tied, given):
    """The body's moves when its nodes `tied` (which it holds) are moved as `given` (nodes, 3, cases) says, and the forces that takes there."""
    stiffness = s.element_stiffness(1.0) * body.h
    touched = np.flatnonzero(np.isin(body.corners, tied).any(axis=1))
    freedoms = (3 * body.corners[touched][:, :, None] + np.arange(3)).reshape(-1, 24)
    scale = body.modulus[touched][:, None, None]
    cases = given.shape[2]

    def forces(moves):
        out = np.zeros((3 * len(body.nodes), cases))
        each = np.einsum("ij,mjk->mik", stiffness, moves.reshape(-1, cases)[freedoms]) * scale
        for k in range(cases):
            np.add.at(out[:, k], freedoms.ravel(), each[:, :, k].ravel())
        return out.reshape(-1, 3, cases)

    push = -forces(given)
    free = np.unique(body.corners[touched])
    free = free[~body.fixed[free]]
    moves = body.solve([(free, push[free, :, k]) for k in range(cases)]) + given
    return moves, forces(moves)[tied]


def clamped_units(body, tied, centre):
    """A rigid box clamped to the nodes `tied` (which the body holds): the body's moves under 1 N and 1 N m on the box
    about `centre`, (nodes, 3, 6), and the forces with which the box acts on those nodes, (tied, 3, 6)."""
    given = np.zeros((len(body.nodes), 3, 6))
    for k, axis in enumerate(np.eye(3)):
        given[tied, :, k] = axis
        given[tied, :, 3 + k] = np.cross(axis, body.nodes[tied] - centre) / 100
    moves, acting = moved(body, tied, given)
    arm = body.nodes[tied] - centre
    whole = np.vstack([acting.sum(axis=0), np.cross(arm[:, :, None], acting, axis=1).sum(axis=0) / 1000])
    turn = np.linalg.inv(whole)
    return (moves @ turn).astype(np.float32), acting @ turn


def drawn_shut(body, tied):
    """The body's moves when the yaw servo's two pairs of screws draw the air above and below it shut, and the pull N of one upper screw."""
    given = np.zeros((len(body.nodes), 3, 1))
    above = body.nodes[tied][:, 2] > 158.0
    given[tied, 2, 0] = np.where(above, -parts.YAW_SERVO_GAP_MM, parts.YAW_SERVO_GAP_MM)
    moves, acting = moved(body, tied, given)
    return moves, float(np.linalg.norm(acting[above].sum(axis=0)) / 2)


# --- the judgement -----------------------------------------------------------------------------------------------------


def indices(stress, squeeze_parts=True):
    """How much of the strength is used along and across the layers, for (..., 6) stresses."""
    xx, yy, zz, xy, yz, zx = np.moveaxis(stress, -1, 0)
    mises = np.sqrt(0.5 * ((xx - yy) ** 2 + (yy - zz) ** 2 + (zz - xx) ** 2) + 3 * (xy**2 + yz**2 + zx**2))
    pull = np.abs(yy) if squeeze_parts else np.maximum(yy, 0)
    return mises / strength.YIELD_XY_MPA, np.sqrt(pull**2 + 3 * (xy**2 + yz**2)) / strength.YIELD_Z_MPA


def share_of_ball(offsets, h, radius=AVERAGE_MM, fine=6):
    """How much of a cube of edge h, `offsets` from the ball's middle, lies in the ball. By this the average is over the same
    ball on every mesh; whole cubes by their middles would make it a half larger or smaller from one mesh to the next."""
    inner = (np.indices((fine,) * 3).reshape(3, -1).T + 0.5) / fine - 0.5
    halves = np.round(2 * offsets / h).astype(int)  # the ball's middle is a cube's middle or its corner
    kinds, which = np.unique(np.sort(np.abs(halves), axis=1), axis=0, return_inverse=True)
    share = np.array([np.mean(np.linalg.norm((kind / 2 + inner) * h, axis=1) < radius) for kind in kinds])
    return share[which.ravel()]


class Judge:
    """Reads the stresses of a mesh under any loads, each time at the places that those loads stress most.

    stress: (cubes, 6, unit cases). centres: of cubes of edge h. leave: cubes that are averaged over but not judged themselves;
    those with less than SLIVER of wall are left out as well."""

    def __init__(self, stress, centres, skin, h, squeeze_parts=True, leave=None):
        self.stress, self.centres, self.skin, self.h, self.squeeze_parts = stress, centres, skin, h, squeeze_parts
        self.tree, self.known = cKDTree(centres), {}
        judged = skin >= strength.SLIVER
        if leave is not None:
            judged &= ~leave
        self.judged = np.flatnonzero(judged)

    def use(self, stress, loads):
        """How much of the strength along and across the layers these stresses use under each load."""
        return indices(np.einsum("lk,nik->lni", loads, stress), self.squeeze_parts)

    def average(self, points):
        """The average stress over the wall in the ball round each point, and how much of the ball is wall. Kept, since the falls share their places."""
        names = [tuple(point) for point in np.round(points, 4)]
        new = [name for name in dict.fromkeys(names) if name not in self.known]
        ball = 4 / 3 * np.pi * AVERAGE_MM**3 / self.h**3
        for point, rows in zip(new, self.tree.query_ball_point(new, AVERAGE_MM + self.h * np.sqrt(3) / 2) if new else ()):
            weight = self.skin[rows] * share_of_ball(self.centres[rows] - point, self.h)
            self.known[point] = np.average(self.stress[rows], axis=0, weights=weight + 1e-12).astype(np.float32), weight.sum() / ball
        return np.array([self.known[name][0] for name in names]), np.array([self.known[name][1] for name in names])

    def weakest(self, loads, cells=1000):
        """The lowest factor of a single cube and of the average, each with its place, and for the average whether the layers part there.

        The averages are taken round the most stressed cube in every 0.7 mm, `cells` of them, and round those cubes' corners as well: a
        ball round a cube's middle starts half a cube under the surface, less deep on a finer mesh."""
        loads = np.asarray(loads, np.float32)
        used = np.concatenate([np.maximum(*self.use(self.stress[some], loads)).max(axis=0) for some in np.array_split(self.judged, len(self.judged) // 20000 + 1)])
        first = self.judged[np.argsort(-used)[: 20 * cells]]
        _, one = np.unique((self.centres[first] // 0.7).astype(int), axis=0, return_index=True)
        tried = self.centres[first[np.sort(one)][:cells]]
        points = np.vstack([tried, (tried[:, None] + self.h * (np.array(list(np.ndindex(2, 2, 2))) - 0.5)).reshape(-1, 3)])
        means, filled = self.average(points)
        points, means = points[filled >= LEAST_WALL], means[filled >= LEAST_WALL]
        along, across = (part.max(axis=0) for part in self.use(means, loads))
        point = int(np.argmax(np.maximum(along, across)))
        return (1 / float(used.max()), self.centres[first[0]]), (1 / float(max(along[point], across[point])), points[point], bool(across[point] > along[point]))


def weakest(stress, loads, centres, skin, h, squeeze_parts=True, leave=None):
    return Judge(stress, centres, skin, h, squeeze_parts, leave).weakest(loads)


def _one_fall(fall):
    return fall, _judge.weakest(_falls[fall])[1][:2]


def one_by_one(judge, falls):
    """{fall: (the lowest averaged factor, its place)}, each fall read at its own places. falls: {fall: loads}."""
    global _judge, _falls
    _judge, _falls = judge, falls
    with multiprocessing.get_context("fork").Pool(os.cpu_count()) as pool:
        return dict(pool.imap(_one_fall, falls, chunksize=max(1, len(falls) // 40)))


def upper_half(h, layered, groups, falls=None):
    """{group of falls: weakest()} for the mount above UPPER_ABOVE_MM, with the plug held fast, and one_by_one() of `falls`, {fall: loads}."""
    body = mount(h, layered)
    moves = body.solve(seat_units(body))
    pick = np.flatnonzero(strength.judged_cubes(body, params.part_layers(NAME) if layered else None, 0) & (body.centres[:, 2] > UPPER_ABOVE_MM))
    judge = Judge(body.stress(moves, pick), body.centres[pick], body.skin[pick], h)
    body.free()
    del moves
    return {group: judge.weakest(loads) for group, loads in groups.items()}, one_by_one(judge, falls) if falls else {}


def cut_out(spot, falls):
    """{edge of the cubes: {fall: weakest()}} round one place above the foot, on cubes that the whole mount would not fit in memory with.

    A box round the place is cut out of the mount and moved at its cut faces as the whole mount on CUT_FROM_MM cubes moves there; layers apart."""
    whole = mount(CUT_FROM_MM, True)
    moves = whole.solve(seat_units(whole))
    whole.free()
    window, out = (spot - CUT_REACH_MM, spot + CUT_REACH_MM), {}
    for h in CUT_CUBES_MM:
        body = mount(h, True, window=window)
        tied = np.flatnonzero(body.fixed)
        given = np.zeros((len(body.nodes), 3, 6))
        given[tied] = moves_at(whole, moves, body.nodes[tied])
        inside = moved(body, tied, given)[0] + body.solve(seat_units(body, whole))
        pick = np.flatnonzero(strength.judged_cubes(body, params.part_layers(NAME), 0))
        edge = np.any(np.abs(body.centres[pick] - spot) > CUT_REACH_MM - CUT_EDGE_MM, axis=1)
        judge = Judge(body.stress(inside, pick), body.centres[pick], body.skin[pick], h, leave=edge)
        body.free()
        out[h] = {fall: judge.weakest(loads) for fall, loads in falls.items()}
    return out


def clamped_half(h, layered, groups):
    """upper_half() with the yaw servo as a rigid box clamped at its four screws: {group: (weakest() away from the screws, weakest() at them)}.
    Besides (pull N of one upper screw, weakest()) when all four are turned until no air is left, with no load at all."""
    tie = lambda nodes: round_servo_screws(nodes, SERVO_HEAD_MM)
    body = mount(h, layered, tied=tie)
    tied = np.flatnonzero(tie(body.nodes))
    moves, _ = clamped_units(body, tied, SEAT_CENTRE_MM)
    shut, pull = drawn_shut(body, tied)
    pick = np.flatnonzero(strength.judged_cubes(body, params.part_layers(NAME) if layered else None, 0) & (body.centres[:, 2] > UPPER_ABOVE_MM))
    stress, tight = body.stress(moves, pick), body.stress(shut, pick)
    body.free()
    near = round_servo_screws(body.centres[pick], NEAR_SERVO_SCREW_MM, 1.5)
    return {group: [weakest(stress, loads, body.centres[pick], body.skin[pick], h, leave=leave) for leave in (near, ~near)] for group, loads in groups.items()}, (pull, weakest(tight, [[1.0]], body.centres[pick], body.skin[pick], h))


def under_a_push(points):
    """The plastic that a contact or a screw presses on itself, which is averaged over but not judged in the foot: the hook's
    ribs to a depth of RIB_DEPTH_MM, and HOLE_ROUND_MM round the axis of each neck screw. The hook's root, behind and above the ribs, is judged."""
    import saddle_loads as saddle

    face = parts.BLOCK_REAR_MM - parts.HOOK_RIB_GAP_MM
    top = getattr(parts, "HOOK_FACE_TOP_MM", parts.BLOCK_TOP_MM)  # a --repo from before 2026-12-25 has no groove above the ribs
    out = np.zeros(len(points), bool)
    for low, high in parts.HOOK_RIBS_MM:
        out |= (points[:, 0] > face - RIB_DEPTH_MM) & (points[:, 1] > low) & (points[:, 1] < high) & (points[:, 2] < top)
    for x, y, z in saddle.SCREWS:
        out |= (np.hypot(points[:, 0] - x, points[:, 2] - z) < HOLE_ROUND_MM) & (np.sign(points[:, 1]) == np.sign(y))
    return out


def slopes(patches):
    """For each contact patch a function of points on its face, 1 at its middle and falling to 0 at the middle of the next patch.

    saddle_loads.py cuts a face into patches and finds one force for each. An even pressure on each would jump from patch
    to patch, and at such a jump the shear under the face has no limit, which no real contact does to a part. With these
    shares the pressure runs straight from middle to middle, and it still ends at the edge of the face."""
    out = []
    for place, axis, push, centre, size in patches:
        ends = []  # (in-plane axis, sign, distance to the next patch's middle)
        for other, there in ((k, sign) for k in range(3) if k != axis for sign in (-1, 1)):
            for place2, axis2, push2, centre2, size2 in patches:
                gap = centre2 - centre
                if (place2, axis2, push2) == (place, axis, push) and np.isclose(there * gap[other], size[other] + size2[other]) and np.allclose(np.delete(gap, other), 0):
                    ends.append((other, there, abs(gap[other])))

        def share(points, centre=centre, size=size, ends=ends, axis=axis):
            away = points - centre
            weight = np.ones(len(points))
            for k in (k for k in range(3) if k != axis):
                for sign in (-1, 1):
                    side = sign * away[:, k] > 0
                    reach = next((far for other, there, far in ends if (other, there) == (k, sign)), None)
                    weight[side] *= (np.abs(away[side, k]) <= size[k] + 0.1) if reach is None else np.clip(1 - np.abs(away[side, k]) / reach, 0, 1)
            return weight

        out.append(share)
    return out


class Foot:
    """The mount held at the yaw servo's seat and pushed where it touches the trunk: saddle_loads.Mount on fine cubes."""

    def __init__(self, h, layered):
        import saddle_loads as saddle

        self.h = h
        body = mount(h, layered, plug_held=False)
        stiff = np.bincount(body.corners.ravel(), np.repeat(body.skin + body.infill**2 * body.core, 8), len(body.nodes))
        self.places, self.areas, self.points, self.pushes, loads = [], [], [], [], []

        def add(place, area, rows, push, share=1.0):
            weight = share * stiff[rows]
            weight = weight / weight.sum()
            loads.append((rows, weight[:, None] * push))
            self.places.append(place)
            self.areas.append(area)
            self.points.append(weight @ body.nodes[rows])
            self.pushes.append(push)

        patches = list(saddle.patches())
        for (place, axis, push, centre, size), share in zip(patches, slopes(patches)):
            near = np.flatnonzero((np.abs(body.nodes[:, axis] - centre[axis]) <= 1.01 * h) & (share(body.nodes) > 0))
            if not len(near):
                raise ValueError(f"no plastic at the {place} contact {centre}")
            outward = -push * body.nodes[near][:, axis]
            near = near[outward >= outward.max() - 1e-6]
            add(place, float(np.prod(2 * size[size > 0])), near, push * np.eye(3)[axis], share(body.nodes[near]))
        for x, y, z in saddle.SCREWS:
            centre = np.array([x, np.sign(y) * (parts.PLUG_HALF_MM - parts.PLUG_TAB_MM / 2), z])
            rows = np.flatnonzero(np.all(np.abs(body.nodes - centre) <= (1.1 + 0.6 * h, 2.6, 1.1 + 0.6 * h), axis=1))
            for axis in (0, 2):
                add("screw", 1.0, rows, np.eye(3)[axis])
        self.places = np.array(self.places)
        pick = np.flatnonzero((body.skin > 0) & (body.centres[:, 2] < FOOT_BELOW_MM))
        stress, self.flexibility = [], np.zeros((len(loads),) * 2)
        for start in range(0, len(loads), 2 * LOADS_AT_ONCE):
            moves = body.solve(loads[start : start + 2 * LOADS_AT_ONCE], tol=2e-5)
            for i, (rows, force) in enumerate(loads):
                self.flexibility[i, start : start + moves.shape[2]] = np.einsum("nd,ndk->k", force, moves[rows])
            stress.append(body.stress(moves, pick))
        self.stress = np.concatenate(stress, axis=2)
        self.flexibility = (self.flexibility + self.flexibility.T) / 2
        self.centres, self.skin = body.centres[pick], body.skin[pick]
        body.free()

    def solve(self, loads, gaps):
        """The contact and screw forces under each of these loads, and how far a screw hole stretches, mm: infinite if nothing holds the mount."""
        import saddle_loads as saddle

        global _foot
        _foot = self
        with multiprocessing.get_context("fork").Pool(saddle.WORKERS) as pool:
            solved = pool.map(_contact, [(load, gaps) for load in loads], chunksize=4)
        return np.array([force for force, _ in solved]), np.array([slip for _, slip in solved])

    def judge(self, loads, gaps):
        """(largest stretch of a screw hole mm, weakest()) over loads as saddle_loads.fall_groups gives them."""
        forces, stretch = self.solve(loads, gaps)
        if not np.isfinite(stretch).all():
            raise ValueError("a fall in which nothing holds the mount: its forces do not balance, so they say nothing about the stress")
        return stretch.max(), weakest(self.stress, forces, self.centres, self.skin, self.h, False, under_a_push(self.centres))

    def each(self, falls, gaps):
        """{fall: (factor, its place, stretch of the worst screw hole mm)} for falls, {fall: a few loads}. A fall in which nothing holds the mount gets 0."""
        forces, stretch = self.solve(np.vstack(list(falls.values())), gaps)
        ends = np.cumsum([len(loads) for loads in falls.values()])[:-1]
        forces, stretch = dict(zip(falls, np.split(forces, ends))), {fall: float(slips.max()) for fall, slips in zip(falls, np.split(stretch, ends))}
        judge = Judge(self.stress, self.centres, self.skin, self.h, False, under_a_push(self.centres))
        factors = one_by_one(judge, {fall: forces[fall] for fall in falls if np.isfinite(stretch[fall])})
        return {fall: (*factors.get(fall, (0.0, np.zeros(3))), stretch[fall]) for fall in falls}


def _contact(task):
    import saddle_loads as saddle

    load, gaps = task
    return saddle.flexible_contact(load, _foot.flexibility, _foot.places, _foot.points, _foot.pushes, _foot.areas, gaps)


# --- the record --------------------------------------------------------------------------------------------------------

GROUPS = {  # strength.impact_cases' names and saddle_loads.fall_groups'
    "falls, default contacts": ("default", ("default", "parked or reaching")),
    "falls from the walking posture, default contacts": ("carry default", ("default", "walking hub")),
    "falls, stiffer contacts": ("stiffer", ("stiffer", "parked or reaching")),
    "falls from the walking posture, stiffer contacts": ("carry stiffer", ("stiffer", "walking hub")),
}


def all_round():
    """({fall: its history as strength.fall_loads() gives it}, {contacts: how deep the robot sinks into the floor in each fall, mm}) for ROUND.
    Runs that falls.py does not call a fall are left out: 6 of 648, propped on the arm at 56 to 60 degrees. The robot stays up under none."""
    import falls

    usual, runs, sinks = (falls.PUSH_N, falls.DIRECTIONS, falls.run, falls.CONTACTS), [], {}
    turns = [2 * np.pi * k / ROUND["directions"] for k in range(ROUND["directions"])]

    def run(m, *args, observe, **kwargs):
        deepest = [0.0]
        ground = [g for g in range(m.ngeom) if m.geom_type[g] == 0]  # planes

        def watch(m, d):
            observe(m, d)
            touching = np.isin(d.contact.geom, ground).any(axis=1)
            if d.time > falls.SETTLE_S and touching.any():
                deepest[0] = min(deepest[0], d.contact.dist[touching].min())

        result = usual[2](m, *args, observe=watch, **kwargs)
        runs.append((result.get("fell"), -1000 * deepest[0]))
        return result

    out = {}
    try:
        falls.CONTACTS = usual[3] | ROUND["contacts"]
        falls.run, falls.DIRECTIONS = run, {f"{np.degrees(turn):.0f} deg": (np.cos(turn), np.sin(turn)) for turn in turns}
        for push in ROUND["pushes"]:
            falls.PUSH_N = push * usual[0]
            runs.clear()
            histories = strength.fall_loads(SEAT_CENTRE_MM, carry=True)
            for ((contact, stance, direction, option), trace), (fell, sink) in zip(histories.items(), runs, strict=True):
                if fell:
                    out[contact, stance, direction, f"{option}, {push:.2f} of the push"] = trace
                    sinks.setdefault(contact, []).append(sink)
    finally:
        falls.PUSH_N, falls.DIRECTIONS, falls.run, falls.CONTACTS = usual
    return out, sinks


def about(histories, centre):
    """The same histories with the moment about another point."""
    out = {}
    for fall, trace in histories.items():
        moved_trace = trace.copy()
        moved_trace[:, 4:7] += np.cross(SEAT_CENTRE_MM - centre, trace[:, 1:4])
        out[fall] = moved_trace
    return out


def upper_corners(histories):
    cases = strength.impact_cases(histories)
    return {name: rows[strength.fall_vertices(rows[:, :6])][:, :6] for name, (rows, _) in ((name, cases[key]) for name, (key, _) in GROUPS.items())}


def code_alone(text):
    """A program's lines without its comments, docstrings, blank lines and line ends' spaces."""
    lines = text.splitlines()
    for token in tokenize.generate_tokens(io.StringIO(text).readline):
        if token.type == tokenize.COMMENT:
            lines[token.start[0] - 1] = lines[token.start[0] - 1][: token.start[1]]
    for node in ast.walk(ast.parse(text)):
        body = getattr(node, "body", None)
        if isinstance(body, list) and body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant):
            lines[body[0].lineno - 1 : body[0].end_lineno] = [""] * (body[0].end_lineno - body[0].lineno + 1)
    return "\n".join(line.rstrip() for line in lines if line.strip())


def method_judged():
    """Which method an output is of: the code of this program and of those whose functions and constants it uses, and the solver's."""
    code = "".join(code_alone((HERE / name).read_text(encoding="utf-8")) for name in ("fine_strength.py", "strength.py", "saddle_loads.py", "stiffness.py"))
    code = code.encode() + (HERE / "fine_solver.c").read_bytes().replace(b"\r\n", b"\n")
    return f"By the method of fine_strength.py, SHA-256 {hashlib.sha256(code).hexdigest()[:16]}: averages over {AVERAGE_MM} mm, balls at least {100 * LEAST_WALL:.0f} % wall"


def place(point):
    if not np.any(point):
        return "nothing holds the mount"
    return "[" + ", ".join(f"{abs(v) if i == 1 else v:.1f}" for i, v in enumerate(point)) + "]"


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--quick", action="store_true", help="0.5 mm cubes and the cautious model alone; does not write fine_strength.txt")
    parser.add_argument("--repo", help="judge the mount of this checkout; does not write fine_strength.txt")
    parser.add_argument("--upper", action="store_true", help="the upper part alone; does not write fine_strength.txt")
    args = parser.parse_args()
    lines = []

    def say(text=""):
        print(text, flush=True)
        lines.append(text)

    import saddle_loads as saddle

    models = [(h, layered) for h in ((0.5,) if args.quick else (0.5, 0.375)) for layered in ((True,) if args.quick else (False, True))]
    named = {False: "uniform wall", True: "layers apart"}
    say(f"The neck mount in the simulated falls. Factor = strength / stress: at the most stressed cube, and with the stress averaged over the plastic within {AVERAGE_MM} mm.")
    say("Places in the trunk frame, mm, with y as its size.")
    if not args.repo:
        say(strength.shape_judged())
        say(method_judged())
    say()
    say(f"Above z = {UPPER_ABOVE_MM:.0f} mm, the plug held fast")
    say("| Model | Cubes mm | Load | Factor of one cube | at | Factor averaged | at | Limited |")
    say("| --- | ---: | --- | ---: | --- | ---: | --- | --- |")
    corners = upper_corners(strength.fall_loads(SEAT_CENTRE_MM, carry=True))
    histories, sinks = ({}, {}) if args.quick else all_round()
    each_fall = {fall: loads[strength.fall_vertices(loads)] for fall, loads in ((fall, trace[:, 1:7] / (1, 1, 1, 1000, 1000, 1000)) for fall, trace in histories.items())}
    factors, stretches = [], {}
    for h, layered in models + ([] if args.quick else [(ROUND_CUBES_MM["upper"], True)]):
        found, each = upper_half(h, layered, corners, each_fall if (h, layered) == (ROUND_CUBES_MM["upper"], True) else None)
        factors += [each] if each else []
        for name in GROUPS:
            (cube, where), (average, there, across) = found[name]
            say(f"| {named[layered]} | {h} | {name} | {cube:.2f} | {place(where)} | {average:.2f} | {place(there)} | {'across' if across else 'along'} the layers |")
    if not args.upper:
        if not args.repo:  # an older mount has other screws there
            say()
            say("The same with the yaw servo as a rigid box clamped at its four screws alone")
            say(f"| Model | Cubes mm | Load | Factor averaged, more than {NEAR_SERVO_SCREW_MM:.0f} mm from the screws | at | Factor averaged, at the screws | at |")
            say("| --- | ---: | --- | ---: | --- | ---: | --- |")
            clamped, (pull, (_, (tight, where, _))) = clamped_half(0.5, True, corners)
            for name, ((_, (away, there, _)), (_, (local, here, _))) in clamped.items():
                say(f"| {named[True]} | 0.5 | {name} | {away:.2f} | {place(there)} | {local:.2f} | {place(here)} |")
            say(f"If all four screws are turned until the {2 * parts.YAW_SERVO_GAP_MM:.1f} mm of air round the servo is gone, each upper one pulls {pull:.0f} N and the factor is {tight:.2f} at {place(where)}, with no load on the arm.")
        say()
        say(f"The foot below z = {FOOT_BELOW_MM:.0f} mm, with the socket and the saddle in contact and the screws yielding at {saddle.ALLOWANCE_N:.0f} N")
        say("| Model | Cubes mm | Gaps | Load | Stretch of the worst screw hole mm | Factor of one cube | at | Factor averaged | at | Limited |")
        say("| --- | ---: | --- | --- | ---: | ---: | --- | ---: | --- | --- |")
        groups = saddle.fall_groups(strength.fall_loads(saddle.CENTRE, carry=True), saddle.LARGEST)
        for h, layered in [(h, layered) for h, layered in models if layered]:
            foot = Foot(h, layered)
            for gaps in ("as drawn",) if args.quick else ("as drawn", "wide"):
                for name, (_, key) in GROUPS.items():
                    slip, ((cube, where), (average, there, across)) = foot.judge(groups[key], saddle.GAPS_MM[gaps])
                    say(f"| {named[layered]} | {h} | {gaps} | {name} | {slip:.2f} | {cube:.2f} | {place(where)} | {average:.2f} | {place(there)} | {'across' if across else 'along'} the layers |")
            if h == ROUND_CUBES_MM["foot"]:
                here = about(histories, saddle.CENTRE)
                few = {}
                for fall, trace in here.items():
                    loads = saddle.hull(trace[:, 1:7] / (1, 1, 1, *[saddle.SCALE_MM] * 3))
                    few[fall] = loads[np.argsort(-np.linalg.norm(loads, axis=1))[:SAMPLES_A_FALL]]
                each = foot.each(few, saddle.GAPS_MM["as drawn"])
                factors.append({fall: read[:2] for fall, read in each.items()})
                stretches = {fall: read[2] for fall, read in each.items()}
            del foot
    if factors:
        say()
        say(f"Falls all round, one by one: {ROUND['directions']} directions, both answers of the program, pushes of {', '.join(f'{100 * push:.0f}' for push in ROUND['pushes'])} % of falls.py's; layers apart")
        say(f"Of each fall the lower averaged factor of the two parts: above the foot on {ROUND_CUBES_MM['upper']} mm cubes, the foot on {ROUND_CUBES_MM['foot']} mm cubes with the gaps as drawn." if len(factors) == 2 else "Above the foot alone.")
        say("| Contacts | The robot sinks into the floor by mm | From | Falls | Lowest factor | One fall in ten is under | Half are under | Falls under 1 | Stretch of the worst screw hole mm | Lowest at |")
        say("| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |")
        lowest = {fall: min((part[fall] for part in factors), key=lambda read: read[0]) for fall in factors[0]}
        for contact in sinks:
            for posture, stances in (("parked or reaching", ("walking", "reaching")), ("the walking posture", ("carry",))):
                names = [fall for fall in lowest if fall[0] == contact and fall[1] in stances]
                those = np.array([lowest[fall][0] for fall in names])
                hole = max((stretches[fall] for fall in names if fall in stretches), default=float("nan"))
                say(f"| {contact} | {min(sinks[contact]):.0f} to {max(sinks[contact]):.0f} | {posture} | {len(those)} | {those.min():.2f} | {np.percentile(those, 10):.2f} | {np.median(those):.2f} | {np.sum(those < 1)} | {'over 10' if hole > 10 else f'{hole:.2f}'} | {place(lowest[names[int(np.argmin(those))]][1])} |")
    if factors and not args.repo:
        above = {contact: min((fall for fall in factors[0] if fall[0] == contact), key=lambda fall: factors[0][fall][0]) for contact in ("default", "stiffer")}
        spot = factors[0][above["default"]][1]
        say()
        say(f"The place of the lowest factor above the foot in the default falls, {np.round(spot, 1).tolist()}, cut out of the mount and put on finer cubes; {CUT_REACH_MM:.0f} mm from it on every side the cut-out moves as the whole mount on {CUT_FROM_MM} mm cubes does")
        say("| Cubes mm | Fall | Factor of one cube | at | Factor averaged | at |")
        say("| ---: | --- | ---: | --- | ---: | --- |")
        for h, read in cut_out(spot, {fall: each_fall[fall] for fall in above.values()}).items():
            for fall, ((cube, where), (average, there, _)) in read.items():
                say(f"| {h} | {fall[0]} contacts, {fall[1]}, {fall[2]}, {fall[3]} | {cube:.2f} | {place(where)} | {average:.2f} | {place(there)} |")
    if not (args.quick or args.repo or args.upper):
        OUT.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
