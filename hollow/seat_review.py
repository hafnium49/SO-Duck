"""Reproduce the mechanical comparisons in NECK_WRIST_REVIEW.md, without changing any print files.

    OPENBLAS_NUM_THREADS=1 python hollow/seat_review.py wrist
    OPENBLAS_NUM_THREADS=1 python hollow/seat_review.py wrist --fine
    OPENBLAS_NUM_THREADS=1 python hollow/seat_review.py neck

The study uses the original straight bridge, the neck STEP, the stock parts built with
cad/build_parts.py --stock and the loads in stiffness.py. Sliced masses are separate from the finite-element model.
"""

import argparse

import cadquery as cq
import numpy as np
from scipy import ndimage

import stiffness as s
from stiffness import parts, stock


STRAIGHT_WRIST = s.HERE / "review-meshes" / "straight-wrist-a0ac58c"


def straight_wrist():
    """Start every comparison from the STEP before the tapers were added."""
    return cq.importers.importStep(str(STRAIGHT_WRIST.with_suffix(".step"))).val()


def wrist_gussets():
    """The two side tapers and the rear one of this study: 45 degrees, from the straight bridge into the seat's underside.

    The released link carried them until its bridge became the shaped arm of parts._wrist_arm.
    """
    back, end, half, low, high, lap = -12.5, 3.5, 14.0, 28.0, 35.0, 0.1
    for sign in (-1, 1):
        start = half - lap
        profile = [(sign * start, low), (sign * (start + high - low), high), (sign * start, high)]
        yield cq.Workplane("YZ", origin=(back, 0, 0)).polyline(profile).close().extrude(end - back).val()
    low, high, start = 27.2, 35.6, back + lap
    yield cq.Workplane("XZ").polyline([(start, low), (start - (high - low), high), (start, high)]).close().extrude(half, both=True).val()


def trial_wrist(link, sides=True, back=True):
    """Add the side and rear tapers, together or separately."""
    left, right, rear = wrist_gussets()
    additions = [left, right] if sides else []
    if back:
        additions.append(rear)
    return parts._join("trial wrist", link, *additions)


class StudyGrid(s.Voxels):
    """Retain element data only for the study. The neck prints with +y up."""

    def __init__(self, mesh, pitch, fill, extra):
        self.extra = extra
        super().__init__(mesh, h=pitch, infill=fill)

    def wall_cells(self, inside, pitch, wall):
        skin = super().wall_cells(inside, pitch, wall)
        if self.extra == "perimeter":
            for j in range(inside.shape[1]):
                skin[:, j, :] |= super().wall_cells(inside[:, j, :], pitch, 1.35)
        if self.extra == "caps":
            # The remaining core must have 1.2 mm of material above and below it.
            radius = int(1.2 / pitch + 0.5)
            core = ndimage.minimum_filter1d(inside, 2 * radius + 1, axis=1, mode="constant")
            skin |= inside & ~core
        return skin

    def assemble(self, freedoms, modulus, h):
        self.dofs, self.modulus, self.element = freedoms, modulus, s.element_stiffness(h)
        self.z = self.nodes[freedoms[:, 0] // 3, 2] + h / 2
        super().assemble(freedoms, modulus, h)

    def energy(self, movement):
        """Element strain energies in N mm. Verify the sum against the global matrix."""
        u = movement.ravel()
        local = u[self.dofs]
        energy = 0.5 * self.modulus * np.einsum("ij,ij->i", local @ self.element, local)
        if not np.isclose(energy.sum(), 0.5 * u @ (self.stiffness @ u), rtol=1e-6):
            raise ValueError("element energies do not sum to the global strain energy")
        return energy


def analyse(grid, fixed, seat, load, bands):
    grid.clamp(fixed)
    moves = [grid.solve(grid.spread(seat, moment=1000 * a)) for a in np.eye(3)]
    turns = np.column_stack([grid.carried(seat, u)[0] for u in moves])
    _, values, axes = np.linalg.svd(turns)
    moment = grid.energy(np.tensordot(axes[0], moves, axes=1))
    print(f"  worst rotation {values[0]:.5f} deg/Nm")
    if load is None:
        return
    kg, centre, point = load
    pulls = [grid.solve(grid.spread(seat, kg * s.G * a, at=centre)) for a in np.eye(3)]
    shifts = [np.linalg.norm(grid.carried(seat, u, point)[1]) for u in pulls]
    gravity = grid.energy(pulls[np.argmax(shifts)])
    print(f"  largest tool displacement {max(shifts):.4f} mm")
    for low, high in bands:
        mask = (grid.z >= low) & (grid.z < high)
        shares = [e[mask].sum() / e.sum() for e in (moment, gravity)]
        print(f"  z [{low}, {high}) mm, energy under moment {shares[0]:.2%}, gravity {shares[1]:.2%}")


def run(part, fine):
    wrist = part == "wrist"
    name = "forearm_roll_to_wrist" if wrist else "neck_socket_mount"
    if wrist:
        link = straight_wrist()
    else:
        link = cq.importers.importStep(str(s.HERE / "parts" / (name + ".step"))).val()
    robot = s.robot_model()
    if not wrist:
        # Hold the carried load fixed at the straight-wrist mass and centre in a0ac58c.
        body = robot.model.body("forearm_roll_linkage").id
        robot.model.body_mass[body] = 0.0827757804
        robot.model.body_ipos[body] = [-0.02007171867, -0.0002838297158, 0.04686642354]
    _, _, _, clamp, box, load = next(row for row in s.cases(robot) if row[0] == name)
    bands = [(12, 25), (33, 42)] if wrist else [(88, 128), (150, np.inf)]
    trials = [("straight" if wrist else "current", link, 0.15, None)]
    if wrist:
        if not fine:
            trials += [("sides", trial_wrist(link, back=False), 0.15, None),
                       ("back", trial_wrist(link, sides=False), 0.15, None)]
        trials.append(("combined", trial_wrist(link), 0.15, None))
    else:
        trials += [("three perimeters", link, 0.106, "perimeter"), ("six solid layers", link, 0.11, "caps")]
    if not fine:
        trials.append(("double infill", link, 0.30, None))
    reference = None
    for label, solid, fill, extra in trials:
        print(label, flush=True)
        grid = StudyGrid(stock.tessellate(solid, 0.05, 0.2), 0.75 if fine else 1.0, fill, extra)
        fixed = clamp(grid.nodes)
        seat = np.all((grid.nodes > box[0]) & (grid.nodes < box[1]), axis=1) & ~fixed
        if reference is None:
            reference = grid.nodes[fixed], set(map(tuple, grid.nodes[seat]))
        else:
            # The taper puts a few new nodes in the padded seat box. Never load those.
            clamp_nodes, load_nodes = reference
            seat[seat] = [tuple(point) in load_nodes for point in grid.nodes[seat]]
            if not np.array_equal(grid.nodes[fixed], clamp_nodes) or seat.sum() != len(load_nodes):
                raise ValueError("original clamp or servo load nodes missing")
        analyse(grid, fixed, seat, None if fine else load, bands)
        del grid


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("part", choices=["wrist", "neck"])
    parser.add_argument("--fine", action="store_true", help="compare wrist rotations on a 0.75 mm grid")
    args = parser.parse_args()
    if args.fine and args.part != "wrist":
        parser.error("--fine is for the wrist comparison")
    run(args.part, args.fine)
