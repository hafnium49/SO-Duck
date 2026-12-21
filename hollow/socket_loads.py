"""Optimistic screw shear with frictionless socket bearing in simulated falls."""
from functools import lru_cache

import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull

import strength
from strength import params, parts

CENTRE = np.mean(params.NECK_SCREWS_MM, axis=0)
WALL_TOP_MM = 72.5  # trunk socket, parts.py
SIDES = 32


@lru_cache(maxsize=2)
def problem(bearing):
    """A common scale on the four shear limits. Free contact reactions can only push."""
    columns = []
    for x, _, z in np.array(params.NECK_SCREWS_MM) - CENTRE:
        columns.extend([(1, 0, z), (0, 1, -x)])  # Fx, Fz and pitch (N, N, N mm)
    n = len(columns)
    if bearing:
        # Allow the full overlapping face, including simultaneous reactions across gaps.
        columns.extend((1, 0, z - CENTRE[2]) for z in (parts.PLUG_Z_MM[0], WALL_TOP_MM))
        columns.extend((0, 1, CENTRE[0] - x) for x in parts.PLUG_X_MM)
    columns.append((0, 0, 0))
    bounds = [(None, None)] * n + [(0, None)] * (len(columns) - n)
    cost = np.zeros(len(columns))
    cost[-1] = 1
    # Tangents circumscribe a circle, so the polygon only relaxes the shear limit.
    angles = 2 * np.pi * np.arange(SIDES) / SIDES
    directions = np.column_stack((np.cos(angles), np.sin(angles)))
    limits = np.zeros((SIDES * (n // 2), len(columns)))
    limits[:, :n] = np.kron(np.eye(n // 2), directions)
    limits[:, -1] = -strength.NECK_SHEAR_N
    return dict(c=cost, A_ub=limits, b_ub=np.zeros(len(limits)), A_eq=np.array(columns).T, bounds=bounds)


def utilization(reaction, bearing):
    result = linprog(**problem(bearing), b_eq=reaction, method="highs")
    if not result.success:
        raise ValueError(result.message)
    return result.fun


def corner_bound(reaction):
    """Independent pitch limit with circular shear capacity and frictionless contact."""
    fx, fz, my = reaction
    limits = [0.]
    for sign, x, z in [(1, parts.PLUG_X_MM[0], WALL_TOP_MM), (-1, parts.PLUG_X_MM[1], parts.PLUG_Z_MM[0])]:
        pitch = my - (z - CENTRE[2]) * fx + (x - CENTRE[0]) * fz
        reach = sum(np.hypot(bx - x, bz - z) for bx, _, bz in params.NECK_SCREWS_MM)
        limits.append(sign * pitch / (reach * strength.NECK_SHEAR_N))
    return max(limits)


def worst(samples, bearing):
    # Convex combinations of equilibrium solutions remain feasible at the larger scale.
    indices = (ConvexHull(samples).vertices if np.linalg.matrix_rank(samples - samples[0]) == 3
               else range(len(samples)))
    return max((utilization(samples[i], bearing), int(i)) for i in indices)


def main():
    histories = strength.fall_loads(CENTRE, carry=True)
    for contact in ("default", "stiffer"):
        for carry in (False, True):
            rows, tags = [], []
            for (model, posture, direction, action), trace in histories.items():
                if model != contact or (posture == "carry") != carry:
                    continue
                rows.append(trace[:, [1, 3, 5]])  # parent reaction on mount about CENTRE
                tags.extend((posture, direction, action, t) for t in trace[:, 0])
            if len(rows) != (8 if carry else 16):
                raise ValueError("unexpected fall set")
            samples = np.vstack(rows)
            print(contact, "carry" if carry else "historical", len(rows), "runs,", len(samples), "samples")
            for bearing in (False, True):
                ratio, idx = worst(samples, bearing)
                pose, direction, action, t = tags[idx]
                load = " ".join(f"{v:.2f}" for v in samples[idx])
                label = "with bearing" if bearing else "screws alone"
                if bearing:
                    bound = corner_bound(samples[idx])
                    if ratio / np.cos(np.pi / SIDES) < bound - 1.e-7:
                        raise ValueError("equilibrium contradicts the pitch bound")
                    print(f"  pitch bound at bearing peak {bound:.4f}")
                print(f"  {label} {ratio:.4f} at {pose} {direction} {action} {t:.3f} s, Fx Fz My {load}")


if __name__ == "__main__":
    main()
