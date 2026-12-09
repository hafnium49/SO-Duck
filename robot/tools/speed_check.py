"""Why 30 deg/s and 60 deg/s^2 keep the static checks fair: the arm's inertial effects (robot/README.md).

Every stored posture is checked statically: support margin, shoulder load, collisions. That is a
fair model only while the arm's inertial forces are small against gravity. For random pairs of
postures within the guard's limits, the program's own timing (soduck/motions.py) moves the six
arm joints from one to the other, and the program's own stop (B: the player slows along the path,
motions.Player.hold) is tried halfway through each. Along each, sampled every 2 ms:

- the zero-moment point's shift from the centre of mass's ground projection (cart-table model,
  legs held): z_com * |horizontal acceleration of the centre of mass| / g, against the guard's
  support margin;
- the dynamic torque about the shoulder pitch axis from the arm's point masses (r x m a), against
  the guard's empty shoulder load limit.

The links are point masses, so their own rotational inertia is left out; the result says so.

    python robot/tools/speed_check.py [--motions 40] [--seed 1]
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from soduck import arm as armlib  # noqa: E402
from soduck import guard  # noqa: E402
from soduck.motions import MAX_ACCEL, MAX_SPEED, Motion, Player  # noqa: E402

DT = 0.002


def effects(arm, qs):
    """Worst zero-moment point shift (m) and shoulder pitch dynamic torque (N m) along sampled postures."""
    centres, axes = [], []
    for q in qs:
        Rs, ps = arm.fk(q, 0.0)
        centres.append(np.einsum("nij,nj->ni", Rs[:7], arm.c) + ps[:7])
        axes.append((Rs[1][:, 2], ps[1]))
    centres = np.array(centres)
    acc = np.gradient(np.gradient(centres, DT, axis=0), DT, axis=0)
    arm_acc = (arm.m[None, :, None] * acc).sum(axis=1)
    com = (arm.static_moment[None] + (arm.m[None, :, None] * centres).sum(axis=1)) / arm.total_m
    z = com @ arm.up + arm.height
    horizontal = arm_acc - np.outer(arm_acc @ arm.up, arm.up)
    shift = z * np.linalg.norm(horizontal, axis=1) / arm.total_m / guard.G
    torque = [abs(ax @ np.cross(centres[t, 1:] - p, arm.m[1:, None] * acc[t, 1:]).sum(axis=0))
              for t, (ax, p) in enumerate(axes)]
    return float(shift[2:-2].max()), float(max(torque[2:-2])), float(z.max())


def played(motion, stop_at=None):
    """The motion as the player plays it, every DT; with a stop (hold) at stop_at seconds, until at rest."""
    player = Player()
    player.start(motion, motion.postures[0])
    out = [motion.postures[0]]
    t = 0.0
    while not player.at_rest:
        if stop_at is not None and t >= stop_at and not player.paused:
            player.hold()
        out.append(player.step(DT))
        t += DT
    return np.array(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--motions", type=int, default=40)
    parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args()
    arm = armlib.load_arm()
    rng = np.random.default_rng(args.seed)
    worst = {"moves": [0.0, 0.0], "stops": [0.0, 0.0]}
    height = 0.0
    for _ in range(args.motions):
        a, b = rng.uniform(arm.low, arm.high, size=(2, 6))
        m = Motion([a, b], speed=MAX_SPEED, accel=MAX_ACCEL)
        for kind, qs in (("moves", played(m)), ("stops", played(m, stop_at=m.duration / 2))):
            shift, torque, z = effects(arm, qs)
            worst[kind] = [max(worst[kind][0], shift), max(worst[kind][1], torque)]
            height = max(height, z)
    print(f"arm mass {arm.m.sum():.3f} kg of {arm.total_m:.3f} kg; centre of mass up to {1000 * height:.0f} mm above the floor")
    print(f"limits: {math.degrees(MAX_SPEED):.0f} deg/s, {math.degrees(MAX_ACCEL):.0f} deg/s^2 per joint; "
          f"{args.motions} random motions within the guard's limits, each also stopped halfway (B), sampled every {1000 * DT:.0f} ms")
    for kind, (shift, torque) in worst.items():
        print(f"{kind}: zero-moment point shift {1000 * shift:.2f} mm ({100 * shift / arm.margin_min:.0f} % of the "
              f"{1000 * arm.margin_min:.1f} mm support margin); shoulder pitch dynamic torque {torque:.4f} N m "
              f"({100 * torque / arm.limit_empty:.1f} % of the {arm.limit_empty:.3f} N m empty load limit)")
    print("Point masses: each link's own rotational inertia is left out.")


if __name__ == "__main__":
    main()
