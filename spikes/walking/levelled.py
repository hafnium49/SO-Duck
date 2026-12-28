"""What stage 3 leaves in the legs' zeros of made-up Ducks, without and with its step that takes out what both soles read alike, and how they walk.

    python spikes/walking/levelled.py <Open_Duck_Playground at b9be205> <the SO-Duck's policy.onnx> [--ducks N] [--seeds N] [--jobs N]

Every horn sits up to 7.2 deg off, which is half a tooth. The trunk lies up to 2 deg and 2 mm off its place on the stand in every direction, the IMU's
board up to 2 deg off in the trunk, and each joint reads to 0.3 deg. The stage sets the ten zeros from the stand (stage_robot.trim), then takes
the soles' twist out of the ankles, and now also what both soles read alike (stage_robot.both_alike). The Ducks then walk as in together.py, with friction that
grows with the load and 0.5 deg of play, once sound but for their zeros and once with every other fault of trials.py. Simulation only: no SO-Duck has been built.
"""
import argparse
from collections import Counter
from dataclasses import replace
from functools import partial
from multiprocessing import Pool
from pathlib import Path
import sys

import numpy as np

import sim
import trials
from alike import HELD, one
from soduck import arm as armlib, config, policy as policylib, stage_robot
from together import so_duck

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "stand"))
from stand import legs_for, tilted  # noqa: E402

ANKLES, HIPS = ([config.STUDY_LEGS.index(f"{side}_{joint}") for side in ("left", "right")] for joint in ("ankle", "hip_roll"))
ROBOTS = {"sound": sim.Robot(accel_bias=0.0), "every other fault": trials.WORST["all together 1"]}
HORN, LEAN, MM, BOARD, READ = 7.2, 2.0, 2.0, 2.0, 0.3


def duck(n):
    """By how much the ten joints read too far (deg) after stage 3: as it was, and with both ankles and both hips levelled. sim.py counts a joint's own error the other way round."""
    rng, arm, hub, twins = np.random.default_rng(n), armlib.load_arm(), stage_robot.hub_legs(), stage_robot.TWINS
    horn = rng.uniform(-HORN, HORN, 10)
    roll, pitch, yaw = rng.uniform(-LEAN, LEAN, 3)
    place = np.degrees(legs_for(arm, hub, tilted(roll, pitch, *rng.uniform(-MM, MM, 3), yaw)) - hub)
    read = lambda: place + horn + rng.uniform(-READ, READ, 10)          # noqa: E731
    off = read()
    alike = (off[:5] + twins * off[5:]) / 2
    common = stage_robot.TRUNK_SHARE * alike
    left = horn - (off - np.concatenate([common, twins * common]))
    off = place + left + rng.uniform(-READ, READ, 10)
    board = rng.uniform(-BOARD, BOARD, 2)
    v = tilted(roll + board[0], pitch + board[1])[:3, :3].T @ (0.0, 0.0, 9.81)
    ankles, hips = stage_robot.alike_of(off, v)
    out = []
    for step in (False, True):
        by = np.zeros(10)
        by[ANKLES], by[HIPS] = (ankles, hips) if step else (0.0, 0.0)
        twist = stage_robot.twist_of(off - by) / 2
        by[ANKLES] += twist, -twist
        out.append(left - by)
    return out


def soles(left):
    """How far both soles stand off alike, deg, on zeros that are off by this."""
    return float(np.mean(armlib.soles_off(armlib.load_arm(), stage_robot.hub_legs() + np.radians(left), (0.0, 0.0, 1.0))))


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("playground", type=Path)
    p.add_argument("policy", type=Path)
    p.add_argument("--ducks", type=int, default=20)
    p.add_argument("--furthest", action="store_true", help="not the first Ducks, but those of the 400 whose soles both read furthest nose down without the step: the way that costs balance")
    p.add_argument("--seeds", type=int, default=1)
    p.add_argument("--jobs", type=int, default=4)
    args = p.parse_args()
    with Pool(args.jobs) as pool:
        many = pool.map(duck, range(400))
    walk = sorted(range(400), key=lambda n: soles(many[n][0]))[:args.ducks] if args.furthest else range(args.ducks)
    print("What stage 3 leaves in the zeros of made-up Ducks, and how they walk with it: friction that grows with the load, 0.5 deg of play, eight seconds and the stop, at the full stick "
          f"as the program holds it. Policy {policylib.digest(args.policy)[:8]}. Simulation only.\n")
    print("The Ducks that walk: " + (f"the {args.ducks} of 400 whose soles both read furthest nose down without the last step" if args.furthest else f"the first {args.ducks}") + ".\n")
    print("| Stage 3 | Both soles off alike, the middle of 400 Ducks | 19 in 20 within | Falls, sound but for the zeros | With every other fault at once | Ducks that fell | Where |\n| --- | ---: | ---: | ---: | ---: | ---: | --- |")
    trials.set_limits(*HELD)
    spec, gait = (args.playground, str(args.policy.resolve()), None), trials.cleared_gait(args.policy)
    for k, what in enumerate(("sets the zeros and takes out the soles' twist", "takes out what both soles read alike as well")):
        off = np.abs([soles(d[k]) for d in many])
        jobs = [((c, n, name), dict(spec=spec, robot=replace(robot, leg_offset_deg=tuple(zip(config.STUDY_LEGS, map(float, -many[n][k]))), seed=seed), arm=trials.CARRY, command=v, gait=gait,
                              duck=partial(so_duck, 0.5), stand_s=trials.begun_at(seed), walk_s=8, watch_s=4))
                for seed in range(1, args.seeds + 1) for n in walk for name, robot in ROBOTS.items() for c, v in (trials.COMMANDS | trials.MIXED).items()]
        with Pool(args.jobs) as pool:
            out = list(pool.imap_unordered(one, jobs, chunksize=4))
        where = Counter(c for (c, _, _), fell in out if fell).most_common()
        falls = " | ".join(f"{sum(f for (_, _, r), f in out if r == name)} in {len(out) // len(ROBOTS)}" for name in ROBOTS)
        print(f"| {what} | {np.median(off):.1f} deg | {np.percentile(off, 95):.1f} deg | {falls} | {len({n for (_, n, _), f in out if f})} in {args.ducks} | "
              f"{', '.join(f'{c} {n}' for c, n in where) or 'nowhere'} |", flush=True)


if __name__ == "__main__":
    main()
