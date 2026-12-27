"""The leg zeros that stage 3 can leave: off by the same angle in both legs, where no comparison of the two shows it.

    python spikes/walking/alike.py <Open_Duck_Playground at b9be205> <the SO-Duck's policy.onnx> [--seeds N] [--jobs N]

Stage 3 holds each leg against the other, and sets zeros from the stand. What is left is alike in both legs. Counted on made-up Ducks it is up to
2.5 deg in the joint furthest off in the middle case and 4 in 19 of 20. Each joint is off alone here, and the hip and the knee, or the knee and
the ankle, against each other, which leaves the soles flat, so that the program's look at the soles does not see it either.
The commands are the twenty of trials.py as the program holds them, each for eight seconds with its stop.
"""
import argparse
from collections import Counter
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

import trials
from sim import Robot
from soduck import policy as policylib

HELD = 0.12, 0.15, 0.8                           # m/s, m/s, rad/s: what the program holds the full sticks to
MIRROR = {"hip_pitch": -1, "knee": 1, "ankle": 1}      # the right hip pitch turns the other way
OFF = {"hip pitch": {"hip_pitch": 1}, "knee": {"knee": 1}, "ankle": {"ankle": 1},
       "hip pitch, and the knee against it": {"hip_pitch": 1, "knee": -1}, "knee, and the ankle against it": {"knee": 1, "ankle": -1}}
SIZES = 2.5, 4.0


def alike(robot, joints, deg):
    offset = dict(robot.leg_offset_deg)
    for joint, sign in joints.items():
        for side, mirror in (("left", 1), ("right", MIRROR[joint])):
            name = f"{side}_{joint}"
            offset[name] = offset.get(name, 0.0) + mirror * sign * deg
    return replace(robot, leg_offset_deg=tuple(offset.items()))


def one(job):
    r = trials.trial(job[1])
    return job[0], r["fell"]


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("playground", type=Path)
    p.add_argument("policy", type=Path)
    p.add_argument("--seeds", type=int, default=2)
    p.add_argument("--jobs", type=int, default=4)
    args = p.parse_args()
    trials.set_limits(*HELD)
    spec, gait = (args.playground, str(args.policy.resolve()), None), trials.cleared_gait(args.policy)
    print(f"Walks with leg zeros off alike in both legs, eight seconds and the stop, at the full stick. Policy {policylib.digest(args.policy)[:8]}. Simulation only.\n")
    print("| Off in both legs | By | Nominal robot, falls | Every fault at once, falls | Where |\n| --- | ---: | ---: | ---: | --- |")
    for what, joints in OFF.items():
        for deg in [s * d for d in SIZES for s in (1, -1)]:
            jobs = [((c, name), dict(spec=spec, robot=replace(alike(robot, joints, deg), seed=seed), arm=trials.CARRY, command=v, gait=gait,
                                     stand_s=trials.begun_at(seed), walk_s=8, watch_s=4))
                    for seed in range(1, args.seeds + 1) for name, robot in ({"nominal": Robot()} | trials.WORST).items() for c, v in (trials.COMMANDS | trials.MIXED).items()]
            with Pool(args.jobs) as pool:
                out = list(pool.imap_unordered(one, jobs, chunksize=4))
            cells = [f"{sum(fell for (_, n), fell in out if (n == 'nominal') is sound)} in {sum((n == 'nominal') is sound for (_, n), _ in out)}" for sound in (True, False)]
            where = Counter(c for (c, _), fell in out if fell).most_common()
            print(f"| {what} | {deg:+g} deg | {' | '.join(cells)} | {', '.join(f'{c} {n}' for c, n in where) or 'nowhere'} |", flush=True)


if __name__ == "__main__":
    main()
