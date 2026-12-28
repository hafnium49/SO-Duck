"""Floors that slope: how often the robot falls on them, what the program reads of them, and what its limit keeps from walking.

Usage: python spikes/walking/floor.py PLAYGROUND POLICY.onnx [--jobs N] > spikes/walking/floor.txt

The nominal robot and the four with every fault at once (trials.py), all with the arm's softer hold, each command at the full stick
the program allows, on floors that fall away ahead of the robot, to its left, behind it and to its right. The reading is the
program's own (soduck.arm.floor_off): the legs and gravity, over the last half second of the stand before the walk.
"""
import argparse
import math
from functools import partial
from multiprocessing import Pool
from pathlib import Path

import trials
from stock import ROUND, disturbed
from trials import SOFT_ARM, Robot

from soduck.modes import FLOOR_DEG, FLOOR_TOLD_DEG

SLOPES = (0, 1, 2, 3, 4, 6)


def one(job):
    return job[0], trials.trial(job[1])


def jobs(spec, limits):
    trials.set_limits(*limits)
    robots = {"nominal": Robot(accel_bias=0.0, arm_kp=SOFT_ARM)} | trials.WORST
    for deg in SLOPES:
        for toward in ROUND if deg else (0,):
            for robot in robots.values():
                for command in trials.COMMANDS.values():
                    yield deg, dict(spec=spec, arm=trials.CARRY, robot=robot, command=command, walk_s=8, watch_s=4, soles=True,
                                    duck=partial(disturbed, trials.so_duck, ("slope", deg, toward)))


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("playground", type=Path)
    p.add_argument("policy", type=Path)
    p.add_argument("--limits", default="0.15,0.15,0.8", help="the full stick (m/s, m/s, rad/s)")
    p.add_argument("--jobs", type=int, default=4)
    args = p.parse_args()
    spec = (args.playground, args.policy, args.policy.with_name(args.policy.stem + ".contract.json"))
    rows = {deg: [] for deg in SLOPES}
    with Pool(args.jobs) as pool:
        for deg, row in pool.imap(one, jobs(spec, [float(v) for v in args.limits.split(",")]), chunksize=4):
            rows[deg].append(row)
    print(f"The program says so from {FLOOR_TOLD_DEG:g} deg on, and walks nowhere beyond {FLOOR_DEG:g} deg.")
    for deg, some in rows.items():
        stood = [r for r in some if "floor_deg" in r]
        read = [math.hypot(*r["floor_deg"]) for r in stood]
        let = [r for r, v in zip(stood, read) if v <= FLOOR_DEG]
        print(f"{deg} deg: {sum(r['fell'] for r in some):3d} of {len(some)} fall, {len(some) - len(stood)} of them before the first step; it reads {min(read):.1f} to {max(read):.1f} deg; "
              f"it walks on {len(let)}, and {sum(r['fell'] for r in let)} of those fall")


if __name__ == "__main__":
    main()
