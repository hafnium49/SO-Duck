"""The walks at full stick over and over, for falls too rare for trials.py. Simulation only: no SO-Duck has been built.

    python spikes/walking/many.py <Open_Duck_Playground at b9be205> <policy.onnx> --limits 0.15,0.15,0.8 --gaits 1.0,1.1,1.2

trials.py gives each of its fourteen robots each of the twenty commands once. The four robots with every fault at once fall about once in a thousand such
walks, which it mostly does not see. Here those four walk all twenty commands --seeds times, each time with other noise and begun at another moment of the
stride: eight seconds and the stop. The gait is how fast the steps come, times upstream's, standing included.
"""

import argparse
from collections import Counter
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

import trials
from soduck import policy as policylib

MOMENTS = 27                                   # cycles of 0.02 s in a stride, upstream's 0.54 s


def jobs(spec, seeds, gait):
    for seed in seeds:
        for name, robot in trials.WORST.items():
            for kind, c in (trials.COMMANDS | trials.MIXED).items():
                yield (kind, name), dict(spec=spec, robot=replace(robot, seed=seed), arm=trials.CARRY, command=c, gait=gait,
                                         stand_s=trials.STAND_S + trials.DT * (7 * seed % MOMENTS), walk_s=8, watch_s=4)


def one(job):
    return job[0], trials.trial(job[1])["fell"]


def upper(falls, walks):
    """The largest rate that would still show so few falls in one of forty such counts (Clopper and Pearson)."""
    from scipy.stats import beta
    return 1.0 if falls == walks else float(beta.ppf(0.975, falls + 1, walks - falls))


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("playground", type=Path)
    p.add_argument("policy", type=Path)
    p.add_argument("--limits", default="0.15,0.15,0.8", help="the full stick (m/s, m/s, rad/s)")
    p.add_argument("--gaits", help="separated by commas (default: the one that the policy's clearance names)")
    p.add_argument("--seeds", type=int, default=30)
    p.add_argument("--jobs", type=int, default=4)
    args = p.parse_args()
    limits = tuple(float(v) for v in args.limits.split(","))
    trials.set_limits(*limits)
    spec = (args.playground, str(args.policy.resolve()), None)
    print(f"Walks at full stick, {limits[0]} m/s ahead and back, {limits[1]} m/s sideways, {limits[2]} rad/s, of the four robots with every fault at once: "
          f"eight seconds and the stop. Policy {policylib.digest(args.policy)[:8]}. Simulation only.\n")
    print("| Steps, times upstream's rate | Falls | At most, 95 % sure, of 1,000 | Which commands | Which robots |\n| ---: | ---: | ---: | --- | --- |")
    with Pool(args.jobs) as pool:
        for gait in ([float(v) for v in args.gaits.split(",")] if args.gaits else [trials.cleared_gait(args.policy)]):
            out = list(pool.imap_unordered(one, list(jobs(spec, range(1, args.seeds + 1), gait)), chunksize=4))
            fell = [key for key, bad in out if bad]
            tell = [", ".join(f"{k} {n}" for k, n in sorted(Counter(key[i] for key in fell).items())) or "none" for i in (0, 1)]
            print(f"| {gait} | {len(fell)} in {len(out):,} | {1000 * upper(len(fell), len(out)):.1f} | {tell[0]} | {tell[1]} |", flush=True)


if __name__ == "__main__":
    main()
