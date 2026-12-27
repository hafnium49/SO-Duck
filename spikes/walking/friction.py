"""Walks with servos whose friction grows with their load. Simulation only: no SO-Duck has been built.

    python spikes/walking/friction.py <Open_Duck_Playground at b9be205> <BEST_WALK_ONNX_2.onnx> <the SO-Duck's policy.onnx> [--seeds N] [--jobs N] [--sticks 0.8] [--along 0.12]

In sim.py a servo's friction is one figure at every load: 0.068 N m in a leg, 0.083 in the arm. A real servo's gears are pressed together harder by a
load. Rhoban's identification of the STS3215 (BAM, model m6, the figures of spikes/accuracy/budget.py) has 0.29 N m more for each N m of load, and 0.14
more again while the joint hardly moves. How fast that last part goes away is not among those figures, so three speeds are tried, and
the worst there is: that it never does. The load is the servo's own torque of the step before. The stock Duck gets the same, as a check on the figures:
real ones walk.

The commands are the twenty of trials.py, each for eight seconds with its stop, begun at another moment of the stride with each seed. The SO-Duck walks at
the full sticks and the steps that its program has, the stock Duck at the gamepad's own.
"""
import argparse
from collections import Counter
from dataclasses import replace
from functools import partial
from multiprocessing import Pool
from pathlib import Path

import mujoco
import numpy as np

import sim
import stock
import trials
from soduck import policy as policylib

# N m for each N m of load: the motor's and the outside's share of m6 together (M6_FRICTION there, which needs CadQuery to import)
LOAD = 0.044912012282132555 + 0.24355483356616028
AT_REST = 0.00012448975632695385 + 0.1422905635963302
SQUARE = 0.007594943296670792 + 0.00340408727365082
NEVER = float("inf")
KINDS = {"the same at every load, as elsewhere here": None,
         "BAM's, the part at rest gone by 0.02 rad/s": 0.02, "BAM's, gone by 0.1 rad/s": 0.1, "BAM's, gone by 0.3 rad/s": 0.3,
         "BAM's at rest, at every speed": NEVER}


def loaded(cls):
    """A Sim of cls whose servos' friction grows with their load. `gone` is the speed (rad/s) at which the part at rest is down to a third."""
    class Loaded(cls):
        gone = None

        def advance(self):
            m, d = self.m, self.d
            acts, dofs = np.r_[self.leg_act, self.arm_act], np.r_[self.leg_v, self.arm_v]
            alone = m.dof_frictionloss[dofs].copy()
            for _ in range(sim.DECIMATION):
                load = np.abs(d.actuator_force[acts])
                m.dof_frictionloss[dofs] = alone + (LOAD + AT_REST * np.exp(-np.abs(d.qvel[dofs]) / self.gone)) * load + SQUARE * load ** 2
                mujoco.mj_step(m, d)
            m.dof_frictionloss[dofs] = alone
            self.imus.append(self._imu())
            self.joints.append(self._joints())
    return Loaded


SoDuck, StockDuck = loaded(sim.Sim), loaded(stock.StockSim)


def so_duck(gone, spec, robot, posture, jaw, session, contract, guard):
    r = SoDuck(spec[0], robot, posture, jaw)
    r.gone = gone
    return r, sim.Walker(session, contract, guard)


def stock_duck(gone, spec, robot, posture, jaw, session, contract, guard):
    r = StockDuck(spec[0], robot)
    r.gone = gone
    return r, stock.StockWalker(r, session, contract)


def one(job):
    return job[0], trials.trial(job[1])["fell"]


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("playground", type=Path)
    p.add_argument("official", type=Path)
    p.add_argument("policy", type=Path)
    p.add_argument("--sticks", type=float, default=1.0, help="how far the sticks are over, of their full way; under 1 only the hardest friction is walked")
    p.add_argument("--along", type=float, default=0.15, help="m/s: what the SO-Duck's stick asks for at the most, ahead and back; the program holds it to 0.12")
    p.add_argument("--seeds", type=int, default=8)
    p.add_argument("--jobs", type=int, default=4)
    args = p.parse_args()
    if policylib.digest(args.official) != stock.OFFICIAL:
        raise SystemExit("not upstream's BEST_WALK_ONNX_2.onnx")
    print(f"Walks at {args.sticks:g} of the full stick with servo friction that grows with the load, eight seconds and the stop. Policy {policylib.digest(args.policy)[:8]}. "
          "Simulation only.\nFriction of a servo under 1 N m: "
          f"{0.068 + LOAD + SQUARE:.2f} N m moving, {0.068 + LOAD + AT_REST + SQUARE:.2f} at rest; elsewhere here 0.07.\n")
    print("| A servo's friction | SO-Duck, nominal | SO-Duck, every fault at once | Stock Duck, nominal | Where the SO-Duck fell |\n"
          "| --- | ---: | ---: | ---: | --- |")
    for kind, gone in KINDS.items() if args.sticks == 1 and args.along == 0.15 else [list(KINDS.items())[-1]]:
        cells, where = [], Counter()
        for duck, robots in (("so", {"nominal": sim.Robot()}), ("so", trials.WORST), ("stock", {"nominal": sim.Robot()})):
            so = duck == "so"
            x, y, yaw = (args.sticks * v for v in (stock.HELD if so else stock.FULL))
            trials.set_limits(min(x, args.along) if so else x, y, yaw)
            make = trials.so_duck if so and gone is None else stock.stock_duck if gone is None else partial(so_duck if so else stock_duck, gone)
            policy = args.policy if so else args.official
            spec, gait = (args.playground, str(policy.resolve()), None), trials.cleared_gait(policy)
            jobs = [((c, name), dict(spec=spec, robot=replace(robot, seed=seed), arm=trials.CARRY, command=v, gait=gait, duck=make,
                                     stand_s=trials.begun_at(seed), walk_s=8, watch_s=4))
                    for seed in range(1, args.seeds + 1) for name, robot in robots.items() for c, v in (trials.COMMANDS | trials.MIXED).items()]
            with Pool(args.jobs) as pool:
                out = list(pool.imap_unordered(one, jobs, chunksize=4))
            cells.append(f"{sum(bad for _, bad in out)} in {len(out)}")
            if so:
                where.update(c for (c, _), bad in out if bad)
        print(f"| {kind} | {' | '.join(cells)} | {', '.join(f'{c} {n}' for c, n in where.most_common()) or 'nowhere'} |", flush=True)


if __name__ == "__main__":
    main()
