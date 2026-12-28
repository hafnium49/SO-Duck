"""Everything that the other trials change one at a time, at once: friction that grows with the load, play in every gear, and leg zeros off alike in both legs.

    python spikes/walking/together.py <Open_Duck_Playground at b9be205> <the SO-Duck's policy.onnx> [--seeds N] [--jobs N]

A real robot has all three. The friction is BAM's for the STS3215 with the part at rest gone by 0.1 rad/s (friction.py), the play is what one laboratory
measured on a new servo and what upstream's model has, 1 deg (play.py), or the seller's 0.5, and the zeros are 2.5 deg off, the middle case (alike.py).
The commands are the twenty of trials.py as the program holds them, each for eight seconds with its stop. Simulation only: no SO-Duck has been built.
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
import trials
from alike import HELD, OFF, alike, one
from friction import AT_REST, LOAD, SQUARE
from play import LEGS, SoDuck, with_play
from soduck import policy as policylib

GONE = 0.1                            # rad/s
ZERO_DEG = 2.5


class Together(SoDuck):
    """play.py's robot with friction.py's servos."""
    def advance(self):
        m, d = self.m, self.d
        legs, arm = d.ctrl[self.leg_act].copy(), d.ctrl[self.arm_act].copy()
        lp, ap = self.play(True), self.play(False)
        acts, dofs = np.r_[self.leg_act, self.arm_act], np.r_[self.leg_v, self.arm_v]
        alone = m.dof_frictionloss[dofs].copy()
        for _ in range(sim.DECIMATION):
            d.ctrl[self.leg_act] = legs - d.qpos[lp]
            d.ctrl[self.arm_act[:len(ap)]] = arm[:len(ap)] - d.qpos[ap]
            load = np.abs(d.actuator_force[acts])
            m.dof_frictionloss[dofs] = alone + (LOAD + AT_REST * np.exp(-np.abs(d.qvel[dofs]) / GONE)) * load + SQUARE * load ** 2
            mujoco.mj_step(m, d)
        m.dof_frictionloss[dofs] = alone
        d.ctrl[self.leg_act], d.ctrl[self.arm_act] = legs, arm
        self.imus.append(self._imu())
        self.joints.append(self._joints())


def so_duck(deg, spec, robot, posture, jaw, session, contract, guard):
    r = with_play(lambda: Together(spec[0], robot, posture, jaw), LEGS + list(sim.ARM[:6]), deg)
    return r, sim.Walker(session, contract, guard)


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("playground", type=Path)
    p.add_argument("policy", type=Path)
    p.add_argument("--seeds", type=int, default=4)
    p.add_argument("--jobs", type=int, default=4)
    args = p.parse_args()
    trials.set_limits(*HELD)
    spec, gait = (args.playground, str(args.policy.resolve()), None), trials.cleared_gait(args.policy)
    print("Walks with servo friction that grows with the load, play in every gear and leg zeros off alike in both legs, all at once; eight seconds and the stop, at the full stick "
          f"as the program holds it. Policy {policylib.digest(args.policy)[:8]}. Simulation only.\n")
    print("| Play from end to end | Off in both legs | Nominal robot, falls | Every fault at once, falls | Where |\n| ---: | --- | ---: | ---: | --- |")
    zeros = {"nothing": ({}, 0.0)} | {f"{what}, {s * ZERO_DEG:+g} deg": (joints, s * ZERO_DEG) for what, joints in OFF.items() for s in (1, -1)}
    for deg in (0.5, 1.0):
        for what, (joints, off) in zeros.items():
            jobs = [((c, name), dict(spec=spec, robot=replace(alike(robot, joints, off), seed=seed), arm=trials.CARRY, command=v, gait=gait, duck=partial(so_duck, deg),
                                     stand_s=trials.begun_at(seed), walk_s=8, watch_s=4))
                    for seed in range(1, args.seeds + 1) for name, robot in ({"nominal": sim.Robot()} | trials.WORST).items() for c, v in (trials.COMMANDS | trials.MIXED).items()]
            with Pool(args.jobs) as pool:
                out = list(pool.imap_unordered(one, jobs, chunksize=4))
            cells = [f"{sum(fell for (_, n), fell in out if (n == 'nominal') is sound)} in {sum((n == 'nominal') is sound for (_, n), _ in out)}" for sound in (True, False)]
            where = Counter(c for (c, _), fell in out if fell).most_common()
            print(f"| {deg:g} deg | {what} | {' | '.join(cells)} | {', '.join(f'{c} {n}' for c, n in where) or 'nowhere'} |", flush=True)


if __name__ == "__main__":
    main()
