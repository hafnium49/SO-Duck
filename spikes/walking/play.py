"""Walks with servos whose gears have play. Simulation only: no SO-Duck has been built.

    python spikes/walking/play.py <Open_Duck_Playground at b9be205> <BEST_WALK_ONNX_2.onnx> <the SO-Duck's policy.onnx> [--seeds N] [--jobs N] [--sticks 0.8] [--along 0.12]

In sim.py a servo's motor turns its joint without play. A real STS3215 has some between its motor and its output, and its encoder sits on the output. So each
joint of legs and arm gets a second hinge behind the servo's own, free over the play and stiff at its ends. The servo's loop and the program both read the two
together. The friction and the motor's inertia stay on the motor's side. The stock Duck gets the same.

The commands are the twenty of trials.py, each for eight seconds with its stop, begun at another moment of the stride with each seed.
"""
import argparse
import math
import xml.etree.ElementTree as ET
from collections import Counter
from dataclasses import asdict, dataclass, replace
from functools import partial
from multiprocessing import Pool
from pathlib import Path

import mujoco
import numpy as np

import sim
import stock
import trials
from soduck import controller, policy as policylib

STILL_DEG = math.degrees(controller.STILL_RANGE)
PLAYS = (0.5, 1.0, 2.0)                # degrees from end to end: the seller's largest; upstream's model of the Duck; twice that, for worn gears


def with_play(make, names, deg):
    """The model that make() compiles, with a hinge of that play behind each named joint."""
    compiled = mujoco.MjModel.from_xml_string
    half = math.radians(deg) / 2

    def compile_with(xml, files):
        files, found = dict(files), set()
        for file, data in files.items():
            if not file.endswith(".xml") or not any(f'"{n}"'.encode() in data for n in names):
                continue
            root = ET.fromstring(data)
            for body in root.iter("body"):
                for joint in [j for j in body.findall("joint") if j.get("name") in names]:
                    found.add(joint.get("name"))
                    body.insert(list(body).index(joint) + 1, ET.Element(
                        "joint", name=f"{joint.get('name')}_play", type="hinge", pos=joint.get("pos", "0 0 0"), axis=joint.get("axis", "0 0 1"),
                        limited="true", range=f"{-half!r} {half!r}", damping="0.01", armature="0.002", frictionloss="0", stiffness="0",
                        solreflimit=f"{2 * sim.SIM_DT!r} 1"))
            files[file] = ET.tostring(root)
        assert found == set(names), set(names) - found
        return compiled(xml, files)
    mujoco.MjModel.from_xml_string = staticmethod(compile_with)
    try:
        return make()
    finally:
        mujoco.MjModel.from_xml_string = compiled


def loose(cls, names):
    """A Sim of cls with play in the named joints, ten legs first."""
    class Loose(cls):
        def play(self, legs, table="qposadr"):
            return np.array([getattr(self.m, f"jnt_{table}")[self.m.joint(f"{n}_play").id] for n in (names[:10] if legs else names[10:])], int)

        def _joints(self):                                       # an encoder on the output reads the servo's joint and the play together
            d, (angles, speeds, arm) = self.d, super()._joints()
            behind = self.play(False)
            arm[:len(behind)] += d.qpos[behind]
            return angles + d.qpos[self.play(True)], speeds + d.qvel[self.play(True, "dofadr")], arm

        def true_legs(self):
            return super().true_legs() + self.d.qpos[self.play(True)]

        def true_arm(self):
            out, behind = super().true_arm(), self.play(False)
            out[:len(behind)] += self.d.qpos[behind]
            return out

        def advance(self):
            m, d = self.m, self.d
            legs, arm = d.ctrl[self.leg_act].copy(), d.ctrl[self.arm_act].copy()
            lp, ap = self.play(True), self.play(False)
            for _ in range(sim.DECIMATION):
                d.ctrl[self.leg_act] = legs - d.qpos[lp]          # the servo's own loop holds the output's angle to its goal
                d.ctrl[self.arm_act[:len(ap)]] = arm[:len(ap)] - d.qpos[ap]
                mujoco.mj_step(m, d)
            d.ctrl[self.leg_act], d.ctrl[self.arm_act] = legs, arm
            self.imus.append(self._imu())
            self.joints.append(self._joints())
    return Loose


@dataclass(frozen=True)
class Loosened(sim.Robot):
    """A robot whose servos have play: reach.py and program.py with --play."""
    play_deg: float = 0.0


def loosened(robot, deg):
    return Loosened(**asdict(robot) | dict(play_deg=deg)) if deg else robot


def make_sim(playground, robot, arm, jaw):
    deg = getattr(robot, "play_deg", 0.0)
    return with_play(lambda: SoDuck(playground, robot, arm, jaw), LEGS + list(sim.ARM[:6]), deg) if deg else sim.Sim(playground, robot, arm, jaw)


LEGS = [sim.JOINTS[k] for k in sim.LEG]
SoDuck = loose(sim.Sim, LEGS + list(sim.ARM[:6]))
StockDuck = loose(stock.StockSim, LEGS)


def so_duck(deg, spec, robot, posture, jaw, session, contract, guard):
    r = with_play(lambda: SoDuck(spec[0], robot, posture, jaw), LEGS + list(sim.ARM[:6]), deg)
    return r, sim.Walker(session, contract, guard)


def stock_duck(deg, spec, robot, posture, jaw, session, contract, guard):
    r = with_play(lambda: StockDuck(spec[0], robot), LEGS, deg)
    return r, stock.StockWalker(r, session, contract)


def one(job):
    r = trials.trial(job[1])
    return job[0], r["fell"], None if r["fell"] else math.degrees(r["leg_sway"])


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("playground", type=Path)
    p.add_argument("official", type=Path)
    p.add_argument("policy", type=Path)
    p.add_argument("--sticks", type=float, default=1.0, help="how far the sticks are over, of their full way")
    p.add_argument("--along", type=float, default=0.15, help="m/s: what the SO-Duck's stick asks for at the most, ahead and back; the program holds it to 0.12")
    p.add_argument("--seeds", type=int, default=8)
    p.add_argument("--jobs", type=int, default=4)
    args = p.parse_args()
    if policylib.digest(args.official) != stock.OFFICIAL:
        raise SystemExit("not upstream's BEST_WALK_ONNX_2.onnx")
    print(f"Walks at {args.sticks:g} of the full stick with play between each servo's motor and its output, eight seconds and the stop. Policy {policylib.digest(args.policy)[:8]}. Simulation only.\n")
    print("| Play from end to end | SO-Duck, nominal | SO-Duck, every fault at once | Stock Duck, nominal | Where the SO-Duck fell | Of the SO-Duck's that stood, still moving a leg joint by more than 2.9 deg three to four seconds after the stop |\n"
          "| --- | ---: | ---: | ---: | --- | ---: |")
    for deg in PLAYS:
        cells, where, moving, stood = [], Counter(), 0, 0
        for duck, robots in (("so", {"nominal": sim.Robot()}), ("so", trials.WORST), ("stock", {"nominal": sim.Robot()})):
            so = duck == "so"
            x, y, yaw = (args.sticks * v for v in (stock.HELD if so else stock.FULL))
            trials.set_limits(min(x, args.along) if so else x, y, yaw)
            policy = args.policy if so else args.official
            spec, gait = (args.playground, str(policy.resolve()), None), trials.cleared_gait(policy)
            jobs = [((c, name), dict(spec=spec, robot=replace(robot, seed=seed), arm=trials.CARRY, command=v, gait=gait, duck=partial(so_duck if so else stock_duck, deg),
                                     stand_s=trials.begun_at(seed), walk_s=8, watch_s=4))
                    for seed in range(1, args.seeds + 1) for name, robot in robots.items() for c, v in (trials.COMMANDS | trials.MIXED).items()]
            with Pool(args.jobs) as pool:
                out = list(pool.imap_unordered(one, jobs, chunksize=4))
            cells.append(f"{sum(bad for _, bad, _ in out)} in {len(out)}")
            if so:
                where.update(c for (c, _), bad, _ in out if bad)
                moving, stood = moving + sum(s is not None and s > STILL_DEG for _, _, s in out), stood + sum(s is not None for _, _, s in out)
        print(f"| {deg:g} deg | {' | '.join(cells)} | {', '.join(f'{c} {n}' for c, n in where.most_common()) or 'nowhere'} | {moving} in {stood} |", flush=True)


if __name__ == "__main__":
    main()
