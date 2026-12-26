"""What walking asks of the ten leg servos: current and heat, for the SO-Duck on its own policy beside the stock Duck on upstream's. Simulation only.

    python spikes/walking/leg_load.py <Open_Duck_Playground at b9be205> <BEST_WALK_ONNX_2.onnx> <the SO-Duck's policy.onnx> [--jobs N]

spikes/electrical/walk_current.py drove both robots with upstream's policy, on the trunk of 2026-12-11. This is the policy that the SO-Duck will walk
with, on the parts as they will be printed, and it keeps the ten servos apart. The commands are those that the program holds the SO-Duck to, at full
stick, 20 s each; both Ducks get the same.

- Motor current: the servo's torque less the damping that stands for its back-EMF, over kt of Rhoban's BAM identification (walk_current.py says more).
- Heat: that current squared times the winding's resistance, averaged over the walk. It is what warms a servo, so the ratio of the two Ducks says how
  much warmer the SO-Duck's legs run than those of a robot that has walked, whatever a case's cooling is.
- Supply current: duty times current, counted only while positive.
"""

import argparse
from multiprocessing import Pool
from pathlib import Path

import mujoco
import numpy as np

import sim
import stock
import trials
from soduck import policy as policylib

KT, OHM, VOLT = 1.2753202369175398, 2.753421214375944, 7.4        # as in walk_current.py
KT_SPEC = 8 * 0.0980665
WALK_S = 20.0
LEGS = [sim.JOINTS[k] for k in sim.LEG]
BOTH_WALK = ("forward", "backward", "turn left", "turn right")
SIDES = [n.split("_", 1)[1] for n in LEGS[:5]]


def loads(force, speed, damping):
    """(motor current A, supply current A) of servos that push with this force at this speed, N m and rad/s."""
    current = (force - damping * speed) / KT
    duty = np.clip(force * OHM / (KT * VOLT), -1, 1)
    return np.abs(current), np.maximum(duty * current, 0)


def summed(amps):
    """(mean, 99th percentile, largest) of the ten servos' currents together."""
    total = amps.sum(axis=1)
    return total.mean(), np.percentile(total, 99), total.max()


def one(job):
    name, kind, trial = job
    made = []
    make = trial.pop("make")

    def duck(*args):
        r, w = make(*args)
        r.force, r.speed = [], []

        def advance():
            for _ in range(sim.DECIMATION):
                mujoco.mj_step(r.m, r.d)
                r.force.append(r.d.actuator_force[r.leg_act].copy())
                r.speed.append(r.d.qvel[r.leg_v].copy())
            r.imus.append(r._imu())
            r.joints.append(r._joints())
        r.advance = advance
        made.append(r)
        return r, w
    result = trials.trial(trial | dict(duck=duck))
    fell, moved = result["fell"], result.get("moved_m", (0, 0))
    r = made[0]
    first = round(trials.STAND_S / sim.SIM_DT)
    motor, supply = loads(np.array(r.force[first:]), np.array(r.speed[first:]), r.m.dof_damping[r.leg_v])
    cap = np.abs(np.array(r.force[first:])) >= r.m.actuator_forcerange[r.leg_act, 1] - 1e-6
    return name, kind, dict(fell=fell, moved=float(np.hypot(*moved[:2])), heat=(motor**2 * OHM).mean(axis=0), motor=motor.sum(axis=1).mean(), supply=summed(supply),
                            spec=summed(motor * KT / KT_SPEC), cap=cap.mean(axis=0), mass=r.mass)


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("playground")
    p.add_argument("official")
    p.add_argument("policy")
    p.add_argument("--jobs", type=int, default=4)
    args = p.parse_args()
    if policylib.digest(args.official) != stock.OFFICIAL:
        p.error(f"{args.official} is not upstream's BEST_WALK_ONNX_2.onnx at b23317a")
    trials.set_limits(*stock.HELD)
    robots = [("stock Duck", stock.stock_duck, args.official, sim.Robot()), ("SO-Duck", trials.so_duck, args.policy, sim.Robot())]
    robots += [(f"SO-Duck, {k}", trials.so_duck, args.policy, r) for k, r in trials.WORST.items()]
    commands = {"standing": (0, 0, 0)} | trials.COMMANDS
    todo = [(name, kind, dict(make=make, spec=(args.playground, policy, None), robot=robot, arm=trials.CARRY, command=c, walk_s=WALK_S, watch_s=0.02))
            for name, make, policy, robot in robots for kind, c in commands.items()]
    with Pool(args.jobs) as pool:
        done = pool.map(one, todo, chunksize=1)
    table = {}
    for name, kind, r in done:
        table.setdefault(name, {})[kind] = r
    print(f"The ten leg servos, {WALK_S:.0f} s of each command at full stick, {VOLT} V, MuJoCo {mujoco.__version__}. Simulation only.\n")
    print("| Robot | Command | Moved m | Motor current A | Supply current A, mean / 99th percentile / largest | By the specification's Kt A, the same three | Heat of all ten W | Hottest servo W | Largest share of the time at its torque limit |")
    print("| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | --- |")
    for name, its in table.items():
        for kind, r in its.items():
            hot, most = int(np.argmax(r["heat"])), int(np.argmax(r["cap"]))
            print(f"| {name}{', FELL' if r['fell'] else ''} | {kind} | {r['moved']:.2f} | {r['motor']:.1f} | {' / '.join(f'{a:.1f}' for a in r['supply'])} | {' / '.join(f'{a:.1f}' for a in r['spec'])} | {r['heat'].sum():.1f} "
                  f"| {r['heat'][hot]:.2f}, {LEGS[hot]} | {100 * r['cap'][most]:.1f} %, {LEGS[most]} |")
    print("\nHeat of each joint's servo in W, the mean of four walks, the hotter side of the two. Sideways is left out: at 0.15 m/s the stock Duck stands still.\n")
    print("| Robot | " + " | ".join(SIDES) + " |")
    print("| --- |" + " ---: |" * len(SIDES))
    for name, its in table.items():
        heat = np.mean([r["heat"] for kind, r in its.items() if kind in BOTH_WALK], axis=0).reshape(2, 5).max(axis=0)
        print(f"| {name} | " + " | ".join(f"{h:.2f}" for h in heat) + " |")


if __name__ == "__main__":
    main()
