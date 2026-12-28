"""Does the robot stay on its feet while it reaches? Every stored motion, played on legs that give way. Simulation only.

    python spikes/walking/reach.py <Open_Duck_Playground at b9be205> [--stance walking,study] [--only 17,61] [--robots "nominal;..."]
           [--untrimmed] [--play DEG] [--ducks N] [--jobs N] [--out FILE.json]

The support check of the search and of spikes/handoff is static, on rigid legs: 5 mm between the centre of mass and the edge
of the soles. The leg servos have a gain of 30 and nothing else, so they give way by degrees under the arm's weight, the trunk
leans after the arm, and that loads them more. Here each motion runs as the program plays it (robot/soduck): from the hub, at
the walking stance after the settle from where the policy stops, with the feet where that leaves them, the
jaw on its path, the arm's and the legs' goals from soduck.settle, 2 s at the end, and back. The model is sim.py's, without the
policy. A motion passes on a robot if the trunk never leans more than LEAN_DEG away from where the stored posture has it.

ROBOTS decide which motions the program offers: the nominal one, four that differ in one thing each, and four with every fault
at once, as trials.py has them, but where the ankles read off in opposite directions, by 0.5 degrees each. OFF: those last two
with 1 degree each, as trials.py has it. They are for the report: soles that stand 2 degrees twisted leave little to stand on. --untrimmed plays the legs' stored angles as goals, as the
program did until 2026-12-23. --out writes what fit_support.py reads to give the motions that fail more support.
"""

import argparse
import hashlib
import json
import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mujoco  # noqa: E402
import play as gears  # noqa: E402
import sim  # noqa: E402
from soduck import arm as armlib  # noqa: E402
from soduck import cli, config, library, modes, settle, watches  # noqa: E402
from soduck.motions import Motion  # noqa: E402
from trials import MOUNT, SOFT_ARM, WORST  # noqa: E402

LEAN_DEG = 10.0
SOFT = sim.Robot(accel_bias=0.0, arm_kp=SOFT_ARM)
ROBOTS = {"nominal": SOFT, "floor 0.5": replace(SOFT, friction=0.5), "arm 10 % heavier": replace(SOFT, mass_scale=(("arm", 1.1),)),
          "battery low": replace(SOFT, leg_voltage=0.9), "mount gives way": replace(SOFT, mount_flex=MOUNT)}
TWISTED = ("all together 3", "all together 4")
ROBOTS |= {name if name not in TWISTED else f"{name}, half the twist":
           robot if name not in TWISTED else replace(robot, leg_offset_deg=tuple((j, d / 2) for j, d in robot.leg_offset_deg))
           for name, robot in WORST.items()}
OFF = {name: WORST[name] for name in TWISTED}


class Tipped(Exception):
    pass


def play(job):
    playground, motions, stance, name, robot, trimmed, set_down, loose, leans = job
    stored = library.load(motions)[0][stance]
    motion = stored.library[name]
    s = gears.make_sim(playground, gears.loosened((ROBOTS | OFF)[robot], loose), stored.hub[10:], 0.0)
    data = json.loads(Path(motions).read_text(encoding="utf-8"))["sets"][stance]
    stand = np.array(not set_down and (data.get("policy_stand") or {}).get("legs") or stored.hub[:10])
    guard = armlib.load_arm()
    s.reset(stored.hub[10:], 0.0, legs=stand)
    m, d = s.m, s.d
    up = settle.up_in_trunk(guard, stand)                    # as the policy stands: leaning, and its feet a little off the hub's
    mujoco.mju_quatZ2Vec(d.qpos[3:7], up * [-1, -1, 1])
    floor = m.geom("floor").id
    d.qpos[2] -= min(mujoco.mj_geomDistance(m, d, floor, g, 1.0, None) for g in range(m.ngeom)
                     if m.geom_bodyid[g] in s.feet and m.geom_contype[g] | m.geom_conaffinity[g])
    mujoco.mj_forward(m, d)
    s.settle_readings()
    keeper, legs, upright, tilt = settle.Settle.predicted(guard, cli.saturation_data()), settle.Legs(guard), settle.Upright(guard), watches.FallWatch()
    seen = dict(lean_deg=0.0, trim_deg=0.0)

    def send(t, seconds=0.0, pose=None, held=False, judged=True):
        q, jaw = motion.at(t) if pose is None else pose, 0.0 if motion.jaw_path is None else motion.jaw_at(t)
        up = settle.up_in_trunk(guard, q[:10])
        for _ in range(max(1, round(seconds / config.LOOP_S))):
            imu, now, _, arm, _ = s.read()
            tilt.update(config.LOOP_S, imu[3:], False, gyro=imu[:3])
            keeper.stand(q[:10])
            s.write_legs(legs.goals(q[:10] + upright.update(legs, q[:10], tilt.up), now) if trimmed and not held else q[:10])
            s.write_arm(keeper.goals(q[10:], arm[:6], jaw, 7.4), jaw)
            s.advance()
            lean = math.degrees(math.acos(float(np.clip(d.xmat[s.base].reshape(3, 3)[2] @ up, -1, 1))))
            seen["lean_deg"] = max(seen["lean_deg"], lean)
            seen["trim_deg"] = max(seen["trim_deg"], math.degrees(np.abs(legs.trim).max()))
            if judged and lean > LEAN_DEG:
                raise Tipped
    where = "standing"
    try:
        read = np.r_[stand if np.array_equal(stand, stored.hub[:10]) else stand - s.offset, stored.hub[10:]]     # it stands there by balance, not by its readings
        if trimmed and not np.array_equal(stand, stored.hub[:10]):
            # The policy's goals carry the weight already when the legs are taken over. Stiff legs for a moment show what they carry.
            # That second is the simulation's own: put there with a mount that has not bent yet, the trunk swings by up to 11 degrees and comes back. A
            # robot that goes over in it still leans when the next line looks.
            gain, bias = m.actuator_gainprm[s.leg_act, 0].copy(), m.actuator_biasprm[s.leg_act, 1].copy()
            m.actuator_gainprm[s.leg_act, 0], m.actuator_biasprm[s.leg_act, 1] = 5 * gain, 5 * bias
            send(0.0, 1.0, read, held=True, judged=False)
            legs.trim = np.clip(5 * (d.ctrl[s.leg_act] - d.qpos[s.leg_q]), -settle.LEG_BOUND, settle.LEG_BOUND)
            m.actuator_gainprm[s.leg_act, 0], m.actuator_biasprm[s.leg_act, 1] = gain, bias
        send(0.0, 0.5, read)
        if not np.array_equal(stand, stored.hub[:10]):
            settling = Motion([read, stored.hub], speed=modes.SETTLE_SPEED)
            for t in np.arange(0.0, settling.duration, config.LOOP_S):
                send(0.0, 0.0, settling.at(float(t)))
        send(0.0, 2.0)
        if leans:
            upright.stands(tilt.up, stored.hub[:10], np.linalg.norm(tilt.filtered))
        feet = d.xpos[s.feet][:, :2].copy()
        seen["lean_deg"] = 0.0
        for where, times in (("on the way", np.arange(0.0, motion.duration, config.LOOP_S)), ("there", ()),
                             ("on the way back", np.arange(motion.duration, 0.0, -config.LOOP_S))):
            for t in times:
                send(float(t))
            if where == "there":
                send(motion.duration, 2.0)
        send(0.0, 1.0)
        where = None
        seen["slid_mm"] = 1000 * float(np.linalg.norm(d.xpos[s.feet][:, :2] - feet, axis=1).max())
    except Tipped:
        pass
    return {k: round(v, 1) for k, v in seen.items()} | {"tipped": where}


def arm_grams(model=sim.MODEL):
    """The neck mount and all that it carries, g."""
    mount, = (b for b in ET.parse(model).getroot().iter("body") if b.get("name") == "upper_mount")
    return 1000 * sum(float(i.get("mass")) for i in mount.iter("inertial"))


def heading(motions):
    """The first line of an output that is kept (reach.txt, set_down.txt, free.txt, forward.txt, dead_ends.txt): which motions it is
    about, and with which weight on the neck. 9 g more there tipped a robot over at a reach that had stayed up."""
    return (f"motions.json {hashlib.sha256(Path(motions).read_bytes()).hexdigest()}, mount and arm {arm_grams():.1f} g, "
            f"MuJoCo {mujoco.__version__}. Simulation only.")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("playground", type=Path)
    p.add_argument("--motions", type=Path, default=library.MOTIONS)
    p.add_argument("--stance", default="walking,study")
    p.add_argument("--only")
    p.add_argument("--robots", default=";".join(ROBOTS), help="separated by semicolons; also: " + "; ".join(OFF))
    p.add_argument("--untrimmed", action="store_true")
    p.add_argument("--unleant", action="store_true", help="without settle.Upright, as the program was until 2026-12-28")
    p.add_argument("--set-down", action="store_true", help="the feet as a person sets them down at the hub (stage 4), not as the policy stops")
    p.add_argument("--play", type=float, default=0.0, help="degrees of play in every servo's gears (play.py)")
    p.add_argument("--ducks", type=int, default=0, help="in place of the robots: so many made-up Ducks with the leg zeros that stage 3 leaves them (levelled.py), sound otherwise")
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--out", type=Path)
    args = p.parse_args()
    if args.ducks:
        from levelled import duck
        left = {f"Duck {n}": duck(n)[1] for n in range(args.ducks)}
        ROBOTS.update({name: replace(SOFT, leg_offset_deg=tuple(zip(config.STUDY_LEGS, map(float, -off)))) for name, off in left.items()})
        args.robots = ";".join(left)
    sets, robots, out, todo = library.load(args.motions)[0], args.robots.split(";"), {}, []
    for stance in args.stance.split(","):
        names = [n for n in sets[stance].library if args.only is None or n.removeprefix("hub_to_") in args.only.split(",")]
        todo += [(str(args.playground.resolve()), args.motions, stance, n, r, not args.untrimmed, args.set_down, args.play, not args.unleant) for r in robots for n in names]
    with Pool(args.jobs) as pool:
        for (_, _, stance, name, robot, *_), result in zip(todo, pool.imap(play, todo)):
            out.setdefault(stance, {}).setdefault(robot, {})[name.removeprefix("hub_to_")] = result
    if args.out:
        args.out.write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    print(heading(args.motions))
    if args.set_down:
        print("The feet as a person sets them down at the walking hub, not as the walking policy stops.")
    if args.play:
        print(f"Every servo's gears have {args.play:g} deg of play from end to end (play.py).")
    for stance, by_robot in out.items():
        for robot, results in by_robot.items():
            tipped = [n for n, r in results.items() if r["tipped"]]
            stood = [r for r in results.values() if not r["tipped"]]
            print(f"{stance}, {robot}: {len(tipped)} of {len(results)} tip over" + (f" ({', '.join(tipped)})" if tipped else "")
                  + (f"; the others lean at most {max(r['lean_deg'] for r in stood)} deg, trim {max(r['trim_deg'] for r in stood)} deg, "
                     f"slide {max(r['slid_mm'] for r in stood)} mm" if stood else ""), flush=True)


if __name__ == "__main__":
    main()
