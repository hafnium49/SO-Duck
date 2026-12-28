"""Does the robot stay on its feet under free control? Random sticks on legs that give way. Simulation only.

    python spikes/walking/free.py <Open_Duck_Playground at b9be205> [--stance walking,study] [--starts 6 | --starts all] [--seconds 40]
           [--seeds 1] [--first 0] [--margin MM] [--front MM] [--lean DEG] [--forward] [--dead-ends] [--robots "nominal;..."] [--jobs N] [--out FILE.json]

Free control (robot/soduck/arm.py) holds the legs where they are and takes a step of the gripper only if the guard finds
at least 34 mm of support to the front and 16 mm to the other sides there, on rigid legs. reach.py shows that rigid legs promise too much. Here the sticks are pushed
at random, a new push every one to four seconds, full stick half of the time. A jog can start at the hub, at the end of a
stored motion, or where B stopped one part way, but only where the legs lean the trunk by 10 degrees at most. So the starts
are the hub and every stored motion: its end, or the last posture on its way out that leans no further than that. --starts N
takes the N with the least support. The robots, the legs' give and trim, the arm's goals and the measure of a tip (the trunk
more than 10 degrees from where the held legs have it) are reach.py's.

--margin, --front and --lean try other rules than the program's, as a control: with less support or starts that lean further, robots
tip over. --forward is the hardest case: the robots that tip over go over their toes, so every push goes full to the front, with the
other five ways at random. --first numbers the random jogs from another one on: a rule is not tried on the jogs it was chosen by.

--dead-ends tries the one exception to the rule. Something has stopped the arm on its way to a reach that leans the trunk further,
one joint as far off its path as the lag watch lets it come. No checked way leads back, so the program lets it be jogged out, with the
support it starts with where that is less. The moment, the joint and the side are drawn at random, among those where the
guard, which wants 5 mm, lets a jog start at all.
"""

import argparse
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mujoco  # noqa: E402
import sim  # noqa: E402
from reach import LEAN_DEG, OFF, ROBOTS, heading  # noqa: E402
from soduck import arm as armlib  # noqa: E402
from soduck import cli, config, library, settle, watches  # noqa: E402


def support(guard, q, jaw):
    """The guard's own support margin, m, on the stance it was last given."""
    return float(guard.balance(*guard.fk(q[10:], jaw))[0])


def jaw_of(motion, t):
    return 0.0 if motion.jaw_path is None else motion.jaw_at(t)


def starts(stored, guard, lean, count):
    """Where a jog can start: the hub, then along the stored motions those with the least support: [(name, motion or None, seconds)]."""
    ends = []
    for name, motion in stored.library.items():
        if not name.startswith("hub_to_"):
            continue
        times = np.arange(0.0, motion.duration + config.LOOP_S, config.LOOP_S).clip(max=motion.duration)
        level = [settle.up_in_trunk(guard, motion.at(t)[:10])[2] >= math.cos(math.radians(lean)) for t in times]
        t = float(times[-1] if all(level) else times[max(level.index(False) - 1, 0)])
        q = motion.at(t)
        guard.set_stance(q[:10])
        ends.append((support(guard, q, jaw_of(motion, t)), name if all(level) else name + " part way", motion, t))
    ends.sort(key=lambda e: e[0])
    return [("hub", None, 0.0)] + [tuple(e[1:]) for e in ends[: count - 1]]


def leaning(stored, guard, lean):
    """The stored motions on which the legs lean the trunk further than a jog may start: [(name, motion, the seconds of those postures)]."""
    out = []
    for name, motion in stored.library.items():
        if name.startswith("hub_to_") and motion.jaw_path is None:
            times = [t for t in np.arange(0.0, motion.duration, config.LOOP_S)
                     if settle.up_in_trunk(guard, motion.at(t)[:10])[2] < math.cos(math.radians(lean))]
            if times:
                out.append((name, motion, times))
    return out


def dead_end(motion, times, guard, rng, tries=300):
    """(where the arm was stopped, the seconds into the motion, how many draws the guard refused): the first draw from which it lets a jog start."""
    lag = np.radians([cli.saturation_data()["joints"][j]["max_error_deg"] for j in config.ARM[:6]])
    for refused in range(tries):
        t, j = float(rng.choice(times)), rng.integers(6)
        q = np.array(motion.at(t), float)
        q[10 + j] += rng.choice([-1.0, 1.0]) * lag[j]
        guard.set_stance(q[:10])
        if guard.check(q[10:], 0.0, *guard.fk(q[10:], 0.0), armlib.CLEARANCE)[0]:
            return q, t, refused
    return None, float(times[-1]), tries


def jog(job):
    playground, motions, stance, robot, start, seconds, rule, lean_deg, dead, forward, seed = job
    stored = library.load(motions)[0][stance]
    guard = armlib.load_arm()
    rng = np.random.default_rng(seed)
    stopped_at, refused = None, 0
    if dead:
        name, motion, times = leaning(stored, guard, lean_deg)[start]
        stopped_at, end, refused = dead_end(motion, times, guard, rng)
        if stopped_at is None:
            return dict(start=name, draws_refused=refused, lean_deg=0.0, least_front_mm=1000.0, least_support_mm=1000.0, moved_deg=0.0, steps=0, refused=0, tipped=None)
    else:
        name, motion, end = starts(stored, armlib.load_arm(), lean_deg, start + 1)[start]
    hub = np.asarray(stored.hub, float)
    s = sim.Sim(playground, (ROBOTS | OFF)[robot], hub[10:], 0.0)
    s.reset(hub[10:], 0.0, legs=hub[:10])
    m, d = s.m, s.d
    up = settle.up_in_trunk(guard, hub[:10])
    mujoco.mju_quatZ2Vec(d.qpos[3:7], up * [-1, -1, 1])
    floor = m.geom("floor").id
    d.qpos[2] -= min(mujoco.mj_geomDistance(m, d, floor, g, 1.0, None) for g in range(m.ngeom)
                     if m.geom_bodyid[g] in s.feet and m.geom_contype[g] | m.geom_conaffinity[g])
    mujoco.mj_forward(m, d)
    s.settle_readings()
    keeper, legs, upright, tilt = settle.Settle.predicted(guard, cli.saturation_data()), settle.Legs(guard), settle.Upright(guard), watches.FallWatch()
    seen = dict(start=name, draws_refused=refused, lean_deg=0.0, least_front_mm=1000.0, least_support_mm=1000.0, moved_deg=0.0, steps=0, refused=0)

    def hold(q, jaw):
        up = settle.up_in_trunk(guard, q[:10])
        imu, now, _, arm, _ = s.read()
        tilt.update(config.LOOP_S, imu[3:], False, gyro=imu[:3])
        keeper.stand(q[:10])
        s.write_legs(legs.goals(q[:10] + upright.update(legs, q[:10], tilt.up), now))
        s.write_arm(keeper.goals(q[10:], arm[:6], jaw, 7.4), jaw)
        s.advance()
        lean = math.degrees(math.acos(float(np.clip(d.xmat[s.base].reshape(3, 3)[2] @ up, -1, 1))))
        seen["lean_deg"] = max(seen["lean_deg"], lean)
        return lean > LEAN_DEG

    tipped = None
    way = [(hub, 0.0)] * round(2.5 / config.LOOP_S)              # as the program gets there: a stand at the hub, the reach, a stand
    if motion is not None:
        way += [(motion.at(t), jaw_of(motion, t)) for t in np.arange(0.0, end, config.LOOP_S)]
        if stopped_at is not None:                                # it comes off the path as fast as it moves along it
            steps = math.ceil(np.abs(stopped_at - motion.at(end)).max() / (armlib.JOINT_SPEED * config.LOOP_S))
            way += [((1 - k / steps) * motion.at(end) + k / steps * stopped_at, 0.0) for k in range(1, steps + 1)]
        way += [way[-1] if stopped_at is not None else (motion.at(end), jaw_of(motion, end))] * round(2.0 / config.LOOP_S)
    q0, jaw0 = way[-1]
    for k, (q, jaw) in enumerate(way):
        if k == round(2.0 / config.LOOP_S):
            upright.stands(tilt.up, hub[:10], np.linalg.norm(tilt.filtered))
        if hold(q, jaw):
            tipped = "before the jog"
            break
    seen["lean_deg"] = 0.0
    free = armlib.FreeControl(margins=rule)
    free.take_over(q0, jaw0, stuck=dead)
    rigid = armlib.FreeControl(margins=armlib.ON_STAND)           # measures the support, whatever the jog keeps
    rigid.take_over(q0, jaw0)
    if tipped is None:
        q, jaw, until, value = q0, jaw0, 0.0, None
        for k in range(round(seconds / config.LOOP_S)):
            t = k * config.LOOP_S
            if t >= until:
                push = rng.uniform(-1, 1, 6)
                if rng.random() < 0.5:                          # sticks at their rim, one or two ways at a time
                    push = np.zeros(6)
                    for axis in rng.choice(6, rng.integers(1, 3), replace=False):
                        push[axis] = rng.choice([-1.0, 1.0])
                if forward:
                    push[0] = 1.0
                value, until = {"move": push[:3], "turn": push[3:]}, t + rng.uniform(1.0, 4.0)
            q, jaw, refusal = free.step(value, jaw)
            seen["steps"] += 1
            seen["refused"] += refusal is not None
            front, inside = rigid._edges(q[10:], jaw)
            seen["least_front_mm"] = min(seen["least_front_mm"], 1000 * float(inside[front].min()))
            seen["least_support_mm"] = min(seen["least_support_mm"], 1000 * float(inside.min()))
            seen["moved_deg"] = max(seen["moved_deg"], math.degrees(np.abs(q[10:] - q0[10:]).max()))
            if hold(q, jaw):
                tipped = f"after {t:.1f} s"
                break
    return {k: round(v, 1) if isinstance(v, float) else v for k, v in seen.items()} | {"tipped": tipped}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("playground", type=Path)
    p.add_argument("--motions", type=Path, default=library.MOTIONS)
    p.add_argument("--stance", default="walking,study")
    p.add_argument("--starts", type=lambda v: 1000 if v == "all" else int(v), default=6, help="the hub and the stored motions with the least support, or all")
    p.add_argument("--seconds", type=float, default=40.0)
    p.add_argument("--margin", type=float, default=1000 * armlib.MARGIN, help="the support kept to the sides and the back, mm")
    p.add_argument("--front", type=float, default=1000 * armlib.FRONT, help="the support kept to the front, mm")
    p.add_argument("--forward", action="store_true", help="every push goes full to the front, the other five ways at random")
    p.add_argument("--lean", type=float, default=armlib.LEAN_DEG, help="how far the legs may lean the trunk where a jog starts, degrees")
    p.add_argument("--dead-ends", action="store_true", help="jogs out of where something stopped the arm off its path; they keep the support they start with")
    p.add_argument("--robots", default=";".join(ROBOTS))
    p.add_argument("--seeds", type=int, default=1, help="how many different jogs from each start on each robot")
    p.add_argument("--first", type=int, default=0, help="the number of the first of them")
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--out", type=Path)
    args = p.parse_args()
    stored = library.load(args.motions)[0]
    count = {stance: len(leaning(stored[stance], armlib.load_arm(), args.lean)[:args.starts] if args.dead_ends else
                         starts(stored[stance], armlib.load_arm(), args.lean, args.starts)) for stance in args.stance.split(",")}
    rule = args.front / 1000, args.margin / 1000
    todo = [(str(args.playground.resolve()), args.motions, stance, robot, start, args.seconds, rule, args.lean, args.dead_ends, args.forward,
             100000 * more + 100 * start + k)
            for stance in args.stance.split(",") for k, robot in enumerate(args.robots.split(";"))
            for start in range(count[stance]) for more in range(args.first, args.first + args.seeds)]
    out = []
    with Pool(args.jobs) as pool:
        for (_, _, stance, robot, *_), result in zip(todo, pool.imap(jog, todo)):
            out.append(dict(stance=stance, robot=robot) | result)
    if args.out:
        args.out.write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    how = f"{args.seconds:g} s of {'sticks pushed to the front' if args.forward else 'random sticks'} a jog, numbers {args.first} to {args.first + args.seeds - 1}."
    print(heading(args.motions))
    if args.dead_ends:
        print(f"Jogs out of a dead end: the arm stopped off its path where the trunk leans more than {args.lean:g} degrees. They keep the support they start "
              f"with, up to {args.front:g} mm to the front and {args.margin:g} mm to the other sides. {how}")
    else:
        print(f"Free control keeps {args.front:g} mm of support to the front and {args.margin:g} mm to the other sides, "
              f"and starts where the trunk leans {args.lean:g} degrees at most. {how}")
    for stance in args.stance.split(","):
        rows = [r for r in out if r["stance"] == stance]
        tipped = [f"{r['robot']} from {r['start']} {r['tipped']}" for r in rows if r["tipped"]]
        print(f"{stance}: {len(tipped)} of {len(rows)} jogs tip over" + (f" ({'; '.join(tipped)})" if tipped else "") +
              f"; lean at most {max(r['lean_deg'] for r in rows)} deg, support down to {min(r['least_front_mm'] for r in rows)} mm to the front, {min(r['least_support_mm'] for r in rows)} mm in all, "
              f"arm joints moved up to {max(r['moved_deg'] for r in rows)} deg, {sum(r['refused'] for r in rows)} of {sum(r['steps'] for r in rows)} steps refused; "
              f"{sum(r['moved_deg'] >= 1 for r in rows)} jogs moved a joint by 1 deg or more" +
              (f"; the guard lets no jog start at {sum(r['draws_refused'] for r in rows)} of {sum(r['draws_refused'] + (r['steps'] > 0 or r['tipped'] is not None) for r in rows)} "
               "places drawn" if args.dead_ends else ""))


if __name__ == "__main__":
    main()
