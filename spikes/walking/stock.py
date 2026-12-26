"""The stock Open Duck Mini v2 and the SO-Duck side by side, in the simulation and the trials of trials.py (DESIGN 7.7).
Simulation only.

    python spikes/walking/stock.py <Open_Duck_Playground at b9be205> <BEST_WALK_ONNX_2.onnx> <the SO-Duck's policy.onnx> [--jobs N] [--out FILE.json]

The stock Duck is upstream's model as it is, with its neck and head, walked by upstream's official policy as upstream's
program runs it. The SO-Duck walks with its own policy. Both get the same commands, floors, delays, noise, supply and
leg zeros that read wrong. What only one of them has (the arm's joints, the mount's flexing) is left at its nominal.

Then what trials.py does not try, for both: floors that slope, uneven floors, a push on the trunk and a steady pull on it, as of
a tether.
"""

import argparse
import json
import math
import shutil
import tempfile
from functools import partial
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import sim
import trials
from sim import ACTION_SCALE, DT, HOME, JOINTS, LEG, PERIOD, Robot, replace
from soduck import config
from soduck import policy as policylib

import mujoco
import xml.etree.ElementTree as ET

HEAD = np.array([JOINTS.index(n) for n in config.HEAD])
OFFICIAL = "3c606f9381a1710cc8fecdb7442787dcbfce3ee9bc02a6f1224774ab2b3a1067"
FULL, HELD = (0.15, 0.2, 1.0), (0.15, 0.15, 0.8)        # the gamepad's own ranges, and those the program holds the SO-Duck to


class StockSim(sim.Sim):
    """Upstream's robot as it is, with what trials.py asks of a robot. The four head joints stand where the SO-Duck has its arm."""

    def __init__(self, playground, robot=Robot()):
        self.robot, self.m = robot, self.model(playground, robot)
        m = self.m
        self.d = mujoco.MjData(m)
        act = {m.actuator(k).name: k for k in range(m.nu)}
        at = lambda names, table: np.array([table[m.joint(n).id] for n in names])  # noqa: E731
        legs, head = [JOINTS[k] for k in LEG], list(config.HEAD)
        self.leg_act, self.arm_act = np.array([act[n] for n in legs]), np.array([act[n] for n in head])
        self.leg_q, self.leg_v = at(legs, m.jnt_qposadr), at(legs, m.jnt_dofadr)
        self.arm_q, self.arm_v = at(head, m.jnt_qposadr), at(head, m.jnt_dofadr)
        self.offset = np.zeros(10)
        for name, deg in robot.leg_offset_deg:
            self.offset[legs.index(name)] = math.radians(deg)
        self.floor, self.base, self.trunk = (m.body(n).id for n in ("floor", "base", "trunk_assembly"))
        self.feet = [m.body(n).id for n in ("foot_assembly", "foot_assembly_2")]
        self.mass = float(m.body_mass[1:].sum())
        self.rng = np.random.default_rng(robot.seed)
        self.heads = None
        self.reset(HOME[HEAD])

    @staticmethod
    def model(playground, robot):
        folder = Path(playground) / sim.XMLS
        files = {p.relative_to(folder).as_posix(): p.read_bytes() for p in folder.rglob("*") if p.is_file()}
        scene = ET.fromstring(files["scene_flat_terrain.xml"])
        m = mujoco.MjModel.from_xml_string(ET.tostring(scene, encoding="unicode"), files)
        m.opt.timestep = sim.SIM_DT
        m.geom("floor").friction[0] = robot.friction
        for k in range(m.nu):
            m.actuator_gainprm[k, 0] *= robot.leg_voltage
            m.actuator_biasprm[k, 1] *= robot.leg_voltage
            m.actuator_forcerange[k] *= robot.leg_voltage
        for what, factor in robot.mass_scale:
            b = m.body(what).id
            m.body_mass[b] *= factor
            m.body_inertia[b] *= factor
        for body, kg, pos in robot.extra:                       # a point mass, taken into the body's own
            b = m.body(body).id
            total = m.body_mass[b] + kg
            centre = (m.body_mass[b] * m.body_ipos[b] + kg * np.asarray(pos)) / total
            m.body_mass[b], m.body_ipos[b] = total, centre
        mujoco.mj_setConst(m, mujoco.MjData(m))
        return m

    def reset(self, arm, jaw=0.0, legs=None):
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        d.qpos[:7] = [0, 0, .15, 1, 0, 0, 0]
        d.qpos[self.leg_q] = d.ctrl[self.leg_act] = HOME[LEG]
        d.qpos[self.arm_q] = d.ctrl[self.arm_act] = arm
        mujoco.mj_forward(m, d)
        r = self.robot
        self.goals = sim.deque([d.ctrl[self.leg_act].copy()] * (r.action_delay + 1), maxlen=r.action_delay + 1)
        self.heads = sim.deque([d.ctrl[self.arm_act].copy()] * (r.action_delay + 1), maxlen=r.action_delay + 1)
        self.imus = sim.deque([self._imu()] * (r.imu_delay + 1), maxlen=r.imu_delay + 1)
        self.joints = sim.deque([self._joints()] * (r.joint_delay + 1), maxlen=r.joint_delay + 1)

    def _joints(self):
        legs, speeds, head = super()._joints()
        return legs, speeds, np.r_[head, self.d.qvel[self.arm_v]]

    def read(self):
        imu, legs, speeds, head, feet = super().read()
        if self.robot.noise:
            head = head + self.robot.noise * np.r_[self.rng.normal(0, .01, 4), self.rng.normal(0, .2, 4)]
        return imu, legs, speeds, head, feet

    def write_head(self, goals):
        self.heads.append(np.asarray(goals, float))
        self.d.ctrl[self.arm_act] = self.heads[0]


class StockWalker(sim.Walker):
    """Upstream's policy side: the head's four joints are read and moved like the legs, and nothing is asked of the head."""

    def __init__(self, robot, session, contract):
        self.robot, self.session, self.contract = robot, session, contract
        self.reset()

    def step(self, reading, command, gait=1.0):
        imu, legs, speeds, head, feet = reading
        angle = 2 * math.pi * self.phase / PERIOD
        position, speed = np.zeros(14), np.zeros(14)
        position[LEG], speed[LEG], position[HEAD], speed[HEAD] = legs, speeds, head[:4], head[4:]
        obs = np.concatenate([imu, command, np.zeros(4), position - HOME, speed * 0.05, *self.history, self.target, feet,
                              [math.cos(angle), math.sin(angle)]]).astype(np.float32)
        self.phase = (self.phase + gait) % PERIOD
        action = np.asarray(self.session.run(None, {"obs": obs[None]})[0][0], float)
        self.history = [action, *self.history[:2]]
        self.target = HOME + ACTION_SCALE * action
        self.robot.write_head(self.target[HEAD])
        return self.target[LEG]


def stock_duck(spec, robot, posture, jaw, session, contract, guard):
    r = StockSim(spec[0], robot)
    return r, StockWalker(r, session, contract)


def disturbed(make, how, *args):
    """The Duck of `make` with one more thing done to it. how: ("slope", deg, toward deg), ("pull", N, toward deg), which last all
    the time, ("push", N, toward deg, at_s) for 0.1 s on the trunk, or ("nothing", 0, 0). Toward: from straight ahead of where it starts, to its left."""
    r, w = make(*args)
    for _ in range(3):                       # sim.py starts it 17 mm inside the floor, which throws it up a little: here it is set down
        r.d.qpos[2] -= min([c.dist for c in r.d.contact], default=0.0)
        mujoco.mj_forward(r.m, r.d)
    what, size, toward = how[0], how[1], math.radians(how[2])
    ahead = np.array([math.cos(toward), math.sin(toward), 0.0])
    if what == "slope":                  # the floor falls away toward `toward`
        g = 9.81
        r.m.opt.gravity[:] = g * math.sin(math.radians(size)) * ahead + [0, 0, -g * math.cos(math.radians(size))]
    elif what == "pull" or not size:
        r.d.xfrc_applied[r.trunk, :3] = size * ahead
    else:
        steps, advance, first = [0], r.advance, round((trials.STAND_S + how[3]) / DT)

        def pushed():
            on = first <= steps[0] < first + 5
            r.d.xfrc_applied[r.trunk, :3] = size * ahead if on else 0
            steps[0] += 1
            advance()
        r.advance = pushed
    return r, w


def uneven(playground, folder, millimetres, seed):
    """The playground's files with a floor of random heights up to so many mm, 50 mm apart, 5 m a side, and even where the robot is set down."""
    folder = Path(folder) / f"uneven_{millimetres}_{seed}"
    shutil.copytree(Path(playground) / sim.XMLS, folder / sim.XMLS)
    scene = ET.parse(folder / sim.XMLS / "scene_flat_terrain.xml")
    n = 101
    heights = np.random.default_rng(seed).uniform(0, 1, (n, n))
    away = np.hypot(*np.meshgrid(np.linspace(-2.5, 2.5, n), np.linspace(-2.5, 2.5, n)))
    heights = np.where(away < 0.2, 0.5, heights)
    heights[0, 0], heights[0, 1] = 0, 1                     # MuJoCo scales what it is given to the full height
    ET.SubElement(scene.find("asset"), "hfield", name="uneven", nrow=str(n), ncol=str(n), size=f"2.5 2.5 {millimetres / 1000} 0.1",
                  elevation=" ".join(f"{v:.4f}" for v in heights.ravel()))
    geom = scene.find(".//geom[@name='floor']")
    geom.attrib.pop("size")
    geom.set("type", "hfield")
    geom.set("pos", f"0 0 {-millimetres / 2000}")           # the even place at the height where the robot starts, not inside its feet
    geom.set("hfield", "uneven")
    scene.write(folder / sim.XMLS / "scene_flat_terrain.xml")
    return str(folder)


ROUND = (0, 90, 180, 270)


def outside(make, floors):
    """{family: {name: job}} of what trials.py does not try, at the ranges set, for the nominal robot and those with every fault."""
    some = {k: v for k, v in robots().items() if k == "nominal" or k in trials.WORST}
    out = {}
    for name, robot in some.items():
        for kind, c in trials.COMMANDS.items():
            job = dict(robot=robot, command=c, walk_s=8, watch_s=4)
            for deg in (1, 2, 3, 4, 6):
                for a in ROUND:
                    out.setdefault(f"slope {deg} deg", {})[f"down toward {a}, {kind}, {name}"] = job | dict(duck=partial(disturbed, make, ("slope", deg, a)))
            for newtons in (0.5, 1, 2):
                for a in ROUND:
                    out.setdefault(f"pull {newtons} N", {})[f"toward {a}, {kind}, {name}"] = job | dict(duck=partial(disturbed, make, ("pull", newtons, a)))
            for (mm, seed), folder in floors.items():
                out.setdefault(f"uneven by {mm} mm", {})[f"floor {seed}, {kind}, {name}"] = job | dict(folder=folder, duck=partial(disturbed, make, ("nothing", 0, 0)))
        for newtons in (5, 10, 15, 20):
            for a in range(0, 360, 45):
                for k in range(4):
                    for doing, c in (("standing", (0, 0, 0)), ("walking", trials.COMMANDS["forward"])):
                        out.setdefault(f"push {newtons} N, {doing}", {})[f"toward {a}, moment {k}, {name}"] = dict(
                            robot=robot, command=c, walk_s=6, watch_s=3, duck=partial(disturbed, make, ("push", newtons, a, 3 + 0.135 * k)))
    return out


def robots():
    """Those of trials.py that say something about both Ducks."""
    both = {k: v for k, v in trials.ROBOTS.items() if k not in trials.WORST and not k.startswith("arm ") and k != "no equipment"}
    return both | {k: replace(v, arm_kp=None, mount_flex=None) for k, v in trials.WORST.items()}


def jobs(limits, normal):
    """{family: {name: job}}"""
    trials.set_limits(*limits)
    out = {"ahead": {}, "stand": {}, "command": {}, "stop": {}, "dead IMU": {}}
    for name, robot in robots().items():
        out["ahead"][f"{name}, 20 s"] = dict(robot=robot, command=trials.COMMANDS["forward"], walk_s=20, watch_s=0)
        out["stand"][f"{name}, 10 s"] = dict(robot=robot, walk_s=0, watch_s=8.0)
        for gait in (normal, trials.FAST):
            for kind, c in (trials.COMMANDS | trials.MIXED).items():
                out["command"][f"{kind}, gait {gait}, {name}"] = dict(robot=robot, command=c, gait=gait, normal=normal, walk_s=8, watch_s=4)
        for s in (0.5, 1, 2, 5):
            out["stop"][f"{name}, after {s} s"] = dict(robot=robot, command=trials.COMMANDS["forward"], walk_s=s)
    for f in trials.FLOORS:
        for kind, c in trials.COMMANDS.items():
            for at in (3.0, 3.28):
                out["dead IMU"][f"{kind}, floor {f}, {at} s"] = dict(robot=Robot(friction=f), command=c, walk_s=8, watch_s=4, fault=("zero", at))
    return out


def tell(out):
    """The falls of each family, on the nominal robot and on the others, and what each command gives on the nominal one."""
    for duck, by_range in out.items():
        for held, families in by_range.items():
            print(f"{duck}, {'the full stick' if held == 'full' else 'the ranges the program holds the SO-Duck to'}")
            for family, rows in families.items():
                nominal = [r["fell"] for k, r in rows.items() if "nominal" in k]
                others = [r["fell"] for k, r in rows.items() if "nominal" not in k]
                print(f"  {family + ':':24} {sum(nominal + others):4d} falls in {len(rows):4d}" + (f"; on the nominal robot {sum(nominal)} in {len(nominal)}" if nominal else ""))
                if family == "ahead":
                    ahead = [r["moved_m"][0] for r in rows.values() if not r["fell"]]
                    r = rows["nominal, 20 s"]
                    print(f"  {'':24} nominal {r['moved_m'][0]:.2f} m ahead, {r['moved_m'][1]:+.2f} m to its left, turned {r['turned_deg']:+.0f} deg; all robots {min(ahead):.2f} to {max(ahead):.2f} m")
                if family == "command":
                    for kind in trials.COMMANDS:
                        r = next(r for k, r in rows.items() if k.startswith(f"{kind}, gait ") and k.endswith(", nominal") and f"gait {trials.FAST}," not in k)
                        if not r["fell"]:
                            print(f"  {'':24} {kind} for 8 s: {r['moved_m'][0]:+.2f} m ahead, {r['moved_m'][1]:+.2f} m to its left, turned {r['turned_deg']:+.0f} deg")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("playground", type=Path)
    p.add_argument("official", type=Path)
    p.add_argument("policy", type=Path)
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--only", help="families alone, by their first word: ahead,stand,command,stop,dead,slope,pull,uneven,push")
    p.add_argument("--out", type=Path, help="every trial's result, as JSON")
    args = p.parse_args()
    if policylib.digest(args.official) != OFFICIAL:
        p.error(f"{args.official} is not upstream's BEST_WALK_ONNX_2.onnx at b23317a")
    playground, scratch = str(args.playground.resolve()), tempfile.mkdtemp(prefix="soduck-floors-")
    floors = {(mm, seed): uneven(playground, scratch, mm, seed) for mm in (3, 6, 10) for seed in range(6)}
    todo = []
    for duck, make, policy in (("stock Duck", stock_duck, args.official), ("SO-Duck", trials.so_duck, args.policy)):
        policylib.load(policy, None)
        for held, limits in (("full", FULL), ("held", HELD)):
            families = jobs(limits, trials.cleared_gait(policy)) | (outside(make, floors) if held == "held" else {})
            todo += [(duck, held, family, name, dict(duck=make) | job | dict(spec=(job.get("folder", playground), str(policy.resolve()), None), arm=trials.CARRY))
                     for family, rows in families.items() for name, job in rows.items() if not args.only or family.split()[0] in args.only.split(",")]
    out = {}
    with Pool(args.jobs) as pool:
        for (duck, held, family, name, _), result in zip(todo, pool.imap(trials.trial, [t[4] for t in todo], chunksize=8)):
            result.pop("legs", None), result.pop("goals", None)     # the policies' own postures are not kept
            out.setdefault(duck, {}).setdefault(held, {}).setdefault(family, {})[name] = result
    shutil.rmtree(scratch)
    if args.out:
        args.out.write_text(json.dumps(out, separators=(",", ":")) + "\n", encoding="utf-8")
    tell(out)


if __name__ == "__main__":
    main()
