"""Foam mats under the walking robot: does it stand, walk and stop on them? Simulation only.

Usage: python spikes/walking/mat.py PLAYGROUND POLICY.onnx [--jobs N] > spikes/walking/mat.txt

A mat in place of MuJoCo's hard floor. Each sole's underside is cut into small faces, and each presses the foam under it by itself:
- **straight down** by the pressure of closed cells, the struts' stress and the gas law together (Gibson and Ashby), fitted to
  published figures at 25 and 50 %, with 30 % more while it is pressed quickly and 30 % less on the way back;
- **sideways** by a spring of a third of that stiffness, which slides at the friction's share of the pressure. A foot that turns on
  the spot is held by the same springs.
Beyond nine tenths of its room the foam is solid. Nothing but the soles touches the mat: a robot that has fallen has fallen.
What a real mat gives, its cover's pull and what TPU soles hold on it are not measured.
"""
import argparse
import math
from dataclasses import asdict
from multiprocessing import Pool
from pathlib import Path

import mujoco
import numpy as np

P0 = 101.3e3                             # Pa
STEP_S = 0.00025                         # the foam is stiff and the foot is light
FACES = 400                              # a sole
YIELD = 0.07                             # the strain up to which the struts give in proportion
RATE, RATE_MPS = 0.3, 0.5
# thickness m, the struts' stress Pa, the solid's share, the gas's share, how many times as stiff
MATS = {"play mat, 4 cm": (0.04, 22e3, 0.027, 0.66, 1.0),       # extruded PE of 25 kg/m3: 45 kPa at 25 %, 90 at 50
        "two play mats, 8 cm": (0.08, 22e3, 0.027, 0.66, 1.0),
        "joint mat, 2 cm": (0.02, 130e3, 0.075, 1.0, 1.0),      # PE of 70 kg/m3: 163 kPa at 25 %, 251 at 50
        # The foam beside a narrow sole helps to carry it, and the cover does; the faces here press alone. So the mat may well be stiffer
        "play mat, 4 cm, twice as stiff": (0.04, 22e3, 0.027, 0.66, 2.0),
        "play mat, 4 cm, four times as stiff": (0.04, 22e3, 0.027, 0.66, 4.0)}


def pressure(mat, strain):
    """Pa, for strains from 0 on."""
    thick, struts, solid, gas, times = MATS[mat]
    room = 1 - solid
    top = 0.93 * room

    def yielded(e):
        return struts + P0 * gas * e / (room - e) + struts * 0.5 * (e / (room - e + 0.03)) ** 2
    strain = np.asarray(strain, float)
    p = np.where(strain < YIELD, strain / YIELD * yielded(YIELD), yielded(np.minimum(strain, top)))
    return times * p + np.maximum(strain - top, 0) * thick * 3e9


class Mat:
    """The mat under the soles of a sim.Sim. It takes the place of MuJoCo's contacts."""

    def __init__(self, robot, mat, friction):
        self.m, self.d, self.mat, self.friction = robot.m, robot.d, mat, friction
        self.thick = MATS[mat][0]
        m, rng = self.m, np.random.default_rng(0)
        m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
        self.soles = []
        for foot in robot.feet:
            geom, = (g for g in range(m.ngeom) if m.geom_bodyid[g] == foot and m.geom_contype[g])
            k = m.geom_dataid[geom]
            corners = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]].astype(float)
            sides = m.mesh_face[m.mesh_faceadr[k]:m.mesh_faceadr[k] + m.mesh_facenum[k]]
            a, b, c = (corners[sides[:, n]] for n in range(3))
            normal = np.cross(b - a, c - a)
            area = np.linalg.norm(normal, axis=1) / 2
            flat = int(np.argmin(m.geom_size[geom]))                       # the sole is a plate, and its thin side is this axis of its own
            under = [s for s in (1, -1) if self._down(geom, foot, flat, s)][0]
            down = (normal[:, flat] * under / np.maximum(2 * area, 1e-12) > 0.7) & (under * (a + b + c)[:, flat] / 3 > 0)
            pick = rng.choice(np.nonzero(down)[0], FACES, p=area[down] / area[down].sum())
            u, v = np.sqrt(rng.random(FACES)), rng.random(FACES)
            points = (1 - u)[:, None] * a[pick] + (u * (1 - v))[:, None] * b[pick] + (u * v)[:, None] * c[pick]
            self.soles.append((geom, foot, points, area[down].sum() / FACES))
        self.press_n = np.zeros(2)
        self.slid = np.zeros((2, FACES, 2))
        stiff = pressure(mat, YIELD) / YIELD / self.thick                  # Pa per metre of depth
        self.side = np.array([stiff / 3 * area for *_, area in self.soles])          # N/m a face
        self.drag = 0.002 * self.side

    def _down(self, geom, foot, axis, sign):
        """Whether this side of the sole looks away from the ankle: the geom's place in the foot's frame against the joint."""
        turn = np.zeros(9)
        mujoco.mju_quat2Mat(turn, self.m.geom_quat[geom])
        return sign * turn.reshape(3, 3)[:, axis] @ self.m.geom_pos[geom] > 0

    def lowest(self):
        """The lowest point of both soles, m over the mat."""
        return min(float((points @ self.d.geom_xmat[g].reshape(3, 3)[2]).min() + self.d.geom_xpos[g][2]) for g, _, points, _ in self.soles)

    def sinks(self):
        """How far the robot sinks in, m, as it is now and at rest, before the mat carries its weight."""
        m, d = self.m, self.d
        mujoco.mj_forward(m, d)
        weight, less, more = float(m.body_mass.sum()) * 9.81, 0.0, self.thick
        for _ in range(40):
            tried = (less + more) / 2
            carried = sum(float((area * pressure(self.mat, np.maximum(tried - (points @ d.geom_xmat[g].reshape(3, 3)[2] + d.geom_xpos[g][2]), 0) / self.thick)).sum())
                          for g, _, points, area in self.soles)
            less, more = (tried, more) if carried < weight else (less, tried)
        self.press_n[:] = weight / 2
        return more

    def step(self, seconds):
        for _ in range(round(seconds / STEP_S)):
            self._step()

    def _step(self):
        m, d = self.m, self.d
        keep, m.opt.timestep = m.opt.timestep, STEP_S
        mujoco.mj_step1(m, d)
        for k, (geom, foot, points, area) in enumerate(self.soles):
            d.xfrc_applied[foot] = 0
            at = points @ d.geom_xmat[geom].reshape(3, 3).T + d.geom_xpos[geom]
            deep = -at[:, 2]
            on = deep > 0
            self.slid[k][~on] = 0
            self.press_n[k] = 0
            if not on.any():
                continue
            at, deep = at[on], deep[on]
            turning, moving = d.cvel[foot][:3], d.cvel[foot][3:]
            speed = moving + np.cross(turning, at - d.subtree_com[m.body_rootid[foot]])
            up = area * pressure(self.mat, deep / self.thick) * (1 + RATE * np.tanh(-speed[:, 2] / RATE_MPS))
            slid = self.slid[k][on] + STEP_S * speed[:, :2]
            hold = -self.side[k] * slid - self.drag[k] * speed[:, :2]
            most, size = self.friction * up, np.linalg.norm(hold, axis=1)
            slips = size > most
            hold[slips] *= (most[slips] / size[slips])[:, None]
            slid[slips] = -hold[slips] / self.side[k]
            self.slid[k][on] = slid
            force = np.c_[hold, up]
            self.press_n[k] = up.sum()
            d.xfrc_applied[foot, :3] = force.sum(axis=0)
            d.xfrc_applied[foot, 3:] = np.cross(at - d.xipos[foot], force).sum(axis=0)
        mujoco.mj_step2(m, d)
        m.opt.timestep = keep


def set_down(playground, robot, posture, jaw, session, contract, guard):
    """trials.so_duck, and the robot set down on the mat instead of thrown up from inside it."""
    import trials
    r, w = trials.so_duck(playground, robot, posture, jaw, session, contract, guard)
    if r.mat is not None:
        r.d.qpos[2] -= r.mat.lowest()
        mujoco.mj_forward(r.m, r.d)
    return r, w


def one(job):
    import trials
    return job[0], trials.trial(job[1])


def jobs(spec, limits, mats):
    import trials
    from sim import OnMat, Robot
    trials.set_limits(*limits)
    robots = {"nominal": Robot(accel_bias=0.0, arm_kp=trials.SOFT_ARM)} | trials.WORST
    for mat in mats:
        for friction in (0.8, 0.5):
            for name, robot in robots.items():
                robot = OnMat(**{**asdict(robot), "friction": friction}, mat=mat)
                job = dict(spec=spec, arm=trials.CARRY, robot=robot, soles=True, duck=set_down)
                yield (mat, friction, name, "stand"), job | dict(command=(0, 0, 0), walk_s=8, watch_s=1)
                for share in (0.67, 1.0):
                    for kind, c in trials.COMMANDS.items():
                        yield (mat, friction, name, "walk"), job | dict(command=tuple(share * v for v in c), walk_s=8, watch_s=4)


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("playground", type=Path)
    p.add_argument("policy", type=Path)
    p.add_argument("--limits", default="0.15,0.15,0.8", help="the full stick (m/s, m/s, rad/s)")
    p.add_argument("--mats", help="some of them, separated by semicolons")
    p.add_argument("--jobs", type=int, default=4)
    args = p.parse_args()
    spec = (args.playground, args.policy, args.policy.with_name(args.policy.stem + ".contract.json"))
    mats, rows = args.mats.split(";") if args.mats else [None, *MATS], {}
    with Pool(args.jobs) as pool:
        for key, row in pool.imap(one, jobs(spec, [float(v) for v in args.limits.split(",")], mats), chunksize=2):
            rows.setdefault(key, []).append(row)
    print("Falls: the nominal robot; the four with every fault at once. A walk is one of six commands for 8 s at two thirds of the stick or all of it, with its stop.")
    for mat in mats:
        for friction in (0.8, 0.5):
            told = []
            for doing in ("stand", "walk"):
                for who in ("nominal", "all together"):
                    some = [r for (m, f, n, d), rs in rows.items() if (m, f, d) == (mat, friction, doing) and n.startswith(who) for r in rs]
                    told.append(f"{sum(r['fell'] for r in some)} of {len(some)}")
            read = [math.hypot(*r["floor_deg"]) for (m, f, *_), rs in rows.items() if (m, f) == (mat, friction) for r in rs if "floor_deg" in r]
            ahead = [r["moved_m"][0] for (m, f, n, d), rs in rows.items() if (m, f, n, d) == (mat, friction, "nominal", "walk") for r in rs[6:7] if not r["fell"]]
            print(f"{mat or 'hard floor'}, friction {friction}: standing {told[0]}; {told[1]}. Walking {told[2]}; {told[3]}. "
                  f"The floor reads {min(read):.1f} to {max(read):.1f} deg off level" + (f". Forward {ahead[0]:.2f} m in 8 s" if ahead else ""))


if __name__ == "__main__":
    main()
