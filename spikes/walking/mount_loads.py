"""What walking, and falling while walking, puts into the neck mount. Simulation only: no SO-Duck has been built.

    python spikes/walking/mount_loads.py <Open_Duck_Playground> <policy.onnx> --limits 0.12,0.15,0.8 --out loads.npz
    python hollow/walk_strength.py loads.npz            # judges them on the mount's own mesh, in the Python that has CadQuery

The falls of spikes/falls are pushed over from standing. Here the policy walks, and:

- walk: the nominal robot, the same with a mount that gives way as the printed one does, and the four with every fault at once walk the six commands for eight
  seconds, each begun at eight moments of the stride. The force and the moment that the
  trunk puts into the mount are kept at every step of the simulation, 500 times a second.
- fall: the walks in which this program's answers do not save the robot, each at twelve moments of the stride: a leg's servo that goes silent with
  a stop at once, and legs held at once when the IMU dies. When the trunk has tilted FALL_DEG, where the fall watch acts, its place, its speed and its
  goals go into the model of spikes/falls/falls.py, which has the whole robot's shape: the walking model has only the feet's. From there the legs hold,
  the arm holds at its lowered limit as the program has it, and the robot lands, on both contacts of that study.

With --vary only the robot whose mount gives way walks, with one thing about it changed at a time (VARIED): what the hours hang on.
python hollow/walk_strength.py loads.npz --walks --out hollow/walk_variants.txt judges those.

The file has loads and no path of a joint, but it comes from a private policy, so it stays out of the repository. walk_strength.txt has the results.
"""

import argparse
import sys
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

import mujoco
import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1] / "falls")]
import falls  # noqa: E402
import sim  # noqa: E402
import trials  # noqa: E402

SEAT_M = np.array([-11.17, 1.52, 154.42]) / 1000         # in the trunk's frame, about which the moments are: hollow/fine_strength.py's SEAT_CENTRE_MM
LAND_S = 1.5
LINKS = ("upper_mount", "shoulder_yaw_linkage", "shoulder_pitch_linkage", "forearm_pitch_linkage", "forearm_roll_linkage", "wrist_flex_linkage", "gripper")
STARTS = 8                                               # each walk is begun at so many moments of the stride: by one alone the hours are good to a factor of two
STEP_ROWS = 135                                          # steps of the simulation in a foot's step at upstream's gait: half of 27 cycles of ten
GIVES = trials.Robot(mount_flex=trials.MOUNT)
# What a landing hangs on, one at a time: (robot, share of the full stick, what is changed in its model). MuJoCo's time constant of a contact says how softly
# a foot lands: 0.02 s in the walking model.
VARIED = {
    "the arm parked": (GIVES, 1, dict(arm="park")), "all together 3 and the arm parked": (trials.WORST["all together 3"], 1, dict(arm="park")),
    "as above": (GIVES, 1, {}),
    "landing at 0.005 s": (GIVES, 1, dict(landing=0.005)), "landing at 0.01 s": (GIVES, 1, dict(landing=0.01)),
    "landing at 0.03 s": (GIVES, 1, dict(landing=0.03)), "landing at 0.04 s": (GIVES, 1, dict(landing=0.04)),
    "the mount damps 2 %": (GIVES, 1, dict(damping=0.4)), "the mount damps 10 %": (GIVES, 1, dict(damping=2)),
    "the mount gives half as much": (trials.Robot(mount_flex=2 * trials.MOUNT), 1, {}),
    "the mount gives twice as much": (trials.Robot(mount_flex=trials.MOUNT / 2), 1, {}),
    "the arm's servos softer": (trials.Robot(mount_flex=trials.MOUNT, arm_kp=trials.SOFT_ARM), 1, {}),
    "the stick 0.8 over": (GIVES, 0.8, {}),
    **{f"{'as designed' if name == 'gives' else name} with steps {gait} times as quick": (robot, 1, dict(gait=gait))
       for name, robot in ({"gives": GIVES} | trials.WORST).items() for gait in (1.0, 1.2)},
}


def change(m, landing=None, damping=1, arm=None, gait=None):
    """The model with softer or harder landings, or with a mount that damps more or less than its 5 %."""
    if landing is not None:
        m.geom_solref[:, 0] = landing
    for name in ("flex_pitch", "flex_roll"):
        if damping != 1:
            m.dof_damping[m.joint(name).dofadr[0]] *= damping


def wrench(m, d, mount, trunk):
    """(force N, moment N m about the seat) that the trunk puts into the mount, in the trunk's frame. As hollow/strength.py's fall_loads."""
    mujoco.mj_rnePostConstraint(m, d)
    turn = d.xmat[trunk].reshape(3, 3)
    about = d.subtree_com[m.body_rootid[mount]]
    torque, force = d.cfrc_int[mount, :3], d.cfrc_int[mount, 3:]
    seat = d.xpos[trunk] + turn @ SEAT_M
    return np.r_[turn.T @ force, turn.T @ (torque + np.cross(about - seat, force))]


def arm_wrenches(m, d, bodies):
    """(n, 6) float32: force N and moment N m that each of these bodies gets from the one before it, about its own joint and in its own frame. After wrench(),
    which has the forces worked out."""
    out = np.empty((len(bodies), 6), np.float32)
    for row, b in zip(out, bodies):
        turn, force = d.xmat[b].reshape(3, 3), d.cfrc_int[b, 3:]
        row[:3] = turn.T @ force
        row[3:] = turn.T @ (d.cfrc_int[b, :3] + np.cross(d.subtree_com[m.body_rootid[b]] - d.xpos[b], force))
    return out


class Watched(sim.Sim):
    """The walking robot, with the mount's load kept at every step, and its state when the fall watch acts."""

    def __init__(self, *args, keep, changed):
        super().__init__(*args)
        change(self.m, **changed)
        self.keep, self.loads, self.state, self.sunk = keep, [], None, []
        self.mount = self.m.body("upper_mount").id
        self.arm, self.links = [], [self.m.body(name).id for name in LINKS]

    def advance(self):
        for _ in range(sim.DECIMATION):
            mujoco.mj_step(self.m, self.d)
            if self.keep:
                self.loads.append(wrench(self.m, self.d, self.mount, self.trunk))
                self.arm.append(arm_wrenches(self.m, self.d, self.links))
                self.sunk.append(-min((c.dist for c in self.d.contact), default=0.0))
        self.imus.append(self._imu())
        self.joints.append(self._joints())
        if self.state is None and self.tilt_deg() >= falls.FALL_DEG:
            names = [self.m.joint(j).name for j in range(self.m.njnt) if self.m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE]
            self.state = dict(base=(self.d.qpos[:7].copy(), self.d.qvel[:6].copy()),
                              joints={n: (float(self.d.qpos[self.m.joint(n).qposadr[0]]), float(self.d.qvel[self.m.joint(n).dofadr[0]])) for n in names},
                              goals=dict(zip([sim.JOINTS[k] for k in sim.LEG], self.goals[0])) | dict(zip(sim.ARM, self.arm_goal)))


def land(state, timeconst):
    """The mount's loads from the moment the fall watch acts, in the model of spikes/falls: (rows of six, the last tilt in degrees)."""
    m = falls.load()
    m.geom_solref[:, 0] = timeconst
    d = mujoco.MjData(m)
    servos = falls.Servos(m, {j: min(v, falls.LOW_LIMIT) for j, v in falls.torque_limits().items()})
    servos.target = {n: float(state["goals"][n if n != "gripper" else sim.ARM[-1]]) for n in servos.names}
    d.qpos[:7], d.qvel[:6] = state["base"]
    for n in servos.names:
        d.qpos[servos.qadr[n]], d.qvel[servos.dof[n]] = state["joints"][n if n != "gripper" else sim.ARM[-1]]
    mujoco.mj_forward(m, d)
    sunk = min((c.dist for c in d.contact), default=0.0)                    # the walking model has only the feet's shape: what is in the floor already is lifted out
    d.qpos[2] -= min(sunk, 0.0)
    mount, trunk, out = m.body("upper_mount").id, m.body("trunk_assembly").id, []
    for _ in range(round(LAND_S / m.opt.timestep)):
        servos.apply(d)
        mujoco.mj_step(m, d)
        out.append(wrench(m, d, mount, trunk))
    return np.array(out), falls.tilt_deg(m, d, trunk)


def one(job):
    name, kind, trial = job
    trial, made = dict(trial), []
    changed = trial.pop("changed", {})

    def duck(spec, robot, posture, jaw, session, contract, guard):
        made.append(Watched(spec[0], robot, posture, jaw, keep=kind == "walk", changed=changed))
        return made[0], sim.Walker(session, contract, guard)
    result = trials.trial(trial | dict(duck=duck))
    r = made[0]
    if kind == "walk":
        begin = round(trial["stand_s"] / sim.SIM_DT)
        walked = slice(begin, begin + round(trial["walk_s"] / sim.SIM_DT))
        return name, result["fell"], dict(walk=np.array(r.loads[walked]), arm=np.array(r.arm[walked]), sunk=1000 * np.array([max(r.sunk[walked])]), step=np.array([round(STEP_ROWS / trial.get("gait", trials.cleared_gait(trial["spec"][1])))]))
    if r.state is None:
        return name, False, {}
    out = {contact: land(r.state, timeconst) for contact, timeconst in falls.CONTACTS.items()}
    return name, any(tilt > sim.FALL_TILT_DEG for _, tilt in out.values()), {contact: rows for contact, (rows, _) in out.items()}


def walk(spec, name, robot, kind, command, start, arm=trials.CARRY, **more):
    return f"walk; {name}, {kind}, start {start}", "walk", dict(spec=spec, robot=replace(robot, seed=start), arm=arm, command=command, stand_s=trials.begun_at(start), walk_s=8, watch_s=0.02) | more


def varied(spec):
    for name, (robot, share, changed) in VARIED.items():
        for kind, c in trials.COMMANDS.items():
            for start in range(1, STARTS + 1):
                yield walk(spec, name, robot, kind, [share * x for x in c], start, changed=changed, **{k: v for k, v in changed.items() if k in ("arm", "gait")})


def jobs(spec):
    for name, robot in ({"nominal": trials.Robot(), "the mount gives way": trials.Robot(mount_flex=trials.MOUNT)} | trials.WORST).items():
        for kind, c in trials.COMMANDS.items():
            for start in range(1, STARTS + 1):
                yield walk(spec, name, robot, kind, c, start)
    for name, job in trials.servo():
        if ", stop;" in name:
            yield f"silent servo; {name}", "fall", job | dict(spec=spec, watch_s=4)
    for name, job in trials.imu():
        if ", hold;" in name:
            yield f"dead IMU; {name}", "fall", job | dict(spec=spec, watch_s=1)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("playground")
    parser.add_argument("policy")
    parser.add_argument("--contract")
    parser.add_argument("--limits", help="largest command of the full stick: m/s ahead, m/s sideways, rad/s of turning")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--vary", action="store_true", help="only the walks of VARIED")
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    if args.limits:
        trials.set_limits(*map(float, args.limits.split(",")))
    spec = (args.playground, args.policy, args.contract)
    with Pool(args.jobs) as pool:
        done = list(pool.imap_unordered(one, list((varied if args.vary else jobs)(spec)), chunksize=4))
    # a walk that ends in a fall is not one that tires the mount, and a trial with a fault counts only if it falls
    kept = {f"{name}|{what}": rows.astype(np.float32) for name, fell, loads in done for what, rows in loads.items()
            if ("walk" in loads) != fell and not (args.vary and what == "arm")}
    np.savez_compressed(args.out, **kept)
    walks, fell = [n for n, _, _ in done if n.startswith("walk")], [n for n, f, _ in done if f]
    print(f"{len(walks)} walks, {len(done) - len(walks)} walks with a fault, {len(fell)} falls, MuJoCo {mujoco.__version__}. Simulation only.")
    print("Walks that fell, left out:", "; ".join(n for n in fell if n.startswith("walk")) or "none")


if __name__ == "__main__":
    main()
