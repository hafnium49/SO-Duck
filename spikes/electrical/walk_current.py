"""I_walk and I_stand: the legs' current while walking and standing, estimated in simulation (BUILD_PLAN section 4, WIRING.md).

    python spikes/electrical/walk_current.py <Open_Duck_Playground at b9be205> <BEST_WALK_ONNX_2.onnx> > spikes/electrical/walk_current.txt

Needs mujoco, numpy and onnxruntime. Nothing is trained, nothing is written outside stdout.

The walk. Upstream's Open Duck Mini v2 model (Open_Duck_Playground at b9be205, scene_flat_terrain.xml: flat floor,
friction 0.6) runs the official policy (BEST_WALK_ONNX_2.onnx of apirrone/Open_Duck_Mini at b23317a, the file the
owner's Duck runs, DESIGN appendix A) with a 2 ms step and the policy at 50 Hz. The observation, the action scale,
the motor speed limit and the gait phase are those of the Playground's mujoco_infer.py at that commit, written out
here rather than imported. Each command is held for RUN_S seconds and the first SETTLE_S are left out.

Two robots:
- the stock Duck, as upstream's model has it, with its four head servos;
- the SO-Duck, as spikes/ready-to-build/walk_arm.py builds it: the head chain made almost massless, and the trunk
  given the mass, centre and inertia of the SO-Duck trunk with its arm held rigid in a carry posture
  (hollow/robot.xml). Only the ten leg servos carry current that belongs to I_walk; the arm's is in WIRING.md's
  budget already.

From torque to current. The model's servo is a position actuator (kp 13.37, torque capped at 3.23 N m) on a joint
with damping 0.60 N m s/rad. That damping stands for the motor's back-EMF: Rhoban's BAM m6 identification gives
kt^2 / R = 0.59 (robot/tools/saturation.py). So the motor's torque at the output is the actuator's force less the
damping torque, and

    motor current     I = (actuator force - damping * speed) / kt
    duty              d = actuator force * R / (kt * V)        (the drive term of the same motor model)
    supply current        d * I, counted only while positive (a servo feeding power back is not credited)

with kt 1.2753 N m/A and R 2.7534 ohm (BAM m6) at V 7.4 V. The budget's other servo figures (WIRING.md) are motor
currents with the specification's Kt of 8 kg cm/A, an upper bound on the supply current; the same bound is given
here as "spec bound", |motor torque| / 0.7845 N m/A, and that is the figure the budget takes.
"""

import io
import pickle
import sys
from pathlib import Path

import mujoco
import numpy as np
import onnxruntime

REPO = Path(__file__).resolve().parents[2]
RUN_S, SETTLE_S = 20.0, 2.0
SIM_DT, DECIMATION = 0.002, 10
ACTION_SCALE, DOF_VEL_SCALE, MAX_MOTOR_SPEED = 0.25, 0.05, 5.24
KT_BAM, R_BAM, V = 1.2753202369175398, 2.753421214375944, 7.4
KT_SPEC = 8 * 0.0980665
LEGS = [f"{side}_{joint}" for side in ("left", "right") for joint in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle")]
HEAD = ("neck_pitch", "head_pitch", "head_yaw", "head_roll")
ARM = ("shoulder_yaw", "shoulder_pitch", "forearm_pitch", "forearm_roll", "wrist_flex", "wrist_roll")
# Commands within the policy's ranges (mujoco_infer.py): x +-0.15 m/s, y +-0.2 m/s, turn +-1.0 rad/s.
# The last is the gamepad's LB, the gait 1.3 times faster (DESIGN 5).
COMMANDS = {
    "standing, no command": ((0.0, 0.0, 0.0), 1.0),
    "forward 0.15 m/s": ((0.15, 0.0, 0.0), 1.0),
    "backward 0.15 m/s": ((-0.15, 0.0, 0.0), 1.0),
    "sideways 0.2 m/s": ((0.0, 0.2, 0.0), 1.0),
    "turning 1.0 rad/s": ((0.0, 0.0, 1.0), 1.0),
    "forward 0.15 m/s and turning 1.0 rad/s": ((0.15, 0.0, 1.0), 1.0),
    "forward 0.15 m/s, gait 1.3 times faster": ((0.15, 0.0, 0.0), 1.3),
}


class _ArraysOnly(pickle.Unpickler):
    """The gait file holds numbers and numpy arrays; refuse anything else it might name."""

    ALLOWED = {("numpy", "ndarray"), ("numpy", "dtype"), ("numpy.core.multiarray", "_reconstruct"),
               ("numpy._core.multiarray", "_reconstruct"), ("numpy.core.multiarray", "scalar"), ("numpy._core.multiarray", "scalar")}

    def find_class(self, module, name):
        if (module, name) in self.ALLOWED:
            return super().find_class(module, name)
        raise pickle.UnpicklingError(f"{module}.{name} is not allowed in the gait file")


def steps_in_period(playground):
    data = _ArraysOnly(io.BytesIO((playground / "playground/open_duck_mini_v2/data/polynomial_coefficients.pkl").read_bytes())).load()
    first = next(iter(data.values()))
    return int(first["period"] * first["fps"])


def upper_body(angles):
    """Mass (kg), centre and inertia in the trunk frame of the SO-Duck trunk with its arm held at angles (walk_arm.py's)."""
    h = mujoco.MjModel.from_xml_path(str(REPO / "hollow/robot.xml"))
    d = mujoco.MjData(h)
    for name, value in zip(ARM, angles):
        d.qpos[h.jnt_qposadr[h.joint(name).id]] = value
    mujoco.mj_forward(h, d)
    trunk = h.body("trunk_assembly").id

    def under(b, roots):
        while b > 0:
            if h.body(b).name in roots:
                return True
            b = h.body_parentid[b]
        return False

    ids = [b for b in range(h.nbody) if under(b, ("trunk_assembly",)) and not under(b, ("hip_roll_assembly", "hip_roll_assembly_2"))]
    R0, p0 = d.xmat[trunk].reshape(3, 3), d.xpos[trunk]
    m = h.body_mass[ids]
    c = (d.xipos[ids] - p0) @ R0
    M = m.sum()
    C = (m[:, None] * c).sum(0) / M
    inertia = np.zeros((3, 3))
    for b, mb, cb in zip(ids, m, c):
        Rb = R0.T @ d.ximat[b].reshape(3, 3)
        r = cb - C
        inertia += Rb @ np.diag(h.body_inertia[b]) @ Rb.T + mb * (r @ r * np.eye(3) - np.outer(r, r))
    total = float(sum(h.body_mass[b] for b in range(h.nbody)))
    return M, C, inertia, total


def carry_angles(file):
    import csv

    rows = list(csv.DictReader(open(REPO / "hollow" / file, encoding="utf-8")))
    return [float(rows[-1][j + "_rad"]) for j in ARM]


class Walk:
    def __init__(self, playground, policy, upper=None):
        self.model = mujoco.MjModel.from_xml_path(str(playground / "playground/open_duck_mini_v2/xmls/scene_flat_terrain.xml"))
        self.model.opt.timestep = SIM_DT
        self.data = mujoco.MjData(self.model)
        m = self.model
        if upper is not None:  # walk_arm.py's install()
            for name in ("neck_pitch_assembly", "head_pitch_to_yaw", "neck_yaw_assembly", "head_assembly"):
                b = m.body(name).id
                m.body_mass[b] *= 1e-3
                m.body_inertia[b] *= 1e-3
            M, C, inertia = upper
            t = m.body("trunk_assembly").id
            w, vecs = np.linalg.eigh(inertia)
            if np.linalg.det(vecs) < 0:
                vecs[:, 0] *= -1
            q = np.zeros(4)
            mujoco.mju_mat2Quat(q, vecs.ravel())
            m.body_mass[t], m.body_ipos[t], m.body_inertia[t], m.body_iquat[t] = M, C, w, q
            mujoco.mj_setConst(m, self.data)
        self.names = [m.actuator(k).name for k in range(m.nu)]
        joints = [m.joint(n).id for n in self.names]
        self.qadr = np.array([m.jnt_qposadr[j] for j in joints])
        self.vadr = np.array([m.jnt_dofadr[j] for j in joints])
        self.damping = np.array([m.dof_damping[a] for a in self.vadr])
        self.default = m.keyframe("home").ctrl.copy()
        self.policy = onnxruntime.InferenceSession(str(policy), providers=["CPUExecutionProvider"])
        self.floor = m.body("floor").id
        self.feet = (m.body("foot_assembly").id, m.body("foot_assembly_2").id)
        s = lambda name: m.sensor_adr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, name)]  # noqa: E731
        self.gyro, self.acc = s("gyro"), s("accelerometer")
        self.mass = float(m.body_subtreemass[m.body("trunk_assembly").id])

    def contacts(self):
        d, m = self.data, self.model
        out = []
        for foot in self.feet:
            hit = False
            for i in range(d.ncon):
                pair = {m.geom_bodyid[d.contact[i].geom1], m.geom_bodyid[d.contact[i].geom2]}
                if pair == {foot, self.floor}:
                    hit = True
                    break
            out.append(hit)
        return np.array(out, dtype=float)

    def run(self, command, frequency, period_steps):
        m, d = self.model, self.data
        mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
        d.ctrl[:] = self.default
        mujoco.mj_forward(m, d)
        last = [np.zeros(m.nu)] * 3
        targets = self.default.copy()
        phase_i = 0.0
        cmd = np.array([*command, 0.0, 0.0, 0.0, 0.0])
        x0 = d.qpos[:2].copy()
        rows, fell = [], None
        for step in range(round(RUN_S / SIM_DT)):
            if step % DECIMATION == 0:
                phase_i = (phase_i + frequency) % period_steps
                phase = np.array([np.cos(phase_i / period_steps * 2 * np.pi), np.sin(phase_i / period_steps * 2 * np.pi)])
                acc = d.sensordata[self.acc:self.acc + 3].copy()
                acc[0] += 1.3
                obs = np.concatenate([d.sensordata[self.gyro:self.gyro + 3], acc, cmd, d.qpos[self.qadr] - self.default,
                                      d.qvel[self.vadr] * DOF_VEL_SCALE, *last, targets, self.contacts(), phase]).astype(np.float32)
                action = self.policy.run(None, {"obs": [obs]})[0][0]
                last = [action.copy(), last[0], last[1]]
                new = self.default + action * ACTION_SCALE
                limit = MAX_MOTOR_SPEED * SIM_DT * DECIMATION
                targets = np.clip(new, targets - limit, targets + limit)
                d.ctrl[:] = targets
            mujoco.mj_step(m, d)
            up = d.xmat[m.body("trunk_assembly").id].reshape(3, 3)[2, 2]
            if fell is None and up < np.cos(np.radians(45)):
                fell = step * SIM_DT
            if step * SIM_DT >= SETTLE_S:
                force = d.actuator_force.copy()
                speed = d.qvel[self.vadr]
                motor = force - self.damping * speed  # N m at the output
                current = motor / KT_BAM
                duty = np.clip(force * R_BAM / (KT_BAM * V), -1, 1)
                supply = np.maximum(duty * current, 0.0)
                rows.append((np.abs(current), supply, np.abs(motor) / KT_SPEC, np.abs(force) >= 3.23 - 1e-6))
        travel = d.qpos[:2] - x0
        return rows, fell, travel


def summary(rows, idx):
    """Mean, RMS, 99th percentile and largest of the summed currents of the servos idx, and the time at the force cap."""
    out = {}
    for k, label in enumerate(("motor current, BAM", "supply current, BAM", "spec bound")):
        total = np.array([r[k][idx].sum() for r in rows])
        out[label] = (total.mean(), np.sqrt((total ** 2).mean()), np.percentile(total, 99), total.max())
    capped = np.array([r[3][idx] for r in rows])
    out["at cap"] = capped.mean()
    return out


def main():
    playground, policy = Path(sys.argv[1]), Path(sys.argv[2])
    period = steps_in_period(playground)
    robots = {"stock Duck": None}
    for label, file in (("SO-Duck, arm at fold_waypoint (proposed carry)", "fold_waypoint.csv"), ("SO-Duck, arm parked", "park.csv")):
        M, C, inertia, total = upper_body(carry_angles(file))
        robots[label] = ((M, C, inertia), total)
    print(f"Policy {policy.name}; {RUN_S:.0f} s per command, the first {SETTLE_S:.0f} s left out; 50 Hz policy, 2 ms step; V {V} V")
    print("Columns: summed current of the servos named, mean / RMS / 99th percentile / largest, in A; then the share of servo-samples at the 3.23 N m cap.\n")
    worst = {}
    for label, spec in robots.items():
        sim = Walk(playground, policy, None if spec is None else spec[0])
        legs = np.array([sim.names.index(n) for n in LEGS])
        head = np.array([sim.names.index(n) for n in HEAD])
        mass = f"{sim.mass:.3f} kg in the model" + ("" if spec is None else f" (hollow/robot.xml: {spec[1]:.3f} kg)")
        print(f"== {label}: {mass}")
        for name, (command, frequency) in COMMANDS.items():
            rows, fell, travel = sim.run(command, frequency, period)
            if fell is not None:
                print(f"  {name}: FELL at {fell:.1f} s")
                continue
            s = summary(rows, legs)
            line = "  ".join(f"{k} {v[0]:.2f}/{v[1]:.2f}/{v[2]:.2f}/{v[3]:.2f}" for k, v in s.items() if k != "at cap")
            print(f"  {name} (moved x {travel[0]:+.2f} m, y {travel[1]:+.2f} m): ten legs: {line}; at cap {100 * s['at cap']:.1f} %")
            if spec is None:
                s14 = summary(rows, np.r_[legs, head])
                print(f"      fourteen servos, legs and head: spec bound {s14['spec bound'][0]:.2f}/{s14['spec bound'][1]:.2f}/{s14['spec bound'][2]:.2f}/{s14['spec bound'][3]:.2f}")
            for k, v in s.items():
                if k != "at cap":
                    key = (label, "standing" if command == (0.0, 0.0, 0.0) else "walking", k)
                    worst[key] = max(worst.get(key, (0, 0, 0, 0)), v, key=lambda t: t[0])
        print()
    print("Largest mean over the commands (A), ten leg servos:")
    for (label, kind, k), v in worst.items():
        print(f"  {label}, {kind}, {k}: mean {v[0]:.2f}, RMS {v[1]:.2f}, 99th percentile {v[2]:.2f}, largest {v[3]:.2f}")


if __name__ == "__main__":
    main()
