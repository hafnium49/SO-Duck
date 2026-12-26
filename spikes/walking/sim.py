"""The SO-Duck walking under a policy file, in MuJoCo. Simulation only: no SO-Duck has been built.

The body is put together here from public files, at every start, so a changed part shows by itself:
- legs, leg servos, feet, IMU, floor and solver settings: upstream's Open Duck Mini v2 model
  (apirrone/Open_Duck_Playground at b9be205, scene_flat_terrain.xml);
- trunk without its neck servo, mount, six-axis arm and gripper: hollow/robot.xml of this repository;
- cables, the Pi, the regulator and the lights: the point masses of spikes/handoff/handoff.json;
- the arm's servos: the STS3215 class of collision/inputs/so101.xml.
The neck and the head are gone, as on the robot.

The arm's meshes are left out: they decide no mass, and what the arm comes near to is measured with
the robot program's own guard (robot/soduck/guard.py), whose distances lie below the true ones.

The policy side is the robot program's: the same contract file (robot/soduck/policy.py), the same
centre of mass for the head inputs (robot/soduck/com.py). spikes/walking/program.py goes further and
runs the robot program itself against this model.
"""

import copy
import json
import math
import sys
import xml.etree.ElementTree as ET
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path

import mujoco
import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "robot"))
from soduck import arm as armlib  # noqa: E402
from soduck import config  # noqa: E402
from soduck.com import HeadInputs  # noqa: E402

MODEL = REPO / "hollow/robot.xml"
HANDOFF = REPO / "spikes/handoff/handoff.json"
SO101 = REPO / "collision/inputs/so101.xml"
XMLS = "playground/open_duck_mini_v2/xmls"
SIM_DT, DECIMATION, DT = 0.002, 10, 0.02
PERIOD = 27                       # control steps in one gait period (upstream's polynomial_coefficients.pkl)
ACTION_SCALE = 0.25
ACCEL_BIAS = 1.3                  # m/s^2 on the accelerometer's x: upstream's mujoco_infer.py adds it, its robot program does not
JOINTS = config.POLICY_JOINTS
HOME = np.array([.002, .053, -.63, 1.368, -.784, 0, 0, 0, 0, -.003, -.065, .635, 1.379, -.796])   # upstream's init_pos
LEG = np.array([k for k, n in enumerate(JOINTS) if n not in config.HEAD])
ARM = config.ARM + (config.JAW,)
# N m: each arm servo's Torque_Limit as the program sets it, as a share of the 19.5 kg cm it stalls at
STALL_NM = 19.5 * 0.0980665
LIMITS_NM = {name: round(row["torque_limit"] / 1000 * STALL_NM, 4) for name, row in
             json.loads((REPO / "robot/soduck/data/torque_limits.json").read_text(encoding="utf-8"))["joints"].items()}
LIMITS_NM[config.JAW] = round(config.GRIPPER_LIMITS["Torque_Limit"] / 1000 * STALL_NM, 4)
JAW_OPEN = 0.9                    # rad: the program keeps the jaw open in Walk (controller.py)
FALL_TILT_DEG, FALL_HEIGHT_M = 60.0, 0.07


@dataclass(frozen=True)
class Robot:
    """What differs from the nominal robot in a trial. Every default is the nominal one."""
    friction: float = 0.6
    equipment: bool = True            # the cables and electronics of handoff.json
    arm_kp: float = None              # N m/rad; None: the SO-101 model's servo. Given: the program's torque limits hold too
    arm_kv: float = None
    mount_flex: float = None          # N m/rad about the mount's foot, in pitch and in roll; None: rigid
    leg_voltage: float = 1.0          # share of 7.4 V: scales the leg servos' stiffness and largest torque
    leg_offset_deg: tuple = ()        # ((joint, degrees), ...): a joint that reads zero this far from its true zero
    action_delay: int = 0             # control steps between the policy's goals and the servos
    imu_delay: int = 0                # control steps by which the IMU is late
    joint_delay: int = 0              # control steps by which the joint readings are late
    accel_bias: float = ACCEL_BIAS
    noise: float = 0.0                # 1: gyro 0.05 rad/s, accelerometer 0.3 m/s^2, joints 0.01 rad, speeds 0.2 rad/s
    extra: tuple = ()                 # ((body, kg, (x, y, z) m), ...): masses added to a body
    mass_scale: tuple = ()            # ((body prefix or "arm", factor), ...)
    seed: int = 0


@dataclass(frozen=True)
class OnMat(Robot):
    """A robot that stands on a mat (mat.py) and not on the hard floor."""
    mat: str = None


def carry(name):
    """The six arm angles of a single stored posture of hollow/ (fold_waypoint, overhead, park)."""
    head, row = (REPO / "hollow" / f"{name}.csv").read_text(encoding="utf-8").split()[:2]
    values = dict(zip(head.split(","), map(float, row.split(","))))
    return np.array([values[f"{n}_rad"] for n in config.ARM])


def _servo():
    servo = ET.parse(SO101).getroot().find(".//default[@class='sts3215']")
    return dict(servo.find("joint").attrib), dict(servo.find("position").attrib)


def _point_mass(parent, name, kg, pos):
    body = ET.SubElement(parent, "body", name=name, pos=" ".join(repr(float(v)) for v in pos))
    ET.SubElement(body, "inertial", pos="0 0 0", mass=repr(float(kg)), diaginertia="1e-7 1e-7 1e-7")


def build(playground, robot=Robot()):
    """The compiled model. Nothing is written to disk."""
    folder = Path(playground) / XMLS
    files = {p.relative_to(folder).as_posix(): p.read_bytes() for p in folder.rglob("*") if p.is_file()}
    duck = ET.fromstring(files["open_duck_mini_v2.xml"])
    ours = ET.parse(MODEL).getroot()
    trunk, our_trunk = duck.find(".//body[@name='trunk_assembly']"), ours.find(".//body[@name='trunk_assembly']")

    trunk.remove(trunk.find("body[@name='neck_pitch_assembly']"))
    inertial = trunk.find("inertial")
    at = list(trunk).index(inertial)
    trunk.remove(inertial)
    trunk.insert(at, copy.deepcopy(our_trunk.find("inertial")))
    joint, position = _servo()
    for name in ("park_pad", "upper_mount"):
        body = our_trunk.find(f"body[@name='{name}']")
        if body is None:
            continue
        body = copy.deepcopy(body)
        for parent in body.iter():
            for geom in parent.findall("geom"):
                parent.remove(geom)
        for j in body.iter("joint"):
            j.attrib.update(joint)
        trunk.append(body)
    mount = trunk.find("body[@name='upper_mount']")
    if robot.mount_flex is not None:
        foot = "0 0 0.09"                         # the neck socket's rim, in the trunk's frame (hollow/BUILD.md)
        damping = 2 * 0.05 * math.sqrt(robot.mount_flex * 0.045)   # 5 % of critical for the arm's inertia about it
        inertial_at = list(mount).index(mount.find("inertial"))
        for axis, what in (("0 1 0", "pitch"), ("1 0 0", "roll")):
            mount.insert(inertial_at, ET.Element("joint", name=f"flex_{what}", type="hinge", pos=foot, axis=axis, damping=f"{damping:.4f}",
                                                 stiffness=repr(float(robot.mount_flex)), frictionloss="0", armature="0"))
    bodies = {b.get("name"): b for b in duck.iter("body")}
    if robot.equipment:
        for k, row in enumerate(json.loads(HANDOFF.read_text(encoding="utf-8"))["additions"]):
            _point_mass(bodies[row["body"]], f"equipment_{k}", row["grams"] / 1000, np.array(row["pos_mm"]) / 1000)
    for k, (body, kg, pos) in enumerate(robot.extra):
        _point_mass(bodies[body], f"extra_{k}", kg, pos)
    actuators = duck.find("actuator")
    for a in list(actuators):
        if a.get("joint") in config.HEAD:
            actuators.remove(a)
    if robot.arm_kp is not None:
        position["kp"] = repr(float(robot.arm_kp))
        position["kv"] = repr(float(robot.arm_kv or 0.0))
    for name in ARM:
        servo = dict(position)
        if robot.arm_kp is not None and name in LIMITS_NM:
            servo["forcerange"] = f"{-LIMITS_NM[name]} {LIMITS_NM[name]}"
        ET.SubElement(actuators, "position", name=name, joint=name, inheritrange="1", **servo)
    files["soduck.xml"] = ET.tostring(duck)
    scene = ET.fromstring(files["scene_flat_terrain.xml"])
    scene.find("include").set("file", "soduck.xml")
    scene.remove(scene.find("keyframe"))
    m = mujoco.MjModel.from_xml_string(ET.tostring(scene, encoding="unicode"), files)
    m.opt.timestep = SIM_DT
    m.geom("floor").friction[0] = robot.friction
    for k in range(m.nu):
        if m.actuator(k).name in JOINTS:
            m.actuator_gainprm[k, 0] *= robot.leg_voltage
            m.actuator_biasprm[k, 1] *= robot.leg_voltage
            m.actuator_forcerange[k] *= robot.leg_voltage
    if robot.mass_scale:
        inside = arm_bodies(m)
        for what, factor in robot.mass_scale:
            for b in range(1, m.nbody):
                if (b in inside) if what == "arm" else m.body(b).name.startswith(what):
                    m.body_mass[b] *= factor
                    m.body_inertia[b] *= factor
        mujoco.mj_setConst(m, mujoco.MjData(m))
    return m


def arm_bodies(m):
    """The mount and everything on it."""
    top, out = m.body("upper_mount").id, set()
    for b in range(m.nbody):
        p = b
        while p not in (0, top):
            p = m.body_parentid[p]
        if p == top:
            out.add(b)
    return out


class Sim:
    mat = None                            # what it stands on; None: the hard floor (stock.py's robot too)

    def __init__(self, playground, robot=Robot(), arm=None, jaw=JAW_OPEN):
        self.robot = robot
        self.m = build(playground, robot)
        self.d = mujoco.MjData(self.m)
        m = self.m
        act = {m.actuator(k).name: k for k in range(m.nu)}
        self.leg_act = np.array([act[JOINTS[k]] for k in LEG])
        self.arm_act = np.array([act[n] for n in ARM])
        at = lambda names, table: np.array([table[m.joint(n).id] for n in names])  # noqa: E731
        self.leg_q, self.leg_v = at([JOINTS[k] for k in LEG], m.jnt_qposadr), at([JOINTS[k] for k in LEG], m.jnt_dofadr)
        self.arm_q, self.arm_v = at(ARM, m.jnt_qposadr), at(ARM, m.jnt_dofadr)
        self.offset = np.zeros(10)
        for name, deg in robot.leg_offset_deg:
            self.offset[[JOINTS[k] for k in LEG].index(name)] = math.radians(deg)
        self.floor = m.body("floor").id
        self.feet = [m.body(n).id for n in ("foot_assembly", "foot_assembly_2")]
        self.base = m.body("base").id
        self.trunk = m.body("trunk_assembly").id
        self.mass = float(m.body_mass[1:].sum())
        self.rng = np.random.default_rng(robot.seed)
        if getattr(robot, "mat", None):
            from mat import Mat
            self.mat = Mat(self, robot.mat, robot.friction)
        self.reset(carry("fold_waypoint") if arm is None else arm, jaw)

    def reset(self, arm, jaw=JAW_OPEN, legs=None):
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        d.qpos[:7] = [0, 0, .15, 1, 0, 0, 0]
        legs = HOME[LEG] if legs is None else np.asarray(legs, float)
        d.qpos[self.leg_q], d.ctrl[self.leg_act] = legs, legs
        self.arm_goal = np.r_[arm, jaw]
        d.qpos[self.arm_q], d.ctrl[self.arm_act] = self.arm_goal, self.arm_goal
        mujoco.mj_forward(m, d)
        r = self.robot
        self.goals = deque([d.ctrl[self.leg_act].copy()] * (r.action_delay + 1), maxlen=r.action_delay + 1)
        self.imus = deque([self._imu()] * (r.imu_delay + 1), maxlen=r.imu_delay + 1)
        self.joints = deque([self._joints()] * (r.joint_delay + 1), maxlen=r.joint_delay + 1)

    # ---------------------------------------------------------------- what the robot would read
    def _imu(self):
        acc = self.d.sensor("accelerometer").data.copy()
        acc[0] += self.robot.accel_bias
        return np.r_[self.d.sensor("gyro").data, acc]

    def _joints(self):
        d = self.d
        return d.qpos[self.leg_q] - self.offset, d.qvel[self.leg_v].copy(), d.qpos[self.arm_q].copy()

    def contacts(self):
        if self.mat is not None:
            return (self.mat.press_n > 0.5).astype(float)
        hit = [False, False]
        for c in self.d.contact:
            pair = {int(self.m.geom_bodyid[c.geom1]), int(self.m.geom_bodyid[c.geom2])}
            for k, foot in enumerate(self.feet):
                hit[k] |= pair == {foot, self.floor}
        return np.array(hit, float)

    def read(self):
        """(IMU's six values, ten leg angles, ten leg speeds, seven arm angles, two foot switches), as late as the trial says."""
        imu = self.imus[0]
        legs, speeds, arm = self.joints[0]
        n = self.robot.noise
        if n:
            g = self.rng.normal
            imu = imu + n * np.r_[g(0, .05, 3), g(0, .3, 3)]
            legs, speeds = legs + n * g(0, .01, 10), speeds + n * g(0, .2, 10)
        return imu, legs, speeds, arm, self.contacts()

    # ---------------------------------------------------------------- what it is told
    def write_legs(self, goals):
        self.goals.append(np.asarray(goals, float) + self.offset)
        self.d.ctrl[self.leg_act] = self.goals[0]

    def write_arm(self, arm, jaw=None):
        self.arm_goal = np.r_[arm, self.arm_goal[6] if jaw is None else jaw]
        self.d.ctrl[self.arm_act] = self.arm_goal

    def advance(self):
        for _ in range(DECIMATION):
            if self.mat is not None:
                self.mat.step(SIM_DT)
            else:
                mujoco.mj_step(self.m, self.d)
        self.imus.append(self._imu())
        self.joints.append(self._joints())

    def settle_readings(self):
        """Every reading in the queues is of now: for a robot placed by hand. The hand carries it, so the IMU reads gravity: MuJoCo has it falling."""
        imu = np.zeros(6)
        imu[3:] = 9.81 * self.d.xmat[self.base].reshape(3, 3)[2]
        imu[3] += self.robot.accel_bias
        self.imus.extend([imu] * self.imus.maxlen)
        self.joints.extend([self._joints()] * self.joints.maxlen)

    # ---------------------------------------------------------------- the truth
    def tilt_deg(self):
        return math.degrees(math.acos(float(np.clip(self.d.xmat[self.base, 8], -1, 1))))

    def heading(self):
        r = self.d.xmat[self.base]
        return math.atan2(r[3], r[0])

    def fell(self):
        return self.tilt_deg() > FALL_TILT_DEG or self.d.qpos[2] < FALL_HEIGHT_M

    def fall_direction(self):
        """Which way the trunk's up leans in the robot's own heading."""
        up = self.d.xmat[self.base].reshape(3, 3)[:, 2]
        yaw = self.heading() if abs(up[2]) > 0.2 else 0.0
        x, y = up[0] * math.cos(yaw) + up[1] * math.sin(yaw), -up[0] * math.sin(yaw) + up[1] * math.cos(yaw)
        return ("forward" if x > 0 else "backward") if abs(x) >= abs(y) else ("left" if y > 0 else "right")

    def true_legs(self):
        return self.d.qpos[self.leg_q].copy()

    def true_arm(self):
        return self.d.qpos[self.arm_q].copy()

    def servo_share(self):
        """Each leg's and each arm servo's force as a share of its largest."""
        m, f = self.m, np.abs(self.d.actuator_force)
        limit = m.actuator_forcerange[:, 1]
        return (f / limit)[self.leg_act], (f / limit)[self.arm_act]


class Walker:
    """The policy's side: observation, action, goals. It follows the contract file (robot/soduck/policy.py)."""

    def __init__(self, session, contract, guard=None):
        self.session, self.contract = session, contract
        self.guard = guard if guard is not None else armlib.load_arm()
        self.inputs = HeadInputs(contract.head)
        self.reset()

    def reset(self):
        self.history = [np.zeros(14)] * 3
        self.target = HOME.copy()          # what the policy is told it asked for
        self.head = np.zeros(4)            # where the missing head joints are said to be
        self.phase = 0.0

    def step(self, reading, command, gait=1.0):
        imu, legs, speeds, arm, feet = reading
        c = self.contract
        if c.phase_first:
            self.phase = (self.phase + gait) % PERIOD
        angle = 2 * math.pi * self.phase / PERIOD
        # Upstream's program and mujoco_infer.py start the phase at (0, 0) before the first step; one step, no matter.
        told = self.inputs.values(self.guard, arm[:6], arm[6])
        position, speed = np.zeros(14), np.zeros(14)
        position[LEG], speed[LEG] = legs, speeds
        position[5:9] = self.head
        obs = np.concatenate([imu, command, told, position - HOME, speed * 0.05, *self.history, self.target, feet,
                              [math.cos(angle), math.sin(angle)]]).astype(np.float32)
        if not c.phase_first:
            self.phase = (self.phase + gait) % PERIOD
        action = np.asarray(self.session.run(None, {"obs": obs[None]})[0][0], float)
        self.history = [action, *self.history[:2]]
        goal = HOME + ACTION_SCALE * action
        if c.target_speed is not None:
            before = self.target.copy()
            goal = np.clip(goal, before - c.target_speed * DT, before + c.target_speed * DT)
        self.target = goal
        self.head = goal[5:9].copy()
        self.obs = obs
        return goal[LEG]


def session(path):
    import onnxruntime
    options = onnxruntime.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    return onnxruntime.InferenceSession(str(path), options, providers=["CPUExecutionProvider"])


__all__ = ["ACCEL_BIAS", "ARM", "DT", "HOME", "JAW_OPEN", "JOINTS", "LEG", "Robot", "Sim", "Walker", "arm_bodies", "build", "carry", "replace", "session"]
