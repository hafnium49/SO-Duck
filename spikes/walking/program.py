"""The whole robot program against the walking simulation. Simulation only.

    python spikes/walking/program.py <Open_Duck_Playground at b9be205> <Open_Duck_Mini_Runtime at c1876c5>
           <policy.onnx> [--only session,...] [--jobs N] [--out FILE.json]

What runs is the program as the Duck would run it: upstream's walking script with soduck.walk around
it, the hardware layer, the controller, the stored motions, the guard, the policy file with its
contract and clearance beside it. Replaced are the parts below them:
- the serial port: seventeen simulated servos whose joints are the MuJoCo model's (sim.py). Positions,
  readings, goals and speeds go through the servos' registers, in steps of 0.088 degree. The arm's
  servos have the program's own gain and torque limits, and report their load for its watches;
- the IMU, without the 1.3 m/s^2 that upstream's simulation adds and its robot program does not;
- the foot switches; the gamepad, whose buttons and sticks an operator below presses; the clock.
Until the servos are stiff the robot is held where it stands, as a hand or the tether would.

Scenarios:
  session     out of Park, walk forward, turn, walk back and sideways, stop, change to Arm (the settle),
              reach three stored targets and back, the last the one that leans the trunk most, walk again, park from Walk, B held: torque off.
  settle      a stop after walking, then the change to Arm, a stand and one target; eight times. And after a pause and after
              a lost gamepad, eight times each, each to another target.
  pause       A in mid-stride, eight moments of the stride, then on again.
  park        a stop after walking, then Y held: four commands, eight moments each. And the park after each other end of a
              walk: a pause, the gamepad gone and back, a flat battery, a dead IMU, and a battery that goes flat on the way to Arm.
  link        the gamepad gone in mid-stride, eight moments.
  imu         the IMU dead in mid-stride: zeros, frozen and raising, eight moments each; and dead soon
              after the first steps.
  servo       a leg servo that no longer answers, in mid-stride: it holds its last goal. Three joints, eight
              moments each. Not run unless named: some of these fall whatever the program does.
--worst runs them on four robots with every fault of trials.py at once: late goals and readings, noise, wrong
ankle zeros, a flexing mount, a low battery. --twisted: on the two whose ankles read 1 degree off in opposite
directions; --worst has them at half a degree, since legs held on twisted soles have little to stand on.
Each one fails when the robot falls, when it does not end where it should, or when the policy was on
with a dead reading for longer than a frozen IMU takes to be noticed.

--gate FILE runs stage 5 of the bring-up instead: each of its walks (GATE_WALKS), with the stick at its rim and
at its least, on the nominal robot and the four worst. With no failure it writes the file that stage 5 waits for,
robot/soduck/data/walk_gate.json: the policy by its checksum, the walks, and as limits the largest figures seen.
"""

import argparse
import json
import math
import os
import shutil
import sys
import tempfile
import types
from dataclasses import asdict, replace
from multiprocessing import get_context
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mujoco  # noqa: E402
import play as gears  # noqa: E402
import sim  # noqa: E402
from soduck import arm as armlib  # noqa: E402
from soduck import config, settle  # noqa: E402
from soduck import feetech as ft  # noqa: E402
from soduck import gamepad as gp  # noqa: E402
from soduck.simbus import SimPort, SimServo  # noqa: E402

LEG_P = 30                           # the P gain upstream's model stands for (its scripts use 30)
ARM_P = 16                           # the arm servos' P (robot/soduck/servotools.py)
NOTICED = 6                          # cycles in which a frozen IMU may reach the policy before it is noticed (0.1 s)
WALK, SIDE, TURN = 3.0, 2.0, 2.0     # s of stick
GATE_PUSHES = (0.8, 1.0)             # how far the stick is over in the walks of --gate. At 0.7 the owner's policy stands still for one of them (REPORT.md)
WENT_M_S = 0.02                       # a walk of --gate goes at least so fast where it is told. The slowest of 60 went back at 0.042
GATE_SPEED = math.floor(100 * gp.dead_zone(GATE_PUSHES[0])) / 100     # what the least of them asks for: a slower walk was not tried, and does not count
GATE_WALKS = [dict(say=say, axis=axis, sign=sign, speed=GATE_SPEED, seconds=seconds) for say, axis, sign, seconds in (
    ("forward", "x", 1, 8), ("backward", "x", -1, 5), ("sideways to its left", "y", 1, 5), ("sideways to its right", "y", -1, 5),
    ("round to its left", "yaw", 1, 5), ("round to its right", "yaw", -1, 5))]
GATE_STICKS = {"x": "left_y", "y": "left_x", "yaw": "right_x"}      # gamepad.py: each pushed the negative way for the positive walk
TILT_MORE_DEG, ARM_MORE_DEG, STOP_MORE_S = 3.0, 0.5, 0.5      # the largest of a run's 60 walks is luck: 432 more walks of the worst robots reached up to 2 deg, 0.1 deg and 0.5 s more (REPORT.md)
DELAY_MS = 60                        # added to the simulated servos' own lag, readings and goals together: no split of that fell, and some with more did (trials.py, sensor)


class Servos(SimPort):
    """The seventeen servos of a sim.Sim: registers in front, MuJoCo's joints behind."""

    def __init__(self, robot, hwi, angles):
        self.robot, self.hwi = robot, hwi
        names = {i: n for n, i in config.LEG_IDS.items()} | {i: n for n, i in config.ARM_IDS.items()}
        super().__init__([SimServo(i, position=self.steps(n, angles[n]), P_Coefficient=ARM_P if n in config.ARM_IDS else 32)
                          for i, n in names.items()])
        self.names = names
        act = {robot.m.actuator(k).name: k for k in range(robot.m.nu)}
        self.act = {i: act[n] for i, n in names.items()}
        self.q = {i: robot.m.jnt_qposadr[robot.m.joint(n).id] for i, n in names.items()}
        self.v = {i: robot.m.jnt_dofadr[robot.m.joint(n).id] for i, n in names.items()}
        self.gain, self.bias = robot.m.actuator_gainprm.copy(), robot.m.actuator_biasprm.copy()
        self.nominal_p = {i: ARM_P if n in config.ARM_IDS else LEG_P for i, n in names.items()}
        for i, n in names.items():
            if n in sim.LIMITS_NM:
                self.servos[i].set("Torque_Limit", round(1000 * sim.LIMITS_NM[n] / sim.STALL_NM))
        self.legs = [config.LEG_IDS[sim.JOINTS[k]] for k in sim.LEG]
        self.held = robot.d.qpos.copy()
        robot.settle_readings()
        self.reading = robot.read()

    def steps(self, name, angle):
        return self.hwi._arm_steps(name, angle) if name in config.ARM_IDS else ft.rad_to_steps(angle)

    def angle(self, name, steps):
        return self.hwi._arm_angle(name, steps) if name in config.ARM_IDS else ft.steps_to_rad(steps)

    def stiff(self):
        return all(self.servos[i].get("Torque_Enable") and self.servos[i].get("P_Coefficient") >= LEG_P for i in config.LEG_IDS.values())

    def step(self, dt):
        m, d = self.robot.m, self.robot.d
        for i, s in self.servos.items():
            k = self.act[i]
            share = s.get("P_Coefficient") / self.nominal_p[i] if s.get("Torque_Enable") else 0.0
            m.actuator_gainprm[k] = self.gain[k] * share
            m.actuator_biasprm[k, 1] = self.bias[k, 1] * share
            if i not in self.legs:
                d.ctrl[k] = self.angle(self.names[i], s.get("Goal_Position"))
        self.robot.write_legs([self.angle(self.names[i], self.servos[i].get("Goal_Position")) for i in self.legs])     # as late, and as far off, as the trial says
        if self.stiff():
            assert abs(dt - sim.DT) < 1e-9
            self.robot.advance()
        else:                                     # held by hand: only the arm moves
            d.qpos[:] = self.held
            for i in config.ARM_IDS.values():
                if self.servos[i].get("Torque_Enable"):
                    d.qpos[self.q[i]] = d.ctrl[self.act[i]]
            d.qvel[:] = 0
            mujoco.mj_forward(m, d)
            self.robot.settle_readings()
        self.reading = self.robot.read()
        angle, speed = dict(zip(self.legs, self.reading[1])), dict(zip(self.legs, self.reading[2]))
        arm = dict(zip([config.ARM_IDS[n] for n in sim.ARM], self.reading[3]))
        for i, s in self.servos.items():
            sign = config.ARM_SIGNS.get(self.names[i], 1) if i in config.ARM_IDS.values() else 1
            s.true_position = self.steps(self.names[i], angle[i] if i in angle else arm[i])
            s.set("Present_Position", int(s.true_position))
            s.set("Present_Velocity", int(round(sign * speed.get(i, d.qvel[self.v[i]]) * 4095 / (2 * math.pi))))
            s.set("Present_Load", int(round(1000 * d.actuator_force[self.act[i]] / sim.STALL_NM)) if i in arm else 0)


class Clock:
    """Time as the program sees it: every sleep is the rest of a cycle."""

    def __init__(self, port, operator, watch, limit_s):
        self.now, self.port, self.operator, self.watch, self.limit_s = 0.0, port, operator, watch, limit_s

    def time(self):
        return self.now

    monotonic = perf_counter = time

    def sleep(self, seconds):
        self.port.step(config.LOOP_S)
        self.now += config.LOOP_S
        self.watch()
        if self.now >= self.limit_s:
            raise Failed(f"the scenario did not end in {self.limit_s} s")
        self.operator.press(self.now)


class Failed(BaseException):
    """Past the program's own handling of an error or of Ctrl-C, which would have the robot step to a stand first."""


class Done(BaseException):
    """The scenario's end, and past the program in the same way."""


class Operator:
    """The gamepad in the hands of a scenario: a generator that yields, each cycle, what is held."""

    def __init__(self, scenario):
        self.scenario, self.latest, self.can_rumble = scenario, None, False

    def press(self, now):
        try:
            held = next(self.scenario)
        except StopIteration:
            raise Done from None
        if held is None:                          # the link is gone: the last sample ages
            return
        axes = {k: held.get(k, 0.0) for k in ("left_x", "left_y", "right_x", "right_y")} | {"left_trigger": -1.0, "right_trigger": -1.0}
        self.latest = gp.Sample(now, axes, {b: b in held for b in "ABXY"} | {"LB": "LB" in held, "RB": "RB" in held}, (0, 0))

    def rumble(self, seconds=0.25):
        pass


class Imu:
    """Upstream's Imu. Never exactly the same twice, as no real one is: that is how a frozen one is known."""

    NOISE = np.r_[np.full(3, 0.002), np.full(3, 0.02)]      # rad/s, m/s^2: about the last digit of the BNO055's

    def __init__(self, port):
        self.port, self.fault, self.last, self.rng = port, None, np.zeros(6), np.random.default_rng(1)
        self.imu = types.SimpleNamespace(_read_register=lambda register: {0x39: 5, 0x3A: 0}[register])

    def get_data(self):
        if self.fault == "raising":
            raise OSError("no answer")
        if self.fault is None:
            self.last = self.port.reading[0] + self.rng.normal(0, self.NOISE)
        value = np.zeros(6) if self.fault == "zero" else self.last
        return {"gyro": value[:3].copy(), "accelero": value[3:].copy()}


class Hardware:
    def __init__(self, *args, **kwargs):
        pass

    def __getattr__(self, name):
        return lambda *args, **kwargs: None


class Run:
    """One start of the program. What a scenario may ask of it is below."""

    def __init__(self, spec, robot, scenario, limit_s=200.0):
        playground, runtime, policy, motions = spec
        from soduck import bus as buslib
        from soduck import library, walk
        sys.argv = ["soduck_walk.py"]
        self.folder = Path(tempfile.mkdtemp(prefix="soduck-walk-"))
        scripts = self.folder / "runtime" / "scripts"
        shutil.copytree(runtime, self.folder / "runtime", ignore=shutil.ignore_patterns(".git"))
        (scripts / "imu_calib_data.pkl").write_bytes(b"")
        os.chdir(scripts)
        self.stored, _, self.data = library.load(motions)
        walking = self.stored["walking"]
        self.robot = gears.make_sim(playground, robot, walking.park[10:], 0.0)
        self.robot.reset(walking.park[10:], 0.0, legs=walking.hub[:10])
        self.robot.d.qpos[2] -= self.lowest()
        if self.robot.mat is not None:
            self.robot.d.qpos[2] -= self.robot.mat.sinks()
        mujoco.mj_forward(self.robot.m, self.robot.d)
        from soduck.hwi import HWI
        angles = dict(zip(config.STUDY_LEGS, walking.hub[:10])) | dict(zip(config.ARM, walking.park[10:])) | {config.JAW: 0.0}
        self.port = Servos(self.robot, HWI(bus=types.SimpleNamespace(sync_write=lambda *a: None)), angles)
        for name, attributes in (("rustypot", dict(feetech=Hardware)), ("mini_bdx_runtime.raw_imu", dict(Imu=type("Imu", (Imu,), {"__init__": lambda imu, *a, **k: Imu.__init__(imu, self.port)}))),
                                 ("mini_bdx_runtime.feet_contacts", dict(FeetContacts=lambda *a, **k: types.SimpleNamespace(
                                     get=lambda: self.robot.contacts().astype(bool)))),
                                 *((f"mini_bdx_runtime.{n}", {c: Hardware}) for n, c in (
                                     ("xbox_controller", "XBoxController"), ("eyes", "Eyes"), ("sounds", "Sounds"),
                                     ("antennas", "Antennas"), ("projector", "Projector")))):
            sys.modules[name] = types.SimpleNamespace(**attributes)
        buslib.open_serial = lambda *a, **k: self.port
        self.said, self.policy_cycles, self.worst_tilt, self.watched_tilt, self.dead_fed, self.turned, self.leg_off = [], 0, 0.0, 0.0, 0, 0.0, 0.0
        self.operator = Operator(scenario(self))
        self.clock = Clock(self.port, self.operator, self.watch, limit_s)
        walk.time = self.clock
        walk.I2C_DEVICE = str(motions)
        config_file = self.folder / "duck_config.json"
        figures = json.loads((sim.REPO / "robot/soduck/data/saturation.json").read_text(encoding="utf-8"))     # until stage 2 measures its own
        config_file.write_text(json.dumps({
            "joints_offsets": dict.fromkeys(config.POLICY_JOINTS, 0.0), "start_paused": True, "expression_features": {},
            "arm_signs": config.ARM_SIGNS, "arm_offsets": dict.fromkeys(config.ARM_IDS, 0.0),
            "saturation": {"max_time_s": figures["max_time_s"], "max_error_deg": {j: v["max_error_deg"] for j, v in figures["joints"].items()}}}), encoding="utf-8")
        rlwalk = walk.upstream_rlwalk(scripts)
        self.walker = rlwalk(str(policy), duck_config_path=str(config_file), serial_port=str(motions),
                             soduck={"motions": motions, "pad": self.operator, "terminal": types.SimpleNamespace(pending=lambda: []),
                                     "say": self.say, "clock": self.clock.monotonic, "hours": str(self.folder / "hours.json")})
        self.stands, still = False, self.walker.controller.still.update

        def watched(*args):
            self.stands = still(*args)
            return self.stands
        self.walker.controller.still.update = watched
        leg_off = self.walker.controller._leg_off

        def off(out):                                          # how far a held leg is off its goal while the arm moves: the program stops at LEG_OFF_DEG
            leg_off(out)
            if self.machine.mode in ("arm", "moving") and out.pose is not None and (now := self.walker.hwi.posture16()) is not None:
                self.leg_off = max(self.leg_off, float(np.degrees(np.abs(now[:10] - out.pose[:10])).max()))
        self.walker.controller._leg_off = off
        infer = self.walker.policy.infer

        def counted(obs):
            self.policy_cycles += 1
            if self.imu.fault is not None and self.walker.imu.instead is None:
                self.dead_fed += 1
            return infer(obs)
        self.walker.policy = types.SimpleNamespace(infer=counted)

    def lowest(self):
        """The lowest foot point over the floor, m."""
        m, d = self.robot.m, self.robot.d
        mujoco.mj_forward(m, d)
        floor = m.geom("floor").id
        gap = [mujoco.mj_geomDistance(m, d, floor, g, 1.0, None) for g in range(m.ngeom)
               if m.geom_bodyid[g] in self.robot.feet and m.geom_contype[g] | m.geom_conaffinity[g]]
        return min(gap)

    def say(self, text):
        self.said.append((round(self.clock.now, 2) if hasattr(self, "clock") else 0.0, text))

    def watch(self):
        self.worst_tilt = max(self.worst_tilt, self.robot.tilt_deg())
        if hasattr(self, "walker"):
            fall = self.walker.controller.fall
            self.watched_tilt = max(self.watched_tilt, fall.tilt_deg() or 0.0)
            if not fall.fallen:                                # what the watch leaves out as garbage (GYRO_MOST) must be more than this
                self.turned = max(self.turned, float(np.abs(self.robot.d.sensor("gyro").data).max()))
        if self.robot.fell():
            raise Failed(f"fell {self.robot.fall_direction()} at {self.clock.now:.2f} s")

    def run(self):
        try:
            self.walker.run()
            failure = None
        except Done:
            failure = None
        except (Failed, RuntimeError) as exc:
            failure = str(exc)
        finally:
            os.chdir("/")
            shutil.rmtree(self.folder)
        if failure is None and self.dead_fed > NOTICED:
            failure = f"the policy got a dead reading in {self.dead_fed} cycles"
        return dict(failure=failure, seconds=round(self.clock.now, 1), mode=self.machine.mode, tilt_deg=round(self.worst_tilt, 1), fall_watch_deg=round(self.watched_tilt, 1),
                    turned_rad_s=round(self.turned, 1), leg_off_deg=round(self.leg_off, 1),
                    policy_s=round(self.policy_cycles * config.LOOP_S, 1), notes=getattr(self, "notes", {}),
                    said=self.said if failure else None)

    # ---------------------------------------------------------------- for the scenarios
    @property
    def machine(self):
        return self.walker.controller.machine

    @property
    def imu(self):
        return self.walker.imu.source

    def feet(self):
        """Where the two feet are, m."""
        return np.array([self.robot.d.xpos[b][:2] for b in self.robot.feet])

    def place(self):
        d = self.robot.d
        return np.r_[d.qpos[:2], self.robot.heading()]

    def volts(self, volts):
        """What every servo reads as its supply. Their strength stays: the walk's end is tried here, not a weak battery."""
        for servo in self.port.servos.values():
            servo.set("Present_Voltage", round(10 * volts))

    def hold(self, seconds, **held):
        for _ in range(round(seconds / config.LOOP_S)):
            yield held

    def tap(self, button):
        yield from self.hold(0.1, **{button: 1})
        yield from self.hold(0.2)

    def until(self, what, condition, seconds=20.0):
        for _ in range(round(seconds / config.LOOP_S)):
            if condition():
                return
            yield {}
        raise Failed(f"waited {seconds} s for {what}; mode {self.machine.mode}, last said {self.said[-3:]}")


# ------------------------------------------------------------------ the scenarios
def to_walk(run, look=False):
    """From the pad to the policy standing. look: before the policy has the legs it runs on the readings for three seconds, as stage 5
    has it do, and run.ahead is how far its goals were from the legs' posture at most, deg."""
    machine = run.machine
    yield from run.hold(0.5)
    yield from run.hold(1.1, A=1)                              # A held: start
    yield from run.until("a start in Park", lambda: machine.mode == "park")
    yield from run.hold(1.5)                                   # low stiffness first
    yield from run.hold(1.1, Y=1)
    yield from run.until("the hub", lambda: machine.mode == "arm" and machine.hold is not None)
    yield from run.tap("X")                                    # the jaw opens
    yield from run.until("the open jaw", lambda: run.walker.hwi.jaw() > 0.87)
    yield from run.tap("Y")
    yield from run.until("Walk", lambda: machine.mode == "walk")
    yield from run.hold(0.3)
    if look:
        run.walker.ahead = []
        yield from run.hold(3.0)
        goals, run.walker.ahead = np.array(run.walker.ahead), None
        run.ahead = float(np.degrees(np.abs(goals - run.walker.controller.hubs["walking"]).max()))
    yield from run.tap("A")
    yield from run.until("the policy", lambda: not machine.held)


def standing(run):
    """Until the program itself says that the robot stands still, and has read its soles: before that it walks nowhere."""
    return run.until("a stand", lambda: run.stands and run.walker.controller.raw is not None)


def stick(run, seconds, **sticks):
    """A stick held, then a stop: (forward, left, turned) in metres and degrees."""
    a = run.place()
    yield from run.hold(seconds, **sticks)
    yield from run.hold(0.2)
    yield from standing(run)
    b = run.place()
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[:2] - a[:2]
    turned = math.degrees((b[2] - a[2] + math.pi) % (2 * math.pi) - math.pi)
    return [round(float(v), 3) for v in (dx * c + dy * s, -dx * s + dy * c, turned)]


def to_the_hub(run):
    machine = run.machine
    yield from run.hold(0.5)
    feet = run.feet()
    yield from run.tap("Y")
    yield from run.until("Arm at the hub", lambda: machine.mode == "arm" and np.abs(machine.hold - machine.hub).max() < 1e-6)
    yield from run.hold(0.5)
    run.notes["feet slid in the settle, mm"] = round(1000 * float(np.linalg.norm(run.feet() - feet, axis=1).max()), 1)


def reach(run, name):
    """The selected stored target and back."""
    machine = run.machine
    end = machine.library["hub_to_" + name].postures[-1]
    yield from run.tap("A")
    yield from run.until(f"target {name}", lambda: machine.mode == "arm" and np.abs(machine.hold - end).max() < 1e-6, 60.0)
    yield from run.hold(0.3)
    run.notes[f"target {name}, tilt deg"] = round(run.robot.tilt_deg(), 1)
    yield from run.tap("A")
    yield from run.until("the hub again", lambda: machine.mode == "arm" and np.abs(machine.hold - machine.hub).max() < 1e-6, 60.0)
    yield from run.hold(0.3)


def session(run):
    machine, notes = run.machine, {}
    run.notes = notes
    yield from to_walk(run)
    yield from standing(run)
    notes["forward"] = yield from stick(run, WALK, left_y=-1.0)
    notes["turn left"] = yield from stick(run, TURN, right_x=-1.0)
    notes["backward"] = yield from stick(run, SIDE, left_y=1.0)
    notes["right"] = yield from stick(run, SIDE, left_x=1.0)
    yield from to_the_hub(run)
    a = run.feet()
    notes["lean at the hub, deg"] = round(run.robot.tilt_deg(), 1)
    yield from run.tap("RB")                                   # stored motions
    arm = armlib.load_arm()
    leans = [-settle.up_in_trunk(arm, machine.library["hub_to_" + n].postures[-1][:10])[2] for n in machine.targets]
    for selected in (0, len(machine.targets) // 3, int(np.argmax(leans))):
        while machine.selected != selected:
            yield {}
            machine.selected = (machine.selected + 1) % len(machine.targets)    # the d-pad, without its thirty presses
        yield from reach(run, machine.targets[selected])
    notes["feet slid in Arm, mm"] = round(1000 * float(np.linalg.norm(run.feet() - a, axis=1).max()), 1)
    yield from run.tap("X")
    yield from run.until("the open jaw", lambda: run.walker.hwi.jaw() > 0.87)
    yield from run.tap("Y")
    yield from run.until("Walk again", lambda: machine.mode == "walk")
    yield from run.hold(0.3)
    yield from run.tap("A")
    yield from standing(run)
    notes["forward again"] = yield from stick(run, WALK, left_y=-1.0)
    yield from run.hold(1.1, Y=1)                              # Y held: park
    yield from run.until("Park", lambda: machine.mode == "park")
    yield from run.hold(1.0)
    notes["tilt parked, deg"] = round(run.robot.tilt_deg(), 1)
    if min(notes["forward"][0], notes["forward again"][0]) < 0.2 * run.walker.controller.limits.x[1] / 0.15:      # half of what upstream's 0.15 m/s would give
        raise Failed(f"walked too little: {notes}")
    yield from run.hold(1.3, B=1)
    if run.robot.contacts().all():                             # it stands on its feet: the program asks for a hand on it, and for B again
        yield from run.hold(0.5)
        yield from run.hold(1.3, B=1)
    raise Failed("B held in Park did not end the program")


def in_stride(run, moment, **sticks):
    yield from to_walk(run)
    yield from standing(run)
    yield from run.hold(2.0 + moment * 27 / 8 * config.LOOP_S, **sticks)


def held_and_steady(run):
    yield from run.until("the legs held", lambda: run.machine.held, 5.0)
    count = run.policy_cycles
    yield from run.hold(2.0)
    if run.policy_cycles != count:
        raise Failed("the policy came on by itself")


def walks_on(run):
    yield from run.tap("A")
    again = yield from stick(run, 2.0, left_y=-1.0)
    run.notes = {"on again": again}
    if again[0] < 0.1 or run.machine.mode != "walk":
        raise Failed(f"it did not walk on: {again}, mode {run.machine.mode}")


STICKS = {"forward": dict(left_y=-1.0), "backward": dict(left_y=1.0), "left": dict(left_x=-1.0), "turn right": dict(right_x=1.0)}


def ends(run, moment, kind, end):
    """A walk and its end: the stick let go, or one of ENDS. Then a second more."""
    yield from in_stride(run, moment, **STICKS[kind])
    if end == "a pause":
        yield from run.hold(0.1, A=1, **STICKS[kind])
    elif end == "a lost link":
        for _ in range(100):
            yield None
        yield from run.tap("A")                                # brings the link back
    elif end == "a flat battery":
        run.volts(6.3)
        yield from run.until("the walk ended by itself", lambda: run.machine.paused, 15.0)
    elif end == "a dead IMU":
        run.imu.fault = "frozen"
        yield from run.hold(0.5, **STICKS[kind])
    if end in (None, "a battery flat on the way to Arm"):
        yield from run.hold(0.2)
        yield from standing(run)
    else:
        yield from run.until("the legs held", lambda: run.machine.held)
    yield from run.hold(1.0)


def settles(moment, kind, end=None, target=0):
    """The end of a walk, then Arm: from where the policy stopped to the hub, three seconds there, and one target."""
    def scenario(run):
        run.notes = {}
        yield from ends(run, moment, kind, end)
        yield from to_the_hub(run)
        run.notes["lean at the hub, deg"] = round(run.robot.tilt_deg(), 1)
        yield from run.hold(3.0)
        run.notes["and three seconds later"] = round(run.robot.tilt_deg(), 1)
        yield from run.tap("RB")
        while run.machine.selected != target:
            yield {}
            run.machine.selected = (run.machine.selected + 1) % len(run.machine.targets)
        yield from reach(run, run.machine.targets[target])
    return scenario


ENDS = "a pause", "a lost link", "a flat battery", "a dead IMU", "a battery flat on the way to Arm"


UPRIGHT_DEG = 5.0                        # the policy stands at 15


def parks(moment, kind, end=None):
    """The end of a walk, then Y held: from where the policy stopped to the pad."""
    def scenario(run):
        yield from ends(run, moment, kind, end)
        run.notes = {"tilt at the end of the walk, deg": round(run.robot.tilt_deg(), 1)}
        if end == "a battery flat on the way to Arm":           # nobody presses Y: it parks by itself
            yield from run.tap("Y")
            run.volts(6.3)
        else:
            yield from run.hold(1.1, Y=1)
        yield from run.until("Park", lambda: run.machine.mode == "park", 40.0)
        yield from run.hold(1.0)
        run.notes["tilt parked, deg"] = round(run.robot.tilt_deg(), 1)
        if run.notes["tilt parked, deg"] > UPRIGHT_DEG:
            raise Failed("it parked leaning, as the policy stands, and not by the hub")
    return scenario


def pause(moment, kind):
    def scenario(run):
        yield from in_stride(run, moment, **STICKS[kind])
        yield from run.hold(0.1, A=1, **STICKS[kind])
        yield from run.hold(0.5, **STICKS[kind])               # the stick is still held
        yield from held_and_steady(run)
        yield from walks_on(run)
    return scenario


def link(moment, kind):
    def scenario(run):
        yield from in_stride(run, moment, **STICKS[kind])
        for _ in range(100):
            yield None
        yield from held_and_steady(run)
        yield from run.tap("A")                                # brings the link back, and nothing else
        if not run.machine.held:
            raise Failed("the press that restored the link started the policy")
        yield from walks_on(run)
    return scenario


def imu(moment, kind, fault, soon=False):
    def scenario(run):
        if soon:
            yield from to_walk(run)
            for _ in range(200):                                    # the stick held from the start: it sets off once its soles are read
                if any((run.walker.controller.last_walk or (0,))[:3]):
                    break
                yield STICKS[kind]
            yield from run.hold(0.5 + moment * 27 / 8 * config.LOOP_S, **STICKS[kind])
        else:
            yield from in_stride(run, moment, **STICKS[kind])
        run.imu.fault = fault
        yield from run.hold(0.5, **STICKS[kind])
        yield from held_and_steady(run)
        yield from run.tap("A")
        yield from run.hold(0.5)
        if not run.machine.held:
            raise Failed("it walks with a dead IMU")
    return scenario


HAND_S = 3.0                             # s: a person beside the robot has it by its body


def servo(moment, kind, joint):
    def scenario(run):
        yield from in_stride(run, moment, **STICKS[kind])
        run.port.servos[config.LEG_IDS[joint]].mute = True
        yield from run.hold(0.5, **STICKS[kind])
        if run.machine.paused:
            raise Failed("it stopped on a silent leg servo")
        yield from run.hold(HAND_S - 0.5)                       # it steps on until a hand has it: no hand here, so this is all it shows
    return scenario


def gate_walk(k, push):
    """One of stage 5's walks and its stop, read as stage 5 reads them. push: how far the stick is over."""
    from soduck import stage_robot
    from soduck.stage_robot import walk_figures
    walk = GATE_WALKS[k]

    def scenario(run):
        controller = run.walker.controller
        yield from to_walk(run, look=True)
        yield from run.hold(3.0)                               # the stand: the soles are read before it walks
        a = run.place()
        yield from run.hold(walk["seconds"], **{GATE_STICKS[walk["axis"]]: -walk["sign"] * push})
        yield from run.until("the command at zero", lambda: not any(controller.recorder.rows[-1]["walk"][:3]), 1.0)
        start = run.clock.now
        yield from run.until("a stand", lambda: controller.still.standing)
        rows = [r for r in controller.recorder.rows if r.get("policy")]
        told = stage_robot.on_command_rows(rows, controller, walk)
        run.notes = walk_figures(rows, controller.saturation.torque_limits) | {
            "stop_s": round(run.clock.now - start, 2), "moved_m": [round(float(v), 2) for v in run.place() - a],
            "look_ahead_deg": round(run.ahead, 1), "stood_s": round(stage_robot.stood_s(told), 2)} | {k: round(v, 2) for k, v in stage_robot.steps_of(told).items()}
        if len(told) * sim.DT < 0.95 * walk["seconds"]:
            raise Failed(f"only {len(told) * sim.DT:g} s of the walk were on the command")
        if run.notes["stood_s"] > stage_robot.STOOD_S:
            raise Failed(f"the policy stood still for {run.notes['stood_s']:g} s of the walk: a command too small for it")
        if run.notes["lifts"] < stage_robot.LIFTS_S * walk["seconds"] or run.notes["gyro_rad_s"] < stage_robot.GYRO_RAD_S:
            raise Failed(f"a foot left the floor {run.notes['lifts']} times, and about one axis the trunk turned by {run.notes['gyro_rad_s']:g} rad/s")
        went = run.notes["turned_deg"] / 1000 if walk["axis"] == "yaw" else run.notes["moved_m"]["xy".index(walk["axis"])]
        if not walk["sign"] * went > (stage_robot.TURNED_DEG_S / 1000 if walk["axis"] == "yaw" else WENT_M_S) * walk["seconds"]:
            raise Failed(f"it did not go where it was told: {run.notes['moved_m']} m and rad, turned by {run.notes['turned_deg']:g} deg")
        yield from run.hold(1.0)
    return scenario


def stage_5(spec, args):
    """GATE_WALKS on the nominal robot and the worst ones, and the file that stage 5 waits for."""
    from trials import SOFT_ARM, WORST
    robots = {"nominal": sim.Robot(accel_bias=0.0, arm_kp=SOFT_ARM)} | WORST
    if args.mat:
        robots = {n: sim.OnMat(**{**asdict(r), "friction": 0.8}, mat=args.mat) for n, r in robots.items()}
    todo = [(f"{walk['say']}, the stick {push:g} over; {r}", (spec, robot, ("gate_walk", (k, push))))
            for r, robot in robots.items() for k, walk in enumerate(GATE_WALKS) for push in GATE_PUSHES]
    with get_context("spawn").Pool(args.jobs, maxtasksperchild=1) as pool:
        found = dict(zip([name for name, _ in todo], pool.imap(one, [job for _, job in todo])))
    failed = [name for name, r in found.items() if r["failure"]]
    for name, r in found.items():
        print(f"{name}: {r['failure'] or 'passes'}; {json.dumps(r['notes'])}")
    print(f"{len(found)} of stage 5's walks, {len(failed)} failures")
    if args.out:
        args.out.write_text(json.dumps(found, indent=1) + "\n", encoding="utf-8")
    if args.mat:
        return int(bool(failed))                               # the file is of the hard floor
    if failed:
        args.gate.unlink(missing_ok=True)                      # one of an earlier run would clear what has just failed
        return 1
    args.gate.write_text(json.dumps(limits([r["notes"] for r in found.values()], spec), indent=1) + "\n", encoding="utf-8")
    print(f"written: {args.gate}")
    return 0


def limits(seen, spec):
    """walk_gate.json, from the figures of the walks."""
    import hashlib

    def up(values, step):
        return round(math.ceil(max(values) / step - 1e-9) * step, 3)
    from soduck import policy as policylib
    cleared = policylib.load_cleared(spec[2], policylib.load(spec[2]))
    return dict(policy_sha256=hashlib.sha256(Path(spec[2]).read_bytes()).hexdigest(), contract_sha256=policylib.load(spec[2]).file_sha256,
                model_sha256=policylib.digest(sim.MODEL),
                tilt_deg_max=up([s["tilt_deg"] for s in seen], 1.0) + TILT_MORE_DEG,
                look_ahead_deg_max=up([1.5 * s["look_ahead_deg"] for s in seen], 1.0),
                arm_error_deg_max={j: up([s["arm_error_deg"][j] for s in seen], 0.5) + ARM_MORE_DEG for j in config.ARM},
                seconds_at_limit_max=max(0.1, up([t for s in seen for t in s["at_limit_s"].values()], 0.1)),
                walked_at={k: getattr(cleared, k) for k in ("x", "y", "yaw", "gait")}, delay_ms_max=DELAY_MS, stop_s_max=round(up([s["stop_s"] for s in seen], 0.1) + STOP_MORE_S, 3), commands=GATE_WALKS,
                source=f"spikes/walking/program.py --gate: the largest figures of {len(seen)} walks, {TILT_MORE_DEG:g} deg more for the tilt, {ARM_MORE_DEG:g} deg for the arm, {STOP_MORE_S:g} s for the stop and half as much again for the look ahead. Simulation only")


def scenarios(only):
    jobs = {"session": {"session": ("session", ())}}
    kinds = list(STICKS)
    jobs["pause"] = {f"pause, {kinds[k % 4]}, moment {k}": ("pause", (k, kinds[k % 4])) for k in range(8)}
    jobs["settle"] = {f"settle, {kinds[k % 4]}, moment {k}": ("settles", (k, kinds[k % 4])) for k in range(8)}
    jobs["settle"] |= {f"settle after {end}, {kinds[(k + j) % 4]}, moment {k}, target {(8 * j + k) * 3}": ("settles", (k, kinds[(k + j) % 4], end, (8 * j + k) * 3))
                       for j, end in enumerate(ENDS[:2]) for k in range(8)}
    jobs["park"] = {f"park, {kind}, moment {k}": ("parks", (k, kind)) for kind in kinds for k in range(8)}
    jobs["park"] |= {f"park after {end}, {kinds[(k + j) % 4]}, moment {k}": ("parks", (k, kinds[(k + j) % 4], end)) for j, end in enumerate(ENDS) for k in range(8)}
    jobs["link"] = {f"link lost, {kinds[(k + 1) % 4]}, moment {k}": ("link", (k, kinds[(k + 1) % 4])) for k in range(8)}
    jobs["imu"] = {f"IMU {f}, {kinds[(k + j) % 4]}, moment {k}": ("imu", (k, kinds[(k + j) % 4], f))
                   for j, f in enumerate(("zero", "frozen", "raising")) for k in range(8)}
    jobs["imu"] |= {f"IMU {f} soon after the first steps, {kinds[k]}": ("imu", (2 * k, kinds[k], f, True))
                    for f in ("zero", "frozen") for k in range(4)}
    jobs["servo"] = {f"{joint} silent, {kinds[(k + j) % 4]}, moment {k}": ("servo", (k, kinds[(k + j) % 4], joint))
                     for j, joint in enumerate(("left_hip_pitch", "left_knee", "left_ankle")) for k in range(8)}
    return [(family, name, what) for family in only for name, what in jobs[family].items()]


def one(job):
    spec, robot, (what, args) = job
    sys.stdout = open(os.devnull, "w")                         # upstream's script prints as it runs
    try:
        return Run(spec, robot, globals()[what](*args) if args else globals()[what]).run()
    except Failed as exc:                                      # not an Exception: the pool would wait for its answer for ever
        raise RuntimeError(f"{what}: {exc}") from None


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("playground", type=Path)
    p.add_argument("runtime", type=Path)
    p.add_argument("policy", type=Path)
    p.add_argument("--motions", type=Path, default=sim.REPO / "robot/soduck/data/motions.json")
    p.add_argument("--only", default="session,settle,pause,park,link,imu")
    p.add_argument("--worst", action="store_true", help="on four robots with every fault at once (reach.py's), not the nominal one")
    p.add_argument("--twisted", action="store_true", help="on the two of them with twice the twist between the ankles")
    p.add_argument("--play", type=float, default=0.0, help="degrees of play in every servo's gears (play.py)")
    p.add_argument("--seed", type=int, help="of the noise in the readings, in place of each robot's own")
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--out", type=Path)
    p.add_argument("--gate", type=Path)
    p.add_argument("--mat", help="stage 5's walks on one of mat.py's mats, and no file")
    args = p.parse_args()
    spec = tuple(str(v.resolve()) for v in (args.playground, args.runtime, args.policy, args.motions))
    if args.gate or args.mat:
        return stage_5(spec, args)
    from trials import SOFT_ARM
    robots = {"nominal": sim.Robot(accel_bias=0.0, arm_kp=SOFT_ARM)}
    if args.worst or args.twisted:
        import reach as reaches
        robots = reaches.OFF if args.twisted else {n: r for n, r in reaches.ROBOTS.items() if n.startswith("all together")}
    robots = {n: gears.loosened(r if args.seed is None else replace(r, seed=args.seed), args.play) for n, r in robots.items()}
    todo = [(f, f"{name}; {r}", (spec, robot, what)) for r, robot in robots.items() for f, name, what in scenarios(args.only.split(","))]
    out = {}
    with get_context("spawn").Pool(args.jobs, maxtasksperchild=1) as pool:      # the program's modules are patched: a process each
        for (f, name, _), result in zip(todo, pool.imap(one, [t[2] for t in todo])):
            out[name] = result
            if result["failure"] or f == "session":
                print(f"{name}: {result['failure'] or 'passes'}; {json.dumps(result['notes'])}")
            last = None
            for t, text in result.pop("said") or ():
                if text != last:
                    print("   ", t, text)
                last = text
    failures = sum(bool(r["failure"]) for r in out.values())
    print(f"{len(out)} runs of the program, {failures} failures; the fall watch read at most "
          f"{max(r['fall_watch_deg'] for r in out.values())} of its 35 deg")
    if args.out:
        args.out.write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    return int(failures > 0)


if __name__ == "__main__":
    sys.exit(main())
