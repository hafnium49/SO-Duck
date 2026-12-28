"""A stage's rig in front of the simulated bus: its own clock, and a person who does what each prompt asks."""

import json
import math
import random

import numpy as np

from soduck import arm as armlib
from soduck import armprep, config, library, stage
from soduck import feetech as ft
from soduck.bus import Bus
from soduck.simbus import DUTY_LOAD, SimPort, SimServo, World
from soduck.stage_arm import friction_nm
from test_armprep import TRUE_SIGNS, TRUE_ZERO_DEG, steps_at


class Port(SimPort):
    def close(self):
        pass


class Person:
    """answers: {part of a prompt: what is typed, or a function of the port that acts and returns it}. swing: as
    test_armprep's Person, for the zeros."""

    def __init__(self, port, answers=None, swing=None, act=None):
        self.port, self.answers, self.swing, self.act, self.asked, self.line = port, dict(answers or {}), swing, act, [], ""

    def answer(self, text):
        self.asked.append(text)
        said = self.act(text) if self.act is not None else None
        if said is not None:
            return said
        for part, what in self.answers.items():
            if part in text:
                return (what(self.port) if callable(what) else what) or ""
        return "y" if "Type y or n" in text else ""

    def ask(self, text):
        return self.answer(text)

    def watch(self, text, sample, wait=None, period_s=0.02):
        self.line = self.answer(text)
        out = [sample()]
        for servo_id, steps in (self.swing(text) if self.swing and "Swing it" in text else []):
            self.port.servos[servo_id].true_position = steps
            self.port.servos[servo_id].set("Present_Position", steps)
            out.append(sample())
        out += [sample() for _ in range(5)]
        return out


def rocks(rig):
    """The hand at the gripper's tip, as stage 2 asks for it: two joints give by 0.9 degrees."""
    def hand(port):
        rig.held.run(0.3)
        for joint in ("shoulder_pitch", "shoulder_yaw"):
            port.servos[config.ARM_IDS[joint]].true_position += 10
        rig.held.run(0.1)
        return "y"
    return hand


class SimRig(stage.Rig):
    def __init__(self, tmp_path, port, person, **kwargs):
        self.now, self.said, self.sim, self.held_for, self.hold_until = 0.0, [], port, None, -1.0
        self.friction = port.world.friction_nm if port.world is not None else 0.0
        super().__init__(port="sim", config=tmp_path / "duck_config.json", record=tmp_path / "record", hands=person,
                         say=self.said.append, wait=self.pass_time, clock=lambda: self.now, **kwargs)

    old_program = staticmethod(lambda: False)       # not this PC's processes

    def pass_time(self, seconds):
        """The bus moves on. For two seconds after a prompt to hold the arm, a hand holds every joint where it is."""
        if any("keep holding" in t for t in self.hands.asked[-1:]) and self.held_for != len(self.hands.asked):
            self.held_for, self.hold_until = len(self.hands.asked), self.now + 3.0
        if self.sim.world is not None:
            self.sim.world.friction_nm = 99.0 if self.now < self.hold_until and "keep holding" in self.hands.asked[-1] else self.friction
        self.now += seconds
        while seconds > 1e-9:
            self.sim.step(min(seconds, config.LOOP_S))
            seconds -= config.LOOP_S

    def bus(self):
        if self._bus is None:
            self._bus = Bus(self.sim)
        return self._bus

    def close_bus(self):
        self._bus = None

    def verdict(self, number):
        import re
        last = [t for t in self.said if re.match(r"\s*(PASS|STOP): ", t)][-1].strip()
        files = sorted((self.record / f"stage{number}").glob(f"stage{number}_*.json"))
        return last, json.loads(files[-1].read_text())


def arm_servos(volts=75, model_deg=None, signs=TRUE_SIGNS, zeros=TRUE_ZERO_DEG):
    """The seven, prepared as armprep leaves them, standing at the model's angles given (deg), its zero pose without."""
    out = []
    for joint, i in config.ARM_IDS.items():
        _, registers = armprep.plan(joint, armprep.torque_limits())
        angle = (model_deg or {}).get(joint, 0.0)
        steps = ft.rad_to_steps(math.radians(signs[joint] * angle + zeros[joint]))
        out.append(as_real(SimServo(i, position=steps, Present_Voltage=volts, **registers)))
    return out


def as_real(servo):
    """Its readings tremble by a step, and its gears rub."""
    servo.tremble, servo.gears, servo.load_scale = random.Random(servo.id), friction_nm, DUTY_LOAD
    return servo


def world(scale=1.05, friction=0.04, load_scale=DUTY_LOAD * 7.4 / 7.5, signs=TRUE_SIGNS, zeros=TRUE_ZERO_DEG, gears=friction_nm, **more):
    """The arm's weight on its servos, with a real servo's gears: their friction holds up to half of a load (BAM m6). gears None: without."""
    return World(armlib.load_arm(), scale, friction, signs=signs, offsets={j: math.radians(d) for j, d in zeros.items()},
                 load_scale=load_scale, gears=gears, **more)


def passed(rig, number):
    progress = stage.Progress(rig.record, stage.program_digest())
    for n in range(1, number):
        progress.set_passed(n, "before")


def looked_over(rig):
    """What a fall asks for: the look, and stage 2 passed anew. Stage 3 after it is left out here (handover withdraws its pass)."""
    progress = stage.Progress(rig.record, stage.program_digest())
    if progress.fell() is not None:
        progress.data["passed"]["2"] = {"at": "after the fall"}
        progress.data["look"] = False                        # cli.cmd_inspected
        progress.save()


__all__ = ["Person", "Port", "SimRig", "arm_servos", "looked_over", "passed", "steps_at", "world"]


# ------------------------------------------------------------------ the whole robot
class Body:
    """Where the simulated robot is: its soles, its trunk, and what the hands do to it. The simulated bus knows only servos."""

    def __init__(self):
        self.carried = 0                                 # readings left in which hands turn the robot
        self.board, self.side = 0.0, 0.0                 # deg: the IMU's board turned about the vertical, and the trunk leaning to its left with the legs saying nothing
        self.horns = np.zeros(10)                       # rad: how far each leg's horn sits off its servo's middle, for a test that asks how the trunk then stands
        self.feet, self.tilt, self.n, self.pad_sample, self.presses = (False, False), 0.0, 0, None, []

    def imu(self):
        self.n += 1
        self.carried = max(0, self.carried - 1)
        a = math.radians(self.tilt)
        x, y, z = self.up() if any(self.feet) else (0.0, 0.0, 1.0)            # standing, on one sole too, the legs say how the trunk is; else the stand or a hand
        x, z = x * math.cos(a) + z * math.sin(a), z * math.cos(a) - x * math.sin(a)
        s, b = math.radians(self.side), math.radians(self.board)
        y, z = y * math.cos(s) + z * math.sin(s), z * math.cos(s) - y * math.sin(s)
        x, y = x * math.cos(b) + y * math.sin(b), y * math.cos(b) - x * math.sin(b)
        return [0.001 * math.sin(self.n), 0.5 if self.carried else 0.001 * math.sin(self.n + 1), 0.001 * math.sin(self.n + 2), 9.81 * x, 9.81 * y, 9.81 * z + 0.001 * math.sin(self.n)]

    up = staticmethod(lambda: (0.0, 0.0, 1.0))


def robot_servos(sets, volts=78, legs_off=None, **registers):
    """All seventeen: the legs at the study's hub, as the blocks hold them, the arm on its pad. legs_off: {joint: deg} by which a
    leg's own zero is off."""
    study = sets["study"]
    out = []
    for name, a in zip(config.STUDY_LEGS, study.hub[:10]):
        out.append(as_real(SimServo(config.LEG_IDS[name], position=ft.rad_to_steps(a + math.radians((legs_off or {}).get(name, 0.0))), Present_Voltage=volts,
                                    P_Coefficient=32, **registers)))
    pose = {n: math.degrees(a) for n, a in zip(config.ARM, study.park[10:])}
    return out + arm_servos(volts, pose, dict.fromkeys(config.ARM_IDS, 1), dict.fromkeys(config.ARM_IDS, 0.0))


class RobotRig(SimRig):
    """The rig of stages 3 to 6: the program's Controller on the simulated bus with a made-up IMU and soles. The walking
    script's loop itself runs in test_walk; here `once` stands for it, the policy's legs held at the hub."""

    def __init__(self, tmp_path, port, person, sets, restance, tolerance):
        super().__init__(tmp_path, port, person)
        self.body, self.loaded, self.probe_s = Body(), (sets, restance, tolerance), 0.05
        self.say = lambda text: (self.log.append((self.now, text)), self.said.append(text), self.heard(text))
        self.on_say = {}

    def heard(self, text):
        for part, act in list(self.on_say.items()):         # an act may wait for the next words
            if part in text:
                act(self)

    def infer(self):
        return lambda: None

    def robot(self, drive):
        from types import SimpleNamespace
        from soduck import settle
        from soduck.arm import FreeControl, load_arm
        from soduck.cli import saturation_data
        from soduck.controller import Controller
        from soduck.hwi import HWI
        sets, restance, tolerance = self.loaded
        arm = load_arm()
        saved = SimpleNamespace(json_config=json.loads(self.config.read_text()))
        if self.stage != 3:
            sets = {k: s.without(library.left_out(saved.json_config, k)) for k, s in sets.items()}
        hwi = HWI(duck_config=saved, bus=self.bus())
        hwi.record_electrical = True
        pad = SimpleNamespace(latest=None)
        drive.controller = Controller(hwi, sets, restance, arm=arm, free=FreeControl(arm), terminal=drive, say=drive.say, clock=lambda: self.now,
                                      settle=settle.Settle.predicted(arm, saturation_data()), feet_tolerance=tolerance, imu=self.imu_seen, level=saved.json_config.get("stage_3_up"),
                                      feet=self.soles_seen, pad=pad if self.pad_there else None, stands=library.stands(library.load()[2]))
        self.pad = pad
        self.controller = drive.controller
        self.body.up = lambda: settle.up_in_trunk(arm, np.array([ft.steps_to_rad(self.sim.servos[config.LEG_IDS[n]].true_position) for n in config.STUDY_LEGS]) - self.body.horns)
        for _, _, text in drive.controller.start_checks():
            self.say(text)

        def once():
            self.press()
            step = drive.controller.cycle(now=self.now)
            self.look(drive, step)
            self.tell(step)
            if step.policy:
                goals = drive.controller.hubs["walking"] + self.stride(step.commands)
                hwi.set_legs(goals)
                drive.controller.recorder.note(legs=[float(q) for q in goals], policy=True)
            self.pass_time(config.LOOP_S)
            return not step.halt

        drive.once = once
        drive.walker = SimpleNamespace(ahead=None)       # soduck.walk's look() is tested in test_walk.py

    pad_there, pad_gone = True, False
    looks = staticmethod(lambda hub: hub)                # what the policy would ask of the legs on held ones

    steps = staticmethod(lambda commands: any(commands[:3]))     # on which commands the policy walks

    def stride(self, commands):
        """Steps, as far as a stage can see: both hips turn to and fro, and the soles stay flat."""
        return np.radians(4.0 * math.sin(2 * math.pi * self.now / 0.54) * self.steps(commands)) * np.isin(np.arange(10), (0, 5))

    def tell(self, step):
        self.told = list(step.commands[:3]) if step.policy else [0.0, 0.0, 0.0]

    told = [0.0, 0.0, 0.0]                               # what the policy was told in the last cycle, where it ran
    read_before = None
    gyro_axes = (1.0, 1.0, 1.0)                          # what of the trunk's turning each axis of the gyro tells
    lifts_feet = (True, True)

    def imu_seen(self):
        """The trunk of a walking robot turns to and fro about every axis, and in a turn it turns that way."""
        raw = list(self.body.imu())
        v, live, self.read_before = np.array(raw, float), raw != self.read_before, raw          # a live one is never without noise
        if live and self.steps(self.told):
            v[:3] += np.array([0.3 * math.sin(2 * math.pi * self.now / 0.54 + k) for k in range(3)]) + (0.0, 0.0, 0.8 * self.told[2])
        v[:3] *= self.gyro_axes
        return v.tolist()

    def soles_seen(self):
        """One foot after the other is off the floor for a third of the stride."""
        t = self.now / 0.54 % 1.0
        up = (t < 1 / 3, 0.5 <= t < 5 / 6) if self.steps(self.told) else (False, False)
        return tuple(bool(on and not (u and may)) for on, u, may in zip(self.body.feet, up, self.lifts_feet))

    def look(self, drive, step):
        if drive.walker.ahead is not None and step.paused and not step.policy:
            drive.walker.ahead.append(list(self.looks(drive.controller.hubs["walking"])))

    def press(self):
        """The gamepad: self.body.presses holds (button or None, axes, seconds) one after the other."""
        from soduck import gamepad as gp
        axes, buttons = dict.fromkeys(gp.DEFAULT_MAP["axes"], 0.0) | {"left_trigger": -1.0, "right_trigger": -1.0}, dict.fromkeys(gp.DEFAULT_MAP["buttons"], False)
        if self.body.presses:
            name, more, left = self.body.presses[0]
            axes |= more
            if name:
                buttons[name] = True
            left -= config.LOOP_S
            self.body.presses[0] = (name, more, left)
            if left <= 0:
                self.body.presses.pop(0)
        if not self.pad_gone:
            self.pad.latest = gp.Sample(self.now, axes, buttons, (0, 0))


# ------------------------------------------------------------------ faults of a joint
STEPS_DEG = ft.STEPS_PER_TURN / 360


def _after_each_step(servo, act):
    step = servo.step

    def stepped(dt):
        step(dt)
        act()
        servo.set("Present_Position", int(round(servo.true_position)))
    servo.step = stepped


def stops_short(servo, end, by_deg):
    """Something in its way: the joint comes no nearer to `end` (steps) than by_deg, from the side where it is now."""
    side = math.copysign(1.0, servo.true_position - end)
    limit = end + side * by_deg * STEPS_DEG

    def act():
        servo.true_position = max(servo.true_position, limit) if side > 0 else min(servo.true_position, limit)
    _after_each_step(servo, act)


def gives_way(servo, by_deg):
    """Its gears slip, or its horn: from now on the joint stands by_deg from here, whatever its goal."""
    there = servo.true_position + by_deg * STEPS_DEG
    _after_each_step(servo, lambda: setattr(servo, "true_position", there))


def ignores_writes(servo):
    """It answers, and takes nothing it is told."""
    servo.write_bytes = lambda address, data: 0


def loses_one(servo, register, value):
    """One write to all of this value does not reach it. Such writes are never answered."""
    write, left, at = servo.write_bytes, [1], ft.REGISTERS[register][0]

    def lossy(address, data):
        if address == at and data[0] == value and left:
            left.clear()
            return 0
        return write(address, data)
    servo.write_bytes = lossy


def deaf_to(monkeypatch, *words):
    """The stage no longer hears the program's watch say these words. For a criterion that stands behind that watch."""
    import re
    from types import SimpleNamespace
    from soduck import drive
    real = drive.TRIPS
    monkeypatch.setattr(drive, "TRIPS", SimpleNamespace(match=lambda t: None if any(re.search(w, t) for w in words) else real.match(t)))


def switch(port, on):
    """The independent stop: every servo answers, or none; back on, each starts as after a power cycle."""
    for s in port.servos.values():
        if on and s.mute:
            s.power_cycle()
        s.mute = not on
