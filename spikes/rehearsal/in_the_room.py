"""`python -m soduck prepare` or `stage N`, or `soduck_walk.py`, as robot/stage.sh starts it, with a simulated robot on the bus and a simulated person.

rehearse.py puts this in place of the Python on the owner's PC and on the Duck. The program that runs is the one stage.sh
has put there. What is made up is only what it touches: the servos, the IMU, the soles, the gamepad, the clock and the hands.
The servos keep what is written into their lasting memory from one stage to the next, in the room's folder, and no more.
"""

import json
import math
import os
import re
import sys
import time
from pathlib import Path
from types import SimpleNamespace

ROOM, TESTS = Path(os.environ["REHEARSAL_ROOM"]), Path(os.environ["REHEARSAL_TESTS"])
sys.path[:0] = [os.getcwd(), str(TESTS)]                 # the program that was sent, then the tests' simulated bus and hands

import numpy as np  # noqa: E402
import pytest  # noqa: E402

from soduck import arm as armlib  # noqa: E402
from soduck import armprep, bus, cli, config, gamepad, library, settle, stage, stage_pi, walk  # noqa: E402
from soduck import feetech as ft  # noqa: E402
from soduck.simbus import DUTY_LOAD, SimServo  # noqa: E402
import stage_rig  # noqa: E402
import test_armprep  # noqa: E402
import test_stage_pi  # noqa: E402
import test_walk  # noqa: E402

CLOCK = os.environ.get("REHEARSAL_BY_THE_CLOCK", "")       # "": the room's own time, which stands still while the program works
if CLOCK:
    import by_the_clock  # noqa: E402
    by_the_clock.ByTheClock.wire = by_the_clock.WIRE_S if CLOCK == "slow" else 0.0
    by_the_clock.BEGAN = 0.0                              # the gamepad's samples carry this time, and walk.py's loop holds them against the computer's
OPEN = bus.open_serial

RIG = stage.Rig                                         # the real one: main() puts the room in its place

LEGS_OFF = json.loads(os.environ["REHEARSAL_LEGS_OFF"])       # rad, as the Duck's configuration has them
SIGNS, ZEROS = test_armprep.TRUE_SIGNS, test_armprep.TRUE_ZERO_DEG
ON_THE_STAND = {"left_hip_pitch": 1.2, "right_hip_pitch": -1.2, "left_knee": -1.5, "right_knee": -1.5}     # deg: the trunk a little off its place
VOLTS = {"arm": 75, "robot": 78}


# ------------------------------------------------------------------ the servos, from one stage to the next
def kept():
    path = ROOM / "servos.json"
    return json.loads(path.read_text()) if path.exists() else {}


def keep(servos):
    data = kept() | {str(s.id): bytes(s.saved).hex() for s in servos}
    (ROOM / "servos.json").write_text(json.dumps(data))


def servo(i, steps, volts):
    """Servo i as it is after its power comes on: its lasting memory, no torque, standing at `steps`."""
    s, memory = stage_rig.as_real(SimServo(i, position=int(round(steps)), Present_Voltage=volts)), kept().get(str(i))
    if memory is not None:
        s.saved = bytearray.fromhex(memory)
        s.power_cycle()
    s.true_position = float(steps)
    s.set("Present_Position", int(round(steps)))
    return s


def arm_steps(pose_deg):
    return {config.ARM_IDS[j]: ft.CENTRE + (SIGNS[j] * pose_deg.get(j, 0.0) + ZEROS[j]) * ft.STEPS_PER_TURN / 360 for j in config.ARM_IDS}


def leg_steps(legs):
    return {config.LEG_IDS[n]: ft.rad_to_steps(a + LEGS_OFF.get(n, 0.0) + math.radians(ON_THE_STAND.get(n, 0.0))) for n, a in zip(config.STUDY_LEGS, legs)}


# ------------------------------------------------------------------ the person
class Person(stage_rig.Person):
    """Does what a prompt asks. A prompt that no answer here covers is only confirmed, and listed at the end."""

    def __init__(self, port, answers, swing=None, act=None):
        super().__init__(port, answers, swing, act)
        self.plain = []

    def answer(self, text):
        print(text, flush=True)
        slip = os.environ.get("REHEARSAL_SLIP")
        if slip and slip in text:
            self.asked.append(text)
            raise KeyboardInterrupt                       # Ctrl-C, in the middle of the stage
        if not any(part in text for part in self.answers) and "Type y or n" not in text:
            self.plain.append(" ".join(text.split()))
        line = super().answer(text)
        if line:
            print(f"    [typed: {line}]", flush=True)
        return line


class Pad:
    """soduck.gamepad.Device without pygame: `latest` is what the hands press."""
    made = None

    def __init__(self, mapping=None, index=0, name=None):
        self.latest, self.name, self.stranger, Pad.made = None, name, None, self

    load_map = staticmethod(gamepad.Device.load_map)

    def start(self):
        pass

    def rumble(self, seconds=0.25):
        pass


# ------------------------------------------------------------------ the room
class Room(*([by_the_clock.ByTheClock] if CLOCK else []), stage_rig.RobotRig):
    """The rig of a stage. Everything of stage.Rig that is not a device is the program's own."""

    def __init__(self, port, person, given):
        sets, restance, data = library.load()
        super().__init__(ROOM, port, person, sets, restance, library.feet_tolerance(data))
        for name in ("config", "record", "policy", "scripts", "seller"):
            value = given.get(name) or {"config": Path.home() / "duck_config.json", "record": stage.RECORD}.get(name)
            setattr(self, name, None if value is None else Path(value).expanduser())
        self.folder, self.mapping = self.record, Path.home() / "soduck_gamepad.json"
        self.probe_s = float(os.environ.get("REHEARSAL_PROBE_S", 120))
        if os.environ.get("REHEARSAL_GATE"):
            self.gate_file = Path(os.environ["REHEARSAL_GATE"])

    def heard(self, text):
        print(text, flush=True)
        super().heard(text)

    infer = RIG.infer

    def board(self, *args, **kwargs):
        """What bus.open_serial gives: the simulated port, or by the clock a real one, at whose far end it is."""
        return OPEN(self.wired().name) if CLOCK else self.sim

    def robot(self, drive):
        """As on the Pi: upstream's walking script through soduck.walk. The hands press the gamepad between its cycles."""
        RIG.robot(self, drive)
        self.pad, self.controller, once = Pad.made, drive.controller, drive.once

        def pressed():
            self.press()
            goes_on, row = once(), (drive.controller.recorder.rows or [{}])[-1]
            self.told = list(row["command"]) if row.get("policy") and row.get("command") else [0.0, 0.0, 0.0]
            return goes_on
        drive.once = pressed
        self.body.up = lambda: settle.up_in_trunk(drive.controller.arm, self.legs())

    def legs(self):
        return np.array([ft.steps_to_rad(self.sim.servos[config.LEG_IDS[n]].true_position) - LEGS_OFF.get(n, 0.0) for n in config.STUDY_LEGS])


def devices(patch, rig, imu, soles):
    """Upstream's runtime without its hardware, and the program's own ways to the servo board and the gamepad."""
    class Imu:
        def __init__(self, *args, **kwargs):
            self.imu = SimpleNamespace(_read_register=lambda register: {0x39: 5, 0x3A: 0}[register])

        def get_data(self):
            v = np.asarray(imu(), float)
            return {"gyro": v[:3], "accelero": v[3:]}

    class Soles:
        def get(self):
            return np.array(soles())
    real = ROOM / "board"
    real.touch()
    here = os.getcwd()
    test_walk.stand_ins(patch, Path(rig.scripts).parent, Soles)
    os.chdir(here)
    patch.delitem(sys.modules, "mini_bdx_runtime.onnx_infer")                # the policy runs as on the Pi
    patch.setitem(sys.modules, "mini_bdx_runtime.raw_imu", SimpleNamespace(Imu=Imu))
    patch.setattr(bus, "find_port", lambda: str(real))
    patch.setattr(bus, "open_serial", rig.board)
    patch.setattr(gamepad, "Device", Pad)
    patch.setattr(walk, "I2C_DEVICE", str(real))
    if not CLOCK:
        patch.setattr(walk, "time", SimpleNamespace(time=lambda: rig.now, monotonic=lambda: rig.now, perf_counter=lambda: rig.now, sleep=lambda s: rig.pass_time(config.LOOP_S)))
    rig._port, rig.i2c = None, str(real)


def study_pose():
    """The legs as the blocks hold them, and the arm on its pad, its jaw shut by the hand that laid it there."""
    study = library.load()[0]["study"]
    return study.hub[:10], {n: math.degrees(a) for n, a in zip(config.ARM, study.park[10:])} | {config.JAW: config.JAW_SHUT_DEG}


def powered(port, on):
    stage_rig.switch(port, on)


def stage_1(patch, given):
    legs, _ = study_pose()
    port = stage_rig.Port([servo(i, s, VOLTS["robot"]) for i, s in leg_steps(legs).items()])        # the arm is not yet built
    powered(port, False)
    hands = test_stage_pi.Duck()
    person = Person(port, {})
    rig = Room(port, person, given)
    hands.now = lambda: rig.now
    ask, heard = person.ask, rig.heard
    person.ask = lambda text: (hands.heard(text), ask(text))[1]
    rig.heard = lambda text: (heard(text), hands.heard(text))
    devices(patch, rig, hands.imu, hands.soles)
    patch.setattr(stage_pi, "Pad", lambda: SimpleNamespace(read=hands.pad, rumble=lambda: True))
    # what only the Pi can answer: its speed, its memory, its heat and its 5 V supply
    rig.busy = lambda: lambda: {"error": None, "ran": 3000, "free_mb": [150.0], "temperature": [61.0]}
    rig.strain = lambda seconds: {"cores": 4, "ran": True, "reads": 900, "missed": 0, "status": (True, "IMU status: made up")}
    shell = rig.shell
    rig.shell = lambda *command, **kw: (0, "throttled=0x0\n") if command[0] == "vcgencmd" else shell(*command, **kw)
    return rig


def stage_2(patch, given):
    port = stage_rig.Port([servo(i, s, VOLTS["arm"]) for i, s in arm_steps({}).items()])
    powered(port, False)
    port.world = stage_rig.world()
    act, swing = test_armprep.swinger(port)
    person = Person(port, {"Release the stop (its yellow lever in)": lambda p: powered(p, True), "press the stop and leave it pressed": lambda p: powered(p, False)}, swing, act)
    rig = Room(port, person, given | {"scripts": "."})
    person.answers["rock it gently"] = stage_rig.rocks(rig)
    rig.robot = None                                     # nothing of the walking script on this PC
    patch.setattr(bus, "find_port", lambda: "the arm's own board")
    patch.setattr(bus, "open_serial", rig.board)
    rig._port = None
    rig.bus = lambda: RIG.bus(rig)
    return rig


def the_robot(patch, given, number):
    legs, pose = study_pose()
    steps = leg_steps(legs) | arm_steps(pose)
    port = stage_rig.Port([servo(i, s, VOLTS["robot"]) for i, s in steps.items()])
    powered(port, False)
    port.world = stage_rig.world(load_scale=DUTY_LOAD * 7.4 / 7.8)
    person = Person(port, {})
    rig = Room(port, person, given)
    body = rig.body
    body.feet = (True, True)
    jaw = port.servos[config.ARM_IDS[config.JAW]]

    def feet(value):
        return lambda p: (setattr(body, "feet", (value, value)), setattr(body, "carried", 25)) and "y"

    def opened():
        return SIGNS[config.JAW] * ((jaw.true_position - ft.CENTRE) * 360 / ft.STEPS_PER_TURN - ZEROS[config.JAW])

    free = jaw.step

    def shuts(dt):                                        # its own two tips stop it
        free(dt)
        if opened() < config.JAW_SHUT_DEG:
            jaw.true_position = ft.CENTRE + (SIGNS[config.JAW] * config.JAW_SHUT_DEG + ZEROS[config.JAW]) * ft.STEPS_PER_TURN / 360
            jaw.set("Present_Position", int(round(jaw.true_position)))
    jaw.step = shuts

    def cube(p):
        step, seen = jaw.step, []

        def blocked(dt):                                  # once the jaw has been open over it, the cube keeps it 3.3 degrees open
            step(dt)
            if opened() > 26:
                seen.append(1)
            if seen and opened() < 3.34:
                jaw.true_position = ft.CENTRE + (SIGNS[config.JAW] * 3.34 + ZEROS[config.JAW]) * ft.STEPS_PER_TURN / 360
                jaw.set("Present_Position", int(round(jaw.true_position)))
        jaw.step = blocked
        rig.free_jaw = lambda: setattr(jaw, "step", step)

    def walks(p):
        text = person.asked[-1]
        said = max((c for c in json.loads(rig.gate_file.read_text())["commands"] if f"walk it {c['say']} for" in text), key=lambda c: len(c["say"]))
        stick = {"x": "left_y", "y": "left_x", "yaw": "right_x"}[said["axis"]]
        body.presses[:] = [("A", {}, 0.1), (None, {}, 3.0), (None, {stick: -0.9 * said["sign"]}, said["seconds"] + 5.0)]

    person.answers |= {
        "Release the stop": lambda p: powered(p, True), "Press the stop.": lambda p: powered(p, False), "Release it again": lambda p: powered(p, True),
        "Pull both blocks": feet(False), "Set the blocks back": feet(True), "back onto its stand": feet(False),
        "Push the blocks under its feet": feet(True), "set it on its stand, the belly": feet(False), "Set the robot down on the floor template": feet(True), "on Enter the legs change their stance": feet(False), "Set it down on the floor": feet(True), "set it down on the place that you measured, clear of the mat": feet(True),
        "Let the weight hang": lambda p: setattr(p.world, "payload", 0.1), "Take the weight and its thread off": lambda p: setattr(p.world, "payload", 0.0),
        "20 mm cube into its square": cube, "The jaw opens on Enter": lambda p: rig.free_jaw() if hasattr(rig, "free_jaw") else None,
        "press A on the gamepad and let it go": walks}
    rig.on_say = {
        "Press down lightly on both feet": lambda r: setattr(body, "feet", (True, True)), "Let the stick go": lambda r: body.presses.clear(),
        "hold Y until": lambda r: body.presses.append(("Y", {}, 1.3)), "Hold B until": lambda r: body.presses.append(("B", {}, 1.3)),
        "The gamepad's link is lost": lambda r: body.presses.append(("A", {}, 0.1))}
    devices(patch, rig, rig.imu_seen, rig.soles_seen)
    return rig


def prepare(args):
    """Seven servos as they come: the follower arm's six on their own IDs, and a new one."""
    chain = [SimServo(i, position=1500 + 100 * i, Max_Temperature_Limit=80, Overload_Torque=25, Homing_Offset=5 * i) for i in range(1, 7)]
    seventh = SimServo(1, position=700)
    port = test_armprep.Recorder([])
    person = test_armprep.Person(port, test_armprep.plugs(port, chain, seventh))
    parsed = cli.parser().parse_args(args)
    parsed.port = "the arm's own board"
    code = cli.cmd_prepare(parsed, bus.Bus(port), print, person, test_armprep.waiter(port))
    keep(chain + [seventh])
    return code


def the_person_walks_it(rig, port):
    """Generator: what the hands do in a walk after stage 5 (robot/OPERATOR.md, A walk), one turn a cycle. It waits for what the page says comes next."""
    machine, body = rig.controller.machine, rig.body

    def until(what, seconds):
        end = rig.now + seconds
        while not what():
            assert rig.now < end, f"the walk hangs in {machine.mode} at {rig.now:.0f} s: {rig.told_last}"
            yield

    def press(*presses):
        body.presses.extend(presses)
        yield from until(lambda: not body.presses, 200)
    yield from until(lambda: rig.now > 2, 5)
    yield from press(("A", {}, 1.3))
    yield from until(lambda: machine.mode == "park", 10)
    body.feet, body.carried = (False, False), 25                             # the blocks pulled out
    yield from press((None, {}, 1.0), ("Y", {}, 1.3))
    yield from until(lambda: "hold Y again" in str(rig.told_last), 30)
    yield from press((None, {}, 1.0), ("Y", {}, 1.3))
    yield from until(lambda: machine.mode == "arm", 60)
    yield from press((None, {}, 3.0))
    rig.controller.lines.append("stance walking")                            # typed
    yield from until(lambda: "at the other stance's hub" in str(rig.told_last), 90)
    yield from press((None, {}, 1.0), ("X", {}, 0.1), (None, {}, 3.0), ("Y", {}, 0.1))
    yield from until(lambda: machine.mode == "walk", 60)
    for seconds in (20.0, 15.0):
        body.feet, body.carried = (True, True), 25                           # on the floor
        yield from press((None, {}, 3.0), ("A", {}, 0.1), (None, {}, 4.0), (None, {"left_y": -0.8}, seconds), (None, {}, 3.0), ("A", {}, 0.1), (None, {}, 2.0), ("Y", {}, 0.1))
        yield from until(lambda: machine.mode == "arm", 30)
        yield from press((None, {}, 3.0), ("Y", {}, 1.3))
        yield from until(lambda: machine.mode == "park", 90)
        if seconds == 20.0:                                                  # a rest on the stand, held, and another walk
            body.feet, body.carried = (False, False), 25
            yield from press((None, {}, 5.0), ("Y", {}, 1.3))
            yield from until(lambda: machine.mode == "arm", 60)
            yield from press((None, {}, 3.0), ("X", {}, 0.1), (None, {}, 3.0), ("Y", {}, 0.1))
            yield from until(lambda: machine.mode == "walk", 60)
    body.feet, body.carried = (True, True), 25                               # on its stand, the blocks under its feet
    for _ in range(2):                                                       # with a sole on something it asks first
        yield from press((None, {}, 2.0), ("B", {}, 1.3))


def a_walk(args):
    """The walking program itself, as the owner starts it: `args` go to its own main()."""
    patch = pytest.MonkeyPatch()
    rig = the_robot(patch, {"scripts": os.getcwd()}, None)
    port = rig.sim
    powered(port, True)                                                      # stage.sh has had the stop released
    rig.told_last = None

    class Walked(walk.upstream_rlwalk(Path.cwd())):
        def run(self):
            rig.pad, rig.controller, once, hands = Pad.made, self.controller, self.once, []
            rig.body.up = lambda: settle.up_in_trunk(self.controller.arm, rig.legs())
            say = self.controller.say
            self.controller.say = lambda text: (setattr(rig, "told_last", text), say(text))

            def pressed():
                if not hands:
                    hands.append(the_person_walks_it(rig, port))
                next(hands[0], None)
                rig.press()
                goes_on, row = once(), (self.controller.recorder.rows or [{}])[-1]
                rig.told = list(row["command"]) if row.get("policy") and row.get("command") else [0.0, 0.0, 0.0]
                assert rig.now < 600, f"the walk does not end: {self.controller.machine.mode}, {rig.told_last}"
                return goes_on
            self.once = pressed
            super().run()
    began, count = time.time(), Path.home() / "soduck_hours.json"
    before = json.loads(count.read_text())["walked_s"]
    code = walk.main(Walked, args)
    keep(port.servos.values())
    with open(ROOM / "seen.jsonl", "a") as f:
        f.write(json.dumps({"stage": "walk", "code": code, "simulated_s": round(rig.now, 1), "took_s": round(time.time() - began, 1), "walked_s": round(json.loads(count.read_text())["walked_s"] - before, 1), "acts": {},
                            "torque_left": [i for i, s in port.servos.items() if s.get("Torque_Enable")]}) + "\n")
    return code


def main():
    if "soduck_walk.py" in sys.argv:
        return a_walk(sys.argv[sys.argv.index("soduck_walk.py") + 1:])
    args = sys.argv[sys.argv.index("soduck") + 1:]
    if args[0] == "prepare":
        return prepare(args)
    number, patch, made = int(args[1]), pytest.MonkeyPatch(), []

    def rig(**given):
        made.append(stage_1(patch, given) if number == 1 else stage_2(patch, given) if number == 2 else the_robot(patch, given, number))
        return made[0]
    patch.setattr(stage, "Rig", rig)
    began = time.time()
    if CLOCK == "slow":
        by_the_clock.slowly()
    code = cli.main(args)
    sys.settrace(None)
    room = made[0]
    keep(room.sim.servos.values())
    torque = [i for i, s in room.sim.servos.items() if s.get("Torque_Enable")]
    prompts = [" ".join(t.split())[:300] for t in room.hands.asked]
    says = sum(bool(re.search("No Enter needed", t)) for t in room.said)
    acts = {part: any(part in t for t in room.hands.asked) for part in getattr(room.hands, "answers", {})} | {part: any(part in t for t in room.said) for part in getattr(room, "on_say", {})}
    with open(ROOM / "seen.jsonl", "a") as f:
        f.write(json.dumps({"stage": number, "code": code, "simulated_s": round(room.now, 1), "took_s": round(time.time() - began, 1), "torque_left": torque,
                            "prompts": prompts, "without_enter": says, "acts": acts, "only_confirmed": room.hands.plain}) + "\n")
    return code


if __name__ == "__main__":
    sys.exit(main())
