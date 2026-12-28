"""Something breaks at a random moment of a bring-up stage: random stories of the stage commands on the simulated bus.

    python robot/tests/random_stages.py FIRST LAST [STAGE]     the seeds from FIRST up to LAST, of all stages or of one

Each story takes one of stages 2 to 6 with a person who does what each prompt asks, and breaks one thing at a moment drawn from the whole
stage. Then the person does what the STOP says: presses the stop, puts the arm and the feet where they were at the start, repairs what was
broken and gives the same command again. The rules, whatever broke and whenever:

- the command ends in PASS or in STOP, never in an error of its own, and a STOP says what to do;
- it does not pass over a fault that lasts;
- a STOP names what broke, or the person looks in the wrong place;
- when it ends, no servo holds unless the person has been told so;
- once the fault is gone the stage passes.
"""
import contextlib
import errno
import json
import random
import re
import sys
import tempfile
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
if __name__ == "__main__":
    sys.path[:0] = [str(HERE), str(HERE.parent)]

from soduck import config, stage, stage_arm  # noqa: E402
from stage_rig import looked_over, switch  # noqa: E402
import test_stage_arm as arm  # noqa: E402
import test_stage_robot as robot  # noqa: E402

SPAN_S = {2: 535, 3: 415, 4: 90, 5: 78, 6: 65}       # s of a sound stage on its own clock
ENOUGH_S = 5.0                                   # a fault that lasts and is this old when the stage ends has been met


SEEN = "    "                                    # before the STOP, in a story's line


class Broken(AssertionError):
    pass


def port_dies(rig):
    def gone(*_, **__):
        raise OSError("the USB port is gone")
    rig.sim.write = rig.sim.read = gone


def port_back(rig):
    for name in ("write", "read"):
        rig.sim.__dict__.pop(name, None)


def imu_reads(rig, what):
    def dead():
        if what == "raises":
            raise OSError("no reading")
        return [0.0] * 6
    rig.body.imu = dead


def held(servo):
    at = servo.true_position
    servo.step = lambda dt: servo.set("Present_Position", int(at))


WRITE = Path.write_text


def card(rig, full):
    """The memory card with nothing left on it, or repaired. Files that are not the record's are the test's own."""
    def no_room(self, *args, **more):
        if rig.record in self.parents:
            raise OSError(errno.ENOSPC, "No space left on device", str(self))
        return WRITE(self, *args, **more)
    Path.write_text = no_room if full else WRITE


def interrupted(rig):
    raise KeyboardInterrupt


# {what breaks: (break it, repair it, whether it lasts and has to be met)}. Each gets the rig and a servo's ID.
FAULTS = {
    "a servo is silent": (lambda r, i: setattr(r.sim.servos[i], "mute", True), lambda r, i: None, True),
    "a servo is silent for 0.3 s": (lambda r, i: (setattr(r.sim.servos[i], "mute", True), r.later(0.3, lambda: setattr(r.sim.servos[i], "mute", False))), lambda r, i: None, False),
    "a servo lets go": (lambda r, i: r.sim.servos[i].let_go(), lambda r, i: None, False),
    "a servo is hot": (lambda r, i: r.sim.servos[i].set("Present_Temperature", 68), lambda r, i: r.sim.servos[i].set("Present_Temperature", 30), True),
    "the battery is flat": (lambda r, i: [s.set("Present_Voltage", 62) for s in r.sim.servos.values()], lambda r, i: [s.set("Present_Voltage", r.volts) for s in r.sim.servos.values()], True),
    "the USB port fails": (lambda r, i: port_dies(r), lambda r, i: port_back(r), True),
    "the IMU reads zero": (lambda r, i: imu_reads(r, "zero"), lambda r, i: r.body.__dict__.pop("imu", None), True),
    "the IMU raises": (lambda r, i: imu_reads(r, "raises"), lambda r, i: r.body.__dict__.pop("imu", None), True),
    "the gamepad is gone": (lambda r, i: setattr(r, "pad_gone", True), lambda r, i: setattr(r, "pad_gone", False), False),
    "the stop is pressed": (lambda r, i: switch(r.sim, False), lambda r, i: None, True),
    "the card is full": (lambda r, i: card(r, True), lambda r, i: card(r, False), False),
    "the computer stands still for 1 s": (lambda r, i: r.stall(1.0), lambda r, i: None, False),
    "Ctrl-C": (lambda r, i: interrupted(r), lambda r, i: None, False),
    "something holds a joint": (lambda r, i: held(r.sim.servos[i]), lambda r, i: None, False),
    "the robot falls": (lambda r, i: setattr(r.body, "tilt", 70.0), lambda r, i: None, True),
}


OF_THE_ROBOT = ("the IMU reads zero", "the IMU raises", "the gamepad is gone")       # at stage 2 there is the arm alone
ON_ITS_FEET = ("the robot falls",)               # at stage 3 it is tied to its stand, and the watch for falls waits for feet on the floor


# What a STOP has to say, in itself or in what it tells to do.
NAMES = {"a servo is silent": "answer|silent", "a servo is silent for 0.3 s": "answer|silent|asked for twice|acknowledge", "a servo lets go": "torque|let go", "a servo is hot": "hot|cool",
         "the battery is flat": "battery|supply|volt", "the USB port fails": "USB", "the IMU reads zero": "IMU", "the IMU raises": "IMU",
         "the gamepad is gone": "gamepad|link", "the stop is pressed": "no servo answers", "Ctrl-C": "ended by hand", "the card is full": "nothing can be written",
         "the computer stands still for 1 s": "wait for a cycle|period",
         "something holds a joint": "touch|held|holds|rub|loose|blocked|horn|jaw|zero|slip|turn", "the robot falls": "fall|lean|level|tilt"}


# What it has to tell to do.
ADVICE = {"a servo is silent": "plug|lead", "a servo lets go": "cool", "a servo is hot": "cool", "the battery is flat": "charge|supply", "the USB port fails": "USB",
          "the gamepad is gone": "gamepad", "the robot falls": "fall|level|feet|stand"}
OF_ONE_SERVO = ("a servo is silent", "a servo lets go", "a servo is hot")


class Story:
    def __init__(self, seed, folder, number=None, fault=None):
        rng = random.Random(seed)
        self.number = number or rng.choice((2, 3, 4, 5, 6))
        self.what = fault or rng.choice([f for f in FAULTS if not (self.number == 2 and f in OF_THE_ROBOT or self.number < 4 and f in ON_ITS_FEET)])
        self.rig, self.port = arm.bench(folder) if self.number == 2 else robot.duck(folder, self.number)
        self.servo, self.at = rng.choice(list(self.port.servos)), rng.uniform(0, SPAN_S[self.number])
        self.rig.volts, self.start = 75 if self.number == 2 else 78, {i: s.true_position for i, s in self.port.servos.items()}
        if self.number == 5:
            robot.cleared(self.rig)
            self.rig.on_say["The robot does not walk yet"] = lambda r: r.hands.answers["press A on the gamepad and let it go"](None)
        self.todo, self.broke_at, self.mended = [(self.at, self.breaks)], None, False
        self.rig.later = lambda s, act: self.todo.append((self.rig.now + s, act))
        moves = self.rig.pass_time
        self.rig.stall = moves                               # no turn of the program in it

        def pass_time(seconds):
            moves(seconds)
            for due in [d for d in self.todo if d[0] <= self.rig.now]:
                self.todo.remove(due)
                due[1]()
            if self.what == "a servo is silent" and self.broke_at is not None and not self.mended:
                self.port.servos[self.servo].mute = True         # the stop and its release do not mend it
        self.rig.wait = pass_time
        self.rig.pass_time = pass_time
        self.new = dict(self.rig.__dict__)

    def breaks(self):
        if self.what in ON_ITS_FEET and not getattr(self.rig, "on_floor", None):          # not off its stand
            self.todo.append((self.rig.now + 0.5, self.breaks))
            return
        self.broke_at = self.rig.now
        self.must = FAULTS[self.what][2] or self.what == "a servo lets go" and bool(self.port.servos[self.servo].get("Torque_Enable"))
        self.before = (list(self.rig.said[-2:]), list(self.rig.hands.asked[-1:]))
        FAULTS[self.what][0](self.rig, self.servo)

    def take(self):
        self.rig.said.clear()
        code = stage.run(2, stage_arm.STEPS, self.rig) if self.number == 2 else robot.take(self.rig, self.number)
        error = self.rig.folder / "error.txt"
        if error.exists():
            text = error.read_text()
            error.unlink()
            raise Broken("the command failed by itself:\n" + text)
        last, record = self.verdict()
        if code and not record.get("do"):
            raise Broken("a STOP that says nothing to do: " + last)
        return code, last

    def verdict(self):
        if self.what != "the card is full" or self.mended or self.broke_at is None:
            return self.rig.verdict(self.number)
        last = self.rig.said[-1].strip()                         # there is no record of it
        return last, {"do": last.partition("What to do: ")[2]}

    def run(self):
        try:
            return self._run()
        finally:
            Path.write_text = WRITE

    def _run(self):
        code, last = self.take()
        if self.broke_at is None:
            self.todo.clear()
            if code:
                raise Broken("nothing broke, and yet: " + last)
            return "sound"
        home = self.what == "the battery is flat" and self.before[1] and self.rig.now - self.broke_at < 10      # as the arm parks anyway, and then all is off
        if not code and self.must and self.rig.now - self.broke_at > ENOUGH_S and not home:
            raise Broken(f"it passed over a fault that had lasted {self.rig.now - self.broke_at:.0f} s")
        holding = [i for i, s in self.port.servos.items() if s.get("Torque_Enable")]
        told = "\n".join(self.rig.said[-6:])
        if holding and not re.search(r"press the (independent )?stop|stop pressed", told, re.I):
            raise Broken(f"servos {holding} hold and nobody is told")
        words = last + self.verdict()[1].get("do", "")
        joint = next(n for n, i in config.ALL_IDS.items() if i == self.servo)
        if code and not (re.search(NAMES[self.what], words, re.I) and (self.what not in OF_ONE_SERVO or re.search(rf"\b{self.servo}\b|{joint}", words))):
            raise Broken("the STOP does not name what broke: " + last + "\n" + self.verdict()[1]["do"])
        do = self.verdict()[1].get("do", "")
        if code and self.what in ADVICE and not re.search(ADVICE[self.what], do, re.I):
            raise Broken("the STOP names it, and tells to do something else: " + last + "\n" + do)
        if code:
            self.repair()
            self.todo.clear()
            stop, (code, last) = last, self.take()
            if code and "stage 3 has not passed" in last and "run stage 3 again" in do:         # a horn may have slipped: that is what it told
                return "stopped, and stage 3 is due again" + SEEN + stop.splitlines()[0]
            if code:
                raise Broken("repaired, and yet: " + last)
            return "stopped, then passed" + SEEN + stop.splitlines()[0]
        return "passed" if not self.must else f"passed, {self.rig.now - self.broke_at:.1f} s after it"

    def repair(self):
        """What the person does. The next command is a new one: it remembers what it has written down, and nothing else."""
        for name in [n for n in self.rig.__dict__ if n not in self.new]:
            delattr(self.rig, name)
        self.rig.__dict__.update({n: v for n, v in self.new.items() if v is None or isinstance(v, (bool, str, tuple))})
        FAULTS[self.what][1](self.rig, self.servo)
        self.mended = True
        looked_over(self.rig)
        for s in self.port.servos.values():
            s.mute = True
            s.__dict__.pop("step", None)                         # nothing is between the jaws any more
        switch(self.port, True)
        for i, there in self.start.items():                      # the arm on its pad, the feet on the blocks; at stage 2 the arm upright
            self.port.servos[i].true_position = there
            self.port.servos[i].set("Present_Position", int(there))
            self.port.servos[i].set("Goal_Position", int(there))
        if self.number > 2:
            self.rig.body.feet, self.rig.body.tilt, self.rig.body.presses = (False, False), 0.0, []


def tell(seed, number=None, fault=None):
    """(what it came to, None) or (None, the story up to where a rule broke)."""
    with tempfile.TemporaryDirectory() as folder:
        story = Story(seed, Path(folder), number, fault)
        try:
            return f"stage {story.number}: {story.what}: {story.run()}", None
        except Exception as exc:
            text = str(exc) if isinstance(exc, Broken) else traceback.format_exc()
            said, asked = getattr(story, "before", (["(it had not broken yet)"], []))
            return None, "\n".join([f"seed {seed}, stage {story.number}: {story.what}, servo {story.servo}, at {story.at:.1f} s", "  " + text.replace("\n", "\n  "),
                                    "  before it broke: " + " | ".join(t.strip()[:200] for t in said), "  asked last: " + " | ".join(t.strip()[:200] for t in asked),
                                    *("  said: " + t.strip()[:240] for t in story.rig.said[-8:])])


if __name__ == "__main__":
    first, last, number = int(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else None
    counts, bad = {}, 0
    for seed in range(first, last):
        came, story = tell(seed, number)
        bad += story is not None
        print(story or f"seed {seed}, {came}", flush=True)
        what = came.split(SEEN)[0].split(": ")[-1] if came else "broken"
        counts[what] = counts.get(what, 0) + 1
    print(json.dumps(counts))
    sys.exit(bool(bad))
