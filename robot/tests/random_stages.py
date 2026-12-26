"""Something breaks at a random moment of a bring-up stage: random stories of the stage commands on the simulated bus.

    python robot/tests/random_stages.py FIRST LAST [STAGE]     the seeds from FIRST up to LAST, of all stages or of one

Each story takes one of stages 3 to 6 with a person who does what each prompt asks, and breaks one thing at a moment drawn from the whole
stage. Then the person does what the STOP says: presses the stop, lays the arm on its pad, sets the feet on the blocks, repairs what was
broken and gives the same command again. The rules, whatever broke and whenever:

- the command ends in PASS or in STOP, never in an error of its own, and a STOP says what to do;
- it does not pass over a fault that lasts;
- when it ends, no servo holds unless the person has been told so;
- once the fault is gone the stage passes.
"""
import contextlib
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

from soduck import config, stage  # noqa: E402
from stage_rig import robot_servos, switch  # noqa: E402
import test_stage_robot as robot  # noqa: E402

IDS = [*config.LEG_IDS.values(), *config.ARM_IDS.values()]
SPAN_S = {3: 300, 4: 90, 5: 78, 6: 65}       # s of a sound stage on its own clock
ENOUGH_S = 5.0                                   # a fault that lasts and is this old when the stage ends has been met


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


def interrupted(rig):
    raise KeyboardInterrupt


# {what breaks: (break it, repair it, whether it lasts and has to be met)}. Each gets the rig and a servo's ID.
FAULTS = {
    "a servo is silent": (lambda r, i: setattr(r.sim.servos[i], "mute", True), lambda r, i: None, True),
    "a servo is silent for 0.3 s": (lambda r, i: (setattr(r.sim.servos[i], "mute", True), r.later(0.3, lambda: setattr(r.sim.servos[i], "mute", False))), lambda r, i: None, False),
    "a servo lets go": (lambda r, i: r.sim.servos[i].let_go(), lambda r, i: None, False),
    "a servo is hot": (lambda r, i: r.sim.servos[i].set("Present_Temperature", 68), lambda r, i: r.sim.servos[i].set("Present_Temperature", 30), True),
    "the battery is flat": (lambda r, i: [s.set("Present_Voltage", 62) for s in r.sim.servos.values()], lambda r, i: [s.set("Present_Voltage", 78) for s in r.sim.servos.values()], True),
    "the USB port fails": (lambda r, i: port_dies(r), lambda r, i: port_back(r), True),
    "the IMU reads zero": (lambda r, i: imu_reads(r, "zero"), lambda r, i: r.body.__dict__.pop("imu", None), True),
    "the IMU raises": (lambda r, i: imu_reads(r, "raises"), lambda r, i: r.body.__dict__.pop("imu", None), True),
    "the gamepad is gone": (lambda r, i: setattr(r, "pad_gone", True), lambda r, i: setattr(r, "pad_gone", False), False),
    "the stop is pressed": (lambda r, i: switch(r.sim, False), lambda r, i: None, True),
    "Ctrl-C": (lambda r, i: interrupted(r), lambda r, i: None, False),
}


class Story:
    def __init__(self, seed, folder, number=None, fault=None):
        rng = random.Random(seed)
        self.number = number or rng.choice((3, 4, 5, 6))
        self.what = fault or rng.choice(list(FAULTS))
        self.servo, self.at = rng.choice(IDS), rng.uniform(0, SPAN_S[self.number])
        self.rig, self.port = robot.duck(folder, self.number)
        if self.number == 5:
            robot.cleared(self.rig)
        self.todo, self.broke_at = [(self.at, self.breaks)], None
        self.rig.later = lambda s, act: self.todo.append((self.rig.now + s, act))
        moves = self.rig.pass_time

        def pass_time(seconds):
            moves(seconds)
            for due in [d for d in self.todo if d[0] <= self.rig.now]:
                self.todo.remove(due)
                due[1]()
        self.rig.wait = pass_time
        self.rig.pass_time = pass_time
        self.new = dict(self.rig.__dict__)

    def breaks(self):
        self.broke_at = self.rig.now
        self.must = FAULTS[self.what][2] or self.what == "a servo lets go" and bool(self.port.servos[self.servo].get("Torque_Enable"))
        self.before = (list(self.rig.said[-2:]), list(self.rig.hands.asked[-1:]))
        FAULTS[self.what][0](self.rig, self.servo)

    def take(self):
        self.rig.said.clear()
        code = robot.take(self.rig, self.number)
        error = self.rig.folder / "error.txt"
        if error.exists():
            text = error.read_text()
            error.unlink()
            raise Broken("the command failed by itself:\n" + text)
        last, record = self.rig.verdict(self.number)
        if code and not record.get("do"):
            raise Broken("a STOP that says nothing to do: " + last)
        return code, last

    def run(self):
        code, last = self.take()
        if self.broke_at is None:
            self.todo.clear()
            if code:
                raise Broken("nothing broke, and yet: " + last)
            return "sound"
        if not code and self.must and self.rig.now - self.broke_at > ENOUGH_S:
            raise Broken(f"it passed over a fault that had lasted {self.rig.now - self.broke_at:.0f} s")
        holding = [i for i, s in self.port.servos.items() if s.get("Torque_Enable")]
        told = "\n".join(self.rig.said[-6:])
        if holding and not re.search(r"press the (independent )?stop|stop pressed", told, re.I):
            raise Broken(f"servos {holding} hold and nobody is told")
        if code:
            self.repair()
            self.todo.clear()
            code, last = self.take()
            if code:
                raise Broken("repaired, and yet: " + last)
            return "stopped, then passed"
        return "passed" if not self.must else f"passed, {self.rig.now - self.broke_at:.1f} s after it"

    def repair(self):
        """What the person does. The next command is a new one: it remembers what it has written down, and nothing else."""
        for name in [n for n in self.rig.__dict__ if n not in self.new]:
            delattr(self.rig, name)
        self.rig.__dict__.update({n: v for n, v in self.new.items() if v is None or isinstance(v, (bool, str, tuple))})
        FAULTS[self.what][1](self.rig, self.servo)
        for s in self.port.servos.values():
            s.mute = True
            s.__dict__.pop("step", None)                         # nothing is between the jaws any more
        switch(self.port, True)
        for fresh in robot_servos(robot.LOADED[0], 78):          # the arm on its pad, the feet on the blocks
            s = self.port.servos[fresh.id]
            s.true_position = fresh.true_position
            s.set("Present_Position", int(fresh.true_position))
            s.set("Goal_Position", int(fresh.true_position))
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
        counts[(came or "broken").split(": ")[-1]] = counts.get((came or "broken").split(": ")[-1], 0) + 1
    print(json.dumps(counts))
    sys.exit(bool(bad))
