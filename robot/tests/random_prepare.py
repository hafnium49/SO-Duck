"""One thing goes wrong at a random moment of `prepare`, the first command that a new servo meets (OWNER_TASKS.md, section 3): random
stories on the simulated bus. The person then does what the last line says and starts it again.

`python robot/tests/random_prepare.py 0 300` runs those seeds. It must say what to do, never write to two servos at once, and end, started
again, with all seven as the table and each label on the servo that has that ID."""

import json
import random
import re
import sys
import tempfile
from pathlib import Path

if __name__ == "__main__":
    sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1])]

from soduck import armprep, cli, config
from soduck.bus import Bus
from soduck.simbus import SimPort, SimServo

from test_armprep import args, waiter

HURT = ("a plug comes loose", "a plug has no contact for a moment", "the stop is pressed", "the USB plug is pulled", "the supply is 12 V", "the supply is a 5 V one",
        "Ctrl-C", "Enter without having done it", "one servo is left out of the chain", "two are plugged in at once", "nothing")
MOMENTS = 2200                           # exchanges on the bus that a whole run takes, about
# What the last line has to have in it, so that a person knows what to do.
SAYS = {"a plug comes loose": "every servo's plug", "a plug has no contact for a moment": "every servo's plug", "Ctrl-C": "same command again", "the stop is pressed": "supply is on", "the USB plug is pulled": "USB", "the supply is 12 V": "7.4|7.5",
        "the supply is a 5 V one": "7.4|7.5|supply", "two are plugged in at once": "only one"}


class Broken(AssertionError):
    pass


class Bench(SimPort):
    """The arm's own board, and what hangs on it."""

    def __init__(self, story):
        super().__init__([])
        self.story, self.exchanges = story, 0

    def write(self, data):
        self.exchanges += 1
        self.story.moment(self.exchanges)
        return super().write(data)


class Story:
    def __init__(self, seed, folder, what=None):
        self.rng, self.folder = random.Random(seed), folder
        self.what = what or self.rng.choice(HURT)
        self.at = self.rng.randrange(MOMENTS)
        self.mine = [SimServo(i, position=self.rng.randrange(4096)) for i in range(1, 7)] + [SimServo(1, position=self.rng.randrange(4096))]
        self.labels, self.said, self.asked, self.hurt, self.mended = {}, [], [], False, False
        self.port = Bench(self)
        self.volts(75)

    def volts(self, tenths):
        for s in self.mine:
            s.set("Present_Voltage", tenths)

    # the hands
    def ask(self, text):
        self.asked.append(text)
        self.label(text)
        lazy = self.what == "Enter without having done it" and not self.hurt and self.rng.random() < 0.12
        if lazy:
            self.hurt = True
            return ""
        if "nothing unplugged yet" in text:
            self.plug([])                            # the stop is pressed
        elif "in one chain" in text:
            chain = self.mine[:6]
            if self.what == "one servo is left out of the chain" and not self.hurt:
                self.hurt = True
                chain = [s for s in chain if s is not self.rng.choice(chain)]
            self.plug(chain)
        elif "plug in only" in text:
            joint = next(j for j in config.ARM_IDS if j in text or (j == armprep.NEW_JOINT and "new seventh" in text))
            # by its label where it has one; else by where it sat in the arm: 1 to 6 are the follower's joints in their order
            one = next((s for s in self.mine if self.labels.get(id(s)) == config.ARM_IDS[joint]), None) or \
                (self.mine[6] if joint == armprep.NEW_JOINT else self.mine[list(armprep.FOLLOWER_IDS).index(joint)])
            self.plug([one])
            if self.what == "two are plugged in at once" and not self.hurt:
                self.hurt = True
                self.plug([one, self.rng.choice([s for s in self.mine if s is not one])])
        return ""

    def plug(self, servos):
        self.port.on = servos
        self.port.servos = {}
        for s in servos:
            s.mute = False
            if s.id in self.port.servos:             # two on one ID: their answers collide
                self.port.servos[s.id].mute = True
            else:
                self.port.servos[s.id] = s

    def label(self, text):
        told = re.search(r"Write (\d+) on the servo that just turned", text)
        if told:
            i = int(told[1])
            turned = [s for s in self.port.servos.values() if s.id == i]
            if len(turned) != 1:
                raise Broken(f"told to label {i}, and {len(turned)} such servos are plugged in")
            self.labels[id(turned[0])] = i

    def say(self, text):
        self.said.append(text)
        self.label(text)

    # what goes wrong
    def moment(self, n):
        if n < self.at or self.hurt or self.mended:
            return
        servos = list(self.port.servos.values())
        if self.what in ("a plug comes loose", "a plug has no contact for a moment") and servos:
            self.hurt, self.loose = True, self.rng.choice(servos)
            self.loose.mute = True
        elif self.what == "the stop is pressed":
            self.hurt = True
            for s in servos:
                s.mute = True
                s.set("Torque_Enable", 0)
        elif self.what == "the USB plug is pulled":
            self.hurt = True

            def gone(*_, **__):
                raise OSError("device reports readiness to read but returned no data")
            self.port.write = self.port.read = gone
            gone()
        elif self.what in ("the supply is 12 V", "the supply is a 5 V one"):
            self.hurt = True
            self.volts(121 if "12" in self.what else 50)
        elif self.what == "Ctrl-C":
            self.hurt = True
            raise KeyboardInterrupt

    def wait(self, seconds):
        if self.what == "a plug has no contact for a moment" and self.hurt:
            self.loose.mute = False
        waiter(self.port)(seconds)
        turning = [s.id for s in self.port.servos.values() if s.get("Torque_Enable")]
        if len(turning) > 1:
            raise Broken(f"two servos have torque at once: {turning}")

    def take(self):
        self.said.clear()
        return cli.cmd_prepare(args("prepare", "--port", "x", "--dir", str(self.folder)), Bus(self.port), self.say, self, self.wait)

    def tell(self):
        first = self.take()
        last = self.said[-1] if self.said else ""
        if first and not self.hurt:
            raise Broken("nothing went wrong, and yet: " + last)
        if first and self.what in SAYS and not re.search(SAYS[self.what], last):
            raise Broken("the last line does not say what to do: " + last)
        if first:
            self.mended = True
            for name in ("write", "read"):
                self.port.__dict__.pop(name, None)
            self.volts(75)
            for s in self.mine:
                s.power_cycle()
                s.mute = False
            if self.take() != 0:
                raise Broken(f"mended, and yet: {self.said[-1]}  (before: {last})")
        limits = armprep.torque_limits()
        for s in self.mine:
            s.power_cycle()
            joint = next((n for n, i in config.ARM_IDS.items() if i == s.id), None)
            if joint is None or self.labels.get(id(s)) != s.id:
                raise Broken(f"the servo with ID {s.id} bears the label {self.labels.get(id(s))}")
            table = armprep.plan(joint, limits)[1]
            if {n: s.get(n) for n in table} != table:
                raise Broken(f"{joint} is not as the table")
        if len({s.id for s in self.mine}) != 7:
            raise Broken("two servos share an ID")
        return "passed at once" if first == 0 else "stopped, then passed" + "    " + last.replace(chr(10), ' | ')[:200]


def tell(seed, what=None):
    with tempfile.TemporaryDirectory() as folder:
        story = Story(seed, Path(folder), what)
        try:
            return f"{story.what}: {story.tell()}", None
        except Broken as exc:
            return None, f"seed {seed}, {story.what}, at exchange {story.at}: {exc}\n    asked last: {story.asked[-1][:160]}\n    " + "\n    ".join(t[:200] for t in story.said[-5:])


if __name__ == "__main__":
    counts, bad = {}, 0
    for seed in range(int(sys.argv[1]), int(sys.argv[2])):
        came, broken = tell(seed)
        bad += broken is not None
        print(broken or f"seed {seed}, {came}", flush=True)
        counts[(came or "broken").split("    ")[0]] = counts.get((came or "broken").split("    ")[0], 0) + 1
    print(json.dumps(counts, indent=1))
    sys.exit(bool(bad))
