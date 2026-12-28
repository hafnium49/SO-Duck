"""Every action as a command, so the robot can be run from a terminal alone (DESIGN 7.5).

A line typed while the program runs is turned into the same intents the gamepad gives, and
goes through the same mode machine, with the same refusals. One line, one command:

    start                 as holding A when idle
    stop                  as B in Arm: stop and hold
    park | unpark         as holding Y (into Park, or out of it)
    legs                  parked, both feet in the air: the legs go the last degrees to their stance
    shutdown              as holding B in Park: torque off with the finger on the pad, then halt
    walk | arm            switch mode, as Y
    pause                 as A: pause or resume
    free | stored         free control or stored motions, as RB
    go <target>           stored motions: go to the target (from the hub)
    jaw open | close | <degrees>
    stance walking | study   move the legs between the two hubs, the robot on its stand with both feet hanging free
    move <x> <y> <z> [cycles]   free control: jog the gripper, mm per second in the trunk's frame
    status                print the mode, the set in use, the battery and the last messages
    help

The gamepad is not needed for any of them; the link watch applies to the gamepad only.
"""

import math
import queue
import threading

from .gamepad import Intent
from .arm import TOOL_SPEED

HELP = __doc__.split("\n\n")[2]


class Command:
    def __init__(self, intents=(), select=None, arm_mode=None, repeat=1, query=None):
        self.intents, self.select, self.arm_mode, self.repeat, self.query = list(intents), select, arm_mode, repeat, query


def number(word):
    value = float(word)
    if not math.isfinite(value):                 # "nan" and "inf" are numbers to Python, and end the loop where they meet a servo
        raise ValueError(f"not a number: {word!r}")
    return value


def parse(line, jaw_open, jaw_closed):
    """A typed line -> Command, or raise ValueError with what was wrong."""
    words = line.strip().split()
    if not words:
        raise ValueError("empty")
    head, rest = words[0].lower(), words[1:]
    simple = {"start": "start", "stop": "stop", "park": "park", "unpark": "unpark", "shutdown": "shutdown", "pause": "pause", "legs": "legs"}
    if head in simple and not rest:
        return Command([Intent(simple[head], why="command line")])
    if head in ("walk", "arm") and not rest:
        return Command([Intent("mode", head, why="command line")])
    if head in ("free", "stored") and not rest:
        return Command(arm_mode=head)
    if head == "go" and len(rest) == 1:
        return Command([Intent("go", why="command line")], select=rest[0], arm_mode="stored")
    if head == "jaw" and len(rest) == 1:
        word = rest[0].lower()
        if word == "open":
            return Command([Intent("jaw_to", jaw_open)])
        if word == "close":
            return Command([Intent("jaw_to", jaw_closed)])
        return Command([Intent("jaw_to", math.radians(number(word)))])
    if head == "stance" and len(rest) == 1 and rest[0] in ("walking", "study"):
        return Command([Intent("stance", rest[0])])
    if head == "move" and len(rest) in (3, 4):
        x, y, z = (number(v) / 1000 / TOOL_SPEED for v in rest[:3])
        if max(abs(x), abs(y), abs(z)) > 1:
            raise ValueError(f"at most {1000 * TOOL_SPEED:.0f} mm/s")
        cycles = int(rest[3]) if len(rest) == 4 else 50
        if cycles < 1:
            raise ValueError("at least one cycle")
        return Command([Intent("jog", {"move": (x, y, z), "turn": (0.0, 0.0, 0.0)})], repeat=cycles, arm_mode="free")
    if head in ("status", "help") and not rest:
        return Command(query=head)
    raise ValueError(f"not a command: {line.strip()!r} (type help)")


class Terminal:
    """Reads lines from a stream on its own thread; the loop takes them with pending()."""

    def __init__(self, stream):
        self.lines = queue.Queue()
        self.stream = stream
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()
        return self

    def _run(self):
        if hasattr(self.stream, "reconfigure"):      # a byte that is no letter, as half of a Japanese one, would end the reading, `stop` included
            self.stream.reconfigure(errors="replace")
        for line in self.stream:
            self.lines.put(line)

    def pending(self):
        out = []
        while True:
            try:
                out.append(self.lines.get_nowait())
            except queue.Empty:
                return out
