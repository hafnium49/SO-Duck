"""A stage of the bring-up on the real serial library and by the real clock, with the simulated servos at the far end of a made-up cable:
`python robot/tests/by_the_clock.py 5 [--slow] [--spoil 100] [--late 300]`, stages 2 to 6, one to thirteen minutes each. Not on Windows.

In the tests time stands still while the program works something out or saves a file, and the person presses Enter at once or never. Here the
loop rests for as long as that takes. Stage 5 blamed a sound hip for it, and a servo's late answer was read as that of the next register.
--slow: every line of the program takes eight times as long or so, about as on the Pi, and each packet its time on the wire.
--spoil 100: one answer in a hundred comes with a wrong bit, as on a real cable.
--late 300: one in three hundred comes 5 to 15 ms after its time, as when the serial driver or the servo was busy.
"""

import argparse
import os
import random
import statistics
import sys
import tempfile
import time
from pathlib import Path

if __name__ == "__main__":
    sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1])]

from soduck import bus as buslib
from soduck import config, controller, stage, stage_arm

import stage_rig
import test_stage_arm
import test_stage_robot
from test_real_port import Cable

BEGAN = time.monotonic()
LINE_S, spin = 1.5e-6, 0                                 # with --slow, for each line of the program: one turn of the loop then takes some 13 ms, and 1.5 ms without

WIRE_S = 0.002                                           # with --slow: two hundred bytes at 1 Mbit/s


class ByTheClock:
    """In front of a simulated rig: its bus is a device, its time is the time."""
    now = property(lambda self: time.monotonic() - BEGAN, lambda self, value: None)
    cable, last, wire, spoil, late = None, 0.0, 0.0, 0, 0

    def pass_time(self, seconds):
        if seconds == config.LOOP_S and time.monotonic() - self.last < 0.1:             # the loop's wait: what is left of the cycle
            seconds = max(0.0, self.last + seconds - time.monotonic())
        time.sleep(seconds)
        self.last = time.monotonic()

    def held_by_hand(self):
        if self.sim.world is None:
            return
        asked = self.hands.asked
        holds = bool(asked) and "keep holding" in asked[-1]
        if holds and self.held_for != len(asked):
            self.held_for, self.hold_until = len(asked), self.now + 3.0
        self.sim.world.friction_nm = 99.0 if holds and self.now < self.hold_until else self.friction

    def wired(self):
        if self.cable is None:
            if self.spoil:
                self.sim.read = spoilt(self.sim.read, self.spoil)
            if self.late:
                self.sim.read = held_back(self.sim.read, self.late)
            self.cable = Cable(self.sim, self.held_by_hand)
            self.cable.late_s = self.wire
        return self.cable

    def bus(self):
        if self._bus is None:
            self._bus = buslib.Bus(buslib.open_serial(self.wired().name))
        return self._bus

    def close_bus(self):
        if self._bus is not None:
            self._bus.port.close()
            self._bus = None


class TheArm(ByTheClock, stage_rig.SimRig):
    pass


class TheRobot(ByTheClock, stage_rig.RobotRig):
    pass


def spoilt(read, one_in, dice=random.Random(1)):
    def some(size):
        data = bytearray(read(size))
        if data and dice.random() * one_in < 1:
            data[dice.randrange(len(data))] ^= 1 << dice.randrange(8)
        return bytes(data)
    return some


def held_back(read, one_in, dice=random.Random(2)):
    def some(size):
        data = read(size)
        if data and dice.random() * one_in < 1:
            time.sleep(dice.uniform(0.005, 0.015))       # in the cable's own thread
        return data
    return some


def slowly():
    """From here on. The servos answer from a thread of this process, and a real servo does not wait for the program's lines."""
    global spin
    took = []
    for _ in range(50):                                  # cloud computers differ by a factor of two; the quickest is the one that nothing came between
        start = time.perf_counter()
        for _ in range(10_000):
            pass
        took.append((time.perf_counter() - start) / 10_000)
    spin = round(LINE_S / min(took))
    sys.setswitchinterval(0.0002)
    sys.settrace(slowed)


def slowed(frame, event, argument):
    for _ in range(spin):
        pass
    return slowed


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("stage", type=int, choices=range(2, 7))
    parser.add_argument("--slow", action="store_true")
    parser.add_argument("--spoil", type=int, default=0, metavar="N")
    parser.add_argument("--late", type=int, default=0, metavar="N")
    args = parser.parse_args()
    os.chdir(Path(__file__).resolve().parents[1])
    test_stage_arm.SimRig, test_stage_robot.RobotRig = TheArm, TheRobot
    folder = Path(tempfile.mkdtemp(prefix="by_the_clock_"))
    rig = (test_stage_arm.bench(folder, sweeps=config.ARM) if args.stage == 2 else test_stage_robot.duck(folder, args.stage))[0]
    if args.stage > 3:
        test_stage_robot.cleared(rig)
    rig.wire, rig.spoil, rig.late = WIRE_S if args.slow else 0.0, args.spoil, args.late
    say = rig.say
    rig.say = lambda text: (print(f"{rig.now:7.1f} {text}", flush=True), say(text)) and None
    turn, turns, began = controller.Controller.cycle, [], []

    def timed(self, *rest, **named):
        began.append(time.monotonic())
        try:
            return turn(self, *rest, **named)
        finally:
            turns.append(time.monotonic() - began[-1])
    controller.Controller.cycle = timed
    if args.slow:
        slowly()
    code = stage.run(args.stage, stage_arm.STEPS if args.stage == 2 else test_stage_robot.stage_robot.STAGES[args.stage], rig)
    sys.settrace(None)
    period = sorted(b - a for a, b in zip(began, began[1:]))
    if not period:
        return code
    print(f"one turn {1000 * statistics.median(turns):.1f} ms, from one to the next {1000 * statistics.median(period):.1f} ms, one in a hundred over "
          f"{1000 * period[int(0.99 * len(period))]:.1f} ms; the record is in {folder}")
    return code


if __name__ == "__main__":
    sys.exit(main())
