"""The program's own loop, run by a stage's step (stage.py): one line typed, then cycles until the arm is there.

Drive holds a Controller, or the walking script with its Controller inside, and is that Controller's terminal. Everything
that moves goes through the same modes, guard and watches as when a person types. A watch that trips, a refused command, a
motion that does not end: each raises Stop, with the arm already stopped and holding by the controller's own rule.
"""

import re

import numpy as np

from . import config
from .stage import Stop

TRIPS = re.compile(r"^(servo \d+: |feedback stop: |fallen: |battery critical|supply below|pickup stopped)")
WHAT_TO_DO = (                              # the first that matches the message
    (r"too hot", "Let it cool for ten minutes with the power off"),
    (r"did not answer|feedback stop: servos", "Check that servo's plugs with the power off"),
    (r"IMU", "With the battery disconnected, press the Pi's expansion board onto its header"),
    (r"battery critical", "Charge the battery"),
    (r"supply below", "Check the 7.5 V supply's plugs"),
    (r"^fallen", "Press the stop, then check the arm as BRINGUP.md's rule after any fall says"),
    (r"torque limit|behind its target|held back", "See that nothing touches the arm"),
)
MOTION_TIMEOUT_S = 90.0


def named(text):
    """servo 44: ... -> servo 44 (wrist_flex): ..."""
    names = {str(i): n for n, i in config.ALL_IDS.items()}
    return re.sub(r"^servo (\d+)", lambda m: f"servo {m[1]} ({names.get(m[1], 'not ours')})", text)


class Drive:
    """controller: with this object as its terminal. once(): one cycle with its wait; the walking script's, or None for the
    controller's own. rig: for the clock, the wait and the hands."""

    def __init__(self, rig, record=None):
        self.rig, self.record = rig, record
        self.controller, self.once = None, None
        self.lines, self.heard = [], []
        self.halted, self.finish = False, None
        self.watching = True

    # what the Controller calls
    def pending(self):
        lines, self.lines = self.lines, []
        return lines

    def say(self, text):
        self.heard.append(text)
        self.rig.say(f"   . {text}")

    # ---------------------------------------------------------------- cycles
    @property
    def powered(self):
        return self.controller is not None and self.controller.powered

    @property
    def machine(self):
        return self.controller.machine

    @property
    def rows(self):
        return self.controller.recorder.rows

    def cycle(self):
        """One cycle of the loop, 20 ms. A trip raises Stop. After the shutdown nothing runs any more: another cycle would
        find the machine out of Idle and give the servos their torque back."""
        self.heard.clear()
        if self.halted:
            return self.rows[-1] if self.rows else None
        if self.once is not None:
            if self.once() is False:
                self.halted = True
        else:
            t = self.rig.clock()
            if self.controller.cycle(now=t).halt:
                self.halted = True
            self.rig.wait(max(0.0, config.LOOP_S - (self.rig.clock() - t)))
        for text in self.heard:
            if self.watching and TRIPS.match(text):
                raise Stop(named(text), next((do for pattern, do in WHAT_TO_DO if re.search(pattern, text)), "See that nothing touches the arm"))
        return self.rows[-1] if self.rows else None

    def run(self, seconds, sample=None):
        """Cycles for a time. Returns sample() of each, or the recorder's rows."""
        out = []
        for _ in range(max(1, round(seconds * config.LOOP_HZ))):
            row = self.cycle()
            out.append(row if sample is None else sample())
        return out

    def ask(self, text):
        """What to do by hand, the loop going on until Enter. Returns the line typed."""
        hands = self.rig.hands
        hands.watch(text, self.cycle, wait=lambda s: None)
        return getattr(hands, "line", "")

    # ---------------------------------------------------------------- commands
    def type(self, line, until, what, timeout_s=MOTION_TIMEOUT_S, refusals=True):
        """Type a line, then cycle until until() holds. A refusal, or the time running out, raises Stop."""
        self.lines.append(line)
        for n in range(round(timeout_s * config.LOOP_HZ)):
            self.cycle()
            for text in list(self.heard):
                if refusals and text.startswith("stopped: holding"):
                    self.run(0.2)                    # the watch that stopped it says why within a cycle or two
                if refusals and re.search(r"refused|^no (stored|checked)|not a command|^stopped: holding|cancelled", text):
                    raise Stop(f"{what}: {text}")
            if (n or self.halted) and until():
                return
        raise Stop(f"{what}: not done after {timeout_s:.0f} s")

    def resting(self):
        m = self.machine
        return m.mode == "arm" and m.pending is None and not m.stopping

    def go(self, target):
        """To a stored target, from the hub."""
        self.type(f"go {target}", self.resting, f"motion to {target}")
        self.settle(target)

    def back(self):
        """To the hub, along the path that led here."""
        if self.at_hub():
            return
        self.type(f"go {self.machine.targets[self.machine.selected]}", self.resting, "the way back to the hub")
        if not self.at_hub():
            raise Stop("the way back did not end at the hub")

    def at_hub(self):
        from .modes import _near
        m = self.machine
        return self.resting() and m.hold is not None and np.allclose(m.hold[10:], m.hub[10:], atol=1e-4) and \
            _near(self.controller.hwi.posture16(), np.r_[m.hold[:10], m.hub[10:]])

    def at_pad(self):
        """Parked, and at rest there."""
        from .modes import _arm_near
        m = self.machine
        present = self.controller.hwi.posture16()
        return m.mode == "park" and m.pending is None and _arm_near(present, np.r_[np.zeros(10), m.park[10:]])

    def settle(self, what, seconds=3.0):
        """Until the arm is on its target, as the sag's correction leaves it. Returns the largest error (deg)."""
        settle = self.controller.settle
        for _ in range(round(seconds * config.LOOP_HZ)):
            self.cycle()
            if settle is None or settle.on_s >= 0.2:
                break
        return self.error_deg()

    def error_deg(self):
        present = self.controller.hwi.posture16()
        if present is None or self.controller.arm_targets is None:
            return float("nan")
        return float(np.degrees(np.abs(self.controller.arm_targets - present[10:]).max()))

    def loads(self):
        """{arm joint: its load reading as a share of its own torque limit}."""
        state, limits = self.controller.hwi.state, self.controller.saturation.torque_limits
        return {n: abs(state[config.ARM_IDS[n]]["load"]) / limits[config.ARM_IDS[n]] for n in config.ARM}

    def close(self):
        if self.finish is not None:
            self.finish()
        if self.record is not None and self.controller is not None:
            self.controller.recorder.save(self.record)
