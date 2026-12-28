"""The program's own loop, run by a stage's step (stage.py): one line typed, then cycles until the arm is there.

Drive holds a Controller, or the walking script with its Controller inside, and is that Controller's terminal. Everything
that moves goes through the same modes, guard and watches as when a person types. A watch that trips, a refused command, a
motion that does not end: each raises Stop, with the arm already stopped and holding by the controller's own rule.
"""

import re

import numpy as np

from . import config
from .controller import seen_lying, to_a_stand
from .stage import ALL_SILENT, BUILDER, FELL, LEG_HELD, OTHER_PAD, PLUGS, USB_CABLE, Stop

TURNS_RAD_S = 0.2                    # 11 degrees a second
# Each ends the stage at once, one hot reading too: there a person decides. In a run of its own the program waits a second and takes the arm to its pad itself
TRIPS = re.compile(r"^(servo \d+: |something holds servo |feedback stop: |fallen: |battery critical|the battery reads|supply below|pickup stopped|IMU not working|no servo answers|the servo board's USB|the robot lies on its side|the computer is late: |the arm stands \d+ deg off its place|another gamepad, |the .* reads \d+ C: let the legs cool)")
WHAT_TO_DO = (                              # the first that matches the message
    (r"servo board's USB", USB_CABLE),
    (r"let the legs cool", "The stop pressed as said above, ten minutes on its stand with the power off: nothing is wrong, the legs warm as they walk"),
    (r"too hot", "Let it cool for ten minutes with the power off. If the same joint alone gets hot again, turn it by hand, the stop pressed: one that goes harder than its neighbours rubs somewhere: see that no cable or print touches it"),
    (r"keep it until the arm is on its pad|goes back to its hub", "The arm goes no further, for the stage has ended. The stop pressed as said above, see whether something held "
     "that leg, or whether its horn slips on the servo: tighten the horn's screw (MAINTENANCE.md)"),
    (r"stands \d+ deg off its goal|leg stands far off", "The stop pressed as said above, see whether something held that leg, or whether its horn slips on the servo: tighten the horn's screw (MAINTENANCE.md)"),
    (r"^something holds servo", "If something of yours is caught there, press the stop. Then see what held that joint, a cable, a block or the stand: it has to turn freely by hand, the stop pressed"),
    (r"^neither foot switch", "Set the robot on both feet. If it stands on them, a foot switch or its plug is at fault: stage 1 names it"),
    (r"feet are off their place", LEG_HELD),
    (r"torque off by itself.*Take hold|no torque in servo [12]\d", "Hold the robot by its body with one hand and press the stop with the other: the arm drops. Then clear what blocked that servo and let it cool for ten minutes"),
    (r"no torque in servo|torque off by itself", "If the robot stands, hold it by its body with one hand and press the stop with the other: the arm drops. Then clear what blocked that servo and let it cool for ten minutes"),
    (r"no servo answers", ALL_SILENT),
    (r"d(id|oes) not answer|servos not answering|not read from", PLUGS),
    (r"^another gamepad", OTHER_PAD),
    (r"link lost", "Switch the gamepad on, or put fresh batteries in it"),
    (r"IMU", "Press the Pi's expansion board onto its header (MAINTENANCE.md, Inside the body)"),
    (r"battery critical|the battery reads", "Charge the battery (MAINTENANCE.md, Charging)"),
    (r"battery low", "Charge the battery; in stage 2, where the Duck is off, check the 7.5 V supply's plugs"),
    (r"harms 7.4 V servos", "Pull the supply's mains plug now. The arm takes the 7.5 V supply of WIRING.md"),
    (r"V at the servos", "See that it is the 7.5 V supply of WIRING.md, and check its plugs"),
    (r"supply below", "Check the 7.5 V supply's plugs"),
    (r"^fallen", FELL),
    (r"^the computer is late", "Set the robot on its stand, and leave it off for ten minutes: a hot Pi slows itself down. See that no other program of yours runs on it. If it comes again, take stage 5 again: it measures the loop"),
    (r"^the robot lies on its side", "Press the stop and set the robot on its stand, which has to stand firm. If it went over, look it over first, as after any fall (MAINTENANCE.md)"),
    (r"close the jaw by hand", "If the robot stands, hold it by its body with one hand and press the stop with the other: the arm drops. Then take out what is between the jaws and press its tips together. If they touch already, the jaw's zero is off: take stage 2 again"),
    (r"on its pad by hand", "If the robot stands, hold it by its body with one hand and press the stop with the other: the arm drops. Then lay the arm on its pad, the joint that it names turned back by so much. If the joint stands right to the eye and reads more than some 5 degrees off, its zero has moved: take stage 2 again"),
    (r"torque limit|behind its target|held back", "See that nothing touches the arm"),
)
MOTION_TIMEOUT_S = 90.0
LIES_DEG = 60.0                      # (call) 60 degrees over: nobody carries it so within three seconds of pressing the stop, and one that lies reads 70 to 90


def what_to_do(text, otherwise="See that nothing touches the arm"):
    return next((do for pattern, do in WHAT_TO_DO if re.search(pattern, text)), otherwise)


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
        self.answer = []                                 # what the program said to the line typed last
        self.halted, self.finish = False, None
        self.walker = None                               # the walking script itself, for its look(): what the policy would do
        self.watching, self.told = True, None

    # what the Controller calls
    def pending(self):
        lines, self.lines = self.lines, []
        return lines

    def say(self, text):
        self.heard.append(text)
        if text != self.told:                            # said every cycle while it lasts: printed once
            self.told = text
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

    turned = 0.0                                     # s, for how long the gyro has read more than TURNS_RAD_S, or nothing, since this was last put to 0

    def cycle(self):
        """One cycle of the loop, 20 ms. A trip raises Stop. After the shutdown nothing runs any more: another cycle would
        find the machine out of Idle and give the servos their torque back."""
        self.heard.clear()
        if self.halted:
            return self.rows[-1] if self.rows else None
        moving = self.moving()
        if self.once is not None:
            if self.once() is False:
                self.halted = True
        else:
            t = self.rig.clock()
            if self.controller.cycle(now=t).halt:
                self.halted = True
            self.rig.wait(max(0.0, config.LOOP_S - (self.rig.clock() - t)))
        read = self.rows[-1].get("imu") if self.rows else None
        self.turned += config.LOOP_S * (read is None or not np.linalg.norm(read[:3]) <= TURNS_RAD_S)
        for text in self.heard:
            if self.watching and (TRIPS.match(text) or moving and text.startswith("link lost")):
                raise Stop(named(text), what_to_do(text))
        return self.rows[-1] if self.rows else None

    def moving(self):
        """Whether anything is on its way, or waits only for the jaw, or the policy walks: when a lost gamepad stops the stage."""
        if not self.powered:
            return False
        m = self.machine
        return m.mode == "moving" or m.leg_goal is not None or m.pending is not None or m.parking or (m.mode == "walk" and not m.paused)

    def stand_still(self, seconds=5.0):
        """However a stage ends while the policy walks (controller.to_a_stand)."""
        if self.controller is None or self.halted:
            return
        self.watching = False
        to_a_stand(self.controller, self.cycle, self.rig.say, seconds)

    def look_on(self, upright, seconds=3.0):
        """After the stop: whether the robot lies, in any half second, for whoever sees it lie picks it up. The fall watch's own 35 degrees may be a robot that is carried nose down
        to its stand. False: the IMU could not tell."""
        fall, u = self.controller.fall, np.asarray(upright, float)
        seen, alive = seen_lying(self.controller, seconds, self.rig.wait)
        fall.fallen = fall.fallen or any(float(v @ u) < np.cos(np.radians(LIES_DEG)) * float(np.linalg.norm(v) * np.linalg.norm(u)) for v in seen)
        return alive

    def linked(self):
        """A gamepad that went to sleep between two steps is woken before anything is asked of the arm."""
        c = self.controller
        if c.pad is None or not c.link.lost:
            return
        self.rig.say("\n>>> The gamepad's link is lost. Switch it on, leave its sticks alone and press A. No Enter needed.")
        for _ in range(round(120 * config.LOOP_HZ)):
            self.cycle()
            if not c.link.lost:
                return
        raise Stop("the gamepad's link did not come back", "Put fresh batteries in the gamepad")

    def run(self, seconds, sample=None):
        """Cycles for a time. Returns sample() of each, or the recorder's rows."""
        out = []
        for _ in range(max(1, round(seconds * config.LOOP_HZ))):
            row = self.cycle()
            out.append(row if sample is None else sample())
        return out

    def ask(self, text):
        """What to do by hand, the loop going on until Enter. Returns the line typed."""
        self.told = None
        hands = self.rig.hands
        hands.watch(text, self.cycle, wait=lambda s: None)
        return getattr(hands, "line", "")

    # ---------------------------------------------------------------- commands
    def type(self, line, until, what, timeout_s=MOTION_TIMEOUT_S, refusals=True, do=BUILDER):
        """Type a line, then cycle until until() holds. A refusal, or the time running out, raises Stop. do: what to do when the time ran out."""
        self.linked()
        done = until()                               # already so: then its being so says nothing of the line
        self.answer = []
        self.lines.append(line)
        left = round(timeout_s * config.LOOP_HZ)
        while left > 0:
            left -= 1
            n = round(timeout_s * config.LOOP_HZ) - left
            self.cycle()
            self.answer += [t for t in self.heard if t not in self.answer]
            if self.controller.link.lost and not self.halted:   # nothing moved, or cycle() had raised: once more when it is back
                self.linked()
                if not done and until():             # the line had taken effect before the link went, and "pause" is a toggle
                    return
                self.lines.append(line)
                left = round(timeout_s * config.LOOP_HZ)
                continue
            for text in list(self.heard):
                if refusals and text.startswith("stopped: holding"):
                    self.run(0.2)                    # the watch that stopped it says why within a cycle or two
                if refusals and re.search(r"refused|^no (stored|checked)|not a command|^stopped: holding|cancelled", text):
                    raise Stop(f"{what}: {text}", what_to_do(text, BUILDER))
            if (n > 1 or self.halted) and until():
                return
        raise Stop(f"{what}: not done after {timeout_s:.0f} s", do)

    def resting(self):
        m = self.machine
        return m.mode == "arm" and m.pending is None and not m.stopping

    def go(self, target, floor=False):
        """To a stored target, from the hub. The arm rests at the hub just as it does at a target, on its goal and with nothing
        waiting, so a reach that the program refused would look like one that arrived: the goal must be the target's own."""
        self.stands(floor)
        self.type(f"go {target}", self.resting, f"motion to {target}")
        motion, hold = self.machine.library.get(f"hub_to_{target}"), self.machine.hold
        if motion is None or hold is None or not np.allclose(hold[10:], motion.postures[-1][10:], atol=1e-4):
            why = "; ".join(self.answer) or "the arm did not set off"
            raise Stop(f"motion to {target}: {why}", what_to_do(why, BUILDER))
        self.settle(target)

    def stands(self, floor, seconds=12.0):
        """Until it is known how the trunk stands at the hub, or a reach that the stage judges goes without what the legs lean against
        afterwards (Controller._take_upright). A trunk that rocks takes five seconds. floor: it should stand on both feet: no reach begins on one, nor
        from a trunk that does not come to rest."""
        c = self.controller
        for _ in range(round(seconds * config.LOOP_HZ)):
            if not c.open_n and (c.upright is None or c.upright.reference is not None or not c.imu_seen or not self.at_hub()) or c.open_n and not floor:
                return
            self.cycle()
        if c.open_n:
            raise Stop("a sole is off the floor", "Hold the robot by its body, look what lies under its feet, and set it down flat on both")
        if floor:
            raise Stop("the trunk does not come to rest at the hub", "Hands off the robot, the tether slack, and no fan or draught on it: then run the same command again. If it goes on rocking by itself, "
                       "its gears have play or a sole does not lie flat: start a session on this repository and give it the record")

    def back(self):
        """To the hub, along the path that led here."""
        if self.at_hub():
            return
        self.type(f"go {self.machine.targets[self.machine.selected]}", self.resting, "the way back to the hub")
        self.settle("the hub")                           # with a weight in the jaws the arm trails its goal by some degrees as it arrives
        if not self.at_hub():
            now, hold = self.controller.posture(), self.machine.hold
            if now is None or hold is None:
                raise Stop("the way back did not end at the hub")
            off = np.degrees(np.abs(now - np.r_[hold[:10], self.machine.hub[10:]]))
            k = int(off.argmax())
            raise Stop(f"the way back did not end at the hub: {[*config.STUDY_LEGS, *config.ARM][k]} stands {off[k]:.0f} deg off",
                       LEG_HELD if k < 10 else "See that nothing touches the arm")

    def at_hub(self):
        from .modes import _near
        m = self.machine
        return self.resting() and m.hold is not None and np.allclose(m.hold[10:], m.hub[10:], atol=1e-4) and \
            _near(self.controller.posture(), np.r_[m.hold[:10], m.hub[10:]])

    def at_pad(self):
        """Parked, and at rest there."""
        from .modes import _arm_near
        m = self.machine
        present = self.controller.posture()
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
        present = self.controller.posture()
        if present is None or self.controller.arm_targets is None:
            return float("nan")
        return float(np.degrees(np.abs(self.controller.arm_targets - present[10:]).max()))

    def close(self):
        if self.finish is not None:
            self.finish()
        if self.record is not None and self.controller is not None:
            self.controller.recorder.save(self.record)
        if hasattr(getattr(self.controller, "pad", None), "stop"):
            self.controller.pad.stop()                   # the stage's next drive has a reader of its own, and two take the news of a pad that went from each other


def pad_gone(controller):
    """No gamepad is heard: its link is lost, or none has come since the program began."""
    return controller.pad is not None and (controller.link.lost or not controller.pad_seen)


class Unheard:
    """An A that fell into a moment in which the loop rested is lost, and the robot just stands. A is a switch: whoever is asked for it again has
    to hear at once that it came, or the next press ends the walk. Once the policy has run, a person has stopped it, and for a reason."""

    def __init__(self, rig, drive):
        self.rig, self.drive, self.idle, self.asked, self.ran = rig, drive, 0, 0, False

    def look(self, policy):
        self.idle = 0 if policy else self.idle + 1
        if policy and self.asked and not self.ran:
            self.rig.say("\n>>> The A was heard. Do not press it again: let the robot stand, then push the stick, as before.")
        self.ran = self.ran or bool(policy)
        if self.idle == 15 * config.LOOP_HZ and self.ran:
            self.rig.say("\n>>> The walk was stopped before its time. To go on, set the robot down with room, both soles flat, take the tether, and press A. To end here, press Ctrl-C.")
        elif self.idle == 15 * config.LOOP_HZ * (self.asked + 1) and self.asked < 4:         # a later A would come too late for the walk
            self.asked += 1
            self.rig.say("\n>>> The robot does not walk yet. If nothing above says why, " + (
                "the gamepad's link was lost: press A to bring it back and let it go, and a second time for the walk, then as before." if self.drive.controller.link.lost else
                "no gamepad is heard: switch it on, or put fresh batteries in it. Then press A and let it go, and go on as before." if pad_gone(self.drive.controller) else
                "the A was not heard: press it once more and let it go, then as before."))
