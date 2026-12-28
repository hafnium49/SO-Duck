"""Random commands, gamepad presses and faults, one on top of another, on the whole arm program at its hub, and what must hold through all of it.

Each fault has its own test (test_arm_faults.py). What two of them do together, in an order that nobody thought of, is looked for here:
`python robot/tests/random_faults.py story 0 500` runs those seeds and names each that breaks a rule, with its story. The rules are in Watch.
"""

import math
import random
import sys
from pathlib import Path

if __name__ == "__main__":
    sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1])]

import numpy as np

from soduck import arm as armlib
from soduck import config, controller, library, modes, settle, simbus
from soduck import feetech as ft
from soduck import gamepad as gp
from soduck.config import LOOP_S
from soduck.modes import ASKED, ModeMachine, Status
from soduck.motions import jaw_inside

from test_arm_faults import JAW, Pad, begun, live_imu, volts
from test_settle import PREDICTED, Run

ARM_IDS = [config.ARM_IDS[n] for n in config.ARM]
LEG_IDS = [config.LEG_IDS[n] for n in config.STUDY_LEGS]
JUMP_DEG = 3.0                       # in one cycle: the fastest motion takes 0.6
# What the program says when nothing but a person can go on: each names the hand and the stop, or a restart.
BY_HAND = ("by hand", "restart", "press the stop", "hold the body", "take hold")


class Broken(AssertionError):
    pass


class Watch:
    """Looks at the servos themselves after every cycle, not at what the program believes of them."""

    def __init__(self, run):
        self.run, self.on, self.was = run, {}, None
        self.excused = set()             # servos that a fault of ours let go or moves by itself
        self.limp = set()                # ... or that came back without their torque: with it on again, they have to stay where they hang
        self.off_asked = -9.0            # when a shutdown was last asked for
        self.known, self.hold = None, None
        self.quiet_since = 0.0
        self.said = 0
        self.rest, self.stands = None, None

    def rests(self, why, seconds=math.inf):
        self.rest, self.stands = (why, self.run.t + 2.5, self.run.t + seconds), None

    def look(self):
        run, servos = self.run, self.run.port.servos
        m = run.c.machine
        on = {i: bool(s.get("Torque_Enable")) for i, s in servos.items()}
        lost = [i for i in on if self.on.get(i) and not on[i] and i not in self.excused | self.limp]
        if lost and not (run.t - self.off_asked < 1.0 and not run.c.powered):
            raise Broken(f"servos {lost} lost their torque")
        at = {i: s.true_position * 360 / 4096 for i, s in servos.items()}
        if self.was is not None:
            for i in at:
                if i != JAW and m.mode != "fallen" and on[i] and self.on.get(i) and i not in self.excused and abs(at[i] - self.was[i]) > (7.5 if m.mode == "walk" else JUMP_DEG):
                    raise Broken(f"servo {i} jumped {at[i] - self.was[i]:.1f} deg in one cycle")
        self.on, self.was = on, at          # (the jaw opens at the servo's own speed, and a fallen robot's arm gives way)
        # a servo known to be without torque: the arm is told to go nowhere
        hold = np.array(m.hold if m._goal is None else m._goal)      # as last sent
        if run.c.let_go and m.mode in ("arm", "moving"):
            if self.known is None:
                self.known = (run.t, None)
            elif self.known[1] is None and run.t - self.known[0] > 1.5:
                self.known = (self.known[0], hold)
            elif self.known[1] is not None and np.degrees(np.abs(hold - self.known[1])).max() > 6.0:     # a trip holds the arm where it reads, a few degrees of sag away
                raise Broken(f"the arm goes on with no torque in {sorted(run.c.let_go)}")
        else:
            self.known = None
        # after a B, or without the gamepad, the arm comes to rest and stays there: its goals, but for the few degrees of a hold taken anew from the readings
        if self.rest is not None and m.mode in ("arm", "moving") and self.rest[1] < run.t < self.rest[2]:
            if self.stands is None:
                self.stands = hold.copy()
            elif np.degrees(np.abs(hold - self.stands)[10:]).max() > 8.0:
                raise Broken(f"{self.rest[0]}, and the arm goes on")
        # a flat battery is told, whatever else is wrong and said
        if any("battery" in t for t in run.said[self.said:]) or not run.c.powered or run.c.battery.level != "critical" or m.mode in ("idle", "moving"):
            self.quiet_since = run.t
        self.said = len(run.said)
        if run.t - self.quiet_since > 30.0:
            raise Broken(f"a flat battery in {m.mode}, and no word of it for 30 s")


class Story:
    WATCH = Watch

    def __init__(self, seed, steps=10):
        self.random = random.Random(seed)
        self.run = self.begin()
        self.watch = self.WATCH(self.run)
        self.tilt, self.spike, self.dead, self.feet = 0.0, [None], False, (True, True)
        live_imu(self.run, tilt=lambda: self.tilt, spike=lambda: self.spike.pop() if len(self.spike) > 1 else None)
        alive = self.run.c.imu
        self.run.c.imu = lambda: None if self.dead else alive()
        self.run.c.feet = lambda: self.feet
        self.lines, self.steps = [], steps
        self.slipped, self.was_held, self.held = False, False, None        # a leg that has given way; what a hand or an object holds: (servo, its step)

    @staticmethod
    def begin():
        return begun()

    # ------------------------------------------------------------ time
    def go(self, seconds, until=None):
        for _ in range(max(1, round(seconds / config.LOOP_S))):
            self.run.go(seconds=config.LOOP_S)
            self.watch.look()
            if until is not None and until():
                return True
        return False

    def note(self, what):
        m = self.run.c.machine
        self.lines.append(f"{self.run.t:7.1f} s  {m.mode:7s} {what}")

    def type(self, line):
        self.note(f"typed {line}")
        if line == "shutdown":
            self.watch.off_asked = self.run.t
        self.run.c.lines.append(line)

    def press(self, name, seconds):
        self.note(f"{name} for {seconds:.1f} s")
        if name == "B":
            self.watch.off_asked = self.run.t + seconds
        self.run.c.pad.buttons[name] = True
        self.go(seconds)
        self.run.c.pad.buttons[name] = False
        self.go(0.1)

    # ------------------------------------------------------------ what a person does
    def command(self):
        r = self.random
        self.watch.rest = None
        k = r.randrange(12)
        if k < 3:
            self.type(f"go {r.choice(self.run.c.machine.targets)}")
        elif k == 3:
            self.type(r.choice(["stored", "free"]))
        elif k == 4:
            self.type("move {} {} {} {}".format(*(r.randint(-30, 30) for _ in range(3)), r.choice([50, 150])))
        elif k == 5:
            self.type(r.choice(["jaw open", "jaw close", "jaw 20"]))
        elif k == 6:
            self.type(r.choice(["park", "unpark", "shutdown", "stop", "pause", "start", "legs", "walk"]))
        elif k == 7:
            self.press("Y", r.choice([0.2, 1.2]))
        elif k == 8:
            self.press("B", r.choice([0.2, 1.2]))
            self.watch.rests("B pressed", 9.0)           # on a flat battery it parks ten seconds after it
        elif k == 9:
            self.press("A", r.choice([0.2, 0.2, 1.2]))
        elif k == 10:
            self.press(r.choice(["X", "RB", "LB"]), 0.2)
        else:
            self.type("park")

    # ------------------------------------------------------------ what goes wrong
    def fault(self):
        r, run, servos = self.random, self.run, self.run.port.servos
        k = r.randrange(15)
        if k == 14:
            self.stall(r.choice([0.06, 0.3, 1.0, 3.0]))
        elif k == 11:                                  # over within 1.5 s, or a push that it stands up to
            most = r.choice([12.0, 80.0])
            self.note(f"tips by {most:.0f} deg")
            for n in range(75):
                self.tilt = most * n / 74
                self.go(LOOP_S)
            if most < 30:
                self.tilt = 0.0
        elif k == 12:
            if self.held is None:
                i = r.choice(ARM_IDS)
                self.note(f"a hand holds servo {i} where it is")
                self.hold(servos[i])
            else:
                self.note("the hand lets go")
                self.free()
        elif k == 13:
            if self.held is None:
                self.note("something between the fingers")
                self.hold(servos[JAW], closing_only=True)
            else:
                self.note("what was held is free")
                self.free()
        elif k == 0:
            run.c.pad.on = not run.c.pad.on
            self.note(f"gamepad {'back' if run.c.pad.on else 'lost'}")
            self.watch.rests("the gamepad only back", 4.5) if run.c.pad.on else self.watch.rests("the gamepad lost")
        elif k == 1:
            self.dead = not self.dead
            self.note(f"IMU {'dead' if self.dead else 'back'}")
        elif k == 2:
            self.note("one garbage reading of the IMU")
            self.spike.append([r.uniform(-35, 35) for _ in range(3)] + [r.uniform(-20, 20) for _ in range(3)])
        elif k == 3:
            level = r.choice([64, 68, 70, 78, 78])
            self.note(f"battery at {level / 10} V")
            volts(run, level)
        elif k == 4:
            level, was = r.choice([50, 60]), servos[JAW].get("Present_Voltage")
            self.note(f"the battery sags to {level / 10} V for a moment")
            volts(run, level)
            self.go(r.choice([0.02, 0.06, 0.3]))
            volts(run, was)
        elif k == 5:
            i = r.choice(list(servos))
            servos[i].mute = not servos[i].mute
            self.note(f"servo {i} {'silent' if servos[i].mute else 'answers again'}")
        elif k == 6:
            i = r.choice(list(servos))
            self.note(f"servo {i} silent for a moment")
            servos[i].mute, was = True, servos[i].mute
            self.go(r.choice([0.02, 0.1, 0.4]))
            servos[i].mute = was
        elif k == 7:
            i = r.choice(ARM_IDS + [JAW] + LEG_IDS)
            self.note(f"servo {i} lets go")
            self.watch.excused.add(i)
            servos[i].let_go()
        elif k == 8:
            name = r.choice(config.STUDY_LEGS)
            by = r.choice([-1, 1]) * r.uniform(6, 25)
            self.note(f"{name} slips by {by:.0f} deg")
            self.watch.excused.add(config.LEG_IDS[name])
            self.slip(servos[config.LEG_IDS[name]], by)
            self.slipped = True
        elif k == 9:
            self.feet = r.choice([(True, True), (True, False), (False, False)])
            self.note(f"feet {self.feet}")
        else:
            i = r.choice(ARM_IDS)
            self.note(f"servo {i} reads {r.choice([60, 72])} C")
            servos[i].set("Present_Temperature", 72 if servos[i].get("Present_Temperature") < 70 else 30)

    def stall(self, seconds):
        """The computer does something else, a slow memory card say: no turn of the loop, and the servos go on to their last goals."""
        self.note(f"the computer stands still for {seconds:.2f} s")
        for _ in range(round(seconds / LOOP_S)):
            self.run.port.step(LOOP_S)
            self.run.t += LOOP_S
        self.watch.was = None                                        # they moved between two looks

    def hold(self, servo, closing_only=False):
        """Held where it stands: the servo answers and pushes. closing_only: an object, which the jaw can open away from."""
        step, at = servo.step, servo.true_position
        self.held, self.was_held = (servo, step), True

        def held(dt):
            step(dt)
            servo.true_position = max(servo.true_position, at) if closing_only else at
            servo.set("Present_Position", round(servo.true_position) % 4096)
        servo.step = held
        self.watch.excused.add(servo.id)

    def free(self):
        if self.held is not None:
            servo, step = self.held
            servo.step, self.held = step, None

    def slip(self, servo, by_deg, seconds=0.5):
        """The horn slips by so much and stays there: it answers, its torque on."""
        step, slip = servo.step, [0.0]

        def stepped(dt):
            before = servo.true_position
            servo.true_position = before - slip[0]
            step(dt)
            slip[0] = math.copysign(min(abs(slip[0]) + abs(by_deg) / seconds * dt * 4096 / 360, abs(by_deg) * 4096 / 360), by_deg)
            servo.true_position += slip[0]
            servo.set("Present_Position", round(servo.true_position) % 4096)
        servo.step = stepped

    # ------------------------------------------------------------ the whole of it
    def tell(self):
        r = self.random
        for _ in range(self.steps):
            (self.command if r.random() < 0.62 else self.fault)()
            self.go(r.choice([0.1, 0.5, 1.5, 4.0, 12.0]))
            if not self.run.c.powered:
                break
        return self.home()

    def home(self):
        """Everything is well again, and a person who does what is said gets the arm onto its pad, or is told to take it by hand."""
        run, m = self.run, self.run.c.machine
        self.note("everything is well again")
        self.watch.rest = None
        run.c.pad.on, self.dead, self.feet = True, False, (True, True)
        self.free()
        self.tilt = 0.0
        volts(run, 78)
        for servo in run.port.servos.values():
            servo.mute = False
            servo.set("Present_Temperature", 30)
        self.go(6.0)
        n = len(run.said)
        for line in ("stop", "park", "park", "stored", "jaw close", "park", "park"):
            if m.mode in ("park", "idle", "fallen") or not run.c.powered:
                break
            self.press("A", 0.2) if m.need_centre or run.c.link.lost else None
            self.type(line)
            self.go(1.0)
            self.go(60.0, until=lambda: m.mode in ("park", "arm") and m.pending is None and not m.parking)
        end = m.mode if run.c.powered else "off"
        excused = run.c.let_go or self.slipped or self.was_held          # then a line that asks for a hand is an end too
        if end not in ("park", "idle", "off", "fallen") and not (excused and any(w in t for t in run.said[n:] for w in BY_HAND)):
            raise Broken(f"no way home, and not told to take it by hand: {end}; {run.said[n:][-6:]}")
        return end


# ------------------------------------------------------------------ the modes alone, with both stances, the move between them and Walk
SETS, RESTANCE, DATA = library.load()
HUBS, TOLERANCE, STANDS = {name: s.hub[:10] for name, s in SETS.items()}, library.feet_tolerance(DATA), library.stands(DATA)
FASTEST_DEG = 2.7                    # of a target in one cycle: a motion takes 0.6, and starts from up to 2 beside it (motions.START_TOLERANCE)


class Modes:
    """ModeMachine with the real motions and the real guard, on a robot that stands where it is told to: a hundred times faster than Story.
    A step is a press, or something in the status that changes."""

    def __init__(self, seed, steps=25):
        self.random, self.steps, self.lines, self.said = random.Random(seed), steps, [], []
        r = self.random
        self.arm = armlib.load_arm()
        self.m = ModeMachine(sets=SETS, restance=RESTANCE, free=armlib.FreeControl(self.arm))
        self.st = Status(jaw=0.0, jaw_open=False, on_feet=True)
        stance = r.choice(list(SETS))
        self.st.present = (SETS[stance].hub if r.random() < 0.7 else SETS[stance].park).copy()
        self.t, self.pose, self.told, self.asked, self.rest_by = 0.0, None, 0.0, None, None
        self.halted = False
        self.see()
        self.press("start")
        self.go(1.0)

    def see(self):
        """What the controller reads off the robot: its stance, its feet and the jaw."""
        st = self.st
        legs = st.present[:10]
        if getattr(self, "legs_seen", None) is None or not np.array_equal(legs, self.legs_seen):
            self.legs_seen = legs.copy()
            self.stance = armlib.stance_of(self.arm_for_feet, legs, HUBS, TOLERANCE, STANDS)
        st.stance = self.stance or "none"
        st.feet_in_tolerance = self.stance is not None and (self.stance == "walking" or self.m.mode != "walk")
        st.jaw_open = st.jaw >= self.m.jaw_open - 0.05

    arm_for_feet = armlib.load_arm()

    def cycle(self, *intents):
        m, st, was = self.m, self.st, self.pose
        self.see()
        for i in intents:
            if i.kind in ASKED and not (self.t < self.silent_until and m.mode in ("arm", "moving", "park")):     # then the controller answers it, not the machine
                self.asked = (self.t, i.kind, m.mode, m.player.motion, m.player.paused)
        there = st.present
        if self.t < self.silent_until:           # as the controller has it: a stop goes with it
            st.present, intents = None, [*(i for i in intents if i.kind == "stop"), gp.Intent("stop", why="watch")] if m.mode in ("arm", "moving", "park") else intents
        out = m.cycle(list(intents), st)
        st.present = there
        self.t += LOOP_S
        if out.messages:
            self.told = self.t
            self.said += [t for t in out.messages if t not in self.said[-3:]]
        if self.asked and (out.messages or (m.mode, m.player.paused) != (self.asked[2], self.asked[4]) or m.player.motion is not self.asked[3]):
            self.asked = None
        if self.asked and self.t - self.asked[0] > 0.2:
            raise Broken(f"{self.asked[1]}: no word, and nothing moved")
        if out.torque_off or out.halt:
            self.halted = True
            return
        if out.pose is not None:
            pose = np.array(out.pose, float)
            if was is not None:
                step = np.degrees(np.abs(pose - was))
                if step.max() > FASTEST_DEG:
                    raise Broken(f"the target jumped {step.max():.1f} deg in one cycle")
                between = getattr(m.player.motion, "between", False) or getattr(m.player.motion, "to_a_dead_end", False)
                if between and not st.feet_off_ground and step[:10].max() > 1e-6:
                    raise Broken("the legs move between the stances, or on a way back that something held, with a foot on the ground")
                if self.rest_by is not None and step.max() < 1e-9:          # it is at rest, and stays so for its time
                    self.rest_by = min(self.rest_by, self.t)
                elif self.rest_by is not None and self.rest_by < self.t < self.rest_until:
                    raise Broken(f"{self.rest_why}, and it {'still' if self.moving_s else 'suddenly'} moves")
                self.moving_s = self.moving_s + LOOP_S if step.max() >= 1e-9 else 0.0
            motion = m.player.motion
            if m.mode == "moving" and motion is not None and motion.jaw is not None and not jaw_inside(out.jaw, (motion.jaw[0] - 1e-9, motion.jaw[1] + 1e-9)):
                raise Broken(f"the jaw's goal {math.degrees(out.jaw):.1f} deg is outside the range of {motion.name}")
            st.present, self.pose = pose, pose
        elif out.arm is not None:
            self.pose = None
            if out.walk is not None and (st.link_lost or not st.imu_ok) and any(out.walk[:3]):
                raise Broken("a walking command without a link or an IMU")
            walked = STANDS["walking"][0] if not m.held else st.present[:10]
            st.present = np.r_[walked + (np.radians(0.3) * np.random.default_rng(round(self.t * 50)).normal(size=10) if not m.held else 0.0), out.arm]
        if out.jaw is not None:
            st.jaw = float(np.clip(st.jaw + np.clip(out.jaw - st.jaw, -0.1, 0.1), self.blocked, 2.0))
        if m.mode == "arm" and st.battery == "critical" and not st.let_go and self.t - self.told > 45.0:       # of a servo without torque the controller tells once a second
            raise Broken("a flat battery, the arm off its pad and at rest, and nothing said for 45 s")

    def rests(self, why, seconds=math.inf):
        """From 2.5 s from now on nothing moves, and once it is at rest neither, for so long or until the next step."""
        self.rest_by, self.rest_until, self.rest_why = self.t + 2.5, self.t + seconds, why

    rest_until, moving_s = math.inf, 0.0
    silent_until = -1.0
    blocked = -0.2                       # rad: what lies between the fingers keeps the jaw this far open

    def go(self, seconds, until=None):
        for _ in range(max(1, round(seconds / LOOP_S))):
            if self.halted:
                return False
            self.cycle(*self.stick)
            if until is not None and until():
                return True
        return False

    stick = ()

    def note(self, what):
        self.lines.append(f"{self.t:7.1f} s  {self.m.mode:7s} {what}")

    def press(self, kind, value=None):
        self.note(kind if value is None else f"{kind} {value}")
        self.cycle(gp.Intent(kind, value))

    def act(self):
        r, m, st = self.random, self.m, self.st
        self.stick, self.rest_by = (), None
        well = not (st.link_lost or st.let_go or st.leg_off or st.fallen or st.feet_off_ground or self.blocked > 0) and st.imu_ok and self.t > self.silent_until
        if m.mode == "moving" and m.player.at_rest and any("press A, and it goes to its pad" in t for t in self.said[-1:]) and well and r.random() < 0.5:
            self.press(r.choice(["go", "pause", "park"]))                 # the promise is kept, whatever the battery reads by now
            self.go(90.0, until=lambda: m.mode in ("park", "arm") and m.pending is None and not m.parking and not m.stopping)
            if m.mode != "park":
                raise Broken(f"promised to its pad by the next press, and it ends in {m.mode}")
            return
        if m.mode == "arm" and not st.link_lost and not st.critical and r.random() < 0.2:
            m.selected, m.dropped, m.arm_mode = r.randrange(len(m.targets)), None, "stored"
            self.press("go")
            self.go(r.uniform(0.5, 4.0))
        if m.mode == "moving" and not m.player.paused and not st.link_lost and r.random() < 0.5:         # what comes together seldom, and left the arm without a stop once
            if r.random() < 0.3:
                self.press("park")
            if r.random() < 0.5:
                self.press("pause")
            else:
                st.link_lost, m.need_centre = True, True
                self.note("the link is lost")
            self.go(r.choice([0.1, 0.5, 3.0]))
            st.battery, st.hot = r.choice([("critical", False), ("ok", True)])
            self.note(f"battery {st.battery}{', a servo hot' if st.hot else ''}")
            self.go(r.choice([0.1, 3.0]))
            st.link_lost = False
            self.go(1.0)
            if r.random() < 0.3:
                st.battery, st.hot = "ok", False
                self.note("both are well again")
                self.go(1.0)
            if r.random() < 0.7 and m.mode in ("arm", "moving"):
                self.press(r.choice(["go", "pause", "park"]))
                self.go(r.choice([0.1, 0.5, 1.0]))
                if r.random() < 0.5:
                    self.press("stop")
                    self.rests("asked to stop", 9.5 if st.critical else math.inf)
                elif m.mode in ("arm", "moving"):
                    st.link_lost, m.need_centre = True, True
                    self.note("the link is lost")
                    self.rests("the link lost")
            return
        k = r.random()
        if k < 0.2:
            if m.jogging:                    # typed: controller._terminal
                self.press("arm_mode", "stored")
            else:
                m.selected, m.dropped, m.arm_mode = r.randrange(len(m.targets)), None, "stored"
                self.press("go")
        elif k < 0.26:
            self.press("mode", "arm" if m.mode == "walk" else "walk")
        elif k < 0.36:
            self.press("unpark" if m.mode == "park" else "park")
        elif k < 0.41:
            self.press("arm_mode", r.choice(["free", "stored"]))
        elif k < 0.49:
            way = tuple(r.choice([-1.0, -0.5, 0.0, 0.5, 1.0]) for _ in range(3))
            self.note(f"the stick at {way}")
            self.stick = (gp.Intent("walk", (0.1 * way[0], 0.0, 0.0, False)),) if m.mode == "walk" else (gp.Intent("jog", {"move": way, "turn": (0.0, 0.0, 0.0)}),)
        elif k < 0.57:
            self.press("stop")
            if m.mode in ("arm", "moving"):          # on a flat battery or a hot servo it parks ten seconds after a B
                self.rests("asked to stop", 9.5 if st.critical else math.inf)
        elif k < 0.61:
            self.note("a watch trips")
            self.cycle(gp.Intent("stop", why="watch"))
        elif k < 0.66:
            self.press("jaw_to", r.choice([m.jaw_open, m.jaw_closed, 0.3]))
        elif k < 0.70:
            self.press("pause")
        elif k < 0.74:
            self.press("stance", r.choice(["walking", "study"]))
        elif k < 0.76:
            self.press(r.choice(["start", "legs"]))
        elif k < 0.82:
            st.feet_off_ground = not st.feet_off_ground
            st.on_feet = not st.feet_off_ground
            self.note("lifted" if st.feet_off_ground else "set down")
        elif k < 0.87:
            st.link_lost = not st.link_lost
            m.need_centre = m.need_centre or st.link_lost
            self.note("the link is lost" if st.link_lost else "the link is back")
            if m.mode in ("arm", "moving"):          # the press that brings it back moves nothing, and a hot servo or a flat battery gives five seconds
                self.rests("the link lost" if st.link_lost else "the link only back", math.inf if st.link_lost else 4.5)
        elif k < 0.92:
            st.battery, st.hot = r.choice(["ok", "ok", "low", "critical"]), r.random() < 0.2
            self.note(f"battery {st.battery}{', a servo hot' if st.hot else ''}")
        elif k < 0.94:
            st.imu_ok = not st.imu_ok
            self.note(f"IMU {'back' if st.imu_ok else 'dead'}")
        elif k < 0.97:
            self.blocked = -0.2 if self.blocked > 0 else r.choice([0.1, 0.6])
            st.jaw = max(st.jaw, self.blocked)
            self.note(f"the jaw {'is free' if self.blocked < 0 else f'held {math.degrees(self.blocked):.0f} deg open'}")
        elif k < 0.98:
            st.let_go = () if st.let_go else (r.choice(ARM_IDS),)
            self.note(f"without torque: {st.let_go}")
        elif k < 0.988:
            st.leg_off = not st.leg_off
            self.note("a leg stands far off" if st.leg_off else "the leg is back")
        elif k < 0.996:
            self.note("a servo is silent for a moment: no posture is read")
            self.silent_until = self.t + r.choice([0.1, 0.4])
        else:
            st.fallen = True
            self.note("fallen")
        if k < 0.42 and r.random() < 0.2:        # impatient
            self.press(r.choice(["go", "park", "start"]))

    def tell(self):
        r = self.random
        for _ in range(self.steps):
            self.act()
            self.go(r.choice([0.1, 0.4, 1.0, 3.0, 10.0, 30.0]))
            if self.halted:
                return "off"
        return self.home()

    def home(self):
        m, st = self.m, self.st
        self.note("everything is well again")
        self.stick, self.rest_by, self.blocked = (), None, -0.2
        st.link_lost, st.battery, st.hot, st.imu_ok, st.let_go, st.leg_off, st.feet_off_ground, st.on_feet = False, "ok", False, True, (), False, False, True
        self.go(3.0)
        n = len(self.said)
        for lifted in (False, False, True, True, False):
            if self.halted or m.mode in ("park", "idle", "fallen"):
                break
            st.feet_off_ground, st.on_feet = lifted, not lifted
            for kind in ("stop", "park"):
                self.press(kind)
                self.go(90.0, until=lambda: m.mode in ("park", "arm", "walk") and m.pending is None and not m.parking and not m.stopping)
        end = "off" if self.halted else m.mode
        if end not in ("park", "idle", "off", "fallen"):
            raise Broken(f"no way home, and not told to take it by hand: {end}; {self.said[n:][-6:]}")
        return end


# ------------------------------------------------------------------ the walk
class Walking(Run):
    """The robot at its walking hub, with both sets, and a made-up policy: it stands where the real one does, and sways its legs on a command."""

    def __init__(self):
        super().__init__()
        hub = SETS["walking"].hub
        for name, angle in zip(config.ARM, hub[10:]):
            self.put(config.ARM_IDS[name], angle)
        for name, angle in zip(config.STUDY_LEGS, hub[:10]):
            self.put(config.LEG_IDS[name], angle)
        arm = armlib.load_arm()
        self.c = controller.Controller(self.c.hwi, SETS, RESTANCE, arm=arm, free=armlib.FreeControl(arm), settle=settle.Settle.predicted(arm, PREDICTED),
                                       say=self.said.append, feet_tolerance=TOLERANCE, stands=STANDS)
        self.c.start_checks()
        self.step, self.goals = None, None

    def go(self, *lines, seconds=2.0, until=None):
        self.c.lines.extend(lines)
        for _ in range(round(seconds / LOOP_S)):
            self.step = self.c.cycle(now=self.t)
            if self.step.policy:
                sway = np.radians(8) * np.sin(2 * math.pi * self.t / 0.54) * np.array([0, 0, 1, 0, 1, 0, 0, -1, 0, -1]) if any(self.step.commands[:3]) else 0.0
                to = np.array(STANDS["walking"][0]) + sway
                was = np.array([self.c.hwi.goals[n] for n in config.STUDY_LEGS])
                self.c.hwi.set_legs(was + np.clip(to - was, -LOOP_S * 5.24, LOOP_S * 5.24))
            self.port.step(LOOP_S)
            self.t += LOOP_S
            if until is not None and until():
                return True
        return until is None


class WalkWatch(Watch):
    """And what the walk itself must keep to."""

    def look(self):
        super().look()
        run, c = self.run, self.run.c
        m, step = c.machine, run.step
        goals = np.degrees([math.nan if config.LEG_IDS[n] in self.excused else c.hwi.goals.get(n, math.nan) for n in config.STUDY_LEGS])
        none = np.array([config.LEG_IDS[n] in c.hwi.no_goals for n in config.STUDY_LEGS])
        if getattr(self, "goals", None) is not None:
            goals = np.where(none, self.goals, goals)        # what it was sent last. One that was silent as the robot stepped on may be a stride behind
            most = np.where(self.none, 15.0, 7.0)
            if np.nanmax(np.abs(goals - self.goals) - most, initial=-1.0) > 0.0 and m.mode != "park":
                raise Broken(f"a leg's goal jumped {np.nanmax(np.abs(goals - self.goals)):.1f} deg in one cycle")
        self.goals, self.none = goals, none
        walks = step is not None and step.policy and any(step.commands[:3])
        if step is not None and step.policy:                # parked, the arm would strike the legs, and its shaking tires the neck mount in minutes (hollow/STRENGTH.md)
            off = max((abs(ft.steps_to_rad(run.port.servos[i].get("Goal_Position")) - angle) for i, angle in zip(ARM_IDS, SETS["walking"].hub[10:]) if i not in c.hwi.no_goals | self.limp), default=0.0)      # a limp one is sent none
            if not off <= modes.CARRY_RAD:
                raise Broken(f"the policy has the legs with the arm {math.degrees(off):.0f} deg off its carry posture")
        self.bad = getattr(self, "bad", {})
        for why, holds in {"a servo without torque": bool(c.let_go), "no gamepad": c.link.lost, "a dead IMU": c.last_imu is None,
                           "a silent servo": c.silent_s >= controller.SILENT_S and not m.stepping_on, "the pause": m.paused}.items():
            self.bad[why] = self.bad.get(why, 0) + 1 if walks and holds else 0
            if self.bad[why] > 0.3 * config.LOOP_HZ:
                raise Broken(f"it walks on for more than 0.3 s with {why}")
        self.flat = getattr(self, "flat", 0.0) + LOOP_S if walks and c.battery.level == "critical" else 0.0
        if self.flat > 4.0:
            raise Broken("it walks on for more than 4 s on a flat battery")
        self.off = getattr(self, "off", 0.0) + LOOP_S if m.mode == "walk" and m.paused and step is not None and step.policy else 0.0
        if self.off > 4.0:                                  # half a second to stand still, two to read the soles, and once more where a push disturbs them
            raise Broken("4 s after a stop the legs are still the policy's")


class Walks(Story):
    WATCH = WalkWatch

    @staticmethod
    def begin():
        run = Walking()
        run.go("start", seconds=2.5)
        run.c.pad = Pad(run)
        run.go("jaw open", seconds=2.5)
        run.go("walk", seconds=0.5)
        run.go(seconds=1.0)
        return run

    def command(self):
        r, m, pad = self.random, self.run.c.machine, self.run.c.pad
        k = r.random()
        if k < 0.25:
            self.press("A", 0.2)
        elif k < 0.6:
            over = r.choice([-0.8, 0.0, 0.8, 0.8])
            self.note(f"the stick at {over}")
            pad.axes = {"left_y": over, "left_x": 0.0, "right_x": r.choice([0.0, 0.0, 0.5]), "right_y": 0.0}
        elif k < 0.7:
            self.press("Y", 0.2)
        elif k < 0.78:
            self.press("Y", 1.2)
        elif k < 0.84:
            self.type(r.choice(["stop", "pause", "arm", "walk", "park", "unpark", "jaw open"]))
        elif k < 0.9:
            self.press(r.choice(["B", "X", "LB"]), 0.2)
        else:
            super().command()

    def home(self):
        self.run.c.pad.axes = {}
        return super().home()


class LoosePlug:
    """And once in each story a plug of a servo chain has no contact: every servo behind it is silent and without power, and comes back
    limp, with the settings that it keeps. Without its torque the arm falls, and a leg gives way by up to 15 degrees; and in every other story a goal alone switches a servo on."""
    CHAINS = ([config.LEG_IDS[n] for n in config.LEGS_LEFT], [config.LEG_IDS[n] for n in config.LEGS_RIGHT], [*ARM_IDS, JAW])
    out = None

    def __init__(self, seed, *more):
        super().__init__(seed, *more)
        self.lights = ["on"] if seed % 2 else []
        self.drags = seed >= 6000 and seed % 4 > 1       # (below that are the stories that the tests know)
        for i in ARM_IDS + LEG_IDS:
            self.falls(self.run.port.servos[i], math.inf if i in ARM_IDS else 15.0)

    @staticmethod
    def falls(servo, most_deg):
        step, gone = servo.step, [0.0]

        def stepped(dt):
            step(dt)
            load = servo.external_nm(servo) if math.isinf(most_deg) else 1.0
            gone[0] = 0.0 if servo.get("Torque_Enable") else gone[0]
            if not servo.get("Torque_Enable") and abs(load) > 0.15 and gone[0] < most_deg:
                gone[0] += 60.0 * dt
                servo.true_position += math.copysign(60.0 * dt * 4096 / 360, load)
                servo.set("Present_Position", round(servo.true_position) % 4096)
        servo.step = stepped

    def tell(self):
        was, simbus.GOAL = simbus.GOAL, self.lights
        try:
            return super().tell()
        finally:
            simbus.GOAL = was

    def fault(self):
        r, servos, run = self.random, self.run.port.servos, self.run
        if self.out is not None or r.random() < 0.5:
            return super().fault()
        chain = r.choice(self.CHAINS)
        self.out = behind = chain[r.randrange(len(chain)):]
        seconds, said = r.choice([0.02, 0.06, 0.2, 1.0, 4.0, None]), len(run.said)
        self.note(f"the plug before servo {behind[0]} is out {'for good' if seconds is None else f'for {seconds} s'}")
        self.was_held = True                             # a hand may be asked for at the end
        self.watch.limp.update(behind)
        for i in behind:
            servos[i].power_cycle()
            servos[i].mute = True
        if self.drags:                                   # it pulls the data line down as well
            deaf = [servo for servo in servos.values() if not servo.mute]
            for servo in deaf:
                servo.mute = True
            self.go(min(seconds or 1.0, 0.1))
            for servo in deaf:
                servo.mute = False
        self.go(seconds or 1.2)                          # each is told at once, and then once a second: after a moment in which all were silent, within that second
        if (seconds or 1.2) > 1.0 and run.c.powered and not any(f"servo {behind[0]}" in t for t in run.said[said:]):
            raise Broken(f"no word of servo {behind[0]}: {run.said[said:]}")
        if seconds is not None:
            for i in behind:
                servos[i].mute = False


class StoryPlugs(LoosePlug, Story):
    pass


class WalksPlugs(LoosePlug, Walks):
    pass


def try_seed(seed, steps=None, kind=Story):
    """(how it ended, the story's lines) or (None, what broke and the story)."""
    story = kind(seed, *([] if steps is None else [steps]))
    try:
        return story.tell(), story.lines
    except Exception as e:                      # an exception of the program's own is the worst break of all
        import traceback
        where = "" if isinstance(e, Broken) else " at " + traceback.format_exc().strip().splitlines()[-3].strip()
        return None, [f"{type(e).__name__}: {e}{where}", *story.lines, *(f"           said: {t}" for t in (story.said if kind is Modes else story.run.said)[-8:])]


if __name__ == "__main__":
    kind, first, last = {"story": Story, "walks": Walks, "modes": Modes, "plugs": StoryPlugs, "walks_plugs": WalksPlugs}[sys.argv[1]], int(sys.argv[2]), int(sys.argv[3])
    ends = {}
    for number in range(first, last):
        ended, told = try_seed(number, kind=kind)
        ends[ended] = ends.get(ended, 0) + 1
        if ended is None:
            print(f"seed {number}: " + "\n    ".join(told), flush=True)
    print({k or "broken": v for k, v in ends.items()})
