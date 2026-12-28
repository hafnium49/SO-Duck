"""The program's cycle: what the fork's walking script calls once per loop (DESIGN 7.5; robot/INSTALL.md).

Controller.cycle() reads the seventeen servos (or uses the read the walking script just made),
takes the gamepad and the terminal, works out the robot's status, runs the mode machine and
the watches, writes the held legs, the arm and the jaw, and tells the walking script whether to
run the policy this cycle and with which commands. The policy itself, its observation and its
leg targets stay in the walking script, upstream's code, untouched (DESIGN 7.5's rule).

What the walking script does with a Step:
- step.policy False: it does not run the policy, and writes nothing to the legs; the
  controller holds them (or they are off, in Idle).
- step.policy True: it runs the policy with step.commands as its last_commands (walking x, y,
  yaw, then the four head-command inputs) and writes the legs as before. The arm and the jaw
  are written by the controller.
- step.imu, unless None: the walking script gives the policy this reading in place of the IMU's, which is
  dead: how the robot last stood still. On it the policy comes to a stand (spikes/walking). For a slip of a few cycles, the last reading.
- step.events: the gait trim, projector and sound requests of upstream's bindings.
- step.halt: stop the loop and halt the Pi; torque is already off.
"""

import gc
import gzip
import json
import math
import re
import signal
import statistics
import threading
import time
from collections import deque
from contextlib import contextmanager
from pathlib import Path
from dataclasses import dataclass, field

import numpy as np

from . import arm as armlib
from . import commands as cmdline
from . import config
from . import feetech as ft
from . import gamepad as gp
from . import guard
from . import settle as settling
from .arm import JAW_SPEED
from .modes import ASKED, STILL_MOVES, ModeMachine, Status, soles_level
from .watches import BatteryWatch, FallWatch, ImuWatch, LetGoWatch, SaturationWatch, TemperatureWatch, turned, walks_from

SATURATION = Path(__file__).resolve().parent / "data" / "saturation.json"   # predicted figures (tools/saturation.py)
FALL_TILT_DEG = 35.0                 # ASSUMED (spikes/falls): the trunk's turn at which the fall watch acts
FALL_TORQUE_LIMIT = 150              # ASSUMED (spikes/falls): each arm servo's Torque_Limit once fallen, 0.1 %

FEET_TOLERANCE = (5.0, 3.0)          # mm, deg: ASSUMED, for a Controller built without a file's (the tests). cli run gives each set's own from the search and refuses a file that states none (DESIGN 7.6)
STILL_SPEED = 0.1                    # rad/s: every leg slower than this, for the pickup's correction
STILL_RANGE = 0.08                   # rad: every leg joint inside this range. In 560 simulated walks the widest joint swung 0.12 at the least while the policy stepped.
#                                      Standing it hunts by 0.045 with 2 deg of play in the gears (0.05, before 2026-12-28, was close for worn ones)
SINKS = 0.06                         # rad: and none goes one way by more than this over that time, by the line through its readings: a leg that gives way does (7 deg/s and more)
STILL_SINGLE = 0.15                  # rad: and no single reading further from another than this
STILL_S = 0.5                        # s: all that for this long, with the walking command zero: standing still (ASSUMED)
FALLEN_KEPT_S = 10.0
ASIDE_S = 5.0
SILENT_S = 0.2                       # a servo that has not answered for this long ends a walk (ASSUMED)
UNSAID = 10                          # (call) turns: as long as SILENT_S. After so many lost questions in a row a limp servo is asked once a second again, for each costs the loop its time
ASKED_AFTER = 3                      # so many have to say whether they kept their torque
DARK_S = SILENT_S                    # all of them silent for longer: the stop, as a rule, and no goal is sent until one has said that it kept its torque. Until then a walk goes on as it did
JAW_OPEN_TOLERANCE = math.radians(3.0)
STOOD_CYCLES = 50                    # 1 s of accelerometer readings while standing still ...
STOOD_DOUBT = 1 + round(ImuWatch.WALKING_S * config.LOOP_HZ)   # ... of which the newest may be a frozen IMU's, not yet noticed
SOLES_CYCLES = 100                   # 2 s of both, legs and accelerometer, for what the soles read: over 1 s a robot that sways a little read up to 0.8 deg of twist that is not there
JOG_ON_S = 3.0                           # (call) 15 cm at the highest speed, or a quarter turn of the wrist
ARM_STOP_S = 2.0                         # s: longer than any stop along a path takes
LIFTED_S = 0.5                           # (call) in the air for so long, the robot was carried, and what the soles read of the floor is no longer true
OPEN_READS = 3                           # a switch open for fewer readings in a row than this has bounced: no foot is off the floor
TWIST_DEG = 1.0                      # the soles against each other: the reaches were tried with this much (spikes/walking/reach.py)
MOVED_DEG = 2.0                      # the soles' twist against what stage 3 or 5 left, at two readings in a row: as stage 5 judges it (stage_robot.SLIPPED_DEG)
UNTWIST_DEG_S = 0.5                  # how fast the program moves each ankle's zero for more than that
ARM_SAG_DEG = 1.0                    # ... an arm joint: its predicted error at rest and this, for backlash and offsets (ASSUMED)
LEG_SAG_DEG = 5.0                    # how far a held leg may rest off its goal (ModeMachine.sag): twice what the walking simulation shows
LOW_P, LOW_P_S = 2, 1.0              # stiffness at start-up and how long it is kept, as upstream's turn_on
NO_SERVO = "no servo answers"
SLOW_S, SLOW_TURNS = 0.03, 13        # (call) so many turns of a walk's last fifty over 30 ms end it: stage 5 lets one in twenty take over 25
FALL_TURN_S = 0.06                   # (call) for longer no single long turn's reading of the gyro turns the trunk: a garbage one would make a fall
UNHEARD = 5                          # (call)
LEG_QUIET = 3                        # (call) reads on end without an answer: from then on a leg's servo gets no goals in a walk until it has said that it kept its torque. One that misses a read or two walks on
FLAT_AGAIN_S = 20.0                  # (call) a flat battery is told at least so often, whatever else is wrong
FLAT = "battery critical: hold the robot by its body, or set it on its stand. If the arm is on its pad hold B, else hold Y, and if that is refused press the stop: the arm drops. Then charge it"
LIES_DEG, LIES_S = 60.0, 0.5         # (call) no stored posture leans the trunk by more than 55 degrees
ARM_OFF_DEG = 10.0                   # (call) twice what the arm may be off its carry posture as a walk begins (modes.CARRY_RAD)
LET_GO_PERIOD_S = 1.0
WEAK_READS = 5                       # (call)
AGAIN_S = 10.0                       # (call) a servo that is overloaded twice within this pushes against something. By the data sheet its next goal clears the overload: then each shows in one reading
LET_GO_BITS = 1 << 2 | 1 << 5         # temperature and overload in a servo's status byte: it may have let go
SILENT = "did not answer"
ZERO_READS = 3                       # (call) cycles in which a reading of nothing at all is taken for a slip on the wire: a walk goes on for five on a frozen one
HOT_S, HOT_LESS_C = 1.0, 3.0         # (call)
HOT_LAG = math.radians(5.0)          # (call) a hot servo that is so far off its goal is hot because something holds it: it is not driven on (stage 2 moves the arm under the same rule)
ARM_PLASTIC_C = 55.0                 # (call) the arm's servos sit in printed PLA, which softens from here (hollow/STRENGTH.md) and holds its load while it does
HOT = "too hot"                      # near its own limit (watches.TemperatureWatch)
HAND_S = 3.0                          # a person beside the robot has it by its body
SQUEEZE = math.radians(2.5)          # (call) the jaw's goal beyond the cube; an empty jaw still reads inside the way back's range
UPRIGHT_DEG = 10.0                   # (call) on one foot switch the trunk stands as its legs have it, within this
BLOCKED_S = 0.4                       # s: a jaw that stands still so long, well short of its goal, has something between the fingers
CAUGHT_DEG, CAUGHT_S = 3.0, 0.3       # (call) legs that move in the air carry nothing and follow within 0.6 degrees in simulation: one so far behind is held by something
LEFT_DEG, LEFT_S = 1.5, 1.0           # the same once they have arrived: they settle within half a second
AIR_TRIM = math.radians(1.0)          # (call) that is 0.4 N m at the legs' stiffness; a leg that hangs asks 0.3 at the hip
EASED, EASE_RATE = math.radians(5.0), math.radians(10.0)      # (call) rad, rad/s: where the legs stand off a path's first posture they go there so fast, and not in one cycle
HUB_S = 2.0                          # s at the hub with both feet down and still, before how it stands counts as upright (settle.Upright)
HUB_STILL = math.radians(0.3)        # (call) rad: still is that the trunk kept within so much of its mean in that time
HUB_SAME = math.radians(0.06)        # (call) rad: and that its two halves agree so well. A trunk that comes to rest is not still yet, nor is a bad reading of the gyro over
SWINGS_S = 2.2                       # s: a trunk that never stands still there rocks over the play in its gears, once in about so long. Its upright is the middle of the swing, from
#                                      two means over so long and a second apart, once they have agreed for a second. A hand that comes and goes has them agree for a moment
SWING_SAME = 0.45                    # (call) and there they may differ by this share of the swing as well: over one that takes 1.6 or 2.7 s they do, by up to 0.4 of it
HUB_MOVED = math.radians(1.0)        # (call) rad: further than this from what was taken as upright, it was held or moved: nothing is known until it is taken anew
LEG_OFF_DEG, LEG_OFF_S = 10.0, 0.5   # (call) a held leg joint further off its target for so long has slipped or gives way: LEG_SAG_DEG is allowed for sag
TOLD_AGAIN_S = 5.0                   # s: a state that lasts is told at once, and then this often
LIMP_LEG = ". Take hold of the robot by its body with one hand and press the stop with the other: the arm drops"
SETTLED_S = 0.3                      # the arm on its targets for this long: settled, for the pickup's correction


@dataclass
class Step:
    policy: bool = False
    commands: list = field(default_factory=lambda: [0.0] * 7)
    paused: bool = True
    fast: bool = False
    events: list = field(default_factory=list)
    halt: bool = False
    messages: list = field(default_factory=list)
    imu: np.ndarray = None           # with a dead IMU, or in a slip of its wire: the reading (gyro, accelerometer) to give the policy instead


class StillWatch:
    """Standing still: the walking command zero for STILL_S, and every leg joint inside STILL_RANGE all that time.

    From the angles, not the speeds: a speed reading is noisy, and one high value must not count as walking.
    Noise is taken off by the mean of each fifth of the window, a tenth of a second against a stride of 0.54 s;
    STILL_SINGLE is allowed to single readings. A cycle without all ten legs is left out; with fewer
    than half of them in the window nothing is said to stand."""

    def __init__(self):
        self.since, self.seen = None, deque()        # since: when the command went to zero
        self.standing = False

    def update(self, t, legs, command_zero):
        self.standing = self._stands(t, legs, command_zero)
        return self.standing

    def _stands(self, t, legs, command_zero):
        if not command_zero:
            self.since = None
            self.seen.clear()
            return False
        if self.since is None:
            self.since = t
        if legs is not None:
            self.seen.append((t, np.asarray(legs, float)))
        while self.seen and t - self.seen[0][0] > STILL_S + 1e-9:
            self.seen.popleft()
        if t - self.since < STILL_S - 1e-9 or len(self.seen) < STILL_S * config.LOOP_HZ / 2:
            return False
        rows = np.array([q for _, q in self.seen])
        if not (rows.max(axis=0) - rows.min(axis=0)).max() < STILL_SINGLE:
            return False
        each, over = divmod(len(rows), 5)                # the first fifths are one longer where it does not divide
        starts = np.arange(5) * each + np.minimum(np.arange(5), over)
        means = np.add.reduceat(rows, starts) / np.diff(np.r_[starts, len(rows)])[:, None]
        times = np.array([t for t, _ in self.seen])
        times -= times.mean()
        sinks = np.abs(times @ rows) / (times @ times) * STILL_S > SINKS
        return bool((means.max(axis=0) - means.min(axis=0)).max() < STILL_RANGE and not sinks.any())

    def mean(self):
        """The leg angles over the window."""
        return np.mean([q for _, q in self.seen], axis=0)


DIGITS = re.compile(r"(\.\d{6})\d+")          # a millionth is far below a servo's step (0.0015 rad), and the ten digits after it would be half of a file


class Recorder:
    """Telemetry of every cycle, in memory (DESIGN 7.5: nothing is written unless a recording is asked for).

    One row a cycle: the time, the mode, the goals sent (legs in the study's order and the arm, rad), the
    positions read at the cycle's start (posture16 order), the jaw, each servo's load (0.1 % of its largest
    torque, signed) and temperature, the bus voltage, the foot switches, the IMU (gyro, then accelerometer),
    and the bus and cycle times. The walking script adds the leg goals it wrote (note). robot/tools/latency.py
    reads it: command against actual, and the loop's timing (BUILD_PLAN sections 5 and 10)."""

    def __init__(self, seconds=120):
        self.rows = deque(maxlen=int(seconds * config.LOOP_HZ))

        self.aside, self.dropped = deque(maxlen=int(ASIDE_S * config.LOOP_HZ)), False

    def add(self, **row):
        """What was passed over just before goes in first, and its first row says how long the time is that is missing before it."""
        if self.aside:
            if self.dropped and self.rows:
                self.aside[0]["gap"] = self.aside[0]["t"] - self.rows[-1]["t"]
            self.rows.extend(self.aside)
            self.aside.clear()
            self.dropped = False
        self.rows.append(row)

    def pass_over(self, **row):
        """A cycle in which nothing happens, such as the robot parked: only the last few seconds are kept, for what may come of them."""
        self.dropped = self.dropped or len(self.aside) == self.aside.maxlen
        self.aside.append(row)

    def note(self, **fields):
        """Add to this cycle's row what was done after the controller's cycle (the policy's leg goals)."""
        if self.rows:
            self.rows[-1].update(fields)

    def save(self, path):
        """One row a line. A name that ends in .gz is packed, to a ninth: stage 3 files a hundred motions, 450 MB unpacked, on the Duck's own card."""
        with gzip.open(path, "wt", compresslevel=1, encoding="utf-8") if str(path).endswith(".gz") else open(path, "w", encoding="utf-8") as stream:
            for row in self.rows:
                text = json.dumps({k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in row.items()})
                stream.write(DIGITS.sub(r"\1", text) + "\n")


def start_checks(bus, files=(), devices=(), fixture=None):
    """DESIGN 7.5: each start check with its own message, as (what, ok, message). files, devices:
    (what, path) pairs. Then every one of the seventeen servos must answer, and the old head IDs must not."""
    from pathlib import Path
    results = []
    for what, path in list(files) + list(devices):
        ok = path is not None and Path(path).exists()
        results.append((what, ok, f"{what}: {'found' if ok else 'missing'} ({path})"))
    ids = list((config.ARM_IDS if fixture else config.ALL_IDS).values())
    missing = [i for i in ids if not bus.ping(i)]
    passed = "all seven arm servos answer" if fixture else "all seventeen servos answer"
    results.append(("servos", not missing, passed if not missing else f"servos not answering: {missing}"))
    if fixture:
        legs = [i for i in config.LEG_IDS.values() if bus.ping(i)]
        results.append(("fixture", not legs, f"leg IDs on the fixture bus: {legs}"))
    old = [i for i in config.OLD_HEAD_IDS if bus.ping(i)]
    results.append(("old head IDs", not old, "no servo answers at the old head IDs" if not old else f"old head IDs answer: {old}"))
    return results


def beside_plastic(limits):
    """The arm's servos stop at what the printed parts around them bear, and not at what they bear themselves."""
    arm = config.ARM_IDS.values()
    return {i: min(most, ARM_PLASTIC_C + TemperatureWatch.MARGIN) if i in arm else most for i, most in limits.items()}


def heard(text):
    """print, on a terminal that may be gone: the loop holds the robot up, and nothing it says may end it."""
    try:
        print(text, flush=True)
    except (OSError, ValueError):
        pass


@contextmanager
def steady():
    """The loop without Python's own search for memory that only refers to itself. It looks through everything there is, the two minutes of
    telemetry too, and that takes about a second on the robot's computer: in mid-stride the robot would fall over it. The loop makes no such memory."""
    was = gc.isenabled()
    gc.collect()
    gc.disable()
    try:
        yield
    finally:
        if was:
            gc.enable()


@contextmanager
def deaf():
    """Ctrl-C, pressed again because the first seemed to do nothing, and a terminal that closes do not cut this short."""
    kept = {}
    for name in ("SIGINT", "SIGHUP", "SIGTERM", "SIGQUIT"):
        if hasattr(signal, name) and threading.current_thread() is threading.main_thread():
            kept[getattr(signal, name)] = signal.signal(getattr(signal, name), signal.SIG_IGN)
    try:
        yield
    finally:
        for number, handler in kept.items():
            signal.signal(number, signal.default_int_handler if handler is None else handler)


def to_a_stand(c, cycle, say, seconds=5.0):
    """However the program ends while the policy walks (an exception in it too): stopped, and cycled on until it holds the legs (modes.py: once they stand. In
    the simulation that is up to 3.4 s after the stop where the soles are read first, and an earlier end would leave them in the middle of its balancing).
    With a leg's servo silent a stop is when the robot falls (spikes/walking), so it steps on first until a hand can have it."""
    m = c.machine
    if c.powered and (m.mode == "moving" or m.jogging):      # an arm that stops dead in a fast reach can tip the robot: as at B, along its path
        with deaf():
            for _ in range(round(ARM_STOP_S * config.LOOP_HZ)):
                if not m.stopping:
                    c.inject.append(gp.Intent("stop", why="ended"))
                if cycle() is False or not (m.mode == "moving" or m.jogging) or m.mode == "moving" and m.player.at_rest:
                    return
    if not c.powered or m.mode != "walk" or m.held:
        return
    with deaf():
        c.walk_share = 0.0                               # whatever the sticks do meanwhile
        if not m.paused and c.strode and len(c.missed) == 1 and set(c.missed) <= set(config.LEG_IDS.values()):
            say("\n>>> Take hold of the robot by its body, now. It steps on for three seconds, and then it stops.")
            for _ in range(round(HAND_S * config.LOOP_HZ)):
                if cycle() is False or m.mode != "walk" or m.paused or not c.missed:   # A was pressed, or the servo is back
                    break
        for _ in range(round(seconds * config.LOOP_HZ)):
            c.inject.append(gp.Intent("stop", why="ended"))      # A on the gamepad would start the walk again
            if cycle() is False or m.mode != "walk" or m.held:
                return


def seen_lying(c, seconds, wait=time.sleep):
    """(gravity in the trunk for so long, as the means of half seconds; whether the IMU told all that time). Upstream's gives its last reading for ever once its plug is out: an old one of a
    robot that stood. It reads the IMU and does nothing else: a cycle of the loop would send goals, and take a key that starts the walk again."""
    read, watch, alive = [], ImuWatch(), True
    with deaf():
        for _ in range(round(seconds * config.LOOP_HZ)):
            try:
                reading = np.asarray(c.imu(), float)
                if reading.shape == (6,) and np.isfinite(reading).all() and np.linalg.norm(reading[3:]) > 3.0:
                    read.append(reading[3:])
                    alive = alive and watch.update(config.LOOP_S, reading) != "frozen"
            except (OSError, RuntimeError, ValueError, TypeError):      # TypeError: there is none
                pass
            wait(config.LOOP_S)
    means = [np.mean(read[i:i + 25], axis=0) for i in range(0, max(1, len(read) - 24), 5)] if read else []
    return means, alive and len(read) >= 25


class Controller:
    def __init__(self, hwi, sets, restance=None, arm=None, free=None, pad=None, terminal=None, head_inputs=None,
                 imu=None, feet=None, clock=time.monotonic, say=heard, jaw_open=0.9, jaw_closed=0.0,
                 temperature_limits=None, torque_limits=None, feet_tolerance=FEET_TOLERANCE, recorder=None,
                 settle=None, frozen_s=None, walk_share=1.0, rim_share=1.0, stands=None, limits=None, level=None):
        self.hwi, self.pad, self.terminal = hwi, pad, terminal
        self.stranger = None                 # another gamepad than the one learned, said once
        self.arm = arm if arm is not None else armlib.load_arm()
        self.free = free
        self.machine = ModeMachine(sets=sets, restance=restance, free=free, jaw_open=jaw_open, jaw_closed=jaw_closed)
        self.settle = settle             # settle.Settle: the sag taken out of the arm. None: goals are the targets
        self.correction = settling.Correction(self.arm) if settle is not None else None
        self.legs = settling.Legs(self.arm) if settle is not None else None
        self.upright = settling.Upright(self.arm) if settle is not None else None     # the held legs lean against what the IMU sees and their readings do not
        self.hub_seen, self.rocks = deque(maxlen=round((SWINGS_S + 1.0) / config.LOOP_S)), False      # what was seen as up at the hub, cycle by cycle; whether upright is the middle of a swing
        self.hub_turn, self.agreed = 0, 0
        self.legs_told, self.legs_ease, self.was_mode = None, np.zeros(10), None     # the legs' last target, what is still left to the first ones of a path, and the mode then
        self.legs_held = False           # the legs' goals are the program's, not the policy's, since the last cycle
        if settle is not None:
            self.machine.player.rests = settling.rests
        self.grip_at, self.squeezed = None, 0.0      # the jaw's angle on the cube once the pickup has closed it
        self.jaw_stood = None            # (its reading, for how long it has read that while short of its goal, s, which way that lies)
        self.jog_old = False
        self.legs_went, self.caught_s = False, 0.0   # the legs move, or have just moved, in the air; for how long one of them has stayed behind
        self.leg_off_s, self.leg_told = 0.0, False   # for how long a held leg has been far off its target
        self.shift = np.zeros(6)         # the pickup's correction in the goals now sent
        self.hubs = {name: s.hub[:10] for name, s in sets.items()}
        self.head_inputs = head_inputs
        self.imu, self.feet = imu, feet
        self.clock, self.say = clock, say
        self.feet_tolerance = feet_tolerance
        self.stands = stands             # where the policy stops, read as its stance too (library.stands)
        self.limits = limits             # what the policy was cleared for (policy.Cleared); None: the gamepad's own ranges
        self.conditioner = gp.Conditioner()
        self.link = gp.LinkWatch(frozen_s)
        self.level = level               # what the IMU read as up in stage 3, the trunk level on its stand: a floor may lean the other way than the IMU's board
        self.walk_share = walk_share     # of the walking speeds: below 1 where a lost link shows late (stage 1)
        self.rim_share = rim_share       # the same with a stick against its rim, where a frozen value tells nothing
        self.pad_seen = False
        self.told_up = None              # the world's up in the trunk as the held legs were last told to have it
        self.lean = None                 # the world's up in the trunk where the cleared policy stands
        if limits is not None and limits.stand is not None and arm is not None:
            arm.set_stance(limits.stand)
            self.lean = arm.up.copy()
        self.was_held = True             # the legs were held in the last cycle: the policy is switched on after it
        self.still = StillWatch()
        self.missed, self.strode = {}, False         # per servo, for how long it has not answered (counted as silent_s), and whether it was told to walk then
        self.homeward = False                        # the arm is on its way home by itself (_one_missed)
        self.unsaid = {}                             # how often on end a limp servo has not said whether it is so still
        self.silent_s, self.silent_t = 0.0, None     # for how long some servo has not answered, and the last count's time
        self.arm_seen = None             # the arm's and the jaw's last whole reading
        self.battery = BatteryWatch()
        self.battery_at_stage_3 = None      # stage 3's battery.json, until the first full reading
        self.imu_watch = ImuWatch()
        self.imu_seen = False
        self.stood = deque(maxlen=STOOD_CYCLES)      # the accelerometer's last readings while standing still
        self.balanced = deque(maxlen=STOOD_CYCLES)   # ... on the policy, which leans the trunk; the held legs stand level
        self.leg_gyro = armlib.LegGyro(self.arm)     # stands in for a dead IMU's gyro
        self.seen_soles = deque(maxlen=SOLES_CYCLES)         # the legs' and the accelerometer's, for what the soles read
        self.stood_s = 0.0               # for how long it has stood still without a break
        self.untwist, self.untwisted = 0.0, getattr(hwi, "untwisted", 0.0)      # deg still to go, and done: what the ankles' zeros are moved by, the left one up and the right one down
        self.soles = None                # how far each sole read off level when it last stood still, deg (arm.soles_off)
        self.lifted_s = 0.0              # for how long both feet have been off the ground
        self.floor = None                # ... and how far the floor falls away ahead and to the left (arm.floor_off)
        self.twist_left, self.twist_moved, self.horn_moved = 2 * self.untwisted, 0, False        # as the bring-up left it; readings in a row that say otherwise; told
        self.raw = None                  # ... by the zeros in the configuration, without what _untwist had moved by then
        self.flat = False                # the policy has been on since Walk began: it lays the feet flat, and held legs then stay so
        self.fall = FallWatch(FALL_TILT_DEG)
        self.temperature = TemperatureWatch(beside_plastic(temperature_limits or {}))
        self.fall_limits = dict.fromkeys(config.ARM_IDS.values(), FALL_TORQUE_LIMIT)
        self.saturation = SaturationWatch(torque_limits or {})
        self.saturation_source = "stage 2's rule"
        self.start_checks_ok = True
        self.lines = deque()             # typed lines not yet taken
        self.repeat = []                 # (intent, cycles left) from the terminal
        self.eventful, self.fallen_s = False, 0.0        # the walking program's recording: not the time parked, nor how long it lay after a fall, or they push out what led to it
        self.off_before = set()
        self.dark_s, self.cut = 0.0, False       # for how long no servo has answered while they were on, and whether they lost their supply meanwhile
        self.inject = []                 # intents the watches add to the next cycle
        self.last_t = None
        self.last_walk = None
        self.stepping = False            # the policy ran in the last cycle and was told to walk
        self.open_n, self.moved_s = 0, 0.0      # readings in a row with a foot switch open, and for how long that on held legs
        self.arm_targets = None          # where the arm should be; goals is what its servos are sent for it
        self.goals = None
        self.powered = False
        self.low_p_until = None
        self.low_p_sent = False
        self.gave, self.gave_t = {}, 0.0           # for each servo: whether its last answer said so, and when it began to, the last two times; the time of the last answers
        self.next_let_go, self.weak = 0.0, {}      # weak: for how many readings on end a servo has said that it is overloaded or too hot
        self.next_told = self.next_port_said = self.next_flat = 0.0
        self.lies_s = self.arm_off_s = 0.0          # for how long the robot has lain on its side with its feet off the floor; and the arm stood off in a walk
        self.limp = set()                # servos that came back without their torque
        self.gone = set()                # ... and those that did not answer in the last cycle
        self.unheard = {}                # and how often one did not say whether it kept its torque
        self.turn_s, self.turned_t, self.turns = config.LOOP_S, None, deque(maxlen=50)       # how long the last turn of the loop took, when it began, and those of a walk's last second
        self.let_go = set()              # servos last read without their torque: nobody walks on them
        self.unconfirmed = False         # a shutdown was asked for that the servos could not hear
        self.leg_turn = 0                # which leg servo is asked next whether it still has its torque
        self.recorder = recorder or Recorder()
        self.trips = {}                              # this cycle's, by servo: the inspections' summary counts them
        self.messages = deque(maxlen=20)
        self.lasting = {}                # what the machine said in the last cycle, and when each was last told
        self.last_feet = None
        self.kept_imu, self.zero_reads, self.slip, self.hot_s = None, 0, False, 0.0
        self.last_imu = None
        self.feedback_fault = None

    # ---------------------------------------------------------------- start
    def start_checks(self, files=(), devices=()):
        results = start_checks(self.hwi.bus, files, devices, self.hwi.fixture)
        if self.hwi.fixture:
            results.append(self.read_supply())
        results.append(self.read_limits())
        results.append(self.load_saturation())
        self.start_checked(results)
        return results

    def start_checked(self, results):
        self.start_checks_ok, self.start_failed = all(ok for _, ok, _ in results), "; ".join(text for _, ok, text in results if not ok)

    def read_supply(self):
        """Stage 2: the arm's own supply, read at its servos, against config.SUPPLY_RANGE_V."""
        volts = []
        for i in self.hwi.ids:
            try:
                volts.append(self.hwi.bus.read_register(i, "Present_Voltage") / 10)
            except Exception:
                continue                     # named by the servos' check
        problem = config.supply_problem(volts)
        return ("supply", problem is None, f"supply: {problem or f'{float(np.median(volts)):.1f} V at the servos'}")

    def read_limits(self):
        """The watches' limits, read from the servos themselves (BRINGUP.md's stop rules): each servo's
        Max_Temperature_Limit, and each arm servo's Torque_Limit, which its load reading is compared with."""
        temperature, torque, failed = {}, {}, []
        for name, i in config.ALL_IDS.items():
            if i not in self.hwi.ids:
                continue
            try:
                temperature[i] = self.hwi.bus.read_register(i, "Max_Temperature_Limit")
                if name in config.ARM_IDS:
                    limit = self.hwi.bus.read_register(i, "Torque_Limit")
                    self.fall_limits[i] = min(limit, FALL_TORQUE_LIMIT)
                    if name in config.ARM:
                        torque[i] = limit
            except Exception:
                failed.append(i)
        self.temperature.limits = beside_plastic(temperature)
        self.saturation.set_limits(torque_limits=torque)
        if failed:
            return ("servo limits", False, f"servo limits: not read from {failed}; their watches are off")
        return ("servo limits", True, "servo limits: temperature and torque limits read from the servos")

    def load_saturation(self, path=SATURATION):
        """The saturation stop's figures: stage 2's, kept in ~/duck_config.json as "saturation"
        ({"max_time_s": s, "max_error_deg": {joint: deg}}), or else the predicted ones."""
        measured = getattr(self.hwi, "saturation", None)
        try:
            data = measured or json.loads(Path(path).read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            return ("saturation figures", False, f"saturation figures: not read ({exc}); stage 2's rule applies")
        per_joint = data.get("max_error_deg") or {j: v["max_error_deg"] for j, v in data.get("joints", {}).items()}
        self.saturation.set_limits(max_error_rad={config.ARM_IDS[j]: math.radians(v) for j, v in per_joint.items()
                                                  if j in config.ARM_IDS},
                                   max_time_s=data.get("max_time_s"))
        # How far a joint may rest off its goal: at rest, not in motion as the stop's figures above.
        at_rest = data.get("held_error_deg") or self._predicted_at_rest()
        self.machine.sag = np.radians([LEG_SAG_DEG] * 10 + [at_rest[j] + ARM_SAG_DEG if j in at_rest else 0.0 for j in config.ARM])
        self.saturation_source = "stage 2's measurements" if measured else "predicted (robot/tools/saturation.py)"
        return ("saturation figures", True, f"saturation figures: {self.saturation_source}")

    @staticmethod
    def _predicted_at_rest():
        try:
            joints = json.loads(SATURATION.read_text(encoding="utf-8"))["joints"]
            return {j: float(v["error_held_deg"]) for j, v in joints.items()}
        except (OSError, ValueError, KeyError):
            return {}

    # ---------------------------------------------------------------- one cycle
    def _gamepad(self, t):
        if self.pad is None:
            return [], gp.Controls(t=t), False
        sample, other = self.pad.latest, getattr(self.pad, "stranger", None)
        if other != self.stranger:
            self.stranger = other
            if other is not None:
                self._tell(f"another gamepad, {other}, and stage 1 learned the controls of {self.pad.name}: it is not listened to")
        if sample is not None and sample.connected and not self.pad_seen:
            self.pad_seen = True
            if self.powered:                 # it comes on late, and may lie on its stick
                self.machine.need_centre = True
        if not self.pad_seen:            # no gamepad yet: it waits, idle (DESIGN 7.5); the terminal still works
            return [], gp.Controls(t=t), False
        lost = self.link.update(sample, t)
        if not self.link.fresh(sample, t):
            # Never acknowledge loss from a delayed release or carry a press across a gap.
            self.conditioner = gp.Conditioner()
            return [], gp.Controls(t=t, connected=False), True
        controls = self.conditioner(sample)
        if lost and self.link.try_restore(controls):
            self._tell("link restored")
            self.machine.need_centre = self.machine.need_centre or not controls.hands_off()
            controls.presses.clear()                     # that press only brings the link back: nothing starts by it, nor by what is still held over
            return [], controls, False
        if lost:                             # nothing goes on by it, but a stop is a stop
            return [gp.Intent("stop")] if "B" in controls.presses and self.machine.mode in ("walk", "arm", "moving") else [], controls, True
        mode = {"moving": "arm"}.get(self.machine.mode, self.machine.mode)
        wanted = gp.intents(mode, controls, self.machine.arm_mode, limits=self.limits)
        # a d-pad, a trigger or a stick at its rim reads the same with the link and without: no jog goes on for long on one unchanged sample
        old = sample.changed_t is not None and t - sample.changed_t > JOG_ON_S and \
            any(i.kind == "jaw_rate" or i.kind == "jog" and (any(i.value["move"]) or any(i.value["turn"])) for i in wanted)
        if old and not self.jog_old:
            self._tell(f"the gamepad has read the same for {JOG_ON_S:.0f} seconds: the arm stops here. Let the stick go, then push it again. If nothing happens, hold the body and press the stop", True)
        self.jog_old = old
        return [i for i in wanted if not old or i.kind not in ("jog", "jaw_rate")], controls, lost

    def _terminal(self, intents):
        """One typed line a cycle, in the order typed: each is one command, as a press is."""
        self.lines.extend(self.terminal.pending() if self.terminal is not None else [])
        for line in ([self.lines.popleft()] if self.lines else []):
            try:
                command = cmdline.parse(line, self.machine.jaw_open, self.machine.jaw_closed)
            except ValueError as e:
                self._tell(str(e))
                continue
            if command.query == "help":
                self._tell(cmdline.HELP)
                continue
            if command.query == "status":
                self._tell(self.describe())
                continue
            if command.arm_mode == "free" and self._corrected():
                continue
            if command.arm_mode == "free" and (self.machine.mode == "moving" or self.machine.pending is not None or self.machine.parking):
                self._tell("free control waits until the arm is at rest: press B, or wait, then again")
                continue
            if command.repeat > 1 and self.machine.mode != "arm":
                self._tell("a jog goes only in Arm")
                continue
            brakes = command.arm_mode == "stored" and self.machine.jogging
            if brakes or command.arm_mode == "free" and self.machine.mode == "arm" and self.machine.arm_mode != "free":
                intents.append(gp.Intent("arm_mode", command.arm_mode))      # as RB: the machine may refuse it, and a jog brakes first
            elif command.arm_mode:
                self.machine.arm_mode = command.arm_mode
            if command.select is not None:
                if command.select not in self.machine.targets:
                    self._tell(f"no stored target {command.select} in the {self.machine.stance} set")
                    continue
                self.machine.selected, self.machine.dropped = self.machine.targets.index(command.select), None
            if brakes and command.intents:
                self._tell(STILL_MOVES)
                continue
            for intent in command.intents:
                if command.repeat > 1:
                    self.repeat.append([intent, command.repeat])
                else:
                    intents.append(intent)
        for item in self.repeat:
            intents.append(item[0])
            item[1] -= 1
        self.repeat = [item for item in self.repeat if item[1] > 0]
        return intents

    def _corrected(self):
        """Whether the pickup's correction is in the arm, which free control's guard does not know: said, if so."""
        if self.correction is None or not self.correction.active:
            return False
        self._tell("the pickup's correction is in the arm: back to the hub before free control (A)")
        return True

    def _correct(self, present):
        """One cycle of the pickup's correction, while the motion waits at one of its rests."""
        player = self.machine.player
        if self.correction is None or not player.waiting:
            return
        legs = [config.LEG_IDS[n] for n in config.STUDY_LEGS]
        slow = all(abs(self.hwi.state[i]["speed"]) * (2 * math.pi / 4095) < STILL_SPEED for i in legs if i in self.hwi.state)
        verdict, detail = self.correction.at_rest(player.motion, player.t, present, slow and self.settle.on_s >= SETTLED_S)
        if verdict == "go":
            player.release()
            self._tell(f"pickup corrected by {detail:.1f} mm")
        elif verdict == "stop":
            self._tell(f"pickup stopped, not corrected: {detail}")
            self.inject.append(gp.Intent("stop", why="watch"))

    def _send_legs(self, target, present, lifted=False):
        """The held legs' goals: the sag taken out (settle.Legs) and the trunk as the posture has it (settle.Upright), but after a fall."""
        goals = told = target
        if self.legs is not None:
            now = None if present is None else present[:10]
            taken = not self.legs_held or self.machine.mode == "moving" != self.was_mode
            if taken and self.machine.mode != "fallen":      # a new start, or a path that begins: from where the legs stand, up to 2 degrees off its first posture
                from_ = (now if not self.legs_held else None if self.legs_told is None else self.legs_told + self.legs_ease)
                if from_ is not None:
                    self.legs_ease = np.clip(from_ - target, -EASED, EASED)
            self.legs_ease = np.sign(self.legs_ease) * np.maximum(np.abs(self.legs_ease) - EASE_RATE * config.LOOP_S, 0.0)
            self.legs_told, self.was_mode = np.array(target, float), self.machine.mode
            if not self.legs_held:       # the goals in force go on: the policy's last ones, or at power-on the readings
                self.legs.take_over([self.hwi.goals.get(n, 0.0) for n in config.STUDY_LEGS] if self.hwi.goals else None, now)
                self.upright, self.rocks = settling.Upright(self.arm), False
            if self.machine.mode != "fallen":
                before = self.legs.trim
                target = np.asarray(target) + self.legs_ease + self._leant(target, lifted)
                goals = self.legs.goals(target, now, trim=self.low_p_until is None, straightens=self.machine.straightens)
                if self.lifted_s >= LIFTED_S:            # in the air a joint carries its own leg and no more: a trim that grows there presses on something
                    self.legs.trim = np.where(np.abs(self.legs.trim) > np.maximum(np.abs(before), AIR_TRIM), before, self.legs.trim)
                    goals = target + self.legs.trim
            self.settle.stand(None if lifted else told)
        up = None if lifted or self.arm is None else settling.up_in_trunk(self.arm, told)
        if up is not None and self.told_up is not None:
            self.fall.turn(self.told_up, up)
        self.told_up = None if up is None else np.array(up)
        self.legs_held = True
        self.hwi.set_legs(goals)

    def lean_off(self):
        """What the legs' targets are moved by now (settle.Upright): their readings lie so far off the posture on purpose."""
        return self.upright.off if self.upright is not None and self.legs_held and self.machine.mode != "fallen" else np.zeros(10)

    def posture(self):
        """What the joints read, the legs without that: to hold against a posture. None while a servo is silent."""
        reading = self.hwi.posture16()
        return None if reading is None else np.r_[reading[:10] - self.lean_off(), reading[10:]]

    def _leant(self, target, lifted):
        """What the legs' targets are moved by against a lean that only the IMU sees. How it stood is taken at the hub, once it has stood still there."""
        seen, hub = self.fall.up if self.imu_seen else None, self.machine.hub
        at_hub = self.machine.mode == "arm" and self.open_n == 0 and self.low_p_until is None and self.arm_targets is not None and \
            max(np.abs(target - hub[:10]).max(), np.abs(self.arm_targets - hub[10:]).max()) < 1e-6
        if lifted:
            self.upright.forget()
        at_rest = np.abs(self.upright.lean + self.upright.swing).max() < settling.UPRIGHT_REST
        if at_hub and (at_rest or self.upright.reference is None):    # nothing is leant against here: a hand may hold it, and it is this stand that counts
            self._take_upright(seen, target)
            return self.upright.update(self.legs, target, None)
        if self.hub_seen and not self.rocks and self.upright.reference is not None and \
                np.abs(np.mean(list(self.hub_seen)[-5:], 0) - self.upright.reference[0]).max() > HUB_STILL:
            self.upright.forget()        # it leaves the hub just as something has moved it
        self.hub_seen.clear()
        return self.upright.update(self.legs, target, None if lifted or self.open_n else seen)

    def _take_upright(self, seen, target):
        """How it stands at the hub, once that is sure: while it stood still, or else as the middle of its swing."""
        if seen is None:
            self.hub_seen.clear()
            return
        self.hub_seen.append(np.array(seen, float))
        self.hub_turn = (self.hub_turn + 1) % 5          # ten times a second is enough
        long, swing, second = (round(s / config.LOOP_S) for s in (HUB_S, SWINGS_S, 1.0))
        if len(self.hub_seen) < second or self.hub_turn:
            return
        ups = np.array(self.hub_seen)
        lately, half = ups[-long:], long // 2
        still = [len(ups) >= long and np.abs(part - part.mean(0)).max() < HUB_STILL for part in (ups[:long], lately)]
        stood = None
        if still[1] and np.abs(lately[:half].mean(0) - lately[half:].mean(0)).max() < HUB_SAME:
            stood, self.rocks = lately.mean(0), False
        early, late = ups[:swing].mean(0), ups[-swing:].mean(0)
        same = len(ups) == self.hub_seen.maxlen and not any(still) and np.abs(early - late).max() < HUB_SAME + SWING_SAME * np.abs(ups - ups.mean(0)).max()
        self.agreed = self.agreed + 1 if same else 0
        if self.agreed * 5 >= second:
            stood, self.rocks = (early + late) / 2, True
        if stood is not None:
            self.upright.stands(stood / np.linalg.norm(stood), target, guard.G if self.fall.filtered is None else np.linalg.norm(self.fall.filtered))
        elif self.upright.reference is not None and np.abs(ups[-(swing if self.rocks else second):].mean(0) - self.upright.reference[0]).max() > HUB_MOVED:
            self.upright.forget()
            self.rocks = False

    def _send_arm(self, target, jaw, present, pose=None):
        """The arm's goals for its targets: the pickup's correction, then the sag taken out."""
        self.arm_targets = np.asarray(target, float)
        goals = self.arm_targets
        if self.settle is not None:
            self.shift = self.correction.shift(pose)
            goals = self.arm_targets = self.arm_targets + self.shift
            volts = self.battery.volts
            goals = self.settle.goals(goals, None if present is None else present[10:], jaw, volts,
                                      on=self.machine.mode != "walk", trim=self.machine.mode in ("arm", "moving"), pad=self.machine.mode == "park")
        self.goals = goals
        self.hwi.set_arm(goals, None if jaw is None else self._eased(jaw - self._squeeze(jaw)))

    def _ask_who_is_back(self):
        """A servo that was silent may have lost its supply, by a plug of its chain: it comes back limp, wherever its joint hangs by then, and a goal alone may
        switch it on (simbus.GOAL): the joint would jump. So it is asked first, as _lit asks for all, and a limp one is sent nothing until a new start."""
        arm, gone = set(config.ARM_IDS.values()), set(self.hwi.missing)
        if not self.powered or self.cut or self.dark_s or gone >= set(self.hwi.ids):      # _lit asks
            return
        self.hwi.no_goals |= {i for i in gone if i in arm or self.hwi.quiet.get(i, 0) >= (LEG_QUIET if self.stepping else 1)}
        back, self.gone = (self.gone | self.hwi.no_goals) - gone - self.limp, gone
        said = self.hwi.bus.read_each(sorted(back), "Torque_Enable") if back else {}
        for i in sorted(back):
            on = said.get(i)
            if on is None:               # asked again, and one that never says is as good as silent
                self.gone.add(i)
                self.unheard[i] = self.unheard.get(i, 0) + 1
                if self.unheard[i] > UNHEARD:
                    self.hwi.missing.append(i)
                continue
            self.unheard.pop(i, None)
            if on:
                self.hwi.no_goals.discard(i)
                if i not in arm and self.low_p_until is None:
                    self.hwi.gains([i])  # a goal may have switched it on after all, and it would hold with the gains that it starts with
            else:
                self._leave_limp({i})

    def _leave_limp(self, ids):
        if ids:
            self.limp |= ids
            self.hwi.no_goals |= ids
            self.let_go, self.next_let_go = self.let_go | ids, -math.inf        # and it is told in this cycle

    def _eased(self, goal):
        """The jaw's goal, but no more than SQUEEZE beyond where it stands once something is between the fingers. The servo pushes in proportion
        to what it is short of its goal, and lets go by itself, for good, after two seconds of a quarter of its torque."""
        read = self.hwi.jaw()
        if read is None or abs(goal - read) <= SQUEEZE:
            self.jaw_stood = None
            return goal
        side = math.copysign(1.0, goal - read)
        at, stood, was = self.jaw_stood or (read, 0.0, side)
        if side != was:                                  # asked the other way since: nothing is known to be in that way
            at, stood = read, 0.0
        if stood >= BLOCKED_S:                           # eased until it has come near its goal: then it closes behind what is taken out
            return read + math.copysign(SQUEEZE, goal - read)
        self.jaw_stood = (at, stood + config.LOOP_S, side) if abs(read - at) < math.radians(0.5) else (read, 0.0, side)
        return goal

    def _squeeze(self, jaw):
        """How much tighter than asked the jaw's goal is. The pickup closes the jaw to the angle at which it meets the cube, and a
        servo on its goal does not push. From the closing on, until the jaw is asked elsewhere, its goal lies SQUEEZE beyond:
        about 0.4 N m, 14 % of full duty, below what the gripper's own protection takes for an overload."""
        player = self.machine.player
        motion = player.motion
        if motion is not None and motion.jaw_path is not None and motion.back_jaw is not None:
            opened = motion.jaw_at(player.t) > motion.back_jaw + 1e-3 or player.t < motion.widest_t
            self.grip_at = None if opened else float(motion.back_jaw)
        if self.grip_at is None or abs(jaw - self.grip_at) > 1e-3:
            self.grip_at, self.squeezed = None, 0.0
            return 0.0
        self.squeezed = min(SQUEEZE, self.squeezed + JAW_SPEED * config.LOOP_S)
        return self.squeezed

    def describe(self):
        m = self.machine
        return (f"mode {m.mode} ({m.arm_mode}), set {m.stance}, battery {self.battery.level}"
                f"{'' if self.battery.volts is None else f' ({self.battery.volts:.2f} V)'}, last: {' | '.join(self.messages) or '-'}")

    def _tell(self, text, shake=False):
        self.messages.append(text)
        self.say(text)
        if shake:
            self.shake()

    def shake(self):
        """The gamepad, for what a person has to act on at once: whoever holds the robot does not look at the PC."""
        if self.pad is not None and hasattr(self.pad, "rumble"):
            self.pad.rumble()

    def _status(self, t, present, jaw, controls, lost):
        before, self.turn_s = self.turn_s, config.LOOP_S if self.turned_t is None else min(max(t - self.turned_t, config.LOOP_S), 5 * config.LOOP_S)
        self.turned_t, self.fall_turn_s = t, self.turn_s if before > FALL_TURN_S else min(self.turn_s, FALL_TURN_S)
        self._ask_who_is_back()
        state = self.hwi.state
        legs = [config.LEG_IDS[n] for n in config.STUDY_LEGS]
        angles = None
        if all(i in state and i not in self.hwi.missing for i in legs):
            angles = np.array([ft.steps_to_rad(state[i]["position"]) - self.hwi.joints_offsets[n] for n, i in zip(config.STUDY_LEGS, legs)])
        command_zero = self.last_walk is None or not any(self.last_walk[:3])
        status = Status(start_checks_ok=self.start_checks_ok, link_lost=lost, sticks_centred=controls.sticks_centred(), hands_off=controls.hands_off(),
                        present=present, jaw=jaw)
        status.fixture = self.hwi.fixture
        status.let_go, status.leg_off = tuple(sorted(self.let_go)), self.leg_told
        if self.battery_at_stage_3 is not None and state and not self.hwi.missing:       # once, before anything has moved: the servos are as cold as the cells. The second coldest: one may read nonsense
            try:
                self.machine.walks_from_v, self.machine.colder_by = walks_from(self.battery_at_stage_3, sorted(s["temperature"] for s in state.values())[1])
            except (KeyError, TypeError, ValueError, IndexError):
                pass                                     # stage 3's figure stays, or none
            self.battery_at_stage_3 = None
        warm = self.temperature.warm({i: s["temperature"] for i, s in state.items()}, legs)
        status.warm = None if warm is None else (next(n.replace("_", " ") for n, i in config.LEG_IDS.items() if i == warm[0]), state[warm[0]]["temperature"], warm[1])
        # a second of it, and three degrees less before it is over: readings come in whole degrees, and one of them must not set the arm moving
        warmest = max((s["temperature"] - self.temperature.limits[i] + self.temperature.margin for i, s in state.items() if i in self.temperature.limits), default=-math.inf)
        self.hot_s = min(self.hot_s + config.LOOP_S, HOT_S) if HOT in self.trips.values() else self.hot_s if self.hot_s >= HOT_S and warmest > -HOT_LESS_C else 0.0
        status.hot = self.hot_s >= HOT_S - 1e-9 and not self.hwi.fixture and not set(self.trips.values()) - {HOT, SILENT if self.silent_s < SILENT_S else HOT}
        status.tripped = bool(self.let_go) or any(why != SILENT for why in self.trips.values())
        if self.machine.mode == "walk" and all(n in self.hwi.goals for n in config.STUDY_LEGS):
            status.walked_to = np.array([self.hwi.goals[n] for n in config.STUDY_LEGS])
        status.standing_still = self.still.update(t, angles, command_zero)
        # Counted up while a servo is missing and down, ten times slower, while all answer: one that misses more than every eleventh read is silent too.
        since, self.silent_t = 0.0 if self.silent_t is None else min(t - self.silent_t, 5 * config.LOOP_S), t      # a loop that rested says nothing of the servos
        self.silent_s = min(self.silent_s + since, 2 * SILENT_S) if self.hwi.missing else max(self.silent_s - since / 10, 0.0)
        status.silent = self.silent_s >= SILENT_S
        self.hwi.use_last = status.silent           # the policy brings the robot to a stand on the last readings of that servo
        # A leg's servo alone, and gone in a walk that was asked for: then the robot steps on (modes.STEP_ON). A bus that answers nothing,
        # the independent stop, or a robot told to stand: no steps. A single miss of another servo does not count.
        counted = {i: self.missed.get(i, 0.0) + (since if i in self.hwi.missing else -since / 10) for i in set(self.missed) | set(self.hwi.missing)}
        self.missed = {i: min(s, 2 * SILENT_S) for i, s in counted.items() if s > 1e-9 or i in self.hwi.missing}
        if not self.hwi.missing:
            self.strode = not command_zero
        elif command_zero and status.standing_still:     # it was told to stand since, and does
            self.strode = False
        gone = {i for i, s in self.missed.items() if s >= SILENT_S - 1e-9}
        status.leg_silent = status.silent and self.strode and len(gone) == 1 and gone <= set(legs)
        stance, in_tolerance = None, False
        if present is not None:
            # Standing still, by the mean of the last half second: the feet read millimetres off for a tenth of a degree.
            legs_now = self.still.mean() if status.standing_still and self.still.seen else present[:10]
            stance = armlib.stance_of(self.arm, legs_now, self.hubs, self.feet_tolerance, self.stands)
            in_tolerance = stance is not None
        status.stance = stance or "none"
        status.feet_in_tolerance = in_tolerance and (stance == "walking" or self.machine.mode != "walk")
        if self.feet is not None:
            left, right = self.feet()
            self.last_feet = [bool(left), bool(right)]
            status.feet_off_ground = not left and not right
            status.on_feet = not status.feet_off_ground
        volts = [s["voltage"] for i, s in state.items() if i not in self.hwi.missing]
        status.battery, status.volts = self.battery.update(t, volts), self.battery.volts
        if self.imu is not None:
            try:
                reading = np.asarray(self.imu(), float)
                if reading.shape != (6,) or not np.isfinite(reading).all():
                    reading = None
            except (OSError, RuntimeError, ValueError, TypeError):
                reading = None
            self.slip = False
            if reading is not None and np.any(np.abs(reading[3:]) > 1e-6):
                self.kept_imu, self.zero_reads = reading, max(0.0, self.zero_reads - 0.1)      # one in ten: more often is no slip
            elif reading is not None and self.kept_imu is not None and self.zero_reads <= ZERO_READS - 1:
                self.slip = True
                reading, self.zero_reads = self.kept_imu, self.zero_reads + 1        # a dead one is told a moment later
            elif reading is None:
                self.kept_imu = None             # what it read before it went is no reading of now
            self.last_imu = None if reading is None else reading.tolist()
            frozen_s = ImuWatch.WALKING_S if self.machine.mode == "walk" else None
            self.imu_seen = status.imu_ok = reading is not None and self.imu_watch.update(self.turn_s, reading, frozen_s, steps=self.stepping) is None
            on_feet = self.last_feet is None or all(self.last_feet)
            self.open_n = 0 if on_feet else self.open_n + 1
            # With one switch stuck open the robot still falls. But a sole that touches as it is set down leaning is no stand to measure a fall from.
            on_a_foot = on_feet or any(self.last_feet) and self.told_up is not None and reading is not None and \
                float(reading[3:6] @ self.told_up) > math.cos(math.radians(UPRIGHT_DEG)) * np.linalg.norm(reading[3:6]) * np.linalg.norm(self.told_up)
            if status.imu_ok and status.standing_still and self.open_n < OPEN_READS and 0.8 < np.linalg.norm(reading[3:6]) / 9.81 < 1.2:
                self.stood.append(reading[3:6])
                if not self.was_held:
                    self.balanced.append(reading[3:6])
                if self.was_held and self.raw is not None:       # held legs give way little by little, and their soles no longer lie flat
                    self.seen_soles.clear()
                elif self.still.seen:
                    self.seen_soles.append((self.still.seen[-1][1], reading[3:6]))
                self.stood_s += config.LOOP_S
                self._read_soles()
            else:
                self.stood_s = 0.0
                self.seen_soles.clear()
            if reading is not None and status.imu_ok:
                status.fallen = self.fall.update(self.fall_turn_s, reading[3:6], status.standing_still and on_a_foot,
                                                 lifted=status.feet_off_ground, gyro=reading[:3])
            else:
                status.fallen = self.fall.fallen
                if self.machine.mode != "walk":      # the legs may turn the trunk meanwhile: begin anew when the readings are back
                    self.fall.up = self.fall.filtered = None
        self.lifted_s = self.lifted_s + config.LOOP_S if status.feet_off_ground else 0.0
        status.carried = self.lifted_s >= LIFTED_S
        self.flat = self.flat and self.machine.mode == "walk"
        # with a hand at one foot, or its switch stuck, the held robot may be carried too: a robot that nobody touches keeps both soles down
        self.moved_s = self.moved_s + config.LOOP_S if self.was_held and self.open_n >= OPEN_READS else 0.0
        if self.machine.mode != "walk" or max(self.lifted_s, self.moved_s) >= LIFTED_S:             # it may be set down on another floor
            self.soles = self.raw = self.floor = None
            self.flat = self.flat and not self.was_held                         # held legs no longer stand as the policy laid the feet
        status.soles, status.floor = self.raw, self.floor
        status.reading = self.flat and not (self.was_held and self.raw is not None) and 0.0 < self.stood_s < SOLES_CYCLES * config.LOOP_S - 1e-9
        status.jaw_open = jaw is not None and jaw >= self.machine.jaw_open - JAW_OPEN_TOLERANCE
        return status

    def _read_soles(self):
        """Each sole against level, after each two seconds of standing still: the means of the readings, for single ones are noisy. Only once
        the policy has stood in this Walk: it lays both feet flat. Legs held from elsewhere read their own goals, whatever their zeros.
        What the policy's stand has said is not read again on held legs, which give way as they are held: after a pause such a reading had
        both ankles moved by 1.5 degrees, and the robot fell as it parked. A pause before the first reading has only them to read."""
        cycles = round(self.stood_s / config.LOOP_S)
        if self.flat and cycles % SOLES_CYCLES == 0 and len(self.seen_soles) > 0.9 * SOLES_CYCLES:
            legs, up = (np.mean(seen, axis=0) for seen in zip(*self.seen_soles))
            self.soles, self.floor = armlib.soles_off(self.arm, legs, up), armlib.floor_off(self.arm, legs, up)
            if self.level is not None:                   # the larger of the two counts: the policy stands by the IMU as it is
                self.floor = max(self.floor, armlib.floor_off(self.arm, legs, turned(up, self.level, (0.0, 0.0, 1.0))), key=lambda f: math.hypot(*f))
            self.raw = self.soles[0] + self.untwisted, self.soles[1] - self.untwisted
            moved = self.raw[0] - self.raw[1] - self.twist_left
            self.twist_moved = 0 if abs(moved) <= MOVED_DEG else self.twist_moved + 1
            if self.twist_moved == 2 and not self.horn_moved and self.machine.mode == "walk":
                self.horn_moved = True               # the ankles' zeros take it out for this walk, and nothing else would ask for the horn (walk.see_faults)
                self._tell(f"the soles read {abs(moved):.1f} deg otherwise than the bring-up left them: a leg's horn may have slipped")
            self._twist()

    def _untwist(self):
        """The soles' twist out of the ankles' zeros. Under the policy the feet lie flat on the floor, so a twist that the legs read
        there is their zeros'. The held legs would press it into the floor, and then a far reach tips the robot over
        (spikes/walking, twisted soles). Readings and goals move together, slowly: the robot itself hardly moves."""
        step = float(np.clip(self.untwist, -UNTWIST_DEG_S * config.LOOP_S, UNTWIST_DEG_S * config.LOOP_S))
        if not step:
            return
        self.untwist, self.untwisted = self.untwist - step, self.untwisted + step
        for name, by in (("left_ankle", math.radians(step)), ("right_ankle", -math.radians(step))):
            self.hwi.joints_offsets[name] += by
            if self.machine.mode == "walk" and self.machine.held and name in self.hwi.goals:
                self.hwi.goals[name] -= by       # nothing writes the goals now, so what was sent is said by the new zero: no jump at the next

    def _twist(self):
        """Told and corrected once the policy stands: a twist that the reaches were not tried with. Soles too far off to walk on are
        a leg's zero gone wrong. That is for a person to see, and nothing is moved then."""
        twist = self.soles[0] - self.soles[1]
        if self.machine.mode == "walk" and not self.untwist and abs(twist) > TWIST_DEG and soles_level(self.raw):
            self.untwist = twist / 2
            self._tell(f"the soles read {abs(twist):.1f} deg twisted against each other: the ankles' zeros are moved by {abs(twist) / 2:.1f} deg each")

    def _standing_reading(self):
        """What the IMU read while the robot last stood still on the policy: no turning, and gravity where it was. The newest readings
        are left out: a frozen IMU is noticed only after some. The policy leans the trunk and the held legs do not, so what was
        read on held legs would have it lean the wrong way: before it has stood for half a second, gravity where the cleared
        policy has it (its clearance), and without one, as the robot stood, or straight down the trunk."""
        kept = list(self.balanced)[:-STOOD_DOUBT]
        if len(kept) < STOOD_CYCLES // 2:
            kept = [9.81 * self.lean] if self.lean is not None else list(self.stood)[:-STOOD_DOUBT]
        return np.r_[np.zeros(3), np.mean(kept, axis=0) if kept else (0.0, 0.0, 9.81)]

    def _arm_seen(self, present, jaw):
        """The arm's angles and the jaw for the policy's inputs. While a servo is silent, the last whole reading:
        zeros would say that the arm is somewhere else."""
        if present is not None and jaw is not None:
            self.arm_seen = (present[10:].copy(), jaw)
        if self.arm_seen is None:
            return (self.machine.hub[10:] if present is None else present[10:]), (self.machine.jaw_open if jaw is None else jaw)
        return self.arm_seen

    def _watches(self, t, out, was):
        """Temperature, saturation and lag of the arm during moves, a servo letting go: each stops and holds the arm, or ends the walk.
        was: the last cycle's trips."""
        state = self.hwi.state
        hot = self.temperature.hot({i: s["temperature"] for i, s in state.items()})
        trips = {}
        for i in hot:
            trips[i] = "too hot"         # HOT
        moving = self.machine.mode == "moving" or (self.machine.mode == "arm" and self.machine.arm_mode == "free")
        if moving and self.arm_targets is not None:
            loads = {config.ARM_IDS[n]: state[config.ARM_IDS[n]]["load"] for n in config.ARM if config.ARM_IDS[n] in state}
            present = self.hwi.posture16()
            errors = {} if present is None else {config.ARM_IDS[n]: abs(self.arm_targets[k] - present[10 + k])
                                                 for k, n in enumerate(config.ARM)}
            trips.update(self.saturation.update(config.LOOP_S, loads, errors))
        elif self.machine.mode == "arm":                 # at rest it presses on what gives way by less than settle.HELD_BACK
            trips.update(self.saturation.update(config.LOOP_S, {i: state[i]["load"] for i in self.saturation.torque_limits if i in state}, {}))
        if self.settle is not None and self.machine.mode in ("arm", "moving") and self.arm_targets is not None:
            present = self.hwi.posture16()
            for k in self.settle.held_back(self.arm_targets, None if present is None else present[10:]):
                trips[config.ARM_IDS[config.ARM[k]]] = "held back from its target"
            if set(trips.values()) - {HOT}:              # whatever holds the arm is not pushed harder
                self.settle.drop([k for k, n in enumerate(config.ARM) if trips.get(config.ARM_IDS[n], HOT) != HOT])
        if hot and self.arm_targets is not None and self.machine.mode in ("arm", "moving"):
            present = self.hwi.posture16()
            for k, n in enumerate(config.ARM):
                if config.ARM_IDS[n] in hot and present is not None and abs(self.arm_targets[k] - present[10 + k]) > (HOT_LAG if moving else HOT_LAG / 2):
                    trips[config.ARM_IDS[n]] = "held back from its target"
        self._leg_off(out)
        self._lies()
        self._arm_off_in_walk()
        self._slow()
        for i in set(self.hwi.ids) - set(self.hwi.missing):      # up by two and down by one: the bits may come and go
            bad = bool(self.hwi.errors.get(i, 0) & LET_GO_BITS)
            self.weak[i] = min(self.weak.get(i, 0) + 2, 2 * WEAK_READS) if bad else max(self.weak.get(i, 0) - 1, 0)
            before, began = self.gave.get(i, (False, ()))
            if bad and not before:                       # an overload takes a second or two to build up: what comes sooner is no second one
                began = (*began[:-1], t) if began and t - began[-1] < 1.0 else (*began, t)[-2:]
            self.gave[i] = bad, began
        self.gave_t = t
        if self.powered and (t >= self.next_let_go or set(trips) - set(was) or set(self._gives_way()) - self.let_go):     # a joint far off its target may have no torque at all: that is what to tell
            self.next_let_go = t + LET_GO_PERIOD_S
            arm_ids = [i for i in config.ARM_IDS.values() if i not in self.hwi.missing]        # a silent one only costs the loop its time
            legs = [] if self.hwi.fixture else list(config.LEG_IDS.values())
            self.leg_turn += 1
            asked = arm_ids + [i for i in legs if i not in self.hwi.missing and (i == legs[self.leg_turn % len(legs)] or i in self.let_go or self.hwi.errors.get(i, 0) & LET_GO_BITS)]
            enabled = self.hwi.bus.read_each(asked, "Torque_Enable")
            off = LetGoWatch.check(enabled, asked, self.hwi.errors) | self._gives_way()
            trips.update(off)
            self.unsaid = {i: self.unsaid.get(i, 0) + 1 for i in self.let_go if enabled.get(i) is None}
            if any(n <= UNSAID for n in self.unsaid.values()):       # known to be limp, and the question was lost: asked in the next turn, and no second later
                self.next_let_go = t
            self.let_go = {i for i in self.let_go if not enabled.get(i)} | set(off)          # until it is read with its torque again
        for i in self.hwi.missing:
            trips[i] = "did not answer"          # SILENT
        if self.battery.level != "critical" or any("battery critical" in text for text in self.lasting):
            self.next_flat = t + FLAT_AGAIN_S if self.battery.level == "critical" else t
        elif t >= self.next_flat and not self.hwi.fixture:
            self.next_flat = t + FLAT_AGAIN_S
            self._tell("battery critical: press the stop, then charge it" if self.machine.mode == "fallen" else FLAT, True)
        # one that is only warm is taken home by the machine (Status.hot), but on stage 2's stand, where the arm has no pad
        if (trips if self.hwi.fixture else {why for i, why in trips.items() if why != HOT and not (why == SILENT and i in self.hwi.passed_over)}) and self.machine.mode in ("arm", "moving"):
            self.inject.append(gp.Intent("stop", why="watch"))
        again = t >= self.next_told
        if again:
            self.next_told = t + LET_GO_PERIOD_S
        silent = set(self.hwi.missing) >= set(self.hwi.ids)      # all of them: the stop, the power or the port, and no servo by itself
        if silent and not self._port_error() and (again or set(was) < set(self.hwi.ids)):
            self._tell(NO_SERVO, not set(was) >= set(self.hwi.ids))        # once: the stop is pressed, as a rule
        for i, why in trips.items():         # at once, and then once a second: its figures alone are no news
            if not silent and (again or re.sub(r"[\d.]+", "", was.get(i, "")) != re.sub(r"[\d.]+", "", why)):
                self._tell(f"servo {i}: {why}" + (LIMP_LEG if i in config.LEG_IDS.values() and "torque off" in why else ""), True)
        self.trips = trips

    def _one_missed(self, t):
        """The servos whose missed answer does not stop the arm. Any other time a single one does, and a press sends it on. But on its way home for a flat battery or
        a hot servo nobody presses: with an answer missed twice a second the arm stood still again and again, and did not come home. The last reading stands in for the
        one that was missed, for every watch too, and SILENT_S of such turns, counted as everywhere, stop the arm as before. All of the arm's joints at once are its supply."""
        gone, ends, m = set(self.hwi.missing), config.LOOP_S if self.silent_t is None else min(t - self.silent_t, 5 * config.LOOP_S), self.machine
        self.homeward = self.battery.level == "critical" or self.hot_s >= HOT_S - 1e-9 or \
            self.homeward and m.parking and m.mode in ("arm", "moving")              # a battery may read better on the way
        if not self.homeward or self.hwi.fixture or m.heading is None or gone >= {config.ARM_IDS[n] for n in config.ARM} or self.silent_s + ends >= SILENT_S - 1e-9:
            return set()
        return gone

    def _lies(self):
        """With its feet off the floor the watch for falls rests, for the robot is on its stand or in somebody's hands. One that goes over with its stand stops too."""
        up, m = self.fall.up, self.machine
        over = up is not None and self.imu_seen and self.fall.reference is None and up[2] < math.cos(math.radians(LIES_DEG))
        before, self.lies_s = self.lies_s, self.lies_s + config.LOOP_S if over else 0.0
        if self.lies_s >= LIES_S and (m.mode == "moving" or m.jogging):
            self.inject.append(gp.Intent("stop", why="watch"))
            self._tell("the robot lies on its side: the arm and the legs stop. Press the stop, then set it on its stand", True)
        elif before < LIES_S <= self.lies_s and m.mode in ("arm", "walk"):
            self._tell("the robot lies on its side: press the stop, then set it on its stand", True)

    def _slow(self):
        """Each turn that comes late lets a fall go further before anybody sees it, and the policy walks on readings that are old."""
        self.turns.append(self.turn_s) if self.stepping and not self.machine.stepping_on else self.turns.clear()          # stepping on with a silent servo gives a hand time
        slow = sum(s > SLOW_S for s in self.turns)
        if slow >= SLOW_TURNS:
            self.turns.clear()
            self.inject.append(gp.Intent("stop", why="ended"))
            self._tell(f"the computer is late: {slow} of the last fifty turns of its loop took over {SLOW_S * 1000:.0f} ms, so the walk ends", True)

    def _arm_off_in_walk(self):
        """The policy knows the arm at its carry posture only, and was asked for that as the walk began."""
        reading = self.hwi.posture16() if self.machine.mode == "walk" and not self.machine.paused else None
        off = 0.0 if reading is None else float(np.abs(reading[10:] - self.machine.hub[10:]).max())
        self.arm_off_s = self.arm_off_s + config.LOOP_S if off > math.radians(ARM_OFF_DEG) else 0.0
        if self.arm_off_s >= LEG_OFF_S:
            self.arm_off_s = 0.0
            self.inject.append(gp.Intent("stop", why="ended"))
            self._tell(f"the arm stands {math.degrees(off):.0f} deg off its place for walking: the walk ends. Hold the robot by its body, and see what holds the arm", True)

    def _gives_way(self):
        """Servos that say so themselves for some readings on end. By the maker's table an overloaded one holds on with a fifth of its torque, and nobody
        says that its register for the torque then reads off (simbus.py has it so)."""
        weak = [i for i, n in self.weak.items() if n >= 2 * WEAK_READS or n >= WEAK_READS and i in self.let_go]
        weak += [i for i, (_, began) in self.gave.items() if i not in weak and len(began) == 2 and max(began[1] - began[0], self.gave_t - began[1]) <= AGAIN_S]
        # not the gripper: it may squeeze something large, and an arm that carries nothing falls nowhere for it
        return {i: why.replace("by itself", "by itself, or down to a little of it") for i, why in LetGoWatch.check(
            dict.fromkeys(weak, 0), [i for i in weak if i != config.ARM_IDS[config.JAW]], self.hwi.errors).items()}

    def _leg_off(self, out):
        """A held leg far off its target stops the arm, once: a slipped horn or a joint that gives way leaves the robot on a stance that no reach
        was tried on. As B stops it, along its path: a watch's stop would take the leg's reading for its new goal, and the robot would sink further."""
        if self._caught(out):
            return
        reading, held = self.hwi.posture16(), self.machine.mode in ("arm", "moving") and self.powered and self.low_p_until is None and not self.hwi.fixture
        if reading is None or not held or out.pose is None:
            self.leg_off_s = 0.0
            return
        off = np.degrees(np.abs(reading[:10] - self.lean_off() - out.pose[:10]))
        self.leg_off_s = self.leg_off_s + config.LOOP_S if off.max() > LEG_OFF_DEG else 0.0
        self.leg_told = self.leg_told and off.max() > LEG_OFF_DEG / 2
        if self.leg_off_s >= LEG_OFF_S and not self.leg_told:
            self.leg_told = True
            name = config.STUDY_LEGS[int(off.argmax())]
            if self._limp(name):
                return
            heading = self.machine.heading           # on its way home the arm goes on: there the robot stands best
            if heading is None:
                self.inject.append(gp.Intent("stop", why="a leg"))
            self._tell(f"servo {config.LEG_IDS[name]}: {name} stands {off.max():.0f} deg off its goal. Take hold of the robot by its body" +
                       {"pad": ", and keep it until the arm is on its pad", "hub": ". The arm goes back to its hub: there press the stop with the other hand, and the arm drops",
                        None: ". If something of yours is caught there, or nothing holds that leg, press the stop with the other hand: the arm drops"}[heading], True)

    def _limp(self, name):
        """Whether that leg servo has let go: then nothing holds that leg, and its horn is tight. The watch says so, in this cycle."""
        try:
            gone = not self.hwi.bus.read_register(config.LEG_IDS[name], "Torque_Enable")
        except Exception:
            gone = False
        if gone:
            self.let_go, self.next_let_go = self.let_go | {config.LEG_IDS[name]}, 0.0
        return gone

    def _caught(self, out):
        """A finger in a joint of the legs while they move on the stand. Their stop as at B keeps the path's pose, and the trim goes on
        against whatever holds them, up to the servo's full torque. In the air nothing falls when they stay where they read: so they do."""
        reading, m = self.hwi.posture16(), self.machine
        self.legs_went = (m.legs_move or self.legs_went and m.mode in ("arm", "moving", "park")) and bool(self.lifted_s) and self.low_p_until is None and self.powered
        if not self.legs_went or reading is None or out.pose is None:
            self.caught_s = 0.0
            return False
        off = np.degrees(np.abs(reading[:10] - self.lean_off() - out.pose[:10]))
        self.caught_s = self.caught_s + config.LOOP_S if off.max() > (CAUGHT_DEG if m.legs_move else LEFT_DEG) else 0.0
        self.legs_went = m.legs_move or off.max() > LEFT_DEG / 2
        if self.caught_s < (CAUGHT_S if m.legs_move else LEFT_S):
            return False
        self.legs_went, self.caught_s = False, 0.0
        name = config.STUDY_LEGS[int(off.argmax())]
        if self._limp(name):
            return True
        if self.legs is not None:
            self.legs.trim = np.where(off > LEFT_DEG, 0.0, self.legs.trim)       # the others go on carrying what they carry
        self.inject.append(gp.Intent("stop", why="caught"))
        self._tell(f"something holds servo {config.LEG_IDS[name]}: {name}, so the legs stay where they are and push no longer. If something of yours is caught there, "
                   "press the stop. If not, free that joint, hands clear, and " + ("hold Y again" if m.mode == "park" else "give the stance again"), True)
        return True

    def _power(self, t, out, reading):
        """Leaving Idle: goals at the present positions, torque on at low stiffness, raised after LOW_P_S (DESIGN 7.5)."""
        if not self.powered and self.machine.mode != "idle" and not out.torque_off:
            for _ in range(2):           # nothing answers these writes
                self.hwi.keep_off_the_store()
                self.hwi.no_ramps()
            # before any goal: on the real servo a goal alone may switch the torque on (simbus.GOAL), and all would read as left holding
            limp = [] if self.hwi.fixture else self._limp_legs()       # those left holding by the last run may carry the robot: soft, they would drop it
            for _ in range(2):           # one that missed it would go to its last goal with the torque
                if limp:
                    self.hwi.bus.sync_write("P_Coefficient", dict.fromkeys(limp, LOW_P))
                self.hwi.hold_present()
            self.limp, self.hwi.no_goals = set(), set()
            if self.settle is not None:  # the arm takes up its weight with the torque, not after dropping into its sag
                self.settle.reset()
                if reading is not None:
                    self._send_arm(reading[10:], None, reading)
            for _ in range(2):           # nothing answers this write, and without it the robot would stand there without torque
                self.hwi.torque(True)
            self.let_go, self.next_let_go = set(), t + config.LOOP_S         # not in this turn: a late answer from before the write would say that a servo has let go
            self.powered, self.low_p_until = True, None if self.hwi.fixture else t + LOW_P_S if limp else t
        if self.low_p_until is not None and t >= self.low_p_until:
            self.hwi.set_kps(self.hwi.kps)       # sent twice, a cycle apart: nothing answers this write. And on, until no leg is silent: one would stay soft
            if not set(config.LEG_IDS.values()) & set(self.hwi.missing):
                self.low_p_until, self.low_p_sent = (None, False) if self.low_p_sent else (t, True)

    def _ask_legs(self):
        """Whether each leg servo still has its torque: one that let go without a word is otherwise found within ten seconds only."""
        weak = self._gives_way()
        for i, on in self.hwi.bus.read_each([i for i in config.LEG_IDS.values() if i not in self.hwi.missing], "Torque_Enable").items():
            (self.let_go.discard if on and i not in weak else self.let_go.add)(i)

    def _jaw_goal_kept(self):
        """The goal that the gripper still holds to from the run before, rad; None if it holds nothing or does not answer."""
        i = config.ARM_IDS[config.JAW]
        try:
            if self.hwi.bus.read_register(i, "Torque_Enable"):
                return self.hwi._arm_angle(config.JAW, self.hwi.bus.read_register(i, "Goal_Position"))
        except Exception:
            pass
        return None

    def dark(self):
        """No servo has answered for a while, and none has said since that it kept its torque. Or it is known that they lost it."""
        return self.cut or self.dark_s > DARK_S

    def _lit(self):
        """Whether goals may be sent. Servos that lost their supply come back limp, wherever the legs hang by then, and on the real servo a goal alone may
        switch the torque on (simbus.GOAL): the legs would jump to where they stood. So after a cycle in which all were silent, however short and whatever the
        port says, they are asked first, and three have to have answered. One that lost its torque meanwhile gets no goals, like one that was silent alone
        (_ask_who_is_back): a plug of one chain can take the others' answers with it. If all have, it is a cut: from then on only a new start gives them torque."""
        if self.cut or not self.powered:
            return not self.cut
        if not self.dark_s:
            self.off_before = set(self.let_go)
        silent = set(self.hwi.missing)
        if silent >= set(self.hwi.ids):
            self.dark_s += config.LOOP_S
            self.hwi.no_goals |= silent                  # whoever sends them: a policy that steps on over a silent servo goes on for a moment
            return False
        if not self.dark_s:
            return True
        able = [i for i in self.hwi.ids if i not in self.off_before]              # one that had let go before says nothing of the supply
        asked = [i for i in able if i not in silent]
        on = {i: v for i, v in self.hwi.bus.read_each(asked, "Torque_Enable").items() if v is not None}
        if len(on) < min(ASKED_AFTER, len(able)):
            self.dark_s += config.LOOP_S                 # they come back one by one: not yet
            return False
        self.dark_s, self.cut = 0.0, not any(on.values())         # after a cut not one has it, for no goal went out meanwhile
        if not self.cut:
            self._leave_limp({i for i, v in on.items() if not v})
            self.gone |= set(self.hwi.ids) - set(on)     # they are asked as they come back
            self.hwi.no_goals = set(self.hwi.ids) - {i for i, v in on.items() if v}
        if self.cut:
            self._tell("the servos had no power for a moment, and nothing is sent to them any more: they stay limp. Leave the stop pressed and start anew", True)
        return not self.cut

    def _limp_legs(self):
        """The leg servos whose torque is not on already."""
        on = self.hwi.bus.read_each(config.LEG_IDS.values(), "Torque_Enable")
        return [i for i in config.LEG_IDS.values() if not on.get(i)]

    def _let_go(self, out):
        """The shutdown's torque off, before it is said: written twice, for nothing answers it. A port that fails has not passed it on."""
        for _ in range(2):
            self.hwi.torque(False)
        if self._port_error() and not self.unconfirmed:
            self.unconfirmed, out.torque_off, out.halt = True, False, False
            out.messages = ["the servos did not hear that they should let go: they may still hold. Take hold of the robot and press the stop, then hold B again"]
            return
        self.powered = self.legs_held = False
        self.told_up, self.low_p_until, self.low_p_sent = None, None, False

    def _port_error(self):
        return getattr(self.hwi.bus, "port_error", None)

    def cycle(self, now=None, read=True):
        """One turn of the loop."""
        with self.hwi.hurried():
            return self._cycle(now, read)

    def _cycle(self, now, read):
        t = self.clock() if now is None else now
        start = time.perf_counter()
        if read:
            self.hwi.read()
        self.hwi.passed_over = self._one_missed(t)
        self._untwist()
        reading, jaw = self.hwi.posture16(), self.hwi.jaw()
        present = reading                # as the stored motions have it: without the pickup's correction
        if reading is not None and (self.shift.any() or self.lean_off().any()):
            present = np.r_[reading[:10] - self.lean_off(), reading[10:] - self.shift]
        intents, controls, lost = self._gamepad(t)
        if any(i.kind == "arm_mode" and i.value == "free" for i in intents) and self._corrected():
            intents = [i for i in intents if i.kind != "arm_mode"]
        intents = self._terminal(intents) + self.inject
        self.inject = []
        if lost or any(i.kind == "stop" for i in intents):
            self.repeat.clear()              # a typed jog ends with whatever ends a jog, and does not go on afterwards
        if self.powered and self.machine.mode == "walk" and self.machine.held and any(i.kind == "pause" for i in intents):
            self._ask_legs()                 # A is about to walk on: the robot stands on held legs, and the time is there
        status = self._status(t, present, jaw, controls, lost)
        if not self.powered and any(i.kind == "start" for i in intents):
            status.jaw_goal = self._jaw_goal_kept()
        if lost and self.machine.mode == "park" and any(i.kind == "shutdown" for i in intents):
            # Pad intents have been discarded. Keep terminal shutdown available on the pad.
            status.link_lost = False
            intents = [gp.Intent("shutdown")]
        if self._port_error() and t >= self.next_port_said:      # before the servos, which it silences: a stage tells the first
            self.next_port_said = t + LET_GO_PERIOD_S
            self._tell(f"the servo board's USB port fails: {self._port_error()}", True)
        faults = []
        if set(self.hwi.missing) - self.hwi.passed_over:
            faults.append(f"servos not answering: {self.hwi.missing}" if set(self.hwi.missing) < set(self.hwi.ids) else NO_SERVO)
        if not status.imu_ok:
            faults.append("IMU fault")
        fault = ", ".join(faults) or None
        # A dead IMU keeps nobody from parking: the legs are held, the arm takes its checked path, and the pad is
        # where the power can go off. Only on a press that came after the fault was told, or a park that began in Walk.
        parks = fault == "IMU fault" and fault == self.feedback_fault and self.machine.mode in ("arm", "moving") and \
            not any(i.kind == "stop" for i in intents) and (self.machine.parking or any(i.kind == "park" for i in intents))
        if parks:
            intents = [i for i in intents if i.kind in (("park", "go", "pause") if self.machine.parking else ("park",))]
        elif fault and self.machine.mode in ("idle", "park", "arm", "moving"):
            # Suppress queued motion and stop right now, even during a link-loss brake or park.
            if fault != self.feedback_fault or any(i.kind in ASKED for i in intents):    # to a press it is said again: it does nothing
                self._tell(f"feedback stop: {fault}", True)
            self.repeat.clear()
            self.lines.clear()
            status.start_checks_ok = False
            status.link_lost = False
            # Park can switch off torque without motion, even with a silent servo.
            shutdown = self.machine.mode == "park" and any(i.kind == "shutdown" for i in intents)
            typed = [i for i in intents if i.kind == "stop" and i.why != "watch"]       # a person's own stop still counts as one
            intents = [gp.Intent("shutdown")] if shutdown else [*typed, gp.Intent("stop", why="watch")]
        self.feedback_fault = fault
        out = self.machine.cycle(intents, status)
        if out.torque_off:
            self._let_go(out)
        if self.repeat and self.machine.need_centre:
            self._tell("a stick is off its centre: the jog is dropped")
            self.repeat.clear()
        if self.machine.mode != "arm" or self.machine.arm_mode != "free" or self.machine.parking or self.machine.jog_refused:
            self.repeat.clear()
        step = Step(messages=list(out.messages), events=list(out.events), halt=out.halt)
        told, before = [], self.lasting          # what is said in every cycle is told at once, and then every few seconds
        for text in out.messages:
            if text not in before or t - before[text] >= TOLD_AGAIN_S:
                self._tell(text)
                told.append(text)
        self.lasting = {text: t if text in told else before[text] for text in out.messages}
        if out.rumble and (told or not out.messages):
            self.shake()
        if out.fallen and self.powered:
            for _ in range(2):                   # nothing answers these writes, and they come once
                self.hwi.bus.sync_write("Torque_Limit", self.fall_limits)
        if self._lit() and not out.torque_off:
            self._power(t, out, reading)
            if out.pose is not None and self.powered:
                if not self.hwi.fixture:
                    self._send_legs(out.pose[:10], reading, status.feet_off_ground)
                self._correct(None if reading is None else np.r_[present[:10], reading[10:]])     # where the soles are seen from: the lean that the legs take back is none of the trunk's
                self._send_arm(out.pose[10:], out.jaw, reading, out.pose)
            elif out.arm is not None:
                self.legs_held, self.told_up = False, None
                self._send_arm(out.arm, out.jaw, reading)
        if out.walk is not None and self.limits is not None:
            out.walk = self.limits.clip(out.walk)
        self.last_walk = out.walk
        if out.walk is not None:
            head = np.zeros(4)
            if self.head_inputs is not None:
                head = self.head_inputs.values(self.arm, *self._arm_seen(reading, jaw))
            step.policy = not out.paused
            if step.policy and self.was_held:
                if self.lean is not None:
                    self.fall.expect(self.lean)
                self.flat, self.stood_s = True, 0.0      # and what was read on held legs does not count for this stand
                self.stood.clear()
                self.seen_soles.clear()
            step.paused = out.paused
            share = self.walk_share
            if self.pad is not None and self.link.at_rim(self.pad.latest):
                share = min(share, self.rim_share)
            if self.machine.stepping_on:     # the share is the sticks'; a slower walk than this one does not step
                share = 1.0
            step.commands = [share * float(v) for v in out.walk[:3]] + [float(v) for v in head]
            step.fast = bool(out.walk[3])
            if status.imu_ok:
                self.leg_gyro.reset()
                if self.slip:                # the policy reads the IMU itself, and would get the nothing
                    step.imu = self.kept_imu.copy()
            else:                            # gravity as it last stood, and the turning that the legs show
                step.imu = self._standing_reading()
                step.imu[:3] = self.leg_gyro.rate(None if present is None else present[:10], self.last_feet, config.LOOP_S)
        self.was_held = not step.policy
        self.stepping = step.policy and step.commands is not None and any(step.commands[:3])
        was, self.trips = self.trips, {}
        if self.powered:
            self._watches(t, out, was)
        answered = {i: s for i, s in self.hwi.state.items() if i not in self.hwi.missing}
        volts = [s["voltage"] for s in answered.values()]
        self.fallen_s = self.fallen_s + config.LOOP_S if self.machine.mode == "fallen" else 0.0
        quiet = self.eventful and (self.machine.mode == "park" and not self.trips and not self.let_go and not fault or self.fallen_s > FALLEN_KEPT_S)
        (self.recorder.pass_over if quiet else self.recorder.add)(t=t, mode=self.machine.mode, stance=self.machine.stance, walk=out.walk, command=step.commands and step.commands[:3], pose=out.pose,
                          fixture=self.hwi.fixture, legs=None if out.pose is None or self.hwi.fixture else [float(v) for v in out.pose[:10]], policy=False,
                          leg_goal=None if out.pose is None or self.hwi.fixture else [float(self.hwi.goals[n]) for n in config.STUDY_LEGS],
                          arm=self.arm_targets, arm_goal=self.goals, jaw=out.jaw, present=reading, jaw_read=jaw,
                          load={i: s["load"] for i, s in answered.items()},
                          temperature={i: s["temperature"] for i, s in answered.items()},
                          voltage_by_id={i: s["voltage"] for i, s in answered.items()},
                          current_raw={i: s["current_raw"] for i, s in answered.items() if "current_raw" in s},
                          voltage=float(statistics.median(volts)) if volts else None,
                          feedback_fault=fault, missing=list(self.hwi.missing), asked_again=self.hwi.asked_ids, errors={i: e for i, e in self.hwi.errors.items() if e}, feet=self.last_feet, imu=self.last_imu,
                          bus_s=self.hwi.last_read_s, cycle_s=time.perf_counter() - start)
        self.last_t = t
        return step
