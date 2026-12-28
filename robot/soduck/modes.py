"""Modes and their switches: Idle, Walk, Arm and Park (DESIGN 7.5, 7.6, 7.10; BUILD_PLAN section 9).

ModeMachine.cycle() takes the cycle's intents and the robot's status and returns what to do:
the walking command (None when the policy is off), and, when the legs are held, the pose of all
sixteen joints (ten legs, then six arm joints, as the study stores them) and the jaw. It never
touches hardware, so every rule here is tested without a robot.

Every stored posture moves the legs too: the study solves legs and arm together with both feet
planted. So stored motions are paths of sixteen angles, from the hub and back.

Rules, each from the design:
- Nothing moves at boot. Start (A held) is accepted only with every start check passed and the
  arm on the pad (the legs are held where they are) or the whole robot at a hub.
- Two stances, each with its own set of stored motions and its own hub (DESIGN 7.6): the study's
  stance on the floor template and the walking stance. Status.stance says which one the legs are
  in; the set in use follows it whenever the arm rests at a hub. Moving the legs from one hub to
  the other is a command of its own, accepted only with the robot lifted (feet off the ground).
- Walk -> Arm (Y): only standing still with the feet within tolerance of the set's anchors. The
  legs are held, then the robot settles from where it stopped to the hub. That settle is what the
  feet tolerance of DESIGN 7.6 covers; the tolerance is confirmed in bring-up.
- Arm -> Walk (Y): only in the walking stance, with the jaw open; the robot goes back to the hub
  first, and walking starts paused.
- Park (Y held) from anywhere. From Walk, command zero and wait until standing still.
  Then the legs go to the hub first, as for Arm: the policy stands leaning, and there the
  arm's way to the pad can tip the robot over (spikes/walking/REPORT.md). With the feet out
  of tolerance the arm follows the park path with the legs held where they stopped, provided
  the support check passes there. From Arm, return to the hub before parking.
- The jaw stays inside the range each path was checked over. Every stored motion carries that
  range (robot/tools/export_motions.py); the jaw command is held inside it while the motion runs
  and while the arm rests at the motion's end, and a motion starts only when the jaw's servo
  reads inside the range at its start (within JAW_READ_TOLERANCE). With something in the gripper
  that keeps the jaw out of range, the start waits, and B cancels it. A hand takes it out then, so
  after the jaw stood still outside its range the arm gives it three seconds to be gone, and says so.
  The park path was checked
  with the jaw closed, and at the pad a jaw opened by 10 to 75 degrees runs into the shoulder mount
  (spikes/handoff/REPORT.md), so a park motion without a range of its own gets the closed jaw.
- Free control (decision 2): the sticks jog the gripper, and the jaw moves too, each step through
  the guard (arm.FreeControl). The way back to the hub is the jog's own path in reverse, then,
  after a stored motion, that motion's own path back. RB in the middle of a jog: the stick jogs no
  more, the jog brakes within the acceleration limit, and only then does stored motions take over.
- Park + B held: torque off with the finger on the pad, then halt. Y held: back out of Park.
- B in Arm stops and holds: a stored motion slows to a stop along its path, and a jog brakes,
  each within the acceleration limit (a dead stop would be far beyond it, and the limit is there
  for balance). A watch's trip holds the arm where it is at once. A lost link: walking command
  zero and paused, a moving arm slows to a stop and holds, nothing new starts. The link is restored by centred sticks and A (gamepad.LinkWatch). That A does nothing
  else: what was paused goes on with the next one, and what was waiting for the jaw, or the legs on
  their way to a stance, has to be asked for again.
- A servo under load rests off its goal: in the walking simulation the legs by 2.5 degrees at the hub, and
  in Walk the arm, whose sag is not taken out there (settle.py). So the robot counts as being where its
  goals are while every reading is within `sag` of them, and a motion starts from the goals: nothing
  jumps. A reading further off is believed. A watch's trip and a fall always hold the reading.
- After any mode switch the sticks do nothing until both have been centred.
- Battery: below the first threshold no new reach starts; below the second, in Arm the robot
  returns to the hub and parks; in Walk the program warns.
- The legs are never frozen in stride. A pause (A), a lost link and a dead IMU command zero and leave
  the policy on until the robot stands still and has read its soles, two seconds more, or for HOLD_AFTER_S
  if it never reads so; then the legs are held (_policy_off). A park from Walk and a servo that no longer answers stop it the same way. In
  the walking simulation holding the legs at once made the robot fall in 172 of 480 pauses, stopping
  first in none.
- A dead IMU: no walking. The policy stops on the reading of the last time it stood (controller.py).
  A reading that comes back starts nothing by itself. Parking still works.
- Walk starts only with every arm joint within CARRY_RAD of the carry posture, as read.
- A fall (the controller's fall watch, BRINGUP.md's rule): from any powered mode the policy stops,
  the legs, the arm and the jaw hold where they are, and nothing moves again; every command is
  refused until the operator has used the stop and restarted the program.
- Walk: the d-pad's left and right would move between carry postures, but only moves the policy
  file has passed in the walking simulation are allowed (decision 3), and none has been, so they
  do nothing and say so.
"""

import copy
import math
from dataclasses import dataclass, field, replace

import numpy as np

from .config import ARM as JOINTS, JAW_CLOSED_DEG, JAW_SHUT_DEG, LOOP_S
from .motions import START_TOLERANCE, Motion, Player, clamp_jaw, jaw_inside, near
from .watches import COLDER

LEGS = slice(0, 10)
ARM = slice(10, 16)
STILL = (0.0, 0.0, 0.0, False)
READ_S = 3.0                             # s: a park waits so long with held legs for its soles' reading, which is two seconds of standing still: legs that hunt in worn gears never give one
HOLD_AFTER_S = 1.5                       # s: a policy told to stop is switched off after this at the latest (spikes/walking)
CARRY_RAD = math.radians(5)              # how far from the carry posture an arm joint may read when Walk starts (spikes/walking: arm_off)
STEP_ON = (0.08, 0.0, 0.0, False)        # a slow walk forward while a leg's servo is silent, until a hand holds the robot: a stop at once fells it sooner (spikes/walking)
STEP_ON_S = 10.0                         # s: ... for this long at the most, then a stop after all
SOLES_DEG, SOLES_TWIST_DEG = 4.5, 4.0    # deg: a sole further off level, nose up or down, or the two further apart, walk nowhere (spikes/walking: ankle zeros)
# The floor's slope by both soles. In the simulation it is read to a degree, and of 120 walks at full stick 10 ended in a fall on 3 deg, 34 on 4 and 112 on 6
# (spikes/walking/floor.txt). A robot's own IMU may sit askew by a degree or two: that much is told, and beyond FLOOR_DEG it walks nowhere.
FLOOR_TOLD_DEG, FLOOR_DEG = 2.5, 3.5
# From where the policy stopped to the hub the trunk rights itself by 15 degrees on legs that give way. At the 30 deg/s of the other
# moves it swung on and fell backward on a robot with 20 ms of delay each way (spikes/walking/program.py, settle).
SETTLE_SPEED = math.radians(6.0)         # rad/s
RISE_CYCLES = 150                        # 3 s: the arm hangs a few degrees below its target in Walk (settle.py)
OWN_STOP_S = 2.0                         # s: an A this soon after the program stopped a walk by itself was meant for the stop
CRITICAL_S = 2.0                         # s: a battery whose level is critical for so long ends a walk (the level itself takes three readings: watches.BatteryWatch)
OFF_ASKED_S = 30.0                       # s: a shutdown asked for with the soles on something is carried out if it is asked for again within this time
KEPT_S = 0.3                             # s (call): a jaw that stands still outside its range for so long is kept from it by something
JAW_STILL = math.radians(1.0)            # and within this it stands still
WORKED_S = 2.0                           # s (call): or it is outside for so long in all, for a hand that works a thing loose moves it; a free one is in within 0.3 s
HAND_S = 3.0                             # s (call): for the hand that has taken it out
PARK_AGAIN_S = 10.0                      # s: after B a critical battery's park waits this long, for the hand that opens the jaw
HOT_NOTICE_S = 5.0                       # (call) s: what an arm at rest waits before it parks for a warm servo: that comes without a "low" before it, and a hand may be in there
PARK_NOTICE_S = 2.0                      # s: the least time between telling of that park and the arm setting off
PARK_LOOKS = 50                          # cycles: how often a refused park looks whether a checked way has come back
# Presses and typed commands that are always answered: by what they start, by why not, or by one of these (_answer).
ASKED = ("go", "park", "unpark", "mode", "stance", "start", "shutdown", "legs", "none")
ASKED_AT_REST = ("jaw", "jaw_to", "arm_mode", "select")    # X, RB and the d-pad: they act where the arm rests, and are answered where it does not
STARTED, START_FIRST = "it is started already", "start first: hold A, or type start"
HANDS_AWAY = "hands away: the jaw is free, the arm moves in three seconds"
KEPT_AGAIN = "something keeps the jaw from its range again: the arm waits. Press B first, then empty the gripper"
STILL_WAITS = "it waits for the jaw still: B first, then empty the gripper"
NOT_IN_PARK = "that does nothing in Park: Y held (unpark) takes the arm off its pad, B held (shutdown) switches off"
NOT_IN_WALK = "that does nothing in Walk: Y (arm) first"
NOT_IN_ARM = "that does nothing in Arm: it is for Park"
IN_ARM = "it is in Arm already"
IN_THE_AIR = "neither foot switch reads a floor: not walking. Set the robot down on both feet, hands off, then press A"
STANDS_FIRST = "it stands still first, and that goes on by itself: wait"
FALLEN = "fallen: press the stop. Nothing moves until a restart"
FALLEN_IDLE = "fallen: press the stop. Nothing starts until a restart"
SUPPLY_LOW = "supply below 6.6 V: the arm holds and nothing starts; check the supply"
ONLY_PARK = "battery critical: nothing starts but the way to the pad. If that is refused too, hold the body (tied to its stand: the arm), press the stop: the arm drops"
NOTHING_HERE = "that does nothing here and now"
PAUSED = "the arm has paused on its way: A goes on, B ends it"
STILL_MOVES = "the arm still moves: press B, or wait, then again"
LEG_OFF = "a leg stands far off its goal: no reach and no jog until it is back"
OFF_ITS_PATH = ("something held the arm back, off its path: see that nothing holds it now, then hold Y to park, or press A in stored motions; "
                "if it is refused, hold the body (tied to its stand: the arm), press the stop: the arm drops")
OFF_AND_FLAT = OFF_ITS_PATH.replace(", or press A in stored motions", "")            # a critical battery starts nothing but the park
STAND_FIRST = ("a leg was held off its place too: set the robot on its stand, both feet hanging free, then hold Y to park; "
               "if it is refused, hold the body (tied to its stand: the arm), press the stop: the arm drops")
LIFT_FIRST = "set the robot on its stand first: the legs move with both feet hanging free"
NO_WAY_BACK = "no checked path back to the hub from here: jog back, or hold the body (tied to its stand: the arm), press the stop: the arm drops"
NO_PATH_TO_PAD = ("no checked path to the pad with the legs as they stand: take hold of the robot by its body, set both feet flat, and hold Y again; "
                  "if it is refused again, hold the body (tied to its stand: the arm), press the stop: the arm drops")
HELD_OFF = "held off its path: clear what holds the arm or a leg, then again; if nothing does, hold the body (tied to its stand: the arm), press the stop: the arm drops"
FEET_OFF = "the feet are off their place: hold Y to park; if that is refused too, hold the body (tied to its stand: the arm), press the stop: the arm drops"
JAW_READ_TOLERANCE = math.radians(3.0)   # a jaw reading counts as inside a range within this of its ends
JAW_CLOSED_TOLERANCE = math.radians(JAW_CLOSED_DEG)      # of a range that ends at closed: with the wider one the cube reads as closed once the zero is 0.4 degrees off
JAW_SHUT = math.radians(JAW_SHUT_DEG)      # shut by hand, the tips touch: that is closed too, and the program opens it to its own closed
LEGS_NEAR = math.radians(10.0)           # legs this close to a hub go there by themselves, the arm on its pad: less than between the hubs
LEGS_SAG = math.radians(3.0)             # what the held legs give under the robot
ARRIVED = math.radians(5.0)              # the arm trails its goal by less than this as a motion ends, also with a weight in the jaws
LEANT_AT_THE_HUB = math.radians(4.5)     # (call) the legs that the last run leaned against a tilt (settle.Upright) stand off the hub by so much, and are eased there
LEGS_STEP = math.radians(5.0) / 50       # a cycle: 5 degrees a second
WRIST_BY_HAND = math.radians(8.0)        # (call) as near as a hand lays the wrist: a centimetre at the finger. The servos turn it the rest of the way, as slowly as the legs


@dataclass
class Status:
    start_checks_ok: bool = True
    fixture: str = None
    standing_still: bool = True
    feet_in_tolerance: bool = True
    feet_off_ground: bool = False       # both foot switches open: the robot is lifted
    carried: bool = False               # and that for so long that it is no step
    stance: str = "walking"             # "walking" or "study": which hub's legs the robot stands in
    link_lost: bool = False
    sticks_centred: bool = True
    hands_off: bool = True               # and the d-pad and the triggers with them, which move only the arm
    on_feet: bool = False               # ... and at least one closed: it stands on something
    battery: str = "ok"                 # "ok", "low", "critical"
    volts: float = None                 # the battery's last reading
    hot: bool = False                   # a servo is near its own limit. The arm goes home and parks as on a critical battery: held out, that servo only gets warmer
    imu_ok: bool = True
    silent: bool = False                # a servo has not answered for a while
    leg_silent: bool = False            # ... and it is a leg's, no other is, and it went in a walk that was asked for
    fallen: bool = False                # the fall watch has tripped
    soles: tuple = (0.0, 0.0)           # how far each sole read nose up off level when the robot last stood still, deg (arm.soles_off); None: not read
    floor: tuple = None                 # how far the floor falls away ahead and to the left, deg, read with them (arm.floor_off); None: not read
    reading: bool = False               # it stands, and in less than two seconds they will be
    tripped: bool = False               # a watch found a servo too hot, or without its torque, in the last cycle
    warm: tuple = None                  # a leg's servo too warm to set off on another walk: its name, what it reads, below what it may; C
    let_go: tuple = ()                  # the servos last read without their torque
    leg_off: bool = False               # a held leg joint stands far off its goal: the stance is none that a reach was tried on
    walked_to: np.ndarray = None        # in Walk: the legs' goals as last sent, rad
    present: np.ndarray = None          # sixteen joints as read, rad: ten legs then six arm
    at: np.ndarray = None               # where the machine takes the robot to be (ModeMachine._where); it fills this in
    jaw_open: bool = True               # the jaw reads open
    jaw: float = None                   # the jaw's angle read from its servo, rad; None until read
    jaw_goal: float = None              # at a start: the goal that its servo still holds to, from the run before

    def __post_init__(self):
        self.at = self.present if self.at is None else self.at

    @property
    def critical(self):
        return self.battery == "critical" or self.hot


@dataclass
class Output:
    walk: tuple = None                  # (x, y, yaw, fast) for the policy, or None: policy off
    paused: bool = False
    pose: np.ndarray = None             # sixteen joint targets while the legs are held, else None
    arm: np.ndarray = None              # six arm targets while walking
    jaw: float = None                   # rad
    torque_off: bool = False
    halt: bool = False
    messages: list = field(default_factory=list)
    rumble: bool = False
    events: list = field(default_factory=list)   # for the walking script: ("gait_trim", +-1), ("projector",), ("sound",)
    fallen: bool = False                # this cycle the robot was found fallen: the controller lowers the arm's limits


def soles_level(soles):
    """Whether the soles read level enough to walk on, and near enough to each other. Not a number is not level."""
    return soles is not None and all(abs(d) <= SOLES_DEG for d in soles) and abs(soles[0] - soles[1]) <= SOLES_TWIST_DEG


def floor_level(floor, most=FLOOR_DEG):
    """Whether the floor reads level enough to walk on. What was never read is for soles_level to stop. Not a number is not level."""
    return floor is None or math.hypot(*floor) <= most


def slope(floor):
    """The floor in words."""
    ahead, left = floor
    return f"{math.hypot(ahead, left):.0f} deg off level, down {'ahead of' if ahead > 0 else 'behind'} the robot" if abs(ahead) >= abs(left) else \
        f"{math.hypot(ahead, left):.0f} deg off level, down to its {'left' if left > 0 else 'right'}"


def _near(present, posture):
    return present is not None and near(present, posture)


def _moves_legs(motion):
    """Whether it takes the legs along: a move between the stances, or a way back from where something had held a leg too. Only with both feet in the air."""
    return getattr(motion, "between", False) or getattr(motion, "to_a_dead_end", False) and bool(np.ptp(motion.postures[:, LEGS], axis=0).max() > 1e-6)


def _arm_near(present, posture):
    return present is not None and near(present[ARM], posture[ARM])


def _laid(present, posture):
    """The arm as a hand lays it on its pad: the finger is where the pad is, and no hand sets the two rolls and the flex of the wrist to 2 degrees."""
    return present is not None and near(present[ARM][:3], posture[ARM][:3]) and bool(np.abs(present[ARM][3:] - posture[ARM][3:]).max() <= WRIST_BY_HAND)


TIE_RAD = 1e-6                    # _on_path: segments this close count as tied (the jaw sent carries roundoff)


def _on_path(present, postures, jaw=None, jaw_path=None):
    """The segment i, from postures[i] to postures[i + 1], on which `present` stands within the tolerance
    a motion starts from; None if it stands on none. A stop leaves the robot between two samples.

    With the jaw's path and the jaw as last sent, the jaw is a coordinate too: where the arm stands still
    while the jaw moves (the pickup's grasp), the postures repeat and only the jaw tells the segments apart.
    There a tie goes to the later segment, so a jaw at the end of its closing counts as closed."""
    if present is None:
        return None
    with_jaw = jaw is not None and jaw_path is not None
    here = np.r_[present, jaw] if with_jaw else present
    path = np.column_stack([postures, jaw_path]) if with_jaw else np.asarray(postures)
    best = None
    for i in range(len(path) - 1):
        a, d = path[i], path[i + 1] - path[i]
        s = float(np.clip(np.dot(here - a, d) / max(float(np.dot(d, d)), 1e-12), 0.0, 1.0))
        point = a + s * d
        off = float(np.abs(here - point).max())
        if best is None or off < best[0] or (with_jaw and not (off > best[0] + TIE_RAD)):
            best = (off, i, point)
    return best[1] if best is not None and _near(present, best[2][:len(present)]) else None


def _jaw_held(motion, i):
    """Whether from segment i on the motion's jaw stays where it ends: the pickup after its grasp."""
    return motion.jaw_path is not None and np.allclose(motion.jaw_path[i:], motion.jaw_path[-1])


def _read_inside(jaw, allowed):
    if allowed is None:
        return True
    low = min(allowed[0], JAW_SHUT) if allowed[0] <= 0.0 else allowed[0]
    return jaw is not None and low - JAW_READ_TOLERANCE <= jaw <= allowed[1] + (JAW_CLOSED_TOLERANCE if allowed[1] <= 0.0 else JAW_READ_TOLERANCE)


class StoredSet:
    """The stored motions of one stance. library: name -> Motion over sixteen joints; 'hub_to_park'
    and 'hub_to_<target>' start at the hub. hub_jaw: the jaw's range at the hub (None: any)."""

    def __init__(self, library, hub, park, hub_jaw=None, jaw_closed=0.0):
        self.library = dict(library)
        self.hub = np.asarray(hub, float)
        self.park = np.asarray(park, float)
        self.hub_jaw = hub_jaw
        self.park_supported = None  # library.load supplies the check for the measured legs
        park_motion = self.library.get("hub_to_park")
        if park_motion is not None and park_motion.jaw is None:   # checked with the jaw closed
            closed = (jaw_closed, jaw_closed)
            park_motion.jaw = park_motion.start_jaw = park_motion.end_jaw = closed
        self.targets = sorted(k[len("hub_to_"):] for k in self.library if k.startswith("hub_to_") and k != "hub_to_park")

    def without(self, targets):
        """This set without the reaches that tipped this robot (stage 4). Never the park, nor the pickup, which stage 6 measures."""
        gone = {t for t in targets if t in self.targets and t != "pickup"}
        kept = copy.copy(self)
        kept.library = {k: m for k, m in self.library.items() if k not in {f"hub_to_{t}" for t in gone}}
        kept.targets = [t for t in self.targets if t not in gone]
        return kept


class ModeMachine:
    """library, hub, park: one stored set, used in either stance; or sets: stance -> StoredSet.
    restance: (from stance, to stance) -> Motion between the two hubs, run only with the robot lifted.
    free: an object with leans(pose), take_over(present, jaw, stuck), step(jog_value, jaw) -> (pose, jaw, refusal or None),
    way_back() -> Motion or None, and jaw (arm.FreeControl). jaw_open, jaw_closed: jaw angles, rad."""

    def __init__(self, library=None, hub=None, park=None, jaw_open=0.9, jaw_closed=0.0, sets=None, restance=None,
                 free=None, hub_jaw=None):
        self.jaw_open, self.jaw_closed = jaw_open, jaw_closed
        if sets is None:
            sets = {"any": StoredSet(library, hub, park, hub_jaw, jaw_closed)}
        self.sets = dict(sets)
        self.restance = dict(restance or {})
        for motion in self.restance.values():
            motion.between = True            # moves the legs: only with the robot lifted
        self.stance = next(iter(self.sets))
        self._use_set(self.sets[self.stance])
        self.mode = "idle"
        self.arm_mode = "free"
        self.player = Player()
        self.after = None
        self.selected = 0
        self.dropped = None              # a selected target that the set now in use does not have
        self.paused = False
        self.held = True                    # in Walk: the policy is off and the legs are held
        self._imu_said = False              # the dead IMU was reported
        self._silent_said = False           # ... and a silent servo
        self.stepping_on = False           # a leg's servo went silent in stride: it steps on until a hand has the robot
        self._steps_on = 0                  # cycles of that
        self._critical_s = 0.0              # for how long the battery has been critical in Walk, counted down ten times slower
        self.walks_from_v = 0.0             # below this A does not walk on: stage 3's figure, from how far the battery sags
        self.colder_by = 0.0                # ... and by how many degrees the robot was colder at the start than at stage 3: the sag grows with it
        self.off_asked_s = 0.0             # s left in which a shutdown with the soles on something is carried out
        self._own_stop_s = 0.0              # s left in which A does not walk on: the program itself has just stopped the walk
        self._soles_said = None             # ... and soles that read too far off level to walk
        self._arm_asked = False             # Y in Walk, which waits for the soles to be read
        self._policy_stop_s = 0.0           # how long the policy has been stopping
        self._held_s = 0.0                  # and for how long the legs have been held since
        self.parking = False
        self.park_path = None
        self.need_centre = False
        self.jaw = jaw_closed            # not sent until Start: nothing moves at boot
        self.rest_jaw = None             # the jaw's range where the arm rests now (None: any)
        self.pending = None              # (motion, after): a start waiting for the jaw to come into range
        self._no_wait_for_the_jaw()      # whether something keeps the jaw from where a start waits for it, and since when it is free
        self.stopping = False            # B while moving: slowing along the path to a stop
        self.hold = self.hub.copy()
        self.free = free
        self.free_ready = False
        self._last_refusal = None
        self._rise, self._rise_told = 0, False      # cycles left for the arm to come up to the hub after Walk
        self.wrist_goal = None           # on the pad, laid there by hand: the pad's own wrist, on the way there
        self.leg_goal = None             # on the pad, the feet in the air: the hub's legs, on the way there
        self.half_way = False            # a move between the stances stopped before its end
        self.stopped = None              # any other stored motion stopped before its end: on or back along it
        self._along_last = None          # the last path built along it, kept while it waits for the jaw
        self._tripped = False            # a trip has held the arm since it last moved (see _arm)
        self._held_from = []             # (the hold a trip took from the readings, the goals then) of each trip since the hub: see _onto_the_path
        self._by_hand = False            # a person has asked for the park or the way back that is under way
        self._trip = None                # (the hold a trip took from the readings, the goals then): see _on_stopped
        self.sag = np.zeros(16)          # rad: how far each joint may rest off its goal; the controller sets it
        self._sent = np.full(16, np.nan)  # the goals in force; not a number where the program holds no joint
        self._goal = None                # the pose last sent: where the arm is when no reading comes
        self._jaw_sent = None            # the jaw last sent: where a trip holds it
        self._free_backs = []            # ways back along jogs that free control handed over, the latest last
        self._free_goal = False          # the hold is free control's goal, which may run ahead of a blocked arm
        self._leads_back = True          # ... and whether that jog's way back is kept: not into a dead end
        self._out_of_dead_end = False    # free control was started where no checked way led to the hub: its way back leads there again
        self._under_way = False          # a motion runs, or ended with the arm not there yet
        self._lost_at = (None, False)    # the same, and nor does a way that a person has to ask for: see _lost
        self._stuck_at = (None, False)   # (the hold and what else decides it, whether it is a dead end): see _stuck
        self._park_refused = None        # where a battery-critical park was refused, not tried again there
        self._park_again_s = 0.0         # how long that park still waits after B
        self._again_said = False         # that wait was told
        self._look_say = 0               # the cycles until it is looked up again whether there is a park to tell of
        self._stop_owed = False          # a stop typed while the link is lost
        self._look_again = 0             # the cycles until a refused park looks again whether a checked way has come back
        self._only_hot = False           # a servo is too hot, and the battery is not critical
        self._battery_low = False
        self._hot_told = False           # ... and the person knows that the arm will move for it
        self._critical_said = False      # a critical battery was told during a jog out of a dead end
        self._critical_told = False      # ... or while the arm moves
        self._homeward = False           # a paused arm has been promised to its pad at the next press, whatever is read by then
        self._link_back = False          # the link was lost: the press that brings it back moves nothing
        self._still, self._look_in = False, 0    # a dead end during a jog, and the cycles until it is looked up again: see _still_stuck
        self._stored_after_brake = False  # RB in the middle of a jog: stored motions once the jog has braked

    # ---------------------------------------------------------------- sets
    def _use_set(self, stored):
        chosen = getattr(self, "dropped", None)         # the target the operator chose, if the last set lacked it
        if chosen is None and getattr(self, "targets", None) and hasattr(self, "selected"):
            chosen = self.targets[self.selected]
        self.current = stored
        self.library, self.hub, self.park, self.targets = stored.library, stored.hub, stored.park, stored.targets
        if chosen is not None:      # the selection is a target, not a place in a list: the sets differ in length and order
            if chosen in self.targets:
                self.selected, self.dropped = self.targets.index(chosen), None
            else:
                self.selected, self.dropped = 0, chosen     # said at the next A, before anything moves

    def _set_for(self, stance):
        if stance in self.sets:
            return stance, self.sets[stance]
        if len(self.sets) == 1:
            return self.stance, self.current
        return None, None

    def _where(self, present):
        """The readings, with the legs' and the arm's goals in their place where they are only sagging from them."""
        if present is None:
            return None
        at = np.array(present, float)
        for part in (LEGS, ARM):
            if np.all(np.abs(at[part] - self._sent[part]) <= self.sag[part]):
                at[part] = self._sent[part]
        return at

    def _follow_stance(self, status):
        """At rest at a hub, use the set of the stance the legs are in."""
        name, stored = self._set_for(status.stance)
        if stored is not None and stored is not self.current and _near(status.at, stored.hub):
            self.stance = name
            self._use_set(stored)

    # ---------------------------------------------------------------- helpers
    def _say(self, out, text, rumble=False):
        if self._only_hot:                       # the same way home, for another reason
            text = text.replace("battery critical", "a servo is too hot").replace("battery low", "battery low" if self._battery_low else "a servo is too hot").replace("Charge it", "Let it cool").replace("charge it", "let it cool")
        out.messages.append(text)
        out.rumble = out.rumble or rumble

    def _no_torque(self, status, out):
        self._say(out, f"no torque in servo {', '.join(map(str, status.let_go))}: hold the body (tied to its stand: the arm), press the stop: the arm drops. Nothing moves until a restart", True)

    def _legs_first(self, status, out, path):
        """Off the pad only from the legs that a stance's park ends with: the study's lean the trunk forward under the parked
        arm. A stand or a hand sets them to a few degrees: with the feet in the air they go the rest by themselves, slowly,
        the arm still on its pad. Then the way off the pad is asked again."""
        off = {} if status.present is None else \
            {name: min(float(np.abs(status.present[LEGS] - q[LEGS]).max()) for q in (s.hub, s.park)) for name, s in self.sets.items()}
        name = min(off, key=off.get) if off else None
        if name is None or not off[name] <= LEGS_NEAR:
            self._say(out, "no checked path from the pad" if path is None else
                      "the legs stand at neither stance: shut down (hold B), set them at a hub by hand, start again", True)
        elif not status.feet_off_ground:
            self._say(out, f"the legs stand {math.degrees(off[name]):.0f} deg off their stance: hold Y again with both feet in the air, and they go there first")
        else:
            self.stance = name
            self._use_set(self.sets[name])
            self.leg_goal = self.park[LEGS].copy()
            self._say(out, f"the legs go to the {name} stance")

    def _off_the_pad(self, status):
        """Which joint of the arm is the furthest from how it lies on the pad, for the hand that lays it there."""
        off = [np.degrees(np.abs(status.at[ARM] - s.park[ARM])) for s in self.sets.values() if s is not None] if status.at is not None else []
        if not off or not np.isfinite(off).all():
            return ""
        share = lambda d: d / np.degrees(np.r_[[START_TOLERANCE] * 3, [WRIST_BY_HAND] * 3])      # noqa: E731  of what each may be off
        least = min(off, key=lambda d: share(d).max())
        k = int(share(least).argmax())
        return f": the {JOINTS[k].replace('_', ' ')} is {least[k]:.1f} deg off"

    def _wrist_home(self):
        if self.wrist_goal is None:
            return
        left = self.wrist_goal - self.hold[ARM][3:]
        self.hold = self.hold.copy()
        self.hold[13:16] += np.clip(left, -LEGS_STEP, LEGS_STEP)
        if np.abs(left).max() <= LEGS_STEP:
            self.wrist_goal = None

    def _legs_home(self, stop, status, out):
        if self.leg_goal is None:
            return
        if stop or not status.feet_off_ground:
            self.leg_goal = None
            self.hold = np.r_[self._here(status)[LEGS], self.hold[ARM]]          # where they are, not where they were to be: something may hold one
            self._say(out, "stopped: the legs hold where they are, for they move only with both feet in the air")
            return
        left = self.leg_goal - self.hold[LEGS]
        self.hold = self.hold.copy()
        self.hold[LEGS] += np.clip(left, -LEGS_STEP, LEGS_STEP)
        if np.abs(left).max() <= LEGS_STEP:
            self.leg_goal = None
            self._say(out, "the legs stand at their stance: hold Y again for the way off the pad")

    def _jaw_reads_closed(self, status):
        return status.jaw is not None and min(self.jaw_closed, JAW_SHUT) - JAW_READ_TOLERANCE <= status.jaw <= self.jaw_closed + JAW_CLOSED_TOLERANCE

    def _jaw_range(self):
        if self.mode == "moving" and self.player.motion is not None:
            return self.player.motion.jaw
        if self.mode == "park":
            return self.park_path.end_jaw if self.park_path is not None else (self.jaw_closed, self.jaw_closed)
        if self.pending is not None:
            return self.pending[0].start_jaw
        return self.rest_jaw

    def _jaw_there(self, motion, status, out):
        """Whether the jaw reads where this start wants it. If something kept it from there, a hand has just taken that out:
        it is told that the arm sets off, and gets HAND_S to be gone. A silent reading, or a short one outside, says nothing."""
        jaw = status.jaw
        if not (_read_inside(jaw, motion.start_jaw) and _read_inside(jaw, motion.jaw)):
            if jaw is not None:
                self._outside_s += LOOP_S
                if self._jaw_at is None or abs(jaw - self._jaw_at) > JAW_STILL:
                    self._jaw_at, self._still_s = jaw, 0.0
                self._still_s += LOOP_S
                self._waited_s += LOOP_S
                self._jaw_kept |= self._still_s > KEPT_S or self._waited_s > WORKED_S
                if self._outside_s > KEPT_S and self._hand_s:
                    self._hand_s = 0.0           # it was told that the arm sets off, and that is no longer so
                    self._say(out, KEPT_AGAIN.replace("Press B", "Hold B") if self.mode == "park" else KEPT_AGAIN)
            return False
        self._outside_s = 0.0
        if self._jaw_kept and self._hand_s < HAND_S:
            if self._hand_s == 0.0:
                self._say(out, self._hands_away())
            self._hand_s += LOOP_S
            return False
        self._no_wait_for_the_jaw()
        return True

    def _no_wait_for_the_jaw(self):
        self._jaw_kept, self._jaw_at = False, None
        self._still_s = self._waited_s = self._outside_s = self._hand_s = 0.0

    def _hands_away(self):
        return HANDS_AWAY + (" (hold B to stay on the pad)" if self.mode == "park" else "")

    def _start(self, motion, status, out, after=None):
        """Start a motion; if the jaw reads outside the motion's range, bring it in and wait (pending)."""
        if status.let_go:                        # it would move for up to a second, until the look at the torques stops it again
            self.pending = None
            self._no_torque(status, out)
            return False
        if not self._jaw_there(motion, status, out):
            self.jaw = clamp_jaw(clamp_jaw(self.jaw, motion.start_jaw), motion.jaw)
            out.jaw = self.jaw
            if not self._hand_s and (self.pending is None or (self.pending[0] is not motion and self.pending[0].name != motion.name) or status.critical):    # then again and again
                self._say(out, f"waiting for the jaw before {motion.name or 'the motion'} ({'hold' if self.mode == 'park' else 'press'} B first, then empty the gripper)")
            self.pending = (motion, after)
            out.pose = self.hold
            return False
        try:
            self.player.start(motion, status.at)
        except ValueError as e:
            self.pending = None
            self._say(out, str(e), True)
            return False
        self.pending = None
        if not str(motion.name).startswith("settle at the hub"):
            self._rise = 0                       # it is off its place in Walk: a later park has not to wait for it
        self.mode, self.after = "moving", after
        self.free_ready = False
        self._tripped = False                    # the arm moves again: a new trip holds where it then reads
        self._free_goal = False
        if not getattr(motion, "free", False):
            self._free_backs = []                # a stored path leaves the jogs behind: their ways back are stale
        if self.free is not None:
            self.free.kept = None                # and the dead end, if it was one
        self.jaw = clamp_jaw(self.jaw, motion.jaw)
        out.jaw = self.jaw
        return True

    def _run(self, name, status, out, after=None):
        if name not in self.library:
            self._say(out, f"no checked path for {name}", True)
            return False
        if status.battery != "ok" and name != "hub_to_park":
            self._say(out, "battery low: no new reach", True)
            return False
        return self._start(self.library[name], status, out, after)

    def _park_motion(self, present):
        """The park path from where the robot stands: the stored one when it is at the hub, otherwise
        the same arm path with the legs where they stopped after walking (DESIGN 7.6)."""
        motion = self.library.get("hub_to_park")
        if motion is None or present is None:
            return None
        if _near(present, motion.postures[0]) or _near(present, motion.postures[-1]):
            return motion
        if self.current.park_supported is not None and not self.current.park_supported(present[LEGS]):
            return None
        path = motion.postures.copy()
        path[:, LEGS] = present[LEGS]
        return Motion(path, speed=motion.speed, name="park, legs where they stopped", through=motion.through,
                      jaw=motion.jaw, start_jaw=motion.start_jaw, end_jaw=motion.end_jaw)

    def _back_to_hub(self, status, out, after=None):
        """None if already at the hub; otherwise start the way back and return whether it started.
        The way back is the jog's own path in reverse, then the stored motion whose end the robot is
        at, run backwards; or, with the arm at the carry posture and the feet in tolerance, a settle
        of the legs to the hub's."""
        if _near(status.at, self.hub):
            return None
        way = self._way_to_hub(status)
        line = None if callable(way) else self._onto_the_path(status)
        if line is not None:
            way = line if self._by_hand else OFF_AND_FLAT if status.critical else OFF_ITS_PATH
        if callable(way):
            return way(out, after)
        if line is None and not self._stuck():   # the way is there, but the robot does not stand where it is held
            way = FEET_OFF if _arm_near(status.at, self.hub) else HELD_OFF
        elif way == NO_WAY_BACK and status.leg_off:          # nor is a jog let through then
            way = HELD_OFF
        if way == NO_WAY_BACK and not status.feet_off_ground and self._onto_the_path(replace(status, feet_off_ground=True)) is not None:
            way = STAND_FIRST
        self.pending = None                      # a park that waited for the jaw ends too, or this would be said in every cycle
        self._say(out, way, True)
        return False

    def _onto_the_path(self, status):
        """Where no checked way leads home: a jog's way back to where something had held the arm back, or from there back onto its path."""
        jogged = self._free_way_back(status)
        if jogged is not None:                   # to a dead end: any other is a way home by itself (_way_to_hub)
            if not status.feet_off_ground and _moves_legs(jogged):
                # begun on the stand, and now the legs carry the robot: the arm's part of it alone, where the legs are not far from their end
                end = jogged.postures[-1]
                jogged = self._person_only(self.free.line(self.hold, np.r_[self.hold[LEGS], end[ARM]], self.jaw)) if self._legs_fit(end) else None
            return None if jogged is None else lambda out, after: self._start(jogged, status, out, after=("then", after))
        line = self._line_back(status)
        return None if line is None else lambda out, after: self._start(line, status, out, after=("then", after))

    def _line_back(self, status):
        """Something held the arm back, a trip took its reading for the hold, and that is on no checked path: the few degrees to where the program
        had sent it, if the guard passes them, and from there on as usual. It goes only for a person who asks: a battery alone would push on and on."""
        sent = next((sent for hold, sent in reversed(self._held_from) if np.array_equal(self.hold, hold)), None)
        if sent is None or not hasattr(self.free, "line") or not _near(status.at, self.hold):
            return None
        to = sent.copy()
        if not status.feet_off_ground:                       # the legs that carry the robot stay where they are
            if not self._legs_fit(to):                       # and from there no path would go on: nothing is begun that only the stand can end
                return None
            to[LEGS] = self.hold[LEGS]
        return self._person_only(self.free.line(self.hold, to, self.jaw, legs_most=LEGS_NEAR if status.feet_off_ground else LEGS_SAG, lifted=status.feet_off_ground))

    def _legs_fit(self, there):
        """Whether the held legs stand near enough to a posture's for the path to go on from there."""
        return np.abs(self.hold[LEGS] - there[LEGS]).max() < START_TOLERANCE

    @staticmethod
    def _person_only(line):
        """Stopped on its way, what is left of it is for a person's word too."""
        if line is not None:
            line.free = line.to_a_dead_end = True
        return line

    def _way_to_hub(self, status):
        """The checked way back to the hub, found but not started: way(out, after) starts it and returns whether it
        did. Where there is none, the reason instead."""
        jogged = self._free_way_back(status)
        if jogged is not None and not getattr(jogged, "to_a_dead_end", False):
            return lambda out, after: self._start(jogged, status, out, after=("then", after))
        held = "no checked way back from {} with the jaw held: jog back, or hold the body (tied to its stand: the arm), press the stop: the arm drops"
        for motion in self.library.values():
            if _near(status.at, motion.postures[-1]):
                back = motion.way_back()        # the pickup's keeps the jaw closed on the cube
                if back is None:
                    return held.format(motion.name or "here")
                return lambda out, after: self._start(back, status, out, after)
        stopped = self._on_stopped(status)
        if stopped is not None:                  # a stored motion stopped part way: along it, towards the hub
            motion, i = stopped
            first, last = motion.postures[0], motion.postures[-1]
            onward = True if _near(last, self.hub) else False if _arm_near(first, self.hub) else \
                True if _arm_near(last, self.hub) else None
            if onward is not None:               # on if it was on its way to the hub, back if it had left it;
                to = last if onward else first   # an end at the carry posture but not the hub: the rest from there
                if not onward and _jaw_held(motion, i) and motion.way_back() is None:
                    return held.format(motion.name or "here")
                return lambda out, after: self._along(motion, i, onward, status, out, after if _near(to, self.hub) else ("then", after))
        on = self._between_hubs(status)
        if on is not None:                       # a move between the stances stopped half way: back along it
            return lambda out, after: self._along_the_move(on, False, status, out, after)
        if status.feet_in_tolerance:
            # The settle goes to the hub of the stance the feet read, the one the search checked it for:
            # never to the hub of the set in use when the feet are in the other stance.
            name, stored = self._set_for(status.stance)
            if stored is not None and _arm_near(status.at, stored.hub):
                def settle(out, after):
                    if stored is not self.current:
                        self._say(out, f"the feet read as the {name} stance: its set is in use now")
                        self.stance = name
                        self._use_set(stored)
                    return self._start(Motion([status.at, self.hub], speed=SETTLE_SPEED, name="settle at the hub"), status, out, after)
                return settle
        return NO_WAY_BACK

    def _arrived(self, after, status, out):
        """What a finished motion's `after` asks for, at the posture it ended in."""
        if isinstance(after, tuple) and after[0] == "stance":    # back along the jog onto the move: now on or back
            self.mode = "arm"
            self._restance(after[1], status, out)
            return
        if isinstance(after, tuple):            # back along the jog: now the rest of the way
            self.mode = "arm"
            started = self._back_to_hub(status, out, after=after[1])
            if started is None:
                self._arrived(after[1], status, out)
            return
        if after == "walk":
            if not _near(self.hold, self.hub):
                self._say(out, NO_WAY_BACK, True)
            elif "walking" in self.sets and self.stance != "walking":      # the way back ended at another hub
                self._say(out, "Walk only from the walking stance: set the robot on its stand and change the stance there", True)
            elif self._carries(status, out):
                self.mode, self.paused, self.held, self._arm_asked = "walk", True, True, False
                self._say(out, "Walk mode, paused: press A to walk")
        elif after == "park":
            self.mode, self.parking = "park", False
            self._say(out, "parked")
        elif after == "restance":           # the legs are at the other hub by the checked move: its set, read or not
            for name, stored in self.sets.items():
                if stored is not self.current and _near(self.hold, stored.hub):
                    self.stance = name
                    self._use_set(stored)
                    self.rest_jaw = stored.hub_jaw
                    break
            self._say(out, "at the other stance's hub")
        # after == "park_from_hub": back at the hub with self.parking still set, so the next
        # cycle's _to_park starts the park path there, once the jaw reads inside its range.

    def _start_park(self, status, out):
        motion = self._park_motion(status.at)
        if motion is None:
            self._say(out, NO_PATH_TO_PAD, True)
            return False
        if self._start(motion, status, out, after="park"):
            self.park_path = motion
            return True
        return False

    def _moving(self, status, out):
        if self._set_down(status, out):
            return out
        out.pose = self.player.step()
        if self.player.motion.jaw_path is not None:   # the way back along a jog retraces the jaw too
            out.jaw = self.jaw = self.player.motion.jaw_at(self.player.t)
        if self.player.done:
            motion = self.player.motion
            if getattr(motion, "between", False):
                self.half_way = False            # at a hub again
            if not getattr(motion, "free", False):
                self.stopped = None              # at the end of a stored path (a jog's way back leaves it standing)
            elif self._free_backs and motion is self._free_backs[-1]:
                self._free_backs.pop()           # that jog retraced: the one before it starts here
            self.hold = motion.postures[-1].copy()
            self.rest_jaw = motion.end_jaw
            self.player.stop()
            after, self.after = self.after, None
            self.mode = "arm"
            if _arm_near(self.hold, self.hub):     # the arm at the carry posture: the hub's range
                self.rest_jaw = self.current.hub_jaw
            self._arrived(after, status, out)
        return out

    # ---------------------------------------------------------------- one cycle
    def cycle(self, intents, status):
        before, arm_mode = self.mode, self.arm_mode
        status.at = self._where(status.present)
        self._only_hot, self._battery_low = status.hot and status.battery != "critical", status.battery != "ok"
        self._hot_told = self._hot_told and status.hot and self.mode not in ("idle", "park")
        self._under_way = self.mode == "moving" or self._under_way and self.mode == "arm" and not (
            status.present is not None and np.abs(np.asarray(status.present)[ARM] - self.hold[ARM]).max() < ARRIVED)
        as_it_was = self._doing()
        out = self._cycle(intents, status)
        if self.pending is None and not self.parking:
            self._no_wait_for_the_jaw()
        if not out.messages and not out.torque_off and self._doing() == as_it_was:
            self._answer([i for i in intents if i.kind in ASKED or i.kind in ASKED_AT_REST and (self.mode in ("moving", "park") or self.pending is not None)], status, out)
        self._sent = np.asarray(out.pose, float).copy() if out.pose is not None else np.full(16, np.nan)
        if out.pose is None and out.arm is not None:     # walking: the arm is the program's, the legs the policy's
            self._sent[ARM] = out.arm
        if out.pose is not None:
            self._goal = np.asarray(out.pose, float).copy()
        if out.jaw is not None:
            self._jaw_sent = float(out.jaw)
        if self.mode != before and self.mode != "moving":
            self.need_centre = True
            self.free_ready = False
            self._free_goal = False              # the hold is this mode's own now
        if self.arm_mode != arm_mode and not status.hands_off:
            self.need_centre = True
        return out

    def _doing(self):
        return self.mode, self.arm_mode, id(self.player.motion), self.player.paused, self.parking, self.pending is None, self.leg_goal is None, self._arm_asked

    def _answer(self, asked, status, out):
        """A press that did nothing gets a word, or it is pressed again and again. What was said once for a state is said again here."""
        if not asked:
            return
        kind = asked[0].kind
        if self.mode == "fallen":
            self._say(out, FALLEN)
        elif status.fallen:
            self._say(out, FALLEN_IDLE)
        elif self.mode == "idle":
            self._say(out, START_FIRST)
        elif kind == "start":
            self._say(out, STARTED)
        elif self.pending is not None or self._hand_s:
            self._say(out, self._hands_away() if self._hand_s else STILL_WAITS)
        elif self.mode == "park":
            self._say(out, NOT_IN_PARK)
        elif self.mode == "walk":
            self._say(out, STANDS_FIRST if self._arm_asked or self.parking else NOT_IN_WALK)
        elif self.mode == "moving" and self.player.paused and not self.stopping:
            self._say(out, PAUSED)
        elif self.mode == "moving" or self.parking or self.stopping:
            self._say(out, STILL_MOVES)
        elif kind in ("unpark", "shutdown", "legs"):
            self._say(out, NOT_IN_ARM)
        elif kind == "mode" and asked[0].value != "walk":
            self._say(out, IN_ARM)
        elif status.critical:
            self._say(out, SUPPLY_LOW if status.fixture else ONLY_PARK)
        else:
            self._say(out, STILL_MOVES if self._free_braking() else NOTHING_HERE)

    def _cycle(self, intents, status):
        out = Output(jaw=self.jaw)
        if self.mode != "arm" or self.arm_mode != "free" or self.pending is not None:
            self._stored_after_brake = False     # anything else that took the arm ends the wait for the brake
        self.off_asked_s = max(0.0, self.off_asked_s - LOOP_S) if self.mode == "park" else 0.0
        if status.sticks_centred and (status.hands_off or self.mode == "walk"):
            self.need_centre = False
        if self.need_centre:
            intents = [i for i in intents if i.kind not in ("walk", "jog", "jaw_rate")]
        kinds = {i.kind: i for i in intents}

        if status.fixture:
            forbidden = {"park", "unpark", "shutdown", "stance", "mode"}
            if forbidden.intersection(kinds):
                self._say(out, "stage 2 fixture: arm only, no pad or leg moves", True)
                kinds = {k: v for k, v in kinds.items() if k not in forbidden}
            if status.battery == "critical":
                from .gamepad import Intent
                active = self.mode == "moving" or self.pending is not None or self._free_braking()
                if (active or set(kinds) - {"stop", "walk", "jog", "none"}) and self._last_refusal != "supply":
                    self._last_refusal = "supply"
                    self._say(out, SUPPLY_LOW, True)
                kinds = {"stop": Intent("stop", why="watch")} if active or "stop" in kinds else {}
        if status.fallen and self.mode not in ("idle", "fallen"):
            self.mode = "fallen"
            self.parking, self.pending, self.paused = False, None, True
            self._note_stop()
            self.player.stop()
            self.hold = self._here(status)
            if status.jaw is not None:
                self.jaw = status.jaw
            out.fallen = True
            self._say(out, "fallen: press the stop now. The arm still holds, at a lowered torque limit", True)
        if self.mode == "idle" and status.fallen:
            if kinds and "fallen" != self._last_refusal:
                self._last_refusal = "fallen"
                self._say(out, FALLEN_IDLE)
            return out
        if self.mode == "fallen":
            out.pose, out.jaw = self.hold, self.jaw
            if kinds and "fallen" != self._last_refusal:
                self._last_refusal = "fallen"
                self._say(out, FALLEN)
            return out

        # A person's B holds the arm, also where the battery turns critical, or reads a little better, just then, or a watch trips in the
        # same cycle. A trip alone has no hand there. A stop typed while the link is lost is carried out once it is back.
        held = self.mode in ("arm", "moving") and any(i.kind == "stop" and getattr(i, "why", None) not in ("watch", "caught") for i in intents)
        if status.link_lost:
            self._stop_owed = self._stop_owed or held
        elif self._stop_owed:
            from .gamepad import Intent
            self._stop_owed, held = False, True
            kinds = {k: v for k, v in kinds.items() if k not in ("go", "pause")} | {"stop": kinds.get("stop", Intent("stop"))}
        self._park_again_s = max(0.0, self._park_again_s - LOOP_S)
        if held:
            self._park_again_s, self._again_said, self._look_say = PARK_AGAIN_S, False, 0
        if any(i.kind == "stop" and getattr(i, "why", None) == "caught" for i in intents) and self.mode in ("arm", "moving", "park"):
            if self.player.motion is not None:
                self._legs_stay(status)
            self.leg_goal = self.wrist_goal = self.pending = self.after = None
            self.parking = False
            self.hold = np.r_[self._here(status)[LEGS], self.hold[ARM]]
            if self.mode != "park":
                self._leave_free()
                if np.isfinite(self._sent).all():
                    self._held_from = self._held_from[-20:] + [(self.hold.copy(), self._sent.copy())]       # the way on, once the joint is free
            out.pose, out.jaw = self.hold, self.jaw
            return out
        if status.link_lost and self.mode == "idle":
            out.jaw = None                       # nothing was started: the servos may still hold what the last run left them
            self._say(out, "link lost: centre both sticks and press A, then start")
            return out
        if status.link_lost:
            self._link_back = True
            if self.stopping:                    # on its way to a park for the battery: that is told anew
                self.parking = False
            if set(kinds) - {"stop"}:
                self._say(out, "link lost: nothing typed starts a motion either; centre both sticks and press A first")
            if status.critical:
                self._say(out, "battery critical, and the link is lost: centre both sticks and press A, then hold Y to park. "
                          "If the link does not come back, hold the robot by its body and press the stop", True)
            if self.leg_goal is not None or self.wrist_goal is not None or self._arm_asked or self.player.motion is None and (self.pending is not None or self.parking):
                self.leg_goal = self.wrist_goal = None
                self.pending, self.parking, self._arm_asked = None, False, False     # the press that restores the link must not start it
                self._say(out, "link lost: what was waiting is cancelled, and nothing goes on by itself")
            if self.mode in ("arm", "moving") and self._under_way and any(i.kind == "stop" and getattr(i, "why", None) == "watch" for i in intents):
                self._hold_here(status, True)    # something is in the arm's way, and would be pushed for as long as the link is gone
                out.pose, out.jaw = self.hold, self.jaw
            elif self.mode == "walk":
                self._no_more_steps(status, out)
                self.paused = True
                out.walk, out.paused, out.arm = STILL, self._policy_off(status), self.hub[ARM].copy()
            elif self.player.motion is not None and self._set_down(status, out):
                pass
            elif self.player.motion is not None:
                self.player.hold()               # slows along the path to a stop (motions.Player)
                out.pose = self.player.step()
                if self.player.motion.jaw_path is not None:      # the jaw keeps to its own path while the arm slows
                    out.jaw = self.jaw = self.player.motion.jaw_at(self.player.t)
            elif self.mode == "arm" and self.free is not None and self.free_ready and getattr(self.free, "moving", False):
                self.hold, out.jaw, _ = self.free.step({"move": (0.0, 0.0, 0.0), "turn": (0.0, 0.0, 0.0)}, self.free.jaw)
                self.hold = np.asarray(self.hold, float)
                out.pose = self.hold
            else:
                out.pose = self.hold
                if self._jaw_sent is not None:   # holding: the jaw too, where it was last sent
                    out.jaw = self.jaw = self._jaw_sent
            self._say(out, "link lost: holding; centre both sticks and press A")
            return out

        if self.mode == "idle":
            return self._idle(kinds, status, out)

        if self.mode == "arm" and self.pending is None:
            self._follow_stance(status)
            if _near(status.at, self.hub):  # at a hub: nothing is left part way
                if self.stopped is not None or self.half_way:
                    self.rest_jaw = self.current.hub_jaw         # and the jaw has the hub's range again, not that of the motion it was stopped in
                self.stopped, self.half_way, self._free_backs, self._held_from = None, False, [], []
                if self.free_ready and hasattr(self.free, "leave_trail"):    # a jog that passes it: its way back leads to here, not to where it began
                    self.free.leave_trail(lambda posture: _near(posture, self.hub))
                    self._out_of_dead_end, self._leads_back = False, True

        if status.let_go and self.mode in ("arm", "moving", "park"):       # also a park that would wait for a jaw without torque, and a jog
            jog, begins = kinds.get("jog"), {"go", "park", "unpark", "stance", "mode", "legs"} | ({"pause"} if self.mode == "moving" else set())
            if begins & set(kinds) or jog is not None and (any(jog.value["move"]) or any(jog.value["turn"])):
                self._no_torque(status, out)
            kinds = {k: v for k, v in kinds.items() if k not in begins | {"jog"}}
            if self.leg_goal is not None:        # on the pad, the legs on the way to their stance
                self.leg_goal = None
                self._no_torque(status, out)
        self._by_hand = bool({"go", "park", "mode", "stance"} & set(kinds)) or self._by_hand and "stop" not in kinds and \
            (self.parking or self.pending is not None or self.mode == "moving")
        if self.mode != "moving" or "stop" in kinds:
            self._homeward = False
        if ("park" in kinds and self.mode != "park" or self._homeward and self.player.paused and {"go", "pause"} & set(kinds)) and not self.parking:
            self.parking = True
            self.pending = None
            self._say(out, "parking")
        if held and status.critical and not status.fixture and not any(i.kind == "stop" and i.why == "watch" for i in intents):
            self._say_again(status, out)         # not while a trip lasts: it stops every park. It is told once the trip is over
        if self.parking and "stop" in kinds and self.mode in ("arm", "moving", "walk"):
            self.parking = False                 # B or a watch ends a park, waiting or moving; the stop itself
            self.pending = None                  # is then handled as for any motion (slowing, or holding)
            self._say(out, "parking cancelled")
        if self.parking and self.mode == "moving" and self.player.paused and {"go", "pause", "park"} & set(kinds):
            self.player.resume()                 # A, or Y held, after a lost link: the park goes on
        if self.parking and not self.stopping:   # B's slowing ends first; the park then starts from where it held
            return self._to_park(status, out, kinds)

        if self.mode == "park":
            if "stop" in kinds or "shutdown" in kinds:
                self.wrist_goal = None
            self._wrist_home()
            self._legs_home("stop" in kinds or "shutdown" in kinds, status, out)
            out.pose = self.hold
            out.jaw = self.jaw = clamp_jaw(self.jaw, self._jaw_range())   # closed on the pad and on the way back
            if self.pending is not None and ("shutdown" in kinds or "stop" in kinds):       # the B that the wait asked for
                self.pending = None
                self._say(out, "the arm stays on its pad, and the legs hold. Hold B again to switch off")
            elif self.pending is not None and status.critical and not status.fixture:
                self.pending = None
                self._say(out, "battery critical: the arm stays on its pad. Charge it", True)
            elif self.pending is not None and not kinds:
                if self._start(*self.pending[:1], status, out, self.pending[1]):
                    out.pose = self.player.step()
            elif "shutdown" in kinds and status.on_feet and not self.off_asked_s:
                self.off_asked_s = OFF_ASKED_S
                self._say(out, "it stands on its feet, and the legs will let go: hold the robot by its body, or set it on its stand, then hold B again", True)
            elif "shutdown" in kinds:
                out.torque_off = out.halt = True
                self._say(out, "torque off with the finger on the pad; halting")
            elif "legs" in kinds:                    # the legs alone: this never takes the arm off its pad
                self._legs_first(status, out, None)
            elif "unpark" in kinds and status.critical and not status.fixture:
                self._say(out, "battery critical: the arm stays on its pad. Charge it", True)
            elif "unpark" in kinds and np.abs(self.hold[ARM][3:] - self.park[ARM][3:]).max() > LEGS_STEP:
                self.wrist_goal = self.park[ARM][3:].copy()
                self._say(out, "the wrist turns to its place on the pad: Y again in two seconds")
            elif "unpark" in kinds and status.at is not None and not _arm_near(status.at, self.hold):
                k = int(np.abs(status.at[ARM] - self.hold[ARM]).argmax())
                self._say(out, f"the {JOINTS[k].replace('_', ' ')} does not come to its place on the pad: {math.degrees(abs(status.at[ARM][k] - self.hold[ARM][k])):.1f} deg off. "
                          "Hold B to switch off, and see what holds it", True)
            elif "unpark" in kinds:
                path = self.park_path if self.park_path is not None and _near(status.at, self.park_path.postures[-1]) \
                    else self._park_motion(status.at)
                stored_park = self.library.get("hub_to_park")
                legs_known = (path is not None and path is self.park_path) or self._set_for(status.stance)[1] is self.current or \
                    (stored_park is not None and _near(status.at, stored_park.postures[-1]))
                if path is None or not legs_known:          # started on the pad with the legs at neither stance
                    self._legs_first(status, out, path)
                else:
                    unpark = path.reversed()
                    unpark.unparks = path            # stopped on it, Park goes back along it to the pad
                    if self._start(unpark, status, out, after="arm"):
                        out.pose = self.player.step()
            return out
        if self.mode == "walk":
            return self._walk(kinds, status, out)
        return self._arm(kinds, status, out)

    def _idle(self, kinds, status, out):
        out.jaw = None                       # nothing moves at boot
        if "start" not in kinds:
            return out
        if not status.start_checks_ok:
            self._say(out, "start refused: a start check failed", True)
            return out
        for name, stored in [self._set_for(status.stance)] + list(self.sets.items()):
            if stored is None:
                continue
            park_motion = stored.library.get("hub_to_park")
            pad_jaw = park_motion.end_jaw if park_motion is not None else (self.jaw_closed, self.jaw_closed)
            if not status.fixture and _laid(status.at, stored.park):
                if not _read_inside(status.jaw, pad_jaw):
                    self._say(out, "start refused: close the jaw by hand first (on the pad an open jaw meets the mount)", True)
                    return out
                self.stance = name
                self._use_set(stored)
                self.mode, self.hold = "park", np.r_[status.at[LEGS], self.park[ARM][:3], status.at[ARM][3:]]
                self.wrist_goal = self.park[ARM][3:].copy()
                self.park_path = None
                out.jaw = self.jaw = clamp_jaw(self.jaw_closed, pad_jaw)
                self._say(out, "started in Park")
                return out
            if (_near(status.at, stored.hub) if status.fixture else _arm_near(status.at, stored.hub) and near(status.at[LEGS], stored.hub[LEGS], LEANT_AT_THE_HUB)) and \
                    (not status.fixture or _read_inside(status.jaw, stored.hub_jaw)):
                self.stance = name
                self._use_set(stored)
                self.mode, self.hold = "arm", self.hub.copy()
                self.rest_jaw = stored.hub_jaw
                # the goal that the last run left it, if it still holds to that: with something between the fingers the reading would loosen the grip
                jaw = status.jaw_goal if status.jaw_goal is not None else status.jaw if status.jaw is not None else self.jaw_closed
                out.jaw = self.jaw = clamp_jaw(jaw, self.rest_jaw)
                self._say(out, "started in Arm at the hub")
                return out
        if status.fixture:
            self._say(out, "stage 2 start refused: study hub and closed jaw required", True)
        else:
            self._say(out, "start refused: put the arm on its pad by hand first" + self._off_the_pad(status), True)
        return out

    def _walk(self, kinds, status, out):
        out.arm = self.hub[ARM].copy()
        out.jaw = self.jaw = self.jaw_open
        for kind in ("gait_trim", "projector", "sound"):
            if kind in kinds:
                out.events.append((kind, kinds[kind].value))
        if "carry" in kinds:
            self._say(out, "no move between carry postures is cleared for walking (decision 3)")
        self._own_stop_s = max(0.0, self._own_stop_s - LOOP_S)
        asked = "pause" in kinds or "stop" in kinds
        if "stop" in kinds:                      # always a stop, where A would walk on
            if self._arm_asked and kinds["stop"].why != "watch":
                self._arm_asked = False
                self._say(out, "staying in Walk")
            elif self.paused and kinds["stop"].why != "watch":
                self._say(out, "it stands already: A, pressed for less than a second, walks on")
            kinds = {k: v for k, v in kinds.items() if k != "pause"} | ({} if self.paused else {"pause": kinds["stop"]})
        if status.tripped and not status.leg_silent:
            if not self.paused or asked:
                self._say(out, "a servo is too hot or has let go: not walking. Hold the robot by its body", True)
            self._own_stop(status)
            kinds = {k: v for k, v in kinds.items() if k != "pause"}
        if status.leg_silent and status.imu_ok and not self.paused and not status.carried and "pause" not in kinds and self._steps_on < round(STEP_ON_S / LOOP_S):
            self._steps_on += 1
            if not self.stepping_on:
                self._say(out, "Take hold of the robot, then press B: a leg servo does not answer, the robot walks on slowly "
                          "and may fall when it stops", True)
            self.stepping_on = self._silent_said = True
            out.walk, out.paused = STEP_ON, self._policy_off(status)
            return out
        self._critical_s = self._critical_s + LOOP_S if status.battery == "critical" else max(self._critical_s - LOOP_S / 10, 0.0)
        if status.battery == "critical" and (self._critical_s >= CRITICAL_S or self.paused):
            if not self.paused or "pause" in kinds:
                self._say(out, "battery critical: not walking. Hold Y to park, then charge it", True)
            self._own_stop(status)
            kinds = {k: v for k, v in kinds.items() if k != "pause"}
        if self.stepping_on:                    # A was pressed, or the servo is back: a stand, and only A walks again
            self.stepping_on = False
            if "pause" in kinds:
                self.paused = True
            self._own_stop(status)
            if status.silent and "pause" not in kinds:
                self._say(out, "hold the robot by its body: it stops walking now", True)
            elif not status.silent:
                self._say(out, "the leg servo answers again, and the robot stops now: keep hold of its body, then hold Y to park, and see to that servo's plug", True)
            kinds = {k: v for k, v in kinds.items() if k != "pause"}
        self._steps_on = 0
        if status.silent:                        # the policy would go on with old readings: stop, whichever servo it is
            if not self._silent_said or "pause" in kinds:
                self._say(out, "a servo does not answer: hold the body, no walking", True)
            self._own_stop(status)
            kinds = {k: v for k, v in kinds.items() if k != "pause"}
        self._silent_said = status.silent
        if not status.imu_ok:
            self._own_stop(status)
            self._arm_asked = False
            out.walk, out.paused = STILL, self._policy_off(status)
            if not self._imu_said or "pause" in kinds:       # once, and again to a press that asks for more
                self._say(out, "IMU not working: hold the body, no walking", True)
            self._imu_said = True
            return out
        self._imu_said = False
        if status.carried and (not self.paused or "pause" in kinds):         # in somebody's hands the policy would balance on them
            self._own_stop(status)
            self._say(out, IN_THE_AIR, True)
            kinds = {k: v for k, v in kinds.items() if k != "pause"}
        if "pause" in kinds and self.paused and self._own_stop_s > 0:        # pressed for the stop that has come by itself: not to walk on
            self._say(out, "it has just stopped by itself: read why first. Hands off, A again walks on", True)
        elif "pause" in kinds and self.paused and status.volts is not None and status.volts < self.walks_from_v:
            self._say(out, f"the battery reads {status.volts:.1f} V, and by stage 3's reading of its sag a walk needs {self.walks_from_v:.1f} V: charge it" + COLDER.format(self.colder_by) * (self.colder_by > 0), True)
        elif "pause" in kinds and self.paused and status.warm is not None:
            self._say(out, "the {} reads {:.0f} C: let the legs cool below {:.0f} before the next walk".format(*status.warm), True)
        elif "pause" in kinds:
            self.paused = not self.paused
            if not self.paused:                  # it stands on the policy until the sticks have been let go
                self.need_centre = True
                if not status.sticks_centred:
                    self._say(out, "let go of both sticks first, then walk on", True)
                kinds.pop("walk", None)
        cmd = kinds["walk"].value if "walk" in kinds else STILL
        if any(cmd[:3]) and not self.paused and not self._soles_level(status, out):
            cmd = STILL
        out.walk = STILL if self.paused else cmd
        out.paused = self._policy_off(status)
        if status.battery == "critical":
            self._say(out, "battery critical: hold Y to park now", True)
        self._arm_asked = "mode" in kinds and kinds["mode"].value == "arm" or self._arm_asked and "pause" not in kinds and not any(cmd[:3])
        if self._arm_asked:
            if status.standing_still and status.reading:     # the soles first: their twist goes out before the arm reaches
                if "mode" in kinds:
                    self._say(out, STANDS_FIRST)
                return out
            self._arm_asked = False
            if not (status.standing_still and status.feet_in_tolerance):
                self._say(out, "not standing still with the feet in place: staying in Walk", True)
                return out
            self.arm_mode = "free"
            out.walk, out.arm = None, None
            if _near(status.at, self.hub):
                self.mode, self.hold = "arm", self.hub.copy()
                self.rest_jaw = self.current.hub_jaw
                out.pose = self.hold.copy()
            elif self._start(Motion([status.at, self.hub], speed=SETTLE_SPEED, name="settle at the hub"), status, out, after="arm"):
                out.pose = self.player.step()
            else:
                self.mode, self.hold = "arm", status.at.copy()
                out.pose = self.hold.copy()
                return out                       # why is said
            self._say(out, "Arm mode: legs held")
        return out

    def _own_stop(self, status):
        """The program ends a walk that nobody paused. A person who was told to press A, or meant to stop it, may press only now."""
        if not self.paused:
            self._own_stop_s = OWN_STOP_S
        self.paused = True

    def _no_more_steps(self, status, out):
        """The link, or a park, ends the steps on a silent leg servo."""
        if self.stepping_on:
            self.stepping_on = False
            self._say(out, "hold the robot by its body: it stops walking now", True)

    def _soles_level(self, status, out):
        """Whether the soles and the floor under them read level enough to walk. The policy stands on ankles that are 6 degrees off,
        and on a floor that slopes, and falls once it walks."""
        level = soles_level(status.soles)
        if level and floor_level(status.floor):
            if floor_level(status.floor, FLOOR_TOLD_DEG):
                self._soles_said = None
            elif self._soles_said != "slope":
                self._soles_said = "slope"
                self._say(out, f"the floor reads {slope(status.floor)}: a level one is safer")
            return True
        if level:
            if self._soles_said != "floor":
                self._say(out, f"the floor reads {slope(status.floor)}: not walking. Set the robot on a level floor", True)
            self._soles_said = "floor"
            return False
        why = "unread" if status.soles is None else "off"         # each is told: a stick pushed early hears the first, and then what they read
        if self._soles_said != why and status.soles is None:
            self._say(out, "the soles were not read against level yet: not walking until it has stood still for three seconds", True)
        elif self._soles_said != why:
            left, right = status.soles
            self._say(out, f"the soles read {left:+.0f} and {right:+.0f} deg off level (left, right): not walking", True)
        self._soles_said = why
        return False

    def _carries(self, status, out):
        """Whether the arm reads at the carry posture: `sag` forgives more than the walks were tried with."""
        if status.present is None:
            self._say(out, "a servo does not answer: hold the body, no walking", True)
            return False
        off = float(np.abs(status.present[ARM] - self.hub[ARM]).max())
        if off <= CARRY_RAD:
            return True
        self._say(out, f"an arm joint reads {math.degrees(off):.0f} deg off the carry posture: not walking", True)
        return False

    def _policy_off(self, status):
        """Whether the policy is off this cycle and the legs held: once it has stopped, or had the time to. It
        balances until its soles are read, two seconds: held legs give way, and then no longer stand flat."""
        if not self.paused:
            self.held, self._policy_stop_s, self._held_s = False, 0.0, 0.0
        elif self.held:
            self._held_s += LOOP_S
        else:
            self._policy_stop_s += LOOP_S
            reads = status.standing_still and status.reading
            self.held = not reads and (status.standing_still or self._policy_stop_s > HOLD_AFTER_S)
        return self.held

    def _jaw_intents(self, kinds):
        if "jaw_to" in kinds:                    # from the command line: an angle, rad
            self.jaw = float(kinds["jaw_to"].value)
        if "jaw" in kinds:
            self.jaw = self.jaw_closed if abs(self.jaw - self.jaw_open) < abs(self.jaw - self.jaw_closed) else self.jaw_open
        if "jaw_rate" in kinds:
            towards_closed = np.sign(self.jaw_closed - self.jaw_open)
            self.jaw = float(np.clip(self.jaw + 0.02 * kinds["jaw_rate"].value * towards_closed,
                                     min(self.jaw_open, self.jaw_closed), max(self.jaw_open, self.jaw_closed)))

    def _hold_here(self, status, fault):
        """The arm holds where it reads, and pushes no further. fault: a watch's trip, and not a person's B."""
        # The hold comes from the readings once: when a trip first stops a moving arm, or free control,
        # whose goal may run ahead of an arm that is blocked. A trip is sent every cycle while it lasts,
        # and the let-go check trips once a second; a hold taken each time would sag with the readings.
        moving = self._under_way or self.stopping or \
            (self.mode == "arm" and (self.free is not None and self.free_ready or self._free_goal))
        first = (moving and not self._tripped) if fault else (self.mode == "moving" or self.stopping)
        self._tripped = self._tripped or fault
        if fault and moving:
            self.need_centre = True      # a stick that is still over would push on against whatever stopped the arm
        if self._jaw_sent is not None:   # the jaw held where it was last sent: in free control where the
            self.jaw = self._jaw_sent     # guard let it go, not where it was asked to; waiting, closing
        if self.player.motion is not None:   # the jaw kept to the range of the path the arm stopped on
            self.rest_jaw = self._stopped_jaw(self.player.motion)
        elif self.rest_jaw is not None:      # a park or a reach that waited had sent it out of the range it rested in
            self.rest_jaw = min(self.rest_jaw[0], self.jaw), max(self.rest_jaw[1], self.jaw)
        self._note_stop()
        self.player.stop()
        self.stopping = False
        self.mode = "arm"
        self._leave_free()
        if first:
            self.hold = self._here(status)
            if not status.feet_off_ground and np.isfinite(self._sent[LEGS]).all():
                self.hold[LEGS] = self._sent[LEGS]       # they carry the robot: held where one of them has given way to, it would give way again
            sagging = status.present is not None and np.array_equal(status.at, self._sent)
            self._trip = (self.hold.copy(), self._sent.copy()) if sagging else None
            if status.present is not None and np.isfinite(self._sent).all():
                self._held_from = self._held_from[-20:] + [(self.hold.copy(), self._sent.copy())]
            self._free_goal = False

    def _arm(self, kinds, status, out):
        if "stop" in kinds:
            self.need_centre = self.need_centre or not status.hands_off      # what is held over at that moment moves nothing afterwards
            self.after = None
            self.pending = None
            stop = kinds["stop"]
            fault = getattr(stop, "why", None) == "watch"
            if self.mode == "moving" and not fault and not self.player.at_rest:
                self.player.hold()               # B: slow to a stop along the checked path, then hold
                self.stopping = True
                self._say(out, "stopping")
            elif self.mode == "arm" and self.free is not None and self.free_ready and not fault:
                self._say(out, "stopped: holding")       # B in free control: the jog brakes to a stop where it is
            else:                                # a watch's trip: hold where the arm is now
                self._hold_here(status, fault)
                out.pose, out.jaw = self.hold, self.jaw
                self._say(out, "stopped: holding")
                return out
            kinds = {k: v for k, v in kinds.items() if k not in ("jog", "go", "pause")}
        if self.stopping and self._set_down(status, out):
            return out
        if self.stopping:
            out.jaw = self.jaw = clamp_jaw(self.jaw, self._jaw_range())
            out.pose = self.player.step()
            if self.player.motion.jaw_path is not None:
                out.jaw = self.jaw = self.player.motion.jaw_at(self.player.t)
            if self.player.at_rest:
                self.stopping = False
                self.hold = out.pose.copy()
                self.rest_jaw = self._stopped_jaw(self.player.motion)
                self._note_stop()
                self.player.stop()
                self.mode = "arm"
                self._say(out, "stopped: holding")
            return out
        if self.mode == "arm" and status.critical:
            self.pending = None                  # a motion that waited for the jaw: the park comes first
        if self.mode == "arm" and self.rest_jaw is None and self.pending is None and (self.arm_mode == "stored" or self._leans()):
            self._jaw_out_of_free(status)        # stored motions entered by a typed command, or free control that may not start here
        free_jaw = self.mode == "arm" and self.arm_mode == "free" and self.free is not None and self.pending is None and not self._leans()
        self._jaw_intents(kinds)
        if not free_jaw:
            self.jaw = clamp_jaw(self.jaw, self._jaw_range())
        out.jaw = self._jaw_sent if free_jaw and self._jaw_sent is not None else self.jaw      # in free control the guard moves it (_free)
        self._critical_told = self._critical_told and status.critical
        back, self._link_back = self._link_back, False
        if self.mode == "moving" and status.critical and not status.fixture:
            self._hot_told = True                # with the words that follow
            asked = "pause" in kinds or "go" in kinds
            kinds = {k: v for k, v in kinds.items() if k not in ("pause", "go")}
            if self.after == "walk" or self.after == ("then", "walk"):
                self.after = None if self.after == "walk" else ("then", None)      # to its pad and not into Walk
            if self.player.paused and not asked:         # by A, with a hand in there perhaps, or by a lost link: it does not set off by itself
                self._homeward = True
                self._say(out, "battery critical, hands away from the arm: press A, and it goes to its pad", True)
            elif self.outward:
                return self._turn_back(status, out)
            else:
                if self.player.paused:
                    self.player.resume()
                elif asked:
                    self._say(out, "battery critical: the arm goes on, for it parks after this motion. B stops it", True)
                if not self._critical_told:
                    self._say(out, "battery critical: the arm parks after this motion", True)
                self._critical_told = True
        if self.mode == "moving":
            if "pause" in kinds or "go" in kinds:
                (self.player.resume if self.player.paused else self.player.hold)()
            return self._moving(status, out)
        if self.pending is not None:
            motion, after = self.pending
            if _moves_legs(motion) and not status.feet_off_ground:
                self.pending = None              # set down while the jaw was coming into range
                self._say(out, LIFT_FIRST, True)
                out.pose = self.hold
                return out
            self._start(motion, status, out, after)
            out.pose = self.player.step() if self.mode == "moving" else self.hold
            return out
        if (self._only_hot and not self._hot_told or back and status.critical and self._park_again_s < HOT_NOTICE_S) and not status.fixture:
            self._hot_told = self._again_said = True
            self._park_again_s = max(self._park_again_s, HOT_NOTICE_S)
            self._say(out, f"battery critical: hands away from the arm, it parks in {math.ceil(self._park_again_s - 1e-9)} s", True)
        waits = self._park_again_s > 0           # whatever the battery reads meanwhile: a single better reading does not end it
        if not status.critical or status.fixture:           # on stage 2's stand the supply reads low, and there is no pad
            self._park_refused, self._critical_said = None, False
        else:
            lifted, refused = bool(status.feet_off_ground), self._park_refused
            if waits:
                self._say_again(status, out)     # where the battery turns critical only after B
                if any(k in kinds for k in ("go", "stance", "mode")):
                    self._say(out, "battery low: no new reach", True)
            elif self._free_braking() and self._still_stuck():           # no park goes from here: tried again once the arm is at rest
                if not self._critical_said:
                    self._critical_said = True
                    self._say(out, "battery critical: jog back to the path, the arm parks from there", True)
            elif refused is None or refused[0] != lifted or not _near(status.at, refused[1]) or self._way_opened(status):
                self.parking = True
                self._say(out, "battery critical: parking")
                out = self._to_park(status, out)
                refused_now = not self.parking and self.mode != "moving" and status.at is not None
                self._park_refused = (lifted, np.asarray(status.at, float).copy(), self._leads_home(status)) if refused_now else None
                self._look_again = PARK_LOOKS
                return out
            if self.arm_mode != "free" and "arm_mode" not in kinds:       # refused here already: said once, not every cycle
                out.pose = self.hold
                return out
            kinds = {k: v for k, v in kinds.items() if k in ("arm_mode", "jog", "jaw")}      # what leads out of a dead end, and no more
        if status.leg_off and {"go", "stance", "mode"} & set(kinds):
            self._say(out, LEG_OFF, True)
            kinds = {k: v for k, v in kinds.items() if k not in ("go", "stance", "mode")}
        if self._free_braking() and ("stance" in kinds or "mode" in kinds and kinds["mode"].value == "walk"):
            self._say(out, STILL_MOVES, True)    # taken or refused, it would stop the jog's goal within one cycle
            kinds = {k: v for k, v in kinds.items() if k not in ("stance", "mode")}
        if "arm_mode" in kinds and kinds["arm_mode"].value == "stored" and self.arm_mode == "free" and self._free_braking():
            self._stored_after_brake = True      # RB in the middle of a jog: it brakes first (_free), then this
        elif "arm_mode" in kinds and kinds["arm_mode"].value == "free" and self.arm_mode != "free" and self._leans():
            self._say_leans(out)
        elif "arm_mode" in kinds or (self._stored_after_brake and not self._free_braking()):
            self.arm_mode = kinds["arm_mode"].value if "arm_mode" in kinds else "stored"
            self._stored_after_brake = False
            if self.arm_mode == "stored" and self.rest_jaw is None:
                self._jaw_out_of_free(status)
                out.jaw = self.jaw
            self._say(out, f"arm: {self.arm_mode}")
        if "stance" in kinds:
            return self._restance(kinds["stance"].value, status, out)
        if "mode" in kinds and kinds["mode"].value == "walk":
            if self.half_way and not _near(status.at, self.hub):
                other = next((to for (start, to) in self.restance if start == self.stance), self.stance)
                self._say(out, f"half way between the stances: finish the move first (stance {other} or stance {self.stance})", True)
            elif status.stance != "walking":
                self._say(out, "Walk only from the walking stance: set the robot on its stand and change the stance there", True)
            elif not status.jaw_open:
                self._say(out, "open the jaw before walking", True)
            elif self._back_to_hub(status, out, after="walk") is None and self._carries(status, out):
                self.mode, self.paused, self.held, self._arm_asked = "walk", True, True, False
                self._say(out, "Walk mode, paused")
                out.walk, out.paused, out.arm = STILL, True, self.hub[ARM].copy()
                return out
            out.pose = self.player.step() if self.mode == "moving" else self.hold
            return out
        if self.arm_mode == "stored":
            if "select" in kinds and self.targets:
                self.dropped = None
                self.selected = (self.selected + kinds["select"].value) % len(self.targets)
                self._say(out, f"selected {self.targets[self.selected]}")
            if "go" in kinds and self.targets:
                if not _near(status.at, self.hub):
                    pickup = self.library.get("hub_to_pickup")
                    stopped = self._on_stopped(status)
                    with_it = pickup is not None and (_near(status.at, pickup.postures[-1]) or stopped is not None and _jaw_held(*stopped))
                    if self._back_to_hub(status, out):     # from a pickup nobody wants the next one: the second A would ask for it
                        self._say(out, "back to the hub with what the jaw holds: hands away until it stands there" if with_it else
                                  "back to the hub first: press A again there")
                elif self.dropped is not None:   # said at the hub, before anything moves to a target
                    self._say(out, f"{self.dropped} is not stored at the {self.stance} stance: {self.targets[self.selected]} "
                                   "is selected now; press A again to go there", True)
                    self.dropped = None
                else:
                    self._run("hub_to_" + self.targets[self.selected], status, out)
            out.pose = self.player.step() if self.mode == "moving" else self.hold
            return out
        return self._free(kinds, status, out)

    @property
    def outward(self):
        """The arm is on its way out to a target. All else that moves it ends at a hub, on the pad, or where the way to them goes on."""
        motion = self.player.motion
        return self.mode == "moving" and motion is not None and self.after is None and not self.stopping and \
            not any(_near(motion.postures[-1], s.hub) for s in self.sets.values())

    @property
    def straightens(self):
        """On the way from where a walk ended to the hub: the legs move with the robot's weight on them."""
        return self.mode == "moving" and str(getattr(self.player.motion, "name", "")).startswith("settle at the hub")       # also the rest of it, after a stop

    @property
    def heading(self):
        """Where a motion that runs on by itself ends: "pad", "hub", or None: out at a target, off the pad, between the stances, at rest."""
        motion = self.player.motion
        if self.mode != "moving" or motion is None or self.stopping or self.player.paused or self.outward or \
                getattr(motion, "between", False) or getattr(motion, "unparks", None) is not None:
            return None
        return "pad" if self.after == "park" else "hub"

    def _turn_back(self, status, out):
        """A reach on a critical battery: slowed to a stop along its path. At rest the park starts."""
        self._say(out, ("battery critical: " if status.critical else "") + "the arm stops here, and then it parks", True)
        self.player.hold()
        self.stopping = self.parking = True      # it parks, though the battery may read better by then
        out.pose = self.player.step()
        if self.player.motion.jaw_path is not None:
            out.jaw = self.jaw = self.player.motion.jaw_at(self.player.t)
        return out

    @property
    def jogging(self):
        return self.mode == "arm" and self.arm_mode == "free" and self._free_braking()

    @property
    def jog_refused(self):
        """The last push of the stick was refused for the battery, stage 2's supply or the trunk's lean, and not by the guard."""
        return self._last_refusal in ("battery", "supply", "leans")

    def _free_braking(self):
        """Free control is still moving the arm: a jog, or the brake after it."""
        return self.free is not None and self.free_ready and bool(getattr(self.free, "moving", False))

    def _leans(self):
        """Free control has not started, and the held legs lean the trunk too far for it to. Not where a trip left the
        arm off every checked way back: there a jog is the only way out but the stop, which drops the arm."""
        return self.free is not None and not self.free_ready and self.free.leans(self.hold) and not self._lost()

    def _lost(self):
        """Stuck, and nor does a park that a person asks for go from there."""
        if not self._stuck():
            return False
        here = (self._stuck_at[0], len(self._held_from))
        if self._lost_at[0] != here:             # a way that goes only on the stand is one too: the park says so
            self._lost_at = here, not any(self._onto_the_path(Status(present=self.hold, stance=self.stance, feet_off_ground=lifted)) for lifted in (False, True))
        return self._lost_at[1]

    def _stuck(self):
        """No checked way leads to the hub from where the program holds the robot. Only the hold counts, and no reading: an arm pushed off a
        hold that is on its path comes back to it when it is let go, and from feet that read off their place the park still goes."""
        here = (self.hold.tobytes(), self.jaw, self.stance, self.stopped, len(self._free_backs), self.half_way)
        if self._stuck_at[0] != here:            # looked up once and not every cycle: the search takes milliseconds
            held = Status(present=self.hold, stance=self.stance)
            self._stuck_at = here, not _near(self.hold, self.hub) and not callable(self._way_to_hub(held))
        return self._stuck_at[1]

    def _say_again(self, status, out):
        """After B, once: when the park of a critical battery is tried again. Not where none goes from here, or where it was refused for
        something that has not changed, such as a robot to be lifted first. Looked up once a second: a hand may let the arm go."""
        refused = self._park_refused
        if self._again_said or refused is not None and refused[2] and refused[0] == bool(status.feet_off_ground) and _near(status.at, refused[1]):
            return
        self._look_say -= 1
        if self._look_say > 0 and self._park_again_s > LOOP_S:       # the last cycle of the wait looks once more
            return
        self._look_say = PARK_LOOKS
        if self.mode == "moving" or self._leads_home(status):
            self._again_said = True
            self._park_again_s = max(self._park_again_s, PARK_NOTICE_S)
            self._say(out, f"battery critical: the park is tried again in {math.ceil(self._park_again_s - 1e-9)} s"
                      + ("; until then X opens the jaw" if self._x_opens() else ""))

    def _x_opens(self):
        """Whether X opens the jaw where the arm rests now. On a stored path the jaw keeps that path's range, which is mostly shut,
        and in free control beside the hub the guard decides."""
        shut = abs(self.jaw - self.jaw_closed) < abs(self.jaw - self.jaw_open)       # as X itself tells which way to go
        guarded = self.arm_mode == "free" and not np.allclose(self.hold, self.hub, atol=1e-3)
        return self.mode == "arm" and shut and not guarded and self.rest_jaw is not None and clamp_jaw(self.jaw_open, self.rest_jaw) > self.jaw + 0.3

    def _still_stuck(self):
        """Whether a jog out of a dead end has come to no checked way yet. While the arm moves it is looked up a few times a second:
        each time takes milliseconds here, and more on the robot."""
        if not self._out_of_dead_end:
            return False
        if self._look_in > 0 and self._free_braking():
            self._look_in -= 1
        else:
            self._still, self._look_in = self._stuck(), 10
        return self._still

    def _way_opened(self, status):
        """Whether a checked way leads to the hub from where a park was refused for want of one. The path is often within what counts
        as the same place, so a jog that comes back to it would end beside it with no park. At rest it is looked up once a second, from
        the readings, as the park itself does: a hand may hold the arm beside a goal that is on the path."""
        if self._park_refused[2]:                # there was one, so it was refused for something else
            return False
        if self._free_braking() and self._out_of_dead_end and not self._still_stuck():
            return True
        self._look_again -= 1
        if self._look_again > 0:
            return False
        self._look_again = PARK_LOOKS
        return self._leads_home(status)

    def _leads_home(self, status):
        """Whether a park goes from here: at the hub, along a checked way to it, or with the legs as Walk left them, as _to_park has it."""
        if _near(status.at, self.hub) or callable(self._way_to_hub(status)):
            return True
        return _arm_near(status.at, self.hub) and self._between_hubs(status) is None and self._on_stopped(status) is None and \
            self._park_motion(status.at) is not None

    def _say_leans(self, out):
        how = "RB, then A" if self.arm_mode == "free" else "A"       # in free control A does not go back
        self._say(out, f"the trunk leans too far for free control: back to the hub first ({how})", True)

    def _free(self, kinds, status, out):
        jog = kinds.get("jog")
        moving = jog is not None and (any(jog.value["move"]) or any(jog.value["turn"]))
        if self._stored_after_brake:
            moving = False                       # RB was pressed: the stick no longer jogs, the arm brakes
        if self.free is None or self._leans():
            if moving and self.free is None:
                self._say(out, "free control is not available", True)
            elif moving and self._last_refusal != "leans":
                self._last_refusal = "leans"
                self._say_leans(out)
            elif not moving and self._last_refusal == "leans":
                self._last_refusal = None        # the stick is back: the next push is told again
            out.jaw = self.jaw = clamp_jaw(self.jaw, self.rest_jaw)
            out.pose = self.hold
            return out
        if not self.free_ready:
            self._out_of_dead_end = self._stuck()
            self._leads_back = not self._lost()              # a dead end that a person's Y leads out of is one to come back to
            self.free.take_over(self.hold, self.free_jaw_start(status), stuck=self._out_of_dead_end)
            self.free_ready = True
        low = moving and status.battery != "ok" and not self._still_stuck()     # at a dead end the jog is the way to the pad
        if low:
            if self._last_refusal != "battery":
                self._say(out, "battery low: no new reach", True)
            moving = False
        slipped = moving and status.leg_off
        if slipped:                              # free control's guard knows the stance by the goals, not by a leg that has slipped
            if self._last_refusal != "leg":
                self._say(out, LEG_OFF, True)
            moving = False
            self._last_refusal = "leg"
        elif self._last_refusal == "leg" and not status.leg_off:
            self._last_refusal = None
        if moving or getattr(self.free, "moving", False) or abs(self.jaw - self.free.jaw) > 1e-9:
            value = jog.value if moving else {"move": (0.0, 0.0, 0.0), "turn": (0.0, 0.0, 0.0)}
            target, jaw, refused = self.free.step(value, self.jaw)
            if not np.allclose(target, self.hold):
                self._tripped = False            # the arm moves again: a new trip holds where it then reads
            self.hold = np.asarray(target, float)
            if refused and refused != self._last_refusal:
                self._say(out, refused, True)
            self._last_refusal = refused
            if refused and not moving:
                self.jaw = jaw                   # a jaw move the guard refuses is given up
        if slipped:
            self._last_refusal = "leg"           # said once a push, and not in every cycle that it brakes
        if low:
            self._last_refusal = "battery"       # said once a push
        elif self._last_refusal == "battery":
            self._last_refusal = None
        out.jaw = self.free.jaw
        self.rest_jaw = None
        out.pose = self.hold
        return out

    def free_jaw_start(self, status):
        """The jaw's goal in force, not its reading: with something between the fingers that would loosen the grip."""
        return self._jaw_sent if self._jaw_sent is not None else status.jaw if status.jaw is not None else self.jaw

    def _between_hubs(self, status):
        """(to, motion, i): after a move between the stances stopped before its end, the move from this
        stance's hub to `to`'s if the robot stands on it, on its segment i; otherwise None. Only a stop
        counts: legs that happen to lie near the move after walking keep their own ways."""
        if not self.half_way or status.at is None or _near(status.at, self.hub):
            return None
        for (start, to), motion in self.restance.items():
            if start == self.stance:
                i = _on_path(status.at, motion.postures)
                if i is not None:
                    return to, motion, i
        return None

    def _along_the_move(self, on, onward, status, out, after=None):
        """On along a move between the hubs stopped half way, or back to the hub it left: its own checked
        path from where it stopped, and like the move itself only with the robot lifted."""
        to, motion, i = on
        if not status.feet_off_ground:
            self._say(out, LIFT_FIRST, True)
            return False
        rows = motion.postures[i + 1:] if onward else motion.postures[i::-1]
        path = Motion(np.vstack([status.at, rows]), speed=motion.speed, name=f"the move {'on to the ' + to if onward else 'back to the ' + self.stance} hub",
                      through=motion.through, jaw=motion.jaw, start_jaw=motion.jaw,
                      end_jaw=motion.end_jaw if onward else motion.start_jaw)
        path.between = True
        return self._start(path, status, out, after)

    def _note_stop(self):
        """A motion that stops before its end leaves the robot on its path: remembered, so that it can go on
        or back along it. A move between the stances leaves the robot half way. Of a jog's way back the rest is kept, as the latest one."""
        motion = self.player.motion
        if motion is None or self.player.done:
            return
        if getattr(motion, "free", False):
            if self._free_backs and motion is self._free_backs[-1]:
                self._free_backs.pop()
            rest = motion.rest(self.player.t)
            if rest is not None:
                rest.free, rest.to_a_dead_end = True, getattr(motion, "to_a_dead_end", False)
                self._free_backs.append(rest)
            return
        if getattr(motion, "between", False):
            self.half_way = True
        else:
            self.stopped = getattr(motion, "resumes", motion)

    def _here(self, status):
        """Where the arm is: its reading or, while a servo is silent, the pose last sent (in Walk, the one sent
        before it, and the legs where the policy last sent them). Never an older hold, which a motion may have
        left far behind: holding that would jump the arm back to it."""
        if status.present is not None:
            return np.asarray(status.present, float).copy()
        here = (self._goal if self._goal is not None else self.hold).copy()
        if status.walked_to is not None:
            here[LEGS] = status.walked_to
        return here

    def _leave_free(self):
        """Free control hands over (RB, a typed command, a trip). Its way back along the jog is kept as a path of
        its own, and free control starts afresh when it comes back: at rest, from where the arm and the jaw
        then are, never from its old speed or jaw. Until then the hold is its goal (see the trip's hold)."""
        if self.free is not None and self.free_ready:
            back = self.free.way_back() if self._leads_back else None
            if back is not None:
                back.free, back.to_a_dead_end = True, self._out_of_dead_end
                self._free_backs.append(back)
            self._free_goal = True
        self.free_ready = False

    def _free_way_back(self, status):
        """The way back along the jog from where the arm is: free control's own, or the latest one it handed
        over; None if the arm is not at the start of one. A jog out of a dead end has none: it would lead back in."""
        if self.free is not None and self.free_ready and self._leads_back:
            back = self.free.way_back()
            if back is not None and _near(status.at, back.postures[0]):
                back.free, back.to_a_dead_end = True, self._out_of_dead_end
                return back
        if self._free_backs and _near(status.at, self._free_backs[-1].postures[0]):
            return self._free_backs[-1]
        return None

    def _jaw_out_of_free(self, status):
        """Out of free control (RB, or a typed command) its guard no longer checks the jaw: the jaw stays where
        the guard left it, or in the hub's range at the hub, until a stored motion gives it a range. Free
        control hands over, keeping its way back along the jog (_leave_free)."""
        self._leave_free()
        if self._jaw_sent is not None:
            self.jaw = self._jaw_sent
        at_hub = self.current.hub_jaw if _near(status.at, self.hub) else None
        self.rest_jaw = at_hub if at_hub is not None else (self.jaw, self.jaw)
        self.jaw = clamp_jaw(self.jaw, self.rest_jaw)

    def _stopped_jaw(self, motion):
        """The jaw's range where a motion stopped: its own range, or where its jaw path had brought the jaw."""
        if motion.jaw_path is not None:
            return (self.jaw, self.jaw)
        return motion.jaw if motion.jaw is not None else self.rest_jaw

    def _on_stopped(self, status):
        """(motion, i): the stored motion that stopped part way, if the robot stands on it, on its segment i."""
        if self.stopped is None or status.at is None:
            return None
        at = status.at
        if self._trip is not None and np.array_equal(self.hold, self._trip[0]) and _near(at, self.hold):
            at = self._trip[1]                   # held where it read, sagging under the path: on the path by its goals
        i = _on_path(at, self.stopped.postures, self.jaw, self.stopped.jaw_path)
        return None if i is None else (self.stopped, i)

    def _along(self, motion, i, onward, status, out, after=None):
        """On along a stored motion that stopped part way, or back to where it began: its own checked samples
        from where the robot stands, the jaw kept to the range, or the path, it was checked with. Back from
        after the pickup's grasp is its way back: the jaw held on the cube, as the search checked it."""
        if not onward and _jaw_held(motion, i):
            back = motion.way_back()             # the cube held and lifted: the rest of its checked way back, which
            return self._along(back, len(motion.postures) - 2 - i, True, status, out, after)
        last = self._along_last                  # built once while it waits for the jaw, not every cycle
        if last is not None and last[0] is motion and last[1:3] == (i, onward) and _near(status.at, last[3].postures[0]):
            return self._start(last[3], status, out, after)
        rows = motion.postures[i + 1:] if onward else motion.postures[i::-1]
        name = f"{motion.name or 'the motion'}, {'on' if onward else 'back'} from where it stopped"
        if motion.jaw_path is not None:
            jaw = motion.jaw_path[i + 1:] if onward else motion.jaw_path[i::-1]
            path = Motion(np.vstack([status.at, rows]), speed=motion.speed, name=name, through=motion.through, jaw_path=np.r_[self.jaw, jaw],
                          back_jaw=motion.back_jaw if onward else None)
        else:
            path = Motion(np.vstack([status.at, rows]), speed=motion.speed, name=name, through=motion.through, jaw=motion.jaw,
                          start_jaw=motion.jaw, end_jaw=motion.end_jaw if onward else motion.start_jaw)
        path.resumes = motion
        self._along_last = (motion, i, onward, path)
        return self._start(path, status, out, after)

    def _set_down(self, status, out):
        """The robot set down while a move between the stances, or a way back that takes the legs along, runs or slows: the legs stop where they are."""
        if status.feet_off_ground or not _moves_legs(self.player.motion):
            return False
        self._legs_stay(status)
        out.pose = self.hold
        self._say(out, "a foot touches while the legs move: holding; free both feet on the stand to go on", True)
        return True

    def _legs_stay(self, status):
        self._note_stop()
        self.rest_jaw = self._stopped_jaw(self.player.motion)            # the jaw kept to the range the move was checked with
        self.player.stop()
        self.stopping = False
        self.mode, self.after, self.parking = "arm", None, False
        self.hold = self._here(status)

    @property
    def legs_move(self):
        """The held legs are on their way somewhere, which they are only with both feet in the air."""
        return self.mode == "park" and self.leg_goal is not None or self.mode == "moving" and (_moves_legs(self.player.motion) or self.straightens)

    def _restance(self, to, status, out):
        motion = self.restance.get((self.stance, to))
        on = self._between_hubs(status)
        if on is not None and to in (on[0], self.stance):    # stopped half way: on to that hub, or back to this one
            onward = to == on[0]
            if self._along_the_move(on, onward, status, out, after="restance" if onward else None):
                out.pose = self.player.step()
                return out
            out.pose = self.hold
            return out
        if self.half_way and on is None and not _near(status.at, self.hub):
            back = self._free_way_back(status)
            if back is None:                     # or something held the arm back in the move
                back = self._line_back(status)
            if back is not None:                 # jogged off the move: the jog back first
                if self._start(back, status, out, after=("stance", to)):
                    out.pose = self.player.step()
                    return out
            else:
                self._say(out, NO_WAY_BACK if status.feet_off_ground else LIFT_FIRST, True)
            out.pose = self.hold
            return out
        if to == self.stance and not _near(status.at, self.hub) and _arm_near(status.at, self.hub) and status.feet_off_ground:      # a leg was held at the very end of the move
            if self._back_to_hub(status, out):
                self._say(out, f"the legs go to the {to} stance")
                out.pose = self.player.step()
                return out
        elif to == self.stance:
            self._say(out, f"already in the {to} stance")
        elif motion is None:
            self._say(out, f"no checked path from the {self.stance} hub to the {to} hub", True)
        elif not _near(status.at, self.hub):
            self._say(out, "go back to the hub first", True)
        elif not status.feet_off_ground:
            self._say(out, LIFT_FIRST, True)
        elif self._start(motion, status, out, after="restance"):
            out.pose = self.player.step()
            return out
        out.pose = self.hold
        return out

    def _to_park(self, status, out, kinds=()):
        if self.mode == "walk":
            self._no_more_steps(status, out)
            self.paused, self._arm_asked = True, False
            out.walk, out.paused, out.arm = STILL, self._policy_off(status), self.hub[ARM].copy()
            out.jaw = self.jaw = self.jaw_open    # open while walking (decision 3)
            if status.present is None and (status.standing_still or self.held):     # legs held at anything but their reading would jump
                if self._last_refusal != "park waits" or set(kinds) - {"walk"}:                    # and with a leg's servo silent it never reads as still
                    self._last_refusal = "park waits"
                    self._say(out, "a servo does not answer: the park waits for it, the legs held")
            elif status.standing_still and (not status.reading or self._held_s >= READ_S):       # a twist of the soles is read first, and goes out before the arm moves
                out.walk, out.arm = None, None
                self.hold = np.r_[self._here(status)[LEGS], self.hub[ARM]]    # the arm's target stays: in Walk it sags below it
                self.mode, self._rise, self._rise_told = "arm", RISE_CYCLES, False
                motion = self._park_motion(self.hold)
                out.jaw = self.jaw = clamp_jaw(self.jaw_closed, motion.jaw if motion is not None else None)
                out.pose = self.hold
                self._say(out, "standing still: legs held, closing the jaw to park")
            return out
        if self.mode == "park":
            self.parking = False
            out.pose = self.hold
            return out
        if self.mode == "moving" and (status.critical or self._homeward):
            if self.after == "walk" or self.after == ("then", "walk"):
                self.after = None if self.after == "walk" else ("then", None)      # to its pad and not into Walk
            if self.player.paused:               # by a lost link, and a hand may be there: nothing but a press moves it
                self._homeward = True
                if status.critical:
                    self._say(out, "battery critical, hands away from the arm: press A, and it goes to its pad", True)
            elif self.outward:
                return self._turn_back(status, out)
        if self.mode == "moving":
            out.jaw = self.jaw = clamp_jaw(self.jaw, self._jaw_range())
            return self._moving(status, out)
        if self._free_braking():                 # a jog ends as when the stick is let go, not within one cycle
            return self._free({}, status, out)
        if self.rest_jaw is None:                # out of free control: from where its guard let the jaw go, not from where it was asked to
            self._jaw_out_of_free(status)
        stopped = self._on_stopped(status)
        if stopped is not None and stopped[0] is self.park_path:     # a park stopped part way: on to the pad
            out.jaw = self.jaw = clamp_jaw(self.jaw, stopped[0].jaw)
            started = self._along(stopped[0], stopped[1], True, status, out, after="park")
        elif stopped is not None and getattr(stopped[0], "unparks", None) is not None:   # an unpark: back to the pad
            self.park_path = stopped[0].unparks
            out.jaw = self.jaw = clamp_jaw(self.jaw, stopped[0].jaw)
            started = self._along(stopped[0], stopped[1], False, status, out, after="park")
        elif self._between_hubs(status) is None and stopped is None and \
                (_near(status.at, self.hub) or _arm_near(status.at, self.hub)):
            motion = self._park_motion(status.at)
            if motion is not None and not _near(status.at, self.hub) and callable(self._way_to_hub(status)):
                started = self._back_to_hub(status, out, after="park_from_hub")      # by the hub, and at once: from the policy's lean the arm's way to the pad can tip it over, and so can three seconds more of standing in it
                if started:                      # the arm comes up meanwhile
                    self._rise = max(0, self._rise - round(self.player.motion.duration / LOOP_S))
            elif motion is not None:
                out.jaw = self.jaw = clamp_jaw(clamp_jaw(self.jaw_closed, motion.start_jaw), motion.jaw)
                shut, rising = self._jaw_there(motion, status, out), self._rise > 0 and _near(status.at, self.hub)
                self._rise = max(0, self._rise - 1)          # just out of Walk: the sag's correction brings the arm up to the hub before the park moves it
                if not shut or rising:
                    out.pose = self.hold
                    if not shut and not self._hand_s:
                        self._say(out, "parking: waiting for the jaw to close (press B first, then empty the gripper)")
                    elif shut and not self._rise_told and self._rise > 25:
                        self._rise_told = True
                        self._say(out, "parking: the arm comes up first, up to three seconds")
                    return out
                started = self._start_park(status, out)
            elif self.library.get("hub_to_park") is None or _near(self.hold, self.hub):
                started = self._start_park(status, out)              # says that there is none
            else:                               # on these legs the parked arm would tip the robot over: to the hub's first
                started = self._back_to_hub(status, out, after="park_from_hub")
        elif self._rise > 0 and stopped is None and np.allclose(self.hold[ARM], self.hub[ARM]):
            self._rise -= 1                      # just out of Walk: the sag's correction brings the arm up to the hub
            out.jaw, out.pose = self.jaw, self.hold
            return out
        else:
            out.jaw = self.jaw = clamp_jaw(self.jaw, self._jaw_range())
            started = self._back_to_hub(status, out, after="park_from_hub")
        if started:
            out.pose = self.player.step()
        elif self.pending is None:
            self.parking = False
            out.pose = self.hold
        else:
            out.pose = self.hold
        return out
