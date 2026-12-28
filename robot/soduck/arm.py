"""Free arm control, the guard's view of the legs, and where the feet are (BUILD_PLAN section 5, decision 2).

FreeControl turns the sticks into small steps of the gripper. Each step goes through the
guard's jog solver (guard.Jogger): damped least squares, joint limits held, the wrist-roll
band refused, and the new posture checked against the body, the legs, the floor, the arm
itself, the support margin and the shoulder load, with the motion of the step included. A
refused step is not taken. The jaw moves through the same check.

Speeds: the gripper moves at up to TOOL_SPEED and turns at up to TURN_SPEED at full stick
(30 % with LB held). No joint moves faster than JOINT_SPEED, and no joint's
speed changes by more than 60 deg/s^2: robot/README.md gives the reasons. So the
arm does not stop dead when the stick is let go or a step is refused: it brakes, and a step is
taken only if the arm could still brake to a stop on postures the guard accepts. While it
brakes, `moving` is True and the caller keeps stepping with the stick at zero.

Every accepted step is kept (a point every TRAIL_STEP), so the way back is the jog's own path
in reverse, with the jaw retracing its own angles: every posture on the way back is one the
guard accepted. The trail restarts when the arm comes back to where the jog began.

The guard's frame is the trunk's, and the bindings move the gripper in it (section 9).
"""

import copy
import json
import math
from pathlib import Path

import numpy as np

from . import guard
from .config import LOOP_S
from .motions import MAX_ACCEL, Motion

DATA = Path(__file__).resolve().parent / "data"
GUARD_DATA = DATA / "guard_data.json"
CLEARANCE = 0.005                   # m: the guard's clearance, as the stored postures' self-clearance
TOOL_SPEED = 0.05                   # m/s at full stick
TURN_SPEED = math.radians(30.0)     # rad/s at full stick
# On legs that give way (spikes/walking/reach.py) reaches with less than 10 mm of support tip the robot over at any speed, and
# faster ones with more, so a jog turns no joint faster than the slow reaches. And it keeps more than the guard's own 5 mm, which is
# for rigid legs. With 16 on every side 8 of 1,080 random jogs at the walking stance tipped the robot over, all of them over its toes and
# from up to 26 mm inside the front edge. From 34 on the trunk leaned at most 3.2 degrees after the arm, and to the sides and the back at
# most 2.5 from 16 on (spikes/walking/free.py). The study's hub has 16.9 to the back. Where the legs lean the trunk by 14 degrees or
# more, 16 did not keep the robot up either, so a jog starts only near a level trunk.
MARGIN = 0.016                      # m, on its feet, to the sides and to the back
FRONT = 0.034                       # m, on its feet, to the front edge of the soles
ON_STAND = 0.0, 0.0                 # to the front and to the others on stage 2's stand, which carries the robot: the guard's own rule is left
LEAN_DEG = 10.0                     # how far the legs may lean the trunk where a jog starts
JOINT_SPEED = math.radians(12.0)    # rad/s
JAW_SPEED = 1.0                     # rad/s, as gamepad's jaw rate at full pull (0.02 rad a cycle)
TRAIL_STEP = math.radians(0.25)     # a trail point whenever a joint or the jaw has moved this far
KEPT = 12                           # postures of the legs whose soles are kept
TRAIL_MAX = 3000                    # when so many new points have come, every other one of them goes, once: the arm's joints stay closer than a degree
TRAIL_FULL = 6000                   # points: the way back along them takes some ten minutes, and the Pi most of a second to work out
TOO_LONG = "steered for so long that the way back takes ten minutes: back to the hub first (RB, then A)"


def load_arm(path=GUARD_DATA):
    with open(path, encoding="utf-8") as stream:
        return guard.Arm(json.load(stream))


class FreeControl:
    def __init__(self, arm=None, clearance=CLEARANCE, dt=LOOP_S, margins=(FRONT, MARGIN)):
        """margins: the support a jog keeps to the front edge of the soles and to the others, never less than the guard's own."""
        self.arm = copy.copy(arm if arm is not None else load_arm())       # with a stance and edges of its own; the tables are shared
        self.margins = tuple(max(self.arm.margin_min, m) for m in margins)
        self.keeps = self.margins                # to the front edge and to the others, since the last take_over
        self.clearance, self.dt = clearance, dt
        self.kept = None                         # the support kept at a dead end, until a checked motion leads away from it
        self.stuck = False                       # the jog began at a dead end
        self.looked_at = None                    # where the arm was as the whole margin was last looked for
        self.jogger = None
        self.legs = None
        self._begin()

    @property
    def jaw(self):
        return None if self.jogger is None else self.jogger.jaw

    @property
    def moving(self):
        """Still braking after the stick was let go: keep calling step() with the stick at zero."""
        return self.jogger is not None and self.jogger.moving

    def take_over(self, present, jaw, stuck=False):
        """Start jogging from `present` (sixteen joints; the legs are held there) with the jaw at `jaw`. stuck: no checked way leads
        back from there, so the jog is the way out. Where the arm has less support than a jog keeps, it then keeps what there is, but
        for half a millimetre to start with: with the whole margin no step would pass, with the guard's own the place could get worse.
        Started again from there it keeps the same, or the half millimetres would add up."""
        own = self.arm.margin_min
        present = np.asarray(present, float)
        self.legs = present[:10].copy()
        self.arm.set_stance(self.legs)
        jaw = float(np.clip(jaw, self.arm.jaw_low, self.arm.jaw_high))
        front, inside = self._edges(present[10:], jaw)
        self.keeps = self.margins
        if stuck:
            there = float(inside[front].min()), float(inside[~front].min())
            self.keeps = tuple(max(min(max(own, t - 0.0005), whole), min(before, max(own, t)))
                               for t, whole, before in zip(there, self.margins, self.kept or (own, own)))
        self._set_margins(self.keeps, front)
        self.kept, self.stuck = self.keeps if stuck else None, stuck
        self.jogger = guard.Jogger(self.arm, present[10:], jaw, max_step=JOINT_SPEED * self.dt,
                                   max_change=MAX_ACCEL * self.dt ** 2, clearance=self.clearance,
                                   jaw_step=JAW_SPEED * self.dt)
        self._begin((present.copy(), jaw))

    def _set_margins(self, margins, front):
        """The guard holds one margin to every edge: what a jog keeps beyond it moves the edge in. From the edges as set_stance has them."""
        self.keeps, self.kept = margins, None
        self.arm.support_d = self.arm.support_d + np.where(front, *margins) - self.arm.margin_min

    def _edges(self, q, jaw):
        """(which edges of the support look to the front, how far the centre of mass is inside each, m). As guard.balance."""
        g = self.arm
        Rs, ps = g.fk(q, jaw)
        com = (g.static_moment + g.m @ (np.einsum("nij,nj->ni", Rs[:7], g.c) + ps[:7])) / g.total_m
        ahead = g.basis @ [1.0, 0.0, 0.0]
        return g.support_n @ ahead > 0.5 * np.linalg.norm(ahead), -(g.support_n @ (g.basis @ com) + g.support_d)

    def leans(self, posture):
        """Whether the legs lean the trunk too far to start from `posture` (sixteen joints, or the ten legs)."""
        from .settle import up_in_trunk
        up = up_in_trunk(self.arm, np.asarray(posture, float)[:10])
        return not up[2] >= math.cos(math.radians(LEAN_DEG))

    def posture(self):
        return np.r_[self.legs, self.jogger.q]

    def check_here(self):
        """The guard's verdict on the posture jogging starts from: (ok, reasons)."""
        Rs, ps = self.arm.fk(self.jogger.q, self.jogger.jaw)
        return self.arm.check(self.jogger.q, self.jogger.jaw, Rs, ps, self.clearance)

    def step(self, value, jaw):
        """value: {"move": (forward, left, up), "turn": (roll, tilt, yaw)}, each -1..1, in the trunk's frame.
        Returns (sixteen-joint posture, jaw, refusal text or None)."""
        move = np.asarray(value["move"], float) * TOOL_SPEED * self.dt
        turn = np.asarray(value["turn"], float) * TURN_SPEED * self.dt
        if not move.any() and not turn.any():
            self.jogger.settle()                # stick let go: brake to a stop where the arm is
        full = (move.any() or turn.any()) and len(self.trail) >= TRAIL_FULL
        if full and self.stuck:                 # out of a dead end nobody goes back the same way
            self._begin((self.posture(), self.jogger.jaw))
        elif full:
            move, turn = np.zeros(3), np.zeros(3)
            self.jogger.settle()
        ok, reasons, dq = self.jogger.step(move, turn, jaw=jaw)
        here = self.posture()
        if np.abs(dq).max() > 0 or abs(self.jogger.jaw - self.trail[-1][1]) > 0:
            self._keep(here, self.jogger.jaw)
        return here, self.jogger.jaw, TOO_LONG if full and not self.stuck else None if ok else "refused: " + ", ".join(reasons)

    def _begin(self, *first):
        self.trail = list(first)                 # (sixteen-joint posture, jaw), from where the jog began
        self.thinned = 0                         # up to which point every other one has gone
        self._back = None                        # see way_back

    def _keep(self, here, jaw):
        start, start_jaw = self.trail[0]
        last, last_jaw = self.trail[-1]
        if max(np.abs(here - start).max(), abs(jaw - start_jaw)) < TRAIL_STEP / 2 and len(self.trail) > 1:
            self._begin(self.trail[0])         # back where the jog began: nothing to retrace
            return
        if max(np.abs(here - last).max(), abs(jaw - last_jaw)) >= TRAIL_STEP:
            self.trail.append((here.copy(), jaw))
            if len(self.trail) - self.thinned > TRAIL_MAX:
                # Never the same stretch twice: after some minutes the way back would go straight from one far posture to the next, and
                # nothing has checked what is between them.
                new = self.trail[self.thinned:]
                self.trail = self.trail[:self.thinned] + new[:-1][::2] + new[-1:]
                self.thinned = len(self.trail) - 1

    def line(self, here, there, jaw, most=math.radians(18), step=math.radians(0.5), legs_most=math.radians(3), lifted=False):
        """The straight way of the arm from `here` to `there` (sixteen joints) where the guard passes all of it, with the legs as at `here` and as at
        `there`; else None. The legs change by their sag, or, with the robot lifted, by what something had held them back. lifted: no sole
        carries it, so nothing can tip over."""
        here, there = np.asarray(here, float), np.asarray(there, float)
        if jaw is None or not np.all(np.abs(there - here) <= most) or np.abs(there[:10] - here[:10]).max() > legs_most:
            return None
        ends = [copy.copy(self.arm) for _ in range(1 if np.array_equal(here[:10], there[:10]) else 2)]
        for arm, posture in zip(ends, (there, here)):
            arm.set_stance(posture[:10])
        n = max(1, math.ceil(np.abs(there - here).max() / step))
        dq = np.r_[(there[10:] - here[10:]) / n, 0.0]
        for k in range(n + 1):
            q = here[10:] + (there[10:] - here[10:]) * k / n
            if any(set(arm.check(q, jaw, *arm.fk(q, jaw), self.clearance, dq=dq if k else None)[1]) - ({"support margin"} if lifted else set()) for arm in ends):
                return None
        return Motion(np.linspace(here, there, n + 1), speed=JOINT_SPEED, name="back onto the path", through=True, jaw_path=np.full(n + 1, float(jaw)))

    def leave_trail(self, home):
        """At the hub, where the jog did not begin (home: whether a posture is there): the way back leads to here from now on."""
        if self.jogger is not None and not home(self.trail[0][0]):
            self._begin((self.posture(), self.jogger.jaw))
        if self.kept is not None and self.jogger is not None and not self.jogger.moving and self.jogger.q.tobytes() != self.looked_at and home(self.posture()):
            self.looked_at = self.jogger.q.tobytes()
            # Begun at a dead end with less support: the whole margin again, as far as the arm has it here. The hub itself has it, and a
            # place beside it that counts as the hub may not: there no step would pass. Nor while the arm moves: it would stop dead.
            self.arm.set_stance(self.legs)
            front, inside = self._edges(self.jogger.q, self.jogger.jaw)
            there = float(inside[front].min()), float(inside[~front].min())
            wider = tuple(max(kept, min(whole, t - 0.0005)) for kept, whole, t in zip(self.kept, self.margins, there))
            whole = wider == self.margins
            self._set_margins(wider, front)
            self.kept = None if whole else wider

    def way_back(self):
        """The motion from here back to where the jog began, along the trail, or None if there is nothing to retrace."""
        if self.jogger is None:
            return None
        here = self.posture()
        made_for = len(self.trail), here.tobytes(), self.jogger.jaw
        if self._back is None or self._back[0] is not self.trail or self._back[1] != made_for:      # built once: while the start waits, every cycle asks
            points = [(here, self.jogger.jaw)] + self.trail[::-1]
            poses = np.array([p for p, _ in points])
            jaws = np.array([j for _, j in points])
            still = max(np.abs(poses - poses[0]).max(), np.abs(jaws - jaws[0]).max()) < 1e-9
            self._back = self.trail, made_for, None if still else Motion(poses, speed=JOINT_SPEED, name="back along the jog", through=True, jaw_path=jaws)
        return self._back[2]


# ------------------------------------------------------------------ where the feet are
def _soles(arm, legs):
    """((left, right), the right one as the left one has it). They are kept for the next that asks for the same angles, and so are not
    to be written to: every cycle asks several times, and mostly for the same few."""
    if "kept_soles" not in vars(arm):                    # shared by the copies made of it: the legs' lengths are no copy's own
        arm.kept_soles, arm.leg_T = {}, np.tile(np.eye(4), (10, 1, 1))
        arm.leg_T[:, :3, :3], arm.leg_T[:, :3, 3] = arm.leg_R, arm.leg_p
    legs = np.asarray(legs, float)
    key, kept = legs[:10].tobytes(), arm.kept_soles
    if key not in kept:
        if len(kept) >= KEPT:
            del kept[next(iter(kept))]                   # the oldest
        c, s = np.cos(legs[:10])[:, None], np.sin(legs[:10])[:, None]
        joints = arm.leg_T.copy()
        joints[:, :, 0], joints[:, :, 1] = arm.leg_T[:, :, 0] * c + arm.leg_T[:, :, 1] * s, arm.leg_T[:, :, 1] * c - arm.leg_T[:, :, 0] * s
        both = joints.reshape(2, 5, 4, 4)                # both legs at a time
        soles = both[:, 0] @ both[:, 1] @ both[:, 2] @ both[:, 3] @ both[:, 4] @ np.array(arm.site)
        soles.setflags(write=False)
        left = soles[0, :3, :3].T
        apart = np.c_[left @ soles[1, :3, :3], left @ (soles[1, :3, 3] - soles[0, :3, 3])]
        apart.setflags(write=False)
        kept[key] = (soles[0], soles[1]), apart
    return kept[key]


def sole_frames(arm, legs):
    """The two sole frames (4x4) in the trunk's frame for ten leg angles (left five, then right five)."""
    return _soles(arm, legs)[0]


def right_from_left(arm, legs):
    """The right sole's frame (3x4) as the left one has it."""
    return _soles(arm, legs)[1]


class LegGyro:
    """How fast the trunk turns, worked out from the legs: for the policy, once the IMU is dead (controller.py).

    A foot on the floor does not turn, so the trunk's turn from one cycle to the next is what the joints between them did. A foot
    counts that was on the floor in both cycles, by its switch, and with both the mean of the two is taken. With no switch closed
    the lower foot counts. In the cycle in which the feet change over nothing is said. It is a rough gyro: a foot that slips or
    rocks on its edge reads as the trunk's turn, or hides it."""

    LIMIT = 3.0                          # rad/s: more than the trunk turns in a walk; a jump beyond it is the foot's
    SHARE = 0.3                          # of it is told: the joints' noise is as large as the turn itself. In the simulation 0.2 to 0.4 do about
                                         # as well, and half of it or all of it makes the policy fall on the noise (spikes/walking)

    def __init__(self, arm):
        self.arm = arm
        self.reset()

    def reset(self):
        self.trunks, self.down = None, (False, False)

    def rate(self, legs, feet, dt):
        """(3,) rad/s in the trunk's frame. legs: ten angles as read, or None; feet: the two switches, or None."""
        if legs is None:
            self.reset()
            return np.zeros(3)
        soles = sole_frames(self.arm, legs)
        trunks = [S[:3, :3].T for S in soles]            # the trunk as each foot has it
        if feet is None or not any(feet):
            lower = int(soles[1][:3, 3] @ trunks[1][2] < soles[0][:3, 3] @ trunks[0][2])
            feet = (lower == 0, lower == 1)
        rates = []
        for k in range(2):
            if self.trunks is not None and feet[k] and self.down[k]:
                turn = self.trunks[k].T @ trunks[k]
                rates.append(np.array([turn[2, 1] - turn[1, 2], turn[0, 2] - turn[2, 0], turn[1, 0] - turn[0, 1]]) / (2 * dt))
        self.trunks, self.down = trunks, (bool(feet[0]), bool(feet[1]))
        return self.SHARE * np.clip(np.mean(rates, axis=0), -self.LIMIT, self.LIMIT) if rates else np.zeros(3)


def soles_off(arm, legs, up):
    """How far each sole reads nose up from level, deg: (left, right), for ten leg angles read while the robot stands on both
    feet, and what the accelerometer read then. Soles that stand flat on a level floor read 0 both. A sole that does not has a leg
    whose zeros are off in pitch (the ankle's, the knee's or the hip's: the sum shows, not which), or the floor slopes, or the IMU
    sits askew: the last two show in both soles alike. Toes that turn in or out would make a floor that slopes sideways look like
    soles that stand apart, so what gravity has sideways to both soles is taken out first: the smaller of the two, for a hip's zero that is
    off sideways shows in one sole alone."""
    turns, up = [S[:3, :3] for S in sole_frames(arm, legs)], np.asarray(up, float)
    each = [up @ turn[:, 1] for turn in turns]
    if each[0] * each[1] > 0:
        sideways = turns[0][:, 1] + turns[1][:, 1]
        up = up - min(each, key=abs) * sideways / np.linalg.norm(sideways)
    return tuple(math.degrees(math.atan2(*(turn.T @ up)[[0, 2]])) for turn in turns)


def floor_off(arm, legs, up):
    """How far the floor falls away, deg: (ahead, to the left), from the same readings. Both soles lie on it, so this is their mean:
    a leg's zero that is off counts half, and an IMU that sits askew counts whole."""
    ahead, left = np.mean([S[:3, :3].T @ np.asarray(up, float) for S in sole_frames(arm, legs)], axis=0)[[0, 1]] / np.linalg.norm(up)
    return -math.degrees(math.asin(ahead)), -math.degrees(math.asin(left))


def feet_offset(arm, legs, reference_legs):
    """How far the right sole sits from where it does at reference_legs, both seen from the left sole:
    (distance in mm, turn in degrees). The left sole is where the robot stands, so this is how far
    the feet are from a set's anchors."""
    now, ref = right_from_left(arm, legs), right_from_left(arm, reference_legs)
    mm = 1000 * float(np.linalg.norm(now[:3, 3] - ref[:3, 3]))
    turn = now[:3, :3] @ ref[:3, :3].T
    deg = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(turn) - 1) / 2))))
    return mm, deg


def stance_of(arm, legs, hubs, tolerance, stands=None):
    """The name of the hub whose feet the legs match within tolerance (mm, deg), nearest first; or None.
    tolerance: one (mm, deg) for every hub, or a dict of them by hub. stands: name -> (legs, (mm, deg)),
    a second place to read that stance at: where the walking policy stops (library.stands)."""
    best = None
    places = [(name, legs_there, tolerance[name] if isinstance(tolerance, dict) else tolerance) for name, legs_there in hubs.items()]
    places += [(name, there, limit) for name, (there, limit) in (stands or {}).items()]
    for name, there, limit in places:
        mm, deg = feet_offset(arm, legs, there)
        if mm <= limit[0] and deg <= limit[1] and (best is None or mm < best[1]):
            best = (name, mm)
    return None if best is None else best[0]
