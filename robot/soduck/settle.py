"""The arm and the held legs where their targets say they are: the sag taken out, and the pickup solved again for what the joints read
(BUILD_PLAN section 5; spikes/accuracy).

A servo on P alone rests away from its goal: gravity's torque over the gain, up to 8 degrees at the shoulder pitch in a
stored posture. Two things follow. The arm does not follow the path that was checked, and once it sags by more than the
2 degrees that a motion may start from, it cannot go back. So the goals sent are not the targets:

    goal = target + feed-forward + trim

- Feed-forward: the model's gravity torque at the target over the servo's stiffness (gain, voltage), at every cycle.
- Trim: what the feed-forward leaves. With the target still, each joint's goal is moved until its reading is on the
  target. It is kept while the arm moves, bounded per joint, and dropped when a watch stops the arm. A joint that is still
  off its target at the bound is held by something: that is a stop.

Neither is used in Walk, whose policy was trained with the plain servo. On the pad the trim has three seconds to take the arm to within a
degree of its place: the gears' friction can leave it three degrees above, from where no motion starts. A joint that is further off
after that is held by something, and is let go of again: what lies under the arm is not pressed. The arm leaves the pad with the trim
that it came with.

The held legs give way too, by a few degrees, and there it is worse than a miss: the trunk leans towards the arm, which
loads the legs more. In the walking simulation the robot tipped over in nearly every far reach (spikes/walking, reach.py). So
their goals are trimmed to the readings as well, at every cycle and slowly (Legs): fully along the four ways in which ten joints
can move with both soles planted. The rest of the error is one leg against the other: a zero that is a degree off, a sole not
quite flat. There the trim is held back, or it lifts a sole's edge until the robot tips (every reach did, in simulation, with
the ankles' zeros a degree off in opposite directions). There is no feed-forward: how the feet share the load is not known. The
policy walks without all this.

Zeros that are a little off stand the trunk a little otherwise than the readings say, and no trim on readings sees it. On such robots a far
reach tipped over backward, slowly: seconds before, the trunk leaned one degree and then two further than the posture has it. The IMU sees
that. So the legs lean against it (Upright): by no more than three degrees, with both soles planted, and against how it stood at the hub, for the
IMU's own error is the same there.

The pickup needs more: a trunk that still sits lower or tilted carries the gripper with it. At each rest
of the pickup from the hover over the cube on, once the arm and the legs are still, the arm is solved again so that the
gripper stands where it was stored, seen from the soles as the legs now read. The whole rest of the path, moved by that
correction, passes the guard before the arm takes it. What no reading shows stays: the feet's placement, the gears' play
and the zeros' own error.
"""

import copy
import math

import numpy as np

from . import config, guard
from .motions import MAX_SPEED
from .watches import turned

KT, R_OHM = 1.2753202369175398, 2.753421214375944      # Rhoban BAM m6, the 7.4 V STS3215 (tools/saturation.py)
DUTY_PER_RAD_P = 0.166 * 1.1616979929275297            # duty per radian of error per unit of the servo's P
STILL_S = 0.2                                          # the target unchanged this long: the arm may be trimmed
TRIM_GAIN = 0.1                                        # share of the error taken into the trim each cycle
TRIM_RATE = math.radians(10.0)                         # rad/s
DEAD = 1.5 * 2 * math.pi / 4096                        # rad: the reading is on its target
SLEW = math.radians(20.0)                              # rad/s: how fast the whole bias may change
ON_TARGET = 4.5 * 2 * math.pi / 4096                   # rad: four steps, settled
PAD_DEAD, PAD_PUSH = math.radians(1.0), math.radians(4.0)      # rad: on the pad, near enough; and the most that the trim may change there,
PAD_S = 3.0                                            # s: for so long
WAITS_S = 20.0                                         # (call) s: for so long at most. What held it may be gone, and its gears' friction keep it off
HELD_BACK = math.radians(1.2)                          # rad off target with the trim at its bound: something holds it, and is pushed as hard as the servo can


def stiffness(volts, p=None):
    """N m per radian that a servo gives for its position error."""
    return volts * KT / R_OHM * DUTY_PER_RAD_P * (config.ARM_GAINS["P_Coefficient"] if p is None else p)


def gravity(arm, q, jaw=0.0, payload=0.0):
    """Gravity's torque about each arm joint (N m, signed as the joint's angle) at the six angles q."""
    Rs, ps = arm.fk(q, jaw)
    moments = arm.m[:, None] * (np.einsum("nij,nj->ni", Rs[:7], arm.c) + ps[:7])
    moments[6] += payload * ps[7]
    masses = arm.m.copy()
    masses[6] += payload
    # From each joint outward: the first moment about the joint, and its cross product with gravity along the joint's axis. Written out,
    # because this runs in every cycle on a slow computer: seventeen calls of np.cross took a third of the whole cycle.
    about = np.cumsum(moments[::-1], axis=0)[::-1][:6] - np.cumsum(masses[::-1])[::-1][:6, None] * ps[:6]
    x, y, z = (-guard.G * arm.up).tolist()
    return ((about @ np.array(((0.0, -z, y), (z, 0.0, -x), (-y, x, 0.0)))) * Rs[:6, :, 2]).sum(axis=1)


LEG_GAIN = 0.03                                        # share of the legs' error taken into their trim each cycle. With every fault at once (spikes/walking) 0.05
#                                                        let one settle in eight swing into a fall, and 0.018 follows a reach too slowly
LEG_GAIN_UP = 0.01                                     # the same while it straightens up after a walk: the policy stands with a knee at its end, which stays there
#                                                        as its goal goes on. A full trim ran ahead of it and swung the trunk back, over on two of 50 runs
LEG_RATE = math.radians(20.0)                          # rad/s
STIFFER = 4.0                                          # against each other the legs become 1 + this times as stiff, not rigid
PLANTED_RAD = math.radians(2.0)
SMALL = 1e-4                                           # rad: a leg joint's step to see what it does to the trunk
LEG_BOUND = math.radians(8.0)                          # rad (call): the trim reaches 6.6 degrees in simulation


class Legs:
    """The ten held legs' goals: each target, and a trim that brings the readings onto them, fully where planted soles let the joints move."""

    def __init__(self, arm, dt=config.LOOP_S):
        self.arm, self.dt, self.trim = arm, dt, np.zeros(10)
        self.free, self.at = None, None

    def planted(self, legs):
        """The matrix that keeps of ten small joint moves what leaves the soles where they are to each other. Renewed for
        legs more than 2 degrees from the last ones: it changes slowly with the posture."""
        if self.at is None or np.abs(legs - self.at).max() > PLANTED_RAD:
            axes, points = [], []
            for side in range(2):
                R, p = np.eye(3), np.zeros(3)
                for i in range(5 * side, 5 * side + 5):
                    p, R = p + R @ self.arm.leg_p[i], R @ self.arm.leg_R[i] @ guard._rz(legs[i])
                    axes.append(R[:, 2])
                    points.append(p)
            sign = np.repeat([-1.0, 1.0], 5)[:, None]
            z, foot = sign * np.array(axes), p                       # the right sole as the left one sees it
            J = np.vstack([np.cross(z, foot - np.array(points)).T / 0.1, z.T])
            self.free, self.at = np.eye(10) - np.linalg.pinv(J) @ J, np.array(legs, float)
        return self.free

    def take_over(self, goals, present):
        """The legs were somebody else's until now, with these goals in force: nothing jumps."""
        self.trim = np.zeros(10) if goals is None or present is None else \
            np.clip(np.asarray(goals) - present, -LEG_BOUND, LEG_BOUND)

    def goals(self, target, present, trim=True, straightens=False):
        """trim: False while the legs are still soft. straightens: True on the way from where a walk ended to the hub."""
        if trim and present is not None:
            free = self.planted(np.asarray(target, float))
            leak = (self.trim - free @ self.trim) / STIFFER
            step = np.clip((LEG_GAIN_UP if straightens else LEG_GAIN) * (np.asarray(target) - present - leak), -LEG_RATE * self.dt, LEG_RATE * self.dt)
            self.trim = np.clip(self.trim + step, -LEG_BOUND, LEG_BOUND)
        return np.asarray(target) + self.trim


def up_in_trunk(arm, legs):
    """The world's up in the trunk's frame with the left sole flat on the floor, for the ten leg angles."""
    from .arm import sole_frames
    return arm.anchor_left[2, :3] @ sole_frames(arm, legs)[0][:3, :3].T


UPRIGHT_GAIN = 0.4                                     # 1/s: the share of the trunk's departure that is taken up. Alone it feeds a slow swing: with 1 degree of play in
#                                                        the gears the trunk rocks over it once in 2 s, and 24 of 1,080 reaches tipped where 11 did without
SWING_GAIN, SWING_S = 0.8, 0.2                         # so the quick part of the departure is leant against at once, less what has lasted for so long (s): that takes the
#                                                        swing out, and a steady tilt does not change it. Under 1, so that the servos' lag cannot make it ring
UPRIGHT_BOUND = math.radians(3.0)                      # rad of the trunk, ahead or to a side
BOARD_TURN = math.radians(8.0)                         # the IMU's board may sit turned about the vertical by so much (stage_robot.BOARD_DEG)
HEAVY = 1.0                                            # m/s2: and its accelerometer may read so much too much or too little of gravity
UPRIGHT_REST = math.radians(0.1)                       # rad: back at the hub, with no more than this left, it stands as it stands
UPRIGHT_FADE = math.radians(3.0)                       # rad/s: how fast it is given back once the robot is off its feet or nothing is known
UPRIGHT_SPEED = math.radians(10.0)                     # rad/s: and how fast it changes at most. A swing of 2 degrees, once in 2 s, asks 6
UPRIGHT_JUMP = math.radians(1.5)                       # (call) rad: further from one reading to the next, 75 deg/s, is one bad reading of the gyro and not the trunk
JUMP_BACK, JUMP_S = math.radians(1.0), 2.0             # rad, s: then nothing changes until the departure is back so near to where it was, or for so long
GAP = 10                                               # cycles: a reading after no more than these without one is still held against the last
LEANT_JOINT = math.radians(6.0)                        # (call) rad: no leg joint is moved further for it. Near walking target 28, 3 degrees to a side would ask 12 of a knee


class Upright:
    """What the ten held legs' goals are moved by, so that the trunk leans as the posture has it. `reference` is how it stood at the hub: what
    the IMU read as up, and what the legs' targets have as up."""

    def __init__(self, arm, dt=config.LOOP_S):
        from .policy import LEG_RANGES
        self.arm, self.dt = arm, dt
        self.low, self.high = np.array(LEG_RANGES).T
        self.reference, self.lean, self.off = None, np.zeros(2), np.zeros(10)
        self.at, self.moves, self.heavy = None, None, 0.0
        self.slow, self.swing = None, np.zeros(2)     # the departure without its quick part, and what is leant against that part
        self.gap = 0                                  # cycles without a reading
        self.last, self.jumped, self.jumped_s = None, None, 0.0      # the departure a cycle ago; the one before a bad reading, and since when

    def stands(self, seen, target, pull=guard.G):
        """It stands at the hub on both feet: this is upright, once next to nothing is leant against any more. pull: what the accelerometer reads there, m/s2."""
        if seen is not None and np.abs(self.lean + self.swing).max() < UPRIGHT_REST:
            self.lean, self.slow, self.swing, self.last, self.jumped = np.zeros(2), None, np.zeros(2), None, None
            self.reference, self.heavy = (np.array(seen, float), up_in_trunk(self.arm, target)), min(max(float(pull) - guard.G, -HEAVY), HEAVY)

    def forget(self):
        """The policy walks, or the feet are off the floor: what was seen before holds no more, and the legs come back."""
        if self.reference is not None:                   # what was seen is told against something else from now on
            self.reference, self.slow, self.last, self.jumped = None, None, None, None

    def away(self, seen, told):
        """How far the trunk leans beyond the posture (rad, ahead and to the left), less what the IMU itself could make of it. A board turned about the
        vertical reads a lean ahead as one to a side as well, and an accelerometer that reads too much along its up axis reads every lean as smaller:
        at the hub neither shows, and the further the posture leans the trunk, the more they do."""
        read, before = self.reference
        ahead = (told - before)[:2]
        size = np.linalg.norm(ahead)
        if size < 1e-3:
            return (seen - turned(read, before, told))[:2]
        ahead, turn = ahead / size, 0.0
        for _ in range(2):                               # the turn of the board that explains the most of it
            off = seen - self._read(told, turn)
            turn = min(max(turn + float(ahead[0] * off[1] - ahead[1] * off[0]) / size, -BOARD_TURN), BOARD_TURN)
        told = self._read(told, turn)
        off = (seen - told)[:2]
        along = float(off @ ahead)
        aside = off - along * ahead
        if self.heavy:
            s = self.heavy * seen[2] + math.sqrt(guard.G ** 2 - self.heavy ** 2 * (1.0 - seen[2] ** 2))
            other = float(((s * seen - (0.0, 0.0, self.heavy)) / guard.G - told)[:2] @ ahead)
            along = 0.0 if along * other <= 0 else min(along, other, key=abs)
        return aside + along * ahead

    def _read(self, told, turn):
        """What the IMU should read as up with the trunk so, if its board sits turned by so much and is off as it was at the hub."""
        c, s = math.cos(turn), math.sin(turn)
        read, before = self.reference
        before, told = (np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]]) for v in (before, told))
        return turned(told, before, read)

    def update(self, legs, target, seen):
        """One cycle. legs: the Legs, for the moves that leave the soles planted. seen: the world's up in the trunk by the IMU, or None: it stays as it is."""
        target, was = np.asarray(target, float), self.lean + self.swing
        if self.reference is None:
            if seen is None:                             # off the floor, at the hub, or nothing is seen
                self.lean, self.slow, self.swing = self.lean + self.swing, None, np.zeros(2)
            self.lean = self._faded(self.lean)
        if seen is not None:                             # a swing shows against anything that stays: it needs no upright
            told = up_in_trunk(self.arm, target)
            away = (np.asarray(seen, float) - told)[:2] if self.reference is None else self.away(np.asarray(seen, float), told)
            self.gap = 0
            if self._bad(away):                          # the lean stays; what went with a swing that is no longer seen does not
                self.swing = self._faded(self.swing)
            else:
                self.slow = away if self.slow is None else self.slow + self.dt / (SWING_S + self.dt) * (away - self.slow)
                if self.reference is not None:
                    self.lean = np.clip(self.lean - UPRIGHT_GAIN * self.dt * away, -UPRIGHT_BOUND, UPRIGHT_BOUND)
                self.swing = np.clip(self.lean - SWING_GAIN * (away - self.slow), -UPRIGHT_BOUND, UPRIGHT_BOUND) - self.lean
                step = self.lean + self.swing - was
                self.swing += was + step * min(1.0, UPRIGHT_SPEED * self.dt / max(np.linalg.norm(step), 1e-9)) - (self.lean + self.swing)
                self.swing[np.abs(self.swing) < 1e-9] = 0.0
        else:
            self.gap += 1
            if self.gap > GAP:                           # after a long one nothing tells a jump
                self.last = self.jumped = None
        lean = self.lean + self.swing
        if not lean.any():
            self.off = np.zeros(10)
            return self.off
        free = legs.planted(target)
        if self.at is not legs.at:                       # the matrix was renewed
            self.at, up = legs.at, up_in_trunk(self.arm, legs.at)
            by = np.array([(up_in_trunk(self.arm, legs.at + SMALL * move) - up)[:2] / SMALL for move in free.T]).T
            self.moves = free @ np.linalg.pinv(by, rcond=0.05)
        self.lean = self.lean * self._room(target, self.moves @ self.lean)       # what the joints have no room for is not saved up
        lean = self.lean + self.swing
        self.off = self.moves @ lean
        self.off = self.off * self._room(target, self.off)
        return self.off

    def _faded(self, lean):
        size = np.linalg.norm(lean)
        return lean * max(0.0, 1.0 - UPRIGHT_FADE * self.dt / size) if size > 1e-9 else np.zeros(2)

    def _bad(self, away):
        """Whether this departure comes from a reading that no trunk can have made. One such reading of the gyro is in what is seen for a second or more."""
        if self.jumped is None and self.last is not None and np.abs(away - self.last).max() > UPRIGHT_JUMP:
            self.jumped, self.jumped_s = self.last, 0.0
        self.last = away
        if self.jumped is not None:
            self.jumped_s += self.dt
            if np.abs(away - self.jumped).max() <= JUMP_BACK or self.jumped_s >= JUMP_S:
                self.jumped = None
        return self.jumped is not None

    def _room(self, target, off):
        """The share of these moves that the joints have room for: none further than LEANT_JOINT, and none beyond its end."""
        room = np.maximum(np.where(off > 0, self.high - target, target - self.low), 0.0)
        return min(1.0, float((np.minimum(room, LEANT_JOINT) / np.maximum(np.abs(off), 1e-9)).min()))


class Settle:
    """bounds: rad per arm joint, how far the trim may go."""

    def __init__(self, arm, bounds, dt=config.LOOP_S):
        self.arm = copy.copy(arm)                      # its own legs and floor; the tables are shared
        self.bounds, self.dt = np.asarray(bounds, float), dt
        self.trim, self.bias = np.zeros(6), np.zeros(6)
        self.last, self.still_s, self.on_s = None, 0.0, 0.0
        self.landed, self.landed_s = None, 0.0         # the trim as the arm came onto its pad, and since when
        self.off, self.waits = None, np.full(6, math.inf)          # how far each joint was off its target; and how near it has to come before it is trimmed again (inf: it is)
        self.waited_s = np.zeros(6)                    # for how long it has waited for that
        self.volts = 7.4
        self.stands, self.on_the_stand = None, self.arm.up

    def stand(self, legs):
        """How the trunk stands, and so how gravity pulls at the arm: by the held legs' targets, or, with both feet in the
        air (None), as the stand or a hand holds it, near the study's stance."""
        if legs is None:
            self.stands, self.arm.up = None, self.on_the_stand
        elif self.stands is None or not np.array_equal(legs, self.stands):
            self.stands, self.arm.up = np.array(legs, float), up_in_trunk(self.arm, legs)

    @classmethod
    def predicted(cls, arm, saturation):
        """Bounds from data/saturation.json: the largest error predicted for each joint."""
        return cls(arm, [math.radians(saturation["joints"][j]["error_moving_deg"]) for j in config.ARM])

    def drop(self, held=()):
        """held: the joints that something is in the way of. Their trim grows no more until they have come half of the way, or are sent elsewhere,
        or WAITS_S are over: it would push on in one wave after another."""
        self.trim[:] = 0.0
        if self.off is not None:
            for k in held:
                self.waits[k], self.waited_s[k] = max(DEAD, abs(self.off[k]) / 2), 0.0

    def reset(self):
        """Torque goes on: the first goals carry the whole feed-forward, so that the arm does not drop into its sag."""
        self.trim, self.bias = np.zeros(6), np.zeros(6)
        self.last, self.still_s, self.on_s = None, 0.0, 0.0
        self.landed = None
        self.off, self.waits = None, np.full(6, math.inf)

    def goals(self, target, present, jaw=0.0, volts=None, on=True, trim=True, pad=False):
        """The six goals for the six targets. present: the six readings, or None. on: False in Walk.
        trim: False after a fall, when the arm's torque is lowered. pad: the arm lies on its pad."""
        target = np.asarray(target, float)
        first = self.last is None
        if volts:
            self.volts += (1.0 if first else 0.02) * (volts - self.volts)
        moved = first or np.abs(target - self.last).max() > 1e-9
        self.last = target.copy()
        self.still_s = 0.0 if moved else self.still_s + self.dt
        self.off = error = None if present is None else target - np.asarray(present, float)
        self.waited_s += self.dt
        self.waits[moved | (self.waited_s > WAITS_S)] = math.inf
        if error is not None:
            self.waits[np.abs(error) <= self.waits] = math.inf
        want = np.zeros(6)
        if on:
            if pad:
                self._on_the_pad(error)
            elif self.landed is not None:
                self.trim, self.landed = self.landed, None
            elif trim and error is not None and self.still_s >= STILL_S:
                self.trim = np.clip(self.trim + np.where((np.abs(error) > DEAD) & np.isinf(self.waits), self._step(error), 0.0), -self.bounds, self.bounds)
            want = -gravity(self.arm, target, jaw or 0.0) / stiffness(self.volts) + self.trim
        self.bias = want if first else self.bias + np.clip(want - self.bias, -SLEW * self.dt, SLEW * self.dt)
        on_target = error is not None and not moved and np.abs(error).max() <= ON_TARGET
        self.on_s = self.on_s + self.dt if on_target else 0.0
        return target + self.bias

    def _step(self, error):
        return np.clip(TRIM_GAIN * error, -TRIM_RATE * self.dt, TRIM_RATE * self.dt)

    def _on_the_pad(self, error):
        if self.landed is None:
            self.landed, self.landed_s = self.trim.copy(), 0.0
        if error is None or self.still_s < STILL_S or self.landed_s > PAD_S:
            return
        self.landed_s += self.dt
        off = np.abs(error) > PAD_DEAD
        if self.landed_s <= PAD_S:
            near = np.minimum(PAD_PUSH, self.bounds)
            self.trim = np.clip(self.trim + np.where(off, self._step(error), 0.0), self.landed - near, self.landed + near)
        else:
            self.trim = np.where(off, self.landed, self.trim)

    def held_back(self, target, present):
        """The arm joints (0..5) that stay off their target with the trim at its bound."""
        if present is None or self.still_s < STILL_S:
            return []
        off = np.abs(np.asarray(target, float) - present) > HELD_BACK
        return [int(k) for k in np.nonzero(off & (np.abs(self.trim) >= self.bounds - 1e-9))[0]]


# ------------------------------------------------------------------ the pickup's correction
SHIFT_MAX = math.radians(12.0)                         # rad, any joint. The two rolls stand almost in line at the cube, and a degree of turn would cost
#                                                        them 30 against each other: the gripper stays turned by what is over
STAYS = 0.0025                                         # m: after three rounds the gripper may stand this far from the last answer
MOVE_MAX = 0.040                                       # m: more than the feet's and the legs' errors can explain
NEAR, FADE = math.radians(4.0), math.radians(3.0)      # rad: the correction holds with the legs this near the pickup's
#                                                        crouch (they read their sag), then fades over the next three degrees
CHECK_EVERY = 6                                        # postures of the path between two checks
SAME = math.radians(0.1)                               # rad: solved again to the same correction
TIMEOUT_S = 12.0
CLEARANCE = 0.003                                      # the stored path keeps 5 mm; legs that read 0.3 degrees off tilt the floor under
#                                                        the gripper by 1.5 mm
LOAD_ROOM = 1.08                                       # the stored path comes within 0.2 % of the shoulder's load limit, the most an SO-101
#                                                        as bought carries; with the legs a degree off the correction goes 6 % past it
RESERVE = math.radians(0.5)                            # the stored postures keep 2 degrees from each range's end, and the
#                                                        pickup lies on that line at two joints: the correction may use the rest
POINT_LEFT, TURN_LEFT = 0.0015, math.radians(4.0)      # what a joint at its end may leave: the cube forgives a small turn
TURN_WEIGHT = 0.001 / math.radians(5.0)                # 5 degrees of turn count as much as 1 mm


class Correction:
    """The pickup's correction: one shift of the six arm angles, solved at the path's rests and faded with the legs.

    The rest of the program keeps to the stored angles: the controller adds `shift(pose)` to what is sent and takes it off
    what is read."""

    def __init__(self, arm, dt=config.LOOP_S):
        self.arm, self.dt = copy.copy(arm), dt
        ends = [(low, high) for low, high in (config.ARM_RANGES_DEG[j] for j in config.ARM)]
        build = [config.BUILD_LIMITS_DEG.get(j, (None, None)) for j in config.ARM]
        self.arm.low = np.radians([a if b is None else max(a, b) for (a, _), (b, _) in zip(ends, build)]) + RESERVE
        self.arm.high = np.radians([a if b is None else min(a, b) for (_, a), (_, b) in zip(ends, build)]) - RESERVE
        self.arm.limit_empty, self.arm.limit_loaded = LOAD_ROOM * arm.limit_empty, LOAD_ROOM * arm.limit_loaded
        self.applied = np.zeros(6)                     # at full weight, where the arm is now
        self.crouch = None
        self._clear()

    def _clear(self):
        self.legs, self.wanted, self.queue, self.waited_s, self.rounds = [], None, None, 0.0, 0

    @property
    def active(self):
        return bool(np.abs(self.applied).max() > 0)

    def weight(self, legs):
        """The correction's share at each row of leg angles."""
        away = np.abs(legs - self.crouch).max(axis=1)
        return np.clip(1.0 - (away - NEAR) / FADE, 0.0, 1.0)

    def shift(self, pose):
        """What to add to the arm's angles at this stored pose (sixteen joints)."""
        if pose is None or self.crouch is None:
            return np.zeros(6)
        weight = float(self.weight(np.asarray(pose, float)[None, :10])[0])
        if weight == 0.0:
            self.applied = np.zeros(6)
            self._clear()
        return self._inside(np.asarray(pose, float)[10:], weight * self.applied) - np.asarray(pose, float)[10:]

    def _inside(self, q, shift):
        """The stored angles q with the shift on them, a joint that would pass its end at its end: solved for a rest, the
        shift would else take a joint past it where the path goes nearer to the end than the rest does."""
        return np.clip(q + shift, np.minimum(self.arm.low, q), np.maximum(self.arm.high, q))

    def solve(self, target, legs_stored, legs_now):
        """The six angles that put the gripper where `target` puts it on the stored legs, seen from the soles, with the legs
        as they read. Each sole gives one place; the feet stand on both, so the middle is taken. (angles, metres moved)."""
        from .arm import sole_frames
        Rs, ps = self.arm.fk(target)
        want_p, want_R = [], []
        for stored, now in zip(sole_frames(self.arm, legs_stored), sole_frames(self.arm, legs_now)):
            T = now @ np.linalg.inv(stored)
            want_p.append(T[:3, :3] @ ps[7] + T[:3, 3])
            want_R.append(T[:3, :3])
        p = (want_p[0] + want_p[1]) / 2
        half = guard.rotvec_to_matrix(guard.matrix_to_rotvec(want_R[1] @ want_R[0].T) / 2)
        R = half @ want_R[0] @ Rs[7]
        q = np.array(target, float)
        low, high = np.maximum(np.minimum(self.arm.low, q), q - SHIFT_MAX), np.minimum(np.maximum(self.arm.high, q), q + SHIFT_MAX)
        weight = np.r_[np.ones(3), np.full(3, TURN_WEIGHT)]
        for _ in range(60):
            Rs, ps = self.arm.fk(q)
            error = np.r_[p - ps[7], guard.matrix_to_rotvec(R @ Rs[7].T)]
            J = self.arm.jacobian(Rs, ps) * weight[:, None]
            free, step = np.ones(6, bool), np.zeros(6)
            for _ in range(6):                         # joints that would pass their end stay there, the others make up for it
                rest = error * weight - J[:, ~free] @ step[~free]
                A = J[:, free]
                step[free] = A.T @ np.linalg.solve(A @ A.T + 1e-10 * np.eye(6), rest)
                over = free & ((q + step < low - 1e-12) | (q + step > high + 1e-12))
                if not over.any():
                    break
                step[over] = np.clip(q + step, low, high)[over] - q[over]
                free &= ~over
            step = np.clip(step, -0.1, 0.1)
            q = np.clip(q + step, low, high)
            if np.abs(step).max() < 1e-7:
                break
        Rs, ps = self.arm.fk(q)
        if np.linalg.norm(p - ps[7]) > POINT_LEFT or np.linalg.norm(guard.matrix_to_rotvec(R @ Rs[7].T)) > TURN_LEFT:
            return None, None
        return q, float(np.linalg.norm(p - self.arm.fk(target)[1][7]))

    def at_rest(self, motion, t, present, settled):
        """One cycle at a rest of the pickup. present: the sixteen readings. Returns ("wait", None), ("go", mm) or
        ("stop", why)."""
        if self.queue is None:                         # the guard's look at the way takes its five seconds each round, and says nothing of the arm
            self.waited_s += self.dt
        if self.waited_s > TIMEOUT_S:
            why = "the arm did not settle on it" if self.wanted is not None else "the arm did not settle"
            self._clear()
            return "stop", why
        if self.queue is not None:                     # the guard, one posture a cycle
            if self.queue:
                legs, q, jaw = self.queue.pop()
                self.arm.set_stance(legs)
                ok, reasons = self.arm.check(q, jaw, *self.arm.fk(q, jaw), clearance=CLEARANCE)
                if not ok:
                    self._clear()
                    return "stop", "the guard refuses it: " + ", ".join(reasons)
                return "wait", None
            self.queue = None
        if self.wanted is not None:                    # taken at the arm's own speed
            step = np.clip(self.wanted - self.applied, -MAX_SPEED / 3 * self.dt, MAX_SPEED / 3 * self.dt)
            self.applied = self.applied + step
            if np.abs(self.wanted - self.applied).max() > 1e-9:
                return "wait", None
            self.wanted, self.legs = None, []
            return "wait", None
        if not settled or present is None:
            self.legs = []
            return "wait", None
        self.legs.append(np.asarray(present, float)[:10])
        if len(self.legs) < 15:
            return "wait", None
        pose = motion.at(t)
        q, moved = self.solve(pose[10:], pose[:10], np.mean(self.legs, axis=0))
        now, self.legs = np.mean(self.legs, axis=0), []
        if q is None:
            self._clear()
            return "stop", "the arm cannot reach it"
        shift = q - pose[10:]
        if np.abs(shift).max() > SHIFT_MAX + 1e-9 or moved > MOVE_MAX:
            self._clear()
            return "stop", f"{1000 * moved:.0f} mm off, more than sag explains: check the feet on the sheet"
        if np.abs(shift - self.applied).max() <= SAME or self.rounds >= 3:
            left = np.linalg.norm(self.arm.fk(q)[1][7] - self.arm.fk(pose[10:] + self.applied)[1][7])
            self._clear()
            return ("go", 1000 * moved) if left <= STAYS else ("stop", f"the legs do not keep still: {1000 * left:.0f} mm off after three rounds")
        self.rounds += 1
        self.crouch, self.wanted = pose[:10].copy(), shift
        self.queue = self._path(motion, shift, now - pose[:10])
        return "wait", None

    def _path(self, motion, shift, legs_off):
        """Every posture the shift will be used at, the legs as they read, the last one first (popped from the end)."""
        weight = self.weight(motion.postures[:, :10])
        rows = [i for i in range(len(weight)) if weight[i] > 0]
        rows = sorted(set(rows[::CHECK_EVERY]) | {rows[-1]} | {i for i in motion.stops if weight[i] > 0})
        out = []
        for i in rows:
            q = self._inside(motion.postures[i, 10:], weight[i] * shift)
            jaws = {float(motion.jaw_path[i])} | ({motion.back_jaw} if motion.back_jaw is not None else set())
            out += [(motion.postures[i, :10] + legs_off, q, jaw) for jaw in jaws]
        return out[::-1]


def rests(motion):
    """The times at which the pickup rests with the legs in their last place and the jaw not yet closed on the cube:
    where the correction is solved. Empty for any motion that is not a pickup on its way to the cube."""
    if motion.jaw_path is None or motion.back_jaw is None or not motion.through:
        return []
    legs_there = np.abs(motion.postures[:, :10] - motion.postures[-1, :10]).max(axis=1) < 1e-3
    out = []
    for k, i in enumerate(motion.stops[:-1]):
        closed = np.allclose(motion.jaw_path[i:], motion.jaw_path[-1])
        if legs_there[i:].all() and not closed:
            out.append(float(motion.starts[k]))
    return out
