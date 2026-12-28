"""Playing stored motions: a path of joint postures, timed so that no joint exceeds its speed or acceleration limit.

A stored motion is a list of postures (radians) of the ten leg joints and the six arm joints,
because the study solves legs and arm together with both feet planted. The postures are
checked by the study, and a motion starts and ends at a hub (DESIGN 7.6). The player never
jumps: a motion starts only from within START_TOLERANCE of its first posture.

Two ways to time a motion:

- Rest at every posture (the default, for a few postures far apart). Along each straight
  segment every joint moves in proportion, so the path is exactly the given one. Each segment
  is a smooth step from rest to rest, s(u) = 3u^2 - 2u^3, whose peak speed is 1.5 d/T and peak
  acceleration 6 d/T^2 for a joint that moves d in time T. So T = max(1.5 d / v_max,
  sqrt(6 d / a_max)) for the joint that moves most.
- Through the postures (through=True), for a finely sampled path such as an exported one or
  the way back along a jog. The motion rests only at the ends and at sharp corners (a change
  of direction above CORNER_STOP). Each run between rests is one smooth step over its length,
  measured as the sum of the largest joint step of each segment, so no joint moves faster than
  the path's speed. The run's time is then checked at the loop's rate, as the servos receive
  the targets, and stretched until the largest second difference is within a_max.

Each motion may carry the jaw's range: `jaw` for every posture of the path, `start_jaw` and
`end_jaw` for the postures it starts and ends at. The study checks the path over that range
(robot/tools/export_motions.py); the mode machine keeps the jaw inside it. A motion may instead
carry the jaw's own path, one angle per posture (`jaw_path`): the way back along a jog retraces
the jaw as it moved, so every posture on it is one the guard checked. The jaw is then timed as
a seventeenth joint.
"""

import math

import numpy as np

from .config import LOOP_S

MAX_SPEED = math.radians(30.0)          # rad/s per joint; robot/README.md gives the reason
MAX_ACCEL = math.radians(60.0)          # rad/s^2 per joint
START_TOLERANCE = math.radians(2.0)     # the present posture must be this close to the motion's start
CORNER_STOP = 0.3                       # a through-motion rests where its direction changes by more than this


def segment_duration(delta, speed=MAX_SPEED, accel=MAX_ACCEL):
    d = float(np.abs(delta).max())
    if d == 0:
        return LOOP_S
    return max(1.5 * d / speed, math.sqrt(6 * d / accel), LOOP_S)


def smooth_step(u):
    u = min(max(u, 0.0), 1.0)
    return u * u * (3 - 2 * u)


def _swap(pair):
    return None if pair is None else (pair[1], pair[0])


class Motion:
    """A timed motion through `postures` (n x k): k joints.

    through=False: rest at every posture. through=True: rest only at the ends and sharp corners."""

    def __init__(self, postures, speed=MAX_SPEED, accel=MAX_ACCEL, name="", through=False,
                 jaw=None, start_jaw=None, end_jaw=None, jaw_path=None, back_jaw=None):
        self.name = name
        self.back_jaw = None if back_jaw is None else float(back_jaw)   # see way_back
        self.speed, self.accel, self.through = speed, accel, through
        self.jaw = None if jaw is None else (float(jaw[0]), float(jaw[1]))
        self.start_jaw = self.jaw if start_jaw is None else (float(start_jaw[0]), float(start_jaw[1]))
        self.end_jaw = self.jaw if end_jaw is None else (float(end_jaw[0]), float(end_jaw[1]))
        postures = np.asarray(postures, dtype=float)
        if postures.ndim != 2 or len(postures) < 2:
            raise ValueError("a motion needs at least two postures")
        self.postures = postures
        self.jaw_path = None if jaw_path is None else np.asarray(jaw_path, dtype=float)
        if self.jaw_path is not None:
            if len(self.jaw_path) != len(postures):
                raise ValueError("jaw_path needs one angle per posture")
            ends = (float(self.jaw_path[0]),) * 2, (float(self.jaw_path[-1]),) * 2
            self.start_jaw, self.end_jaw = ends
            self.jaw = (float(self.jaw_path.min()), float(self.jaw_path.max()))
            postures = np.c_[postures, self.jaw_path]
        self._full = postures
        self._k = self.postures.shape[1]
        if through:
            keep = np.r_[True, np.abs(np.diff(postures, axis=0)).max(axis=1) > 1e-12]  # postures: with the jaw, if any
            keep[-1] = True
            path = postures[keep]
            if len(path) < 2:
                path = postures[[0, -1]]
            self._path = path
            steps = np.diff(path, axis=0)
            self._lengths = np.abs(steps).max(axis=1)
            safe = np.where(self._lengths > 0, self._lengths, 1.0)
            directions = steps / safe[:, None]
            turns = np.abs(np.diff(directions, axis=0)).max(axis=1) if len(steps) > 1 else np.zeros(0)
            stops = [0] + [k + 1 for k, c in enumerate(turns) if c > CORNER_STOP] + [len(path) - 1]
            self._stops = np.array(sorted(set(stops)))
            self.stops = [int(i) for i in np.nonzero(keep)[0][self._stops]] if keep.sum() >= 2 else [0, len(postures) - 1]   # as postures' indices
            self._cumulative = np.r_[0.0, np.cumsum(self._lengths)]
            self.durations = np.array([self._run_duration(a, b) for a, b in zip(self._stops[:-1], self._stops[1:])])
        else:
            self.durations = np.array([segment_duration(d, speed, accel) for d in np.diff(self._full, axis=0)])
            self.stops = list(range(len(postures)))
        self.starts = np.r_[0.0, np.cumsum(self.durations)]
        self.duration = float(self.starts[-1])

    # ---------------------------------------------------------------- through-motions
    def _run_at(self, a, b, T, t):
        s0, s1 = self._cumulative[a], self._cumulative[b]
        s = s0 + smooth_step(t / T) * (s1 - s0)
        k = int(np.clip(np.searchsorted(self._cumulative, s, side="right") - 1, a, b - 1))
        share = 0.0 if self._lengths[k] == 0 else (s - self._cumulative[k]) / self._lengths[k]
        return self._path[k] + min(max(share, 0.0), 1.0) * (self._path[k + 1] - self._path[k])

    def _run_through(self, a, b, T, t):
        """_run_at at many times at once. A motion is timed when it is made, and some are made while the loop runs."""
        s0, s1 = self._cumulative[a], self._cumulative[b]
        u = np.minimum(np.maximum(t / T, 0.0), 1.0)
        s = s0 + u * u * (3 - 2 * u) * (s1 - s0)
        k = np.minimum(np.maximum(np.searchsorted(self._cumulative, s, side="right") - 1, a), b - 1)
        length = self._lengths[k]
        share = np.where(length == 0, 0.0, (s - self._cumulative[k]) / np.where(length == 0, 1.0, length))
        return self._path[k] + np.minimum(np.maximum(share, 0.0), 1.0)[:, None] * (self._path[k + 1] - self._path[k])

    def _run_duration(self, a, b):
        length = self._cumulative[b] - self._cumulative[a]
        T = max(1.5 * length / self.speed, math.sqrt(6 * length / self.accel), LOOP_S)
        T = math.ceil(T / LOOP_S - 1e-9) * LOOP_S          # runs start on the loop's ticks
        for _ in range(30):  # as the servos receive it: positions at the loop's rate, at two phases
            ratio = 0.0
            for phase in (0.0, 0.5):
                n = int(math.ceil(T / LOOP_S)) + 1
                q = self._run_through(a, b, T, (np.arange(-2, n + 2) + phase) * LOOP_S)
                speed = np.abs(np.diff(q, axis=0)).max() / LOOP_S
                accel = np.abs(np.diff(q, n=2, axis=0)).max() / LOOP_S ** 2
                ratio = max(ratio, speed / self.speed, accel / self.accel)
            if ratio <= 1.0:
                return T
            T = math.ceil(T * min(max(ratio, 1.05), 2.0) / LOOP_S) * LOOP_S
        return T

    # ---------------------------------------------------------------- common
    def _at_full(self, t):
        if t >= self.duration:
            return self._full[-1].copy()
        k = int(np.clip(np.searchsorted(self.starts, t, side="right") - 1, 0, len(self.durations) - 1))
        if self.through:
            return self._run_at(self._stops[k], self._stops[k + 1], self.durations[k], t - self.starts[k])
        share = smooth_step((t - self.starts[k]) / self.durations[k])
        return self._full[k] + share * (self._full[k + 1] - self._full[k])

    def at(self, t):
        return self._at_full(t)[:self._k]

    def jaw_at(self, t):
        """The jaw's angle at time t along jaw_path, or None when the motion carries a range instead."""
        return None if self.jaw_path is None else float(self._at_full(t)[self._k])

    @property
    def widest_t(self):
        """When the jaw stands widest open along jaw_path: what comes after is the closing. 0 without a jaw_path."""
        if self.jaw_path is None:
            return 0.0
        if getattr(self, "_widest_t", None) is None:
            jaws = [self.jaw_at(i * LOOP_S) for i in range(int(math.ceil(self.duration / LOOP_S)) + 1)]
            self._widest_t = int(np.argmax(np.array(jaws) >= max(jaws) - 1e-9)) * LOOP_S
        return self._widest_t

    def samples(self, dt=LOOP_S):
        n = int(math.ceil(self.duration / dt))
        return np.array([self.at(i * dt) for i in range(n + 1)])

    def way_back(self):
        """This motion run backwards as its way back was checked, or None if it has none.

        A motion that carries the jaw's own path ends with the jaw closed on something (the
        pickup). Its way back keeps the jaw where it ended, `back_jaw`, which the search checked
        over the whole path; run plainly backwards the jaw would open again at the bottom and put
        the cube back. Without `back_jaw` no way back was checked. Any other motion is reversed.
        """
        made_for = (self.jaw, self.start_jaw, self.end_jaw)
        if getattr(self, "_way_back_for", None) != made_for:    # built once: the mode machine asks every cycle while it waits
            self._way_back_for = made_for
            if self.jaw_path is None:
                self._way_back = self.reversed()
            elif self.back_jaw is None:
                self._way_back = None
            else:
                self._way_back = Motion(self.postures[::-1], self.speed, self.accel, name=self.name + " back",
                                        through=self.through, jaw_path=np.full(len(self.postures), self.back_jaw))
        return self._way_back

    def rest(self, t):
        """What is left of a through-motion with a jaw_path from time t on, as a motion of its own; None at its end."""
        if not self.through or self.jaw_path is None or t >= self.duration:
            return None
        k = int(np.clip(np.searchsorted(self.starts, t, side="right") - 1, 0, len(self.durations) - 1))
        a, b = self._stops[k], self._stops[k + 1]
        gone = self._cumulative[a] + smooth_step((t - self.starts[k]) / self.durations[k]) * (self._cumulative[b] - self._cumulative[a])
        rows = np.vstack([self._at_full(t), self._path[self._cumulative > gone + 1e-9]])
        if len(rows) < 2:
            return None
        return Motion(rows[:, :self._k], self.speed, self.accel, name=self.name, through=True, jaw_path=rows[:, self._k])

    def reversed(self):
        if self.jaw_path is not None:
            return Motion(self.postures[::-1], self.speed, self.accel, name=self.name + " back", through=self.through,
                          jaw_path=self.jaw_path[::-1])
        return Motion(self.postures[::-1], self.speed, self.accel, name=self.name + " back", through=self.through,
                      jaw=self.jaw, start_jaw=self.end_jaw, end_jaw=self.start_jaw)


def can_start(present, motion, tolerance=START_TOLERANCE):
    """Whether the arm is close enough to the motion's start to begin without a jump."""
    return near(present, motion.postures[0], tolerance)


def near(present, posture, tolerance=START_TOLERANCE):
    """Whether no joint is further from the posture than a motion may start from."""
    return float(np.abs(np.asarray(present) - posture).max()) <= tolerance


def jaw_inside(jaw, allowed):
    """Whether a jaw reading lies in an allowed (low, high) range; None allows anything."""
    return allowed is None or (jaw is not None and allowed[0] <= jaw <= allowed[1])


def clamp_jaw(jaw, allowed):
    return jaw if allowed is None else float(min(max(jaw, allowed[0]), allowed[1]))


class Player:
    """Steps a Motion once per cycle; can hold and resume. Holds the last posture at the end.

    hold() does not stop dead: a stop within one cycle from 30 deg/s would be 25 times the
    acceleration limit, and the limit is there for balance (robot/README.md). The player slows
    along the path instead, its rate falling to zero over 2 v / MAX_ACCEL for the speed v it has
    then, which adds at most half the limit; resume() speeds up the same way. Every posture on
    the way is on the checked path."""

    def __init__(self):
        self.motion = None
        self.t = 0.0
        self.paused = False
        self.rate = 1.0          # the path's time runs at this share of real time
        self.slope = 0.0         # change of rate per second while slowing or speeding up
        self.rests = None        # motion -> the times at which it waits for release() (settle.rests, the pickup's), if set
        self.gates = []
        self.waiting = False     # at such a rest

    def start(self, motion, present):
        if not can_start(present, motion):
            raise ValueError(f"the arm is not at the start of {motion.name or 'the motion'}")
        self.motion, self.t, self.paused, self.rate, self.slope = motion, 0.0, False, 1.0, 0.0
        self.gates, self.waiting = (list(self.rests(motion)) if self.rests is not None else []), False

    def _ramp_s(self):
        """Time to slow from (or speed up to) the path's speed at t, so the change adds at most half the limit."""
        h = 1e-3
        full = self.motion._at_full
        v = float(np.abs(full(min(self.t + h, self.motion.duration)) - full(self.t)).max()) / h
        return max(2.0 * v / self.motion.accel, LOOP_S)

    def step(self, dt=LOOP_S):
        if self.motion is None:
            return None
        if self.slope:
            self.rate = min(max(self.rate + self.slope * dt, 0.0), 1.0)
            if self.rate in (0.0, 1.0):
                self.slope = 0.0
        self.t += dt * self.rate
        if self.gates and self.t >= self.gates[0] - 1e-9:
            self.t, self.waiting = self.gates[0], True
        return self.motion.at(self.t)

    def release(self):
        """On from the rest it waits at."""
        if self.waiting:
            self.gates.pop(0)
            self.waiting = False

    @property
    def done(self):
        return self.motion is not None and self.t >= self.motion.duration

    @property
    def at_rest(self):
        """Stopped: no motion, at its end, or held with the rate down to zero."""
        return self.motion is None or self.done or (self.paused and self.rate == 0.0)

    def hold(self):
        if self.motion is None or self.paused:
            return
        self.paused = True
        self.slope = -self.rate / self._ramp_s() if self.rate > 0.0 else 0.0         # a resume() in the same cycle must not go on under it

    def resume(self):
        if self.motion is None or not self.paused:
            return
        self.paused = False
        rate = self.rate
        self.rate = 1.0
        ramp = self._ramp_s()
        self.rate = rate
        self.slope = (1.0 - rate) / ramp if rate < 1.0 else 0.0

    def stop(self):
        self.motion, self.gates, self.waiting = None, [], False
