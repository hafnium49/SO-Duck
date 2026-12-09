"""Playing stored motions: a path of joint postures, timed so that no joint exceeds its speed or acceleration limit.

A stored motion is a list of postures (radians) of the ten leg joints and the six arm joints,
because the study solves legs and arm together with both feet planted. Each consecutive pair
is checked by the study at fine spacing. A motion starts and ends at a hub (DESIGN 7.6). The
player never jumps: a motion starts only from within START_TOLERANCE of its first posture.

Timing: along each straight segment every joint moves in proportion, so the path is exactly
the checked one. Each segment is a smooth step from rest to rest, s(u) = 3u^2 - 2u^3, whose
peak speed is 1.5 d/T and peak acceleration 6 d/T^2 for a joint that moves d in time T. So
T = max(1.5 d / v_max, sqrt(6 d / a_max)) for the joint that moves most.
"""

import math

import numpy as np

from .config import LOOP_S

MAX_SPEED = math.radians(30.0)          # rad/s per joint; robot/README.md gives the reason
MAX_ACCEL = math.radians(60.0)          # rad/s^2 per joint
START_TOLERANCE = math.radians(2.0)     # the present posture must be this close to the motion's start


def segment_duration(delta, speed=MAX_SPEED, accel=MAX_ACCEL):
    d = float(np.abs(delta).max())
    if d == 0:
        return LOOP_S
    return max(1.5 * d / speed, math.sqrt(6 * d / accel), LOOP_S)


def smooth_step(u):
    u = min(max(u, 0.0), 1.0)
    return u * u * (3 - 2 * u)


class Motion:
    """A timed motion through `postures` (n x k): k joints, rest at every posture."""

    def __init__(self, postures, speed=MAX_SPEED, accel=MAX_ACCEL, name=""):
        self.name = name
        self.postures = np.asarray(postures, dtype=float)
        if self.postures.ndim != 2 or len(self.postures) < 2:
            raise ValueError("a motion needs at least two postures")
        self.durations = np.array([segment_duration(d, speed, accel) for d in np.diff(self.postures, axis=0)])
        self.starts = np.r_[0.0, np.cumsum(self.durations)]
        self.duration = float(self.starts[-1])

    def at(self, t):
        if t >= self.duration:
            return self.postures[-1].copy()
        k = int(np.clip(np.searchsorted(self.starts, t, side="right") - 1, 0, len(self.durations) - 1))
        share = smooth_step((t - self.starts[k]) / self.durations[k])
        return self.postures[k] + share * (self.postures[k + 1] - self.postures[k])

    def samples(self, dt=LOOP_S):
        n = int(math.ceil(self.duration / dt))
        return np.array([self.at(i * dt) for i in range(n + 1)])

    def reversed(self):
        return Motion(self.postures[::-1], name=self.name + " back")


def can_start(present, motion, tolerance=START_TOLERANCE):
    """Whether the arm is close enough to the motion's start to begin without a jump."""
    return float(np.abs(np.asarray(present) - motion.postures[0]).max()) <= tolerance


class Player:
    """Steps a Motion once per cycle; can hold and resume. Holds the last posture at the end."""

    def __init__(self):
        self.motion = None
        self.t = 0.0
        self.paused = False

    def start(self, motion, present):
        if not can_start(present, motion):
            raise ValueError(f"the arm is not at the start of {motion.name or 'the motion'}")
        self.motion, self.t, self.paused = motion, 0.0, False

    def step(self, dt=LOOP_S):
        if self.motion is None:
            return None
        if not self.paused:
            self.t += dt
        return self.motion.at(self.t)

    @property
    def done(self):
        return self.motion is not None and self.t >= self.motion.duration

    def hold(self):
        self.paused = True

    def resume(self):
        self.paused = False

    def stop(self):
        self.motion = None
