"""Watches that run every cycle on what the hardware layer read (DESIGN 7.4, 7.5; BRINGUP.md stop rules).

Each watch returns findings; the program decides what to do with them. Thresholds are
parameters, set from DESIGN 7.3's budget (battery), the protection limits read from each
servo (temperature), and stage 2's measurements (saturation). Values given here are the
defaults until those exist, and say so.
"""

import math
from collections import deque
from dataclasses import dataclass

import numpy as np


REGULATOR_V = 6.2                       # (call) what the Pi's 5 V regulator still needs at a walk's peaks: below it the Pi goes, and the robot falls
COLD_SHARE = 0.03                       # (call) by how much of its sag a pack sags more for each degree colder: cells give way about half as much again from 25 C to 10
ROOM_C = 25                             # (call) stage 3's coldest servo may still have been warm from the work before: the cells were hardly warmer than this
COLDER = ". It is {:.0f} degrees colder than at stage 3, and cold cells give way more: if a full battery is not enough, an hour in a warm room is"


def walks_from(battery, coldest):
    """The volts from which a walk may begin, by stage 3's battery.json, and by how many degrees the robot is colder now than it was then."""
    need, was = float(battery["walks_from_v"]), battery.get("coldest_c")
    was = None if was is None else min(was, ROOM_C)
    if was is None or coldest is None or not was > coldest:
        return need, 0.0
    return max(need, REGULATOR_V + float(battery["dip_v"]) * (1 + COLD_SHARE * (was - coldest))), float(was - coldest)


@dataclass
class BatteryThresholds:
    """Per cell of the 2S pack, volts. ASSUMED until DESIGN 7.3's budget sets them from the cells as built."""
    low: float = 3.5          # no new reach
    critical: float = 3.3     # in Arm: back to the hub and park; in Walk: warn
    cells: int = 2


class BatteryWatch:
    """The bus voltage once a second, the median of the servos' readings, and the level of the middle one of the last RECENT of those:
    a single dip, a step's peak or a reach's, neither sends the arm home nor ends a walk, and a single better one does not hide a flat battery."""

    RECENT = 5

    def __init__(self, thresholds=BatteryThresholds(), period_s=1.0):
        self.th = thresholds
        self.period_s = period_s
        self.last_t = -math.inf
        self.level = "ok"
        self.volts = None                # the last second's
        self.recent = deque(maxlen=self.RECENT)

    def update(self, t, voltages):
        if t - self.last_t < self.period_s or not voltages:
            return self.level
        self.last_t = t
        self.volts = float(np.median(voltages))
        self.recent.append(self.volts)
        per_cell = float(np.median(self.recent)) / self.th.cells
        # one or two readings may both be a dip: of the first ones none sends the arm home yet
        self.level = "critical" if per_cell < self.th.critical and len(self.recent) > self.RECENT // 2 else "low" if per_cell < self.th.low else "ok"
        return self.level


WARM = 25                            # (call) C below its limit: a leg's servo warmer than this has too little left for minutes of walking (spikes/walking/REPORT.md)


class TemperatureWatch:
    """Stops new motion when a servo comes within `margin` of its own protection limit, read from it at start."""

    MARGIN = 10                          # C

    def __init__(self, limits, margin=MARGIN):
        self.limits = dict(limits)       # id -> Max_Temperature_Limit read from the servo
        self.margin = margin

    def hot(self, temperatures):
        return [i for i, t in temperatures.items() if i in self.limits and t >= self.limits[i] - self.margin]

    def warm(self, temperatures, legs):
        """The warmest of these leg servos and the temperature to cool below, if it is too warm to set off on another walk. None: none is."""
        over = [(t - self.limits[i], i) for i, t in temperatures.items() if i in legs and i in self.limits and t >= self.limits[i] - WARM]
        return (max(over)[1], self.limits[max(over)[1]] - WARM) if over else None


class SaturationWatch:
    """A move stops when an arm servo stays at its torque limit too long, or lags its target too far.

    The load reading (Present_Load) is the duty cycle driving the motor, in 0.1 %, and the servo's own
    Torque_Limit caps that duty in the same unit, so the two compare directly: a servo is at its limit
    when its reading reaches `share` of its Torque_Limit, read from it at start. max_error_rad is one
    figure or one per servo ID: the predicted ones of data/saturation.json until stage 2 (BRINGUP.md)
    measures them. STAGE_2 is stage 2's own rule, before any figure exists: any sustained time at the
    limit, and 5 degrees."""

    STAGE_2 = dict(max_time_s=0.2, max_error_rad=math.radians(5.0))

    def __init__(self, torque_limits, max_time_s=STAGE_2["max_time_s"], max_error_rad=STAGE_2["max_error_rad"], share=0.95):
        self.torque_limits = dict(torque_limits)
        self.max_time_s, self.max_error_rad, self.share = max_time_s, max_error_rad, share
        self.saturated_s = {i: 0.0 for i in self.torque_limits}

    def set_limits(self, torque_limits=None, max_error_rad=None, max_time_s=None):
        if torque_limits is not None:
            self.torque_limits = dict(torque_limits)
            self.saturated_s = {i: 0.0 for i in self.torque_limits}
        if max_error_rad is not None:
            self.max_error_rad = max_error_rad
        if max_time_s is not None:
            self.max_time_s = max_time_s

    def error_limit(self, servo_id):
        if isinstance(self.max_error_rad, dict):
            return self.max_error_rad.get(servo_id, self.STAGE_2["max_error_rad"])
        return self.max_error_rad

    def update(self, dt, loads, errors):
        """loads: id -> load reading; errors: id -> |target - present| rad. Returns the ids that trip, with why."""
        trips = {}
        for i, limit in self.torque_limits.items():
            if i in loads and abs(loads[i]) >= self.share * limit:
                self.saturated_s[i] += dt
            else:
                self.saturated_s[i] = 0.0
            if self.saturated_s[i] > self.max_time_s:
                trips[i] = f"at its torque limit for {self.saturated_s[i]:.2f} s"
            elif i in errors and errors[i] > self.error_limit(i):
                trips[i] = f"{math.degrees(errors[i]):.1f} deg behind its target"
        return trips


class LetGoWatch:
    """A servo that released its torque by itself (overload protection) while the program wants it on."""

    @staticmethod
    def check(torque_enabled, wanted_on, status_bytes):
        out = {}
        for i in wanted_on:
            if torque_enabled.get(i) == 0:
                bits = status_bytes.get(i, 0)
                causes = [name for bit, name in enumerate(("voltage", "sensor", "temperature", "current", "angle", "overload"))
                          if bits >> bit & 1]
                out[i] = "torque off by itself" + (f" ({', '.join(causes)})" if causes else "")
        return out


SAME_READS = 3                       # (call)


class ImuWatch:
    """Dead or frozen IMU: all-zero readings, an accelerometer that reads nothing at all, or readings that do not change for `frozen_s`.
    Upstream's reader keeps returning its last reading after an error, so a frozen value is the symptom.

    WALKING_S is the limit while the policy walks: in the walking simulation (spikes/walking) a policy that
    went on for 0.5 s on a frozen reading fell far more often than one stopped after 0.1 s. A false alarm
    costs a gentle stop. Elsewhere the longer limit stays: nothing there balances on the IMU.

    One axis of the gyro alone can die too. The trunk never holds still about any axis while the legs step, so one that keeps its value
    for AXIS_S of that is dead, and stays so until it moves again. What reads the tilt with the gyro would not see a fall about it."""

    WALKING_S, AXIS_S = 0.1, 0.5

    def __init__(self, frozen_s=0.5, eps=1e-6):
        self.frozen_s, self.eps = frozen_s, eps
        self.last = None
        self.same_s, self.same_n = 0.0, 0
        self.axis_s = np.zeros(3)        # for how long each axis of the gyro has kept its value in a walk

    def update(self, dt, reading, frozen_s=None, steps=False):
        """steps: the policy has been told to walk."""
        r = np.asarray(reading, float)
        if not np.any(np.abs(r) > self.eps) or len(r) == 6 and not np.any(np.abs(r[3:]) > self.eps):
            return "all zero"
        if self.last is not None and np.all(np.abs(r - self.last) <= self.eps):
            self.same_s, self.same_n = self.same_s + dt, self.same_n + 1
        else:
            self.same_s, self.same_n = 0.0, 0
        if len(r) == 6:
            moved = self.last is None or np.abs(r[:3] - self.last[:3]) > self.eps
            self.axis_s = np.where(moved, 0.0, np.where(steps | (self.axis_s >= self.AXIS_S - 1e-9), self.axis_s + dt, 0.0))
        self.last = r
        if self.same_s >= (self.frozen_s if frozen_s is None else frozen_s) - 1e-9 and self.same_n >= SAME_READS:       # one long turn of the loop says nothing
            return "frozen"
        dead = np.flatnonzero(self.axis_s >= self.AXIS_S - 1e-9)
        return f"the gyro's {'xyz'[dead[0]]} axis is dead" if len(dead) else None


def cross(a, b):
    """np.cross for two single vectors, ten times faster: this runs in every cycle on a slow computer."""
    (ax, ay, az), (bx, by, bz) = a.tolist(), b.tolist()
    return np.array((ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx))


def turned(v, before, now):
    """v by the smallest rotation that takes the direction `before` to `now`."""
    if np.array_equal(before, now):
        return np.asarray(v, float)
    a, b = (np.asarray(d, float) / np.linalg.norm(d) for d in (before, now))
    axis, c = cross(a, b), float(a @ b)
    v = np.asarray(v, float)
    return v if c < -0.9 else v * c + cross(axis, v) + axis * float(axis @ v) / (1.0 + c)


FALL_DEG = 35.0                      # (ASSUMED) BRINGUP.md, What the arm does when the robot falls


class FallWatch:
    """A fall: the trunk turned more than tilt_deg from how it stood (BRINGUP.md's falls rule; spikes/falls).

    Gravity's direction in the trunk comes from the gyro, which turns it from one reading to the next, and
    from the accelerometer, which pulls it back over settle_s. The accelerometer alone reads the steps of a
    walk as tilt: 28 degrees where the trunk moved by a few (spikes/walking). Without a gyro reading it is
    the accelerometer, low-passed over time_const_s.

    The first time the robot stands still on both feet, that direction becomes the reference. While it
    stands, the reference follows slow changes only, at most drift_deg_s, so a robot that tips over
    with its feet still down cannot carry the reference with it. After the robot has been off its feet
    for lifted_s (carried, or set into the other stance), the watch disarms until it stands again. A
    reading far from one g (a throw, a drop) neither arms it nor moves the reference. Once the watch
    trips it stays tripped: the stop and a restart clear it.

    A walking policy may stand with the trunk leaning, by 15 degrees in the first walk's case. expect()
    moves the reference there as the policy is switched on, or nearly half the limit would be used up
    before the first step. turn() moves it with the trunk when the held legs are told to lean it: the far reaches do, by up
    to 55 degrees. From there 35 more would be the floor, so past over_deg from upright it counts as a fall wherever it was
    told to be: 20 degrees beyond the furthest lean, where the replays allow 10 (spikes/walking/reach.py)."""

    G = 9.81
    GYRO_MOST = 12.0                     # rad/s about one axis: a robot this high turns at 3 to 5 as it tips over. More is a garbage reading

    def __init__(self, tilt_deg=FALL_DEG, time_const_s=0.05, drift_deg_s=2.0, lifted_s=1.0, settle_s=0.5, over_deg=75.0):
        self.cos_limit = math.cos(math.radians(tilt_deg))
        self.cos_over = math.cos(math.radians(over_deg))
        self.time_const_s = time_const_s
        self.settle_s = settle_s
        self.drift_rad_s = math.radians(drift_deg_s)
        self.lifted_limit_s = lifted_s
        self.lifted_s = 0.0
        self.filtered = None             # the accelerometer, low-passed
        self.up = None                   # the world's up in the trunk
        self.reference = None
        self.fallen = False

    def update(self, dt, accel, standing, lifted=False, gyro=None):
        a = np.asarray(accel, float)
        if self.filtered is None:
            self.filtered = a.copy()
        else:
            self.filtered += dt / (self.time_const_s + dt) * (a - self.filtered)
        norm = float(np.linalg.norm(self.filtered))
        if gyro is None or self.up is None:
            self.up = self.filtered / norm if norm else None
        else:
            rate = np.asarray(gyro, float)
            up = self.up - dt * cross(rate, self.up) if np.abs(rate).max() <= self.GYRO_MOST else self.up.copy()
            up += dt / (self.settle_s + dt) * (a / self.G - up)
            self.up = up / np.linalg.norm(up)
        if self.fallen or norm < 0.3 * self.G:
            return self.fallen
        self.lifted_s = self.lifted_s + dt if lifted else 0.0
        if self.lifted_s >= self.lifted_limit_s:
            self.reference = None
        if standing and 0.8 * self.G <= norm <= 1.2 * self.G:
            here = self.up
            if self.reference is None:
                self.reference = here
            else:
                angle = math.acos(max(-1.0, min(1.0, float(here @ self.reference))))
                step = self.drift_rad_s * dt
                if angle <= step:
                    self.reference = here
                else:
                    axis = here - (here @ self.reference) * self.reference
                    axis /= np.linalg.norm(axis)
                    self.reference = math.cos(step) * self.reference + math.sin(step) * axis
        if self.reference is not None and (self.up @ self.reference < self.cos_limit or self.up[2] < self.cos_over):
            self.fallen = True
        return self.fallen

    def expect(self, up):
        """The robot is about to stand with `up`, the world's up in the trunk: from now on that is how it stood.
        A watch that never armed stays so."""
        if self.reference is not None:
            self.reference = np.asarray(up, float) / np.linalg.norm(up)

    def turn(self, before, now):
        """The held legs were just told to turn the trunk: the world's up in it goes from `before` to `now`, and so does how it stands."""
        if self.reference is not None and not self.fallen:
            self.reference = turned(self.reference, before, now)

    def tilt_deg(self):
        if self.reference is None or self.up is None:
            return None
        return math.degrees(math.acos(max(-1.0, min(1.0, float(self.up @ self.reference)))))


def tilts_deg(readings, dt, first=2):
    """How far the trunk was from upright at each IMU reading (gyro, accelerometer), worked out as FallWatch does and starting from
    the mean of the `first` ones: the policy comes on while the robot stands still, and leans it within half a second. The
    accelerometer alone, even over a fifth of a second, reads the steps of a walk as tilt: in the walking simulation up to 40
    degrees where the trunk never passed 18, and with the gyro 20 (spikes/walking)."""
    watch, v = FallWatch(), np.asarray(readings, float)
    out = []
    for k, reading in enumerate(v):
        watch.update(dt, v[:first, 3:].mean(axis=0) if k == 0 else reading[3:], False, gyro=reading[:3])
        told = watch.up is not None and np.isfinite(watch.up).all() and 0.0 < np.linalg.norm(reading[3:]) < math.inf            # an accelerometer that reads nothing tells no tilt
        out.append(math.degrees(math.acos(max(-1.0, min(1.0, float(watch.up[2]))))) if told else math.nan)
    return out
