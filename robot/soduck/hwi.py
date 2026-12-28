"""The hardware layer for seventeen servos, with the interface of upstream's HWI.

Upstream's walking script, unchanged, gets this class under the name it creates its HWI from
(soduck/walk.py, DESIGN 7.5); nothing else in the legs' path moves.
The method names and return values follow upstream's HWI at c1876c5: positions and speeds
of the 14 policy joints in radians, in the policy's order, or None when a read fails.

Differences, each one deliberate:
- One bus with all seventeen servos. A read waits a few ms, not 1 s, and names the servo
  that did not answer (self.missing). Upstream's caller treats None as before.
- After read(), the next get_present_positions() uses that read instead of reading again, so the
  fork reads once a cycle: read, the controller's cycle, then the observation (robot/INSTALL.md).
- No head servos. The head joints report their last target with zero speed, as a head that
  follows its commands would (DESIGN 7.5, call). Their targets go to no servo.
- The arm's seven servos are read in the same sync read; arm_state() gives them to the arm
  program and the watches. The legs' numbers are not changed by them.
- Speeds come from the same 8-byte read as positions (spikes/bus_timing): one transaction
  instead of two. Load, voltage and temperature arrive with them.
- The arm's methods (set_arm, posture16, jaw) and the held legs (set_legs) are the program's
  own; upstream's walking script never calls them.
"""

import math
import sys
import time

import numpy as np

from . import config
from . import feetech as ft
from .bus import Bus, hurried

SPEED_RAD_PER_STEP = 2 * math.pi / 4095      # rustypot 0.1.0's conversion of present speed, kept for parity


def _from_config(duck_config, *names):
    """A value of upstream's DuckConfig: its attribute (upstream names the leg offsets `joints_offset`),
    or the key in the JSON it read (upstream's class keeps only the keys it knows, so the arm's are read there)."""
    for name in names:
        value = getattr(duck_config, name, None)
        if value is None:
            value = (getattr(duck_config, "json_config", None) or {}).get(name)
        if value is not None:
            return value
    return None


SOLES, SOLES_MOST_DEG = "soles_untwist_deg", 2.0         # duck_config.json: half the twist between the soles, as stage 3 or 5 last read it
ALIKE, SIDEWAYS, ALIKE_MOST_DEG = "soles_alike_deg", "hips_alike_deg", 4.0       # ... and how far both soles read off level alike on the stand's blocks, as stage 3 last read it: nose up, and sideways


def validate_calibration(data, *, bench=False):
    """Validate the saved values themselves, before upstream can fill in missing keys."""
    def number(v):
        return type(v) in (int, float) and abs(v) <= sys.float_info.max

    def table(key, names, valid, source):
        values = source.get(key)
        if not isinstance(values, dict) or not set(names) <= values.keys() or not all(map(valid, values.values())):
            raise ValueError(f"incomplete or invalid {key}")

    if not isinstance(data, dict):
        raise ValueError("expected a calibration object")
    table("arm_signs", config.ARM_IDS, lambda v: number(v) and v in (-1, 1), data)
    table("arm_offsets", config.ARM_IDS, lambda v: number(v) and abs(v) < math.pi, data)
    limits = config.arm_limits_rad() | {config.JAW: tuple(map(math.radians, config.JAW_RANGE_DEG))}
    for name, ends in limits.items():
        for angle in ends:
            goal = data["arm_offsets"][name] + data["arm_signs"][name] * angle
            if not 0 <= ft.rad_to_steps(goal) < ft.STEPS_PER_TURN:
                raise ValueError(f"{name} calibration exceeds servo travel")
    if not bench:
        if "joints_offset" in data and "joints_offsets" in data:
            raise ValueError("ambiguous leg offsets")
        key = "joints_offsets" if "joints_offsets" in data else "joints_offset"
        table(key, config.STUDY_LEGS, lambda v: number(v) and abs(v) < math.pi, data)
        if not number(data.get(SOLES, 0.0)) or abs(data.get(SOLES, 0.0)) > SOLES_MOST_DEG:
            raise ValueError(f"invalid {SOLES}")
        for key in (ALIKE, SIDEWAYS):
            if not number(data.get(key, 0.0)) or abs(data.get(key, 0.0)) > ALIKE_MOST_DEG:
                raise ValueError(f"invalid {key}")
    if not bench or "saturation" in data:
        sat = data.get("saturation")
        if not isinstance(sat, dict) or not number(sat.get("max_time_s")) or sat["max_time_s"] <= 0:
            raise ValueError("missing or invalid saturation max_time_s")
        table("max_error_deg", config.ARM, lambda v: number(v) and v > 0, sat)


QUIET_READS = 5
GOAL_NEAR = math.radians(20.0)       # a servo that answers again is taken at its word on its goal only so near to where it stands (assumed)


class HWI:
    fixture = None

    def __init__(self, duck_config=None, usb_port="/dev/ttyACM0", bus=None, offsets=None, arm_offsets=None, arm_signs=None):
        self.no_goals = set()            # servos that are sent none (controller._ask_who_is_back)
        if bus is None:
            raw = getattr(duck_config, "json_config", None)
            # Use the same raw mapping as the standalone program, including singular legacy offsets.
            from types import SimpleNamespace
            duck_config = SimpleNamespace(json_config=raw)
        self.joints = {name: config.LEG_IDS.get(name) for name in config.POLICY_JOINTS}   # head joints: None
        self.joints_offsets = {name: 0.0 for name in config.POLICY_JOINTS}
        cfg_offsets = {} if self.fixture else (_from_config(duck_config, "joints_offset", "joints_offsets") or offsets or {})
        self.joints_offsets.update({k: v for k, v in cfg_offsets.items() if k in self.joints_offsets})
        # what the bring-up found the soles twisted by, out of the ankles' zeros: the Duck's own offsets in the file stay as they are
        self.untwisted = 0.0 if self.fixture else float(_from_config(duck_config, SOLES) or 0.0)
        self.untwist(self.untwisted)
        if not self.fixture:
            self.level_soles(*(float(_from_config(duck_config, key) or 0.0) for key in (ALIKE, SIDEWAYS)))
        self.init_pos = {name: 0.0 for name in config.POLICY_JOINTS}
        self.init_pos.update({"left_hip_yaw": 0.002, "left_hip_roll": 0.053, "left_hip_pitch": -0.63, "left_knee": 1.368,
                              "left_ankle": -0.784, "right_hip_yaw": -0.003, "right_hip_roll": -0.065,
                              "right_hip_pitch": 0.635, "right_knee": 1.379, "right_ankle": -0.796})   # upstream's values
        self.kps = np.ones(len(self.joints)) * 32
        self.kds, self.damped = np.zeros(len(self.joints)), False        # damped: they were set. Else each servo keeps its own
        self.low_torque_kps = np.ones(len(self.joints)) * 2
        if bus is None:
            from .bus import open_serial
            bus = Bus(open_serial(usb_port))
        self.bus = bus
        bus.forgiving = True             # a port that fails is one that brings no answer: the loop holds the robot up meanwhile.
                                         # Stage 2's bus wraps the real one (bench.ArmBus), which goes on raising: a hand is beside that arm
        self.ids = list(config.ALL_IDS.values())
        self.head_targets = {name: 0.0 for name in config.HEAD}
        self.goals = {}                  # the legs' goals as last sent, rad; none before the first. One that no longer answers keeps the one
                                         # it seems to have got, and is asked for it when it answers again (read): what went on from another would jump
        self.unasked = set()             # leg servos that answer again and have not said their goal yet
        self.arm_offsets = {name: 0.0 for name in config.ARM_IDS}
        self.arm_offsets.update(_from_config(duck_config, "arm_offsets") or arm_offsets or {})
        self.arm_signs = dict(config.ARM_SIGNS)
        self.arm_signs.update(_from_config(duck_config, "arm_signs") or arm_signs or {})
        self.saturation = _from_config(duck_config, "saturation")    # stage 2's stop figures, once measured
        self.record_electrical = False
        self.state = {}          # id -> decoded state of the last good read
        self.missing = []        # ids that did not answer the last read, asked twice
        self.passed_over = set()             # ids whose last reading stands in for the one they missed (Controller._one_missed)
        self.all_asked = -math.inf           # the read in which all were asked once more
        self.quiet, self.reads = {}, 0       # id -> reads in a row without its answer, and the reads so far
        self.asked_again, self.asked_ids = 0, []     # how many had to be asked twice, and which
        self.use_last = False    # give the policy the last reading of a servo that does not answer, at rest (controller.py)
        self.errors = {}         # id -> status error byte of the last read
        self.last_read_s = 0.0
        self._fresh = False      # a read() not yet used by get_present_positions

    def untwist(self, deg):
        """Moves the ankles' zeros against each other, the left one up by so much and the right one down."""
        self.joints_offsets["left_ankle"] += math.radians(deg)
        self.joints_offsets["right_ankle"] -= math.radians(deg)

    def level_soles(self, ankles, hips):
        """Moves both ankles' zeros alike by so many deg, and both hips' in roll."""
        for joint, deg in (("ankle", ankles), ("hip_roll", hips)):
            for side in ("left", "right"):
                self.joints_offsets[f"{side}_{joint}"] += math.radians(deg)

    # ---------------------------------------------------------------- gains and torque
    def _legs(self):
        return [(name, i) for name, i in self.joints.items() if i is not None]

    def _write_gain(self, register, values):
        self.bus.sync_write(register, {i: int(v) for (name, i), v in zip(self._legs(), values)})

    def _leg_values(self, values):
        return [v for (name, i), v in zip(self.joints.items(), values) if i is not None]

    def keep_off_the_store(self):
        """Lock on, so that a gain written from now on is gone with the power: sources differ on what a servo starts with, and saved at every start
        the low one of the first second would wear the store out, and a cut of the power in that second would leave the legs soft."""
        self.bus.sync_write("Lock", dict.fromkeys(self.ids, 1))

    def no_ramps(self):
        """Every servo takes each goal at once: the program plans each motion itself, and the policy was cleared on legs without ramps. The seller's
        program sets the legs' to 0 with a script of its own, and nobody knows when that ran last. One of the two registers starts anew with
        each power-on, and whether the other keeps what `prepare` wrote, no table says."""
        for register in ("Maximum_Acceleration", "Acceleration"):
            self.bus.sync_write(register, dict.fromkeys(self.ids, 0))

    def set_kps(self, kps):
        self.kps = np.asarray(kps)
        self._write_gain("P_Coefficient", self._leg_values(self.kps))

    def set_kds(self, kds):
        self.kds, self.damped = np.asarray(kds), True
        self._write_gain("D_Coefficient", self._leg_values(self.kds))

    def gains(self, ids):
        """Once more for these legs' servos: one that lost its power for a moment starts with those that it has stored."""
        for register, values in [("P_Coefficient", self.kps)] + ([("D_Coefficient", self.kds)] if self.damped else []):
            self.bus.sync_write(register, {i: int(v) for (_, i), v in zip(self._legs(), self._leg_values(values)) if i in ids})

    def set_kp(self, id, kp):
        self.bus.sync_write("P_Coefficient", {id: int(kp)})

    def turn_on(self):
        """As upstream: low stiffness, go to the initial pose, then full stiffness. Legs only."""
        self._write_gain("P_Coefficient", self._leg_values(self.low_torque_kps))
        self.bus.sync_write("Torque_Enable", {i: 1 for _, i in self._legs()})
        time.sleep(1)
        self.set_position_all(self.init_pos)
        time.sleep(1)
        self._write_gain("P_Coefficient", self._leg_values(self.kps))

    def turn_off(self):
        self.bus.sync_write("Torque_Enable", {i: 0 for _, i in self._legs()})

    # ---------------------------------------------------------------- goals
    def set_position(self, joint_name, pos):
        if joint_name in self.head_targets:
            self.head_targets[joint_name] = float(pos)
            return
        i = self.joints[joint_name]
        self.bus.sync_write("Goal_Position", {i: ft.rad_to_steps(pos + self.joints_offsets[joint_name])})

    def set_position_all(self, joints_positions):
        goals = {}
        self.goals.update((n, float(p)) for n, p in joints_positions.items()
                          if n in self.joints and n not in self.head_targets and (self.quiet.get(self.joints[n], 0) < 2 or n not in self.goals))
        for name, pos in joints_positions.items():
            if name in self.head_targets:
                self.head_targets[name] = float(pos)
            elif name in self.joints:
                goals[self.joints[name]] = ft.rad_to_steps(pos + self.joints_offsets[name])
        goals = {i: g for i, g in goals.items() if i not in self.no_goals}
        if goals:
            self.bus.sync_write("Goal_Position", goals)

    # ---------------------------------------------------------------- reads
    def hurried(self):
        """Within the loop's turn: no waiting for late answers, or an arm whose plug comes loose holds the legs' next goals up for a fifth of a second."""
        return hurried(self.bus)

    def read(self):
        """One sync read of all seventeen, and a second one of whoever did not answer it, unless it did not the last time either.
        Returns True when every servo answered."""
        with self.hurried():
            return self._read()

    def _read(self):
        start, before = time.perf_counter(), self.bus.stats["asked_again"]
        self.bus.twice = []
        # each servo that stays silent costs the read its whole timeout, 13 ms of the loop's 20: it is asked in every fifth cycle only
        self.reads += 1
        ask = [i for i in self.ids if self.quiet.get(i, 0) < QUIET_READS or self.reads % QUIET_READS == 0]
        state, missing, errors = self.bus.read_twice(ask, electrical=self.record_electrical, gone=self.missing) if ask else ({}, [], {})
        # None is heard, and a moment ago all were: the computer or the servo board was busy. All are asked once more, for one long turn, before the arm
        # stops for it. Once in a second: a plug that flickers would make most turns long, and nobody would see that the servos are silent
        if len(missing) == len(self.ids) and not self.missing and self.bus.port_error is None and self.reads - self.all_asked > config.LOOP_HZ:
            self.all_asked = self.reads
            self.bus.wait_out()
            self.bus.stats["asked_again"] += len(ask)
            self.bus.twice += ask
            state, missing, errors = self.bus.read_state(ask, self.record_electrical)
        back = {i: n for n, i in self._legs() if (self.quiet.get(i, 0) >= 2 or i in self.unasked) and i in state and n in self.goals}
        self.quiet = {i: self.quiet.get(i, 0) + 1 for i in self.ids if i not in state}
        if back:                                         # one question for all of them, for this is in the middle of a step: who does not answer is asked in the next cycle
            got = self.bus.sync_read(back, *ft.REGISTERS["Goal_Position"])[0]
            self.unasked = self.unasked - set(back) | set(back) - set(got)
            for i, raw in got.items():
                goal = ft.steps_to_rad(ft.decode("Goal_Position", raw))
                if abs(goal - ft.steps_to_rad(state[i]["position"])) < GOAL_NEAR:       # not one that lost its power, and its goal with it
                    self.goals[back[i]] = goal - self.joints_offsets[back[i]]
        missing = list(self.quiet)
        self.asked_again, self.asked_ids = self.bus.stats["asked_again"] - before, sorted(set(self.bus.twice))
        self.last_read_s = time.perf_counter() - start
        self.state.update(state)
        self.missing, self.errors = missing, errors
        self._fresh = True
        return not missing

    def _policy_values(self, field, ignore):
        if not self._fresh:                  # the walking script's own read; after hwi.read() the same read is used once
            self.read()
        self._fresh = False
        gone = {i for i in self.joints.values() if i is not None and i in self.missing}
        if gone and not (self.use_last and all(i in self.state for i in gone)):
            return None
        out = []
        for name, i in self.joints.items():
            if name in ignore:
                continue
            if i is None:      # head: last target, zero speed
                out.append(self.head_targets[name] if field == "position" else 0.0)
            elif field == "position":
                out.append(ft.steps_to_rad(self.state[i]["position"]) - self.joints_offsets[name])
            else:
                out.append(self.state[i]["speed"] * SPEED_RAD_PER_STEP)
        return np.array(np.around(out, 3))

    def get_present_positions(self, ignore=[]):
        return self._policy_values("position", ignore)

    def get_present_velocities(self, rad_s=True, ignore=[]):
        """Speeds from the last read, which get_present_positions made in the same cycle."""
        out = []
        for name, i in self.joints.items():
            if name in ignore:
                continue
            if i is None:
                out.append(0.0)
            elif i in self.state and i in self.missing and self.use_last:
                out.append(0.0)
            elif i in self.missing or i not in self.state:
                return None
            else:
                out.append(self.state[i]["speed"] * (SPEED_RAD_PER_STEP if rad_s else 1))
        return np.array(np.around(out, 3))

    # ---------------------------------------------------------------- the arm's view of the same read
    def arm_state(self):
        return {name: self.state.get(i) for name, i in config.ARM_IDS.items()}

    def _arm_steps(self, name, angle):
        return ft.rad_to_steps(self.arm_signs[name] * angle + self.arm_offsets[name])

    def _arm_angle(self, name, steps):
        return self.arm_signs[name] * (ft.steps_to_rad(steps) - self.arm_offsets[name])

    def set_arm(self, angles, jaw=None):
        """Goals for the six arm joints (rad, the model's angles) and, if given, the jaw."""
        goals = {config.ARM_IDS[name]: self._arm_steps(name, a) for name, a in zip(config.ARM, angles)}
        if jaw is not None:
            goals[config.ARM_IDS[config.JAW]] = self._arm_steps(config.JAW, jaw)
        self.bus.sync_write("Goal_Position", {i: g for i, g in goals.items() if i not in self.no_goals})

    def set_legs(self, legs):
        """Goals for the ten legs in the study's order (left five, then right five), as the stored motions give them."""
        self.set_position_all(dict(zip(config.STUDY_LEGS, legs)))

    def _unread(self, i):
        return i not in self.state or i in self.missing and i not in self.passed_over

    def posture16(self):
        """The ten legs (study order) and six arm joints from the last read, rad; None if any is missing."""
        out = []
        for name in config.STUDY_LEGS:
            i = self.joints[name]
            if self._unread(i):
                return None
            out.append(ft.steps_to_rad(self.state[i]["position"]) - self.joints_offsets[name])
        for name in config.ARM:
            i = config.ARM_IDS[name]
            if self._unread(i):
                return None
            out.append(self._arm_angle(name, self.state[i]["position"]))
        return np.array(out)

    def jaw(self):
        i = config.ARM_IDS[config.JAW]
        if self._unread(i):
            return None
        return self._arm_angle(config.JAW, self.state[i]["position"])

    def torque(self, on, ids=None):
        self.bus.sync_write("Torque_Enable", {i: int(on) for i in (ids or self.ids)})

    def hold_present(self):
        """Goals equal to the present positions of every servo that answered, so torque on moves nothing."""
        self.bus.sync_write("Goal_Position", {i: s["position"] for i, s in self.state.items() if i not in self.missing})
