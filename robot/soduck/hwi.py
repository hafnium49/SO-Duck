"""The hardware layer for seventeen servos, with the interface of upstream's HWI.

The fork of upstream's runtime (DESIGN 7.5) changes one import in its walking script, from
mini_bdx_runtime.rustypot_position_hwi to this module; nothing else in the legs' path moves.
The method names and return values follow upstream's HWI at c1876c5: positions and speeds
of the 14 policy joints in radians, in the policy's order, or None when a read fails.

Differences, each one deliberate:
- One bus with all seventeen servos. A read waits a few ms, not 1 s, and names the servo
  that did not answer (self.missing). Upstream's caller treats None as before.
- No head servos. The head joints report their last target with zero speed, as a head that
  follows its commands would (DESIGN 7.5, call). Their targets go to no servo.
- The arm's seven servos are read in the same sync read; arm_state() gives them to the arm
  program and the watches. The legs' numbers are not changed by them.
- Speeds come from the same 8-byte read as positions (spikes/bus_timing): one transaction
  instead of two. Load, voltage and temperature arrive with them.
"""

import math
import time

import numpy as np

from . import config
from . import feetech as ft
from .bus import Bus

SPEED_RAD_PER_STEP = 2 * math.pi / 4095      # rustypot 0.1.0's conversion of present speed, kept for parity


class HWI:
    def __init__(self, duck_config=None, usb_port="/dev/ttyACM0", bus=None, offsets=None):
        self.joints = {name: config.LEG_IDS.get(name) for name in config.POLICY_JOINTS}   # head joints: None
        self.joints_offsets = {name: 0.0 for name in config.POLICY_JOINTS}
        cfg_offsets = getattr(duck_config, "joints_offsets", None) or offsets or {}
        self.joints_offsets.update({k: v for k, v in cfg_offsets.items() if k in self.joints_offsets})
        self.init_pos = {name: 0.0 for name in config.POLICY_JOINTS}
        self.init_pos.update({"left_hip_yaw": 0.002, "left_hip_roll": 0.053, "left_hip_pitch": -0.63, "left_knee": 1.368,
                              "left_ankle": -0.784, "right_hip_yaw": -0.003, "right_hip_roll": -0.065,
                              "right_hip_pitch": 0.635, "right_knee": 1.379, "right_ankle": -0.796})   # upstream's values
        self.kps = np.ones(len(self.joints)) * 32
        self.kds = np.zeros(len(self.joints))
        self.low_torque_kps = np.ones(len(self.joints)) * 2
        if bus is None:
            from .bus import open_serial
            bus = Bus(open_serial(usb_port))
        self.bus = bus
        self.ids = list(config.ALL_IDS.values())
        self.head_targets = {name: 0.0 for name in config.HEAD}
        self.state = {}          # id -> decoded 8-byte state of the last good read
        self.missing = []        # ids that did not answer the last read
        self.errors = {}         # id -> status error byte of the last read
        self.last_read_s = 0.0

    # ---------------------------------------------------------------- gains and torque
    def _legs(self):
        return [(name, i) for name, i in self.joints.items() if i is not None]

    def _write_gain(self, register, values):
        self.bus.sync_write(register, {i: int(v) for (name, i), v in zip(self._legs(), values)})

    def _leg_values(self, values):
        return [v for (name, i), v in zip(self.joints.items(), values) if i is not None]

    def set_kps(self, kps):
        self.kps = np.asarray(kps)
        self._write_gain("P_Coefficient", self._leg_values(self.kps))

    def set_kds(self, kds):
        self.kds = np.asarray(kds)
        self._write_gain("D_Coefficient", self._leg_values(self.kds))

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
        for name, pos in joints_positions.items():
            if name in self.head_targets:
                self.head_targets[name] = float(pos)
            elif name in self.joints:
                goals[self.joints[name]] = ft.rad_to_steps(pos + self.joints_offsets[name])
        if goals:
            self.bus.sync_write("Goal_Position", goals)

    # ---------------------------------------------------------------- reads
    def read(self):
        """One sync read of all seventeen. Returns True when every servo answered."""
        start = time.perf_counter()
        state, missing, errors = self.bus.read_state(self.ids)
        self.last_read_s = time.perf_counter() - start
        self.state.update(state)
        self.missing, self.errors = missing, errors
        return not missing

    def _policy_values(self, field, ignore):
        if not self.read() and any(self.joints[n] is not None and self.joints[n] in self.missing for n in self.joints):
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
            elif i in self.missing or i not in self.state:
                return None
            else:
                out.append(self.state[i]["speed"] * (SPEED_RAD_PER_STEP if rad_s else 1))
        return np.array(np.around(out, 3))

    # ---------------------------------------------------------------- the arm's view of the same read
    def arm_state(self):
        return {name: self.state.get(i) for name, i in config.ARM_IDS.items()}
