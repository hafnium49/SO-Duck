"""The SO-Duck's walking script: upstream's own, unchanged, with the SO-Duck's hardware layer and controller around it.

DESIGN 7.5 keeps the legs' path the code known to walk this Duck: upstream's runtime at
`c1876c5`. This module does that without changing any of upstream's files. It loads upstream's
walking script, `scripts/v2_rl_walk_mujoco.py`, after checking it is that commit's, puts the
SO-Duck's HWI (soduck.hwi) where the script's HWI is, and subclasses its RLWalk. So a fork of
upstream's runtime needs no changed file, only one added: `robot/fork/soduck_walk.py`, which
`robot/tools/make_fork.py` puts into a checkout (robot/INSTALL.md).

What the subclass changes, each one stated:

- start(): in a live run, only the gains. The legs stay off until the controller leaves Idle
  (DESIGN 7.5: nothing moves at start). With --replay_obs, upstream's start() as it is.
- run(): upstream's loop, step for step: the observation, the phase, the policy, the action
  history, the motor targets, upstream's low-pass filter, the head targets, one write of the
  legs, the timing. In a live run, four things are added:
  - at the top of every cycle, paused or not, one read of all seventeen servos and the
    controller's cycle on that read; the observation then uses the same read;
  - the policy runs only when the controller says so, with its commands (walking x, y, yaw and
    the four head-command inputs); the gait trim, the faster gait, the projector and the sound
    come from it too, as upstream's gamepad gave them;
  - the leg goals go into the controller's telemetry beside what it records itself;
  - the time the policy runs is added to the count of hours walked, and a fall is marked there
    (soduck/upkeep.py, MAINTENANCE.md); at start-up the script says whether an inspection is due.
  When a read misses a leg servo, upstream's loop tries again at once; a live run waits for the
  next cycle instead, since the controller runs every cycle. No leg goal changes by it.
  Three more things follow from the walking simulation (spikes/walking):
  - the policy starts afresh whenever it is switched on: no past actions, the phase as at start-up,
    and goals that move from where the legs are held. While it was off the controller may have moved
    the legs;
  - while the IMU is dead the policy gets the reading of the last time the robot stood (Step.imu);
  - the four head-command inputs are inputs only. Upstream adds them to the four head goals, which
    come back in the next observation; there is no head here, and the policy was cleared without that.
- The IMU's reading thread (quiet()): upstream's prints every failed reading and tries again at once.
- The policy's contract (soduck/policy.py): when the gait phase is advanced, how fast a goal may move
  and what the four head inputs carry. A live run is refused for a policy file without its contract
  or without a clearance from the walking simulation, and walks no faster than that clearance: the d-pad's trim and LB together stay
  between the two gaits that were tried.

With --replay_obs no controller is made and, without a contract file, nothing differs from
upstream's script, which is what robot/tools/compare_legs.py relies on.
"""

import copy
import hashlib
import json
import importlib.util
import math
import os
import pickle
import re
import subprocess
import sys
import time
from pathlib import Path
from time import monotonic, sleep

import numpy as np

from . import bus
from . import config
from . import policy
from . import upkeep
from . import watches
from .watches import FALL_DEG
from .controller import SILENT_S, Controller, deaf, heard, seen_lying, steady, to_a_stand
from .policy import FAST_GAIT
from .stage import RECORD, WALK, Progress, learned_pad, not_brought_up, program_digest

UPSTREAM_SCRIPT = "v2_rl_walk_mujoco.py"
# SHA-256 of upstream's walking script at c1876c5, with line endings as LF and the trailing newlines
# removed: the seller's copy differs from upstream's only in its last line ending (DESIGN section 5).
UPSTREAM_SHA256 = "43bc123368aa3d8e2295ad9de6807d7f6b465486b5679dee40984f889b301392"
HEAD_KP = 8                       # upstream's start() lowers the head's four P gains; they go to no servo here
OVER_S = 3.0                      # without power at any servo for so long, the run is over: a fall that led to the stop has been seen by then
DATA = Path(__file__).resolve().parent / "data"
BNO055_SYS_STATUS, BNO055_SYS_ERR = 0x39, 0x3A
BNO055_FUSION_RUNNING = 5
ALL_ONES = -0.01                 # m/s^2 on all three axes: every bit read as 1, which the Pi's bus does with this chip. It says that nothing pulls at the robot
ACCEL_MOST = 40.0                # m/s^2 on one axis: with fusion the chip measures up to 4 g, so more is a misread
I2C_DEVICE = "/dev/i2c-1"


def script_digest(path):
    text = Path(path).read_bytes().replace(b"\r\n", b"\n").rstrip(b"\n")
    return hashlib.sha256(text).hexdigest()


def load_upstream(scripts_dir, expect=UPSTREAM_SHA256):
    """Upstream's walking script as a module, with the SO-Duck's HWI in place of upstream's.

    scripts_dir: the runtime's scripts/ folder. Its runtime's own mini_bdx_runtime package is put
    first on the path, so that a copy installed elsewhere (the seller's) is not the one used.
    expect: the script's digest; None skips the check (tests on small runtimes only)."""
    scripts = Path(scripts_dir).resolve()
    path = scripts / UPSTREAM_SCRIPT
    if not path.exists():
        raise FileNotFoundError(f"no {UPSTREAM_SCRIPT} in {scripts}: run from the scripts folder of upstream's runtime")
    if expect is not None and script_digest(path) != expect:
        raise RuntimeError(f"{path} is not upstream's walking script at c1876c5 (SHA-256 {script_digest(path)})")
    package = scripts.parent / "mini_bdx_runtime"
    if package.is_dir() and str(package) not in sys.path:
        sys.path.insert(0, str(package))
    spec = importlib.util.spec_from_file_location("soduck_upstream_walk", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules["soduck_upstream_walk"] = module
    spec.loader.exec_module(module)
    from .hwi import HWI
    module.HWI = HWI                          # the names upstream's RLWalk creates its hardware layer and its IMU from
    module.Imu = quiet(module.Imu)
    return module


def imu_vector(data):
    """Upstream's IMU reading, gyro then accelerometer, as one array for the IMU watch."""
    if data is None:
        return None
    return np.r_[np.asarray(data["gyro"], float), np.asarray(data["accelero"], float)]


def imu_status(imu):
    """(ok, message) from the BNO055's system status and error registers, read once at start (DESIGN 7.5).
    imu: upstream's Imu, which holds the adafruit driver as .imu."""
    try:
        device = imu.imu
        status, error = device._read_register(BNO055_SYS_STATUS), device._read_register(BNO055_SYS_ERR)
    except Exception as exc:                       # no driver, no board, or another driver version
        return False, f"IMU status: not readable ({type(exc).__name__}: {exc})"
    ok = status == BNO055_FUSION_RUNNING and error == 0
    return ok, f"IMU status: system status {status}, system error {error}" + ("" if ok else " (fusion running and no error wanted)")


def quiet(imu_class):
    """Upstream's Imu with a reading thread of our own. Upstream's tries a failed reading again at once and prints each failure: with a wire
    of the IMU off that is two thousand lines a second, over the one that says to take hold of the robot. Here a failure is said once in ten
    seconds, and tried again in the next cycle. What it last read stays, as upstream's does, and the IMU watch sees that."""
    class QuietImu(imu_class):
        dropped = 0                                      # readings that no robot can make, which stage 1 counts; there before the thread runs

        def imu_worker(self):
            said, has_read, none = -10.0, False, 0
            while True:
                t = monotonic()
                try:
                    gyro, accelero = np.array(self.imu.gyro, float), np.array(self.imu.acceleration, float)
                    none = 0 if np.isfinite([gyro, accelero]).all() else none + 1
                    if none:              # the driver's None, before the IMU has one
                        # ... or after it has lost its supply for a moment: it wakes up measuring nothing, and only a new start of the program sets it up
                        raise ValueError("it has started anew by itself and measures nothing until the program is started again. Its supply or a plug failed for a moment" if none >= 5 else "") if has_read else ValueError("no reading yet")
                    if np.abs(gyro).max() > watches.FallWatch.GYRO_MOST or np.abs(accelero).max() > ACCEL_MOST or np.abs(accelero - ALL_ONES).max() < 1e-6:
                        self.dropped += 1
                        raise ValueError(f"no such reading is possible: {gyro}, {accelero}")       # a Pi misreads this chip now and then, and the policy would act on it
                    has_read = True
                    accelero[0] -= self.x_offset
                    self.imu_queue.put({"gyro": gyro, "accelero": accelero})
                except Exception as exc:                 # the bus's, the driver's: the thread must outlive each
                    if t - said >= 10.0 and str(exc):
                        heard(f"[IMU]: {exc}")
                        said = t
                sleep(max(0.0, 1 / self.sampling_freq - (monotonic() - t)))          # upstream's own pace
    return QuietImu


class StandInImu:
    """Upstream's IMU for upstream's get_obs, which gets `instead` while that is set (Step.imu).
    The controller reads the source itself, so it sees when a dead IMU comes back. Between its reading and the policy's an empty one
    may come: the policy gets the last one again, and the controller judges."""

    def __init__(self, source):
        self.source, self.instead, self.last = source, None, None

    def get_data(self):
        if self.instead is not None:
            self.last = {"gyro": np.array(self.instead[:3], float), "accelero": np.array(self.instead[3:], float)}
        else:
            data = self.source.get_data()
            if self.last is None or np.any(np.abs(np.asarray(data["accelero"], float)) > 1e-6):
                self.last = data
        return self.last

    def __getattr__(self, name):
        return getattr(self.source, name)


def stop_check(sets, data, cleared):
    """A line for the start: whether the stored walking motions start where this policy stops. Never a refusal:
    a policy that stops elsewhere walks as it was cleared to, and Walk to Arm refuses by itself."""
    from . import library
    from .arm import load_arm, stance_of
    if cleared.stand is None or "walking" not in sets:
        return "walking stance", True, "walking stance: where this policy stops is not known"
    hubs = {name: stored.hub[:10] for name, stored in sets.items()}
    if stance_of(load_arm(), cleared.stand, hubs, library.feet_tolerance(data), library.stands(data)) == "walking":
        return "walking stance", True, "walking stance: the policy stops where the stored motions expect it"
    return ("walking stance", True, "walking stance: this policy stops elsewhere than the stored motions expect; after a walk the "
            "robot will not change to Arm (spikes/stored_motions/search.py --walking-legs)")


def build_controller(walker, motions=DATA / "motions.json", no_pad=False, contract=None, cleared=None, pad=None,
                     terminal=None, say=heard, recorder=None, clock=None, every_reach=False):
    """The controller of a live run, wired to the walker's own HWI, IMU and foot switches.
    contract, cleared: what soduck.policy says of the policy file. every_reach: also those that tipped this robot, on its stand (stage 3)."""
    from . import library
    from .arm import FreeControl, load_arm
    from .com import HeadInputs
    from .commands import Terminal
    from .hwi import _from_config
    sets, restance, data = library.load(Path(motions))
    if not every_reach:
        kept = {"left_out": _from_config(getattr(walker, "duck_config", None), "left_out")}
        sets = {stance: s.without(library.left_out(kept, stance)) for stance, s in sets.items()}
    tolerance = library.feet_tolerance(data)         # each stance's own, from the search: none is assumed
    refusal = library.missing_feet_tolerance(motions, tolerance)
    if refusal:
        raise SystemExit(refusal)
    if pad is None and not no_pad:
        from .gamepad import Device
        mapping = Path.home() / "soduck_gamepad.json"
        pad = Device(Device.load_map(mapping) if mapping.exists() else None, name=learned_pad(RECORD))
        pad.start()
    if terminal is None:
        terminal = Terminal(sys.stdin).start()
    arm = load_arm()
    from .cli import saturation_data
    from .hwi import _from_config
    from .settle import Settle
    found = _from_config(getattr(walker, "duck_config", None), "stage_1") or {}      # what stage 1 found on this Pi and gamepad
    return Controller(walker.hwi, sets, restance, arm=arm, free=None if found.get("free_control") is False else FreeControl(arm), pad=pad, terminal=terminal,
                      head_inputs=HeadInputs(None if contract is None else contract.head), say=say, recorder=recorder,
                      clock=clock or time.monotonic, feet_tolerance=tolerance, stands=library.stands(data), limits=cleared,
                      settle=Settle.predicted(arm, saturation_data()),
                      frozen_s=found.get("frozen_s"), walk_share=float(found.get("walk_share", 1.0)),
                      rim_share=float(found.get("rim_share", 1.0)), level=_from_config(getattr(walker, "duck_config", None), "stage_3_up"),
                      imu=lambda: imu_vector(getattr(walker.imu, "source", walker.imu).get_data()),
                      feet=lambda: tuple(bool(v) for v in walker.feet_contacts.get()))


def subclass(upstream):
    """The SO-Duck's RLWalk, a subclass of upstream's (module from load_upstream)."""
    make_action_dict = upstream.make_action_dict

    class SoDuckWalk(upstream.RLWalk):
        over, over_most, over_told = 0, 0.0, -math.inf   # turns that took too long, since they were last told

        def __init__(self, onnx_model_path, contract=None, soduck=None, serial_port="/dev/ttyACM0", **kwargs):
            """contract: the policy's contract file; without one, the one beside the policy file or the program's own."""
            self.live = kwargs.get("replay_obs") is None
            self.cleared = None
            if self.live or contract is not None:
                self.contract = policy.load(onnx_model_path, contract)
            else:
                self.contract = policy.UPSTREAM
            if self.live:
                self.cleared = policy.load_cleared(onnx_model_path, self.contract)
                from .hwi import validate_calibration
                path = Path(kwargs.get("duck_config_path", Path.home() / "duck_config.json"))
                validate_calibration(json.loads(path.read_text(encoding="utf-8")))
            self.serial_port = serial_port
            self.controller = None
            self.halted = self.dark = False
            self.alone = False                   # the walking program itself, and no stage, which has its own word for the stop
            self.ahead = None                   # a list: look() fills it while the policy is off
            self.record = None
            self.hours = None
            self.brought_up = None              # stage.Progress, where a fall in the walking program is written
            self.on_floor = False               # and that it stands on the floor, till this run has ended
            self.faults, self.filed = {}, {}    # what a person may now repair (stage.TOUCHED), and what of it is written
            self.motions = DATA / "motions.json"
            kwargs["commands"] = False          # the controller reads the gamepad, not upstream's class
            super().__init__(onnx_model_path, serial_port=serial_port, **kwargs)
            if hasattr(getattr(self, "policy", None), "ort_session"):
                self.policy.ort_session = policy.session(onnx_model_path)
            self.first_filter = copy.deepcopy(self.action_filter)
            if self.live:
                options = dict(soduck or {})
                self.record = options.pop("record", None)
                self.hwi.record_electrical = bool(self.record)
                self.hours = upkeep.Hours(options.pop("hours", None))
                self.motions = Path(options.get("motions") or self.motions)
                self.imu = StandInImu(self.imu)
                battery = Path(options.pop("battery", None) or RECORD / "stage3" / "battery.json")
                self.controller = build_controller(self, contract=self.contract, cleared=self.cleared, **options)
                try:                                # how far this battery sags at a walk's peaks: stage 3 measured it (stage_robot.voltage)
                    self.controller.battery_at_stage_3 = json.loads(battery.read_text(encoding="utf-8"))
                    self.controller.machine.walks_from_v = float(self.controller.battery_at_stage_3["walks_from_v"])
                except (OSError, ValueError, KeyError, TypeError):
                    if battery.exists():            # else stage 3 was not taken yet: only a critical battery is refused
                        self.controller.battery_at_stage_3, self.controller.machine.walks_from_v = None, 8.0
                        heard("what stage 3 read of the battery cannot be read: a walk asks for 8.0 V until stage 3 has been taken again")

        # ------------------------------------------------------------ start
        def start(self):
            if not self.live:
                return super().start()
            kps = [self.pid[0]] * 14
            kds = [self.pid[2]] * 14
            kps[5:9] = [HEAD_KP] * 4
            self.hwi.set_kps(kps)               # kept for when the controller powers the legs
            self.hwi.set_kds(kds)

        def start_checks(self, say=heard):
            files = [("policy file", self.onnx_model_path), ("gait file", Path("polynomial_coefficients.pkl").resolve()),
                     ("IMU calibration", Path("imu_calib_data.pkl").resolve()),
                     ("stored motions", self.motions), ("guard data", DATA / "guard_data.json")]
            devices = [("servo board", self.serial_port), ("I2C", I2C_DEVICE)]
            results = self.controller.start_checks(files, devices)
            ok, text = imu_status(self.imu)
            results.append(("IMU", ok, text))
            runtime = Path(sys.modules["soduck_upstream_walk"].__file__).resolve().parents[1]
            used = Path(sys.modules[type(self.duck_config).__module__].__file__).resolve()
            beside = runtime in used.parents
            results.append(("runtime", beside, f"runtime: {used.parent}" + ("" if beside else f", not the one beside the script ({runtime})")))
            from . import library
            sets, _, data = library.load(self.motions)
            results.append(stop_check(sets, data, self.cleared))
            self.controller.start_checked(results)
            for _, _, line in results:
                say(line)
            return results

        # ------------------------------------------------------------ the loop
        def advance_phase(self):
            normal = 1.0 if self.cleared is None else self.cleared.gait
            factor = max(self.phase_frequency_factor, normal) + self.phase_frequency_factor_offset
            if self.cleared is not None:             # LB and the d-pad's trim together: no faster, or slower, than the trials
                factor = min(max(factor, normal), FAST_GAIT if self.cleared.fast_gait else normal)
            self.imitation_i += factor
            self.imitation_i = self.imitation_i % self.PRM.nb_steps_in_period
            angle = self.imitation_i / self.PRM.nb_steps_in_period * 2 * np.pi
            self.imitation_phase = np.array([np.cos(angle), np.sin(angle)])

        def restart_policy(self):
            """The policy as at start-up, what upstream's __init__ sets, but for the legs: their goals start from those
            they are held at, so the limit on how fast a goal moves holds for the first step too."""
            self.last_action, self.last_last_action, self.last_last_last_action = (np.zeros(self.num_dofs) for _ in range(3))
            held = dict(zip(self.hwi.joints, self.init_pos)) | self.hwi.goals
            self.motor_targets = np.array([held[name] for name in self.hwi.joints])
            self.prev_motor_targets = self.motor_targets.copy()
            self.hwi.head_targets = dict.fromkeys(self.hwi.head_targets, 0.0)
            if self.action_filter is not None:
                self.action_filter = copy.deepcopy(self.first_filter)
                self.action_filter.last_action = self.motor_targets.copy()     # from the held goals too, not from zero
            self.imitation_i, self.imitation_phase = 0, np.array([0, 0])

        def events(self, step):
            for event in step.events:
                if event[0] == "gait_trim":
                    most = FAST_GAIT - 1.0 if self.cleared is None or self.cleared.fast_gait else 0.0
                    self.phase_frequency_factor_offset = min(max(self.phase_frequency_factor_offset + 0.05 * event[1], 0.0), most)
                    heard(f"Phase frequency factor offset {round(self.phase_frequency_factor_offset, 3)}")
                elif event[0] == "projector" and self.duck_config.projector:
                    self.projector.switch()
                elif event[0] == "sound" and self.duck_config.speaker:
                    self.sounds.play_random_sound()

        def wait(self, t):
            time.sleep(max(0, 1 / self.control_freq - (time.monotonic() - t)))

        def begin(self):
            """Before the first cycle: the start checks and the hours walked, said."""
            if self.controller is not None:
                self.start_checks(self.controller.say)
                self.controller.say(self.hours.status()[1])
                due, message = self.hours.parts_status()
                if due or "print the second plate" in message:
                    self.controller.say(message)
            self.i = 0
            self.walked_t = None                # the time of the last cycle the policy ran, for the hours walked
            self.told = self.hours.problem if self.hours is not None else None
            self.start_t = time.monotonic()

        def tell_hours(self):                   # a count that cannot be written is said once; the walk goes on
            if self.hours.problem != self.told:
                self.told = self.hours.problem
                self.controller.say(self.hours.status()[1])

        def once(self):
            """One pass of the loop, with its wait. False: the loop ends (halt, or the replay's end)."""
            t = time.monotonic()
            if self.controller is not None:
                self.hwi.read()
                step = self.controller.cycle(read=False)
                self.events(step)
                self.hours.saw({i: s["temperature"] for i, s in self.hwi.state.items() if i not in self.hwi.missing},
                               self.controller.trips, self.controller.battery.level == "critical")
                if self.controller.machine.mode == "fallen":
                    if self.brought_up is not None:      # the walking program's own: a stage files its falls itself
                        kept, self.brought_up = self.brought_up, None
                        try:
                            kept.set_fell(WALK)
                        except OSError as exc:           # a full card ends no loop
                            self.controller.say(f"the fall is not written down ({exc}): before the next walk, stages 2 to 5 again")
                    self.hours.fell()
                    self.tell_hours()
                self.see_faults()
                if not step.policy:                      # a card may take its time, and a walk has none
                    self.mark_floor()
                    self.file_faults()
                    self.hours.file()
                if step.halt:
                    self.halted = True
                    return False
                if self.alone and (self.controller.cut or self.controller.dark_s >= OVER_S and self.hwi.bus.port_error is None):
                    self.dark = True                     # it sends nothing more, and its last two minutes are the ones to keep
                    return False
                if not step.policy or self.controller.dark():
                    self.walked_t = None
                    if self.ahead is not None and step.paused:
                        self.look(step)
                    self.wait(t)
                    return True
                if self.walked_t is not None:
                    self.hours.add(t - self.walked_t)
                    look = self.hours.look()
                    if look is not None:
                        self.controller.say(look)
                        self.controller.shake()
                    self.tell_hours()
                else:
                    self.restart_policy()
                self.imu.instead = step.imu
                self.walked_t = t
                self.last_commands = list(step.commands)
                self.phase_frequency_factor = FAST_GAIT if step.fast else 1.0
            elif self.paused:
                time.sleep(0.1)
                return True

            if self.contract.phase_first:
                self.advance_phase()
            obs = self.get_obs()
            if obs is None or not np.isfinite(obs).all():      # the servos hold their last goals meanwhile
                if self.controller is not None:
                    self.wait(t)
                return True
            if not self.contract.phase_first:
                self.advance_phase()

            if self.save_obs:
                self.saved_obs.append(obs)
            if self.replay_obs is not None:
                if self.i < len(self.replay_obs):
                    obs = self.replay_obs[self.i]
                else:
                    heard("BREAKING ")
                    return False

            action_dict = self.goals_for(obs)
            self.hwi.set_position_all(action_dict)
            if self.controller is not None:
                self.controller.recorder.note(legs=[float(action_dict[n]) for n in config.STUDY_LEGS], policy=True)
            self.i += 1

            took = time.monotonic() - t
            if self.controller is not None:
                self.controller.recorder.note(turn_s=took)       # with the policy: cycle_s is the controller's alone
            if (1 / self.control_freq - took) < 0:       # upstream's words, at most every five seconds: fifty lines a second would hide every other
                self.over, self.over_most = self.over + 1, max(self.over_most, took - 1 / self.control_freq)
                if t - self.over_told >= 5.0:
                    heard(f"Policy control budget exceeded by {self.over_most:.3f}" + (f", {self.over} times since the last such line" if self.over > 1 else ""))
                    self.over, self.over_most, self.over_told = 0, 0.0, t
            time.sleep(max(0, 1 / self.control_freq - took))
            return True

        def look(self, step):
            """What the policy would ask of the legs on this cycle's readings, into self.ahead (rad, the study's order). Nothing of it is
            sent: the controller holds the legs. The policy starts afresh when it is let on, as after every pause."""
            if not self.ahead:
                self.restart_policy()
            self.imu.instead = step.imu
            self.last_commands = list(step.commands)
            if self.contract.phase_first:
                self.advance_phase()
            obs = self.get_obs()
            if obs is None or not np.isfinite(obs).all():
                return
            if not self.contract.phase_first:
                self.advance_phase()
            goals = self.goals_for(obs)
            self.ahead.append([float(goals[n]) for n in config.STUDY_LEGS])

        def goals_for(self, obs):
            """The policy's step on an observation: the joints' goals, by name. Nothing is sent."""
            action = self.policy.infer(obs)
            self.last_last_last_action = self.last_last_action.copy()
            self.last_last_action = self.last_action.copy()
            self.last_action = action.copy()
            self.motor_targets = self.init_pos + action * self.action_scale
            if self.contract.target_speed is not None:
                most = self.contract.target_speed * (1 / self.control_freq)
                self.motor_targets = np.clip(self.motor_targets, self.prev_motor_targets - most,
                                             self.prev_motor_targets + most)
            if self.action_filter is not None:
                self.action_filter.push(self.motor_targets)
                filtered_motor_targets = self.action_filter.get_filtered_action()
                if time.monotonic() - self.start_t > 1:
                    self.motor_targets = filtered_motor_targets
            self.prev_motor_targets = self.motor_targets.copy()
            if not self.live:
                self.motor_targets[5:9] = self.last_commands[3:] + self.motor_targets[5:9]
            return make_action_dict(self.motor_targets, list(self.hwi.joints.keys()))

        def finish(self):
            """After the last cycle: the hours, the recording and what upstream's script saves."""
            with deaf():
                if self.controller is not None:
                    self.controller.shake()                              # whoever holds the gamepad: from here on it moves and stops nothing
                self.file_faults()
                m = self.controller.machine if self.controller is not None else None
                stands = m is None or m.mode != "walk" or m.held       # else it ended in the middle of a step, and nobody sees how that goes on
                if self.on_floor and stands and self.brought_up is not None and not self.faults.get("floor") and self.upright():
                    try:
                        self.brought_up.off_floor()
                    except OSError as exc:
                        self.controller.say(f"not written down ({exc}): the next walk asks whether it fell")
                if self.hours is not None:
                    self.hours.save()
                    self.tell_hours()
                    if self.hours.walked and not self.hours.quiet:
                        self.controller.say(f"It has walked. Set it on its stand, press the stop, and {upkeep.LOOK}. "
                                            "Then the forearm link, at the paint lines on its round end and on the arm that leaves it, and at the corners of the fork, and the shoulder part from above and behind, on top, round the screws into the shoulder yaw servo's horn (MAINTENANCE.md)")
                if self.controller is not None and self.record:
                    try:                                                 # what a session has to know of a walk, that has no other record
                        self.controller.recorder.rows[0]["run"] = {"program": program_digest(), "policy_sha256": hashlib.sha256(Path(self.onnx_model_path).read_bytes()).hexdigest(),
                                                                   "said": list(self.controller.messages), "ended": time.strftime("%Y-%m-%d %H:%M:%S")}
                    except Exception:                                    # a help and no more: the recording and the last words come all the same
                        pass
                    try:
                        self.controller.recorder.save(self.record)
                        heard(f"recorded: {self.record}")
                    except OSError as exc:
                        heard(f"the recording was not saved ({exc})")
                self.tell_the_end()
                if self.save_obs:
                    pickle.dump(self.saved_obs, open("robot_saved_obs.pkl", "wb"))

        def run(self):
            self.begin()
            if self.controller is not None:
                self.controller.eventful = self.alone
            try:
                heard("Starting")
                while self.once():
                    pass
            except KeyboardInterrupt:           # Ctrl-C, or the terminal is gone: never in mid-stride
                self.stand()
                if self.duck_config.antennas:
                    self.antennas.stop()
            except Exception:                   # nor by an error in the program, which is told after the stand
                try:
                    self.stand()
                finally:
                    self.finish()
                raise
            self.finish()

        def upright(self):
            """Held legs do not keep it from going over: it is seen for a second more. Where that does not show it standing, the next command asks whether it fell."""
            c = self.controller
            if c is None or not c.powered:                   # in the arm's modes too: parking and reaching on the floor can tip it
                return True
            up, (seen, alive) = np.asarray(c.fall.reference if c.fall.reference is not None else (0.0, 0.0, 1.0), float), seen_lying(c, 1.0, time.sleep)
            return alive and all(float(v @ up) > np.cos(np.radians(FALL_DEG)) * float(np.linalg.norm(v) * np.linalg.norm(up)) for v in seen)

        def tell_the_end(self):
            c, hold = self.controller, False
            if c is not None and not c.powered:          # not switched on in this run, or switched off: what an earlier one left holding shows only here
                on = c.hwi.bus.read_each(c.hwi.ids, "Torque_Enable")
                hold = any(on.values()) or getattr(c.hwi.bus, "port_error", None) is not None
            if hold:
                heard("ended, and the servos hold, from before this start. To switch off, hold the robot by its body with one hand and press the stop with the other: the arm drops")
            elif c is None or not c.powered:
                heard("TURNING OFF")
            elif self.dark:
                heard("ended, for no servo answers: the stop is pressed, as a rule, or its lead is out. If you have not pressed it, they may still hold: hold the robot by its body with one hand and press the stop with the other now: the arm drops. "
                      "Then leave it pressed: the walk's command says when to release it. If the robot fell, look it over first (MAINTENANCE.md, After any fall)")
            elif c.hwi.missing or c.let_go or c.fall.fallen:
                heard("ended, and not every servo holds. Hold the robot by its body with one hand and press the stop with the other: the arm drops")
            else:
                heard("ended: every servo still holds the robot where it is. To switch off, hold it by its body with one hand and press the stop with the other: the arm drops")

        def see_faults(self):
            """Keep what this cycle shows that a person may repair before the next command."""
            c = self.controller
            quiet = {i for i, s in c.missed.items() if s >= SILENT_S - 1e-9}      # all of them: the stop or the supply, and no servo by itself
            gone = set() if c.dark_s or c.cut else (c.let_go if c.powered else set()) | (quiet & set(c.hwi.missing) if quiet < set(c.hwi.ids) else set())
            legs, blind = set(config.LEG_IDS.values()), "IMU fault" in str(c.feedback_fault)
            self.faults.update(dict.fromkeys(({"horn", "arm"} if legs & gone else set()) | ({"arm"} if gone - legs else set()) |
                                             ({"horn"} if c.leg_told or c.horn_moved else set()) | ({"soles"} if c.horn_moved else set()) |
                                             ({"body", "arm"} if blind or c.hwi.bus.port_error is not None else set()), True))      # mended inside the body, where the arm comes off for it
            if blind or "floor" in self.faults:          # it may have fallen, and nobody saw it; an IMU that is back has
                self.faults["floor"] = blind

        def mark_floor(self):
            """Written while it still stands, before it walks: if the battery or its plug ends the walk, nothing else is written, and the next command asks whether it fell."""
            if self.alone and not self.on_floor and self.brought_up is not None and self.controller.machine.mode == "walk":
                self.on_floor = True
                try:
                    self.brought_up.set_floor(WALK)
                except OSError as exc:
                    self.controller.say(f"not written down ({exc}): if its power goes while it walks, the next walk does not ask whether it fell")

        def file_faults(self):
            """Write that down, for the next command to ask."""
            if self.brought_up is None or self.faults == self.filed:
                return
            new, self.filed = dict(self.faults), dict(self.faults)
            try:
                self.brought_up.ask(*(k for k in new if k not in ("floor", "soles")))
                if "soles" in new and not self.brought_up.sent():
                    self.brought_up.data["sent"] = {"at": None, "to": 5}             # a look at the horns does not answer what the legs have read
                    self.brought_up.save()
                if "floor" in new:
                    if new["floor"]:
                        self.brought_up.set_floor(WALK)
                    elif not self.on_floor:              # that mark stays till this run has ended
                        self.brought_up.off_floor()
            except OSError as exc:
                self.controller.say(f"not written down ({exc}): after a repair, stages {1 if 'body' in new else 2} to 5 again")

        def stand(self):
            if self.controller is not None:
                to_a_stand(self.controller, self.once, heard)

    return SoDuckWalk


def upstream_rlwalk(scripts_dir=None, expect=UPSTREAM_SHA256):
    """The SO-Duck's RLWalk for the runtime whose scripts folder is given (default: the current folder)."""
    return subclass(load_upstream(Path.cwd() if scripts_dir is None else scripts_dir, expect))


def parser():
    import argparse
    home = os.path.expanduser("~")
    p = argparse.ArgumentParser(description="The SO-Duck's walking script: upstream's at c1876c5 with the SO-Duck's "
                                "hardware layer and controller. Run it from the scripts folder of upstream's runtime.")
    p.add_argument("--onnx_model_path", type=str, required=True)
    p.add_argument("--duck_config_path", type=str, default=f"{home}/duck_config.json")
    p.add_argument("-a", "--action_scale", type=float, default=0.25)
    p.add_argument("-p", type=int, default=30)
    p.add_argument("-i", type=int, default=0)
    p.add_argument("-d", type=int, default=0)
    p.add_argument("-c", "--control_freq", type=int, default=50)
    p.add_argument("--pitch_bias", type=float, default=0, help="deg")
    p.add_argument("--save_obs", type=str, default=False, help="save the run's observations")
    p.add_argument("--replay_obs", type=str, default=None, help="replay recorded observations; no controller")
    p.add_argument("--cutoff_frequency", type=float, default=None)
    p.add_argument("--serial_port", help="the servo board; without one, the one that is plugged in")
    p.add_argument("--contract", help="the policy's contract file (soduck/policy.py); without one, <policy>.contract.json "
                                      "beside the policy file, or the program's own for the public policy")
    p.add_argument("--motions", default=str(DATA / "motions.json"))
    p.add_argument("--no-pad", action="store_true")
    p.add_argument("--record", help="save the controller's telemetry (JSON lines) at the end")
    p.add_argument("--hours", help="the count of hours walked between inspections (MAINTENANCE.md); "
                                    "~/soduck_hours.json without one")
    return p


def main(rlwalk=None, argv=None, halt=None):
    args = parser().parse_args(argv)
    rlwalk = rlwalk or upstream_rlwalk()
    scripts = Path(sys.modules["soduck_upstream_walk"].__file__).resolve().parent
    if Path.cwd().resolve() != scripts:
        print(f"run this from {scripts}: upstream's script reads its gait file and the IMU's calibration from there")
        return 2
    try:
        contract = policy.load(args.onnx_model_path, args.contract)
        if args.replay_obs is None:
            policy.load_cleared(args.onnx_model_path, contract)
    except policy.Refused as exc:
        print(exc)
        return 2
    if args.replay_obs is None:
        why = not_brought_up(RECORD)
        if why is not None:
            print(f"not walking: {why}")
            return 2
        try:
            args.serial_port = args.serial_port or bus.find_port()
            bus.open_serial(args.serial_port).close()
        except (ValueError, ImportError, OSError) as exc:
            print(f"not walking: {exc}" + (". Another command may have the servo board: end it, or press the stop, then run this again" if isinstance(exc, OSError) else ""))
            return 2
    with steady():
        return _walk(rlwalk, args, halt)


def _walk(rlwalk, args, halt):
    walker = rlwalk(args.onnx_model_path, duck_config_path=args.duck_config_path, action_scale=args.action_scale,
                    pid=[args.p, args.i, args.d], control_freq=args.control_freq, pitch_bias=args.pitch_bias,
                    save_obs=args.save_obs, replay_obs=args.replay_obs, cutoff_frequency=args.cutoff_frequency,
                    serial_port=args.serial_port or "/dev/ttyACM0", contract=args.contract,
                    soduck={"motions": args.motions, "no_pad": args.no_pad,
                            "record": args.record, "hours": args.hours})
    if args.replay_obs is None:
        walker.brought_up, walker.alone = Progress(RECORD, program_digest()), True
    from .cli import _end_as_by_hand
    _end_as_by_hand()                                    # a lost ssh ends it as Ctrl-C does
    walker.run()
    if hot := heat():
        heard(hot)
    if walker.halted:
        (halt or _halt)()
    return 0


def heat(shell=None):
    """What a walk's end says if the Pi has slowed itself down for its warmth since it was switched on. In stage 1 a minute was looked at, and a closed body warms up for longer."""
    from .stage_pi import NO_THROTTLE, temperature
    try:
        if shell is None:
            text = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=5, check=False).stdout
        else:
            text = shell()
        flags = re.search(r"0x([0-9a-fA-F]+)", text)
        if flags and int(flags[1], 16) & NO_THROTTLE:
            return (f"the Pi slowed itself down because it was hot; it is at {temperature():.0f} C now. Let the Duck cool down, switched off, for half an hour. "
                    "If it comes again: the heatsink on the Pi (MAINTENANCE.md, Inside the body)")
    except (OSError, ValueError, subprocess.SubprocessError):
        pass
    return None


def _halt():
    """B held in Park: torque is off with the finger on the pad; halt the Pi (BUILD_PLAN section 9)."""
    for command in (["sudo", "-n", "shutdown", "-h", "now"], ["systemctl", "poweroff"]):      # -n: a password asked for here would wait unseen
        try:
            if subprocess.run(command, check=False).returncode == 0:
                return
        except OSError:
            pass
    heard("the Pi does not switch itself off: wait a minute, then switch the power off")


if __name__ == "__main__":
    sys.exit(main())
