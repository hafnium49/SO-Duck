"""Modes and their switches: Idle, Walk, Arm and Park (DESIGN 7.5, 7.6, 7.10; BUILD_PLAN section 9).

ModeMachine.cycle() takes the cycle's intents and the robot's status and returns what to do:
the walking command (None when the policy is off), and, when the legs are held, the pose of all
sixteen joints (ten legs, then six arm joints, as the study stores them) and the jaw. It never
touches hardware, so every rule here is tested without a robot.

Every stored posture moves the legs too: the study solves legs and arm together with both feet
planted. So stored motions are paths of sixteen angles, from the hub and back.

Rules, each from the design:
- Nothing moves at boot. Start (A held) is accepted only with every start check passed and the
  arm on the pad (the legs are held where they are) or the whole robot at the hub.
- Walk -> Arm (Y): only standing still with the feet within tolerance of the set's anchors. The
  legs are held, then the robot settles from where it stopped to the hub. That settle is what the
  feet tolerance of DESIGN 7.6 covers; the tolerance is confirmed in bring-up.
- Arm -> Walk (Y): only in the walking stance, with the jaw open; the robot goes back to the hub
  first, and walking starts paused.
- Park (Y held) from anywhere. From Walk: command zero, wait until standing still, hold the legs
  where they are, then the park motion's arm path with the legs unchanged (DESIGN 7.6: one park
  motion, checked over the whole spread of foot positions the policy stops in). From Arm: back
  to the hub, then park. Once parked the legs stay where they were.
- The jaw is closed on the way to the pad, on it, and on the way back. The study checked the park
  path with the jaw closed, and at the pad a jaw opened by 5 to 75 degrees runs into the shoulder
  mount (spikes/handoff/REPORT.md). So parking closes the jaw (from Walk, once standing still) and
  starts the park path only when the jaw reads closed; an object in the gripper stops it there.
  A start in Park needs the jaw read closed, and the triggers do nothing in Park.
- Park + B held: torque off with the finger on the pad, then halt. Y held: back out of Park.
- B in Arm stops and holds. A lost link: walking command zero and paused, a moving arm holds, nothing
  new starts. The link is restored by centred sticks and A (gamepad.LinkWatch); that A then acts
  as A does in the mode, so it resumes what was paused.
- After any mode switch the sticks do nothing until both have been centred.
- Battery: below the first threshold no new reach starts; below the second, in Arm the robot
  returns to the hub and parks; in Walk the program warns.
- A dead IMU: no walking.
"""

import math
from dataclasses import dataclass, field

import numpy as np

from .motions import Motion, Player, can_start

LEGS = slice(0, 10)
ARM = slice(10, 16)
STILL = (0.0, 0.0, 0.0, False)
JAW_CLOSED_TOLERANCE = math.radians(3.0)   # the jaw counts as closed within this of jaw_closed


@dataclass
class Status:
    start_checks_ok: bool = True
    standing_still: bool = True
    feet_in_tolerance: bool = True
    stance: str = "walking"             # "walking" or "study"
    link_lost: bool = False
    sticks_centred: bool = True
    battery: str = "ok"                 # "ok", "low", "critical"
    imu_ok: bool = True
    present: np.ndarray = None          # sixteen joints, rad: ten legs then six arm
    jaw_open: bool = True               # the jaw reads open
    jaw: float = None                   # the jaw's angle read from its servo, rad; None until read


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


def _near(present, posture):
    return present is not None and can_start(present, Motion([posture, posture]))


def _arm_near(present, posture):
    return present is not None and can_start(present[ARM], Motion([posture[ARM], posture[ARM]]))


class ModeMachine:
    """library: name -> Motion over sixteen joints. 'hub_to_park' and 'hub_to_<target>' start at the hub.
    hub, park: sixteen-joint postures. jaw_open, jaw_closed: jaw angles, rad."""

    def __init__(self, library, hub, park, jaw_open=0.9, jaw_closed=0.0):
        self.library = dict(library)
        self.hub = np.asarray(hub, float)
        self.park = np.asarray(park, float)
        self.mode = "idle"
        self.arm_mode = "free"
        self.player = Player()
        self.after = None
        self.targets = sorted(k[len("hub_to_"):] for k in self.library if k.startswith("hub_to_") and k != "hub_to_park")
        self.selected = 0
        self.paused = False
        self.parking = False
        self.park_path = None
        self.need_centre = False
        self.jaw_open, self.jaw_closed = jaw_open, jaw_closed
        self.jaw = jaw_closed            # not sent until Start: nothing moves at boot
        self.jaw_held_closed = False     # from parking until the arm is back at the hub
        self.hold = self.hub.copy()
        self.jog = None                  # callable(jog_value, status) -> (sixteen-joint target, refusal or None)

    # ---------------------------------------------------------------- helpers
    def _say(self, out, text, rumble=False):
        out.messages.append(text)
        out.rumble = out.rumble or rumble

    def _jaw_reads_closed(self, status):
        return status.jaw is not None and abs(status.jaw - self.jaw_closed) <= JAW_CLOSED_TOLERANCE

    def _start(self, motion, status, out, after=None):
        try:
            self.player.start(motion, status.present)
        except ValueError as e:
            self._say(out, str(e), True)
            return False
        self.mode, self.after = "moving", after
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
        path = motion.postures.copy()
        path[:, LEGS] = present[LEGS]
        return Motion(path, name="park, legs where they stopped")

    def _back_to_hub(self, status, out, after=None):
        """None if already at the hub; otherwise start the way back and return whether it started.
        The way back is the stored motion whose end the robot is at, run backwards, or, with the arm
        at the carry posture and the feet in tolerance, a settle of the legs to the hub's."""
        if _near(status.present, self.hub):
            return None
        for motion in self.library.values():
            if _near(status.present, motion.postures[-1]):
                return self._start(motion.reversed(), status, out, after)
        if _arm_near(status.present, self.hub) and status.feet_in_tolerance:
            return self._start(Motion([status.present, self.hub], name="settle at the hub"), status, out, after)
        self._say(out, "no checked path back to the hub from here: jog back, or stop", True)
        return False

    def _start_park(self, status, out):
        motion = self._park_motion(status.present)
        if motion is None:
            self._say(out, "no checked path to the pad", True)
            return False
        if self._start(motion, status, out, after="park"):
            self.park_path = motion
            return True
        return False

    def _moving(self, status, out):
        out.pose = self.player.step()
        if self.player.done:
            self.hold = self.player.motion.postures[-1].copy()
            self.player.stop()
            after, self.after = self.after, None
            self.mode = "arm"
            if after == "walk":
                self.mode, self.paused = "walk", True
                self._say(out, "Walk mode, paused: press A to walk")
            elif after == "park":
                self.mode, self.parking = "park", False
                self._say(out, "parked")
            # after == "park_from_hub": back at the hub with self.parking still set, so the next
            # cycle's _to_park starts the park path there, once the jaw reads closed.
        return out

    # ---------------------------------------------------------------- one cycle
    def cycle(self, intents, status):
        before = self.mode
        out = self._cycle(intents, status)
        if self.mode != before and self.mode != "moving":
            self.need_centre = True
        return out

    def _cycle(self, intents, status):
        out = Output(jaw=self.jaw)
        if status.sticks_centred:
            self.need_centre = False
        if self.need_centre:
            intents = [i for i in intents if i.kind not in ("walk", "jog")]
        kinds = {i.kind: i for i in intents}

        if status.link_lost:
            if self.mode == "walk":
                self.paused = True
                out.walk, out.paused, out.arm = STILL, True, self.hub[ARM].copy()
            else:
                self.player.hold()
                out.pose = self.player.step() if self.player.motion else self.hold
            self._say(out, "link lost: holding; centre both sticks and press A")
            return out

        if self.mode == "idle":
            out.jaw = None                       # nothing moves at boot
            if "start" in kinds:
                if not status.start_checks_ok:
                    self._say(out, "start refused: a start check failed", True)
                elif _arm_near(status.present, self.park):
                    if not self._jaw_reads_closed(status):
                        self._say(out, "start refused: close the jaw by hand first (on the pad an open jaw meets the mount)", True)
                        return out
                    self.mode, self.hold = "park", np.r_[status.present[LEGS], self.park[ARM]]
                    out.jaw = self.jaw = self.jaw_closed
                    self.jaw_held_closed = True
                    self._say(out, "started in Park")
                elif _near(status.present, self.hub):
                    self.mode, self.hold = "arm", self.hub.copy()
                    out.jaw = self.jaw = status.jaw if status.jaw is not None else self.jaw_closed
                    self._say(out, "started in Arm at the hub")
                else:
                    self._say(out, "start refused: put the arm on its pad by hand first", True)
            return out

        if "park" in kinds and self.mode != "park" and not self.parking:
            self.parking = True
            self._say(out, "parking")
        if self.parking and "stop" in kinds and self.mode == "arm":
            self.parking = False                 # B ends a park still waiting for the jaw; the arm holds
            self._say(out, "parking cancelled")
        if self.parking:
            return self._to_park(status, out)

        if self.mode == "park":
            out.pose = self.hold
            out.jaw = self.jaw = self.jaw_closed     # closed on the pad and on the way back to the hub
            if "shutdown" in kinds:
                out.torque_off = out.halt = True
                self._say(out, "torque off with the finger on the pad; halting")
            elif "unpark" in kinds:
                path = self.park_path if self.park_path is not None and _near(status.present, self.park_path.postures[-1]) \
                    else self._park_motion(status.present)
                if path is None:
                    self._say(out, "no checked path from the pad", True)
                elif self._start(path.reversed(), status, out, after="arm"):
                    out.pose = self.player.step()
            return out
        if self.mode == "walk":
            return self._walk(kinds, status, out)
        return self._arm(kinds, status, out)

    def _walk(self, kinds, status, out):
        out.arm = self.hub[ARM].copy()
        out.jaw = self.jaw = self.jaw_open
        if not status.imu_ok:
            out.walk, out.paused = STILL, True
            self._say(out, "IMU not working: not walking", True)
            return out
        if "pause" in kinds:
            self.paused = not self.paused
        cmd = kinds["walk"].value if "walk" in kinds else STILL
        out.walk = STILL if self.paused else cmd
        out.paused = self.paused
        if status.battery == "critical":
            self._say(out, "battery critical: stop and park (hold Y)", True)
        if "mode" in kinds and kinds["mode"].value == "arm":
            if not (status.standing_still and status.feet_in_tolerance):
                self._say(out, "not standing still with the feet in place: staying in Walk", True)
                return out
            self.arm_mode = "free"
            out.walk, out.arm = None, None
            if _near(status.present, self.hub):
                self.mode, self.hold = "arm", self.hub.copy()
                out.pose = self.hold.copy()
            elif self._start(Motion([status.present, self.hub], name="settle at the hub"), status, out, after="arm"):
                out.pose = self.player.step()
            else:
                self.mode, self.hold = "arm", status.present.copy()
                out.pose = self.hold.copy()
            self._say(out, "Arm mode: legs held")
        return out

    def _arm(self, kinds, status, out):
        if "stop" in kinds:
            self.player.stop()
            self.after = None
            self.mode = "arm"
            if status.present is not None:
                self.hold = status.present.copy()
            out.pose = self.hold
            self._say(out, "stopped: holding")
            return out
        if self.jaw_held_closed and self.mode != "moving" and _arm_near(status.present, self.hub):
            self.jaw_held_closed = False         # back at the hub from the pad: the jaw is free again
        if self.jaw_held_closed:
            self.jaw = self.jaw_closed
        else:
            if "jaw" in kinds:
                self.jaw = self.jaw_closed if abs(self.jaw - self.jaw_open) < abs(self.jaw - self.jaw_closed) else self.jaw_open
            if "jaw_rate" in kinds:
                towards_closed = np.sign(self.jaw_closed - self.jaw_open)
                self.jaw = float(np.clip(self.jaw + 0.02 * kinds["jaw_rate"].value * towards_closed,
                                         min(self.jaw_open, self.jaw_closed), max(self.jaw_open, self.jaw_closed)))
        out.jaw = self.jaw
        if self.mode == "moving":
            if "pause" in kinds or "go" in kinds:
                (self.player.resume if self.player.paused else self.player.hold)()
            return self._moving(status, out)
        if status.battery == "critical":
            self.parking = True
            self._say(out, "battery critical: parking")
            return self._to_park(status, out)
        if "arm_mode" in kinds:
            self.arm_mode = kinds["arm_mode"].value
            self._say(out, f"arm: {self.arm_mode}")
        if "mode" in kinds and kinds["mode"].value == "walk":
            if status.stance != "walking":
                self._say(out, "Walk only from the walking stance: lift the robot off the template", True)
            elif not status.jaw_open:
                self._say(out, "open the jaw before walking", True)
            elif self._back_to_hub(status, out, after="walk") is None:
                self.mode, self.paused = "walk", True
                self._say(out, "Walk mode, paused")
                out.walk, out.paused, out.arm = STILL, True, self.hub[ARM].copy()
                return out
            out.pose = self.player.step() if self.mode == "moving" else self.hold
            return out
        if self.arm_mode == "stored":
            if "select" in kinds and self.targets:
                self.selected = (self.selected + kinds["select"].value) % len(self.targets)
                self._say(out, f"selected {self.targets[self.selected]}")
            if "go" in kinds and self.targets:
                if _near(status.present, self.hub):
                    self._run("hub_to_" + self.targets[self.selected], status, out)
                elif self._back_to_hub(status, out):
                    self._say(out, "back to the hub first: press A again there")
            out.pose = self.player.step() if self.mode == "moving" else self.hold
            return out
        jog = kinds.get("jog")
        if jog is not None and (any(jog.value["move"]) or any(jog.value["turn"])):
            if status.battery != "ok":
                self._say(out, "battery low: no new reach", True)
            elif self.jog is not None:
                target, refused = self.jog(jog.value, status)
                if refused:
                    self._say(out, refused, True)
                self.hold = target
        out.pose = self.hold
        return out

    def _to_park(self, status, out):
        if self.mode == "walk":
            out.walk, out.paused, out.arm = STILL, False, self.hub[ARM].copy()
            out.jaw = self.jaw = self.jaw_open    # open while walking (decision 3)
            if status.standing_still:
                out.walk, out.arm = None, None
                self.hold = status.present.copy()
                self.mode = "arm"
                out.jaw = self.jaw = self.jaw_closed
                self.jaw_held_closed = True
                out.pose = self.hold
                self._say(out, "standing still: legs held, closing the jaw to park")
            return out
        if self.mode == "park":
            self.parking = False
            out.pose = self.hold
            return out
        out.jaw = self.jaw = self.jaw_closed     # the stored paths were checked with the jaw closed
        self.jaw_held_closed = True
        if self.mode == "moving":
            return self._moving(status, out)
        if _near(status.present, self.hub) or _arm_near(status.present, self.hub):
            if not self._jaw_reads_closed(status):
                out.pose = self.hold
                self._say(out, "parking: waiting for the jaw to close (empty the gripper)")
                return out
            started = self._start_park(status, out)
        else:
            started = self._back_to_hub(status, out, after="park_from_hub")
        if started:
            out.pose = self.player.step()
        else:
            self.parking = False
            out.pose = self.hold
        return out
