"""The gamepad driver: device, conditioning, intents and link watch (DESIGN 7.10, BUILD_PLAN section 9).

Each layer is testable without a controller: Device is the only part that touches pygame,
and it produces Samples; everything after it is pure.

Upstream facts used (Open_Duck_Mini_Runtime at c1876c5, xbox_controller.py): the axis,
button and hat indices of the default table below; sticks read with their sign flipped;
triggers scaled from -1..1 to 0..1 with a threshold of 0.1; walking ranges X +/-0.15 m/s,
Y +/-0.2 m/s, yaw +/-1.0 rad/s; the thread runs at 20 Hz.
"""

import json
import threading
import time
from dataclasses import dataclass, field

DEFAULT_MAP = {
    "axes": {"left_x": 0, "left_y": 1, "right_x": 2, "right_y": 3, "right_trigger": 4, "left_trigger": 5},
    "buttons": {"A": 0, "B": 1, "X": 3, "Y": 4, "LB": 6, "RB": 7},
    "hat": 0,
}
X_RANGE, Y_RANGE, YAW_RANGE = (-0.15, 0.15), (-0.2, 0.2), (-1.0, 1.0)     # upstream's; a policy's clearance may narrow them (policy.Cleared)
DEAD_ZONE = 0.15               # (call) of a stick's way: the springs of a used pad leave it up to so far off its centre
TRIGGER_THRESHOLD = 0.1
LOCKOUT_S = 0.2
HOLD_S = 1.0
STALE_S = 0.3
STICKS = ("left_x", "left_y", "right_x", "right_y")
FULL = 0.98                    # a stick against its rim reads its end value steadily, link or no link
DEVICE_HZ = 20


@dataclass
class Sample:
    t: float
    axes: dict
    buttons: dict
    hat: tuple
    connected: bool = True
    changed_t: float = None        # when a control last read differently; None: not kept


# ------------------------------------------------------------------ layer 1: device
def happened(pygame, pad):
    """Whether this very pad went away since the last look, and which of its buttons went down in it: a quick tap is over before the next one. Counting them does not say so: one that comes back over Bluetooth can be there
    before its old self is dropped, and the old one goes on answering, its sticks centred and no button pressed. Reading the
    events also keeps their queue from filling up, after which SDL would tell of nothing more."""
    own = [e for e in pygame.event.get() if pad is not None and getattr(e, "instance_id", None) == pad.get_instance_id()]
    return any(e.type == pygame.JOYDEVICEREMOVED for e in own), {e.button for e in own if e.type == pygame.JOYBUTTONDOWN}


class Device:
    """Reads the controller through pygame on its own thread and keeps the latest Sample."""

    def __init__(self, mapping=None, index=0, name=None):
        """name: the pad that the mapping is of, if that is known (stage 1). Another one may count its sticks the other way, so it is not listened to."""
        self.mapping = mapping or DEFAULT_MAP
        self.stranger = None          # the name of such another one, while it is there
        self.index = index
        self.latest = None
        self._stop = threading.Event()
        self._thread = None
        self.name, self.learned = name, name                 # without a learned one, that of the pad that is open
        self._rumble_s = 0.0
        self._last, self._changed_t = None, None
        self.can_rumble = None        # unknown until tried: pygame 2.0.2+ and a pad and driver that rumble

    def rumble(self, seconds=0.25):
        """A short buzz for a refusal (DESIGN 7.10). The device's thread does it, as SDL wants the
        pad used from the thread that opened it. Without rumble nothing happens; stage 1 records which."""
        self._rumble_s = seconds

    @staticmethod
    def load_map(path):
        with open(path, encoding="utf-8") as f:
            return json.load(f)

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(1.0)

    def _run(self):
        import pygame
        pygame.init()
        pygame.joystick.init()
        pad = None
        while not self._stop.is_set():
            tapped = set()
            try:
                gone, tapped = happened(pygame, pad)
                if gone or pygame.joystick.get_count() <= self.index:
                    pad = None                   # a pad that went away may still answer, with its last values or zeros
                    self.stranger = None
                elif pad is None or not pad.get_init():
                    pad = pygame.joystick.Joystick(self.index)
                    pad.init()
                    now = pad.get_name()
                    self.name = self.learned or now
                    self.stranger = None if now == self.name else now
                    if self.stranger is not None:
                        pad = None
            except pygame.error:                 # it is there and does not open yet: at the next look
                pad = None
            if pad is not None and self._rumble_s:
                try:
                    self.can_rumble = bool(pad.rumble(0.6, 0.6, int(1000 * self._rumble_s)))
                except (AttributeError, pygame.error):
                    self.can_rumble = False
                self._rumble_s = 0.0
            m, now, seen = self.mapping, time.monotonic(), None
            if pad is not None:
                try:
                    seen = ({k: pad.get_axis(i) for k, i in m["axes"].items()}, {k: bool(pad.get_button(i)) or i in tapped for k, i in m["buttons"].items()},
                            tuple(pad.get_hat(m["hat"])))
                except pygame.error:             # it went in this moment, or another one is there that lacks a control: no link, and the thread
                    pad = None                   # goes on, or the link would never come back
            if seen is None:
                self.latest = Sample(now, {}, {}, (0, 0), connected=False)
            else:
                if seen != self._last:
                    self._last, self._changed_t = seen, now
                self.latest = Sample(now, *seen, changed_t=self._changed_t)
            time.sleep(1 / DEVICE_HZ)


def identify(seconds=30):
    """Print the index of every control as it is used, so the mapping file can be corrected (stage 1)."""
    import pygame
    pygame.init()
    pygame.joystick.init()
    if not pygame.joystick.get_count():
        print("no controller found")
        return
    pad = pygame.joystick.Joystick(0)
    pad.init()
    print(f"{pad.get_name()}: {pad.get_numaxes()} axes, {pad.get_numbuttons()} buttons, {pad.get_numhats()} hats")
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        for event in pygame.event.get():
            if event.type == pygame.JOYAXISMOTION and abs(event.value) > 0.5:
                print(f"axis {event.axis}: {event.value:+.2f}")
            elif event.type == pygame.JOYBUTTONDOWN:
                print(f"button {event.button}")
            elif event.type == pygame.JOYHATMOTION:
                print(f"hat {event.hat}: {event.value}")
        time.sleep(0.02)


# ------------------------------------------------------------------ layer 2: conditioning
def dead_zone(value, zone=DEAD_ZONE):
    if abs(value) < zone:
        return 0.0
    return (abs(value) - zone) / (1 - zone) * (1 if value > 0 else -1)


@dataclass
class Controls:
    """Conditioned controls of one cycle. Sticks -1..1 with up and left positive, as upstream reads them."""
    t: float
    left_x: float = 0.0
    left_y: float = 0.0
    right_x: float = 0.0
    right_y: float = 0.0
    left_trigger: float = 0.0
    right_trigger: float = 0.0
    hat: tuple = (0, 0)
    held: set = field(default_factory=set)        # buttons down now (LB is used held)
    presses: list = field(default_factory=list)   # "A", "B", ..., "A_hold", "Y_hold", "hat_up", ...
    triggers_ready: bool = False
    connected: bool = True

    def sticks_centred(self):
        return not any((self.left_x, self.left_y, self.right_x, self.right_y))

    def hands_off(self):
        """Nothing is held over that would move the arm: the sticks, the d-pad and the triggers."""
        return self.sticks_centred() and not any((self.left_trigger, self.right_trigger, *self.hat))


class Conditioner:
    """Samples -> Controls: dead zones, triggers 0..1, press and hold events with upstream's lock-out."""

    def __init__(self):
        self.down_since = {}
        self.last_event = {}
        self.hold_fired = set()
        self.last_hat = (0, 0)
        self.trigger_seen_at_rest = {"left_trigger": False, "right_trigger": False}

    def __call__(self, s):
        c = Controls(t=s.t, connected=s.connected)
        if not s.connected:
            return c
        a = s.axes
        c.left_x, c.left_y = dead_zone(-a.get("left_x", 0.0)), dead_zone(-a.get("left_y", 0.0))
        c.right_x, c.right_y = dead_zone(-a.get("right_x", 0.0)), dead_zone(-a.get("right_y", 0.0))
        for name in ("left_trigger", "right_trigger"):
            v = round((a.get(name, -1.0) + 1) / 2, 3)
            v = 0.0 if v < TRIGGER_THRESHOLD else v
            if v == 0.0:
                self.trigger_seen_at_rest[name] = True
            setattr(c, name, v if self.trigger_seen_at_rest[name] else 0.0)
        c.triggers_ready = all(self.trigger_seen_at_rest.values())
        c.hat = s.hat
        if s.hat != self.last_hat:
            names = {(0, 1): "hat_up", (0, -1): "hat_down", (-1, 0): "hat_left", (1, 0): "hat_right"}
            if s.hat in names:
                c.presses.append(names[s.hat])
            self.last_hat = s.hat
        for name, down in s.buttons.items():
            was = name in self.down_since
            if down:
                c.held.add(name)
                if not was:
                    self.down_since[name] = s.t
                    if name in ("B", "X", "RB") and s.t - self.last_event.get(name, -9) >= LOCKOUT_S:
                        c.presses.append(name)           # these act the moment they go down
                        self.last_event[name] = s.t
                elif name in ("A", "Y") and name not in self.hold_fired and s.t - self.down_since[name] >= HOLD_S:
                    c.presses.append(name + "_hold")
                    self.hold_fired.add(name)
                elif name == "B" and name not in self.hold_fired and s.t - self.down_since[name] >= HOLD_S:
                    c.presses.append("B_hold")
                    self.hold_fired.add(name)
            elif was:
                started = self.down_since.pop(name)
                fired = name in self.hold_fired
                self.hold_fired.discard(name)
                if name in ("A", "B", "Y") and not fired and s.t - started >= HOLD_S:
                    c.presses.append(name + "_hold")     # let go between two looks, just as the second was full
                elif name in ("A", "Y") and not fired and s.t - self.last_event.get(name, -9) >= LOCKOUT_S:
                    c.presses.append(name)               # A and Y act on release, if released within the second
                    self.last_event[name] = s.t
        return c


# ------------------------------------------------------------------ layer 4: link watch
class LinkWatch:
    """Lost when no fresh sample for STALE_S or the device is gone. Restored only by centred sticks and A.

    frozen_s: a radio that is gone may go on giving the last values until the system notices. Where stage 1 found that a
    thumb never holds a stick to exactly one value for so long, a stick held over with no change for frozen_s is lost too."""

    def __init__(self, frozen_s=None):
        self.lost, self.frozen_s = False, frozen_s

    def fresh(self, sample, now):
        if sample is None or not sample.connected or not now - sample.t <= STALE_S:
            return False
        if self.frozen_s is None or sample.changed_t is None:
            return True
        over = any(DEAD_ZONE <= abs(v) < FULL for k, v in sample.axes.items() if k in STICKS)
        return not over or now - sample.changed_t <= self.frozen_s

    def update(self, sample, now):
        if not self.fresh(sample, now):
            self.lost = True
        return self.lost

    @staticmethod
    def at_rim(sample):
        """A stick against its rim: it reads the same with the link and without, so a loss shows only when the system tells."""
        return sample is not None and any(abs(v) >= FULL for k, v in sample.axes.items() if k in STICKS)

    def try_restore(self, controls):
        if self.lost and controls.connected and controls.sticks_centred() and "A" in controls.presses:
            self.lost = False
            return True
        return False


# ------------------------------------------------------------------ layer 3: intents
@dataclass
class Intent:
    kind: str                  # walk, jog, jaw, jaw_rate, mode, select, go, pause, stop, park, unpark, start, shutdown, carry, none
    value: object = None
    why: str = ""


def _scale(v, rng):
    return v * (abs(rng[1]) if v >= 0 else abs(rng[0]))


def intents(mode, c, arm_mode="free", idle=False, limits=None):
    """Pure: the mode ("walk", "arm", "park", "idle"), the conditioned controls -> a list of Intents.

    limits: what the policy was cleared for (policy.Cleared); full sticks give its limits.
    arm_mode: "free" (the sticks jog the gripper) or "stored" (stored motions)."""
    out = []
    p = c.presses
    if mode == "idle":
        if "A_hold" in p:
            out.append(Intent("start"))
        elif any(k in p for k in ("A", "B", "X", "Y", "Y_hold", "RB")):
            out.append(Intent("none"))
        return out
    if mode == "park":
        if "B_hold" in p:
            out.append(Intent("shutdown"))
        if "Y_hold" in p:
            out.append(Intent("unpark"))
        for k in ("A", "X", "RB", "Y"):
            if k in p:
                out.append(Intent("none", why=f"{k} does nothing in Park"))
        return out
    if "B" in p or "A_hold" in p:                # the stop wins over everything else in the cycle. An A that is pressed firmly means one too
        return [Intent("stop")] + [Intent("sound")] * (mode == "walk" and "B" in p)
    if "Y_hold" in p:
        out.append(Intent("park"))
    if mode == "walk":
        x, y, yaw = (X_RANGE, Y_RANGE, YAW_RANGE) if limits is None else (limits.x, limits.y, limits.yaw)
        out.append(Intent("walk", (_scale(c.left_y, x), _scale(c.left_x, y), _scale(c.right_x, yaw),
                                   "LB" in c.held and (limits is None or limits.fast_gait))))
        if "A" in p:
            out.append(Intent("pause"))
        if "Y" in p:
            out.append(Intent("mode", "arm"))
        if "hat_left" in p or "hat_right" in p:
            out.append(Intent("carry", -1 if "hat_left" in p else 1))
        if "hat_up" in p or "hat_down" in p:
            out.append(Intent("gait_trim", 1 if "hat_up" in p else -1))
        if "X" in p:
            out.append(Intent("none", why="the jaw stays open while walking (decision 3)"))
        if "RB" in p:
            out.append(Intent("projector"))
        return out
    # arm
    if "RB" in p:
        out.append(Intent("arm_mode", "stored" if arm_mode == "free" else "free"))
    if "Y" in p:
        out.append(Intent("mode", "walk"))
    if "X" in p:
        out.append(Intent("jaw", "toggle"))
    if c.triggers_ready and (c.left_trigger > 0) != (c.right_trigger > 0):
        out.append(Intent("jaw_rate", c.right_trigger - c.left_trigger))
    if arm_mode == "free":
        fine = 0.3 if "LB" in c.held else 1.0
        tilt = (1 if c.hat[1] > 0 else -1 if c.hat[1] < 0 else 0)
        roll = (1 if c.hat[0] > 0 else -1 if c.hat[0] < 0 else 0)
        out.append(Intent("jog", {"move": (c.left_y * fine, c.left_x * fine, c.right_y * fine),
                                  "turn": (roll * fine, tilt * fine, c.right_x * fine)}))
        if "A" in p:
            out.append(Intent("pause"))
    else:
        if "hat_left" in p or "hat_right" in p:
            out.append(Intent("select", -1 if "hat_left" in p else 1))
        if "A" in p:
            out.append(Intent("go"))
    return out
