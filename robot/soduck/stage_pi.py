"""Stage 1: the Pi in the body, its servos without power (BRINGUP.md).

robot/stage.sh runs the first half from the owner's PC, because it is about the card: the seller's program stopped, the card
copied and the copy read to its end, the program put beside the seller's, the old start at boot switched off, the second
network. It leaves what it found in pc.json, and `pc` below holds it against its criteria. The rest runs here, on the Pi.

What a person does: tip the robot three ways, press each sole, use each control of the gamepad once, take its batteries out
and put them back.
"""

import itertools
import json
import math
import os
import pickle
import re
import statistics
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

from . import config
from . import feetech as ft
from . import gamepad as gp
from .stage import Step, Stop

CLOSED = "Press the stop, so that no servo has power"
IMU_DO = "With the battery disconnected, press the Pi's expansion board onto its header (MAINTENANCE.md, Inside the body)"
MEMORY_MB = 60.0                        # (call) free with everything loaded, on a 512 MB Pi
TELEMETRY_MB = 40                       # what the last two minutes of every reading take (controller.Recorder)
HOTTEST_C = 80.0                        # the Pi slows itself down from here
PACE = 50.0                             # (call) % of the minute's cycles, its loading included: less is no load test
BUSY_S = 60.0
WEAK = "Fit the 5 V regulator of the next rating that the builder names (MAINTENANCE.md, Inside the body)"
STRAIN_S = 20.0                         # (call) every core busy: more than the program ever asks of the 5 V regulator
TURN_MS, TURN_S = 18.0, 30.0            # what stage 5's 25 ms leaves beside reading and writing, 7 at most (spikes/bus_timing); s of the made-up robot's time
GUARD_MS = 10.0                         # what a 20 ms loop leaves the guard beside the longest read and the write (spikes/bus_timing)
LOST_S = 0.3                            # DESIGN 7.10
STILL_S = 0.6                           # (call) and a stick that keeps one value: a radio has gaps of 0.3 to 0.4 s with nothing wrong, and 0.3 s more are 5 cm of walking
LATEST_S = 4 * LOST_S                    # (call) a link that is noticed later than this: some 15 cm of walking, at the robot's full speed, before it stops
REST_RAD_S = 0.1                         # (call) six degrees a second. The IMU's data sheet allows itself half of it; the policy is given it as it is
MISREAD_RAD_S, MISREAD_MS2 = 0.1, 1.0        # (call) at rest, a single reading so far from the median is no motion
TIP_MS2 = 1.7                           # 10 degrees of tilt
NO_THROTTLE = 0xE | 0xE0000             # vcgencmd get_throttled: slowed now, or since the start (the under-voltage bits do not work here)


# upstream's calibrate_imu.py, but for the compass: it waits for all four parts of the IMU, and beside the servos' magnets that one may never be
# content. The program reads the gyro and the accelerometer alone, so after a minute those two are enough
CALIBRATE = """
import time
import adafruit_bno055
from mini_bdx_runtime.raw_imu import Imu

begun = time.monotonic()


def content(imu):
    whole, gyro, accelerometer, compass = imu.calibration_status
    return gyro == accelerometer == 3 and (whole == compass == 3 or time.monotonic() - begun > 60.0)


adafruit_bno055.BNO055.calibrated = property(content)
Imu(50, calibrate=True, upside_down=False)
"""


# ------------------------------------------------------------------ the devices
class Pad:
    """The gamepad's raw controls by index. read(): (axes, buttons, hats), or None without a pad."""

    def __init__(self):
        import pygame
        self.pygame = pygame
        pygame.init()
        pygame.joystick.init()
        self.pad = None

    @property
    def name(self):
        return None if self.pad is None else self.pad.get_name()

    def read(self):
        pygame = self.pygame
        if gp.happened(pygame, self.pad)[0]:
            self.pad = None
        if not pygame.joystick.get_count():
            self.pad = None
            return None
        try:
            if self.pad is None:
                self.pad = pygame.joystick.Joystick(0)
                self.pad.init()
            p = self.pad
            return ([p.get_axis(i) for i in range(p.get_numaxes())], [bool(p.get_button(i)) for i in range(p.get_numbuttons())],
                    [tuple(p.get_hat(i)) for i in range(p.get_numhats())])
        except pygame.error:                             # it went in this moment
            self.pad = None
            return None

    def rumble(self):
        try:
            return bool(self.pad.rumble(0.6, 0.6, 400))
        except (AttributeError, self.pygame.error):
            return False


def devices(rig):
    """The IMU, the foot switches and the pad, through the fork's own copy of upstream's classes, as the walking script has them."""
    if rig.__dict__.get("devices"):
        return rig.devices
    import os
    import sys
    from .walk import imu_status, imu_vector, quiet
    scripts = Path(rig.scripts)
    sys.path.insert(0, str(scripts.parent / "mini_bdx_runtime"))
    os.chdir(scripts)                                    # upstream's Imu reads its calibration from here
    try:
        from mini_bdx_runtime.feet_contacts import FeetContacts
        from mini_bdx_runtime.raw_imu import Imu
        imu = quiet(Imu)(sampling_freq=config.LOOP_HZ, user_pitch_bias=0,
                         upside_down=bool(json.loads(rig.config.read_text(encoding="utf-8")).get("imu_upside_down", False)))
        feet = FeetContacts()
    except Exception as exc:
        raise Stop(f"the IMU or the foot switches do not open ({type(exc).__name__}: {exc})", IMU_DO) from None
    rig.wait(1.0)
    rig.devices = {"dropped": lambda: imu.dropped, "imu": lambda: imu_vector(imu.get_data()), "status": lambda: imu_status(imu),
                   "feet": lambda: tuple(bool(v) for v in feet.get()), "pad": Pad()}
    return rig.devices


def until(rig, seen, timeout_s, period_s=0.02):
    """The first value of seen() that is not None, or None after the time."""
    end = rig.clock() + timeout_s
    while rig.clock() < end:
        value = seen()
        if value is not None:
            return value
        rig.wait(period_s)
    return None


# ------------------------------------------------------------------ the steps
def pc(rig, sheet):
    """What stage.sh did from the PC. Every line of it must be there: a step that was not reached has not passed."""
    path = rig.folder / "pc.json"
    try:
        found = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise Stop(f"nothing recorded from the PC ({exc})", "Start the stage with bash robot/stage.sh 1") from None
    sheet.check("the card is copied to the PC and the copy reads to its end", found.get("copy") == "ok", found.get("copied", ""))
    sheet.check("nothing starts by itself any more", found.get("boot") == "ok", found.get("boot_seen", ""))
    sheet.note("the second network", found.get("network", "not asked"))


def silent(rig, sheet):
    answering = [i for i in config.ALL_IDS.values() if rig.bus().ping(i)]
    sheet.check("no servo has power", not answering, answering or "none answers", CLOSED)


def start_checks(rig, sheet):
    from .controller import start_checks as checks
    scripts = Path(rig.scripts)
    files = [("policy file", rig.policy), ("gait file", scripts / "polynomial_coefficients.pkl"),
             ("stored motions", Path(__file__).parent / "data" / "motions.json"), ("guard data", Path(__file__).parent / "data" / "guard_data.json")]
    for what, ok, text in checks(rig.bus(), files, [("servo board", rig.port), ("I2C", rig.i2c)]):
        if what in ("servos", "old head IDs"):
            continue                                     # without power none answers; stage 3 asks again
        sheet.check(what, ok, text.split(": ", 1)[1], "Run the same command again: it installs the program anew" if "file" in what or "data" in what else IMU_DO)


def passed_before(rig):
    """Which board the calibration on this card is of, or "" at the first stage 1: by its own record, or after a new card by the one that robot/stage.sh brings from the PC."""
    if any('"verdict": "PASS"' in p.read_text(encoding="utf-8") for p in rig.folder.glob("stage1_*.json")):
        return "of the last stage 1"
    try:
        known = json.loads((rig.record.parent / "so_duck_sitting" / "stages_from_pc.json").read_text(encoding="utf-8"))
        return "that this Duck came with, never replaced since" if known.get("passed") or known.get("void") else ""         # the card is a copy from before, with the first board's calibration
    except (OSError, ValueError, AttributeError):
        return ""


def imu_state(rig, sheet):
    calibration, another = Path(rig.scripts) / "imu_calib_data.pkl", rig.folder / "another_imu"
    if calibration.exists() and "imu" not in rig.done and not another.exists() and (board := passed_before(rig)):
        line = ""
        while line not in ("y", "yes", "n", "no"):
            line = rig.hold_ask(f"\n>>> Is the IMU's board still the one {board}? y: the same one. n: another one, or nobody knows: it is calibrated anew.\n    Type y or n, then press Enter.").strip().lower()
        if line[0] == "n":
            another.touch()              # until the new calibration is there: the program put on the Duck anew brings the old one back
    if another.exists():
        calibration.unlink(missing_ok=True)
    if not calibration.exists():
        rig.say("   there is no calibration of this IMU: it is made now")
        rig.ask("After Enter lift the robot by its body, with both hands, the tail first, and turn it slowly, over every side and then in a figure of eight, until this goes on.")
        code, text = rig.shell(*rig.python, "-c", CALIBRATE, timeout=300, cwd=str(rig.scripts))
        sheet.check("the IMU calibrated itself", calibration.exists(), text.strip().splitlines()[-1] if text.strip() else code,
                    "Turn it slower, and once in a figure of eight")
        another.unlink(missing_ok=True)
        rig.ask("Set it back on its stand.")
    ok, text = devices(rig)["status"]()
    sheet.check("the IMU works and reports no error", ok, text.replace("IMU status: ", ""), IMU_DO)


def at_rest(rig, imu, count):
    """Readings one after the other of now: upstream's reader hands over first what it took when it was last asked, before the person's Enter."""
    seen = []
    until(rig, lambda: (imu(), None)[1], 0.3)
    for _ in range(count):
        seen.append(imu())
        rig.wait(config.LOOP_S)
    return np.array(seen)


def tilt(rig, name, axis, sign, how, sheet):
    imu = devices(rig)["imu"]
    level = np.median(at_rest(rig, imu, 10), axis=0)
    rig.say(f"\n>>> {how}, by about 20 degrees, and hold it there. No Enter needed.")
    turned = [level[3:] / np.linalg.norm(level[3:]), rig.clock()]        # gravity in the trunk as the gyro alone tells it
    last = deque(maxlen=10)                              # over a fifth of a second: upstream's reader gives its last reading again until there is a new one

    def over():
        v, now = imu(), rig.clock()
        if v is not None:
            turned[0] = turned[0] - (now - turned[1]) * np.cross(v[:3] - level[:3], turned[0])
            turned[1] = now
            last.append(v)
        return True if len(last) == last.maxlen and abs(np.median(last, axis=0)[3 + axis] - level[3 + axis]) > TIP_MS2 else None

    if until(rig, over, 60.0) is None:
        raise Stop(f"{name}: the IMU showed no tilt", "Tip it further. If it repeats: " + IMU_DO.lower())
    until(rig, lambda: (over(), None)[1], 0.5)
    v = np.median(last, axis=0)
    other = 1 - axis
    change = v[3:5] - level[3:5]
    sheet.check(f"{name} reads as {name}", bool(sign * change[axis] > TIP_MS2 and abs(change[axis]) > abs(change[other])),
                f"{change[0]:+.1f} forward, {change[1]:+.1f} left, m/s2", "Tip it the way it says. If it repeats, keep the record")
    # The policy balances on the gyro, and stage 5 reads the trunk's tilt with it. One that stands still or turns the wrong way shows nowhere else.
    told = 9.81 * float(turned[0][axis]) - level[3 + axis]
    sheet.reading(f"{name}: the gyro's share of that turn", told / change[axis], "", 0.5, 1.5, "Tip it again, slowly and in one go. If it repeats, keep the record")


def imu_frame(rig, sheet):
    """The accelerometer against the frame of the policy's simulation (legs/duck.xml, site imu): x forward, y left, z up."""
    rig.ask("You tip the robot twice now and then turn it level, by its body, with both hands. It stays level on its stand until the first is asked.")
    imu = devices(rig)["imu"]
    dropped = devices(rig).get("dropped", lambda: 0)
    before = dropped()
    level = at_rest(rig, imu, 250)
    odd = np.abs(level - np.median(level, axis=0)).reshape(-1, 2, 3).max(axis=2) > (MISREAD_RAD_S, MISREAD_MS2)
    share = float(odd.any(axis=1).mean()) + (dropped() - before) / len(level)      # those that no robot can make never come so far (walk.quiet)
                 # a median hides them, and the policy acts on each. The Duck walks as it is, so it stops nothing
    sheet.note("at rest, readings that jump", round(share, 3), f"{100 * share:.0f} % of 250" + ("" if share <= 0.01 else
               ". The Pi misreads the IMU so often. If the robot walks badly, show this line to a session: another builder's went away with I2C by software (dtoverlay=i2c-gpio, as bus 1 and the hardware's own switched off, or the program still reads by that)"))
    sheet.reading("gravity, level", float(np.median(level[:, 5])), "m/s2", 8.8, 10.8, IMU_DO)
    sheet.reading("at rest, the gyro's largest axis", float(np.abs(np.median(level[:, :3], axis=0)).max()), "rad/s", high=REST_RAD_S,
                  do="Take the hands off and let it stand still. If it repeats, its calibration is wrong: " + IMU_DO)
    tilt(rig, "nose down", 0, -1, "Lift the robot off its stand, the tail first, and tip it nose down", sheet)
    rig.ask("Back to level, on its stand.")
    tilt(rig, "left side down", 1, -1, "Lift it off again and tip it onto its left side", sheet)
    rig.ask("Back to level, on its stand.")
    rig.say("\n>>> Lift it off again and turn it to its left, a quarter turn in about a second. No Enter needed.")
    rates = deque(maxlen=round(2.0 / config.LOOP_S))

    def round_far_enough():
        """The angle it went through in the last two seconds: a lift wobbles faster than half a radian a second, but not far."""
        rates.append(imu()[2])
        angle = sum(rates) * config.LOOP_S
        return angle if abs(angle) > 0.5 else None

    turned = until(rig, round_far_enough, 60.0)
    sheet.check("a turn to the left reads as one", turned is not None and turned > 0, "no turn seen" if turned is None else f"{math.degrees(turned):+.0f} degrees",
                "Turn it to its own left. If it repeats, keep the record")
    rig.ask("Set it back on its stand, the belly on the plate.")


def imu_watch(rig, sheet):
    """The program with a dead and with a frozen IMU. The readings are made up; nothing is unplugged."""
    from .watches import ImuWatch
    for name, reading in (("all zero", np.zeros(6)), ("frozen", np.array([0.01, 0.0, 0.0, 0.1, 0.0, 9.8]))):
        watch, seen = ImuWatch(), None
        for n in range(config.LOOP_HZ * 2):
            seen = watch.update(config.LOOP_S, reading)
            if seen is not None:
                break
        sheet.reading(f"an IMU that reads {name} is noticed after", (n + 1) * config.LOOP_S if seen is not None else math.nan, "s", high=1.0)
    live, imu = ImuWatch(), devices(rig)["imu"]
    trips = []
    for _ in range(config.LOOP_HZ * 5):
        trips.append(live.update(config.LOOP_S, imu()))
        rig.wait(config.LOOP_S)
    sheet.check("the real one is not taken for a dead one", not any(t is not None for t in trips), "5 s", IMU_DO)


def feet(rig, sheet):
    read = devices(rig)["feet"]
    rig.say("\n>>> Touch neither sole.")
    sheet.check("both foot switches read open", until(rig, lambda: True if read() == (False, False) else None, 20.0) is True, read(),
                "See that nothing presses a sole")
    for name, want in (("left", (True, False)), ("right", (False, True))):
        rig.say(f"\n>>> Press the {name} foot's sole with a finger; the other hand lifts that foot a little, for it hangs a finger's width above the board. No Enter needed.")
        seen = until(rig, lambda: next((v for v in [read()] if any(v)), None), 60.0)
        sheet.check(f"the {name} foot switch reads as the {name} one", seen == want, "no switch closed" if seen is None else
                    {(True, False): "left", (False, True): "right"}.get(seen, "both"), "With the power off, check that foot's plug at the Pi (MAINTENANCE.md, Inside the body)")
        until(rig, lambda: True if read() == (False, False) else None, 20.0)


CONTROLS = (
    ("buttons", "A", "Press A"), ("buttons", "B", "Press B"), ("buttons", "X", "Press X"), ("buttons", "Y", "Press Y"),
    ("buttons", "LB", "Press the left bumper, LB"), ("buttons", "RB", "Press the right bumper, RB"),
    ("axes", "left_y", "Push the left stick forward, all the way"), ("axes", "left_x", "Push the left stick to the left"),
    ("axes", "right_y", "Push the right stick forward"), ("axes", "right_x", "Push the right stick to the left"),
    ("axes", "left_trigger", "Pull the left trigger, LT, all the way"), ("axes", "right_trigger", "Pull the right trigger, RT"),
    ("hat", None, "Press the d-pad up"))
PAD_DO = "Switch the gamepad on and wait until its light stays on"
NEW_PAD = ". One that the Duck does not know yet is made known to it by bash robot/stage.sh gamepad, before this stage"


def pad_known(rig, sheet):
    """For another gamepad, by itself (cli.cmd_gamepad). One that came with the Duck was made known to it by the seller."""
    line = ""
    while line not in ("y", "yes", "n", "no"):
        line = rig.hold_ask("\n>>> The gamepad of before switched off. Has the new one worked with this Duck already, or does it come with a cable or a USB receiver, now plugged into the Pi?"
                            "\n    Type y or n, then press Enter. n: it is made known to the Duck now, over Bluetooth.").strip().lower()
    if line[0] == "y":
        return
    met, address = False, r"Device ((?:[0-9A-F]{2}:){5}[0-9A-F]{2})"

    def info(pad):
        text = rig.shell("bluetoothctl", "info", pad, timeout=10)[1]
        return "input-gaming" in text, "Paired: yes" in text, "Connected: yes" in text

    def pads():
        return list(dict.fromkeys(re.findall(address, rig.shell("bluetoothctl", "devices", timeout=10)[1])))
    if any(all(info(pad)) for pad in pads()):
        raise Stop("a gamepad that the Duck knows is on", "If it is the one of before, switch it off. If it is the new one, the two know each other already: answer y")
    rig.say("\n>>> Bring the gamepad beside the Duck and set it to pairing: on most, hold the small button at its top edge until its light blinks fast. No Enter needed.")
    for _ in range(6):
        _, scan = rig.shell("bluetoothctl", "--timeout", "12", "scan", "on", timeout=30)
        for pad in pads():
            gaming, known, _ = info(pad)
            if not gaming or known and pad not in re.findall(address, scan):      # the one of before, switched off
                continue
            met = True
            for what in ("trust", "connect", "connect") if known else ("pair", "trust", "connect", "connect"):
                if what != "connect" or not info(pad)[2]:
                    rig.shell("bluetoothctl", what, pad, timeout=40)
            if all(info(pad)):           # a link alone is not enough: it is there for a moment too where the pairing is refused
                sheet.note("the gamepad and the Duck know each other", True, "over Bluetooth")
                return
            if known:                    # it has joined another one since, and its key is gone: as a new one in the next turn
                rig.shell("bluetoothctl", "remove", pad, timeout=10)
    raise Stop("a new gamepad was heard over Bluetooth, and did not join" if met else "no new gamepad was heard over Bluetooth",
               "See that its light blinks fast, which most end after a minute or two, and that it is not joined to a phone or a PC nearby. If it repeats, use one with a cable or its own USB receiver")


def pad_map(rig, sheet):
    """Each control used once. The mapping the program loads is written only where this pad differs from the usual one."""
    pad = devices(rig)["pad"]
    rest = until(rig, pad.read, 60.0)
    sheet.check("the gamepad is connected", rest is not None, do=PAD_DO + NEW_PAD * (rig.record.name != "gamepad"))
    rig.say("   take the gamepad; each control once, no Enter needed")
    rig.wait(1.0)
    rest = pad.read()
    found, used = {"axes": {}, "buttons": {}, "hat": None}, set()
    for kind, name, how in CONTROLS:
        rig.say(f">>> {how}.")

        def moved():
            now = pad.read()
            if now is None:
                raise Stop("the gamepad went away", PAD_DO)
            for i, (a, b) in enumerate(zip(now[1], rest[1])):
                if a and not b:
                    return "buttons", i, 1
            for i, (a, b) in enumerate(zip(now[0], rest[0])):
                if abs(a - b) > 0.6:
                    return "axes", i, 1 if a > b else -1
            for i, (a, b) in enumerate(zip(now[2], rest[2])):
                if a != b:
                    return "hat", i, a
            return None

        seen = until(rig, moved, 60.0)
        if seen is None:
            raise Stop(f"{how}: nothing read", PAD_DO)
        ok = seen[0] == kind and (kind, seen[1]) not in used
        if kind == "axes":                               # pushed forward and left read negative, a pulled trigger rises
            ok = ok and seen[2] == (1 if "trigger" in name else -1)
        if kind == "hat":
            ok = ok and seen[2] == (0, 1)
        sheet.check(how, ok, f"{seen[0]} {seen[1]}", "Use only the control that is asked. If it repeats, keep the record")
        used.add((kind, seen[1]))
        if kind == "hat":
            found["hat"] = seen[1]
        else:
            found[kind][name] = seen[1]
        until(rig, lambda: True if moved() is None else None, 20.0)
    if found != gp.DEFAULT_MAP:
        with open(rig.mapping, "w", encoding="utf-8") as stream:
            stream.write(json.dumps(found, indent=1))
            stream.flush()
            os.fsync(stream.fileno())                    # the pass is; an empty map after a power cut would end every walk
        rig.say(f"   this gamepad's own numbering is stored in {rig.mapping.name}")
    elif rig.mapping.exists():
        rig.mapping.unlink()
    rig.file("gamepad.json", {"name": getattr(pad, "name", None)})       # the later stages hold theirs against it
    sheet.note("it can rumble", pad.rumble())


def stage_1(rig, **found):
    from .armprep import load_config, merge_config
    merge_config(rig.config, stage_1=(load_config(rig.config).get("stage_1") or {}) | found)


def pad_link(rig, sheet):
    """A steady stick, then a lost link: how each looks to the program, and how soon it can tell."""
    pad = devices(rig)["pad"]
    mapping = json.loads(rig.mapping.read_text(encoding="utf-8")) if rig.mapping.exists() else gp.DEFAULT_MAP
    left = mapping["axes"]["left_x"], mapping["axes"]["left_y"]
    rig.say("\n>>> Hold the left stick about half way forward, as still as you can, for five seconds. No Enter needed.")

    def half():
        now = pad.read()
        return True if now is not None and 0.2 < max(abs(now[0][i]) for i in left) < 0.95 else None

    sheet.check("the stick is held over", until(rig, half, 60.0) is True, do=PAD_DO)
    rig.wait(0.5)
    longest = changes(rig, pad, 5.0, lambda now: 0.2 < max(abs(now[0][i]) for i in left) < 0.95)
    sheet.note("a stick held still keeps one value for at most", longest, f"{longest:.2f} s")
    # twice as long as this thumb held still: gamepads send only what changes, and a walk is longer than these five seconds
    frozen_s = round(max(STILL_S, 2.0 * longest), 2) if 2.0 * longest <= LATEST_S else None
    rig.say("\n>>> The lid off the gamepad's batteries first. Then move the left stick round in circles with one thumb, without stopping, and with the other hand take a battery out. A gamepad with a "
            "built-in battery: hold its middle button until it is off. No Enter needed.")
    last, seen = [rig.clock()], [pad.read()]

    def gone():
        now = pad.read()
        if now is None:
            return rig.clock() - last[0]
        if now != seen[0]:
            seen[0], last[0] = now, rig.clock()
        return None

    late = until(rig, gone, 120.0)
    if late is None:
        raise Stop("a gamepad without its batteries was still taken for connected after two minutes", "Take the batteries out while the stick moves")
    sheet.note("the system reports the lost gamepad after", late, f"{late:.2f} s")
    told = min(late, frozen_s or math.inf)
    # At a lower speed the policy may stand still (spikes/walking), so a late link does not slow the walk down
    sheet.reading("the program notices the lost gamepad after", told, "s", high=LATEST_S, do="Another gamepad, or this one with another receiver", redo="pad")
    # A stick against its rim reads one value with the link and without: there only the system's own report counts.
    rim = min(1.0, LOST_S / late)
    sheet.note("and with the stick pushed against its rim", round(rim, 2), f"{100 * rim:.0f} % of full speed" + ("" if rim >= 0.8 else ": the policy may stand still on that. When you walk later, push the stick almost to its end and not against it"))
    stage_1(rig, frozen_s=frozen_s, walk_share=1.0, rim_share=round(rim, 2))


def changes(rig, pad, seconds, held):
    """The longest time (s) that no control's value changed, over `seconds` with the stick held over."""
    end, last, since, longest = rig.clock() + seconds, None, rig.clock(), 0.0
    while rig.clock() < end:
        now = pad.read()
        if now is None or not held(now):
            raise Stop("the stick was let go", "Hold the stick half way over until it goes on")
        if now != last:
            last, since = now, rig.clock()
        longest = max(longest, rig.clock() - since)
        rig.wait(0.01)
    return longest


def pad_back(rig, sheet):
    """Nothing resumes by itself: only centred sticks and a fresh A restore the link."""
    pad = devices(rig)["pad"]
    mapping = json.loads(rig.mapping.read_text(encoding="utf-8")) if rig.mapping.exists() else gp.DEFAULT_MAP
    link, conditioner = gp.LinkWatch(), gp.Conditioner()
    link.update(None, rig.clock())

    def controls():
        now = pad.read()
        if now is None:
            return None
        return conditioner(gp.Sample(rig.clock(), {k: now[0][i] for k, i in mapping["axes"].items()},
                                     {k: now[1][i] for k, i in mapping["buttons"].items()}, now[2][mapping["hat"]]))

    rig.say("\n>>> Put the batteries back and switch the gamepad on. Then push the left stick to any side, hold it there, and press A.")
    pressed = until(rig, lambda: next((c for c in [controls()] if c is not None and "A" in c.presses and not c.sticks_centred()), None), 180.0)
    sheet.check("A was pressed with a stick over", pressed is not None, do=PAD_DO)
    sheet.check("the link stays lost with a stick over", link.try_restore(pressed) is False)
    rig.say(">>> Let go of the stick and press A again.")
    pressed = until(rig, lambda: next((c for c in [controls()] if c is not None and "A" in c.presses and c.sticks_centred()), None), 60.0)
    sheet.check("with the sticks centred, A brings it back", pressed is not None and link.try_restore(pressed), do=PAD_DO)
    sheet.check("the triggers rest at zero", pressed.triggers_ready and pressed.left_trigger == 0 and pressed.right_trigger == 0, do=PAD_DO)


def legs(rig, sheet):
    """The new program against the seller's, on made-up observations: the ten leg goals (robot/tools/compare_legs.py). When stage 1 comes again after a
    new mount, stage 3 has left corrections for the soles, which the seller's program does not know: this asks without them."""
    from .armprep import load_config
    from .hwi import ALIKE, SIDEWAYS, SOLES
    observations = np.random.default_rng(1).normal(0.0, 0.3, (200, 101))
    path = rig.folder / "made_up_obs.pkl"
    with open(path, "wb") as stream:
        pickle.dump([o for o in observations], stream)
    plain = rig.folder / "duck_config_plain.json"
    plain.write_text(json.dumps({k: v for k, v in load_config(rig.config).items() if k not in (SOLES, ALIKE, SIDEWAYS)}), encoding="utf-8")
    tool = Path(__file__).resolve().parents[1] / "tools" / "compare_legs.py"
    code, text = rig.shell(*rig.python, str(tool), "--obs", str(path), "--policy", str(rig.policy), "--duck-config", str(plain),
                           "--program", f"seller={rig.seller}", "--program", f"fork={Path(rig.scripts).parent}",
                           "--script-for", "fork=soduck_walk.py", timeout=600)
    rig.file("compare_legs.txt", text)
    path.unlink()
    plain.unlink()
    lines = [line for line in text.splitlines() if line.startswith("fork:")]
    sheet.check("the new program gives the legs the seller's goals, within one servo step", code == 0 and any("the same" in line for line in lines),
                (lines or text.strip().splitlines()[-1:] or ["no answer"])[0])


def turn_time(rig, sheet):
    """The program's own work in one turn of its loop, and the policy's. Reading the servos and writing to them is stage 3's to time."""
    rig.turns = rig.turn_ms()
    ms, policy = sorted(rig.turns), rig.infer_ms(rig.infer())
    p99 = ms[int(0.99 * len(ms))] if ms else math.nan
    sheet.note("the program's median, and the policy's", [statistics.median(ms) if ms else math.nan, policy], f"{statistics.median(ms) if ms else math.nan:.1f} and {policy:.1f} ms")
    sheet.reading("the program's own turn, 99th percentile, with the policy", p99 + policy, "ms", high=TURN_MS)


def turn_ms(seconds=TURN_S):
    """How long each turn of the whole program takes here (ms), with made-up servos and their time taken out: it reaches out to one target and back."""
    from . import library
    from .arm import FreeControl, load_arm
    from .cli import saturation_data, sim_bus
    from .controller import Controller
    from .hwi import HWI
    from .settle import Settle
    sets, restance, data = library.load()
    port, bus = sim_bus({"study": sets["study"]})
    hub, arm, hwi = sets["study"].hub, load_arm(), HWI(bus=bus)
    for i, steps in [(config.LEG_IDS[n], ft.rad_to_steps(a)) for n, a in zip(config.STUDY_LEGS, hub)] + [(config.ARM_IDS[n], hwi._arm_steps(n, a)) for n, a in zip(config.ARM, hub[10:])]:
        port.servos[i].true_position = steps
        port.servos[i].set("Present_Position", int(steps))
    level, t = iter(np.random.default_rng(0).normal(0.0, 0.02, (10 ** 6, 6))), 0.0
    c = Controller(hwi, sets, restance, arm=arm, free=FreeControl(arm), settle=Settle.predicted(arm, saturation_data()), say=lambda text: None,
                   imu=lambda: next(level) + (0.0, 0.0, 0.0, 0.0, 0.0, 9.81), feet=lambda: (True, True), feet_tolerance=library.feet_tolerance(data),
                   stands=library.stands(data))
    c.start_checks()
    c.lines.append("start")
    out, target = [], next(iter(sets["study"].targets))
    while t < seconds:
        if t > 2.0 and c.machine.mode == "arm" and c.machine.pending is None:
            c.lines.append(f"go {target}")
        bus_s, t0 = bus.stats["bus_s"], time.perf_counter()
        c.cycle(now=t)
        out.append(1e3 * (time.perf_counter() - t0 - (bus.stats["bus_s"] - bus_s)))
        port.step(config.LOOP_S)
        t += config.LOOP_S
    if not any(r["mode"] == "moving" for r in c.recorder.rows):
        raise Stop("the program's turn was not timed: the made-up arm did not move")
    return out[50:]


def guard_time(rig, sheet):
    ms, turn = rig.guard_ms(), statistics.median(getattr(rig, "turns", None) or rig.turn_ms())
    p99 = sorted(ms)[int(0.99 * len(ms))]
    fits = p99 <= GUARD_MS and statistics.median(ms) + turn <= TURN_MS       # the step comes on top of the program's own turn
    sheet.note("one step of free control", {"median_ms": statistics.median(ms), "p99_ms": p99}, f"{statistics.median(ms):.1f} ms, {p99:.1f} ms at the 99th percentile")
    stage_1(rig, free_control=bool(fits))
    sheet.note("free control", bool(fits), "on" if fits else f"off on this Pi (more than {GUARD_MS:g} ms, or than {TURN_MS:g} with the program's own turn): the stored motions do everything")


def guard_steps():
    """Free control's step again and again, jogging in changing directions: the time (ms) of each."""
    from . import library
    from .arm import FreeControl, load_arm
    free, rng, n = FreeControl(load_arm()), np.random.default_rng(2), 0
    free.take_over(library.load()[0]["study"].hub, 0.0)
    while True:
        if n % 50 == 0:
            move = rng.uniform(-1, 1, 3)
        n += 1
        t0 = time.perf_counter()
        free.step({"move": tuple(move), "turn": (0.0, 0.0, 0.0)}, 0.0)
        yield 1e3 * (time.perf_counter() - t0)


def guard_ms(steps=1500):
    return list(itertools.islice(guard_steps(), steps))


def busy(rig):
    """The policy, and the guard where free control is on, once per 20 ms on this Pi, until told to stop, with its memory and temperature watched."""
    stop, seen = threading.Event(), {"free_mb": [], "temperature": [], "ran": 0, "error": None}

    from .armprep import load_config
    on = (load_config(rig.config).get("stage_1") or {}).get("free_control") is not False

    def work():
        try:
            from .policy import session as opened
            seen["telemetry"] = np.ones(TELEMETRY_MB * 10 ** 6, np.uint8)            # the program keeps as much, two minutes after its start
            session = opened(rig.policy)
            name, zeros = session.get_inputs()[0].name, [np.zeros(101, np.float32)]
            guard = guard_steps() if on else itertools.repeat(None)
            while not stop.is_set():
                t0 = time.monotonic()
                session.run(None, {name: zeros})
                next(guard)
                seen["ran"] += 1
                if seen["ran"] % 25 == 1:
                    seen["free_mb"].append(rig.free_mb())
                    seen["temperature"].append(rig.temperature())
                time.sleep(max(0.0, config.LOOP_S - (time.monotonic() - t0)))
        except Exception as exc:
            seen["error"] = f"{type(exc).__name__}: {exc}"

    thread = threading.Thread(target=work, daemon=True)
    thread.start()

    def end():
        stop.set()
        thread.join(10)
        return seen

    return end


def load(rig, sheet):
    rig.say("   a minute, nothing to do")
    end = rig.busy()
    rig.wait(BUSY_S)
    seen = end()
    sheet.check("the policy ran meanwhile", seen["error"] is None and seen["ran"] > 0, seen["error"] or f"{seen['ran']} times")
    sheet.reading("free memory at least", min(seen["free_mb"], default=math.nan), "MB", low=MEMORY_MB, digits=0, do="Switch the robot off and on, then run it again")
    sheet.reading("the Pi at its warmest", max(seen["temperature"], default=math.nan), "C", high=HOTTEST_C, digits=0, do="Stick the heatsink of WIRING.md's list on the Pi (MAINTENANCE.md, Inside the body)", redo="frame")
    code, text = rig.shell("vcgencmd", "get_throttled")
    flags = re.search(r"0x([0-9a-fA-F]+)", text)
    sheet.check("the Pi did not slow itself down", code == 0 and flags is not None and not int(flags[1], 16) & NO_THROTTLE, text.strip(),
                "Stick the heatsink of WIRING.md's list on the Pi (MAINTENANCE.md, Inside the body), switch it off and on, and run it again", redo="frame")
    sheet.reading("of its 20 ms cycles it kept", 100 * seen["ran"] * config.LOOP_S / BUSY_S, "%", low=PACE, digits=0)


def supply(rig, sheet):
    """The 5 V regulator, by what a weak one does: a Pi of the Zero range has no circuit that reports a low voltage, but one whose
    supply sags drops off the network or starts again, or loses the IMU on its bus. Every core works at once, which the program
    never asks. A Pi that goes down cannot say so: a file made before the load, and taken away after it, says it at the next start."""
    begun = rig.record / "stage1" / "supply_begun"
    if begun.exists():
        begun.unlink()
        raise Stop("the Pi went down when every core was busy: its 5 V supply is too weak", WEAK, redo="frame")
    rig.say("   20 seconds, nothing to do. If the connection to the Duck is lost now, the 5 V regulator is too weak: switch the Duck off and on, and run the same command again")
    begun.parent.mkdir(parents=True, exist_ok=True)
    with open(begun, "w", encoding="utf-8") as f:
        f.write("every core busy\n")
        f.flush()
        os.fsync(f.fileno())
    if hasattr(os, "O_DIRECTORY"):                       # the folder's entry too
        folder = os.open(begun.parent, os.O_RDONLY | os.O_DIRECTORY)
        os.fsync(folder)
        os.close(folder)
    try:
        seen = rig.strain(STRAIN_S)
    except (Exception, KeyboardInterrupt):
        begun.unlink()
        raise
    begun.unlink()
    sheet.check("every core was busy", seen["cores"] >= 4 and seen["ran"] is True, f"{seen['cores']} cores")
    sheet.check("the IMU answered all the while", seen["reads"] > 0 and seen["missed"] == 0, f"{seen['missed']} of {seen['reads']} readings missed",
                WEAK, redo="frame")
    sheet.check("and works as before", seen["status"][0], seen["status"][1], WEAK, redo="frame")


def strain(rig, seconds):
    """Every core busy for a time, the IMU read meanwhile."""
    import subprocess
    cores = os.cpu_count() or 0
    working = [subprocess.Popen([*rig.python, "-c", "while True: pass"]) for _ in range(cores)]
    from .watches import ImuWatch
    watch, last = ImuWatch(), rig.clock()                # upstream's reader hides an error and gives its last reading again
    read, seen, end = devices(rig)["imu"], {"cores": cores, "reads": 0, "missed": 0}, rig.clock() + seconds
    try:
        while rig.clock() < end:
            seen["reads"] += 1
            try:
                now = rig.clock()
                seen["missed"] += watch.update(now - last, read()) is not None
                last = now
            except Exception:                            # what the bus and its driver raise when the chip does not answer
                seen["missed"] += 1
            rig.wait(config.LOOP_S)
        seen["ran"] = all(p.poll() is None for p in working)
        seen["status"] = devices(rig)["status"]()        # the chip's own registers: a reset shows there
    finally:
        for p in working:
            p.kill()
            p.wait()
    return seen


def free_mb():
    with open("/proc/meminfo", encoding="ascii") as stream:
        return next(int(line.split()[1]) for line in stream if line.startswith("MemAvailable")) / 1024


def temperature():
    return int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000


STEPS = (
    Step("pc", "The card, the start at boot and the second network", pc),
    Step("silent", "The stop is pressed", silent, every=True),
    Step("start", "The program's files and boards", start_checks),
    Step("imu", "The IMU", imu_state, every=True),
    Step("frame", "The IMU's directions", imu_frame),
    Step("watch", "A dead IMU is noticed", imu_watch),
    Step("feet", "The foot switches", feet),
    Step("pad", "The gamepad's controls", pad_map),
    Step("link", "A lost gamepad", pad_link),
    Step("back", "The gamepad comes back", pad_back),
    Step("legs", "The legs' goals against the seller's program", legs),
    Step("turn", "The program's speed on this Pi", turn_time),
    Step("guard", "Free control's speed on this Pi", guard_time),
    Step("load", "The Pi under load", load),
    Step("supply", "The Pi's own supply", supply),
)
