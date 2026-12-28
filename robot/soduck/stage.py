"""One command per bring-up stage, ending in PASS or STOP (BRINGUP.md).

    python -m soduck stage N        on the Duck's Pi; robot/stage.sh starts it from the owner's PC

A stage is a list of steps. A step says what to do by hand and waits for Enter, or runs a reading, compares it with its pass
criterion and files it. The first reading outside its criterion ends the stage in STOP with one line on what to do. The same
command then goes on from that step: what has passed is not asked again, except the steps marked `every`, which belong to
each power-on. PASS means that every reading of the stage was taken and was inside its criterion.

The rules, and where they are kept:
- A number that is missing or is not a number is outside its criterion (Sheet.reading compares so).
- Nothing is a pass by default: a step returns only after its readings, and a stage with a step not taken does not pass.
- A stage starts only after the one before has passed (passed(), stages.json).
- What moves, moves through the program's own controller, guard and watches (drive.py), never by a write of the stage's own,
  except the step test and the servos' preparation, which have their own checks (servotools.py, armprep.py).

The steps themselves: stage_pi.py (stage 1), stage_arm.py (stage 2), stage_robot.py (stages 3 to 6).
"""

import contextlib
import copy
import errno
import hashlib
import json
import math
import os
import platform
import re
import shutil
import sys
import time
import traceback
import zipfile
from collections import Counter, deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from . import config, settle
from . import feetech as ft
from .armprep import Hands, Refused
from .bus import BusError, PortError
from .controller import deaf, steady
from .files import stored

HOME = Path.home()
RECORD = HOME / "so_duck_record"
LEG_HELD = ("The stop pressed and the robot on its stand, see whether something holds a leg joint: the stand, a cable, a sole that touches. If nothing does, look for a horn that turns "
            "on its servo, and tighten its screw (MAINTENANCE.md)")
ALL_SILENT = ("If the stop is pressed, release it when the command asks for it. If it was not, check with the power off the plugs of the battery, or at stage 2 of the 7.5 V supply, "
              "of the stop, and of the lead to the first servo, and at the legs' fuse, in the body")
USB_CABLE = "See that the USB cable from the Pi, or from this PC at stage 2, sits in the servo board and at its other end (MAINTENANCE.md, Inside the body)"
BY_HAND, LAST = "ended by hand", "until_the_stop.jsonl.gz"
HANDED, HANDED_MB = "for_a_session.zip", 12              # what a stop leaves for the session that looks into it; an app takes 30 MB at once
# No "it goes on from here" after this one (run): the look takes the arm off its horn, and what the fall did to a joint shows in stages 2 and 3
FELL = ("Press the stop. The robot goes back onto its stand and is looked over before anything else, the neck mount first, then the forearm link: MAINTENANCE.md, \"After any fall\". "
        "The arm comes off for that. Before it goes on again: was the Pi, its board, the IMU or a foot switch's plug touched, or the mount taken out? Then stage 1 first, "
        "while the arm is off. Once the look is done and all of it mended, bash robot/stage.sh inspected, before the first of the stages. After that stage 2, stage 3 and the stages after it")
LOOKED_NOW = ("The look after it is recorded. Now stage 2, stage 3 and the stages after it, but stage 1 first, with the arm still off, "
              "if the Pi, its board, the IMU or a foot switch's plug was touched or the mount was out")
WALK = "walk"                               # where it fell: a stage's number, or the walking program
# Asked at the next command, of a stop with the robot off its stand: a stop pressed in the fall, a dead IMU and a lost supply leave no fall in the readings
UPRIGHT = ("{} stopped with the robot on the floor or on its way there, or with an IMU that could not tell how it stood. If it stands or lies elsewhere, set it back on its stand first. Are you sure that the robot itself stayed without a fall or a drop, "
           "then and since? The arm that goes limp at the stop does not count. y: sure, it did not fall. n: it fell or was dropped, or nobody knows.")
# What a repair may have changed: the question that the next command asks, and the stage that measures it, with all after it
SAME = " y: nothing was changed. n: something was, or nobody knows: the stages that measure it come again."
TOUCHED = {
    "horn": (3, "Since stage 3 measured them, are the legs' servos and horns as they were: no servo replaced or taken out, no horn loose, and no screw in one tightened?" + SAME),
    "arm": (2, "Since stage 2 measured it, did the arm stay on the robot all the time, and are its servos and horns as they were: none replaced or taken out, no horn loose, and no screw in one tightened? y: it stayed on and nothing was changed. n: it was off, even for a short look, or something was changed, or nobody knows: the stages that measure it come again."),
    "lead": (3, "Since stage 3 measured it, is the arm's lead as it was: no wire, plug or fuse holder of it made anew?" + SAME),
    "cells": (3, "Since stage 3 measured it, is the battery as it was: the same cells, the same holder and protection board?" + SAME),
    "body": (1, "Since stage 1 measured it, is the inside of the body as it was: the IMU not moved, no plug of a foot switch pulled, nothing there replaced? The Pi's board or a USB plug pressed home does not count. An IMU's board that was loose, or a foot switch's plug that was out or half out, does: n." + SAME),
    "mount": (1, "Has stage 1 been taken since the new neck mount went on? n: it comes now, and those after it."),
    "fell": (0, "A stage stopped with the robot on the floor, or with an IMU that could not tell how it stood, and stage 2 has been taken since. Are you sure that the robot itself stayed without a fall or a drop, then and since? "
             "y: sure, it did not fall. n: it fell or was dropped, or nobody knows: every part is looked at before stage 4."),       # 0: no stage measures a crack
    "forearm": (2, "Has stage 2 been taken since the arm went back on with the new forearm link? n: it comes now, and those after it."),
    "shoulder": (2, "Has stage 2 been taken since the arm went back on with the new shoulder part? n: it comes now, and those after it."),
}
SENT_TO = (("horn", re.compile("horn slips on the servo|horn that turns on its servo")), ("lead", re.compile("lead anew")),
           ("body", re.compile("expansion board|IMU's board has come loose, and press|plug at the Pi|USB cable from the Pi")),
           ("arm", re.compile("nside the body")))              # for that the arm comes off (MAINTENANCE.md)


def nothing_left_out(config, record):
    """The robot was apart, so what tipped it before may stand now: every reach is tried again, and the last tip is not asked about."""
    from .armprep import load_config, merge_config       # which imports from here
    if load_config(config).get("left_out"):
        merge_config(config, left_out={})
    for name in ("tipped.json", "last_out.json"):
        (Path(record) / name).unlink(missing_ok=True)


def sent_to(stop, stage=5):
    """What the person of this stop may take apart or replace: keys of TOUCHED. The servos by their numbers in what the stop says, and both
    arm and legs where it sends to a servo's plugs or blames its torque without a number."""
    out, hips = {key for key, words in SENT_TO if words.search(stop.do)}, set()
    if joint := re.search(r"stage\.sh prepare \w+_(hip_yaw|hip_roll|hip_pitch|knee|ankle)", stop.do) if stage != 2 else None:      # taken out once more
        hip = joint[1] in ("hip_yaw", "hip_roll")
        out |= {"horn"} | ({"arm"} if "hip" in joint[1] else set())
        hips = {"body"} if hip else set()
    if stop.do.startswith(PLUGS) or re.search(r"(their|those servos'|that servo's) plugs|the plugs of servo \d+", stop.do) or re.search("torque off by itself|no torque in servo", stop.what) or "it gets a new one" in stop.do:
        named = " ".join(re.findall(r"servos? \d+|\[[\d, ]+\]", stop.what))
        arm, legs = set(config.ARM_IDS.values()), set(config.LEG_IDS.values())
        ids = {int(i) for i in re.findall(r"\d+", named)} & (arm | legs) or arm | legs
        out -= {"arm"}                                   # PLUGS names the body for the servos inside it
        out |= ({"horn"} if ids & legs else set()) | ({"arm"} if ids & arm or ids & legs and (stop.do.startswith(PLUGS) or re.search("(its|servo's) plugs home", stop.do)) else set()) | ({"lead"} if ids >= arm and not ids & legs else set())
        inner = {config.ARM_IDS["shoulder_yaw"], *(i for j, i in config.LEG_IDS.items() if j.endswith(("hip_yaw", "hip_roll")))}
        hips = {"body"} if ids & inner and ids != arm | legs and ids != arm and "a new" in stop.do.lower() else set()                 # a new one of these goes in with the hips out, so with the foot switches unplugged
    if stage == 2:
        out &= {"arm"}                                   # the Duck is off, and the arm on its horn or not
    return out | hips


OTHER_PAD = ("Switch the other gamepad on again, and this one off. Or keep this one: end here, and bash robot/stage.sh gamepad learns its controls, a few minutes with the robot on its stand. No stage comes again for it. "
             "The same gamepad on its cable and without it may count as two")
PLUGS = ("Check the plugs of that servo and the one before it, the Duck switched off. If the arm's seven are all silent, or the legs' ten, their fuse has blown: find the bare cable first. "
         "For one inside the body: MAINTENANCE.md, Inside the body. A new servo is prepared first, off the robot (MAINTENANCE.md, Changing a servo), and has another zero: the next command asks")
NOISE = ("No one servo stands out, so it is what they all share: the Duck switched off, press home the servo board's USB plug and the first plugs at that board, and see that no servo cable "
         "runs along a power cable (MAINTENANCE.md, Inside the body)")
BUILDER = "Keep the record. Start a session on this repository, name the stage and give it for_a_session.zip out of the stage's results"


SILENCE = re.compile(r"answer|silent|acknowledge|not read from|no voltage|start check failed")          # what a stop says where a servo is not there


class Stop(Exception):
    """The stage ends here. what: the reading or the event. do: the one line on what to do. redo: the key of an earlier step
    from which the stage must be taken again."""

    def __init__(self, what, do=BUILDER, redo=None):
        super().__init__(what)
        self.what, self.do, self.redo = what, do, redo


@dataclass
class Step:
    key: str
    title: str
    run: object                 # run(rig, sheet)
    every: bool = False         # taken again at every start of the command


class Sheet:
    """What was read, in order, and the comparison of each reading with its limits."""

    def __init__(self, say, clock=None):
        self.say, self.rows, self.step, self.clock = say, [], None, clock

    def _add(self, **row):
        """clock: the recordings' own, so that a session finds the reading's place in them."""
        self.rows.append({"step": self.step, **row} | ({} if self.clock is None else {"at": round(self.clock(), 2)}))

    def note(self, name, value, text=None):
        """A reading that has no criterion."""
        self._add(name=name, value=value)
        self.say(f"   {name}: {value if text is None else text}")

    def reading(self, name, value, unit="", low=None, high=None, do=BUILDER, digits=2, redo=None):
        """A number against its limits, both ends included. Anything that is not a finite number is outside."""
        if low is None and high is None:
            raise ValueError(f"{name}: a reading with no limit cannot fail; note() is for a figure without a criterion")
        number = isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
        ok = number and (low is None or value >= low) and (high is None or value <= high)
        limits = " and ".join(t for t in (None if low is None else f"at least {low:g}", None if high is None else f"at most {high:g}") if t)
        shown = f"{value:.{digits}f}" if number else str(value)
        self._add(name=name, value=value if number else None, unit=unit, low=low, high=high, ok=bool(ok))
        text = f"{name}: {shown}{' ' + unit if unit else ''} ({limits} wanted)"
        self.say(f"   {text}{'' if ok else '   <-- outside'}")
        if not ok:
            raise Stop(text, do, redo)
        return value

    def check(self, name, ok, seen="", do=BUILDER, redo=None):
        """A yes or no. Only True passes: not a number, not a text, not a list."""
        ok = isinstance(ok, (bool, np.bool_)) and bool(ok)
        self._add(name=name, seen=str(seen), ok=ok)
        self.say(f"   {name}: {'yes' if ok else 'NO'}{f' ({seen})' if str(seen) else ''}")
        if not ok:
            raise Stop(f"{name}: no{f' ({seen})' if str(seen) else ''}", do, redo)


# ------------------------------------------------------------------ what has passed
def program_digest(folder=None):
    """The program's own files: with another program the steps are taken again. In two parts, "program-gate": what
    the walking simulation clears (data/walk_gate.json, data/cleared) may come after stage 4, and changes nothing that stages 3 and 4 have run."""
    folder = Path(folder or Path(__file__).resolve().parent)
    program, gate = hashlib.sha256(), hashlib.sha256()
    for path in sorted(p for p in folder.rglob("*") if p.suffix in (".py", ".json")):
        digest = gate if path.name.startswith("walk_gate") or path.parent.name == "cleared" else program
        digest.update(path.relative_to(folder).as_posix().encode() + b"\0" + path.read_bytes())
    return f"{program.hexdigest()[:16]}-{gate.hexdigest()[:8]}"


UNMENDED = ("something that the last inspection found is not mended", "Mend it, then bash robot/stage.sh inspected (MAINTENANCE.md, Inspection)")

UNLOOKED = ("the robot fell, and the look after it is not recorded", "Do it with the arm off (MAINTENANCE.md, After any fall), then bash robot/stage.sh inspected. If an older version of the program took that down already, after this fall, that command alone is missing")
AGAIN = "If it says no more than this once more, this PC has an older version than the Duck: git pull in the repository's folder, then the same command"


def place(where):
    return "The walking program" if where == WALK else f"Stage {where}"


def not_brought_up(record):
    """Why the walking program may not walk yet, or None: stage 5 has not passed, or something has happened since that takes it back."""
    kept = Progress(record, program_digest())
    if kept.fell() is not None:
        return f"{kept.where_it_fell()}, and stage 2 has not been passed since. {FELL if kept.data.get('look') else LOOKED_NOW}"
    if kept.floor() is not None:
        return f"{place(kept.floor()).lower()} stopped with the robot on the floor, or with an IMU that could not tell how it stood. bash robot/stage.sh walk asks whether it fell, and says what comes next. {AGAIN}"
    if kept.data.get("unmended"):
        return f"{UNMENDED[0]}. {UNMENDED[1]}"
    if kept.data.get("look"):
        return f"{UNLOOKED[0]}. {UNLOOKED[1]}"
    missing = [n for n in range(1, 6) if not kept.passed(n)]
    if missing:
        return (f"stage {missing[0]} passed with another version of the program or its motions. Run it again, and those after it to stage 5 (BRINGUP.md)" if str(missing[0]) in kept.data["passed"] else
                f"stage {missing[0]} has not passed, or has been taken back since. Run it, and those after it to stage 5 (BRINGUP.md)")
    if kept.asks():
        return f"after a stop or a new part some stages may have to come again. bash robot/stage.sh walk asks, and says which. {AGAIN}"
    if sent := kept.sent():
        return (f"stage {sent['at']} stopped and named stage {sent['to']}. Do what it said, and run stage {sent['at']} again: once it passes, or stage {sent['to']} and those after it to stage 5, it walks" if sent.get("at") else
                f"in the last walk the soles read otherwise than the bring-up left them. Run stage {sent['to']} again: it reads them on the blocks")
    return None


def undone_by_this(record, instead_of):
    """Asked of a newer program before it takes the place of the one in the folder `instead_of`: the stages whose pass it would end, and the one whose steps so far, or ""."""
    kept = Progress(record, program_digest())
    if program_digest(instead_of) == kept.digest:
        return ""
    ended = [str(n) for n in range(3, 7) if str(n) in kept.data["passed"] and not kept.passed(n)]
    begun = [n for n, s in sorted(kept.data["steps"].items()) if n in "3456" and isinstance(s, dict) and (s.get("done") or s.get("parts")) and s.get("digest") != kept.digest]
    return "; ".join([f"passed: {', '.join(ended)}"] * bool(ended) + [f"begun: {', '.join(begun)}"] * bool(begun))


def learned_pad(record):
    """The gamepad whose controls stage 1 learned, by the name that it gives itself, or None."""
    try:
        return json.loads((Path(record) / "stage1" / "gamepad.json").read_text(encoding="utf-8"))["name"]
    except (OSError, ValueError, KeyError, TypeError):
        return None


class Progress:
    """stages.json in the record folder: the steps passed since a stage was begun, and the stages passed."""

    def __init__(self, folder, digest):
        self.path, self.digest = Path(folder) / "stages.json", digest
        self.data = {"steps": {}, "passed": {}}
        if self.path.exists():
            try:
                data = json.loads(self.path.read_text(encoding="utf-8"))
                self.data = {"steps": dict(data["steps"]), "passed": dict(data["passed"]), "stopped": s if isinstance(s := data.get("stopped"), dict) else {}} | {k: data[k] for k in ("unmended", "look", "floor", "asks", "void", "known_asks", "known_floor", "saved", "sent", "lost") if k in data} | {"taken": [*t] for t in [data.get("taken")] if isinstance(t, list)} | (
                    {"fell": {k: data["fell"][k] for k in ("stage", "two")}, "look": bool(data.get("look", True))} if "fell" in data else {})       # a program from before the mark had dropped it
            except (ValueError, KeyError, TypeError):
                pass                    # not readable: nothing has passed

    def save(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.data["saved"] = self.data.get("saved", 0) + 1           # an SD card that is written back from an older copy counts less than the PC has seen (stage.sh, older_card)
        stored(self.path, json.dumps(self.data, indent=1))           # or a hard cut of the power, soon after a fall, leaves the file of before it

    def steps(self, stage):
        kept = self.data["steps"].get(str(stage), {})
        return list(kept.get("done", [])) if kept.get("digest") == self.digest else []

    def set_steps(self, stage, done, parts=()):
        self.data["steps"][str(stage)] = {"digest": self.digest, "done": done, "parts": list(parts)}
        self.save()

    def parts(self, stage):
        """What a long step has done of itself: the postures reached. Forgotten with the next step taken."""
        kept = self.data["steps"].get(str(stage), {})
        return list(kept.get("parts", [])) if kept.get("digest") == self.digest else []

    def add_part(self, stage, part):
        self.data["steps"][str(stage)] = {"digest": self.digest, "done": self.steps(stage), "parts": self.parts(stage) + [part]}
        self.save()

    def passed(self, stage):
        """Stages 1 and 2 measured the hardware, and later stages check it again. From stage 3 on a pass says what this
        program and its stored motions did with the robot: another program's pass does not count."""
        kept = self.data["passed"].get(str(stage))
        if kept is None or stage <= 2:
            return kept is not None
        theirs = str(kept.get("digest") if isinstance(kept, dict) else None)
        return theirs == self.digest if stage >= 5 else theirs.split("-")[0] == self.digest.split("-")[0]

    def set_passed(self, stage, when, hand_on=None):
        """Its steps are taken from the start if it is ever run again. Written at once, or not at all."""
        before = copy.deepcopy(self.data)
        self.data["passed"][str(stage)] = {"at": when, "digest": self.digest}
        self.data["steps"][str(stage)] = {"digest": self.digest, "done": [], "parts": []}
        if stage == 1:                                   # every plug was in a hand since: a lost answer from before is no second one
            self.data.pop("lost", None)
        self.stopped_at(stage)
        if self.sent().get("at") == stage:              # it stopped here, and now it did not
            del self.data["sent"]
        self._forget(stage)                 # what came after rested on the earlier pass
        try:
            if hand_on is not None:
                hand_on(self)
            self.save()
        except OSError:
            self.data = before
            raise

    def withdraw(self, stage, steps_too=False):
        """A stage begun again has not passed, nor has any after it, until it passes anew. Its own steps stay, unless asked."""
        self.asked(*(k for k in self.asks() if TOUCHED[k][0] >= stage))      # measured again from here on
        if stage <= 2 and "2" in self.data["passed"]:
            self.data["void"] = self.data["passed"]["2"]        # the PC still has it in a file (handover)
        if stage <= self.sent().get("to", 0):
            del self.data["sent"]
        self.data["passed"].pop(str(stage), None)
        if steps_too:
            self.data["steps"].pop(str(stage), None)
        self._forget(stage)
        self.save()

    def changed(self, key):
        """Something of TOUCHED is not as it was: the stage that measures it comes again, for cells and a lead with the one step that does."""
        if key == "fell":                                # after a new stage 2: its pass is as good as before, the parts are not
            self.data["look"] = True
            if self.fell() is None:
                self.data["fell"] = {"stage": WALK, "two": "taken since"}      # an older version on a second PC drops the mark, and keeps this: the mark comes back with it
            self.save()
            return
        first = TOUCHED[key][0]
        whole = self.sent().get("to", 9) <= first          # a stop told to take all of it
        known, only, horn = self.steps(first), key in ("lead", "cells") and not whole, "horn" in self.asks()
        if only and self.passed(first):
            from .stage_robot import STAGES
            known = [s.key for s in STAGES[first]]
        self.withdraw(first, steps_too=True)
        if only and known:
            self.set_steps(first, [k for k in known if k != "voltage"])
        if only and horn:                                # that step says nothing of the legs' zeros
            self.ask("horn")

    def set_fell(self, stage):
        self.data["fell"] = {"stage": stage, "two": self.data["passed"].get("2")}
        self.data["look"] = True                 # until an inspection is recorded: a new stage 2 says nothing of a crack
        self.data["asks"] = sorted({*self.asks(), "body"})      # the look after it may take the mount out, and the foot switches' plugs with it
        self.data.pop("floor", None)             # answered
        self.save()

    def where_it_fell(self):
        return "the robot fell in a walk" if self.fell() == WALK else f"the robot fell in stage {self.fell()}"

    def set_floor(self, stage):
        """Written before the robot is set down, so that a fall which nothing records is asked about."""
        self.data["floor"] = stage
        self.save()

    def off_floor(self):
        self.data.pop("floor", None)
        self.save()

    def fell(self):
        """The stage in which the robot fell, until stage 2 has been passed anew since; and with that pass every later one is forgotten (handover)."""
        kept = self.data.get("fell")
        return kept["stage"] if kept is not None and kept["two"] == self.data["passed"].get("2") else None

    def floor(self):
        """The stage that set the robot on the floor and did not see it back on its stand."""
        return self.data.get("floor")

    def ask(self, *keys):
        """At the next command: TOUCHED."""
        if keys:
            self.data["asks"] = sorted({*self.asks(), *keys})
            self.save()

    def asks(self):
        kept = self.data.get("asks")
        return [k for k in kept if k in TOUCHED] if isinstance(kept, list) else []

    def asked(self, *keys):
        self.data["asks"] = [k for k in self.asks() if k not in keys]

    def sent(self):
        """{"at": the stage that stopped (None: a walk), "to": the one that it told to take again}, until one of the two is, or passes. {}: nothing told so."""
        kept = self.data.get("sent")
        return kept if isinstance(kept, dict) and isinstance(kept.get("to"), int) else {}

    def stopped_at(self, stage, name=None):
        """The reading at which this stage stopped the last time. name: at which it stopped now. Kept here, for a Pi without a network has no dates to go by."""
        kept = self.data.setdefault("stopped", {})
        before = kept.pop(str(stage), None)
        if name is not None:
            kept[str(stage)] = name
        return before

    def _forget(self, stage):
        """Every later stage: its pass, and the steps of one that stopped half way."""
        for kept in (self.data["passed"], self.data["steps"]):
            for later in [n for n in kept if int(n) > stage]:
                del kept[later]


# ------------------------------------------------------------------ the robot, as the steps reach it
class Rig:
    """Everything a step touches outside the program, in one place, so that a test can replace it."""

    def __init__(self, port=None, config=None, record=None, hands=None, say=print, wait=time.sleep, clock=time.monotonic,
                 policy=None, scripts=None, seller=None, mapping=None):
        self.log = deque(maxlen=5000)       # (when, by the recordings' clock; what), for a session that was not there
        self._port, self._say, self.wait, self.clock = port, say, wait, clock
        self.config = Path(config or HOME / "duck_config.json").expanduser()
        self.record = Path(record or RECORD)
        self.hands = hands or Hands(say=self.say)
        self.policy, self.scripts, self.seller = policy, scripts, seller
        self.mapping = Path(mapping or HOME / "soduck_gamepad.json")
        self.i2c, self.python = "/dev/i2c-1", (sys.executable,)
        self.folder = self.record           # the stage's own folder, set by run()
        self.held = None                    # the drive with the arm under power, if any
        self.leave = None                   # what the hands have to take off the robot if the stage stops now
        self.live = False                   # servos hold something without a drive (the offsets, the step tests)
        self._bus = None
        self.done = []                      # the steps passed before, and in this run
        self.gate = {}                      # what the walking simulation cleared (stage_robot.gate), once read
        self.devices = None                 # stage 1's: the IMU, the foot switches, the raw gamepad

    def say(self, text):
        self.log.append((self.clock(), text))
        self._say(text)

    @property
    def port(self):
        """The servo board's: the one given, else the one that is plugged in."""
        if self._port is None:
            from .bus import find_port
            try:
                self._port = find_port()
            except (ValueError, ImportError) as exc:
                raise Stop(str(exc), "Check the servo board's USB plug") from None
        return self._port

    @port.setter
    def port(self, value):
        self._port = value

    def old_program(self):
        """Whether the seller's walking program runs on this Pi."""
        from .boot import walking
        return walking()

    # stage 1's measurements of this Pi (stage_pi.py), here so that a test can replace them
    def guard_ms(self):
        from .stage_pi import guard_ms
        return guard_ms()

    def turn_ms(self):
        from .stage_pi import turn_ms
        return turn_ms()

    def busy(self):
        from .stage_pi import busy
        return busy(self)

    def strain(self, seconds):
        from .stage_pi import strain
        return strain(self, seconds)

    def free_mb(self):
        from .stage_pi import free_mb
        return free_mb()

    def temperature(self):
        from .stage_pi import temperature
        return temperature()

    def bus(self):
        if self._bus is None:
            from .bus import Bus, open_serial
            try:
                self._bus = Bus(open_serial(self.port))
            except Exception as exc:        # pyserial's, and the system's
                raise Stop(f"the servo board does not open at {self.port} ({exc})",
                           "Check the servo board's USB plug, and that no other program uses it") from None
        return self._bus

    def close_bus(self):
        if self._bus is not None:
            self._bus.port.close()
            self._bus = None

    def robot(self, drive):
        """The whole robot under `drive`: its controller, and the walking script's loop."""
        from .stage_robot import live
        live(self, drive)

    def infer(self):
        """The policy on a made-up observation, as a function."""
        from .policy import session as opened
        session = opened(self.policy)
        feed = {session.get_inputs()[0].name: [np.zeros(101, np.float32)]}
        return lambda: session.run(None, feed)

    def infer_ms(self, infer, times=50):
        took = []
        for _ in range(times):
            t0 = time.perf_counter()
            infer()
            took.append(1e3 * (time.perf_counter() - t0))
        return sorted(took)[times // 2]

    def shell(self, *command, timeout=600, cwd=None):
        """(exit status, output) of a program."""
        import subprocess
        try:
            done = subprocess.run(command, capture_output=True, text=True, timeout=timeout, cwd=cwd, stdin=subprocess.DEVNULL)
        except (OSError, subprocess.TimeoutExpired) as exc:
            return 127, str(exc)
        return done.returncode, done.stdout + done.stderr

    def ask(self, text):
        """By hand, then Enter. With the arm under power the controller keeps running meanwhile."""
        return self.hold_ask(f"\n>>> {text}\n    Then press Enter.")

    def yes(self, question, sheet, do=BUILDER, redo=None):
        """A question that a look or a touch answers. Asked until it is y or n; n is a stop."""
        while True:
            line = self.hold_ask(f"\n>>> {question}\n    Type y or n, then press Enter.").lower()
            if line in ("y", "yes", "n", "no"):
                return sheet.check(question, line[0] == "y", do=do, redo=redo)

    def hold_ask(self, text):
        line = self.held.ask(text) if self.held is not None else self.hands.ask(text)
        self.log.append((self.clock(), f"[typed: {line}]"))
        return line

    def file(self, name, data):
        self.folder.mkdir(parents=True, exist_ok=True)
        path = self.folder / name
        path.write_text(data if isinstance(data, str) else json.dumps(data, indent=1, default=str), encoding="utf-8")
        return path


# ------------------------------------------------------------------ the run
LIES = "Press the stop where the robot lies, one hand on the arm, for it lets go. Fold the arm onto the roof before you lift the robot."
ARM_DOWN = "Lower the arm by hand onto the roof before you let go of it, no finger between two links."
AT_STOP = {                                 # what to do with the robot itself when a stage stops half way
    1: "The robot is safe as it stands: its servos have no power.",
    2: "If the arm holds itself, support it with one hand, then press the stop. " + ARM_DOWN,
    3: "The stand holds the body. If anything holds itself, support the arm with one hand, then press the stop. " + ARM_DOWN,
    **dict.fromkeys((4, 5, 6), "If it stands on the floor with its legs stiff, a lean of some 15 degrees to its left after a walk included: bring the stand to a metre beside it if it is further off, and lay the "
                               "stop on the floor between the two. Then lift the robot by its sides, high up and close behind the arm, thumbs over the roof's edge, onto its stand. With the arm stretched out it "
                               "hangs nose down. On the stand hold it by its body with one hand and press the stop with the other: the arm drops. If it lies, leans further, or a leg has let go, do not lift it: "
                               "press the stop where it is, one hand at its body if it still stands, and fold the arm onto the roof before you lift it."),
}


def unwritten(exc):
    """(what, what to do) of a file that could not be written."""
    return (f"nothing can be written where the record is kept ({exc.strerror or exc}{f': {exc.filename}' if exc.filename else ''})",
            "Switch the computer that ran this off and on once: a card that made itself read-only can be written again then. If it says the same again, the card is full or worn out. "
            "Then start a session on this repository and show it this line")


def kept(say, write):
    """write(), at the end of a stage, where nothing may keep the robot's own end from being seen to."""
    try:
        write()
    except OSError as exc:
        say(f"not written down: {exc}")
    except KeyboardInterrupt:
        say("not written down: ended by hand")


def failed_at(rows):
    """The reading or the check that a stage's record ends with, if that is what stopped it."""
    return rows[-1]["name"] if rows and rows[-1].get("ok") is False else None


ADDRESS = re.compile(r"(?:[0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}")


def scrubbed(path):
    """A small file's text without the home folder's name and hardware addresses: they say whose computer it is."""
    home = re.compile(r"[\\/]+".join(map(re.escape, re.split(r"[\\/]+", str(Path.home())))), re.I)          # Windows' own strokes come doubled, once for each time they were quoted
    return ADDRESS.sub("<address>", home.sub("~", Path(path).read_text(encoding="utf-8", errors="replace")))


def extras(rig):
    if getattr(rig, "log", None):
        (rig.folder / "said.txt").write_text("\n".join(f"{at:.2f} {text}" for at, text in rig.log), encoding="utf-8")
    if getattr(rig, "stage", 2) != 2:                    # that one runs on a PC, which is none of a session's business
        rig.file("pi.json", computer_now(rig))


def hand_in(rig, drive=None):
    """What led to the stop, which no step has filed yet, and one file with what a session needs to find why a stage stopped: every small file of the record, the configuration, and the newest
    recordings as far as there is room. robot/tools/read_record.py reads it. The whole record would be too large to send."""
    last, pack_of = rig.folder / LAST, rig.folder / HANDED
    last.unlink(missing_ok=True)
    if drive is not None and drive.controller is not None and drive.rows:
        drive.controller.recorder.save(rig.folder / f"new_{LAST}")
        (rig.folder / f"new_{LAST}").replace(last)
    try:
        extras(rig)
    except Exception as exc:                             # they are a help, and the file is more
        with contextlib.suppress(OSError):               # said nowhere: the STOP and what to do are the last lines that the person reads
            (rig.folder / "pi.json").write_text(json.dumps({"kernel": [], "failed": f"{type(exc).__name__}: {exc}"}), encoding="utf-8")
    new, left = rig.folder / f"new_{HANDED}", HANDED_MB * 1_000_000
    files = [p for p in sorted(rig.record.rglob("*")) if p.is_file() and not p.name.startswith("new_") and p.name != HANDED]
    recordings = sorted((p for p in files if p.name.endswith(".jsonl.gz")), key=lambda p: (p != last, -p.stat().st_mtime))         # the stop's own first: a Pi without a network has no clock to sort by
    with zipfile.ZipFile(new, "w", zipfile.ZIP_DEFLATED, compresslevel=1, strict_timestamps=False) as pack:      # a Pi without a network starts in 1970
        # the stop's own first, and of the small ones the newest: after some thirty rounds of new mounts they alone would fill it
        for path in [p for p in recordings if p == last] + sorted((p for p in files if p not in recordings), key=lambda p: -p.stat().st_mtime) + [p for p in recordings if p != last]:
            size = path.stat().st_size
            if size <= left:
                left -= size
                name = path.relative_to(rig.record).as_posix()
                if path.suffix in (".json", ".txt"):
                    info = zipfile.ZipInfo.from_file(path, name, strict_timestamps=False)
                    info.compress_type = zipfile.ZIP_DEFLATED
                    pack.writestr(info, scrubbed(path))
                else:
                    pack.write(path, name, zipfile.ZIP_STORED if path.suffix == ".gz" else None)
        if Path(rig.config).is_file() and Path(rig.config).resolve() not in {p.resolve() for p in files}:       # stage 2's lies in the record
            pack.writestr("duck_config.json", scrubbed(rig.config))
    new.replace(pack_of)


ARM_PLACE = {config.ARM_IDS[j]: k for k, j in enumerate(config.ARM)}          # in a cycle's arm_goal, and behind the legs in its present
AT_THE_STOP = ("Torque_Enable", "Goal_Position", "Torque_Limit", "P_Coefficient", "Lock", "Status", "Present_Voltage", "Present_Temperature")


def servos_now(rig, stage):
    """What every servo's registers say as a stage stops, into at_stop.json: which has let go, and which answers again. Nothing here may stand in the stop's way."""
    try:
        (rig.folder / "at_stop.json").unlink(missing_ok=True)            # an earlier stop's
        bus = getattr(rig, "_bus", None)
        if bus is None or getattr(bus, "port_error", None):
            return
        ids = list((config.ARM_IDS if stage == 2 else config.ALL_IDS).values())
        rows = {name: bus.sync_read(ids, *ft.REGISTERS[name])[0] for name in AT_THE_STOP}
        servos = {i: {name: ft.decode(name, found[i]) if i in found else None for name, found in rows.items()} for i in ids}
        rig.file("at_stop.json", servos)
        return servos
    except Exception as exc:
        rig.say(f"   the servos' registers were not kept ({type(exc).__name__}: {exc})")


def spread(asked, ids, least=30):
    """Do the lost answers of a run come from the wire that all share? asked: for each cycle, the servos asked twice. At least so many, from many servos, both legs and the arm
    (behind one bad plug sit those of one cable only), and none has more than a third."""
    one = Counter(i for some in asked if some and len(some) <= len(ids) // 2 for i in some)
    lost = sum(one.values())
    return lost >= max(least, 0.01 * len(asked)) and {i // 10 for i in one} >= {1, 2, 4} and len(one) >= min(len(ids), lost) // 2 and 3 * max(one.values()) <= lost


def by_evidence(stop, drive, servos, progress):
    """What to do, where the readings before the stop speak against what its words alone suggest. None: they do not, or they do not settle it."""
    rows = list(drive.rows) if drive is not None and drive.controller is not None else []
    named = [int(i) for i in re.findall(r"servo (\d+)|\[([\d, ]+)\]", stop.what) for i in re.findall(r"\d+", " ".join(i))]
    if not servos or len(set(named)) != 1 or named[0] not in servos:
        return None
    i, now = named[0], servos[named[0]]
    if re.search(r"servos not answering: \[", stop.what):
        lost = progress.data.get("lost")
        lost = lost if isinstance(lost, list) else []
        if now["Torque_Enable"] == 1 and spread([r.get("asked_again") for r in rows], servos):
            return NOISE
        # Its torque still on: it had its supply all the time. One that started anew reads 0, and its plug is loose. A second silence on the same cable is no chance any more
        if now["Torque_Enable"] == 1 and not any(n // 10 == i // 10 for n in lost):
            progress.data["lost"] = [*lost, i]
            return "Nothing at the plugs yet: it answers again and kept its torque, so an answer was lost on its way. If it, or another on the same cable, is silent once more, the plugs are next"
        progress.data["lost"] = [n for n in lost if n // 10 != i // 10]                 # the plugs are looked at now
        return None
    limit, warm = now["Torque_Limit"], now["Present_Temperature"]
    seen = [r for r in rows if i in (r.get("load") or {})]
    if not limit or warm is None or warm >= 55 or now["Status"] or any((r.get("errors") or {}).get(i) for r in seen[-10 * config.LOOP_HZ:]):
        return None
    if "torque off by itself" in stop.what:
        while seen and not seen[-1]["load"][i]:                                         # after it let go: a leg's is noticed only seconds later
            seen.pop()
        if seen and max(abs(r["load"][i]) for r in seen[-3 * config.LOOP_HZ:]) < 0.25 * limit:
            return ("If the robot stands, hold it by its body with one hand and press the stop with the other: the arm drops. Nothing blocked that servo: it was cool and hardly loaded. So push its plugs home at both ends, the Duck switched off, "
                    "and look along its cable. For one inside the body: MAINTENANCE.md, Inside the body. If it lets go once more without a load, it gets a new one, prepared first, off the robot (MAINTENANCE.md, Changing a servo)")
    if "behind its target" in stop.what and i in ARM_PLACE:
        # Its load register is the drive that its P makes of its distance to the goal as sent, which is not the target: the sag's correction lies between
        k, seen = ARM_PLACE[i], [r for r in seen[-config.LOOP_HZ // 2:] if r.get("arm_goal") is not None and r.get("present") is not None]
        apart = min((abs(float(r["arm_goal"][k]) - float(r["present"][len(config.LEG_IDS) + k])) for r in seen), default=0.0)
        if apart > math.radians(3.0) and max(abs(r["load"][i]) for r in seen) < 0.5 * min(limit, 1000 * settle.DUTY_PER_RAD_P * (now["P_Coefficient"] or 0) * apart):
            return ("See that nothing touches the arm. But that servo hardly pushed, so more likely nothing held it. The stop, pressed as said above, starts the servo anew. "
                    "If it stays behind once more, it gets a new one, prepared first, off the robot (MAINTENANCE.md, Changing a servo)")
    return None


def computer_now(rig):
    """The Pi as a stage stops: its warmth, whether it slowed itself down, its memory and card, and what its kernel said of the USB, the card and the I2C."""
    def text(path):
        try:
            return Path(path).read_text(encoding="utf-8", errors="replace")
        except OSError:
            return ""

    def said(*command):
        try:
            return rig.shell(*command, timeout=5)[1]
        except Exception as exc:                         # a help and no more
            return f"{type(exc).__name__}"

    disk, calibration = shutil.disk_usage(rig.record), Path(rig.scripts or ".") / "imu_calib_data.pkl"
    kernel = [t for t in said("sudo", "-n", "dmesg").splitlines() if re.search(r"usb|tty|mmc|i2c|voltage|thrott|ext4", t, re.I) and not re.search("serial ?number", t, re.I)]
    return {"throttled": said("vcgencmd", "get_throttled").strip(), "temperature": text("/sys/class/thermal/thermal_zone0/temp").strip(),
            "clock_khz": text("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq").strip(), "load": text("/proc/loadavg").strip(),
            "memory": [t for t in text("/proc/meminfo").splitlines() if t.startswith(("MemTotal", "MemAvailable", "SwapFree"))],
            "up_s": text("/proc/uptime").split(" ")[0], "card_free_mb": disk.free // 1_000_000, "system": text("/etc/os-release").split("\n")[0], "machine": platform.release(),
            "python": sys.version.split(" ")[0], "calibration_sha256": hashlib.sha256(calibration.read_bytes()).hexdigest() if calibration.is_file() else None,
            "kernel": kernel[-40:]}


def load_up(config):
    from .armprep import load_config
    return load_config(config).get("stage_3_up") or (0.0, 0.0, 1.0)


def heard_from_none(rig, stage):
    """Where not one servo answers, the stop that says why: the stop button, the supply or the servo board's cable, and not the plugs of
    the servo that happened to be asked. None where one answers. At stage 2 there are the arm's alone."""
    try:
        bus = rig.bus()
        if bus.read_each(list((config.ARM_IDS if stage == 2 else config.ALL_IDS).values()), "ID"):         # late answers count: it is there
            return None
        broken = getattr(bus, "port_error", None)
        return Stop(f"the servo board's USB port fails: {broken}", USB_CABLE) if broken else Stop("no servo answers", ALL_SILENT)
    except PortError as exc:
        return Stop(str(exc), USB_CABLE)
    except (BusError, Stop, OSError):
        return None


@steady()
def run(stage, steps, rig, again=False, now=lambda: time.strftime("%Y-%m-%d %H:%M:%S"), digest=None, hand_on=None, name=None):
    """Take the steps of one stage. Returns 0 for PASS and 1 for STOP. hand_on(progress): what a pass has to write besides, before it counts.
    name: of some steps taken by themselves, with a record of their own (cli.cmd_gamepad)."""
    say, called = rig.say, name or f"stage {stage}"
    progress = Progress(rig.record, digest or program_digest())
    rig.folder = rig.record / f"stage{stage}"
    rig.progress, rig.stage = progress, stage
    sheet = Sheet(say, rig.clock)
    done = [] if again else [k for k in progress.steps(stage) if any(s.key == k for s in steps)]
    if not again and not done and progress.data["steps"].get(str(stage), {}).get("done") and progress.data["steps"][str(stage)].get("digest") != progress.digest:
        say("The program is another one than the one that began this stage, so it starts from its first step")
    began = now()
    verdict, stop, begun = "STOP", None, False
    stands, sent = False, progress.sent().get("to") == stage             # the last stop told to take this one again: its pass does not stand
    try:
        rig.folder.mkdir(parents=True, exist_ok=True)
        if stage != 2 and progress.fell() is None and progress.floor() is not None:
            on_floor = progress.floor()
            try:
                rig.yes(UPRIGHT.format(place(on_floor)), sheet)
            except Stop:
                progress.set_fell(on_floor)
                if stage == 1:                           # the look comes before it, and it goes on at the next run
                    raise Stop(progress.where_it_fell(), FELL) from None
            else:
                progress.off_floor()
                stands = stage > 2 and not again and not sent and progress.passed(stage)       # a later stage stopped there, and nothing fell: this one's pass is as good as before
        if stage > 2 and progress.fell() is not None:
            raise Stop(f"{progress.where_it_fell()}, and stage 2 has not been passed since", FELL if progress.data.get("look") else LOOKED_NOW)
        if stage > 3 and progress.data.get("unmended"):      # a repair needs the stages before
            raise Stop(*UNMENDED)
        if stage > 3 and progress.data.get("look"):
            raise Stop(*UNLOOKED)
        if progress.data.get("look"):                    # said while the arm is off, and not first at stage 4
            say(f"\nNote: {UNLOOKED[0]}. {UNLOOKED[1]}. Without it stage 4 does not begin, and with the arm on it has to come off once more.")
        if stage == 2 and "offsets" in done:                 # the PC does not know what happened to the arm since: it would go on with the zeros of before
            progress.ask("arm")
        stands = stands or stage > 2 and not again and not sent and progress.asks() and progress.passed(stage)
        for key in progress.asks() if stage > 1 else ():     # in yaw and sideways a hip's moved zero, say, shows in nothing that is read later
            if key in progress.asks() and (key not in ("horn", "lead", "cells") or stage > 2):       # an answer before it may have settled it
                first, question = TOUCHED[key]
                try:
                    rig.yes(question, Sheet(say))        # an answer, and no reading of this stage
                except Stop:
                    progress.changed(key)
                    if key in ("horn", "body"):          # mended or built anew: what tipped it before may stand now (stage_robot.leave_out)
                        nothing_left_out(rig.config, rig.record)
                    done = done if first > stage else [] if again else progress.steps(stage)
                progress.asked(key)
                progress.save()
        if stage > 3 and progress.data.get("look"):          # one of the answers was that it fell
            raise Stop(*UNLOOKED)
        if stands and progress.passed(stage):
            say(f"\nNothing was touched, so stage {stage}'s pass stands: nothing to measure again. To take it all the same, run the same command once more.")
            return 0
        if stage > 1 and not progress.passed(stage - 1):
            for n in range(3, stage):
                if str(n) in progress.data["passed"] and not progress.passed(n):
                    raise Stop(f"stage {n} passed with another version of the program or its motions", f"Run stage {n} again first")
            first = next(n for n in range(1, stage) if not progress.passed(n))
            raise Stop(f"stage {first} has not passed", f"Run stage {first} first")
        begun = True
        if stage > 1:
            say("\nLines that begin with a dot are the program talking to itself: nothing to do for them.")
        progress.withdraw(stage)
        if again:                           # broken off, it goes on in this run and not in the one before
            progress.set_steps(stage, [])
        rig.done = done                     # a step may take what follows it back out
        for n, step in enumerate(steps, 1):
            if step.key in done and not step.every:
                say(f"[{n}/{len(steps)}] {step.title}: passed before")
                continue
            say(f"\n[{n}/{len(steps)}] {step.title}")
            sheet.step = step.key
            step.run(rig, sheet)
            parts = progress.parts(stage) if step.key in done else ()       # of the step that is still to come
            if step.key not in done:
                done.append(step.key)
            progress.set_steps(stage, done, parts)
        if {s.key for s in steps} <= set(done):
            verdict = "PASS"
    except Stop as exc:
        stop = exc
    except Refused as exc:
        from .drive import what_to_do
        stop = Stop(str(exc), what_to_do(str(exc), "Do what the line above says"))
    except PortError as exc:
        stop = Stop(str(exc), USB_CABLE)
    except BusError as exc:
        stop = Stop(f"the servos: {exc}", "Check the servo leads' plugs with the power off")
    except (KeyboardInterrupt, EOFError):
        stop = Stop(BY_HAND, "First do what the paragraph above the word STOP says" if stage > 1 else "Nothing needs to be done first")
    except Exception as exc:                # a fault of this program is a STOP too, never a pass
        text = traceback.format_exc()
        full = isinstance(exc, OSError) and exc.errno in (errno.ENOSPC, errno.EROFS, errno.EDQUOT)       # or one that the system has made read-only
        stop = Stop(*unwritten(exc)) if full else Stop(f"the stage's command failed ({type(exc).__name__}: {exc})")
        kept(say, lambda: rig.file("error.txt", text))
    if stop is not None and stage > 1 and SILENCE.search(stop.what) and not re.search("^fallen|still answering", stop.what):
        with deaf():                                     # a second Ctrl-C here would leave the servos holding, and nobody told
            none = heard_from_none(rig, stage)
        if none is not None:
            none.redo, none.first = stop.redo, stop.what
            stop = none
    if stop is not None and stop.redo is not None:
        keys = [s.key for s in steps]
        again = keys.index(stop.redo) if stop.redo in keys else 0
        done = [k for k in done if keys.index(k) < again]
        kept(say, lambda: progress.set_steps(stage, done))
    held = rig.live or (rig.held is not None and rig.held.powered)
    try:
        if rig.held is not None:
            rig.held.stand_still()          # a walk is not cut off in mid-stride
            if stop is not None and stage > 2:           # the stop is pressed as it tips over, or its arm is held back as it lands: it lies a moment later, and a y would clear it of that
                tells = rig.held.look_on(load_up(rig.config), 3.0 if stop.what == "no servo answers" else 1.0)
                if stage == 3 and (not tells or "IMU" in stop.what) and not stop.what.startswith("a start check"):      # there no servo holds yet. The later stages have written that down before
                    progress.set_floor(stage)
    except (Exception, KeyboardInterrupt) as exc:
        say(f"the walk was not brought to a stand ({type(exc).__name__}: {exc})")
    try:
        if rig.held is not None:
            rig.held.close()
    except (Exception, KeyboardInterrupt) as exc:
        say(f"the recording was not saved ({exc})")
    drive, rig.held = rig.held, None
    if stop is not None and stage > 1 and stop.what != BY_HAND:
        with deaf():                                     # now, for the next thing that the person does is to press the stop
            servos = servos_now(rig, stage)
            try:
                stop.do = by_evidence(stop, drive, servos, progress) or stop.do
            except Exception as exc:                     # the advice for its words stands
                say(f"   the readings before it were not looked at ({type(exc).__name__}: {exc})")
    if stop is not None and stage > 2 and (stop.what.startswith("fallen") or getattr(getattr(getattr(drive, "controller", None), "fall", None), "fallen", False)):
        stop = Stop(stop.what if "fallen" in stop.what else f"{stop.what}; and the robot fell", FELL)
        kept(say, lambda: progress.set_fell(stage))
    here = failed_at(sheet.rows) if stop is not None else None
    if begun and stop is not None:
        before = progress.stopped_at(stage, here)
        if told := [int(n) for n in re.findall(r"tage (\d) again", stop.do)]:
            progress.data["sent"] = {"at": stage, "to": min(told)}
        kept(say, progress.save)
    if begun and here is not None and here == before and not stop.do.startswith(FELL) and "session on this repository" not in stop.do:
        stop.do += f". It stopped at the same reading the last time. If you had done this then, {BUILDER[0].lower()}{BUILDER[1:]}"
    if stop is None and verdict != "PASS":
        stop = Stop("a step was taken back and not taken again")
    record = {"stage": stage, "verdict": "PASS", "began": began, "ended": now(), "program": progress.digest, "count": progress.data.get("saved", 0),
              "readings": sheet.rows}
    name = f"stage{stage}_{began.replace(':', '').replace(' ', '_')}.json"
    if stop is None:                        # a pass that is not written down is none: all of it is there before the last name is given
        try:
            draft = rig.file(name + ".new", record)
            progress.set_passed(stage, record["ended"], hand_on)
            draft.replace(rig.folder / name)
            for old in (HANDED, LAST, "said.txt", "pi.json", "at_stop.json"):                   # an earlier stop's. Until then they stay: the same command may be run again before they are looked at
                (rig.folder / old).unlink(missing_ok=True)
        except OSError as exc:
            stop = Stop(*unwritten(exc))
    if stop is not None:
        record |= {"verdict": "STOP", "stopped_at": sheet.step, "what": stop.what, "do": stop.do} | ({"first": stop.first} if getattr(stop, "first", None) else {})
        kept(say, lambda: rig.file(name, record))
    if stop is None:
        say(f"\nPASS: {called}. Every reading was inside its limit.")
        return 0
    if stop.what == BY_HAND and stage > 1 and not held:      # at a prompt before the servos take hold
        stop.do = "Press the stop and leave it pressed, the other hand on the arm: if it held itself, it drops"
    if held or stage == 1:
        first_that = stage in (2, 3)                     # a weight in the jaw comes off before the arm is lowered; the cube can wait
        lies = stage == 3 and stop is not None and stop.do.startswith(FELL)               # it went over with its stand
        say("\n" + " ".join(t for t in (rig.leave if first_that else "", LIES if lies else AT_STOP[stage], "" if first_that else rig.leave) if t))
    if stop is not None and stage > 1:
        kept(say, lambda: progress.ask(*sent_to(stop, stage)))
    first = next((n for n in range(1, stage) if not progress.passed(n)), stage)
    goes_on = " Then run the same command again: it goes on from here."
    if stop.do.startswith(FELL):
        then = ""
    elif stage > 2 and "take stage 2 again" in stop.do:
        then = " After a new stage 2 come stage 3 and those after it. Without one, run the same command again: it goes on from here."
    elif not begun and re.match(r"Run stage \d", stop.do):
        then = f" Then the stages after it, up to stage {stage}."
    elif begun and first < stage:
        then = f" Then take stage {first} again, and those after it."
    elif stage > 2 and re.search("expansion board|IMU's board has come loose, and press|plug at the Pi", stop.do):
        then = " If the Pi, its board, the IMU or a foot switch's plug was touched for it, take stage 1 before the arm goes back on, and then stages 2 and 3. If only the arm came off, stages 2 and 3." + goes_on
    elif "stage.sh prepare" in stop.do:
        then = " Then the stages that this command names at its end, and this one after them."
    elif stage > 2 and "nside the body" in stop.do:
        then = " If the arm came off for it, take stages 2 and 3 first." + goes_on
    else:
        then = goes_on if name is None else " Then run the same command again."
    if begun and progress.floor() is not None and then:
        then = " If the robot fell, look it over before anything else (MAINTENANCE.md, After any fall)." + then
    say(f"\nSTOP: {called}, {stop.what}\nWhat to do: {stop.do}.{then}")
    if begun and stop.what != BY_HAND:         # a command that did not begin has nothing to add to what the stop before it left. Last: the person has been told by now, and it takes the Pi some seconds
        try:
            hand_in(rig, drive)
        except (Exception, KeyboardInterrupt):           # the stop has been written down; this is a help and no more
            for new in rig.folder.glob("new_*"):
                kept(lambda text: None, new.unlink)
    return 1
