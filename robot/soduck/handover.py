"""Stage 2 runs on the owner's PC, the others on the Duck's Pi: what each side takes over from the other.

The PC needs the calibration file and the pass of stage 1; robot/stage.sh fetches both after every stage on the Pi. The Pi needs what
stage 2 found: the arm's directions, zeros and stop figures, its bus timing and its pass. It takes them once, at the start of a
later stage, and only if they rest on the stage 1 that it has itself: after another stage 1, stage 2 is run again.
"""

import json
import os
import time
from pathlib import Path

from . import armprep, config as joints_of, stage
from .files import stored

FOUND = ("arm_signs", "arm_offsets", "saturation")       # what stage 2 stores in duck_config.json
FILE = "for_the_duck.json"


def _read(path):
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def to_pc(fetched, config, progress):
    """Before stage 2, on the PC. fetched: the folder with the Pi's stages.json and duck_config.json as last copied from it.
    What stage 2 itself has stored in `config` stays; a stage 2 that begins anew measures all of it again, and moves under the predicted figures till then."""
    known = _read(Path(fetched) / "stages.json") or {}
    first = (known.get("passed") or {}).get("1")
    theirs = _read(Path(fetched) / "duck_config.json")
    if first is None or theirs is None:
        progress.withdraw(1)
        return
    if progress.data["passed"].get("1") != first:
        progress.withdraw(1)
        progress.data["passed"]["1"] = first
        progress.data.pop("known_asks", None)
        progress.save()
    theirs_ask = [k for k in ("body", "mount", "arm", "forearm", "shoulder") if k in (known.get("asks") or ()) or k == "body" and known.get("floor") is not None]         # asked before the arm goes back on, for stage 1 is taken without it
    if theirs_ask != progress.data.get("known_asks", []):        # once each: a y stands until the Duck is asked itself, and an n has taken stage 1's pass back
        # what stage 2 measures itself is asked only of one left half way: it would go on with the old zero, and its pass calls them measured
        progress.ask(*(k for k in theirs_ask if k not in progress.data.get("known_asks", []) and (k in ("body", "mount") or progress.steps(2))))
        progress.data["known_asks"] = theirs_ask
        progress.save()
    progress.data["look"] = bool(known.get("look", "fell" in known))      # said before the arm goes on (stage.run)
    progress.data["known_floor"] = known.get("floor") is not None               # for pack(): this stage 2 comes after what ended on the floor
    progress.save()
    own = _read(config) or {}
    config = Path(config)
    config.parent.mkdir(parents=True, exist_ok=True)
    kept = {k: v for k, v in theirs.items() if k not in FOUND} | {k: own[k] for k in FOUND if k in own}
    stored(config, json.dumps(kept, indent=2) + "\n")


def begun(progress, folder, when=None, fetched=None):
    """Stage 2 is taken again: until it passes, the Pi is told that there is no pass, and which ones this PC knew of."""
    folder, when = Path(folder), when or time.strftime("%Y-%m-%d %H:%M:%S")
    folder.mkdir(parents=True, exist_ok=True)
    theirs = _read(Path(fetched) / "stages.json") if fetched is not None else None
    before = _read(folder / FILE) or {}
    ends = [p for p in (progress.data["passed"].get("2"), ((theirs or {}).get("passed") or {}).get("2"), before.get("passed")) if p is not None]
    stored(folder / FILE, json.dumps({"after": progress.data["passed"].get("1"), "passed": None, "at": when, "ends": [*before.get("ends", ()), *ends]}))


def pack(config, progress, folder):
    """After a pass of stage 2, on the PC: the file that goes to the Pi."""
    data = armprep.load_config(config)
    if progress.data.pop("known_asks", None) is not None:    # answered for this pass. After the next one's fall it is asked anew
        progress.save()
    path = Path(folder) / FILE
    ends = (_read(path) or {}).get("ends", [])               # the passes that this one follows (begun), whatever the PC's clock says
    stored(path, json.dumps({"ends": ends, "after_floor": bool(progress.data.get("known_floor")), "after": progress.data["passed"]["1"], "passed": progress.data["passed"]["2"],
                             "config": {k: data[k] for k in FOUND}}, indent=1))
    return path


def to_pi(record, config, progress, say=print):
    """Before stage 3 and later ones, on the Pi: stage 2's pass and what it found, once."""
    found = _read(Path(record) / "stage2" / FILE)
    if found is not None and "passed" in found and found["passed"] is None:
        theirs = progress.data["passed"].get("2")
        if isinstance(theirs, dict) and theirs not in found.get("ends", ()) and str(theirs.get("at") or "") > str(found.get("at") or "~"):     # left on another PC before this pass
            return False
        if progress.passed(2):
            progress.withdraw(2)
            say("stage 2 was begun again on the PC and has not passed since")
        return False
    if found is None or progress.data["passed"].get("2") == found.get("passed"):
        return False
    # Taken once already, and another one since, or taken back, for the arm came off its horn: it does not come again from an old file, this PC's or another's.
    if found.get("passed") == progress.data.get("void") or found.get("passed") in progress.data.get("taken", ()):
        return False
    if found.get("after") != progress.data["passed"].get("1") or not all(k in (found.get("config") or {}) for k in FOUND):
        if not progress.passed(2):
            say("this PC's stage 2 came after another stage 1 than the one that the Duck has: it is not taken. Stage 2 comes again")
        return False
    before = progress.data["passed"].get("2")
    held, new = (p.get("at") if isinstance(p, dict) else None for p in (before, found["passed"]))
    if held and new and str(new) < str(held) and before not in found.get("ends", ()):                 # never brought here, and another PC has taken stage 2 since
        say(f"this PC's stage 2 of {new} is older than the one that the Duck has, of {held}: it is not taken")
        return False
    armprep.merge_config(config, **{k: found["config"][k] for k in FOUND})
    progress.data["taken"] = [*progress.data.get("taken", ()), found["passed"]]
    progress.data["passed"]["2"] = found["passed"]
    progress.withdraw(3, steps_too=True)
    if progress.sent().get("to") == 2:
        del progress.data["sent"]
    progress.asked("arm", "forearm", "shoulder")             # measured since
    (Path(record) / "last_out.json").unlink(missing_ok=True)      # and the reach that tipped last was before it
    if progress.floor() is not None and found.get("after_floor"):        # it fell and the PC's stage 2 came at once: asked at stage 3, a fall would take this new pass back
        progress.off_floor()
        progress.ask("body", "fell")                     # and whether it did fall: nobody has asked
    progress.save()
    say("stage 2's zeros and figures are stored on the Duck")
    return True


def servos_new(joints, record=None, config=None, on_pc=False):
    """`stage.sh prepare JOINT` has prepared these servos: whether they went in is asked before the next stage or walk, for a new one has another zero.
    On the Duck after stage 2's findings are taken over. on_pc: before stage 2 there, which measures the arm itself unless it was left half way."""
    record = stage.RECORD if record is None else record
    progress, keys = stage.Progress(record, stage.program_digest()), set()
    if not on_pc:
        to_pi(record, config or os.path.expanduser("~/duck_config.json"), progress)
    for joint, _, measured in (j.partition(":") for j in joints):            # measured: stage 2 has passed since
        if joint in joints_of.LEG_IDS and not on_pc:
            keys.add("horn")
        if not measured and (joint not in joints_of.LEG_IDS or "_hip_" in joint) and (not on_pc or progress.steps(2)):        # for a hip servo the arm comes off
            keys.add("arm")
        if joint == "shoulder_yaw" or joint.endswith(("_hip_yaw", "_hip_roll")):          # the body is opened
            keys.add("body")
    progress.ask(*(k for k in keys if progress.passed(stage.TOUCHED[k][0]) or progress.steps(stage.TOUCHED[k][0])))
    progress.save()


def not_brought_up(record=None, config=None):
    """Before a walk, on the Pi: stage 2 can have been taken again on the PC, or begun, since the last stage here."""
    record = stage.RECORD if record is None else record
    try:
        to_pi(record, config or os.path.expanduser("~/duck_config.json"), stage.Progress(record, stage.program_digest()), lambda *a: None)
    except OSError as exc:
        return f"the Duck's card cannot be written ({exc})"
    return stage.not_brought_up(record)
