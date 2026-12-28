"""Stages 3 to 6: the whole robot on its own battery (BRINGUP.md).

Stage 3 on the stand, feet off the ground. Stage 4 standing on the floor template, on the tether. Stage 5 walking on the
tether. Stage 6 the floor pickup. Each starts with the robot on its stand, the soles on the blocks and the arm on its pad,
because that is a posture the program starts from (robot/stage.sh asks for it before the Duck is switched on); from there the legs hold themselves and the robot is lifted where it goes.

What the walking simulation settles arrives as data, and nothing here needs a change for it: the walking hub in
data/motions.json, and data/walk_gate.json, which names the policy cleared for the tethered walk and the limits the simulation
gives (gate()). Without that file stage 5 stops before anything moves. The policy's contract and clearance are looked for as
in every live run (soduck/policy.py).
"""

import contextlib
import hashlib
import itertools
import json
import math
import re
import statistics
import sys
import time
from collections import Counter
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from . import armprep, config
from . import arm as armlib
from . import controller as controller_at
from . import feetech as ft
from . import gamepad as gp
from . import hwi as hwi_at
from . import library as stored_motions
from . import modes as modes_at
from . import policy, watches
from . import settle as settling
from .drive import LIES_DEG, Drive, Unheard, pad_gone, what_to_do
from .files import stored
from .stage import ALL_SILENT, BUILDER, FELL, LEG_HELD, NOISE, OTHER_PAD, PLUGS, SILENCE, Sheet, Step, Stop, learned_pad, spread
from .stage_arm import ON_TARGET_DEG, drop_rows, held_deg, jog_all_ways, keep_loads, save_rows

GATE = Path(__file__).resolve().parent / "data" / "walk_gate.json"
SLOW_LINK = "See that no other program runs on the Duck's computer, and that the USB cable from the Pi sits in the servo board and at its other end (MAINTENANCE.md, Inside the body)"
POLICY_FILES = "Put the cleared policy file (its SHA-256 begins {}) and its .contract.json anywhere in this PC's home folder, and see that ~/.so-duck holds no other policy.onnx. Then run the same command again: it finds both"
TOUCH = "See that nothing touches the robot"
PAIR_DEG = 4.0                          # a leg joint against the other leg's: height, place fore and aft and nose up or down do not show in it, and
                                        # in the hips' yaw and roll nothing of it does. 3 mm to one side with 1 degree of lean makes up to 3.5 at a knee (spikes/stand/REPORT.md)
LOOK_DEG = 90.0                         # (call) unless the walking simulation gives a closer one (walk_gate.json, look_ahead_deg_max)
SOLES_DEG = 1.0                         # the soles against each other: what the reaches were tried with in simulation
TURNED_DEG = 4.0                        # (call) both hips' yaw off the same way: a trunk turned on the stand by as much, or both zeros. Nothing later on sees that
SIDE_DEG = 2.0                          # (call) the soles against each other sideways, from which on the feet are seated once more
APART_DEG = modes_at.SOLES_TWIST_DEG - 0.5      # (call) at stage 3: the program walks on no more than its own limit, and reads up to half a degree otherwise
ZEROS_SET = "zeros_set.json"             # what trim replaced, in stage 3's folder
ALIKE_DEG = 8.0                         # (call) both legs' horns off alike, and the trunk's 2 mm and 2 degrees: more is a trunk off its place
TRUNK_SHARE = 0.25                      # (call) of what both legs' joints read alike, against the stand's posture: the trunk lies off its place by some 2 degrees, a horn by some 3
AGAIN_DEG = 2.5                         # (call) a leg joint at two seatings, the robot lifted off in between: a foot turned by a degree in its outline moves its hip yaw by as much
TRUE_DEG = 0.3                          # the stand by the angle gauge, as STAND_OUT has it
TURNED_MM = 3.0                         # (call) the trunk against the plate's edge, over the plate's 84 mm: 2 degrees
SEATED_DEG = 1.0                        # (call) the same twist on the blocks, read a second time: a heel that stood up the first time shows in it
PLAY_DEG = 1.0                          # (call) an arm joint in a walk beyond what its simulation had, which knows no play: half the gears' and what their friction holds
WORN_DEG = 2.0                          # (call) a leg joint that moves to and fro by this as the robot stands on the policy: 1.4 with 1 degree of play in the gears, 2.6 with 2
SLIPPED_DEG = 2.0                       # (call) the twist between the soles at a stand on the policy against stage 3's: both feet lie flat each time, so only a zero
                                        # moves it, and the readings differ by up to half a degree each. From SOLES_DEG on it is read once more, on another spot
STAND_DEG = 8.0                         # each leg joint against the stand's posture: a trunk 5 mm and 2 degrees off every way makes 7.4
IDLE_V = 0.5                            # (call) the servos' own voltage readings against each other, with nothing drawing current. They read in steps of 0.1 V, each a step or
                                        # so off by itself, and the furthest of seventeen counts. What each is off by is taken out of every later reading
NO_WARMTH = "If the room is that cold, let the robot stand in a warm one for an hour. If it is not, servo {} does not read its own warmth, and nothing would stop it from burning: " + BUILDER
COLD_C = 5                                             # (call) no lived-in room is colder, and a sensor that broke off reads 0
STAND_OUT = ("Hold the angle gauge against the stand, set to zero on its board: the post's wide side reads 90 degrees and the plate under the belly level, "
             "both within 0.3 from side to side, and the plate never nose up. Put card under the low side. The trunk lies with its sides 20 mm past the plate's edges, the same left and right. ")
PLATE_MID = "Seen from above the plate lies 14 mm from each block, in front and behind, within 1 mm: a beam that points askew moves both legs. "
SET_DOWN = "Lift the robot off, the tail first. " + STAND_OUT + "Set it down so, both feet in anew. "
SET_DOWN_TIED = "Take the hold-down cord off and lift the robot off, the tail first. " + STAND_OUT + "Set it down so, both feet in anew, and the cord on again. "
SOLES_OFF = "See that both foot switches close. Set the robot on a floor that is level, turned the other way round. If it reads the same there, a leg's zero is off, or, where both soles read alike, the IMU's board sits tilted: " + BUILDER
LEVEL_DEG = modes_at.FLOOR_DEG - 0.5    # (call) the trunk on the stand, by the accelerometer with its own error: with more the program would take a level floor for a slope
LEGS_DEG = 5.0                          # (call) legs that hold, against their posture
DROP_V = 0.45                           # WIRING.md: the arm's own lead; good plugs give 0.2 to 0.35
SAG_V = 0.3                             # (call) at 1.1 to 1.3 A; walking takes PEAK_A in one cycle of a hundred, and the 5 V regulator needs some 6 V
PEAK_A = 6.6                            # spikes/walking/leg_load.txt, the supply current's 99th percentile on the walking policy of this robot
TIRED_V = 0.15                           # (call) a minute of the arm takes some hundredths of a volt from a sound battery; what does not come back at once is missing from its sag
LOADED_A = 0.15                         # (call) with less than this more from the battery than at the hub, the servos' 0.1 V steps say nothing of its sag
FULL_V = 8.1                            # (call) what two full cells still read on the robot, 8.4 V by themselves: a walk that needs more could never start
MEAN_A = 2.6                            # of the same walks the mean: what the cells give way by over a minute goes with it
COOL_C = 18                             # (call) colder cells give way much more: a sound pack at 10 C may take twice what it takes at 25
LEG_FEED_V = 0.8                        # (call) and one leg's servo lower than its twin in the other leg by: a plug on the way to it. The twins share the load over a step, not its sides
WARMER_C = 12                           # (call) a leg's servo beside its twin: a joint that rubs. No criterion, for the robot leans to its left and turns
FLICKERS = 20                           # (call) single open cycles of one foot switch while the robot stands: a dirty or loose contact
LEGS_FEED_V = 0.6                       # (call) in a walk the legs' servos read lower than the arm's by the drop in the legs' own feed: some 0.3 V along sound cables, 1.5 with half an ohm in it
REGULATOR_V = watches.REGULATOR_V
AMP = 0.0065                            # A per count of Present_Current
MISSED_SHARE = 1e-3                     # (call) of the loops. The program asks once more in the same cycle, so what is lost in one alone does no harm
ASKED_ALL = 3e-3                        # (call) of the cycles, in which most of them had to be asked twice: a lost question now and then, or the one plug that carries them all
ASKED_SHARE = 1e-2                      # (call) of a motion's or a walk's cycles, in which something was asked for twice: more is a plug that is working loose
LATE_MS = 80.0                          # (call) one arm joint's delay beyond the middle one's: friction and sag leave a sound one up to some 40 out
BOARD_FIT_DEG, BOARD_INFO = 30.0, 1.5   # (call) leans that tell the board's turn: up to so many deg, for a sole that tips tips further out; and how much of them (the sum of their squared sines)
LOOP_MS, NEAR_MODEL_MS = 15.0, 2.0
PERIOD_MS, LATER_MS = 25.0, 40.0        # (call) the loop's period: of 95 and of 99 cycles in a hundred. A small Pi with a radio on it is late now and then
LONGEST_S = 0.1                         # (call) no single cycle of a walk later than this: as long as the program lets the IMU be silent
PROBE_S = 120.0
PAD_AWAKE_S = 480.0                     # (call) gamepads switch themselves off after some quarter of an hour untouched
ON_STAND_DEG = 8.0                      # (call) crooked, it slides off as its legs let go. The two floors differ by less
STILL_RAD_S = 0.1                       # (call) a hand that holds it turns it faster
OFF_PLATE_DEG = 5.0                     # (call) the stand gives by a quarter of a degree (spikes/stand/REPORT.md): with more the belly is off its plate
CARRIED_S = 0.3                         # (call) a robot carried by hand turns faster than drive.TURNS_RAD_S for longer than this in all; one that is knocked does not
LEAN_DEG = 3.0                          # (call) standing, while the arm moves
LIGHT_S = 10.0                          # (call) a far reach is out for some seconds; a foot that is up for all of one is no light foot
LIGHT_DEG = 2.0                         # (call) the trunk so near to how its legs have it on flat soles: a sole whose switch opened then lies on the floor, lightly
BOARD_DEG = 8.0                         # (call) by how much the IMU's board may sit turned about the vertical in the trunk. Stage 1 cannot tell: it tips the
                                        # robot by hand. The far reaches can: a trunk that leans by 55 degrees reads 3 degrees to one side for each 3.7 of it
FIT_DEG, FITTED = 1.0, 3                # (call) a joint's delay counts where the servo that was fitted goes as it went, within so much; of the arm's six, so many
PICKUPS = 5                             # (call)
PICKUP_S = 240.0                        # (call) at each rest the correction may come round three times, and the guard looks at the way for some six seconds each time
CUBE_JAW_DEG = (config.JAW_CLOSED_DEG, 5.0)      # on the 20 mm cube the jaw stands 3.3 degrees open, as far from either end; empty, the squeeze takes it to 0.8
ON_THE_CUBE = "Set the cube into its square anew, turned as the square is. If it repeats, look at the tips as they close on it: if they stop short of it, or press it askew, the jaw's zero has moved, and stage 2 is taken again"


# ------------------------------------------------------------------ the drive
def robot(rig):
    """The program as it will run: the walking script's loop with this stage as its terminal."""
    if rig.held is not None:
        return rig.held
    drive = Drive(rig)
    rig.robot(drive)
    rig.held = drive
    if not drive.controller.start_checks_ok:
        failed, do = drive.controller.start_failed, "Do what the failed check names"          # a file, a device or the runtime
        raise Stop(f"a start check failed: {failed}", what_to_do(failed, do) if re.search("not answering|not read from|IMU status", failed) else do)
    return drive


def live(rig, drive):
    """Rig.robot on the Pi: soduck.walk's RLWalk in the fork's scripts folder."""
    import os
    from .walk import upstream_rlwalk
    rig.close_bus()
    os.chdir(rig.scripts)
    try:
        policy.load_cleared(rig.policy, policy.load(rig.policy))
    except policy.Refused as why:
        raise Stop(str(why), POLICY_FILES.format((gate(rig) or {"policy_sha256": "not named yet"})["policy_sha256"][:12])) from None
    walker = upstream_rlwalk(rig.scripts)(str(rig.policy), duck_config_path=str(rig.config), action_scale=0.25, pid=[30, 0, 0], control_freq=50,
                                          pitch_bias=0, serial_port=rig.port, soduck={"terminal": drive, "say": drive.say, "every_reach": getattr(rig, "stage", None) == 3})
    walker.hwi.record_electrical = True
    drive.controller, drive.once, drive.walker = walker.controller, walker.once, walker
    rig._bus = walker.hwi.bus
    walker.hours.quiet = True                            # the stage has its own look at the mount, and says itself what comes next
    walker.begin()
    drive.finish = walker.finish                         # the hours walked, saved when the drive closes


def known_pad(rig, drive):
    """Stage 1 learned where this gamepad has its controls. Another one may count its sticks the other way: pushed forward, the robot was told to walk back."""
    now, learned = getattr(drive.controller.pad, "stranger", None) or getattr(drive.controller.pad, "name", None), learned_pad(rig.record)
    if now and learned and now != learned:
        raise Stop(f"another gamepad than stage 1 learned: {now} in place of {learned}", OTHER_PAD)


def begin(rig, sheet):
    """Park with the arm on its pad and the legs at the stand's posture, then the legs take the weight off the blocks."""
    drive = robot(rig)
    known_pad(rig, drive)
    if drive.powered:
        return drive
    rig.ask("The arm lies on its pad with the jaw closed, the soles in their outlines on the blocks. Hands clear: the servos take hold now.")
    rig.live = True                                      # until the servos have been read without torque (end): whatever goes wrong in between is told what to hold
    drive.type("start", lambda: drive.powered and drive.machine.mode in ("park", "arm"), "the start", 5.0)
    drive.run(1.5)
    legs_reading(sheet, drive, "the legs hold their posture within")
    rig.ask("The legs hold themselves. Pull both blocks out from under the feet, then hands clear: the feet hang free, and the legs may move a little.")
    drive.run(0.5)
    sheet.check("both feet hang free", drive.controller.last_feet == [False, False], drive.controller.last_feet, "See that the blocks are away and nothing is under the feet. If a foot hangs free and its switch still reads closed, it sticks: press that sole and let it go a few times")
    legs_home(drive)
    legs_reading(sheet, drive, "hanging, the legs hold their stance within")
    return drive


def legs_home(drive):
    """The stand and the blocks set the legs to a few degrees; the stored motions start from the stance's own angles."""
    if drive.machine.mode != "park":
        return
    for attempt in (1, 2, 3):
        if attempt > 1:
            drive.ask("\n>>> A foot touches something. Clear what is under the feet, or set the robot on its stand anew, so that both hang free: the hold-down cord off first where it is on, the tail lifted first, and the cord on again. Then hands off: on Enter the legs move.")
        drive.linked()
        drive.lines.append("legs")
        for _ in range(round(10 * config.LOOP_HZ)):
            drive.cycle()
            if any("the legs stand at their stance" in t for t in drive.heard):
                drive.run(0.5)
                return
            if any("neither stance" in t or "no checked" in t for t in drive.heard):
                raise Stop("the legs stand too far from their stance", "Set both feet into their outlines on the blocks anew, before the stop is released")
            if any("the legs hold where" in t or "deg off" in t for t in drive.heard):
                break
    raise Stop("the legs did not reach their stance", "See that nothing is under the feet, and that no foot switch sticks")


def unpark(drive):
    if drive.machine.mode == "park":
        catches = "first hold the robot by its body, then press the stop: at the stop its legs go limp too" if any(drive.controller.last_feet or ()) else "press the stop: the arm drops"
        drive.ask(f"\n>>> Hands clear of the robot: on Enter the arm comes off its pad. Watch that no cable catches on it or on the stand: if one does, {catches}.\n    Then press Enter.")
        drive.type("unpark", drive.resting, "the way off the pad")
    drive.settle("the hub")
    jaw_closed(drive)                                    # a hand may have shut it further: does it move at all?


def jaw_open(drive, rad):
    drive.type("jaw open", lambda: drive.controller.hwi.jaw() > rad, "the jaw opens", 10.0, do="See that nothing holds the jaw shut")


def jaw_closed(drive, do="Take out what is still between the jaws, and see that nothing holds the jaw. If nothing does, start a session on this repository and give it the record"):
    drive.type("jaw close", lambda: abs(drive.controller.hwi.jaw()) < math.radians(config.JAW_CLOSED_DEG), "the jaw closes", 10.0, do=do)


def legs_reading(sheet, drive, what):
    """How far the leg joint is off that is furthest from where it is held, and which it is."""
    present, hold = drive.controller.posture(), drive.machine.hold
    off = np.full(10, math.nan) if present is None or hold is None else np.degrees(np.abs(present[:10] - hold[:10]))
    joint = config.STUDY_LEGS[int(off.argmax())]
    do = f"The furthest off is {joint}. {LEG_HELD}"
    if off.max() > LEGS_DEG and drive.controller.hwi.bus.read_each([config.LEG_IDS[joint]], "Torque_Enable") == {config.LEG_IDS[joint]: 0}:
        without = f"no torque in servo {config.LEG_IDS[joint]}"          # it let go or started anew; the program's own look comes to each leg every ten seconds
        do = f"There is {without} ({joint}). {what_to_do(without)}"
    sheet.reading(what, float(off.max()), "deg", high=LEGS_DEG, do=do)


def finish(rig, sheet):
    drive = robot(rig)
    if drive.machine.mode != "park":
        drive.ask("\n>>> Hands clear of the arm: on Enter it goes to its pad, and the legs stay held.\n    Then press Enter.")
        drive.type("park", lambda: drive.machine.mode == "park" and drive.at_pad(), "the way to the pad")
    drive.run(0.5)
    return drive


# ------------------------------------------------------------------ stage 3
def alone(rig, sheet):
    """Before the servos get their power: two programs must not write to one bus. stage.sh has looked, but that was a while ago."""
    sheet.check("the seller's program does not run", not rig.old_program(),
                do="Leave the stop pressed. See what starts it: robot/INSTALL.md, section 1, or a session on this repository")


def the_stop(rig, sheet):
    """The independent stop, before anything has torque: with it released all seventeen answer, pressed none does."""
    if rig.stage >= 4 and not (hwi_at.SOLES in armprep.load_config(rig.config) and math.isfinite(stage_3s_twist(rig))):
        rig.progress.withdraw(3, steps_too=True)         # the next reach would be on held legs, and nothing would say how their soles stand
        raise Stop("nothing says how the soles are twisted against each other", "Run stage 3 again, which reads it")
    bus, every = rig.bus(), list(config.ALL_IDS.values())
    alone(rig, sheet)
    rig.ask("Release the stop.")
    rig.wait(1.0)
    silent = [i for i in every if not bus.ping(i)]
    sheet.check("all seventeen servos answer", not silent, "no servo answers" if silent == every else f"silent: {silent or 'none'}", ALL_SILENT if silent == every else PLUGS)
    sheet.check("no torque after power-on", not any(bus.read_register(i, "Torque_Enable") for i in every), do="Press the stop and release it again")
    old = [i for i in config.OLD_HEAD_IDS if bus.ping(i)]
    sheet.check("no servo answers at the old head's IDs", not old, old or "none", "Unplug the head's old chain with the battery disconnected")
    rig.ask("Press the stop.")
    rig.wait(1.0)
    left = [i for i in every if bus.ping(i)]
    sheet.check("the stop cuts all seventeen", not left, f"still answering: {left or 'none'}", "Switch the Duck off at its own switch. The stop is not in the servos' supply: WIRING.md, the stop")
    alone(rig, sheet)
    rig.ask("Release it again. It stays within reach from now on.")
    rig.wait(1.0)
    silent = [i for i in every if not bus.ping(i)]
    sheet.check("all seventeen answer again", not silent, "no servo answers" if silent == every else f"silent: {silent or 'none'}", ALL_SILENT if silent == every else PLUGS)
    rig.idle = idle_volts(rig, sheet)
    if rig.stage >= 4 or "zeros" in rig.done:
        still_as_read(rig, sheet)


def still_as_read(rig, sheet):
    """The legs have no torque yet, and both soles are on the blocks: what stage 3 read there is read again. A horn can have slipped
    since, and held legs read their own goals, so no reach would show it."""
    was = stage_3s_legs(rig)

    def read():
        """How far the soles' twist, and the worst pair of joints, are from stage 3's: held against the limits of a reading, a leg could
        slip from one side of them to the other."""
        by = off_zero(rig, hub_legs()) - was
        pair = np.abs(by[:5] - TWINS * by[5:])
        k = int(pair.argmax())
        return float(twist_of(by + was) - twist_of(was)), config.STUDY_LEGS[k].split("_", 1)[1], float(pair[k])
    twist, joint, pair = read()
    sound = lambda: abs(twist) <= SEATED_DEG and pair <= PAIR_DEG      # noqa: E731
    for _ in range(2):                                   # a second miss is still a foot not quite down, one time in a hundred and more
        if not np.isfinite(was).all() or sound():
            break
        why = (f"The soles read {abs(twist):.1f} degrees otherwise than in stage 3. " if pair <= PAIR_DEG else
               f"The two legs read {pair:.1f} degrees otherwise against each other than in stage 3, at the {joint.replace('_', ' ')}. " + (SET_DOWN_TIED if rig.stage == 3 else SET_DOWN))
        rig.ask(why + "Push each sole flat into its outline on the block: press each heel and each toe down, one after the other. Then lay one hand across both feet, pressing lightly, and keep it there for the Enter.")
        twist, joint, pair = read()
    if rig.stage >= 4:
        compared(rig, sheet, "on the blocks, the soles' twist has changed since stage 3 by", twist, SEATED_DEG)
        compared(rig, sheet, f"on the blocks, a joint against its twin has changed since stage 3 by, at most ({joint})", pair, PAIR_DEG)
    elif not sound():
        rig.say("   the legs read otherwise than before: their zeros, and all that came after them, are taken again")
        del rig.done[rig.done.index("zeros"):]


def stage_3s_legs(rig):
    """What stage 3 read of the ten leg joints on the blocks, both feet pressed down: off the stand's posture (deg). Every later reading
    is held against this one and never against the last, for small slips add up. Not numbers: it is not there."""
    try:
        kept = np.array(json.loads((rig.record / "stage3" / "legs.json").read_text(encoding="utf-8")), dtype=float)
    except (OSError, ValueError, TypeError):
        kept = np.zeros(0)
    return kept if kept.shape == (10,) else np.full(10, math.nan)


def stage_3s_twist(rig):
    return twist_of(stage_3s_legs(rig))


def levelled(rig, off):
    """The legs' readings off the hub (deg) as they are once both_alike has moved the zeros. Toes that turn in make of two hips off alike a twist
    between the soles, a third of it, which is gone then."""
    saved, off = armprep.load_config(rig.config), np.array(off, dtype=float)
    for key, joint in ((hwi_at.ALIKE, "ankle"), (hwi_at.SIDEWAYS, "hip_roll")):
        off[[config.STUDY_LEGS.index(f"{side}_{joint}") for side in ("left", "right")]] -= float(saved.get(key, 0.0))
    return off


def idle_volts(rig, sheet):
    """Each servo's own reading of the supply while nothing draws current, so that all stand at one voltage. Stage 2 held the arm's
    seven against a regulated supply; here the legs' are held against them, and later readings are taken from these."""
    seen = {i: [] for i in config.ALL_IDS.values()}
    for _ in range(25):
        state, missing, _ = rig.bus().read_twice(list(seen))
        if missing:
            raise Stop(f"servos not answering: {missing}", PLUGS)
        for i, s in state.items():
            seen[i].append(s["voltage"])
        rig.wait(config.LOOP_S)
    idle = {i: statistics.mean(v) for i, v in seen.items()}
    cold = min(state, key=lambda i: state[i]["temperature"])
    rig.coldest = state[cold]["temperature"]             # no servo has moved yet: the room's, and the cells'
    sheet.reading(f"the coldest servo is {cold}", state[cold]["temperature"], "C", low=COLD_C, do=NO_WARMTH.format(cold))
    arm = statistics.median(idle[i] for i in config.ARM_IDS.values())
    worst = max(idle, key=lambda i: abs(idle[i] - arm))
    sheet.reading(f"the servos' voltage readings agree within (the furthest is {worst})", round(abs(idle[worst] - arm), 2), "V", high=IDLE_V,
                  do=f"The Duck switched off, press home the plugs of servo {worst} and of the one before it (MAINTENANCE.md, Inside the body, for one inside it). If it reads the same again, " + BUILDER.replace("Keep the record. Start", "keep the record, start", 1))
    sheet.reading("the battery", arm, "V", low=7.0, high=8.6, do="Charge the battery")
    return idle


def leg_registers(rig, sheet):
    """Read and filed before anything is written to them, then the return delay (armprep.legs)."""
    sheet.check("the legs' settings are filed and their return delay is 0", armprep.legs(rig.bus(), rig.folder, True, rig.say), do=PLUGS)
    for name, i in config.LEG_IDS.items():
        now = {n: rig.bus().read_register(i, n) for n in ("Homing_Offset", "Min_Position_Limit", "Max_Position_Limit")}
        sheet.note(f"{i} {name}", now, f"offset {now['Homing_Offset']}, limits {now['Min_Position_Limit']} to {now['Max_Position_Limit']}")
    volts = {i: rig.bus().read_register(i, "Max_Voltage_Limit") / 10 for i in config.LEG_IDS.values()}
    low = {i: v for i, v in volts.items() if v < 8.4}      # the Duck has walked with them so: nothing to do unless a leg lets go
    sheet.note("the legs' own voltage limits", volts, f"{min(volts.values()):.1f} V at the least" + (". A full battery has 8.4: if a leg ever goes limp on a full one, show this line to a session" if low else ""))


def leg_table(data):
    return dict(data.get("joints_offsets") or data.get("joints_offset") or {})


def new_zero(rig, off):
    """One pair of joints apart and the others not: a new servo in one of the legs, or a horn put back on. Its zero is stored as its twin's, if the
    person says that this is what it was, and in which leg. The readings do not say which: a trunk that lies a little off its place moves both
    legs alike, and by it the sound one may read further from the stand's posture. The horn goes on in steps of a tooth, so half a tooth is what
    a horn on the right one leaves. True if it was stored."""
    pair = off[:5] - TWINS * off[5:]
    k = int(np.abs(pair).argmax())
    if not (np.abs(np.delete(pair, k)).max() <= PAIR_DEG and np.isfinite(off).all() and abs(pair[k]) > PAIR_DEG):
        return False
    both = config.STUDY_LEGS[k].split("_", 1)[1].replace("_", " ")
    question = (f"\n>>> The two {both} joints read {abs(pair[k]):.1f} degrees apart, and the other joints agree. Has one of the two a new servo, or was its horn off or loose? l: the left one, r: the right one, "
                         "as the robot itself has them. Its zero is stored anew, as the other leg has it. n: neither.\n    Type l, r or n, then press Enter.")

    def answer(text):
        for _ in range(4):
            typed = armprep.typed(rig.hold_ask(text)).lower()[:1]
            if typed in ("l", "r", "n"):
                return typed
        return "n"
    which = answer(question)
    if which != "n" and abs(off[k if which == "l" else k + 5]) < abs(off[k + 5 if which == "l" else k]):      # seen from the front the sides are swapped
        which = answer(f"\n>>> The left {both} reads {off[k]:+.1f} degrees off the stand's posture and the right one {off[k + 5]:+.1f}, so it looks like the other leg. That can be, if the trunk lies a little off its place. "
                       "Left is the robot's own left, on your right hand if it looks at you. Which one is it? Type l, r or n, then press Enter.")
    if which == "n":
        return False
    j, twin = (k, k + 5) if which == "l" else (k + 5, k)
    return store_zeros(rig, {j: float(off[j] - TWINS[k] * off[twin])})


def store_zeros(rig, moves, most=armprep.TOOTH_DEG / 2 + PAIR_DEG):
    """moves: a leg joint's place in STUDY_LEGS, and by how many degrees its zero moves. All of them or none.
    most: how far from its servo's middle a zero may be moved (deg), before the horn is on the wrong tooth."""
    data = armprep.load_config(rig.config)
    table, new = leg_table(data), {}
    for j, by in moves.items():
        name = config.STUDY_LEGS[j]
        new[name] = one_zero(name, table, by, most)
    key = "joints_offsets" if "joints_offsets" in data else "joints_offset"
    armprep.merge_config(rig.config, **{key: table | new})
    for name, zero in new.items():
        if rig.held is not None:
            rig.held.controller.hwi.joints_offsets[name] = zero
        done = getattr(rig, "zeros_set", {})
        rig.zeros_set = {**done, name: (done[name][0] if name in done else math.degrees(float(table.get(name, 0.0))), math.degrees(zero))}
        rig.say(f"   {name}: its zero is {math.degrees(zero):+.2f} deg now; {math.degrees(float(table.get(name, 0.0))):+.2f} before")
    return True


def one_zero(name, table, by, most):
    was = math.degrees(float(table.get(name, 0.0)))
    if not (math.isfinite(by) and (abs(was + by) <= most or abs(was + by) <= abs(was) or abs(by) <= SEATED_DEG)):         # one that hardly moves was let through before
        raise Stop(f"{name}: its zero would be {was + by:+.1f} degrees from its servo's middle, and a horn on the right tooth leaves at most {most:.0f}", "First see that the trunk lies in its place: the belly down on the tape, its sides 20 mm past the plate's edges, the same left and right. If it reads so again, its horn is " + armprep.teeth(was + by) + " off" +
                   (", or the part sits on its horn a quarter turn round" if abs(abs(was + by) - 90.0) < 12.0 else "") + ": take that servo out once more, bash robot/stage.sh prepare " + name +
                   " turns it to its place on the stand (Enter at the question about its number), and the horn goes on there (MAINTENANCE.md, Changing a servo, step 4)")
    return round(math.radians(was + by), 5)


def trim(rig, off, was):
    """Legs further apart than the stand can make them, read alike at two seatings, and no servo new: a horn goes on by teeth of 14.4 degrees, and a
    Duck whose configuration has a zero of 0 for every leg joint, as the owner's, carries up to half a tooth in each. It walks so, and would end
    here. All ten are set then: of what the two legs read against the stand's posture, a share of what both have alike is the trunk's; the rest is theirs.
    A stand that leans by 1.5 degrees reads as such legs too, and nothing after this would show it, for the robot leans on the floor as it did
    there: so what the gauge says of it is typed. True if stored."""
    pair, twist, turned = off[:5] - TWINS * off[5:], twist_of(off), abs(off[0] + off[5]) / 2
    wide = [f"{config.STUDY_LEGS[k].split('_', 1)[1].replace('_', ' ')} {abs(pair[k]):.1f} degrees" for k in range(5) if not abs(pair[k]) <= PAIR_DEG]
    wide += [f"the soles, nose up or down, {abs(twist):.1f} degrees"] if not abs(twist) <= APART_DEG else []
    wide += [f"both feet turned the same way by {turned:.1f} degrees"] if not turned <= TURNED_DEG else []
    if not (wide and np.isfinite(off).all() and np.abs(off - was).max() <= AGAIN_DEG and abs(twist - twist_of(was)) <= AGAIN_DEG):         # the twist adds six joints up, and their noise
        return False
    alike = (off[:5] + TWINS * off[5:]) / 2
    if not np.abs(alike).max() <= ALIKE_DEG:             # horns leave 7.2 in one leg, and hardly so much in both. Stored, a trunk 5 mm too high was two crooked knees
        rig.say(f"   both legs stand {np.abs(alike).max():.1f} degrees off alike at the {config.STUDY_LEGS[int(np.abs(alike).argmax())].split('_', 1)[1].replace('_', ' ')}: the trunk lies off its place. "
                "The belly has to lie down on the plate's tape, the trunk's sides 20 mm past the plate's edges, left and right alike, and the tail on the shelf")
        return False
    unset = "" if any(leg_table(armprep.load_config(rig.config)).values()) else ", and this Duck's configuration has no zeros against that"
    for _ in range(4):
        typed = armprep.typed(rig.hold_ask(
            f"\n>>> The legs read otherwise than the stand makes them, twice over: {', '.join(wide)}. A horn goes onto its shaft by teeth of {armprep.TOOTH_DEG:.0f} degrees, so a sound joint may sit up to half of that off{unset}. "
            "All ten zeros can be set from the stand, the sound ones too: most of them come out within 2 degrees and nearly all within 4. See first that all of this is so:\n"
            "    - the belly lies down on the plate's tape, its sides 20 mm past the plate's edges, left and right alike, within 2 mm\n"
            "    - the plate is 14 mm from each block, in front and behind\n"
            "    - each sole was inside its outline both times\n"
            "    - each leg has every screw tight and no bent part\n"
            "    y: all of it is so, and the zeros are set once you have typed what the gauge says of the stand. n: nothing is stored.\n    Type y or n, then press Enter.")).lower()[:1]
        if typed in ("y", "n"):
            break
    if typed != "y":
        return False
    hands = SimpleNamespace(ask=lambda text: rig.hold_ask(f"\n>>> {text}"))
    seen = "before you set the robot down, the gauge set to zero on the stand's board? If you did not note it, lift the robot off, read it now, and set the robot down again as before. "
    for _ in range(3):
        post = armprep._number(hands, f"What did the gauge read against the post's wide side, from side to side, {seen}About 90. Type it, then press Enter.")
        if abs(abs(post) - 90.0) < 20:
            break
        rig.say(f"   {post:g} is what a gauge set to zero on the post reads. It is set to zero on the stand's board, lying flat, and then held against the post: some 90")
    plate = armprep._number(hands, f"And on the plate, from side to side, {seen}About 0. Type it, then press Enter.")
    if not (abs(abs(post) - 90.0) <= TRUE_DEG and abs(plate) <= TRUE_DEG):
        rig.say(f"   the post reads {post:g} and the plate {plate:g}: the stand leans, and the legs with it. Card under the low side first, until both are within {TRUE_DEG:g}")
        return False
    if not turned <= TURNED_DEG:
        over = armprep._number(hands, "Measure on the robot's right side how far the trunk reaches over the plate, at the plate's front end and at its back end. How many mm more is it in front? Less with a minus. Type it, then press Enter.")
        if not abs(over) <= TURNED_MM:
            rig.say(f"   {over:g} mm are {math.degrees(math.atan(abs(over) / 84)):.1f} degrees: the trunk sits turned on the plate. Set it straight first")
            return False
    data = armprep.load_config(rig.config)
    key = "joints_offsets" if "joints_offsets" in data else "joints_offset"
    rig.file(ZEROS_SET, {"confirmed": False, "key": key, "before": leg_table(data)})           # until a seating with the new ones has shown them right
    common = TRUNK_SHARE * alike                                                               # the later seating alone: card may have gone under the stand before it
    return store_zeros(rig, dict(enumerate((off - np.concatenate([common, TWINS * common])).tolist())), armprep.TOOTH_DEG / 2 + 2.0)


def zeros_back(rig):
    """The legs' zeros as they were before trim stored new ones that no seating confirmed: a stop came first, or the legs read otherwise with them."""
    try:
        kept = json.loads((rig.folder / ZEROS_SET).read_text(encoding="utf-8"))
        if kept["confirmed"]:
            return
        table, key = {n: float(a) for n, a in kept["before"].items()}, kept["key"]
    except (OSError, ValueError, TypeError, KeyError, AttributeError):
        return
    armprep.merge_config(rig.config, **{key: table})
    if rig.held is not None:
        rig.held.controller.hwi.joints_offsets.update({n: table.get(n, 0.0) for n in config.STUDY_LEGS})
    rig.zeros_set = {}
    rig.file(ZEROS_SET, {**kept, "confirmed": True, "taken back": True})
    rig.say("   the legs' new zeros were not confirmed: those from before are back")


def off_zero(rig, hub):
    """Each leg joint's angle beyond the stand's posture (deg), the servos without torque: over a fifth of a second, since a reading
    trembles by a step, and the soles' twist adds six of them up."""
    seen = []
    for _ in range(10):
        state, missing, _ = rig.bus().read_twice(list(config.LEG_IDS.values()))
        if missing:
            raise Stop(f"leg servos not answering: {missing}", PLUGS)
        seen.append([ft.steps_to_rad(state[config.LEG_IDS[n]]["position"]) for n in config.STUDY_LEGS])
        rig.wait(config.LOOP_S)
    saved = leg_table(armprep.load_config(rig.config))
    raw = np.mean(seen, axis=0)
    return np.degrees(raw - np.array([float(saved.get(n, 0.0)) for n in config.STUDY_LEGS]) - hub)


def hub_legs():
    return stored_motions.load()[0]["study"].hub[:10]


# The right leg's angle that goes with the left's, for legs whose soles lie flat in their outlines under a trunk that leans, turns or stands a
# little off its place. Yaw and roll turn both legs about the same axes, so both read the same; the pitches are mirrored servos. Yaw and roll
# held as mirrored too would double the trunk's lean, and two hips off in opposite ways, 7 degrees between the soles, would read as twins.
TWINS = np.array([1.0, 1.0, -1.0, 1.0, 1.0])


def leg_zeros(rig, sheet):
    """The stand holds the trunk and the blocks hold the soles where the study's stance has them, so the ten angles are known, to
    the few degrees that the trunk's place on the stand leaves open. That error is the same in both legs; a zero that is off
    is not. So each joint is held against its twin closely, and against the stand's posture loosely. Nothing is stored:
    these are the zeros the Duck walked with, and the stand is not exact enough to better them, but where two legs stand further apart than it can make them (new_zero, trim)."""
    hub = hub_legs()
    seat, arm = "Push each sole flat into its outline on the block, heel and toe against the lines. Let go.", armlib.load_arm()
    prompt, pitch, off, stored, trimmed, most = seat, math.nan, np.full(10, math.nan), False, False, PAIR_DEG
    zeros_back(rig)
    for attempt in (1, 2, 3, 4, 5):
        rig.ask(prompt)
        was, off = off, off_zero(rig, hub)
        pair, before, pitch = off[:5] - TWINS * off[5:], pitch, twist_of(off)
        if trimmed and (np.abs(pair).max() > most or abs(pair[1]) > SIDE_DEG):        # they were made to agree: what is left is this seating's, or was the last one's
            prompt = "They do not agree yet. Once more: press each sole's inner and outer edge, heel and toe down onto its block, inside its outline. Let go."
        elif not (np.abs(pair).max() <= PAIR_DEG and np.abs(off).max() <= STAND_DEG and abs(off[0] + off[5]) / 2 <= TURNED_DEG):
            if attempt > 3 or stored:
                break
            stored = attempt == 2 and new_zero(rig, off)
            if not stored and attempt >= 2 and trim(rig, off, was):
                stored, trimmed, most = True, True, AGAIN_DEG
            if not stored and (attempt == 3 or attempt == 2 and np.abs(off - was).max() <= SEATED_DEG):       # it reads the same: a third time changes nothing
                break
            pitch = math.nan if stored else pitch
            prompt = ("Now with the new zeros. " if len(getattr(rig, "zeros_set", {})) > 1 else "Now with the new zero. ") + seat if stored else "Once more. " + SET_DOWN_TIED + seat
        elif attempt == 1 and abs(pair[1]) > SIDE_DEG:   # a sole on its edge; no trunk off its place does it. If it stays, stage 4 begins with the easy reaches
            prompt = (f"The soles lean {abs(pair[1]):.1f} degrees against each other sideways. Once more, to be sure: press each sole's inner and outer edge down onto its block" +
                      (", then each heel and each toe" if abs(pitch) > SOLES_DEG else "") + ". Let go.")
        elif abs(pitch) <= SOLES_DEG or abs(pitch - before) <= SEATED_DEG:
            if abs(pitch) <= APART_DEG or stored or attempt > 3 or not trim(rig, off, was):
                break
            stored, trimmed, most, pitch, prompt = True, True, AGAIN_DEG, math.nan, "Now with the new zeros. " + seat
        elif attempt > 2 and not stored:
            break
        else:                                            # a heel that stands up reads as a twist too, and would be stored as one
            prompt = f"The soles read {abs(pitch):.1f} degrees apart, nose up or down. Once more, to be sure: press each heel and each toe down onto its block, one after the other. Let go."
    if trimmed:
        if np.abs(pair).max() <= most and abs(pair[1]) <= SIDE_DEG and np.abs(off).max() <= STAND_DEG and abs(off[0] + off[5]) / 2 <= TURNED_DEG and abs(pitch) <= APART_DEG and (
                abs(pitch) <= SOLES_DEG or abs(pitch - before) <= SEATED_DEG):
            rig.file(ZEROS_SET, {**json.loads((rig.folder / ZEROS_SET).read_text(encoding="utf-8")), "confirmed": True, "now": leg_table(armprep.load_config(rig.config))})
        else:
            zeros_back(rig)
        sheet.reading("the soles sideways against each other, with the new zeros", abs(pair[1]), "deg", high=SIDE_DEG, do="Clean both blocks and soles, set each sole flat inside its outline, and press its inner and outer edge down")
    for n, (old, new) in getattr(rig, "zeros_set", {}).items():
        sheet.note(f"{n}: its zero set from the stand, before and now", [round(old, 2), round(new, 2)], f"{old:+.2f} and {new:+.2f} deg")
    for n, d in zip(config.STUDY_LEGS, off):
        sheet.note(n, round(float(d), 2), f"{d:+.2f} deg from the stand's posture")
    # Both blocks are level. What tilt the readings show between the soles is what the held legs would twist them by on a floor;
    # with 1 degree every reach stayed up in simulation, with 2 the robot fell in the first (spikes/walking/program.py).
    # Its part nose up and down goes into the ankles' zeros, as the program does it under the policy, but before the first reach on the floor.
    legs = hub + np.radians(off)
    untwist = round(pitch / 2, 2) + 0.0 if abs(pitch) <= APART_DEG else 0.0
    sheet.note("the ankles' zeros moved for a twist between the soles", untwist, f"{untwist:+.2f} deg the left one, and the right one as far the other way")
    legs[[config.STUDY_LEGS.index("left_ankle"), config.STUDY_LEGS.index("right_ankle")]] -= np.radians([untwist, -untwist])
    left, right = armlib.sole_frames(arm, legs)
    twist = lean(left[:3, 2], right[:3, 2])
    sheet.note("the soles against each other", round(twist, 2), f"{twist:.2f} deg, by the readings and what was moved. " + (
        "In simulation the reaches stay up with 1" if twist <= SOLES_DEG else
        f"Mostly sideways, which the stand shows only to some 2 deg: stage 4 begins with the reaches that need the least of it"))
    k, worst = int(np.abs(pair).argmax()), int(np.abs(off).argmax())
    odd = config.STUDY_LEGS[k].split("_", 1)[1].replace("_", " ")          # in which of the two legs the readings do not say (new_zero)
    again = STAND_OUT + PLATE_MID + "1 degree sideways, of the post or of the plate, puts a sound knee 1.4 degrees off its twin. If all that is right, and both feet were in their outlines, that joint's zero is off. " + BUILDER
    sheet.reading(f"a joint against its twin in the other leg, at most ({odd}, the left one or the right one)", float(abs(pair[k])), "deg", high=most, do=again)
    sheet.reading(f"the furthest from the stand's posture ({config.STUDY_LEGS[worst]})", float(abs(off[worst])), "deg", high=STAND_DEG, do=again)
    sheet.reading("both feet turned the same way against the trunk by", abs(off[0] + off[5]) / 2, "deg", high=TURNED_DEG, do="The trunk sits turned on the stand, or both hips' zeros are off. Measure from the trunk's side to the plate's edge under it, at the plate's front end and at its back end: 6 mm of difference are 4 degrees. " + again)
    sheet.reading("the soles nose up or down against each other", abs(pitch), "deg", high=APART_DEG, do=again)
    if not abs(pitch) <= SOLES_DEG:
        sheet.reading("the same twist, read twice, differs by", abs(pitch - before), "deg", high=SEATED_DEG, do="Clean both blocks and soles, then " + seat, redo="zeros")
    rig.file("legs.json", off.tolist())
    keep_untwist(rig, untwist)


def twist_of(off):
    """How far the soles stand apart nose up and down (deg), the left one more: the legs are off the hub by `off`, and the trunk level."""
    return float(np.subtract(*armlib.soles_off(armlib.load_arm(), hub_legs() + np.radians(off), (0.0, 0.0, 1.0))))


def keep_untwist(rig, deg):
    """Half the soles' twist, for every start of the program from now on: a reach comes before any walk that could show it."""
    deg = round(float(deg), 2) + 0.0
    armprep.merge_config(rig.config, **{hwi_at.SOLES: deg})
    return deg


def soles_and_level(rig, sheet):
    drive = robot(rig)                                   # idle: it reads, and nothing has torque
    rig.say("\n>>> Press down lightly on both feet. No Enter needed.")
    closed = seen_within(drive, lambda: drive.controller.last_feet == [True, True], 60.0, for_s=0.3)
    sheet.check("both foot switches close on the blocks", closed, drive.controller.last_feet, "Push both soles flat onto their blocks. If one switch stays open, check its plug at the Pi (MAINTENANCE.md, Inside the body)",
                redo="zeros")                            # a foot that was not down when the zeros were read is read again
    off = off_zero(rig, hub_legs())
    pressed = twist_of(off)
    flat = "Clean both blocks and soles, and push both soles flat onto them"
    level = (0.0, 0.0, 1.0)
    other = max(abs(pressed - stage_3s_twist(rig)), *np.abs(np.subtract(alike_of(off, level), alike_of(stage_3s_legs(rig), level))), key=lambda d: (not math.isfinite(d), d))
    if not other <= SEATED_DEG:      # a foot not quite down, one time in ten, or both heels alike: once more, as every other reading of the soles
        rig.ask(f"The soles read {other:.1f} degrees otherwise than a moment ago. Press each heel and each toe down onto its block, one after the other, then lay a hand across both feet, and keep it there for the Enter.")
        sheet.note("the soles' twist before it was read once more", round(pressed, 2), f"{pressed:.2f} deg")
        off = off_zero(rig, hub_legs())
        pressed = twist_of(off)
    sheet.reading("the soles' twist, both feet pressed down, against what was read before", abs(pressed - stage_3s_twist(rig)), "deg", high=SEATED_DEG, do=flat, redo="zeros")
    sheet.reading("the soles' twist, both feet pressed down", abs(pressed), "deg", high=APART_DEG, do=flat, redo="zeros")
    by = off - stage_3s_legs(rig)                        # a hip that turned on its servo, or a foot in its outline, does not show in the twist, and would be what stage 4 goes by
    apart = np.abs(by[:5] - TWINS * by[5:])
    sheet.reading(f"a leg joint, both feet pressed down, against what was read before ({config.STUDY_LEGS[int(np.argmax(np.where(np.isfinite(apart), apart, math.inf)))].split('_', 1)[1].replace('_', ' ')})", float(apart.max()), "deg",
                  high=AGAIN_DEG, do="See that both soles are inside their outlines, and tighten the horn's screw of that joint in both legs", redo="zeros")
    rig.file("legs.json", off.tolist())                   # of the readings the one with a hand on both feet is kept
    keep_untwist(rig, pressed / 2)
    v = np.median([r["imu"][3:6] for r in drive.run(0.5) if r["imu"] is not None] or [[math.nan] * 3], axis=0)
    sheet.reading("the trunk leans on the stand by", lean(v, (0.0, 0.0, 1.0)), "deg", high=LEVEL_DEG,
                  do="See that the belly lies on the stand's plate and the tail on the shelf, and the stand as the gauge asks. If it stays, the IMU reads so, or its board sits tilted in the body: " + BUILDER)
    both_alike(rig, sheet, off, v)
    keep_untwist(rig, twist_of(levelled(rig, off)) / 2)
    armprep.merge_config(rig.config, stage_3_up=[round(float(a), 3) for a in v])         # on a floor that slopes the other way than the IMU's board the two would hide each other


def alike_of(off, v):
    """How far both soles read off level alike on level blocks (deg): nose up, which hip, knee and ankle add up to, and sideways, which is the
    hips' roll alone, wherever the trunk stands on the plate. Once by a trunk that lies level, once by the accelerometer. The one takes the
    trunk's lean along, the other the lean of the IMU's board: neither is known apart, so the middle of the two."""
    arm, legs, ups = armlib.load_arm(), hub_legs() + np.radians(off), ((0.0, 0.0, 1.0), v)
    rolled = legs + math.radians(1.0) * np.array([n.endswith("hip_roll") for n in config.STUDY_LEGS])
    sideways = [armlib.floor_off(arm, legs, up)[1] / (armlib.floor_off(arm, rolled, up)[1] - armlib.floor_off(arm, legs, up)[1]) for up in ups]
    return float(np.mean([armlib.soles_off(arm, legs, up) for up in ups])), float(np.mean(sideways))


def both_alike(rig, sheet, off, v):
    """Zeros that are off alike in both legs, out of the ankles and the hips' roll: no comparison of the legs shows them. With both ankles 2.5 deg off
    one way, and play and friction in the gears, robots with every other fault as well fell in one walk of eight (spikes/walking/together.py). Which of the three joints is off does not show, and
    need not: hip or knee off, and the ankle against it, walks as a sound leg does. Sideways it is the hips' alone, and each degree there takes 4 mm
    from what a far reach has to stand on."""
    alike = alike_of(off, v)
    do = "Hold the gauge to the plate and to both blocks. If they are level, both legs' zeros are off alike. " + BUILDER
    for how, by in zip(("nose up or down", "sideways"), alike):
        sheet.reading(f"both soles {how} alike by", abs(by), "deg", high=hwi_at.ALIKE_MOST_DEG, do=do, redo="zeros")
    if max(map(abs, alike)) <= hwi_at.ALIKE_MOST_DEG:              # not a number was stopped above
        alike, saved = [round(by, 2) + 0.0 for by in alike], armprep.load_config(rig.config)
        was = [saved.get(key, 0.0) for key in (hwi_at.ALIKE, hwi_at.SIDEWAYS)]
        armprep.merge_config(rig.config, **dict(zip((hwi_at.ALIKE, hwi_at.SIDEWAYS), alike)))
        rig.held.controller.hwi.level_soles(*np.subtract(alike, was).tolist())               # the program runs already, with the values of before; no servo has torque
        sheet.note("the zeros of both ankles, and of both hips' roll, moved alike", alike, f"{alike[0]:+.2f} and {alike[1]:+.2f} deg")


def too_heavy(rig):
    """By how much the accelerometer reads gravity too large, m/s2, on the stand at stage 3. Level it hides; leaned over by 55 degrees in a far reach
    0.5 m/s2 of it are 2.3 degrees of lean that no leg makes. Its errors sideways show level, and are taken out by the first of the motions."""
    up = armprep.load_config(rig.config).get("stage_3_up")
    size = float(np.linalg.norm(up)) if up is not None else math.nan
    return size - 9.81 if abs(size - 9.81) <= 1.0 else 0.0


def as_level(read, legs, heavy):
    """The reading without what too_heavy found, as far as that is an error of the up axis alone. Leaned over, such a one makes the whole reading less
    too large than it was level, by the lean's cosine. One of the scale stays as large and leans nothing: with it taken off, a robot that tipped by 6 degrees passed."""
    read, legs = np.asarray(read, float), np.asarray(legs, float)
    rest = 1.0 - float(legs[2]) / float(np.linalg.norm(legs))
    share = (heavy - (float(np.linalg.norm(read)) - 9.81)) / (max(rest, 0.1) * heavy) if heavy else 0.0
    return read - np.array([0.0, 0.0, heavy * min(1.0, max(0.0, share))])


def lean(v, upright):
    v, u = np.asarray(v, float), np.asarray(upright, float)
    size = float(np.linalg.norm(v) * np.linalg.norm(u))
    return math.degrees(math.acos(max(-1.0, min(1.0, float(v @ u) / size)))) if size > 0 else math.nan


def bus(rig, sheet):
    """Two minutes of the loop's own read with the recording's fifteen bytes, the policy beside it, and the write as modelled."""
    link, ids, infer = rig.bus(), list(config.ALL_IDS.values()), rig.infer()
    write_ms = (3 * len(ids) + 8) * 0.010 + 0.2          # spikes/bus_timing: the wire at 1 Mbaud, and the call
    took, missed, twice, before, short, end = [], [], set(), (), 0, time.perf_counter() + getattr(rig, "probe_s", PROBE_S)
    silent = False                                       # some answer did not come at all
    rig.say("   two minutes, nothing to do")
    while time.perf_counter() < end:
        t0 = time.perf_counter()
        _, missing, _ = link.read_state(ids, electrical=True)
        late = link.came_late                            # the loop does not wait for these
        missed, twice, before, short = missed + missing + late, twice | set(missing) & set(before), missing, short + bool(missing or late)
        silent |= bool(missing)
        if missing:
            link.wait_out()                              # or each question is served by the answer to the one before, and all looks well
        infer()
        took.append(1e3 * (time.perf_counter() - t0) + write_ms)
        time.sleep(max(0.0, config.LOOP_S - (time.perf_counter() - t0)))
    took.sort()
    p99, median = took[int(0.99 * len(took))], statistics.median(took)
    rig.file("bus.json", {"loops": len(took), "median_ms": median, "p99_ms": p99, "largest_ms": took[-1], "missed": missed})
    sheet.check("no servo missed two answers running", not twice, sorted(twice) or "none", PLUGS)
    sheet.reading("loops with a missed answer" + (f", from {sorted(set(missed))}" if missed else ""), short, f"in {len(took)}", high=max(1, round(MISSED_SHARE * len(took))), digits=0,
                  do=PLUGS if silent else "Every answer came, some too late for the loop. " + SLOW_LINK)
    sheet.reading("the loop, 99th percentile", p99, "ms", high=LOOP_MS)
    sheet.note("its median", median, f"{median:.1f} ms")
    try:
        predicted = json.loads((rig.record / "stage2" / "bus_arm.json").read_text(encoding="utf-8"))["seventeen_ms"]
    except (OSError, ValueError, KeyError):
        predicted = None
    if predicted is not None:
        read_only = median - write_ms - rig.infer_ms(infer)
        sheet.note("its reads against stage 2's prediction", read_only - predicted, f"{read_only:.1f} ms, predicted {predicted:.1f} ms"
                   + ("" if abs(read_only - predicted) <= NEAR_MODEL_MS else ": further apart than 2 ms, noted for the timing model"))


def hold_up(rig, sheet):
    drive = begin(rig, sheet)
    unpark(drive)


TIPS = re.compile("the trunk leaned by|a sole off the floor for|^fallen|the robot fell")
LEAVE_OUT, SURE_OF_THE_REST = 8, 4      # (call) reaches of a stance that may go; and how many others stood well before one is taken for the weak one: a slipped horn or a turned IMU shows at the first


def leave_out(rig, sheet, stance, names):
    """The last run stopped at a reach that tipped the robot: whether to leave it out for good. No robot is built like the drawing, and with its horns
    half a tooth off and its trunk 2 degrees from its place every second one tips at some reach, each time anew (spikes/walking). Returns the names left."""
    file = rig.record / "tipped.json"
    try:
        last = json.loads(file.read_text(encoding="utf-8"))
        where, name, what = last["stance"], last["reach"], last["what"]
    except (OSError, ValueError, KeyError, TypeError):
        return names
    settings = armprep.load_config(rig.config)
    gone = stored_motions.left_out(settings, stance)
    if where != stance or name not in names or len(gone) >= LEAVE_OUT:
        return names
    try:
        rig.yes(f"The last run stopped at the reach \"{name}\": {what}. Shall the arm leave this one out for good? It then never goes there again, and the {len(names) - 1} others stay. "
                "n: a sole stood outside its outline, something touched the robot, or you have mended something since: it is tried once more.", Sheet(rig.say))
    except Stop:
        file.unlink()
        return names
    kept = settings.get("left_out") if isinstance(settings.get("left_out"), dict) else {}
    armprep.merge_config(rig.config, left_out=kept | {stance: sorted({*gone, name})})
    stored(rig.record / "last_out.json", json.dumps({stance: last.get("well")}))
    file.unlink()
    sheet.note(f"the {stance} stance's reaches left out", [*gone, name], ", ".join(sorted({*gone, name})))
    return [t for t in names if t != name]


def tipped(rig, drive, stance, name, what, well, leaned=math.inf):
    """Written down for the next run (leave_out), if the reach itself is to blame."""
    if "a sole off the floor" in what and leaned <= LIGHT_DEG:
        return                                           # the trunk stood: a foot's switch, and no tip
    if well >= SURE_OF_THE_REST and well != _last_out(rig, stance) and (TIPS.search(what) or drive.machine.mode == "fallen" and not SILENCE.search(what)):
        with contextlib.suppress(OSError):
            stored(rig.record / "tipped.json", json.dumps({"stance": stance, "reach": name, "what": what, "well": well}))


def _last_out(rig, stance):
    """How many had stood well when the last one of this stance was left out. No more than those now: two in a row that tip are no weak reach but a fault that
    has begun meanwhile, a horn that slips or a board that comes loose, and it would be waved away reach by reach."""
    try:
        return json.loads((rig.record / "last_out.json").read_text(encoding="utf-8")).get(stance)
    except (OSError, ValueError, AttributeError):
        return None


def play(rig, sheet, drive, stance, floor=False):
    """Every stored posture of one stance, from the hub and back."""
    names = [t for t in drive.machine.targets if t != "pickup"]
    chosen = getattr(rig, "targets", None)
    names = [t for t in names if chosen is None or t in chosen]
    if floor:                                            # the best supported first
        arm = drive.controller.arm
        arm.set_stance(drive.machine.hub[:10])

        def margin(name):
            q = drive.machine.library[f"hub_to_{name}"].postures[-1]
            arm.set_stance(q[:10])
            return -float(arm.balance(*arm.fk(q[10:], 0.0))[0])
        names.sort(key=margin)
    key = f"{stance}{' standing' if floor else ''} "
    first = not any(key + n in rig.progress.parts(rig.stage) for n in names)
    if floor and first and rig.stage == 4 and stance == "study":      # a new run through them, perhaps on a robot whose board was unplugged. last_out.json stays: a stop begins them anew too
        (rig.record / "stage4" / "board.json").unlink(missing_ok=True)
    if floor:
        names = leave_out(rig, sheet, stance, names)
    upright, leaned = None, []
    board = kept_board(rig)                              # told once, by the first reaches that lean enough, and the same ever after
    if first:
        drop_rows(rig, f"{stance}_*.jsonl.gz")
    drive.rows.clear()                                   # only what these motions did counts below
    done, awake = rig.progress.parts(rig.stage), rig.clock()
    for name in names:
        if key + name in done:                           # reached before this stage last stopped
            continue
        if drive.controller.pad is not None and rig.clock() - awake > PAD_AWAKE_S:
            drive.ask("\n>>> Press LB on the gamepad once, so that it does not switch itself off.\n    Then press Enter.")
            drive.rows.clear()
            awake = rig.clock()
        if floor and upright is None:
            level_floor(sheet, drive, f"before {stance} {name}")
            drive.rows.clear()
        try:
            drive.go(name, floor=floor)
            sheet.reading(f"{stance} {name}: the arm off its target", drive.error_deg(), "deg", high=ON_TARGET_DEG, do=TOUCH)
            legs_reading(sheet, drive, f"{stance} {name}: the legs off theirs")
            keep_loads(rig, f"{stance} {name}", drive.rows)
            drive.back()
            rows = list(drive.rows)
            asked_twice(sheet, rows, f"{stance} {name}")
            upright = floor_check(sheet, rows, floor, upright, f"{stance} {name}", drive.controller.arm, leaned, board, "study" if rig.stage == 4 else None, too_heavy(rig), armprep.load_config(rig.config).get("stage_3_up"))
        except Stop as stop:
            if floor:
                tipped(rig, drive, stance, name, stop.what, sum(key + n in rig.progress.parts(rig.stage) for n in names),
                       getattr(stop, "leaned", math.inf))
            raise
        if floor and board is None and leans(leaned, upright) >= BOARD_INFO:
            board = board_turn(leaned, upright)
            sheet.reading("the IMU's board reads as turned about the vertical by", abs(board), "deg", high=BOARD_DEG, do="The next time, set both soles flat into their outlines. "
                          "If it repeats, the IMU's board sits turned in the trunk: " + BUILDER)
            (rig.record / "stage4").mkdir(parents=True, exist_ok=True)
            (rig.record / "stage4" / "board.json").write_text(json.dumps(board), encoding="utf-8")
        save_rows(rig, drive, f"{stance}_{re.sub('[^0-9a-z_]', '', name)}.jsonl")
        rig.progress.add_part(rig.stage, key + name)
    sheet.check(f"every stored posture of the {stance} stance was reached", len(names) > 0, len(names))


def kept_board(rig):
    """What the reaches of stage 4 told of the IMU's board (board_turn), or None. A retry, the other stance and the stages after it go by
    the same figure: fitted anew each time, it would take a robot that tips in a far reach for a board that sits turned."""
    try:
        turn = float(json.loads((rig.record / "stage4" / "board.json").read_text(encoding="utf-8")))
    except (OSError, ValueError, TypeError):
        return None
    return turn if abs(turn) <= BOARD_DEG else None


def leans(seen, upright):
    """How much there is in these leans to tell the board's turn by."""
    return sum(math.sin(math.radians(lean(legs, upright[1]))) ** 2 for _, legs in seen)


def board_turn(seen, upright):
    """deg about the trunk's up by which the IMU reads the leans turned, its board sitting turned the other way: the one angle that best
    takes the leans that the legs gave the trunk to those that the IMU read. A lean counts by its square."""
    up = np.asarray(upright[0], float) / np.linalg.norm(upright[0])
    along = across = 0.0
    for read, legs in seen:
        flat = [v - up * float(v @ up) for v in (watches.turned(upright[0], upright[1], legs), np.asarray(read, float) / np.linalg.norm(read))]
        along, across = along + float(flat[0] @ flat[1]), across + float(np.cross(*flat) @ up)
    return math.degrees(math.atan2(across, along))


FOOT = ("left foot's", "right foot's")
DEAD_S = 3.0                            # (call) a foot in the air for so long would have tipped the robot
HELD_OFF_DEG = 1.0                      # (call) on the floor the legs hold their stance within 0.6 degrees in simulation
AGAIN = "The next time, set it down with both soles flat. If they are, start a session on this repository and give it the record"
SWITCH_SHUT = ("If nothing touches that sole, its switch sticks: the stop pressed, press and let go that sole by hand, look for dirt at it, and check the switch's plug at the Pi "
               "(MAINTENANCE.md, Inside the body). What it was measured with is measured again, for with it a foot that leaves the floor is not seen")
SWITCH_OPEN = ("If that sole stands flat, it is its switch: the stop pressed, press the sole by hand, look for dirt under it, and check the switch's plug at the Pi (MAINTENANCE.md, Inside the body). "
               "If it does not stand flat, set the robot down anew")
ON_THE_BLOCKS = (". If both soles stayed flat, run the same command again: on the blocks it tells whether a leg's horn has slipped, and on the floor whether the IMU's board has come loose")
PI_BUSY = "The Pi did something else for a moment. Run the same command again. If it repeats, " + BUILDER.replace("Keep the record. Start", "keep the record, start", 1)
SOLES_FLAT = "The next time, set both soles flat into their outlines, or at stage 5 on clear floor, the tether slack and nobody's hand on the robot"


def floor_check(sheet, rows, floor, upright, what, arm, leaned=None, board=None, redo=None, heavy=0.0, stand=None):
    """What the feet and the trunk did over the rows: hanging, no sole touches; standing, none lifts and the trunk stands as its
    legs have it on flat soles. A far reach leans it on purpose, by up to 55 degrees: that is taken out. How far the legs are off
    their goals is a check of its own. leaned gathers those leans, for the turn of the IMU's board, until it is known
    (board). heavy: what the IMU reads too much along its up axis (too_heavy). upright: (the world's up in the trunk as the IMU, and as the legs, have it) at the first of these motions."""
    feet = [r["feet"] for r in rows if r.get("feet") is not None]
    if not feet:
        raise Stop(f"{what}: no foot switch was read", BUILDER)
    if not floor:
        longest = longest_run(any(f) for f in feet)      # one closed cycle in a hundred thousand is the wire's, not a foot's
        sheet.check(f"{what}: the feet touched nothing", longest * config.LOOP_S <= 0.1, f"for {longest * config.LOOP_S:.2f} s at the longest",
                    do="See that the blocks are away and nothing is under the feet")
        read = [r["imu"][3:6] for r in rows if r.get("imu") is not None]
        if stand and len(read) >= 25:                    # with the feet in the air no watch looks at the trunk
            by = max(lean(np.mean(read[i:i + 25], axis=0), stand) for i in range(0, len(read) - 24, 5))
            if by > LIES_DEG:
                raise Stop(f"fallen: {what}, the trunk lay {by:.0f} degrees over", FELL)
            sheet.reading(f"{what}: the trunk leaned on its stand by", by, "deg", high=OFF_PLATE_DEG,
                          do="One hand at the body, and press the stop with the other: the arm drops. The belly has come off the plate, and with the arm further out the robot goes over. "
                             "Press it onto its tape again and pull the cord over it tight")
        return None
    # one open cycle is a switch's bounce, a tenth of a second is a foot
    longest = longest_run(not all(f) for f in feet)
    seen = [(r["imu"][3:6], settling.up_in_trunk(arm, np.asarray(r["present"][:10], float))) for r in rows if r.get("imu") is not None and r.get("present") is not None]
    down = [r.get("feet") is None or all(r["feet"]) for r in rows if r.get("imu") is not None and r.get("present") is not None]
    if not seen:
        if longest * config.LOOP_S > 0.1:
            sheet.reading(f"{what}: a sole off the floor for", longest * config.LOOP_S, "s", high=0.1, do=SOLES_FLAT)
        raise Stop(f"{what}: no IMU reading beside the legs'", BUILDER)
    k = min(len(seen), 10)
    starts = range(0, len(seen) - k + 1, k)
    smooth = [(as_level(read, legs, heavy), legs) for read, legs in (np.mean(seen[i:i + k], axis=0) for i in starts)]
    upright = smooth[0] if upright is None else upright
    leaned = [] if leaned is None else leaned
    # and with both soles down only: a robot that rolls onto one foot as it reaches would pass for one whose board is turned
    leaned += [(read, legs) for (read, legs), i in zip(smooth, starts) if all(down[i:i + k]) and lean(legs, upright[1]) <= BOARD_FIT_DEG]
    turn = math.radians(max(-BOARD_DEG, min(BOARD_DEG, board_turn(leaned, upright))) if board is None else board)
    up = np.asarray(upright[0], float) / np.linalg.norm(upright[0])

    def told(legs):
        """The world's up as the IMU's board should read it with the legs so."""
        v = watches.turned(upright[0], upright[1], legs)
        return v * math.cos(turn) + np.cross(up, v) * math.sin(turn) + up * float(up @ v) * (1 - math.cos(turn))
    leaned_by = max(lean(read, told(legs)) for read, legs in smooth)
    # Far out, all the weight goes to one foot's toes. A switch that opens there while the trunk stands as its legs have it on flat soles is a foot
    # that presses lightly: the other one stays closed, and both are when the arm is back
    light = leaned_by <= LIGHT_DEG and all(feet[-1]) and longest_run(not any(f) for f in feet) * config.LOOP_S <= 0.1 and longest * config.LOOP_S <= LIGHT_S
    each = [longest_run(not f[k] for f in feet) * config.LOOP_S for k in (0, 1)]
    dead = max((0, 1), key=lambda k: each[k])
    # a switch that opened and stayed so to the end, the arm back, while the trunk stands as its legs have it on two flat soles
    if not feet[-1][dead] and each[dead] > DEAD_S and each[1 - dead] <= 0.1 and leaned_by <= LIGHT_DEG / 2:
        sheet.reading(f"{what}: the {FOOT[dead]} switch open for", each[dead], "s", high=DEAD_S, do=SWITCH_OPEN)
    ticks = [sum(1 for a, b, c in zip(feet, feet[1:], feet[2:]) if a[k] and not b[k] and c[k]) for k in (0, 1)]
    if max(ticks) >= FLICKERS:
        k = ticks.index(max(ticks))
        sheet.note(f"{what}: the {FOOT[k]} switch opened for one cycle", ticks[k], f"{ticks[k]} times while the robot stood. Its contact is dirty or loose: before the first walk, press that sole by hand, and check the switch's plug at the Pi (MAINTENANCE.md, Inside the body)")
    if light and longest * config.LOOP_S > 0.1:
        sheet.note(f"{what}: a sole pressed lightly for", longest * config.LOOP_S, f"{longest * config.LOOP_S:.2f} s, the trunk where its legs have it")
    else:
        try:
            sheet.reading(f"{what}: a sole off the floor for", longest * config.LOOP_S, "s", high=0.1, do=SOLES_FLAT)
        except Stop as stop:
            stop.leaned = leaned_by
            raise
    sheet.reading(f"{what}: the trunk leaned by", leaned_by, "deg", high=LEAN_DEG,
                  do=SOLES_FLAT + ON_THE_BLOCKS + ". If a leg servo was replaced, see that its number is that of its joint: the left knee's in the right knee leans the robot like this. If it repeats at the same posture with both soles flat, answer y when the next run asks whether to leave that reach out. If nothing is asked, start a session: the legs may bend more than their model", redo=redo)
    return upright


def postures(rig, sheet):
    play(rig, sheet, hub_at(rig, sheet, "study"), "study")


def hub_at(rig, sheet, stance):
    """The arm at the hub of the stance asked, the robot lifted or hanging."""
    drive = begin(rig, sheet)
    unpark(drive)
    drive.back()
    if drive.machine.stance != stance:
        rig.say("\n>>> Hands clear of the robot: its legs move now, to their other stance. No Enter needed.")
        drive.run(3.0)
        drive.type(f"stance {stance}", lambda: drive.resting() and drive.machine.stance == stance, f"the change to the {stance} stance",
                   do="See that the robot is on its stand and that nothing touches its soles")
        drive.run(0.6)                                   # settled
        legs_reading(sheet, drive, f"at the {stance} stance, the legs off theirs")
    return drive


def walking_postures(rig, sheet):
    play(rig, sheet, hub_at(rig, sheet, "walking"), "walking")


def voltage(rig, sheet):
    """The arm's lead and the battery, by the servos' own voltage readings against those without load (idle_volts). The legs
    hang free and draw next to nothing, so what they lose is the battery's sag; what the gripper loses beyond it is the lead's.
    It is read over the two seconds of the way back in which the arm draws the most: it lifts the weight then. In the posture itself,
    which it was lowered into, the gears' friction holds up to half of the load, and the motors may draw next to nothing."""
    drive = hub_at(rig, sheet, "study")
    jaw_closed(drive)                                    # closed it still stands 16 mm open: a thread is not held between the tips
    rig.leave = "One hand under the arm, take the weight and its thread off the jaw with the other."      # whatever stops from here on says so
    rig.ask("Tie the thread with the 100 g weight round the fixed jaw, just behind its tip, so that the weight hangs 15 to 20 cm below it, and wind up what is over: longer, it lies on the table at the end or catches on the robot on the way. A turn of tape over the knot. The arm stands still meanwhile.")
    rig.ask("Let the weight hang. Hands clear: on Enter the arm goes to its heaviest posture, by itself.")
    try:
        first = list(drive.run(1.0))                     # just before: the battery's own discharge since the start is not sag
        drive.go("66")
        rig.yes("Does the weight hang free on its thread, touching nothing?", sheet, "Without the weight this step says nothing of the lead. Hang it on again")
        drive.linked()                                   # a gamepad that fell asleep over the question: woken before the clock runs
        left = drive.rows[-1]["t"]
        drive.back()
    except Stop as stop:                                 # too heavy a weight shows as a joint that is held back
        if re.search("behind its target|held back|torque limit", stop.what):
            stop.do = f"{stop.do.rstrip('.')}, and weigh what hangs on the jaw: 100 g with its thread, no more"
        raise
    # what the battery gives is each motor's current times its duty, which the load reading is
    drawn = lambda r: AMP * sum((r["current_raw"][i] & 0x7FFF) * abs(r["load"][i]) / 1000 for i in config.ARM_IDS.values())      # noqa: E731
    from_battery = lambda some: statistics.mean(steady(map(drawn, some)))      # noqa: E731
    way = [r for r in drive.rows if r["t"] > left]       # a missed answer would have stopped the stage
    so_far = [0.0, *itertools.accumulate(steady(map(drawn, way)))]
    window = min(round(2.0 * config.LOOP_HZ), len(way))
    most = max(range(len(way) - window + 1), key=lambda k: so_far[k + window] - so_far[k])
    rows = way[most:most + window]
    after = list(drive.run(1.0))                         # and just after, for what the battery falls by itself meanwhile
    save_rows(rig, drive, "voltage.jsonl")
    volts = lambda some, i: statistics.mean(r["voltage_by_id"][i] for r in some)                            # noqa: E731
    at = lambda some: statistics.mean(r["t"] for r in some)      # noqa: E731
    share = (at(rows) - at(first)) / (at(after) - at(first))     # what the battery read at the hub, as of the lift: the way takes half a minute, and it falls a little by itself
    dips = [(1 - share) * volts(first, i) + share * volts(after, i) - volts(rows, i) for i in config.LEG_IDS.values()]
    # the raw count without its top bit, which some firmware uses for the direction
    amps = AMP * statistics.median(sum(r["current_raw"][i] & 0x7FFF for i in config.ARM_IDS.values()) for r in rows)
    sag = statistics.median(dips)
    sheet.note("the arm takes", amps, f"{amps:.2f} A")
    more = from_battery(rows) - from_battery(first + after)     # the sag is of this: at the hub the arm draws a share already
    sheet.reading("the arm draws from the battery, more than at the hub", more, "A", low=LOADED_A, do=BUILDER)
    # the mean of the ten legs here: each reads in steps of 0.1 V, and the middle one stays on a step
    dip = max(statistics.mean(dips), 0.0) * PEAK_A / more if more >= LOADED_A else math.nan
    lower = statistics.mean(volts(first, i) - volts(after, i) for i in config.LEG_IDS.values())
    dip += share * max(lower, 0.0) * MEAN_A / max(more, LOADED_A)       # what the cells gave way by slowly is not in the dips, and a walk lasts longer than this
    need = max(7.0, REGULATOR_V + dip)
    rig.file("battery.json", {"dip_v": dip, "walks_from_v": need, "coldest_c": rig.coldest})
    warmer = f"The robot is cold, {rig.coldest} C, and cold cells give way more: let it stand in a warm room for an hour first. " if rig.coldest < COOL_C else ""
    sheet.note("at walking's peaks it would sag by", dip, f"{dip:.1f} V: stage 5 walks from {need:.1f} V on")
    sheet.reading("the battery sags by", sag, "V", low=-0.15, high=SAG_V, do=warmer + "Charge the battery. If it repeats, the battery or its protection board is too weak")
    sheet.reading("after the load the battery stands lower by", lower, "V", high=TIRED_V, do=warmer + "Charge the battery. If it repeats, the battery is too weak: it does not recover from the arm alone")
    sheet.reading("so a walk needs a battery of", need, "V", high=FULL_V, digits=1,
                  do=warmer + "Charge the battery. If it repeats, the battery, its protection board or a wire to it is too weak for a walk (OWNER_TASKS.md, \"A part of the supply is short\")")
    # a plug can give way wherever the arm stretches the lead: the worst second of the whole way
    # by the arm's servo that loses the most, the gripper as a rule: one that reads the same whatever comes cannot hide the lead from the rest
    lost = lambda r, ids: np.array([rig.idle[i] - r["voltage_by_id"][i] for i in ids])      # noqa: E731
    arm_ids = list(config.ARM_IDS.values())
    beyond = np.array([lost(r, arm_ids) - lost(r, config.LEG_IDS.values()).mean() for r in way])
    drops = np.max([beyond[k:k + config.LOOP_HZ].mean(axis=0) for k in range(0, len(beyond), config.LOOP_HZ // 2)], axis=0)
    sheet.reading(f"the drop along the arm, to servo {arm_ids[int(drops.argmax())]}", float(drops.max()), "V", low=-0.15, high=DROP_V,
                  do="With the battery disconnected, press every plug of the arm's lead home. If it repeats, make the arm's lead anew from a spare cable")
    rig.ask("Take the weight and its thread off the jaw, then your hands away.")
    rig.leave = None


def refusals(rig, sheet):
    drive = hub_at(rig, sheet, "study")
    if drive.machine.free is None:
        sheet.note("free jogging", None, "off on this Pi (stage 1): nothing to test")
        return
    jog_all_ways(drive, sheet)


def refused(drive, line, words):
    """Whether a typed command is refused in these words, and nothing moves."""
    drive.lines.append(line)
    heard = []
    for _ in range(10):
        drive.cycle()
        heard += drive.heard
    return any(words in t for t in heard), heard


def modes(rig, sheet):
    """Walk, Arm and Park and back, the legs unloaded, each switch also where its condition does not hold."""
    drive = hub_at(rig, sheet, "study")
    ok, heard = refused(drive, "walk", "Walk only from the walking stance")
    sheet.check("Walk is refused in the study's stance", ok, heard)
    drive = hub_at(rig, sheet, "walking")
    ok, heard = refused(drive, "walk", "open the jaw before walking")
    sheet.check("Walk is refused with the jaw closed", ok, heard)
    jaw_open(drive, 0.85)
    drive.type("walk", lambda: drive.machine.mode == "walk", "Walk", 10.0)
    policy = [r["policy"] for r in drive.run(1.0)]
    sheet.check("Walk starts paused: the policy does not run", drive.machine.paused is True and not any(policy))
    drive.type("arm", drive.resting, "Arm from Walk", 10.0)
    drive.settle("the hub")
    sheet.reading("Arm after Walk: the arm off its hub", drive.error_deg(), "deg", high=ON_TARGET_DEG, do=TOUCH)
    drive.type("park", lambda: drive.machine.mode == "park" and drive.at_pad(), "Park")
    drive.run(0.5)
    sheet.check("parked on the pad", drive.at_pad())
    unpark(drive)
    sheet.check("back at the hub", drive.at_hub())


def gamepad_off(rig, sheet):
    """The robot put away with the gamepad alone, as it always ends."""
    drive = begin(rig, sheet)
    unpark(drive)
    drive.back()
    pad = drive.controller.pad
    sheet.check("the gamepad is connected", pad is not None and pad.latest is not None and pad.latest.connected, do="Switch the gamepad on")
    rig.say("\n>>> With the gamepad: hold Y until the arm goes to its pad. No Enter needed.")
    sheet.check("holding Y parks the arm", seen_within(drive, lambda: drive.machine.mode == "park", 120.0, pad=True), do="Hold Y for a full second")
    sheet.check("the arm lies as its pad has it", seen_within(drive, drive.at_pad, 60.0),
                do="The stop pressed, lift the arm off its pad and lay it back by hand: nothing may lie under it. If this comes again, a joint rubs too hard to come home. " + BUILDER)
    rig.ask("Set the blocks back under the feet: the legs go limp next.")
    drive.machine.off_asked_s = 180.0                    # the blocks press the soles, and the prompt has said that the legs let go
    rig.say("\n>>> Hold B until everything lets go. No Enter needed.")
    sheet.check("holding B switches the robot off", seen_within(drive, lambda: drive.halted, 120.0, pad=True), do="Hold B for a full second")
    end(rig, sheet, drive)


def end(rig, sheet, drive):
    """The recording saved, and the servos asked: a hand goes to the robot next."""
    on = [i for i in config.ALL_IDS.values() if rig.bus().read_register(i, "Torque_Enable")]
    rig.live = bool(on)                                  # what still holds itself is told with the stop
    sheet.check("the torque is off all seventeen", not on, on or "none left on")
    drive.close()
    rig.held = None


def seen_within(drive, done, timeout_s, for_s=0.0, pad=False):
    """Whether done() came to hold in that time, and for so long, the loop going on meanwhile. pad: the gamepad is what does it,
    so one that went to sleep is woken first."""
    held = 0
    for _ in range(round(timeout_s * config.LOOP_HZ)):
        held = held + 1 if done() else 0
        if held > for_s * config.LOOP_HZ:
            return True
        if pad:
            drive.linked()
        drive.cycle()
    return False


def loop_delay(found):
    """ms by which the robot's servos follow later than sound ones do by themselves (tools/latency.py, later): the middle one of the arm's
    joints, since the loop, the bus and the firmware are the same for all. Fewer than FITTED joints whose figure fits: nan."""
    fits = [j["later_ms"] for j in found.values() if j.get("rms_deg", math.inf) <= FIT_DEG]
    return statistics.median(fits) if len(fits) >= FITTED else math.nan


def delays(rig, sheet):
    """How late each joint follows in this stage's recordings (tools/latency.py), and the delay of the loop in it: what the walking
    simulation's trials added to servos that lag by themselves, and so what its limit is for. After a stop here the postures are reached
    anew: the old recordings would say the same again, whatever was put right."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
    import latency
    found = {}

    def recordings():                                    # one at a time: the hundred of them together are more than the Pi's whole memory
        for path in sorted(rig.folder.glob("study_*.jsonl.gz")) + sorted(rig.folder.glob("walking_*.jsonl.gz")):
            rows = latency.load(path, latency.HERE_USED)
            for name, j in latency.analyse(rows)["joints"].items():
                if j["goal_range_deg"] > found.get(name, {"goal_range_deg": 0})["goal_range_deg"]:
                    found[name] = j
            yield rows

    rig.say("   working it out from this stage's recordings: some minutes, nothing to do")
    beyond = latency.later(recordings())
    missing = [n for n in config.ARM if n not in found or n not in beyond]
    sheet.check("each arm joint's delay is measured", not missing, missing or f"{len(found)} joints", redo="study")
    rig.file("delays.json", {"whole": found, "later": beyond})
    for name, j in found.items():
        sheet.note(name, j["delay_ms"], f"{j['delay_ms']:.0f} ms behind its goal in all" + (f", {beyond[name]['later_ms']:.0f} of them the loop's" if name in beyond else ""))
    worst = loop_delay(beyond)
    late, by = max(((n, j["later_ms"] - worst) for n, j in beyond.items() if j["rms_deg"] <= FIT_DEG), key=lambda e: e[1], default=("none", math.nan))
    if math.isfinite(worst):                             # the middle one says nothing of a single servo
        sheet.reading(f"the latest arm joint ({late}) beyond the middle one", by, "ms", high=LATE_MS, digits=0, redo="study")
        # A joint so slow that no sound servo's figure fits it has none of its own: it is held against the others by its plain delay.
        plain = {n: found[n]["delay_ms"] for n in beyond if n in found}
        odd = {n: plain[n] - statistics.median(plain[m] for m in plain if beyond[m]["rms_deg"] <= FIT_DEG) for n in plain if beyond[n]["rms_deg"] > FIT_DEG}
        for n, by in odd.items():
            sheet.reading(f"{n}, which goes unlike a sound servo, behind the others", by, "ms", high=LATE_MS, digits=0,
                          do=f"With the battery disconnected, turn {n} by hand through its range: it must turn as easily as the others. If it does, " + BUILDER[0].lower() + BUILDER[1:], redo="study")
    cleared_for = gate(rig)
    if cleared_for is None:                              # no limit yet: stage 5 holds this delay against it before anything walks
        sheet.note("the loop's delay, with no limit to hold it against yet", worst, f"{worst:.0f} ms")
    else:
        sheet.reading("the loop's delay, beyond a sound servo's own lag", worst, "ms", high=cleared_for["delay_ms_max"], digits=0, redo="study")


# ------------------------------------------------------------------ stage 4
WALKED = "walked_since_the_look.txt"      # there from the first of stage 5's walks until the neck mount was looked at
SAME_SHEET = "The sheet is stage 4's, or another whose two 100 mm bars are 100 mm by a ruler: on one printed smaller the cube lies beside the jaw. "
TEMPLATE = "Open the mat on a level floor with a metre free all round it, lay the thin board on its middle, and tape the A3 floor template onto the board by its corners. "
FIRST_STAND = ("The first stand under the policy is on the board on the play mat, as in stage 4: a fall there lands on foam. Open the mat on a level floor with a metre free all round it, and lay the thin board on its middle. Press on each corner of the board: if it rocks on a seam of the mat, move it. ")
BARE_FLOOR = ("The robot stays on its stand for this. The walks are on a hard, level, bare floor with two metres clear, for on the mat the robot falls as it walks. Choose the place and measure it: lay the thin board on that floor and the angle gauge on the board. "
              "Set the gauge to zero, then turn it end for end: it shows twice the slope now, and that may be 2 degrees at most, along the walk and across it. Mark the place with tape, on the stand's side of the play mat, clear of it and 1.5 m from its middle at most: the stop's lead is 2 m long. A fall there most likely cracks the neck mount, so have the second printed one at hand. ")
BEHIND = {("x", 1): "Walk along behind it.", ("x", -1): "It comes towards you: see that the PC and the leads lie aside, and two metres behind you are clear too. Stand at its right rear corner and not straight behind it, your arm stretched out to the cord, and go back beside it in small steps.",
          ("y", 1): "Go along to that side with it, so that you stay behind it.", ("y", -1): "Go along to that side with it, so that you stay behind it.",
          ("yaw", 1): "Go round with it, so that you stay behind it and the cord does not wind round the arm.",
          ("yaw", -1): "Go round with it, so that you stay behind it and the cord does not wind round the arm."}
ROOM = {"x": "a metre and a half of clear floor that way", "y": "a metre and a half of clear floor that way", "yaw": "a metre of clear floor all round it, for you too"}
# one grip for every lift: over the centre of mass, 14 mm or more from the legs, which hold still then, and from the arm, on its pad or off it (spikes/handling)
LOOSE = "one hand on the tether, close behind the robot and no higher than its roof, the cord in a loose bow: a pull of 200 g on it can make the robot fall"
TETHER = ("Fold the tether's cord round the foot of the arm's mount and lead it over the roof's right rear, the stop's lead along it. "
          "Where you hold the cord, hold the lead up with it: its weight is not to hang on the robot. Put the PC on the floor too, behind the robot's place there and to its right: from now on the keyboard, the stop and the robot are "
          "within reach of one another. No servo holds anything yet.")


def onto_floor(rig, sheet, stance="study", board=False):
    """From the stand to the floor template: the legs hold their stance, two hands carry the robot. board: stage 5's first stand, on the mat."""
    where = getattr(rig, "on_floor", None)
    if where is None and rig.held is None and not getattr(rig, "tethered", False):       # in stage 4 the template's step has said it, on the day it was taken
        if rig.stage == 5:                               # before anything stands there: on a slope it can fall before its first step
            rig.ask(BARE_FLOOR)
        rig.ask((TEMPLATE + SAME_SHEET if stance == "study" else FIRST_STAND if board else "") + TETHER)
        rig.tethered = True
    drive = begin(rig, sheet)
    if where == stance:
        return drive
    if stance == "study":
        rig.progress.set_floor(rig.stage)
        rig.ask("Lift the robot by its sides, high up and close behind the arm, thumbs over the roof's edge, off the stand, the tail first. Keep one of your own feet on the stand's board: without it the tape lifts the stand too. Set the robot down on the floor template, each sole "
                "inside its outline. The tether hangs slack over its right rear, the stop is within reach.")
    else:
        # The legs change on the stand, as in stage 3: held in the air by both hands, the robot leaves none for Enter.
        unpark(drive)
        drive.back()
        if where:
            sheet.check("the robot is on its stand for the change of stance", on_its_stand(rig, drive, "Lift the robot by its sides, high up and close behind the arm, thumbs over the roof's edge, and set it on its stand, the "
                        "belly on the plate and the feet hanging free. Then hands off: on Enter the legs change their stance."), do="Set it on its stand so that nothing touches the soles")
        rig.progress.set_floor(rig.stage)
        drive = hub_at(rig, sheet, "walking")
        rig.ask("Lift the robot by its sides, high up and close behind the arm, thumbs over the roof's edge, off the stand, the tail first. Keep one of your own feet on the stand's board: without it the tape lifts the stand too. The stop lies on the floor beside you, its lead slack. Set it down on the floor, " +
                ("on the place that you measured, facing the clear side" if rig.stage == 5 and not board else "on the board on the mat") +
                ", both soles flat. Then take your hands off, clear of the arm: it moves next.")
    standing(rig, sheet, drive, stance)
    rig.on_floor, rig.on_board = stance, board
    return drive


def standing(rig, sheet, drive, stance):
    c = drive.controller
    limit_mm, limit_deg = c.feet_tolerance[stance]
    walks = rig.stage == 5                               # before a walk the program looks at the floor itself, sole by sole
    for tries in range(3):
        drive.run(1.0 if walks else 0.5)
        slope = 0.0 if walks else floor_slope(drive)
        present = c.hwi.posture16()
        mm, deg = (math.nan, math.nan) if present is None else armlib.feet_offset(c.arm, present[:10], c.hubs[stance])
        if c.last_feet == [True, True] and mm <= limit_mm and deg <= limit_deg and slope <= modes_at.FLOOR_DEG or tries == 2:
            break
        rig.ask(f"The feet do not stand as they should. Lift the robot once more by its sides, high up and close behind the arm, thumbs over the roof's edge, and set it down anew{', each sole inside its outline' if stance == 'study' else ''}, "
                "both soles flat, no cord or cable under them. Then hands off, clear of the arm.")
    again = AGAIN
    shut = c.last_feet == [True, True]
    if not shut and c.last_feet is not None and any(c.last_feet) and (floor_slope(drive) if walks else slope) <= modes_at.FLOOR_DEG:
        again = SWITCH_OPEN
    sheet.check("both foot switches are closed", shut, "yes" if shut else "no reading" if c.last_feet is None else " and ".join(f"the {n} open" for n, f in zip(FOOT, c.last_feet) if not f), again)
    again = AGAIN
    stands = c.posture()                                 # parked, the legs hold another posture than the hub's, with the soles in the same place
    if stands is not None and (off := np.degrees(np.abs(stands[:10] - c.machine.hold[:10]))).max() >= HELD_OFF_DEG:
        again = f"The leg joint {config.STUDY_LEGS[int(off.argmax())]} stands {off.max():.1f} deg off its place: look whether a cable, a screw or something else holds it, and take that away. If nothing does: {AGAIN[0].lower()}{AGAIN[1:]}"
    sheet.reading("the feet from their stored places", mm, "mm", high=limit_mm, do=again)
    sheet.reading("and turned by", deg, "deg", high=limit_deg, do=again)
    if not walks:
        sheet.reading("the floor under it slopes by", slope, "deg", high=modes_at.FLOOR_DEG, do=SLOPES)


SLOPES = ("See that no cord, cable or fold lies under a foot and that the board lies level, then set it down with both soles flat. "
          "If it repeats, hold the angle gauge to the stand too: it may not have stood level in stage 3. If it did, the IMU's board sits tilted in the body, or both legs' zeros are off alike. " + BUILDER)


def floor_slope(drive):
    """deg: how far the floor under both soles falls away, by the legs and the IMU, over half a second of standing still."""
    c = drive.controller
    ups = [r["imu"][3:6] for r in drive.run(0.5) if r.get("imu") is not None]
    present = c.hwi.posture16()
    if not ups or present is None:
        return math.nan
    up = np.mean(ups, axis=0)
    return math.hypot(*armlib.floor_off(c.arm, present[:10], up if c.level is None else watches.turned(up, c.level, (0.0, 0.0, 1.0))))


def level_floor(sheet, drive, what):
    """The reaches are held against how the trunk stands before them, so that is held against upright first: a robot set down on a cord
    leaned by 20 degrees and passed, and so did one that tipped while the cube was set."""
    sheet.reading(f"{what}: the floor under it slopes by", floor_slope(drive), "deg", high=modes_at.FLOOR_DEG, do=SLOPES)


def template(rig, sheet):
    rig.ask(TEMPLATE + TETHER)
    rig.tethered = True
    rig.yes("Hold a ruler to both of the template's bars marked 100 mm, the one along the sheet and the one across. Is each 99.5 to 100.5 mm long?", sheet, "Print the A3 sheet again at 100 %, with no fitting to the page")


def set_down(rig, sheet):
    drive = onto_floor(rig, sheet)
    rig.yes("Is each sole inside its outline on the template, flat, with no gap at heel, toe or either side?", sheet, "The next time, set each sole into its outline before you take your hands off")
    unpark(drive)


def reach_study(rig, sheet):
    drive = onto_floor(rig, sheet)
    unpark(drive)
    play(rig, sheet, drive, "study", floor=True)


def reach_walking(rig, sheet):
    drive = onto_floor(rig, sheet, "walking")
    play(rig, sheet, drive, "walking", floor=True)


def displaced(arm, legs, hub):
    """[(name, the ten legs' angles with one joint turned)], whichever way takes the feet further off the hub's: the other way can bring
    feet that stand a little off nearer. By enough to leave both places that the program takes as the walking stance, the hub and where
    the policy stops (library.stands)."""
    out = []
    for name, joint, measure in (("a step wide", "left_hip_roll", 0), ("a foot turned", "right_hip_yaw", 1)):       # mm, deg
        turned = np.tile(np.array(legs, float), (2, 1))
        turned[:, config.STUDY_LEGS.index(joint)] += np.radians([12.0, -12.0])
        out.append((name, max(turned, key=lambda q: armlib.feet_offset(arm, q, hub)[measure])))
    return out


def feet_moved(rig, sheet):
    """A foot set down off its place, in the numbers alone: the legs' angles as they read now, with one joint turned. Read as the program
    reads them, the feet are then in no stance. From there it refuses to reach (robot/tests), unless each leg joint is so near its goal
    (controller.LEG_SAG_DEG) that it takes the difference for sag. No foot is moved."""
    drive = onto_floor(rig, sheet, "walking")
    c, now = drive.controller, drive.controller.hwi.posture16()
    if now is None:
        raise Stop(f"servos not answering: {c.hwi.missing}", PLUGS)

    def read(legs):
        return armlib.stance_of(c.arm, legs, c.hubs, c.feet_tolerance, c.stands)
    here = read(now[:10])
    sheet.check("where they stand the feet read as the walking stance", here == "walking", here or "neither stance",
                "The next time, set it down with both soles flat")
    for name, legs in displaced(c.arm, now[:10], c.hubs["walking"]):
        seen = read(legs)
        sheet.check(f"{name}, in the readings, is beyond the feet's tolerance", seen is None, seen or "neither stance")


def park_low(rig, sheet):
    begin(rig, sheet)                                    # a stop in this very step, and the robot is on its stand without power
    drive = finish(rig, sheet)
    if getattr(rig, "on_floor", None):
        sheet.check("the robot is back on its stand", on_its_stand(rig, drive, "Lift the robot by its sides, high up and close behind the arm, thumbs over the roof's edge, back onto its stand, "
                    "the belly on the plate and the feet hanging free. If the stand is out of reach, bring it first, a metre beside the robot, the stop between the two. Then hands off."), do="Set it on its stand before the legs let go: standing on the floor, it would fall")
    rig.ask("Push the blocks under its feet, wherever they hang. Then hands clear: on Enter everything lets go.")
    drive.machine.off_asked_s = 180.0                    # asked and answered just now, but a gamepad that sleeps is woken first
    drive.type("shutdown", lambda: drive.halted, "the shutdown", 10.0)
    end(rig, sheet, drive)


def mount_again(rig, sheet):
    """A run of stage 5 that stopped after its walks never came to its look at the mount: then it comes first."""
    if (rig.folder / WALKED).exists():
        mount_look(rig, sheet)


def mount_look(rig, sheet):
    """Walking rocks the arm sideways at every step, and in the simulation that tires the neck mount, the forearm and the shoulder part (BRINGUP.md, stage 5).
    The shoulder part cracks first on top of its upper round end, on the side of the screws' heads and not of the horn, so it shows (hollow/LINK_STRENGTH.md)."""

    def whole(first, question, do):
        """A cracked part is changed: the arm comes off for it, and for the mount the legs and the soles' plugs too. So the stages from `first` on count no more."""
        try:
            rig.yes(question, sheet, do)
        except Stop:
            rig.progress.withdraw(first, steps_too=True)
            raise
    whole(1, "Nothing moves now. Look at the neck mount from behind, with a lamp: the opening that the shoulder servo went in through, most of all at its two upper corners "
            "(hollow/mount_look.png shows them), and the edge above the servo. Is it whole, with no crack and no white line?", "The robot does not walk on: the second mount goes in (hollow/BUILD.md, Changing the mount), and the second plate is printed again")
    whole(1, "Lay a fingernail across an upper corner of that opening, half on the bar above it and half on the wall beside it, and press the bar forward beside the corner with your other thumb, "
            "about 1 kg, three times. Then the other corner. Does the bar stay still under the nail at both?", "The robot does not walk on: the bar has cracked through, and the second mount goes in (hollow/BUILD.md, Changing the mount), and the second plate is printed again")
    whole(1, "Hold the body with one hand and rock the mount gently from side to side with the other, at the servo that it holds. It can give a little, like a spring. Is it free of any knock or click? y: no knock and no click. n: a knock or a click.",
            "The robot does not walk on: a neck screw's hole has worn, a screw has come loose, or a bracket has cracked. Look at the four neck screws and at the brackets with their screws (MAINTENANCE.md, Inside the body)")
    whole(2, "Now the two other parts that a walk tires. The forearm link: from the front and above, the short wall between the two arms of its fork, at the round end on the elbow servo's horn; from the front and below, "
            "the inner side of the fork's arm without the cable clip, and its corner with the web between the arms; from behind and below, where that arm leaves the round end; and from the right into the round end's holes. Then the two inner corners where these arms meet the servo's holder, the one of that same arm while a thumb presses that arm in its middle, first towards the other arm, then away from it, which opens a crack there. The shoulder part: from above and behind, the flat top of its upper round end, round the screws into the shoulder yaw servo's horn. Are both whole, with no crack, no white line and no broken paint line?", "The robot does not walk on: that part is changed for a new one (hollow/BUILD.md, Changing the forearm link and the shoulder part), and the second plate is printed again")
    (rig.folder / WALKED).unlink(missing_ok=True)


def sits(rig, rows):
    """Whether the trunk stands as it did on its stand at stage 3, and still. The stand is on the floor now, which may slope by some degrees."""
    seen, up = [r["imu"] for r in rows if r.get("imu") is not None], armprep.load_config(rig.config).get("stage_3_up")
    if not seen or not up:                               # nothing to go by: the feet and the word count alone, as they did
        return True
    return lean(np.mean([v[3:6] for v in seen], axis=0), up) <= ON_STAND_DEG and np.median([np.linalg.norm(v[:3]) for v in seen]) <= STILL_RAD_S


def on_its_stand(rig, drive, how):
    """Asked until both feet hang free now, with the hands off, and the gyro has seen the robot carried: then it is on its stand. That
    the feet were in the air once says little: it can have been set down on the floor again. Nor do two open switches say it by
    themselves, nor a knock: they share a wire, and on the floor the robot falls when its legs let go. So a person says it too."""
    shut = []                                            # which soles read a touch, each time that the robot was carried and a person said that nothing is under them
    again, drive.turned = "", 0.0                        # over the tries together: one who has lifted it only takes away what is left under a foot
    for _ in range(3):
        lies = rig.hold_ask(f"\n>>> {again}{how}\n    Does its belly lie on the plate and its tail on the shelf, with nothing under its feet? Type y or n, then press Enter.").lower()
        last = drive.run(0.5)
        carried = drive.turned >= CARRIED_S
        for _ in range(4):                               # the hand is just leaving it
            if lies not in ("y", "yes") or sits(rig, last):
                break
            last = drive.run(0.5)
        crooked = lies in ("y", "yes") and not sits(rig, last)
        if crooked:
            again = "It leans otherwise than it sat on its stand in stage 3, or a hand still moves it: hands off. If the floor slopes, lift the robot off first, then put the stand on a level place. "
            continue
        if carried and lies in ("y", "yes") and all(row.get("feet") == [False, False] for row in last):
            rig.on_floor = None
            rig.progress.off_floor()
            if shut and any(shut[-1]) and not rig.hold_ask("\n>>> A foot switch read closed a moment ago, with the robot carried. Was something under that sole, which you took away? Type y or n, then press Enter.").lower().startswith("y"):
                stuck_shut(rig, shut[-1])
            return True
        if carried and lies in ("y", "yes"):
            shut.append([all((row.get("feet") or [False, False])[side] for row in last) for side in (0, 1)])
        again = "Both feet did not hang free. " if carried else "The robot was not seen to move. "
    if len(shut) > 1 and any(stuck := [all(s) for s in zip(*shut)]):
        stuck_shut(rig, stuck)
    return False


def stuck_shut(rig, feet):
    """What was measured on the floor since the switches were last seen to open is measured again: in a walk each foot is counted as it lifts."""
    raise Stop(f"the {' and the '.join(f for f, s in zip(FOOT, feet) if s)} switch reads closed with that foot in the air", SWITCH_SHUT, redo={5: "after", 6: "pickups"}.get(rig.stage, "study"))


# ------------------------------------------------------------------ stage 5
def gate(rig):
    """data/walk_gate.json, what the walking simulation says of the first walks (spikes/walking/program.py --gate), or None:

    {"policy_sha256": "...", "tilt_deg_max": 12, "arm_error_deg_max": {"shoulder_yaw": .., ...}, "seconds_at_limit_max": 0.6, "delay_ms_max": 90,
     "model_sha256": "...", "contract_sha256": "...", "stop_s_max": 2.0, "commands": [{"say": "forward, slowly", "axis": "x", "sign": 1, "speed": 0.6, "seconds": 15}, ...],
     "look_ahead_deg_max": 40 (may be missing), "source": "where it is shown"}

    delay_ms_max: the delay the trials added to the simulated servos' own lag, goals and readings together.

    walked_at: the full sticks and the steps of those walks, as the policy's clearance gave them. A test holds the two to each other.
    model_sha256, contract_sha256: of the body (hollow/robot.xml) and of the contract file those walks were run with.
    stop_s_max: from the command going to zero until the program sees the robot stand still, its half second of watching included.
    speed: the least share of the stick's full way that counts as that walk, 0.5 where it is not given."""
    path = getattr(rig, "gate_file", GATE)
    if not path.exists():
        return None
    data = json.loads(path.read_text(encoding="utf-8"))
    number = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and v > 0        # noqa: E731
    need = ("tilt_deg_max", "seconds_at_limit_max", "delay_ms_max", "stop_s_max")
    wrong = [k for k in need if not number(data.get(k))] + [k for k in ("look_ahead_deg_max",) if k in data and not number(data[k])]
    errors = data.get("arm_error_deg_max")
    if not isinstance(errors, dict) or not all(number(errors.get(j)) for j in config.ARM):
        wrong.append("arm_error_deg_max")
    wrong += [k for k in ("policy_sha256", "model_sha256", "contract_sha256") if not isinstance(data.get(k), str) or len(data[k]) != 64]
    commands = data.get("commands")
    if not isinstance(commands, list) or not commands or not all(
            isinstance(c, dict) and c.get("say") and c.get("axis") in ("x", "y", "yaw") and c.get("sign") in (-1, 1) and number(c.get("seconds")) for c in commands):
        wrong.append("commands")
    elif not all(c.get("speed") is None or number(c["speed"]) and c["speed"] <= 1 for c in commands):
        wrong.append("commands' speed")
    if wrong:
        raise Stop(f"{path.name} is not complete: {', '.join(wrong)}", BUILDER)
    return data


def cleared(rig, sheet):
    data = gate(rig)
    if data is None:
        raise Stop("no walking policy is cleared for this robot yet (data/walk_gate.json is not there)",
                   "Nothing by hand: it comes with the program once the walking simulation has cleared one. Stage 6 needs this stage first")
    digest = hashlib.sha256(Path(rig.policy).read_bytes()).hexdigest() if Path(rig.policy).exists() else "no such file"
    sheet.check("the policy on the Pi is the one cleared", digest == data["policy_sha256"], digest[:12], POLICY_FILES.format(data["policy_sha256"][:12]))
    try:
        contract = policy.load(rig.policy)
        clearance = policy.load_cleared(rig.policy, contract)
    except policy.Refused as why:
        raise Stop(str(why), POLICY_FILES.format(data["policy_sha256"][:12]))
    # the clearance's trials and the walks of this stage's file are two runs: both of the same body, by the same contract
    sheet.check("the simulation walked with the parts it was cleared on", data["model_sha256"] == clearance.model_sha256, data["model_sha256"][:12])
    sheet.check("the simulation walked with the contract it was cleared with", data["contract_sha256"] == clearance.contract_sha256, data["contract_sha256"][:12])
    try:
        worst = loop_delay(json.loads((rig.record / "stage3" / "delays.json").read_text(encoding="utf-8"))["later"])
    except (OSError, ValueError, KeyError):
        worst = math.nan
    sheet.reading("the loop's delay, from stage 3", worst, "ms", high=data["delay_ms_max"], digits=0)
    rig.gate = data


def walk_mode(rig, sheet, board=False):
    drive = onto_floor(rig, sheet, "walking", board)
    if drive.machine.mode != "walk":
        unpark(drive)
        drive.back()
        jaw_open(drive, 0.85)
        drive.type("walk", lambda: drive.machine.mode == "walk", "Walk", 10.0)
    try:
        need, colder = watches.walks_from(json.loads((rig.record / "stage3" / "battery.json").read_text(encoding="utf-8")), rig.coldest)
    except (OSError, ValueError, KeyError, TypeError):
        need, colder = math.nan, 0.0
    volts = drive.controller.battery.volts
    sheet.reading("the battery, for a walk's peaks", math.nan if volts is None else volts, "V", low=need,
                  do="Charge the battery" + watches.COLDER.format(colder) * (colder > 0) if math.isfinite(need) else "Take stage 3 again: it measures how far the battery sags")
    return drive


def steady(values):
    """Each value as the middle one of five: one absurd reading of a current counted for as much as the battery's whole sag."""
    values = list(values)
    return [statistics.median(values[max(0, k - 2):k + 3]) for k in range(len(values))]


def longest_run(flags):
    run = longest = 0
    for f in flags:
        run = run + 1 if f else 0
        longest = max(longest, run)
    return longest


def walk_figures(rows, limits):
    """What the rows in which the policy ran show, for stage 5 and for the simulation that gives its limits (spikes/walking/program.py):
    the longest run without an IMU reading (s), the trunk's largest tilt (deg, by the gyro and the accelerometer; not a number
    without a reading), and for each arm joint its largest error (deg) and its longest run at its torque limit (s). limits: SaturationWatch's."""
    parts, last = [[]], None                             # a pause in between, or a silent IMU: the trunk may have been moved meanwhile
    for r in rows:
        if r.get("imu") is None or last is not None and r.get("t", last) - last > 5 * config.LOOP_S:
            parts.append([])
        if r.get("imu") is not None:
            parts[-1].append(r["imu"])
        last = r.get("t")
    tilts = [t for part in parts if part for t in watches.tilts_deg(part, config.LOOP_S)]
    errors, at_limit = {}, {}
    for n, joint in enumerate(config.ARM):
        i = config.ARM_IDS[joint]
        errors[joint] = max((abs(math.degrees(r["arm"][n] - r["present"][10 + n])) for r in rows if r.get("arm") is not None and r.get("present") is not None), default=math.nan)
        at_limit[joint] = config.LOOP_S * longest_run(abs(r["load"].get(i, math.inf)) >= 0.95 * limits[i] for r in rows)
    return {"blind_s": config.LOOP_S * longest_run(r.get("imu") is None for r in rows),
            "tilt_deg": float(np.max(tilts)) if tilts else math.nan, "arm_error_deg": errors, "at_limit_s": at_limit}


def asked_twice(sheet, rows, what):
    """A plug that works loose as the robot moves, while every answer still comes at the second asking. And a servo whose warmth reads as
    nothing by now: no watch would stop it from burning."""
    warmth = next((r["temperature"] for r in reversed(rows) if r.get("temperature")), {0: math.nan})
    cold = min(warmth, key=lambda i: warmth[i])
    sheet.reading(f"{what}: the coldest servo is {cold}", warmth[cold], "C", low=COLD_C, do=NO_WARMTH.format(cold))
    # the cycles, not the answers: one question lost on the wire silences all seventeen at once
    asked = [r.get("asked_again") or () for r in rows]
    share = spread(asked, config.ALL_IDS, 4)
    few = Counter(i for ids in asked if len(ids) <= len(config.ALL_IDS) // 2 for i in ids).most_common(1)
    most = f", servo {few[0][0]} most often" if few and 2 * few[0][1] > sum(0 < len(ids) <= len(config.ALL_IDS) // 2 for ids in asked) else ""
    sheet.reading(f"{what}: cycles in which most had to be asked for twice", sum(len(ids) > len(config.ALL_IDS) // 2 for ids in asked), f"of {len(rows)}",
                  high=max(2, round(ASKED_ALL * len(rows))), digits=0, do=PLUGS)
    sheet.reading(f"{what}: cycles in which an answer had to be asked for twice", sum(map(bool, asked)), f"of {len(rows)}{most}",
                  high=max(3, round(ASKED_SHARE * len(rows))), digits=0, do=NOISE if share else PLUGS)
    pairs = {i: warmth[i] - warmth.get(i + 10 if i < 20 else i - 10, math.nan) for i in config.LEG_IDS.values() if i in warmth}
    hot = max(pairs, key=lambda i: pairs[i] if pairs[i] == pairs[i] else -math.inf, default=None)
    if hot is not None and pairs[hot] >= WARMER_C:
        sheet.note(f"{what}: servo {hot} is warmer than its twin in the other leg by", pairs[hot], f"{pairs[hot]:.0f} C. With the stage over and the stop pressed, turn that joint by hand: one that goes "
                   "harder than its twin rubs somewhere: see that no cable or print touches it")


def judge_walk(rig, sheet, rows, what):
    """The rows of one walk against the simulation's figures for it."""
    data = rig.gate or gate(rig)
    walked = [r for r in rows if r.get("policy")]
    if not walked:
        raise Stop(f"{what}: the policy did not run", BUILDER)
    # the gears' friction grows with their load, and the walking simulation's does not: what they may hold beyond ON_TARGET_DEG comes on top of its largest
    held = held_deg(settling.gravity(rig.held.controller.arm, rig.held.machine.hub[10:]))
    data = {**data, "arm_error_deg_max": {j: data["arm_error_deg_max"][j] + round(max(0.0, more - ON_TARGET_DEG), 1) for j, more in zip(config.ARM, held)}}
    seen = walk_figures(walked, rig.held.controller.saturation.torque_limits)
    if not math.isfinite(seen["tilt_deg"]):
        raise Stop(f"{what}: no IMU reading", BUILDER)
    sheet.reading(f"{what}: without an IMU reading for", seen["blind_s"], "s", high=0.1, do="Press the Pi's expansion board onto its header (MAINTENANCE.md, Inside the body)")
    # A robot that sways more than its simulation has no fault that a hand could find; half way to a fall it stops. In between it is said
    sheet.reading(f"{what}: the trunk tilted by at most", seen["tilt_deg"], "deg", high=(data["tilt_deg_max"] + watches.FALL_DEG) / 2, do="Run the same command again, the tether a little shorter. If it repeats, " + BUILDER.replace("Keep the record. Start", "keep the record, start", 1))
    if seen["tilt_deg"] > data["tilt_deg_max"]:
        sheet.note(f"{what}: that is more than in the simulation", data["tilt_deg_max"], f"{data['tilt_deg_max']:.0f} deg there. It is in the record")
    for joint in config.ARM:
        # the simulation's largest, and what a real joint may be off at rest already: friction and the dead zone, which the simulated servos lack
        sheet.reading(f"{what}: {joint} behind by", seen["arm_error_deg"][joint], "deg", high=data["arm_error_deg_max"][joint] + ON_TARGET_DEG + PLAY_DEG, do=BUILDER)
        if seen["arm_error_deg"][joint] > data["arm_error_deg_max"][joint] + ON_TARGET_DEG:
            sheet.note(f"{what}: {joint}, more than in the simulation", None, "as gears with play would be. With the stage over and the stop pressed, rock that joint by hand: one with much more play than the others gets a new servo")
        sheet.reading(f"{what}: {joint} at its torque limit for", seen["at_limit_s"][joint], "s", high=data["seconds_at_limit_max"], do=BUILDER)
    fed = [r["voltage_by_id"] for r in walked if r.get("voltage_by_id")]
    if fed:
        lost = {i: rig.idle[i] - statistics.mean(v[i] for v in fed if i in v) for i in config.ALL_IDS.values() if any(i in v for v in fed)}
        legs, arm = ([lost[i] for i in some.values() if i in lost] for some in (config.LEG_IDS, config.ARM_IDS))
        # the arm's lead leaves the supply before the board's two tails: what the legs lose beyond the arm, they lose in their own feed. The hanging legs of stage 3 draw nothing
        sheet.reading(f"{what}: the legs' servos read lower than the arm's by", statistics.mean(legs) - statistics.mean(arm) if legs and arm else math.nan, "V", high=LEGS_FEED_V,
                      do="With the battery disconnected, see to the two wires at the servo board, their joints, screws and the 10 A fuse, and press the plugs of both legs' cables home (WIRING.md; MAINTENANCE.md, Inside the body)")
        twins = {i: lost[i] - lost[i + 10 if i < 20 else i - 10] for i in config.LEG_IDS.values() if i in lost and (i + 10 if i < 20 else i - 10) in lost}
        # a weak plug takes as much from every servo behind it, and the steps of 0.1 V decide which reads the lowest: the first of them is next to it
        low = min((i for i in twins if twins[i] >= max(twins.values()) - 0.3), default=None)
        if low is not None:
            sheet.reading(f"{what}: servo {low}, or one behind it, reads lower than its twin in the other leg by", max(twins.values()), "V", high=LEG_FEED_V,
                          do="With the battery disconnected, press that servo's plugs home and those of the one before it, and look along the cable between them (MAINTENANCE.md, Inside the body, for one inside it)")
    # between two cycles in a row that both ran the policy: a pause has rows of its own, and a stall has none
    gaps = np.array([b["t"] - a["t"] for a, b in zip(rows, rows[1:]) if a.get("policy") and b.get("policy")] or [math.nan])
    sheet.reading(f"{what}: the longest wait for a cycle", float(gaps.max()), "s", high=LONGEST_S, do=PI_BUSY)
    for share, most in ((95, PERIOD_MS), (99, LATER_MS)):
        sheet.reading(f"{what}: the loop's period, {share}th percentile", float(1e3 * np.percentile(gaps, share)), "ms", high=most, do=PI_BUSY)
    sheet.check(f"{what}: every servo answered every time", not any(r.get("missing") for r in walked), do=PLUGS)
    asked_twice(sheet, walked, what)
    # the program's own look comes to each leg every ten seconds, and a walk is over in five: one that let go in it was filed as walked
    bus, legs = rig.held.controller.hwi.bus, config.LEG_IDS.values()
    limp = watches.LetGoWatch.check(bus.read_each(list(legs), "Torque_Enable"), legs, {}) | {i: why for i, why in rig.held.controller._gives_way().items() if i in legs}
    without = f"no torque in servo {min(limp, default=0)}"
    sheet.check(f"{what}: every leg servo has its torque still", not limp, sorted(limp) or "all ten", what_to_do(without))
    both = [(r["legs"], r["present"][:10]) for r in walked if r.get("legs") is not None and r.get("present") is not None]
    share = swing_shares(*(np.degrees([b[k] for b in both]).reshape(-1, 10) for k in (0, 1)))
    stuck = [n for n, s in zip(config.STUDY_LEGS, share) if s < LEG_MOVES_SHARE]
    if stuck:                                            # what turned on its servo, or was tightened there, has another zero now, and a hip's does not show in the soles
        rig.progress.withdraw(3, steps_too=True)
    sheet.check(f"{what}: every leg joint moves with its goal", bool(both) and not stuck, ", ".join(stuck) or f"{int(np.sum(np.isfinite(share)))} of ten swing", SLIPPED)


def swing_shares(goal, seen):
    """For each leg joint, the smallest share of its goal's swing that it followed in any second of the walk, or inf where no goal swung. By the
    second, for a joint that seizes halfway has swung before. It is given a third of a second more, for it comes after its goal. Both are
    smoothed over a tenth of a second: a goal that jumps and comes back at once moves no joint. A joint that
    stands near an end of its range, as far that way as it came in this walk, is let off while the goal lies beyond it: the policy leans on the
    left knee's end, and no goal moves a joint there."""
    span, late, share = config.LOOP_HZ, config.LOOP_HZ // 3, np.full(10, math.inf)
    goal, seen = (np.array([some[k:k + 5].mean(axis=0) for k in range(len(some) - 4)]).reshape(-1, 10) for some in (goal, seen))
    lowest, highest = seen.min(axis=0, initial=math.inf), seen.max(axis=0, initial=-math.inf)
    for k in range(0, len(goal) - span - late + 1, span // 5):
        g, s = goal[k:k + span], seen[k:k + span + late]
        asked, stands = np.ptp(g, axis=0), s.mean(axis=0)
        at_end = ((LEG_ENDS_DEG[1] - stands < 8.0) & (highest - stands < 4.0) & (stands - g.min(axis=0) < asked / 3)
                  | (stands - LEG_ENDS_DEG[0] < 8.0) & (stands - lowest < 4.0) & (g.max(axis=0) - stands < asked / 3))
        share = np.minimum(share, np.where((asked >= GOAL_SWINGS_DEG) & ~at_end, np.ptp(s, axis=0) / np.maximum(asked, 1e-9), math.inf))
    return share


LEG_ENDS_DEG = np.array([(-30, -25, -70, -90, -90, -30, -25, -30, -90, -90), (30, 25, 30, 90, 90, 30, 25, 70, 90, 90)])      # the model's (legs/duck.xml); a real joint may end a little before
# (call) a joint whose goal swings by so much in a second and that itself moves by less than this share stands still. In 1,360 walks of the simulation the
# smallest share was 0.37, and 0.10 with gears as stiff as their published model has them at rest; a joint that stands still reads up to 0.03, by its encoder's steps
GOAL_SWINGS_DEG, LEG_MOVES_SHARE = 6.0, 0.06
LOOK_S = 3.0


def look_ahead(rig, sheet, drive):
    """Before the policy first has the legs: it runs on what this robot's own sensors read, standing on held legs, and nothing it asks for
    is sent. Whatever is wrong in what it is given shows here, where nothing moves."""
    rig.say("   the policy runs on the robot's readings for three seconds, and the legs stay held: nothing moves")
    drive.rows.clear()
    drive.walker.ahead = []
    try:
        drive.run(LOOK_S)
    finally:
        goals, drive.walker.ahead = np.array(drive.walker.ahead, dtype=float).reshape(-1, 10), None
    save_rows(rig, drive, "look_ahead.jsonl")
    rig.file("look_ahead.json", goals.tolist())
    sheet.reading("held: the policy answered on the robot's own readings for", len(goals) * config.LOOP_S, "s", low=0.9 * LOOK_S, do=BUILDER)
    held = drive.controller.hubs["walking"]
    far = np.degrees(np.abs(goals - held))
    sheet.reading("held: its leg goals from the legs' posture by at most", float(far.max()), "deg", high=(rig.gate or gate(rig)).get("look_ahead_deg_max", LOOK_DEG),
                  do="Nothing by hand: the policy is given something that its training never had. " + BUILDER)


def supported_stand(rig, sheet):
    drive = walk_mode(rig, sheet, board=True)
    look_ahead(rig, sheet, drive)
    rig.ask(f"The stop beside the PC's Enter key. If the robot falls, press the stop, not Enter. Now {LOOSE}. Three seconds after Enter the policy runs, and the robot stands by itself for ten seconds: by then the other hand is at the stop.")
    rig.say("   the other hand to the stop: the policy runs in three seconds")
    drive.run(3.0)
    drive.rows.clear()
    drive.controller.raw = drive.controller.floor = None # this stand is to be read anew
    policy_runs(drive, True)
    drive.run(getattr(rig, "stand_s", 10.0))
    policy_runs(drive, False)
    rows = list(drive.rows)
    save_rows(rig, drive, "stand.jsonl")
    # The program reads this too and walks nowhere beyond it. Under the policy the feet lie flat, so what the legs read here is their zeros'.
    # Before the walk's own figures: a trunk that tilts with the floor under it is the floor's doing.
    soles_since(rig, sheet, drive, "standing", drive.controller.raw or (math.nan, math.nan))
    joint, by = hunting(rows)
    sheet.note("a leg joint moves to and fro as it stands by, at most", round(by, 2), f"{by:.1f} deg ({joint}). " + (
        "About as much as gears with little play" if by < WORN_DEG else "The robot stood on the policy for less than a second" if not by >= WORN_DEG else
        f"In simulation the legs do that with some {by * 0.75:.0f} degrees of play in the servos' gears: with the stage over and the stop pressed, rock all ten leg joints by hand, that one first. "
        "One that has much more play than its twin gets a new servo before the long walks; until then keep the stick a little short of its end"))
    judge_walk(rig, sheet, rows, "standing")


def hunting(rows, last_s=5.0):
    """The leg joint that moves to and fro the most as the robot stands on the policy, and by how much (deg): the middle of its one-second swings
    over the last seconds of the stand. A leaning trunk that comes to rest moves the joints too, but one way and early."""
    q = [r["present"][:10] for r in rows if r.get("policy") and r.get("present") is not None][-round(last_s * config.LOOP_HZ):]
    n = round(config.LOOP_HZ)
    if len(q) < n:
        return "not read", math.nan
    q = np.degrees(np.array(q, float)[len(q) % n:].reshape(-1, n, 10))
    swings = np.median(np.subtract(*np.percentile(q, (95, 5), axis=1)), axis=0)
    k = int(np.argmax(swings))
    return config.STUDY_LEGS[k].replace("_", " "), float(swings[k])


SAME_SLOPE = ("Two places read the same slope, so it is not the floor: the IMU's board sits tilted in the body, or a leg's horn has slipped. Run the same command again: on the blocks it tells a slipped horn. If it finds none, see whether the IMU's board has come loose, and press it flat onto its place (MAINTENANCE.md, Inside the body). If it repeats, " + BUILDER.replace("Keep the record. Start", "keep the record, start", 1))


def soles_judged(sheet, when, soles, floor, floor_was=None):
    """floor: the controller's, read with them, or None. floor_was: what the place before this one read."""
    sheet.reading(f"{when}: a sole reads nose up or down off level by at most", float(np.abs(soles).max()), "deg", high=modes_at.SOLES_DEG, do=SOLES_OFF)
    sheet.reading(f"{when}: the soles read apart by", abs(soles[0] - soles[1]), "deg", high=modes_at.SOLES_TWIST_DEG, do=SOLES_OFF)
    if floor is not None:
        sheet.reading(f"{when}: the floor slopes by", math.hypot(*floor), "deg", high=modes_at.FLOOR_DEG,
                      do=SAME_SLOPE if floor_was is not None and math.dist(floor, floor_was) <= SOLES_DEG else SOLES_OFF)


def compared(rig, sheet, name, by, high=SLIPPED_DEG):
    """A twist that has changed is a leg's zero that has moved: stage 3 reads them all again, and nothing after it counts until then."""
    if math.isfinite(by) and not abs(by) <= high:
        rig.progress.withdraw(3, steps_too=True)
    sheet.reading(name, abs(by), "deg", high=high, do=SLIPPED)


def read_soles(drive, seconds=6.0):
    """Both soles off level by the configuration's zeros, read anew while the robot stands on the policy."""
    drive.controller.raw = drive.controller.floor = None
    for _ in range(round(seconds * config.LOOP_HZ)):
        if drive.controller.raw is not None:
            break
        drive.cycle()
    return drive.controller.raw or (math.nan, math.nan)


def soles_since(rig, sheet, drive, when, soles):
    """The soles as they were just read against stage 3's, and the correction kept. A horn that slips in a walk or a reach leaves the
    policy walking, on a zero that is no longer true. A foot on the cord reads like a slip, so that is looked at once more."""
    was = twist_of(levelled(rig, stage_3s_legs(rig)))
    changed, floor_was = np.subtract(*soles) - was, None
    if not (abs(changed) <= SOLES_DEG and modes_at.soles_level(soles) and modes_at.floor_level(drive.controller.floor)):
        floor_was = drive.controller.floor
        soles = stand_anew(rig, drive, (f"The floor reads {modes_at.slope(drive.controller.floor)}. " if not modes_at.floor_level(drive.controller.floor) else
                                        f"The soles read {soles[0]:+.1f} and {soles[1]:+.1f} degrees off level, {abs(changed):.1f} otherwise than in stage 3. "
                                        if math.isfinite(changed) else "The soles could not be read: a foot switch stayed open, or the robot did not stand still. ") +
                           "Take the robot by its sides, high up and close behind the arm, thumbs over the roof's edge, and set it down " + ("turned the other way round on the board, " if getattr(rig, "on_board", False) else "half a step on and turned the other way round, on clear, level floor, ") +
                           "nothing under either foot.")
        changed = np.subtract(*soles) - was
    if math.isfinite(changed):                           # before the limits that say nothing of a slip. Without a reading a foot switch is open, and no horn is loose
        compared(rig, sheet, f"{when}: the soles' twist has changed since stage 3 by", changed)
    soles_judged(sheet, when, soles, drive.controller.floor, floor_was)
    moved = keep_untwist(rig, drive.controller.untwisted + drive.controller.untwist)
    sheet.note("the ankles' zeros moved for a twist between the soles", moved, f"{moved:+.2f} deg the left one, and the right one as far the other way")


def policy_runs(drive, on):
    """The policy on, or off: the line is a toggle, and the person may have pressed A."""
    if drive.machine.paused is on:
        drive.type("pause", lambda: drive.machine.paused is not on, "the policy" if on else "the pause", 5.0)


def stand_anew(rig, drive, why):
    """The robot in Walk, paused, stands on the policy for some seconds: only then the feet lie flat and the legs read their own zeros."""
    rig.ask(f"{why} Then {LOOSE}. Leave the gamepad alone. Three seconds after Enter the policy runs for some seconds, and the robot stands by itself: by then the other hand is at the stop.")
    drive.run(3.0)
    for _ in range(3):                                   # an A pressed all the same switches it off again
        policy_runs(drive, True)
        soles = read_soles(drive)
        if math.isfinite(soles[0]):
            break
    drive.run(2.0 + abs(drive.controller.untwist) / controller_at.UNTWIST_DEG_S)            # until what was found is out of the ankles' zeros
    policy_runs(drive, False)
    return soles


SLIPPED = ("The stop pressed and the robot on its stand, turn each foot, ankle, knee and hip gently by hand: one that has play against its servo has a loose horn screw. "
           "Tighten it, then run stage 3 again, for its zero has moved. If nothing is loose, or this comes again after that: " + BUILDER)
FEET_AWAY = ("The feet stand elsewhere than the held legs would have them. If they stood flat on clear floor, a hip's horn may have slipped sideways: "
             "the stop pressed and the robot on its stand, turn each leg gently by hand at its hip. Tighten a loose horn screw and run stage 3 again. If nothing is loose, or this comes again after that: " + BUILDER)
AXES = {"x": 0, "y": 1, "yaw": 2}


def on_command(row, axis, sign, speed, share, limits=None):
    """Whether the policy was told to walk this way at `speed` or more of what this robot allows, and next to nothing else.
    limits: the ranges the policy was cleared for, which a full stick gives. None: the gamepad's own."""
    if not row.get("command"):
        return False
    ranges = (gp.X_RANGE, gp.Y_RANGE, gp.YAW_RANGE) if limits is None else (limits.x, limits.y, limits.yaw)
    full = [share * abs(low if c < 0 else high) for c, (low, high) in zip(row["command"], ranges)]
    part = [c / most if most else 0.0 for c, most in zip(row["command"], full)]
    return sign * part[axis] >= speed and all(abs(p) <= 0.3 for n, p in enumerate(part) if n != axis)


def on_command_rows(rows, controller, command):
    """The cycles of a walk that count for this one of the cleared commands."""
    return [r for r in rows if r.get("policy") and on_command(r, AXES[command["axis"]], command["sign"], command.get("speed") or 0.5, controller.walk_share, controller.limits)]


def stood_s(rows):
    """The longest time (s) in which the legs stood still, as the program itself says it (controller.StillWatch): jitter is no step."""
    still = controller_at.StillWatch()
    stands = [still.update(k * config.LOOP_S, None if r.get("present") is None else r["present"][:10], True) for k, r in enumerate(rows)]
    longest = longest_run(stands)
    return config.LOOP_S * (longest - 1) + controller_at.STILL_S if longest else 0.0


def steps_of(rows):
    """What a walk shows besides the legs' angles: how often the foot that did so least left the floor (each switch closed, then open for
    OPEN_READS readings or more), the turning (rad/s) of the trunk's quietest axis, 5th to 95th percentile, and how far it turned, deg to its left."""
    lifts = []
    for foot in (0, 1):
        seen = "".join("-" if r.get("feet") is None else "x" if r["feet"][foot] else "o" for r in rows)
        lifts.append(len(re.findall("x(?=o{%d})" % controller_at.OPEN_READS, seen)))
    gyro = np.array([r["imu"][:3] for r in rows if r.get("imu") is not None]).reshape(-1, 3)
    quiet = float(np.subtract(*np.percentile(gyro, (95, 5), axis=0)).min()) if len(gyro) else math.nan
    return {"lifts": min(lifts), "other": max(lifts), "foot": ("left", "right")[lifts.index(min(lifts))], "gyro_rad_s": quiet, "turned_deg": math.degrees(float(gyro[:, 2].sum()) * config.LOOP_S)}


def walk_it(rig, drive, command, k, sign):
    """One command from the gamepad: the cycles walked on it, or None if the soles read too far off for any walk."""
    where = f"The robot is to walk {command['say']}: see that it has {ROOM[command['axis']]}. If it has not, " + (
        "first carry the stop to a place that has it, then the PC to the right of the stop, and only then the robot, soles flat. " if getattr(rig, "walk_told", False) else
        "first lay the stop beside a place that has it, and the PC to its right, out of the walk's way. Then lift the robot by its sides, high up and close behind the arm, thumbs over the roof's edge, and set it down there, soles flat. ") + BEHIND[command['axis'], sign] + " "
    walk = f"walk it {command['say']} for about {command['seconds']:g} seconds. Let the stick go when the gamepad shakes, after a metre, or when you have counted to {command['seconds'] + 3:g}, whichever comes first."
    longer = " If that was too soon, push it again: the seconds add up. If it still steps two seconds after you let go, take it by its body and press the stop."
    if getattr(rig, "walk_told", False):                 # the whole of it was said before the first walk
        rig.ask(where + f"The rest as before: bent down, the cord in a loose bow and the stop in one hand, the gamepad in the other. After Enter press A on the gamepad and let it go, count to four, then {walk} If it goes another way, or steps on its spot, let the stick go and take it by its body, then press the stop.")
    else:
        rig.ask(where + f"It leans 15 degrees to its left all the time. If it leans further, goes another way than you steer, or steps on its spot: let the stick go, take it by its body, never by its arm, and press the stop. If it has fallen already, press the stop and let it lie. "
                f"Now bend down to it: {LOOSE}. Hold the stop in that same hand, and the gamepad in your other hand. After Enter press A on the gamepad and let it go: there is a minute and a half for it. Count to four. Then {walk}{longer} "
                "The stick well over, not against its rim, and in no other direction.")
        rig.walk_told = True
    drive.rows.clear()
    need, walked, unheard = round(command["seconds"] * config.LOOP_HZ), 0, Unheard(rig, drive)
    for _ in range(round((command["seconds"] + 90) * config.LOOP_HZ)):
        row = drive.cycle()
        unheard.look(row.get("policy"))
        walked += bool(row.get("policy") and on_command(row, k, sign, command.get("speed") or 0.5, drive.controller.walk_share, drive.controller.limits))
        if walked >= need:
            break
        if drive.controller.raw is not None and not (modes_at.soles_level(drive.controller.raw) and modes_at.floor_level(drive.controller.floor)):
            return None
    if not walked and pad_gone(drive.controller):
        raise Stop("no gamepad is heard: its link is lost, or it was never switched on", "Switch the gamepad on, or put fresh batteries in it")
    return walked


def one_walk(rig, sheet, drive, command, k, sign):
    """One command walked, to its stand: (how long the stop took (s), both soles as read there, the walk's rows)."""
    walked = walk_it(rig, drive, command, k, sign)
    if walked is None:                                   # the program walks nowhere on soles like these. On another spot they may read level
        policy_runs(drive, False)
        soles_since(rig, sheet, drive, f"{command['say']}: before it", drive.controller.raw)
        walked = walk_it(rig, drive, command, k, sign)
        if walked is None:
            soles_judged(sheet, f"{command['say']}: before it", drive.controller.raw, drive.controller.floor)
    drive.controller.shake()                             # nobody bent down behind the robot reads the PC. Before any reading can stop the stage with the stick still pushed
    rig.say("\n>>> Let the stick go.")
    sheet.reading(f"{command['say']}: walked", walked * config.LOOP_S, "s", low=0.95 * command["seconds"], do="Press A and let it go, count to four while the robot stands, and only then push the stick, for the whole time")
    # a policy stands still on a command that is too small for it, or treads on the spot, and nothing else here would tell that from a walk
    told, further = on_command_rows(drive.rows, drive.controller, command), "Push the stick further over. If it does not walk all the same: " + BUILDER
    sheet.reading(f"{command['say']}: the legs stood still on it for", stood_s(told), "s", high=STOOD_S, do=further)
    did = steps_of(told)
    sheet.reading(f"{command['say']}: each foot left the floor", did["lifts"], f"times by the {did['foot']} one", low=LIFTS_S * command["seconds"], digits=0,
                  do=(f"The other foot stepped as it should. If the {did['foot']} one dragged over the floor, " + BUILDER.replace("Keep the record. Start", "keep the record, start", 1) + ". If it stepped too, its switch sticks: t" if did["other"] >= LIFTS_S * command["seconds"] else further + ". If it did walk, a foot switch stays closed: t")
                  + "he stop pressed, press and let go that sole by hand, and check its plug at the Pi (MAINTENANCE.md, Inside the body)")
    sheet.reading(f"{command['say']}: about its quietest axis the trunk turned to and fro by", did["gyro_rad_s"], "rad/s", low=GYRO_RAD_S,
                  do="One axis of the IMU's gyro reads nothing: the program would not see a fall about it. Run stage 1 again. " + BUILDER)
    if k == 2:
        sheet.reading(f"{command['say']}: turned that way by", sign * did["turned_deg"], "deg", low=TURNED_DEG_S * command["seconds"], do=further)
    zero, still = None, False
    for _ in range(round(20 * config.LOOP_HZ)):
        row = drive.cycle()
        if row.get("walk") and not any(row["walk"][:3]):
            zero = drive.rows[-1]["t"] if zero is None else zero
            still = drive.controller.still.standing
            if still:
                break
        else:
            zero = None
    stopped = drive.rows[-1]["t"] - zero if still else math.nan
    trembles = not still and on_both_soles(list(drive.rows))
    soles = read_soles(drive)                            # it stands on until then
    rows = list(drive.rows)
    policy_runs(drive, False)                            # nothing runs while the next one is read, and its A starts the policy
    return stopped, soles, rows, trembles


TREMBLES = ("Its sticks read their middles and its soles stay down, so it stands, but its legs swing to and fro and the program takes that for steps. Look for play at each hip, knee and ankle, and first of all "
            "for a horn that turns on its servo. If there is none: " + BUILDER)


def on_both_soles(rows, seconds=2.0):
    """These last seconds the sticks asked for nothing and neither foot left the floor: a robot that does not stand still so trembles."""
    last = [r for r in rows if r["t"] > rows[-1]["t"] - seconds]
    return not any(any(r["walk"][:3]) for r in last if r.get("walk")) and longest_run(not all(r.get("feet") or [False]) for r in last) * config.LOOP_S < 0.1


def stood_still(sheet, data, say, stopped, trembles=False):
    sheet.reading(f"{say}: stands still after", stopped, "s", high=data["stop_s_max"], do=(TREMBLES if trembles else "If it stepped on with the sticks let go, a stick rests off its middle: "
                  "move it to its end and let it spring back a few times, and if it repeats, take another gamepad, whose controls bash robot/stage.sh gamepad learns"))


def walks(rig, sheet):
    """Each cleared command from the gamepad, its stop included."""
    drive, data = walk_mode(rig, sheet), rig.gate or gate(rig)
    if rig.on_board:
        prompt = ("It stood. Leave the gamepad alone, for its A starts the policy. Lay the stop on the floor beside the place that you measured, as far as its lead goes, and the PC behind it. Then lift the robot by its sides, high up and close behind the arm, thumbs over the roof's edge, off the board, the cord and the stop's lead with it, and set it down on the place that you measured, clear of the mat, facing the clear side, both soles flat: "
                  "its legs hold it there.")
        for _ in range(3):
            rig.ask(prompt)
            drive.run(1.0)
            if drive.controller.last_feet == [True, True]:
                break
            prompt = "A foot switch is open. Lift the robot once more by its sides, high up and close behind the arm, thumbs over the roof's edge, and set it down on that place anew, both soles flat."
        rig.on_board = False
        sheet.check("on the bare floor both foot switches are closed", drive.controller.last_feet == [True, True], drive.controller.last_feet, "The next time, set it down with both soles flat")
        rig.ask("Now take up the mat and the board, folding them away from the robot, and push the empty stand out of the walks' way, the stop within reach of your hand all the while. The walks need the floor.")
    rig.file(WALKED, "")
    walked = rig.progress.parts(rig.stage)               # before this stage last stopped: legs that warm would never get to the last walk
    for n, command in enumerate(data["commands"]):
        if "walk " + command["say"] in walked:
            continue
        k, sign, say = AXES[command["axis"]], command["sign"], command["say"]
        stopped, soles, rows, trembles = one_walk(rig, sheet, drive, command, k, sign)
        save_rows(rig, drive, f"walk_{n}.jsonl")
        stood_still(sheet, data, say, stopped, trembles)
        judge_walk(rig, sheet, rows, say)
        if k < 2:                                        # nothing on the robot sees how far it goes: one that steps on its spot reads like one that walks
            rig.say("   The legs hold it now: the cord, the stop and the gamepad may lie on the floor beside it while you type")
            rig.yes(f"Did it go {say.split(',')[0]}, by the length of its foot at least?", sheet, "Push the stick further over. If it steps on its spot all the same: " + BUILDER)
        soles_since(rig, sheet, drive, say, soles)
        rig.progress.add_part(rig.stage, "walk " + say)
    sheet.note("moving between carry postures while walking", None, "none is cleared (decision 3): nothing to test")


# (call) all four. In the 60 walks of the simulation: at most 1.3 s, on the slowest command to its right, before its first step; at least 1.2
# times a second; at least 0.20 rad/s; and at least 28 deg a second. A stride takes 0.54 s
STOOD_S, LIFTS_S, GYRO_RAD_S, TURNED_DEG_S = 2.0, 0.75, 0.05, 12.0
A_STEP_OR_TWO = {"say": "forward", "axis": "x", "sign": 1, "seconds": 2}


CLEAR_AGAIN = "\n>>> Now the arm reaches. Stay clear of it, the tether slack in your hand.\n    Then press Enter."


def seen_to_stand(rig, sheet, drive, again=False, seconds=5.0):
    """The program knows that the robot stands still by half a second of readings. While a recording is saved the loop rests, for a second and
    more on the Pi, and Enter can come at once: the line typed then was refused, and the stage blamed the hips."""
    for look in range(2):
        if look or again:                                # the hands were at the robot since the first word of it
            drive.ask(CLEAR_AGAIN)
        for _ in range(round(seconds * config.LOOP_HZ)):
            drive.cycle()
            if drive.controller.still.standing or drive.halted:
                return
        if look == 0:
            soles = stand_anew(rig, drive, "The robot does not stand still. Set it down half a step on, on clear floor, nothing under either foot, and let go of it.")
            if not math.isfinite(soles[0]) and not drive.controller.still.standing:      # nor then: no leg's zero is to blame, and no foot switch
                break
            soles_since(rig, sheet, drive, "before the reach", soles)
    raise Stop("the robot does not stand still, so the arm may not set off", "Let it stand by itself on clear floor, the tether slack, and touch nothing until the arm is back")


def after_walk(rig, sheet):
    """Walk to Arm on the floor where the robot stopped, a slow reach without load, and back to Walk."""
    drive = walk_mode(rig, sheet)
    if drive.controller.raw is None:                     # a new run of the command: the legs held since the hub read their own goals, whatever has slipped
        soles_since(rig, sheet, drive, "before the reach", stand_anew(rig, drive, "The soles are read once more before the arm reaches."))
    drive.ask("\n>>> Now the arm reaches to three places and comes back, with the robot standing here. Stay clear of it, the tether slack in your hand.\n    Then press Enter.")
    for tries in range(3):
        try:
            seen_to_stand(rig, sheet, drive, again=tries > 0)
            drive.type("arm", drive.resting, "Arm from Walk", 15.0, do=FEET_AWAY)
            break
        except Stop as why:
            if why.do == FEET_AWAY and tries == 1:       # nor did the policy bring them to their places as it stood: a few steps may
                stopped, soles, rows, trembles = one_walk(rig, sheet, drive, A_STEP_OR_TWO, 0, 1)
                save_rows(rig, drive, "a_step_or_two.jsonl")
                stood_still(sheet, rig.gate or gate(rig), "a step or two", stopped, trembles)
                judge_walk(rig, sheet, rows, "a step or two")
                soles_since(rig, sheet, drive, "before the reach", soles)
                continue
            if why.do == FEET_AWAY and tries == 0:       # a foot on the cord stands elsewhere too
                soles_since(rig, sheet, drive, "before the reach", stand_anew(rig, drive, "The feet stand elsewhere than the held legs would have them. "
                            "Take the robot by its sides, high up and close behind the arm, thumbs over the roof's edge, and set it down half a step on, on clear floor, nothing under either foot."))
                continue
            if why.do == FEET_AWAY:
                rig.progress.withdraw(3, steps_too=True)
            stands_elsewhere = why.do == FEET_AWAY or "does not stand still" in why.what       # anything else, a warm knee say, costs no second walk
            raise Stop(why.what, why.do, redo=why.redo or ("stand" if stands_elsewhere else None)) from None
    drive.settle("the hub")
    jaw_closed(drive)
    chosen, rig_targets = getattr(rig, "targets", None), None
    if chosen is None:
        rig_targets = drive.machine.targets[:3]
        rig.targets = rig_targets
    try:
        play(rig, sheet, drive, "walking", floor=True)
    finally:
        if rig_targets is not None:
            rig.targets = None
    jaw_open(drive, 0.85)
    drive.type("walk", lambda: drive.machine.mode == "walk", "Walk again", 10.0)
    sheet.check("Walk again, paused", drive.machine.paused is True)
    soles_since(rig, sheet, drive, "after the reach", stand_anew(rig, drive, "The last look at the soles, for stage 6 reaches on them too."))


# ------------------------------------------------------------------ stage 6
def pickups(rig, sheet):
    """The cube lifted from its square on the template, again and again, each time with the sag's correction."""
    drive = onto_floor(rig, sheet)
    unpark(drive)
    times, motion = getattr(rig, "pickups", PICKUPS), drive.machine.library["hub_to_pickup"]
    hub, rests = motion.postures[-1], len(settling.rests(motion))
    for n in range(1, times + 1):
        drive.back()
        rig.ask(f"Pickup {n} of {times}: set the 20 mm cube into its square on the template. Hands clear.")
        level_floor(sheet, drive, f"before pickup {n}")
        corrected = []
        rig.leave = "Take the cube out of the jaw, if it holds it."        # whatever stops from here on says so
        if drive.controller.link.lost:           # the gamepad has gone to sleep while the cube was set
            drive.linked()
            rig.ask("Hands clear of the arm and the cube, and nothing at the robot moved: on Enter the arm goes to the cube.")
        drive.stands(floor=True)
        drive.rows.clear()
        drive.lines.append("go pickup")
        for _ in range(round(PICKUP_S * config.LOOP_HZ)):
            drive.cycle()
            corrected += [t for t in drive.heard if t.startswith("pickup corrected")]
            why = next((t for t in drive.heard if re.search("no checked|waiting|no stored|battery low|^link lost", t)), None)
            if why is not None:
                raise Stop(f"the pickup did not start: {why}", what_to_do(why, "See that the jaw is empty and closed at the start"))
            if drive.resting() and np.allclose(drive.machine.hold[10:], hub[10:], atol=1e-4):     # at the hub it rests too
                break
        else:
            raise Stop("the pickup did not end", BUILDER)
        sheet.check(f"pickup {n}: corrected at the cube", len(corrected) == rests > 0,
                    f"{len(corrected)} of {rests} times: {'; '.join(corrected) or 'it went to the cube by the stored angles alone'}")
        jaw = math.degrees(drive.controller.hwi.jaw())
        sheet.reading(f"pickup {n}: the jaw stands open on the cube", jaw, "deg", low=CUBE_JAW_DEG[0], high=CUBE_JAW_DEG[1], do=ON_THE_CUBE)
        legs_reading(sheet, drive, f"pickup {n}: the legs off their posture")
        keep_loads(rig, "pickup, on the cube", drive.rows)
        drive.back()
        jaw = math.degrees(drive.controller.hwi.jaw())
        sheet.reading(f"pickup {n}: still held at the hub, the jaw open", jaw, "deg", low=CUBE_JAW_DEG[0], high=CUBE_JAW_DEG[1], do=ON_THE_CUBE)
        rows = list(drive.rows)
        save_rows(rig, drive, f"pickup_{n}.jsonl")
        asked_twice(sheet, rows, f"pickup {n}")
        floor_check(sheet, rows, True, None, f"pickup {n}", drive.controller.arm, board=kept_board(rig), heavy=too_heavy(rig))
        rig.yes("Is the cube in the gripper?", sheet, ON_THE_CUBE)
        rig.yes("Did the arm touch only the cube on its way? y: only the cube. n: something else too.", sheet, "If it touched a cable, the tether or something that lay there, move that out of its way. If it touched the robot itself, the board or the floor, pick up nothing more: keep the record, start a session on this repository and say what it touched")
        rig.ask("Take hold of the cube. The jaw opens on Enter.")
        jaw_open(drive, 0.5)
        rig.ask("Take the cube away and your hand out of the jaw: the jaw closes on Enter.")
        rig.leave = None
        jaw_closed(drive)


# ------------------------------------------------------------------ the lists
START = (Step("stop", "The stop", the_stop, every=True),)

STAGES = {
    3: START + (
        Step("legs", "The legs' own settings, read and filed", leg_registers),
        Step("zeros", "The legs' zeros", leg_zeros),
        Step("soles", "The foot switches and the trunk on the stand", soles_and_level),
        Step("bus", "The bus with all seventeen", bus),
        Step("hold", "The legs hold themselves", hold_up, every=True),
        Step("study", "The stored postures, the study's stance", postures),
        Step("voltage", "The heaviest posture with 100 g: the arm's lead and the battery watch", voltage),
        Step("refusals", "The guard near the body", refusals),
        Step("walking", "The stored postures, the walking stance", walking_postures),
        Step("modes", "Walk, Arm and Park", modes),
        Step("delays", "The servos' delay", delays),
        Step("off", "Parked and switched off with the gamepad", gamepad_off, every=True)),
    4: START + (
        Step("template", "The floor template and the tether", template),
        Step("down", "Standing on the template", set_down, every=True),
        Step("study", "Reaching from the study's stance", reach_study),
        Step("walking", "Reaching from the walking stance", reach_walking),
        Step("feet", "Feet off their place are refused", feet_moved),
        Step("off", "Parked, back on the stand and off", park_low, every=True)),
    5: (Step("cleared", "The policy cleared for this robot", cleared, every=True),
        Step("again", "The neck mount after an earlier run's walks", mount_again, every=True)) + START + (
        Step("stand", "A stand by the policy, held", supported_stand),
        Step("walks", "Slow walks on the tether, each with its stop", walks),
        Step("after", "From Walk to Arm and back, on the floor", after_walk),
        Step("off", "Parked, back on the stand and off", park_low, every=True),
        Step("mount", "The neck mount after its first walks", mount_look, every=True)),
    6: START + (
        Step("down", "Standing on the template", set_down, every=True),
        Step("pickups", "The pickup, five times", pickups),
        Step("off", "Parked, back on the stand and off", park_low, every=True)),
}
