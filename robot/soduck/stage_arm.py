"""Stage 2: the arm on the robot, on its stand, from its own 7.5 V supply (BRINGUP.md).

The Duck is switched off and its legs stand on the stand's blocks. The arm's servos hang on the follower's own board, whose USB
goes to the owner's PC, where this stage runs (handover.py takes what it found to the Pi). After the seven zeros, which a hand sets on their marks, the arm moves by itself, and the readings are the program's.
"""

import json
import math
import os
import time
from types import SimpleNamespace

import numpy as np

from . import armprep, config, servotools
from . import library as stored_motions
from . import feetech as ft
from .arm import load_arm
from .drive import Drive, what_to_do
from .modes import StoredSet
from .motions import Motion
from .settle import KT, R_OHM, Settle, gravity, stiffness
from .stage import AT_STOP, BUILDER, Step, Stop

LOAD_TARGETS = ("20", "85", "77")       # the lowest, middle and highest shoulder load of the fixture's postures (BRINGUP.md)
NUDGE_DEG = 6.0                         # past the posture and back, so that it is reached from below and from above. With 3 a gear that sticks a half more than it slides did not come loose on the way back
SWEEP_DEG_S = 15.0
STEP_RISE_S, STEP_OVERSHOOT_PCT = 0.6, 25.0      # (call) a joint that is slower, or swings further, has the wrong gains or load
SUPPLY_V = (7.0, 8.0)                   # the 7.5 V supply within its 5 %, and the servos' own reading
ON_TARGET_DEG = 1.0                     # (call) with the sag corrected, the arm's own reading against its target
LOAD_SLACK = 0.02                       # duty: the load register's steps, and what the first moment of a small load hides
LOAD_SHARE = 0.35                       # (call) motors, magnets and masses differ, and gears take more of a load they lift than they give back
FRICTION_SHARE = 0.6                    # (call) of the model's friction, upwards alone: gears that stick and break loose do not rest as far off one way as the other. Another motor reads 1.8 times the load at least, and what the arm rests on makes it read less
CARRIES_GEARS = 1.7                     # (call) times the model's friction: what holds a load by itself, at most, while the motor still carries of it
LOOSE_GEARS, STIFF_GEARS = 0.3, 2.0      # (call) times the model's friction: well-worn gears; and a new servo's grease, not a joint that binds
FRICTION = (0.0533560548, 0.4308818992, 0.0109990306)     # N m, and per N m, and per N m squared: tools/saturation.py
HOLD_S, HOLD_RISE_C = 60.0, 15.0
TOOTH = "Support the arm, press the stop, and index that horn again (hollow/BUILD.md)"


def friction_nm(torque):
    """The gears' friction at rest (robot/tools/saturation.py's friction(), from Rhoban's BAM m6)."""
    t = abs(torque)
    return FRICTION[0] + FRICTION[1] * t + FRICTION[2] * t * t


def held_deg(torque, volts=7.4):
    """How far the gears' friction can hold a plain servo from where its load alone would leave it, with stiff new gears."""
    return np.degrees(1.5 * friction_nm(np.abs(torque)) / stiffness(volts))


def duty_per_nm(volts):
    """The share of full duty that gives one N m at rest."""
    return R_OHM / (KT * volts)


def carried(torque, volts):
    """(lowest, highest) share of full duty that carries `torque` (N m), the gears' friction taken out."""
    duty = abs(torque) * duty_per_nm(volts)
    return max(0.0, (1 - LOAD_SHARE) * duty - LOAD_SLACK), (1 + LOAD_SHARE) * duty + LOAD_SLACK + FRICTION_SHARE * friction_nm(torque) * duty_per_nm(volts)


# ------------------------------------------------------------------ what the arm may do here
def checked(arm, path, legs):
    """Whether the guard passes a path of arm postures with the jaw closed."""
    arm.set_stance(legs)
    before = path[0]
    for q in path:
        if not arm.check(q, 0.0, *arm.fk(q), dq=np.r_[q - before, 0.0])[0]:
            return False
        before = q
    return True


def line(a, b, step_deg=1.0):
    n = max(2, math.ceil(np.degrees(np.abs(np.asarray(b) - a).max()) / step_deg) + 1)
    return np.linspace(a, b, n)


def closed_motion(path, legs, name, speed=None):
    kwargs = {} if speed is None else {"speed": speed}
    return Motion(np.column_stack([np.tile(legs, (len(path), 1)), path]), name=name, through=True, jaw=(0.0, 0.0),
                  start_jaw=(0.0, 0.0), end_jaw=(0.0, 0.0), **kwargs)


def sweep_ends(arm, hub, legs, joint):
    """How far one joint may turn from the hub each way, in whole degrees, before the guard or its range ends it."""
    arm.set_stance(legs)
    k, (low, high) = config.ARM.index(joint), config.arm_limits_rad()[joint]
    ends = []
    for way in (-1, 1):
        q = hub.copy()
        while True:
            ahead = q.copy()
            ahead[k] += way * math.radians(1.0)
            if not low <= ahead[k] <= high or not arm.check(ahead, 0.0, *arm.fk(ahead))[0]:
                break
            q = ahead
        ends.append(q)
    return ends


def bench_set(arm, stored, targets=None, sweeps=config.ARM):
    """The fixture's stored motions (bench.arm_paths), with this stage's own beside them: each joint's sweep, and the three
    load postures reached from below and from above. Every added path passes the same guard first."""
    from .bench import arm_paths
    fixed = arm_paths(stored, arm)
    legs, hub = fixed.hub[:10], fixed.hub[10:]
    library = {k: m for k, m in fixed.library.items() if targets is None or k.removeprefix("hub_to_") in targets}
    for joint in sweeps:
        for end, q in zip(("low", "high"), sweep_ends(arm, hub, legs, joint)):
            library[f"hub_to_sweep_{joint}_{end}"] = closed_motion(line(hub, q), legs, f"sweep {joint} {end}", math.radians(SWEEP_DEG_S))
    for target in LOAD_TARGETS:
        motion = fixed.library[f"hub_to_{target}"]
        path = motion.postures[:, 10:]
        for name, way in (("below", 1), ("above", -1)):
            past = path[-1].copy()
            past[config.ARM.index("shoulder_pitch")] += way * math.radians(NUDGE_DEG)
            whole = np.vstack([path, line(path[-1], past)[1:], line(past, path[-1])[1:]])
            if not checked(arm, whole, legs):
                raise Stop(f"posture {target} cannot be reached from {name} in the model")
            library[f"hub_to_load_{target}_{name}"] = closed_motion(whole, legs, f"load {target} from {name}")
    return StoredSet(library, fixed.hub, fixed.park, (0.0, 0.0))


# ------------------------------------------------------------------ the drive
def calibration(rig):
    from .hwi import validate_calibration
    data = armprep.load_config(rig.config)
    try:
        validate_calibration(data, bench=True)
    except ValueError as exc:
        raise Stop(f"the arm's zeros in {rig.config.name}: {exc}", "Index that joint's horn again (hollow/BUILD.md), if one is named. Then take stage 2 again, which sets the zeros anew", redo="offsets") from None
    return data


def controller(rig, drive, stored, saved, arm, hub_name="study"):
    """The stage 2 controller of `python -m soduck run --bench-study-fixture`, with `drive` as its terminal."""
    from .arm import ON_STAND, FreeControl
    from .bench import ArmOnly
    from .cli import saturation_data
    from .controller import Controller
    hwi = ArmOnly(rig.bus(), SimpleNamespace(json_config=saved), stored.hub[:10])
    hwi.record_electrical = True
    hwi.saturation = None                                # measured here: under the figures of an earlier stage 2 a new part could stop before it is
    settle = Settle.predicted(arm, saturation_data())
    made = Controller(hwi, {hub_name: stored}, {}, arm=arm, free=FreeControl(arm, margins=ON_STAND), terminal=drive, say=drive.say, settle=settle,
                      clock=rig.clock, feet_tolerance={hub_name: (2.0, 1.0)})
    failed = [text for _, ok, text in made.start_checks() if not ok]
    if failed:
        raise Stop("; ".join(failed), "Check the arm's supply and plugs")
    return made


def arm_drive(rig):
    """The arm under the program at the study hub, brought there on the way that the guard passed."""
    if rig.held is not None:
        return rig.held
    saved = calibration(rig)
    arm = load_arm()
    study = stored_motions.load()[0]["study"]
    legs, hub = study.hub[:10], study.hub[10:]
    probe = SimpleNamespace(json_config=saved)
    from .bench import ArmOnly
    hwi = ArmOnly(rig.bus(), probe, legs)
    ids = list(config.ARM_IDS.values())
    upright = ("\n>>> Stand the arm upright by hand: upper arm and forearm straight up, the gripper level over the tail, the jaw closed. "
               "Press Enter with the other hand, and keep holding until this says to let go. The jaw opens by 16 mm at once.")
    for tries in range(4):
        limp = not all(rig.bus().read_register(i, "Torque_Enable") for i in ids)
        if limp:
            rig.hands.ask(upright)
        hwi.read()
        here, jaw = hwi.posture16(), hwi.jaw()
        if here is None:
            raise Stop(f"servos not answering: {hwi.missing}", "Check their plugs with the power off")
        way = line(here[10:], hub)
        low, high = np.array([config.arm_limits_rad()[n] for n in config.ARM]).T
        if math.radians(config.JAW_SHUT_DEG - 3) <= jaw <= math.radians(config.JAW_CLOSED_DEG) and (here[10:] >= low).all() and (here[10:] <= high).all() and checked(arm, way, legs):
            break
        if not limp:                                     # it holds itself where no checked way begins
            rig.live = True                              # to one who leaves here it is said what drops
            rig.hands.ask("\n>>> Hold the arm with one hand: it goes limp at the stop. Press the stop, then release the stop, its yellow lever in.\n    Keep holding the arm, and press Enter.")
            rig.live = False
    else:
        raise Stop("no checked way from where the arm stands to its start", "Stand the arm upright, the jaw closed")
    first = Drive(rig)
    start = StoredSet({"hub_to_start": closed_motion(way, legs, "the way to the start")}, np.r_[legs, here[10:]], study.park, (0.0, 0.0))
    first.controller = controller(rig, first, start, saved, arm)
    rig.held = first
    rig.live = True                                      # until the second start below has succeeded: whatever stops in between is told what to hold
    first.type("start", lambda: first.resting() and first.powered, "the start")
    first.run(0.5)
    rig.ask("Let go: the arm holds itself. Hands clear of it: on Enter it goes to its start by itself, and stops there. "
            "One hand stays at the stop.")
    first.go("start")
    drive = Drive(rig)
    drive.controller = controller(rig, drive, bench_set(arm, study, getattr(rig, "targets", None), getattr(rig, "sweeps", config.ARM)), saved, arm)
    rig.held = drive
    drive.type("start", lambda: drive.resting() and drive.powered, "the start at the hub")
    rig.live = False
    drive.settle("the hub")
    return drive


def save_rows(rig, drive, name):
    """This motion's rows to a file of their own, and out of memory."""
    rig.folder.mkdir(parents=True, exist_ok=True)
    path, new = rig.folder / f"{name}.gz", rig.folder / f"new_{name}.gz"
    drive.controller.recorder.save(new)                  # and under its own name once it is whole: the Duck can be switched off meanwhile
    os.replace(new, path)
    drive.rows.clear()
    return path


def keep_loads(rig, name, rows):
    """What the arm's joints did in the last half second before this, at rest at a target, for a later day: a printed part that gives shows as a change in the same posture
    and not in one reading, and the recordings are too large to be handed in. {motion: [the last three times, the newest first: {
    "at": when, joint: [load, its spread, the angle behind its goal in deg]}]}."""
    last = [r for r in list(rows)[-config.LOOP_HZ // 2:] if r.get("load") and r.get("present") is not None and r.get("arm") is not None]
    if not last:
        return
    path = rig.folder / "loads.json"
    try:
        kept = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):                        # none yet, or cut off with the power: it is a help and no more
        kept = {}
    row = {"at": time.strftime("%Y-%m-%d %H:%M")}
    for n, joint in enumerate(config.ARM):
        loads = [r["load"][config.ARM_IDS[joint]] for r in last if config.ARM_IDS[joint] in r["load"]]
        behind = np.mean([r["arm"][n] - r["present"][10 + n] for r in last])
        row[joint] = [round(float(np.mean(loads)), 1), float(np.ptp(loads)), round(math.degrees(float(behind)), 2)] if loads else None
    kept[name] = [row, *kept.get(name, [])][:3]
    new = rig.folder / "new_loads.json"
    new.write_text(json.dumps(kept).replace("}, ", "},\n"), encoding="utf-8")
    os.replace(new, path)


def drop_rows(rig, pattern):
    """An earlier run's recordings: what is judged on all of a kind is judged on this run's alone."""
    for old in rig.folder.glob(pattern):
        old.unlink(missing_ok=True)


FELT_DEG = 0.5                           # (call) twice what the two joints read with no hand at the arm


def heard(rig, ids):
    try:
        return armprep.heard(rig.bus(), ids)
    except Stop:
        return []
    finally:
        rig.close_bus()                                  # opened anew once the supply is on


# ------------------------------------------------------------------ the steps
def set_up(rig, sheet):
    not_yet = config.ARM_IDS.values()                    # the stop is pressed: who answers now has its supply past it. A board that is not there without its supply is silence too
    if heard(rig, not_yet):
        rig.ask("The arm's servos have power already. " + AT_STOP[2].replace("press the stop.", "press the stop and leave it pressed."))
        rig.wait(1.0)
        if still := heard(rig, not_yet):
            raise Stop(*armprep.NOT_IN_LINE.format(", ".join(map(str, still))).split(". ", 1))
    rig.ask("Release the stop (its yellow lever in): the arm's supply comes on. Hands off the arm.")     # the cables: robot/stage.sh
    bus = rig.bus()
    arm = [i for i in config.ARM_IDS.values() if bus.ping(i)]
    sheet.check("the seven arm servos answer", arm == list(config.ARM_IDS.values()), f"silent: {[i for i in config.ARM_IDS.values() if i not in arm] or 'none'}",
                "Check the plugs along the arm with the power off")
    legs = [i for i in config.LEG_IDS.values() if bus.ping(i)]
    sheet.check("no leg servo answers on this board", not legs, legs or "none", "Only the arm's chain belongs on the follower's board")
    volts = [bus.read_register(i, "Present_Voltage") / 10 for i in arm]             # a regulated supply: it also tests these seven readings
    sheet.reading("the arm's supply at its servos", float(np.median(volts)), "V", *SUPPLY_V, digits=1,
                  do="Press the stop at once. The 7.5 V supply of WIRING.md belongs here")


def settings(rig, sheet):
    bus, limits, wrong, joints = rig.bus(), armprep.torque_limits(), [], []
    ranges = ("Min_Position_Limit", "Max_Position_Limit",        # written later in this stage
              "Maximum_Acceleration")                            # and at every start (hwi.no_ramps): it may not outlast the power
    for joint, i in config.ARM_IDS.items():
        now = armprep.dump(bus, i)
        armprep.file_registers(rig.folder, i, now, "settings")
        _, want = armprep.plan(joint, limits)
        off = [f"{joint} {n} {now.get(n)} (not {v})" for n, v in want.items() if n not in ranges and now.get(n) != v]
        wrong, joints = wrong + off, joints + [joint] * bool(off)
    sheet.check("every servo holds the settings table", not wrong, "; ".join(wrong) or "7 of 7",
                "Take that servo out and prepare it by itself (MAINTENANCE.md, Changing a servo): " + ", then ".join(f"bash robot/stage.sh prepare {j}" for j in joints))


def zeros(rig, sheet):
    rig.live = True
    signs, offsets = armprep.offsets(rig.bus(), rig.config, rig.hands, None, rig.say, rig.wait)
    for joint in config.ARM_IDS:
        sheet.note(joint, {"sign": signs[joint], "offset_rad": offsets[joint]}, f"{math.degrees(offsets[joint]):+.2f} deg, direction {signs[joint]:+d}")


def own_limits(rig, sheet):
    calibration(rig)
    rig.live = True
    ok = armprep.limits(rig.bus(), rig.config, rig.folder, rig.hands, rig.say, rig.wait)
    sheet.check("each servo's own angle limits read back as written", ok, do="Run the same command once more", redo="offsets")


def loose(rig, sheet):
    """A y alone says little late in the evening. Rocked with a finger's force at its tip the arm gives by 1 to 3 degrees, and untouched by a quarter."""
    drive, told = arm_drive(rig), ""
    for more in ("Its joints felt no hand. Move the tip further: a whole centimetre up and as much down, then to each side. ", "Once more, a little further, both ways. ", None):
        since = drive.rows[-1]["t"] if drive.rows else -math.inf
        tight(rig, sheet, told)
        moved = [np.ptp([r["present"][10 + config.ARM.index(j)] for r in drive.rows if r["t"] > since and r.get("present") is not None] or [0.0]) for j in ("shoulder_pitch", "shoulder_yaw")]
        if min(moved) >= math.radians(FELT_DEG):
            return
        told = more
    sheet.check("a hand was felt as the arm was rocked", False, "two joints read no movement, three times", "Support the arm, press the stop. The next time, at that question, take the gripper's tip and move it a whole centimetre up and as much down, "
                "then to each side, about one swing a second: a loose horn shows only so")


def tight(rig, sheet, told):
    rig.yes(f"The arm holds itself now. {told}Take the gripper's tip and rock it gently, a centimetre up, down and to each side. Did every link stay tight on its horn? y: all tight, no click, nothing slid. n: a click, or something slid. "
            "Take your hand away before you answer: after y the arm moves by itself, for some 20 minutes.", sheet, "Support the arm, press the stop, and tighten that horn's screws. Its zero is then set anew", redo="offsets")


# Its horn may have moved for the repair, and the servo does not know it: so the zeros come again.
BINDS = ("With the arm held and the stop pressed, move that joint by hand: it binds where a cable is pinched at its horn, or where its screws are too tight. "
         "The zeros are set anew after that, in case the horn moved. If it moves freely: " + BUILDER[0].lower() + BUILDER[1:])


def step_tests(rig, sheet):
    drive = arm_drive(rig)
    saved, bus = calibration(rig), rig.bus()
    arm, hub = drive.controller.arm, drive.machine.hub[10:]
    load = np.abs(gravity(arm, hub))                     # what the plain servo rests short by: the load, and the friction it stops against
    volts = drive.controller.settle.volts
    short = np.degrees(1.1 * load / stiffness(volts)) + held_deg(load, volts)
    for joint, i in config.ARM_IDS.items():
        drive.settle("the hub")
        try:
            result = servotools.step_test(bus, i, None, 1.0, rig.clock, rig.wait, 0.005, calibration=saved)
        except RuntimeError as exc:              # it does not answer, or the supply is low
            raise Stop(str(exc), what_to_do(str(exc), BUILDER)) from None
        servotools.file_record(rig.folder, i, result)
        if not bus.read_register(i, "Torque_Enable"):
            what = f"servo {i} ({joint}): torque off by itself"
            raise Stop(what, what_to_do("no torque in servo"))
        rise, over, rest = shape(result)
        allowed = 1.0 + (short[config.ARM.index(joint)] if joint in config.ARM else 0.0)
        sheet.reading(f"{joint}: time to rise", rise, "s", high=STEP_RISE_S, do=BINDS, redo="offsets")
        sheet.reading(f"{joint}: overshoot", over, "%", high=STEP_OVERSHOOT_PCT, digits=0, do=BINDS, redo="offsets")
        sheet.reading(f"{joint}: rests off its goal by", rest, "deg", high=allowed, do=BINDS, redo="offsets")
        drive.controller.settle.reset()
        drive.controller.hwi.hold_present()
        drive.run(0.3)


def shape(result):
    """(rise s, overshoot %, error at rest deg) of the step out, against where the joint came to rest."""
    out = [s for s in result["samples"] if s["goal"] == result["goal"]]
    steps, times = np.array([s["position"] for s in out], float), np.array([s["t"] for s in out], float)
    start, goal = result["start"], result["goal"]
    if len(steps) < 10 or goal == start:
        return float("nan"), float("nan"), float("nan")
    rest = float(np.median(steps[-max(5, len(steps) // 5):]))
    moved = (steps - start) / (rest - start) if abs(rest - start) > 5 else np.zeros(len(steps))
    if not (moved >= 0.9).any():
        return float("nan"), float("nan"), float("nan")
    rise = times[np.argmax(moved >= 0.9)] - times[np.argmax(moved >= 0.1)]
    return float(rise), float(max(0.0, 100 * (moved.max() - 1))), abs(rest - goal) * 360 / ft.STEPS_PER_TURN


def loads(rig, sheet):
    """The motor model against the shoulder pitch's load, in three postures, each reached from below and from above.

    At rest the gears' friction holds a part of the load, one way after a lift and the other way after a descent. So the middle of
    the two readings is the load, and half of what is between them the friction. A load outside its band is another motor, another
    supply, or an arm heavier than the model's: the torque limits and the sag's correction rest on that model."""
    drive = arm_drive(rig)
    joint = config.ARM_IDS["shoulder_pitch"]
    do = "See that nothing touches the arm and that the supply is the 7.5 V one"
    turns, gears = {}, []
    for target in LOAD_TARGETS:
        seen = []
        for side in ("below", "above"):
            drive.back()
            drive.go(f"load_{target}_{side}")
            rows = drive.run(0.5)
            seen.append(float(np.median([r["load"][joint] for r in rows])) / 10)
            volts = float(np.median([r["voltage"] for r in rows]))
            torque = float(gravity(drive.controller.arm, drive.controller.arm_targets)[config.ARM.index("shoulder_pitch")])
            save_rows(rig, drive, f"load_{target}_{side}.jsonl")
        middle, apart = sum(seen) / 2, abs(seen[0] - seen[1]) / 2
        low, high = carried(torque, volts)
        sheet.reading(f"posture {target}, {abs(torque):.3f} N m: shoulder's load", abs(middle), "%", round(100 * low, 1), round(100 * high, 1), digits=1, do=do)
        if low > 0:
            gears.append(apart / (100 * friction_nm(torque) * duty_per_nm(volts)))
        sheet.reading(f"posture {target}: the friction in it", apart, "%", high=round(100 * (STIFF_GEARS * friction_nm(torque) * duty_per_nm(volts) + LOAD_SLACK), 1), digits=1, do=BINDS, redo="offsets")
        least = abs(torque) - CARRIES_GEARS * friction_nm(torque)
        if least > 0:                                    # so heavy that friction alone cannot hold it
            sheet.reading(f"posture {target}: the motor carries of it, either way, at least", abs(middle) - apart, "%", low=round(100 * (least * duty_per_nm(volts) - LOAD_SLACK), 1), digits=1, do=do)
        if low > 0:
            turns[target] = middle * torque > 0
    # no friction in any of them is a joint that did not move between the two, or something under it both times. One alone may show none: gears that stick
    # and break loose can come to rest on the same side from both ways
    sheet.reading("the joint's friction, where it shows the most", max(gears, default=math.nan), "times the model's", low=LOOSE_GEARS, do=do, redo="offsets")
    # which way a servo counts its load is not known here. But the model says in which postures the load turns the other way
    sheet.check("the load pulls the way it should in each", len(set(turns.values())) == 1, ", ".join(turns) if len(set(turns.values())) == 1 else "not in all", do)
    drive.back()


def sweeps(rig, sheet):
    drive = arm_drive(rig)
    drop_rows(rig, "sweep_*.jsonl.gz")
    for name in [t for t in drive.machine.targets if t.startswith("sweep_")]:
        drive.go(name)
        sheet.reading(f"{name[6:].replace('_', ' ')}: off its target", drive.error_deg(), "deg", high=ON_TARGET_DEG, do="See that nothing touches the arm")
        drive.back()
        save_rows(rig, drive, f"{name}.jsonl")


def postures(rig, sheet):
    drive = arm_drive(rig)
    names = [t for t in drive.machine.targets if not t.startswith(("sweep_", "load_"))]
    drop_rows(rig, "posture_*.jsonl.gz")
    for name in names:
        drive.go(name)
        sheet.reading(f"posture {name}: off its target", drive.error_deg(), "deg", high=ON_TARGET_DEG, do="See that nothing touches the arm")
        keep_loads(rig, f"posture_{name}", drive.rows)
        drive.back()
        save_rows(rig, drive, f"posture_{name}.jsonl")
    sheet.check("every stored posture of this stage was reached", len(names) > 0, f"{len(names)}")


def holding(rig, sheet):
    drive = arm_drive(rig)
    drive.go(f"load_{LOAD_TARGETS[-1]}_below")
    before = max(drive.cycle()["temperature"].values())
    rows = drive.run(getattr(rig, "hold_s", HOLD_S))
    warmest = max(rows[-1]["temperature"].values())
    sheet.reading("the warmest servo after a minute's hold", float(warmest), "C", high=min(drive.controller.temperature.limits.values()) - 10, digits=0,
                  do="Let it cool, then run it again. If it repeats, keep the record")
    sheet.reading("its rise", float(warmest - before), "C", high=HOLD_RISE_C, digits=0)
    drive.back()
    drive.rows.clear()


def stop_figures(rig, sheet):
    from .cli import saturation_data
    files = sorted(rig.folder.glob("sweep_*.jsonl.gz")) + sorted(rig.folder.glob("posture_*.jsonl.gz"))
    limits = {j: v["torque_limit"] for j, v in armprep.torque_limits()["joints"].items()}
    try:
        out, lines = armprep.figures(files, saturation_data(), limits, armprep.payload_sag(load_arm(), stored_motions.load()[0]))
    except armprep.Refused as exc:                       # the same recordings would say the same again
        raise Stop(str(exc), "Nothing by hand: the next start makes the sweeps and the postures again. If it repeats: " + BUILDER[0].lower() + BUILDER[1:], redo="sweeps") from None
    for text in lines:
        rig.say(text)
    armprep.merge_config(rig.config, saturation=out)
    sheet.note("the saturation stop's figures", out, f"stored in {rig.config.name}")


SLOW_MS = 15.0


def timing(rig, sheet):
    a, b = bus_cost(rig, list(config.ARM_IDS.values()))
    seventeen = a + 17 * b
    sheet.note("one read of the seven", {"fixed_ms": a, "per_servo_ms": b}, f"{a:.2f} ms and {b:.3f} ms a servo")
    rig.file("bus_arm.json", {"fixed_ms": a, "per_servo_ms": b, "seventeen_ms": seventeen})
    # No limit here: the servos' return delay was read among their settings, so what is slow is this PC's USB, and stage 3 times the Duck's own.
    sheet.note("the same for seventeen, worked out", seventeen, f"{seventeen:.1f} ms" + (": slow, and that is this PC's USB. Stage 3 times the Duck's own" if seventeen > SLOW_MS else ""))


def bus_cost(rig, ids, repeats=50):
    """(fixed, per servo) time in ms of the loop's own read, from reads of 1 to all of `ids`. A servo that misses twice running is a stop."""
    bus, points = rig.bus(), []
    for k in range(1, len(ids) + 1):
        took = []
        for _ in range(repeats):
            t0 = time.perf_counter()
            _, missing, _ = bus.read_twice(ids[:k], electrical=True)         # a slow USB answers late, and is told as slow
            took.append(1e3 * (time.perf_counter() - t0))       # the median does not see the one that was asked for twice
            if missing:
                raise Stop(f"missed answers from {missing}", "Check those servos' plugs with the power off")
        points.append((k, float(np.median(took))))
    b, a = np.polyfit(*np.array(points).T, 1)
    return float(a), float(b)


# From the study hub: name, the ways one after the other (seconds; the last one goes on until the guard refuses), and what has to end it.
# Three of them are there for a guard that no longer sees the arm, or the body. No single way from there ends at the body.
JOGS = (("forward", (((1, 0, 0), None),), None), ("back", (((-1, 0, 0), None),), None), ("left", (((0, 1, 0), None),), None),
        ("right", (((0, -1, 0), None),), "arm against itself"), ("up", (((0, 0, 1), None),), "arm against itself"),
        ("down", (((0, 0, -1), None),), None), ("down in front", (((1, 0, -1), 3.0), ((0, 0, -1), None)), "body or legs"))


def jog_until_refused(drive, ways, speed_mm_s=50, timeout_s=40.0, tries=3):
    """Free control along `ways` until the guard refuses. Returns its reason; back at the hub afterwards. A gamepad that falls asleep on the
    way is woken and the ways are taken again: the guard is not to blame."""
    reason = None
    for direction, seconds in ways:
        x, y, z = (speed_mm_s * v for v in direction)
        cycles = round((seconds or timeout_s) * config.LOOP_HZ)
        drive.lines.append(f"move {x:g} {y:g} {z:g} {cycles}")
        for _ in range(cycles + (5 if seconds is None else round(0.5 * config.LOOP_HZ))):
            drive.cycle()
            dropped = next((t for t in drive.heard if t.startswith(("battery low", "a stick is off", "link lost"))), None)
            if dropped and dropped.startswith("link lost") and tries > 1:
                drive.linked()
                drive.controller.repeat.clear()
                drive.type("stored", lambda: drive.machine.arm_mode == "stored" and drive.resting(), "stored motions")
                return jog_until_refused(drive, ways, speed_mm_s, timeout_s, tries - 1)
            if dropped:
                raise Stop(dropped, what_to_do(dropped, "Let go of both sticks"))
            reason = next((t for t in drive.heard if t.startswith("refused: ")), None)
            if reason:
                break
        if reason:
            break
    drive.controller.repeat.clear()
    drive.run(0.5)
    drive.type("stored", lambda: drive.machine.arm_mode == "stored" and drive.resting(), "stored motions")
    drive.back()
    return reason


def jog_all_ways(drive, sheet):
    """Every one of JOGS to its refusal, with the support that the guard itself asks for: the robot is on its stand. With what free
    control keeps on the feet, the support would end most jogs before anything came near the body, and a guard that sees no body
    would pass."""
    free = drive.machine.free
    drive.type("stored", lambda: drive.machine.arm_mode == "stored" and drive.resting(), "stored motions")     # free control takes it when it starts
    kept, free.margins = free.margins, (free.arm.margin_min,) * 2
    try:
        for name, ways, ends_at in JOGS:
            reason = jog_until_refused(drive, ways)
            sheet.check(f"jogging {name} is refused before any contact", reason is not None, reason or "never refused")
            if ends_at is not None:
                sheet.check(f"jogging {name} comes to {ends_at!r} first", ends_at in reason, reason)
            drive.rows.clear()
    finally:
        free.margins = kept


def refusals(rig, sheet):
    drive = arm_drive(rig)
    if drive.machine.free is None or (armprep.load_config(rig.config).get("stage_1") or {}).get("free_control") is False:
        sheet.note("free jogging", None, "off on this Pi (stage 1): nothing to test")
        return
    jog_all_ways(drive, sheet)


def lower(rig, sheet):
    drive = arm_drive(rig)
    drive.back()
    rig.ask("The arm is done. Support it with one hand under the forearm, and press Enter with the other: it goes limp in your hand.")
    drive.controller.hwi.torque(False)
    on = [i for i in config.ARM_IDS.values() if rig.bus().read_register(i, "Torque_Enable")]
    drive.controller.powered = bool(on)                  # whatever still holds, the stop's words tell the hand what to do with it
    sheet.check("the arm's torque is off", not on, on or "none left on")
    rig.say("   lower the arm by hand onto the roof, then press the stop")


STEPS = (
    Step("set_up", "The stand, the supply and the arm's servos", set_up, every=True),
    Step("settings", "The servos' settings", settings),
    Step("offsets", "Each joint's zero and direction, set by hand", zeros),
    Step("limits", "Each servo's own angle limits", own_limits),
    Step("loose", "Nothing loose", loose),
    Step("steps", "One small step of each joint", step_tests),
    Step("loads", "The load reading against the motor model", loads),
    Step("sweeps", "A slow sweep of each joint", sweeps),
    Step("postures", "The stored postures", postures),
    Step("holding", "The heaviest posture held for a minute", holding),
    Step("figures", "The saturation stop's own figures", stop_figures),
    Step("timing", "The bus", timing),
    Step("refusals", "The guard at its limits", refusals),
    Step("lower", "The arm down and off", lower, every=True),
)
