"""The program's command line: python -m soduck <command>, from robot/ (or with robot/ on the path).

    identify [--seconds 30]
        Stage 1: print each gamepad control's index as it is used, to correct the mapping table.
    check [--port P] [--policy F] [--gait F] [--imu-calibration F] [--motions F]
        The start checks of DESIGN 7.5, one message each. Writes nothing to any servo.
    dump --port P --id N [--dir D]
        Read every register of one servo and file it as JSON. Writes nothing to the servo.
    prepare --port P [--dir D]
        The arm's preparation (BRINGUP.md), on the follower arm's own board: all seven servos, two
        plug-ins. The new seventh first, alone, then the follower's six in one chain when each answers on its own
        ID; one at a time otherwise. Each servo as setup does it, and it turns so that you see which.
    setup --port P --id N --joint J [--dir D] [--write]
        One servo of prepare by itself, for a spare, alone on the follower arm's board. Dumps the servo first, then shows what it would write. With --write: the
        new ID, offsets and limits cleared, the settings table (config.arm_settings, the torque
        limit from data/torque_limits.json), centred at 2048, every register read back.
    legs --port P [--dir D] [--write]
        The ten legs' return delay to its minimum (config.leg_settings), after every register is filed.
        Nothing else of theirs changes. Without --write it only shows what it would write.
    offsets --port P [--config F] [--joint J ...]
        Stage 2: each arm joint's zero and direction, set by hand on its mark, one joint free at a time.
    limits --port P [--config F] [--dir D] [--write]
        Stage 2: each arm servo's own angle limits, worked out from those zeros and directions.
    figures RECORDING ... [--config F] [--write]
        Stage 2: the saturation stop's figures from run --record files, stored as "saturation".
    stage N [--port P] [--config F] [--policy F] [--scripts DIR] [--seller DIR] [--again]
        Bring-up stage N, 1 to 6: says what to do by hand, takes the stage's readings, compares each with its pass
        criterion and ends in PASS or STOP. Run it from the PC with robot/stage.sh, which also keeps the record there.
    gamepad
        Another gamepad: stage 1's steps for it alone. No stage's pass is touched (robot/stage.sh gamepad).
    status --port P [--servos legs|arm|all]
        All seventeen (or a group): position, voltage, temperature, load, torque, offset, limits, gains,
        torque and temperature limits, return delay; the bus voltage; any old head ID. Writes nothing.
    on --port P [--servos legs|arm|all]
        Torque on where each servo is, at low stiffness for a second, then its own P. Nothing moves.
    off --port P [--servos legs|arm|all] --supported
        Torque off. Refused without --supported: the arm falls and a standing robot folds.
    step --port P --id N [--deg D] [--config FILE] [--hold 1.0] [--dir D]
        Stage 2's step test of one arm servo on the follower arm's board: a step and back, recorded and filed.
    run (--port P | --sim) [--bench-study-fixture] [--config F] [--motions F] [--no-pad] [--record F]
        The arm program without the walking policy: modes, stored motions and free control, from
        the terminal and the gamepad. The robot's walking runs through the fork's walking script
        instead (robot/INSTALL.md). --sim runs against the simulated bus, the arm on its pad.
    hours [--file F]
        The hours walked since the last inspection, and whether one is due (MAINTENANCE.md).
    inspected [--interval H] [--file F]
        An inspection was done: the count starts again. --interval sets the hours to the next ones.
    changed PART [--limit H] [--file F]
        A new one of the parts that walking tires is on: its hours start again. --limit sets how many it may walk.

Nothing moves until start (A held, or `start` typed), and only from the pad or a hub.
"""

import argparse
import json
import os
import sys
import time
from pathlib import Path

from . import config
from . import feetech as ft
from .controller import heard
from .upkeep import PARTS

HOME = Path.home()
DATA = Path(__file__).resolve().parent / "data"
RUNTIME = HOME / "Open_Duck_Mini_Runtime"          # upstream's layout; the fork keeps it (INSTALL.md)


def _bus(port):
    from .bus import Bus, open_serial
    return Bus(open_serial(port))


# ------------------------------------------------------------------ check
def cmd_check(args, bus=None, say=print):
    from .controller import start_checks
    files = [("policy file", args.policy), ("gait file", args.gait), ("IMU calibration", args.imu_calibration),
             ("stored motions", args.motions), ("guard data", DATA / "guard_data.json")]
    devices = [("servo board", args.port), ("I2C", "/dev/i2c-1")]
    if bus is None:
        if not Path(args.port).exists():
            for what, ok, text in start_checks(_NoBus(), files, devices)[:-2]:
                say(text)
            say(f"servos: not checked, no board at {args.port}")
            return 1
        bus = _bus(args.port)
    results = start_checks(bus, files, devices)
    for _, _, text in results:
        say(text)
    return 0 if all(ok for _, ok, _ in results) else 1


class _NoBus:
    def ping(self, servo_id):
        return False


# ------------------------------------------------------------------ the servos made ready (soduck/armprep.py)
def cmd_dump(args, bus=None, say=print):
    from . import armprep
    bus = bus or _bus(args.port)
    if not bus.ping(args.id):
        say(f"servo {args.id} does not answer")
        return 1
    say(f"filed: {armprep.file_registers(args.dir, args.id, armprep.dump(bus, args.id))}")
    return 0


def cmd_setup(args, bus=None, say=print, settle_s=2.0, wait=time.sleep):
    from . import armprep
    bus = bus or _bus(args.port)
    joint = args.joint
    if joint not in config.ARM_IDS:
        say(f"no arm joint {joint!r}; one of: {', '.join(config.ARM_IDS)}")
        return 1
    answering = armprep.scan(bus)
    if answering != [args.id]:
        say(f"servos answering on this bus: {answering}. Set up one servo at a time, alone on the follower arm's board.")
        return 1
    before = armprep.dump(bus, args.id)
    problem = config.supply_problem([before["Present_Voltage"] / 10])
    if problem:
        say(f"setup refused: {problem}")
        return 1
    say(f"filed before writing anything: {armprep.file_registers(args.dir, args.id, before)}")
    new_id, registers = armprep.plan(joint, armprep.torque_limits())
    say(f"{joint}: ID {args.id} -> {new_id}")
    for name, value in registers.items():
        say(f"  {name}: {before.get(name)} -> {value}")
    if not args.write:
        say("nothing written (add --write)")
        return 0
    return _prepared(lambda: armprep.prepare_one(bus, args.id, joint, args.dir, say, wait, settle_s, before=before, wiggle=False), say)


def _prepared(work, say):
    """Run one of armprep's commands: 0 when it holds, 1 with its reason when it does not."""
    from .armprep import Refused
    from .bus import BusError, PortError
    try:
        return 0 if work() else 1
    except PortError as exc:
        say(f"stopped: {exc}\nPush the board's USB plug home at both ends, and run the same command again. What was done stays done.")
    except BusError as exc:
        say(f"stopped: {exc}\nPress the stop, push every servo's plug home at both ends and see that the supply is on. Then run the same command again. What was done stays done.")
    except (Refused, OSError, ValueError) as exc:
        say(f"stopped: {exc}")
    except KeyboardInterrupt:
        say("stopped by hand. Press the stop. To go on, run the same command again: what was done stays done.")
    return 1


def cmd_prepare(args, bus=None, say=print, hands=None, wait=time.sleep):
    from . import armprep
    held = {"bus": bus}
    if bus is None and args.port is None:
        from .bus import find_port
        try:
            args.port = find_port()
        except ValueError as exc:
            say(f"STOP: {exc}" + (". If its cable is in, the board may show itself only with its supply on: the stop pressed, only the new seventh servo plugged in, nothing on its shaft and no wire end or tool "
                                  "under the board, put the supply's mains plug in, release the stop, then run it again" if "no servo board" in str(exc) else ""))
            return 1

    class Lazy:                                 # the port is opened after the first plug-in, not before
        def __getattr__(self, name):
            return getattr(held["bus"], name)

        def __setattr__(self, name, value):
            setattr(held["bus"], name, value)

    def reconnect():                            # the board's serial port may go away with its supply
        if bus is None:
            if held["bus"] is not None:
                held["bus"].port.close()
            held["bus"] = _bus(args.port)
        return held["bus"]

    hands = hands or armprep.Hands(say=say)
    if args.joint:
        return _prepared(lambda: armprep.prepare_spare(Lazy(), args.dir, args.joint, hands, say, wait, reconnect), say)
    return _prepared(lambda: armprep.prepare(Lazy(), args.dir, hands, say, wait, reconnect), say)


def cmd_legs(args, bus=None, say=print):
    from . import armprep
    return _prepared(lambda: armprep.legs(bus or _bus(args.port), args.dir, args.write, say), say)


def cmd_offsets(args, bus=None, say=print, hands=None, wait=time.sleep):
    from . import armprep
    return _prepared(lambda: armprep.offsets(bus or _bus(args.port), _config_path(args), hands or armprep.Hands(say=say),
                                             args.joint, say, wait), say)


def cmd_limits(args, bus=None, say=print, hands=None, wait=time.sleep):
    from . import armprep
    hands = (hands or armprep.Hands(say=say)) if args.write else None
    return _prepared(lambda: armprep.limits(bus or _bus(args.port), _config_path(args), args.dir, hands, say, wait), say)


def cmd_figures(args, say=print):
    from . import armprep

    def work():
        limits = {j: v["torque_limit"] for j, v in armprep.torque_limits()["joints"].items()}
        from . import library
        from .arm import load_arm
        out, lines = armprep.figures(args.recordings, saturation_data(), limits, armprep.payload_sag(load_arm(), library.load()[0]))
        for line in lines:
            say(line)
        if args.write:
            armprep.merge_config(_config_path(args), saturation=out)
            say(f"stored as \"saturation\" in {_config_path(args)}")
        else:
            say("nothing written (add --write)")
        return True

    return _prepared(work, say)


def _config_path(args):
    return Path(args.config).expanduser() if args.config else HOME / "duck_config.json"


# ------------------------------------------------------------------ run
def saturation_data():
    """The predicted figures of the saturation stop (tools/saturation.py)."""
    return json.loads((DATA / "saturation.json").read_text(encoding="utf-8"))


def sim_bus(sets, load=False):
    """The simulated bus with every servo where the first set's pad has it: legs at the park's, arm on the pad, jaw closed.
    load: gravity on the arm."""
    from .bus import Bus
    from .hwi import HWI
    from .simbus import SimPort, SimServo
    stored = next(iter(sets.values()))
    probe = HWI(bus=Bus(SimPort([])))
    positions = {config.LEG_IDS[n]: ft.rad_to_steps(a) for n, a in zip(config.STUDY_LEGS, stored.park[:10])}
    positions |= {config.ARM_IDS[n]: probe._arm_steps(n, a) for n, a in zip(config.ARM, stored.park[10:])}
    positions[config.ARM_IDS[config.JAW]] = probe._arm_steps(config.JAW, 0.0)
    port = SimPort([SimServo(i, position=p, Return_Delay_Time=0) for i, p in positions.items()])
    if load:
        from .arm import load_arm
        from .simbus import World
        port.world = World(load_arm())
        for i in config.ARM_IDS.values():
            port.servos[i].set("P_Coefficient", config.ARM_GAINS["P_Coefficient"])
    return port, Bus(port)


def cmd_run(*args, **more):
    from .controller import steady
    with steady():
        return _run(*args, **more)


def _run(args, say=None, stdin=None, max_cycles=None):
    from . import library
    from .bus import PortError
    from .commands import Terminal
    from .controller import Controller, heard
    say = say or heard                       # a terminal that is gone does not end the loop in the middle of a motion
    from .settle import Settle
    from types import SimpleNamespace
    from .hwi import HWI, validate_calibration
    motions = Path(args.motions)
    if not motions.exists():
        say(f"no stored motions at {motions}: robot/tools/export_motions.py writes them")
        return 1
    sets, restance, data = library.load(motions)
    tolerance = library.feet_tolerance(data)
    refusal = library.missing_feet_tolerance(motions, tolerance)
    if refusal:
        say(refusal)
        return 1
    from .arm import ON_STAND, FreeControl, load_arm
    arm = load_arm()
    if args.bench_study_fixture:
        from .bench import ArmOnly, arm_paths
        try:
            fixed = arm_paths(sets["study"], arm)
        except (KeyError, ValueError) as exc:
            say(f"stage 2 refused, fixture error: {exc}")
            return 1
        say("stage 2 fixed study legs, available closed-jaw targets: " + ", ".join(fixed.targets))
        sets, restance = {"study": fixed}, {}
    port = saved = None
    if args.sim:
        port, bus = sim_bus(sets, load=True)
        if args.bench_study_fixture:
            for i in config.LEG_IDS.values():
                del port.servos[i]
            for name, angle in zip(config.ARM, fixed.hub[10:]):
                servo = port.servos[config.ARM_IDS[name]]
                servo.true_position = ft.rad_to_steps(angle)
                servo.set("Present_Position", int(servo.true_position))
    else:
        try:
            raw = json.loads((Path(args.config) if args.config else HOME / "duck_config.json").read_text(encoding="utf-8"))
            validate_calibration(raw, bench=args.bench_study_fixture)
        except (OSError, ValueError) as exc:
            say(f"run refused, calibration error: {exc}")
            return 1
        saved = SimpleNamespace(json_config=raw)
        say("standalone run has no IMU, foot switches or walking policy")
        bus = _bus(args.port)
    if args.bench_study_fixture:
        hwi = ArmOnly(bus, saved, fixed.hub[:10])
    else:
        hwi = HWI(duck_config=saved, bus=bus)
    hwi.record_electrical = bool(args.record)
    pad = None
    if not args.no_pad:
        from .gamepad import Device
        mapping = HOME / "soduck_gamepad.json"
        from .stage import RECORD, learned_pad
        pad = Device(Device.load_map(mapping) if mapping.exists() else None, name=learned_pad(RECORD))
        pad.start()
    terminal = Terminal(stdin or sys.stdin).start()
    controller = Controller(hwi, sets, restance, arm=arm, free=FreeControl(arm, margins=ON_STAND) if args.bench_study_fixture else FreeControl(arm), pad=pad, terminal=terminal,
                            say=say, settle=Settle.predicted(arm, saturation_data()),
                            feet_tolerance=tolerance, stands=library.stands(data))
    cycles = 0
    try:
        checks = controller.start_checks(files=[("stored motions", motions)], devices=[] if args.sim else [("servo board", args.port)])
        for _, _, text in checks:
            say(text)
        if args.bench_study_fixture:
            say("stage 2 idle: start only at the study hub with the jaw closed")
        else:
            say("idle: type start (or hold A) with the arm on its pad or the robot at a hub; help lists the commands")
        while max_cycles is None or cycles < max_cycles:
            t0 = time.monotonic()
            step = controller.cycle(now=t0)
            if port is not None:
                port.step(config.LOOP_S)
            if step.policy and cycles % 250 == 0:
                say("walking needs the fork's walking script; this run holds the legs")
            if step.halt:
                break
            cycles += 1
            if max_cycles is None:
                time.sleep(max(0.0, config.LOOP_S - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        say("stopped by Ctrl-C: torque left as it was; " + ("the servos hold their last goals" if controller.powered else "servos that hold from a run before go on holding"))
    except PortError as exc:                 # stage 2's bus says so, for a hand is beside that arm
        say(f"{exc}. The servos " + ("hold their last goals" if controller.powered else "may still hold from a run before") +
            ": support the arm and press the stop, then push the board's USB plug home at both ends")
        return 1
    finally:
        if args.record and controller.recorder.rows:         # not over an older one, with nothing
            controller.recorder.save(args.record)
            say(f"recorded: {args.record}")
        elif args.record:
            say(f"nothing was recorded, and {args.record} is as it was")
        if pad is not None:
            pad.stop()
    return 0


# ------------------------------------------------------------------ the stages (soduck/stage.py)
def stage_steps(number):
    if number == 1:
        from .stage_pi import STEPS
        return STEPS
    if number == 2:
        from .stage_arm import STEPS
        return STEPS
    from .stage_robot import STAGES
    return STAGES[number]


def cmd_stage(args, say=print):
    from . import stage
    scripts = Path(args.scripts).expanduser()
    rig = stage.Rig(port=args.port, config=args.config, record=args.record, say=heard if say is print else say,
                    policy=Path(args.policy).expanduser() if args.policy else scripts / "BEST_WALK_ONNX_2.onnx", scripts=scripts,
                    seller=Path(args.seller).expanduser())
    from . import handover
    progress = stage.Progress(rig.record, stage.program_digest())
    hand_on = None
    try:
        if args.fetched:
            folder = rig.record / f"stage{args.stage}"
            handover.to_pc(args.fetched, rig.config, progress)
            handover.begun(progress, folder, fetched=args.fetched)

            def hand_on(progress):
                handover.pack(rig.config, progress, folder)
        elif args.stage > 2:
            handover.to_pi(rig.record, rig.config, progress, rig.say)
    except OSError as exc:
        what, do = stage.unwritten(exc)
        rig.say(f"\nSTOP: stage {args.stage}, {what}\nWhat to do: {do}.")
        return 1
    _fine_waits()
    _end_as_by_hand()
    return stage.run(args.stage, stage_steps(args.stage), rig, again=args.again, hand_on=hand_on)


def _end_as_by_hand():
    """A terminal that goes away (ssh lost, a window closed) ends the stage as Ctrl-C does, and what it still says goes nowhere."""
    import signal

    def end(number, frame):
        signal.signal(number, signal.SIG_IGN)
        raise KeyboardInterrupt
    for name in ("SIGHUP", "SIGTERM", "SIGQUIT"):              # the last: Ctrl-\, pressed for Ctrl-C
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), end)


def _fine_waits():
    """Windows rounds a wait up to 16 ms unless a program asks for finer ones; the loop's period is 20 ms."""
    if sys.platform == "win32":
        import ctypes
        ctypes.windll.winmm.timeBeginPeriod(1)


# ------------------------------------------------------------------ status, on, off, step (soduck/servotools.py)
def cmd_status(args, bus=None, say=print):
    from .bus import BusError
    from . import servotools
    try:
        bus = bus or _bus(args.port)
        rows, summary = servotools.status(bus, servotools.GROUPS[args.servos])
    except (BusError, OSError) as exc:
        say(f"no answer: {exc}. See that the port is right, the board's USB plug is home and the servos have power")
        return 1
    for line in servotools.status_lines(rows, summary):
        say(line)
    return 0 if not summary["missing"] and not summary["old_head_ids"] else 1


def cmd_holds(args, bus=None, say=print):
    """4 where a servo has torque: asked before the Pi goes off (stage.sh), for nothing watches the robot then, and it falls as its power goes. 0 else, also where none can be asked."""
    try:
        holds = [i for i, on in (bus or _bus(args.port)).read_each(list(config.ALL_IDS.values()), "Torque_Enable").items() if on]
    except OSError:                                      # with it BusError's PortError, and pyserial's own
        return 0
    except Exception as exc:
        say(f"the servos were not asked ({type(exc).__name__}: {exc})")
        return 0
    if holds:
        say(f"these servos hold: {', '.join(map(str, holds))}")
    return 4 if holds else 0


def cmd_on(args, bus=None, say=print, wait=time.sleep):
    from .bus import BusError
    from . import servotools
    try:
        bus = bus or _bus(args.port)
        servotools.turn_on(bus, servotools.GROUPS[args.servos], wait=wait)
    except (BusError, OSError) as exc:
        say(f"{exc}. Some servos may have torque and others not: hold the arm and the robot, and press the stop")
        return 1
    except RuntimeError as exc:
        say(str(exc))
        return 1
    except KeyboardInterrupt:
        say("broken off: the servos may hold. `off` lets go of them, and so does the stop")
        return 1
    say(f"torque on, {args.servos}: held where they were, own P restored after {servotools.LOW_P_S:.0f} s")
    return 0


def cmd_off(args, bus=None, say=print):
    from .bus import BusError
    from . import servotools
    try:
        bus = bus or _bus(args.port)
        servotools.turn_off(bus, servotools.GROUPS[args.servos], supported=args.supported)
    except (RuntimeError, BusError, OSError) as exc:
        say(str(exc))
        return 1
    say(f"torque off, {args.servos}")
    return 0


def cmd_step(args, bus=None, say=print, now=time.monotonic, wait=time.sleep):
    from .bus import BusError
    from . import servotools
    from .hwi import validate_calibration
    try:
        saved = None
        if args.config:
            saved = json.loads(Path(args.config).expanduser().read_text(encoding="utf-8"))
            validate_calibration(saved, bench=True)
        bus = bus or _bus(args.port)
        result = servotools.step_test(bus, args.id, args.deg, args.hold, now=now, wait=wait, calibration=saved)
    except (ValueError, RuntimeError, BusError, OSError) as exc:
        say(str(exc))
        return 1
    except KeyboardInterrupt:
        say("broken off: the servo's torque is as it was before")
        return 1
    for leg in ("out", "back"):
        r = result[leg]
        rise = "not reached" if r.get("rise_s") is None else f"{r['rise_s'] * 1000:.0f} ms"
        say(f"{leg}: rise (10 to 90 %) {rise}, overshoot {r.get('overshoot_pct', 0):.1f} %, "
            f"final error {r.get('final_error_deg', 0):.2f} deg, largest load {r.get('largest_load')}, {r.get('samples')} samples")
    say(f"filed: {servotools.file_record(args.dir, args.id, result)}")
    return 0


# ------------------------------------------------------------------ the parser
def cmd_hours(args, say=print):
    from .upkeep import Hours
    hours = Hours(args.file)
    if args.kept:
        try:
            said = hours.take_kept(args.kept)
        except ValueError as exc:
            say(f"this PC's copy of the hours walked is not taken: {exc}")
            return 3
        except OSError as exc:
            say(str(exc))
            return 1
        if said:
            say(said)
        return 0
    due, message = hours.status()
    say(message)
    old, message = hours.parts_status()
    say(message)
    clean, lines = hours.summary()
    for line in lines:
        say(line)
    return 1 if due or old or not clean else 0


MOST_BETWEEN_H = 20.0                   # (call) twice doubled from 5 (MAINTENANCE.md, "Adjusting the interval"): 50 for 5 would be a slip of the hand


# After a fall one y to "mended, or it found nothing" passed an inspection that nobody had made. The link has no look of its own before a walk
LOOKED = ("It fell. Have you looked at all of this since? The mount, pressed with a thumb at both upper corners before the arm came off, and again without it. With the arm off: the forearm link's two inner corners, "
          "a thumb pushing the arm's end; the shoulder part and the wrist link; the legs, feet and shell; both battery cells. y: all of it. n: not all of it (MAINTENANCE.md, After any fall).")
INSPECT_TOO = ("It fell, or the last inspection found something that was still to be mended. If this was the last of it, now also bash robot/stage.sh inspected, y: "
               "before that no stage from 4 on begins, and it does not walk.")


def cmd_inspected(args, say=print, hands=None):
    from . import armprep, stage
    from .upkeep import Hours
    hours = Hours(args.file)
    try:
        if args.interval is not None and args.interval > MOST_BETWEEN_H:
            raise ValueError(f"interval: {MOST_BETWEEN_H:g} hours at the most, not {args.interval:g} (MAINTENANCE.md)")
        if args.interval is not None and not args.interval > 0:
            raise ValueError(f"interval: a positive number of hours, not {args.interval!r}")
        # A loose screw that waits for its day is no change, and five times y had said that all is well
        progress = stage.Progress(stage.RECORD, stage.program_digest())
        if progress.path.exists():
            hands = hands or armprep.Hands(say=say)
            line = ""
            try:
                whether_it_fell(progress, hands)
                if (progress.data.get("look") or hours.data["fall"]) and not yes(hands, LOOKED):
                    line = "n"
                while line not in ("y", "yes", "n", "no"):
                    line = hands.ask("\n>>> Is everything mended that the inspection found? y: yes, or it found nothing. n: something still waits, and the robot neither walks nor picks up before.\n    Type y or n, then press Enter.").strip().lower()
            except (armprep.Refused, KeyboardInterrupt, EOFError):
                say("Nothing is recorded: the inspection's first question is still to be answered. The same command asks again")
                return 1
            if line[0] == "n":
                progress.data["unmended"] = True
                progress.save()
                say("The inspection is not recorded, and the robot does not walk. Look at what is left and mend what was found, then the same command again")
                return 0
        interval = hours.inspected(args.interval)
    except ValueError as exc:
        say(f"not recorded: {exc}")
        return 2
    say(f"inspection recorded at {hours.data['walked_s'] / 3600:.1f} h walked; the next is due after {interval:.1f} h more")
    # A screw that was tightened, or a servo's horn that was loose, has moved a zero, and nothing measures a zero as it walks.
    keys = [k for k in ("horn", "arm", "lead", "cells", "body") if progress.passed(stage.TOUCHED[k][0]) or progress.steps(stage.TOUCHED[k][0])]          # half way too
    open_until_now = progress.data.pop("unmended", None) or progress.data.get("look")
    progress.data["look"] = False                        # and not away: a record without it, and with a fall, is one that an older program has saved
    if open_until_now and not keys:
        progress.save()
    if keys:
        progress.ask(*keys)                              # in one write with the mark that goes
        try:
            what_changed(progress, keys, hands or armprep.Hands(say=say))
        except (armprep.Refused, KeyboardInterrupt, EOFError):
            say("The inspection is recorded, and what it changed is still to be answered: it does not walk before. The same command asks again")
            return 1
        say_what_comes(progress, say)
    return 0


def yes(hands, question):
    line = ""
    while line not in ("y", "yes", "n", "no"):
        line = hands.ask(f"\n>>> {question}\n    Type y or n, then press Enter.").strip().lower()
    return line[0] == "y"


def what_changed(progress, keys, hands):
    from . import stage
    for key in keys:
        if key not in progress.asks():                   # a stage before its own comes again already
            continue
        if not yes(hands, stage.TOUCHED[key][1]):
            progress.changed(key)
            if key in ("horn", "body"):                  # as a stage does that asks it (stage.run)
                stage.nothing_left_out(HOME / "duck_config.json", stage.RECORD)
        progress.asked(key)
        progress.save()


def say_what_comes(progress, say):
    from . import stage
    why = stage.not_brought_up(stage.RECORD)
    say("Nothing was changed, so every pass stands" if why is None else f"It does not walk yet: {why}." + (" The arm comes off for stage 1 (MAINTENANCE.md, Inside the body)" if not progress.passed(1) else ""))


def whether_it_fell(progress, hands):
    """A stop with the robot off its stand leaves the question open."""
    from . import stage
    if progress.floor() is not None and progress.fell() is None:
        where = progress.floor()
        if yes(hands, stage.UPRIGHT.format(stage.place(where))):
            progress.off_floor()
            progress.save()
        else:
            progress.set_fell(where)


def cmd_asked(args, say=print, hands=None):
    """Before a walk: what a stop, a repair or a new servo left open is asked here, and not by a stage that is set up for it in vain."""
    from . import armprep, stage
    progress, hands = stage.Progress(stage.RECORD, stage.program_digest()), hands or armprep.Hands(say=say)
    try:
        whether_it_fell(progress, hands)
        if progress.fell() is None:
            what_changed(progress, progress.asks(), hands)
    except (armprep.Refused, KeyboardInterrupt, EOFError):
        say("What was changed is still to be answered: it does not walk before. The same command asks again")
        return 1
    say_what_comes(progress, say)
    return 0


NO_PAD = "none: another one was being learned"


def cmd_gamepad(args, say=print, rig=None):
    """Another gamepad: stage 1's steps for it alone. Until they pass, the one of before counts, and no stage's pass is touched."""
    import shutil
    from . import armprep, stage
    from .stage_pi import STEPS, pad_known
    record, mapping, own = Path(stage.RECORD), HOME / "soduck_gamepad.json", HOME / "duck_config.json"
    if rig is not None:
        record, mapping, own = rig.record, rig.mapping, rig.config
    first = not stage.Progress(record, stage.program_digest()).passed(1)
    if first:
        say("Stage 1 has not passed, and it learns the gamepad's controls itself. Here the gamepad and the Duck only get to know each other")
    rig = rig or stage.Rig(scripts=Path(args.scripts).expanduser(), say=heard if say is print else say)
    rig.record = record / "gamepad"
    rig.record.mkdir(parents=True, exist_ok=True)
    rig.mapping, rig.config = rig.record / mapping.name, rig.record / own.name
    rig.mapping.unlink(missing_ok=True)
    shutil.copy2(own, rig.config)

    def hand_on(progress):
        found = json.loads(rig.config.read_text(encoding="utf-8"))["stage_1"]
        learned = record / "stage1" / "gamepad.json"
        learned.write_text(json.dumps({"name": NO_PAD}), encoding="utf-8")       # until the last line none is listened to
        armprep.merge_config(own, stage_1=found)
        if rig.mapping.exists():
            shutil.copy2(rig.mapping, mapping)
            with open(mapping, "rb+") as stream:
                os.fsync(stream.fileno())
        else:
            mapping.unlink(missing_ok=True)
        shutil.copy2(rig.folder / "gamepad.json", learned)
    by_key = {s.key: s for s in STEPS}
    steps = [by_key["silent"], stage.Step("known", "The gamepad and the Duck know each other", pad_known), *(() if first else (by_key["pad"], by_key["link"], by_key["back"]))]
    _fine_waits()
    _end_as_by_hand()
    code = stage.run(1, steps, rig, again=True, hand_on=None if first else hand_on, name="the new gamepad")
    say(("Now stage 1: bash robot/stage.sh 1" if first else "No stage comes again for it.") if code == 0 else "" if first else
        "The Duck listens to no gamepad until this has passed." if stage.learned_pad(record) == NO_PAD else "Until it passes, the gamepad of before counts.")
    return code


def cmd_changed(args, say=print, hands=None):
    from .upkeep import LOOK_EVERY_S, Hours
    if args.part == "cells":                             # no printed part, and no hours of their own
        from . import stage
        progress = stage.Progress(stage.RECORD, stage.program_digest())
        if progress.passed(3) or progress.steps(3):
            progress.changed("cells")
        if progress.data.get("unmended") or progress.data.get("look"):
            say(INSPECT_TOO)
        say("Now stage 3, which measures only what a walk needs of the new cells, and stages 4 and 5 after it, and 6 before the next pickup." if progress.steps(3) else "Stage 3 measures them.")
        return 0
    hours = Hours(args.file)
    parts = list(PARTS) if args.part == "all" else [args.part]
    if not hours.problem:                                # typed twice, or for one part too many, a worn one would get a new life
        from . import armprep
        hands = hands or armprep.Hands(say=say)
        try:
            for part in [p for p in parts if LOOK_EVERY_S / 3600.0 < hours.part_h(p) < hours.part_limit_h(p)]:
                if not yes(hands, f"By the count the {PARTS[part][0]} has walked {hours.part_h(part):.1f} h of its {hours.part_limit_h(part):.1f} h. Is a new one on the robot since? n: it keeps its count."):
                    parts.remove(part)
        except (armprep.Refused, KeyboardInterrupt, EOFError):
            say("Nothing is recorded. The same command asks again")
            return 1
    if not parts:
        say("Nothing is recorded: the count goes on as it was")
        return 0
    try:
        limits = {}
        for part in ["all"] if len(parts) == len(PARTS) else parts:
            limits |= hours.changed(part, args.limit if part in (args.part, "mount") else None)      # with all of them it is the mount's
    except ValueError as exc:
        say(f"not recorded: {exc}")
        return 2
    say(f"recorded at {hours.data['walked_s'] / 3600:.1f} h walked: " + "; ".join(f"a new {PARTS[part][0]}, to be changed after {h:.1f} h more" for part, h in limits.items()) +
        ". If it has walked since, type this again with the hours that are left, as in: bash robot/stage.sh changed " + next(iter(limits)) + " 1.5")
    from . import stage
    progress = stage.Progress(stage.RECORD, stage.program_digest())
    progress.ask(*(["mount"] if "mount" in limits else limits))
    if "mount" in limits:                                # the legs, the hips and the mount were out
        stage.nothing_left_out(HOME / "duck_config.json", stage.RECORD)
    if progress.data.get("unmended") or progress.data.get("look") or hours.data["fall"]:
        say(INSPECT_TOO)
    say("An X on the old part, so that it never comes back. Then look into the drawer: a mount with its two brackets, a shoulder part and a forearm link, all new. If one is missing, print the second plate again now, about a day (hollow/BUILD.md, Printing): when these hours are over, the next ones have to be there.")
    say("Now stage 1, with the arm still off, then the arm back on and stages 2 and 3, and those after them: the shoulder yaw's zero is a new one, and the legs were out." if "mount" in progress.asks() else
        "With the arm back on: stages 2 and 3, and those after them, for the shoulder yaw's zero is a new one.")
    return 0


def parser():
    p = argparse.ArgumentParser(prog="python -m soduck", description=__doc__.split("\n\n")[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__.split("\n\n", 1)[1])
    sub = p.add_subparsers(dest="command", required=True)
    s = sub.add_parser("identify")
    s.add_argument("--seconds", type=float, default=30)
    s = sub.add_parser("check")
    s.add_argument("--port", default="/dev/ttyACM0")
    s.add_argument("--policy")
    s.add_argument("--gait", default=str(RUNTIME / "scripts" / "polynomial_coefficients.pkl"))
    s.add_argument("--imu-calibration", default=str(RUNTIME / "scripts" / "imu_calib_data.pkl"))
    s.add_argument("--motions", default=str(DATA / "motions.json"))
    s = sub.add_parser("dump")
    s.add_argument("--port", required=True)
    s.add_argument("--id", type=int, required=True)
    s.add_argument("--dir", default=str(HOME / "soduck_servos"))
    s = sub.add_parser("setup")
    s.add_argument("--port", required=True)
    s.add_argument("--id", type=int, required=True)
    s.add_argument("--joint", required=True, choices=list(config.ARM_IDS))
    s.add_argument("--dir", default=str(HOME / "soduck_servos"))
    s.add_argument("--write", action="store_true")
    s = sub.add_parser("prepare")
    s.add_argument("joint", nargs="?", help="a spare for this joint of the arm or of a leg; the arm's seven without it")
    s.add_argument("--port", help="the servo board; found by its USB chip without this")
    s.add_argument("--dir", default=str(HOME / "soduck_servos"))
    s = sub.add_parser("legs")
    s.add_argument("--port", required=True)
    s.add_argument("--dir", default=str(HOME / "soduck_servos"))
    s.add_argument("--write", action="store_true")
    s = sub.add_parser("offsets")
    s.add_argument("--port", required=True)
    s.add_argument("--config", help="calibration file, default ~/duck_config.json")
    s.add_argument("--joint", action="append", choices=list(config.ARM_IDS), help="only this joint; may be given again")
    s = sub.add_parser("limits")
    s.add_argument("--port", required=True)
    s.add_argument("--config", help="calibration file, default ~/duck_config.json")
    s.add_argument("--dir", default=str(HOME / "soduck_servos"))
    s.add_argument("--write", action="store_true")
    s = sub.add_parser("figures")
    s.add_argument("recordings", nargs="+", help="files of run --record")
    s.add_argument("--config", help="calibration file, default ~/duck_config.json")
    s.add_argument("--write", action="store_true")
    s = sub.add_parser("stage")
    s.add_argument("stage", type=int, choices=range(1, 7))
    s.add_argument("--port", help="the servo board's, default the one that is plugged in")
    s.add_argument("--fetched", help="stage 2 on the PC: the folder with the Pi's stages.json and duck_config.json")
    s.add_argument("--config", help="calibration file, default ~/duck_config.json")
    s.add_argument("--record", help="the record's folder, default ~/so_duck_record")
    s.add_argument("--policy", help="the walking policy, default BEST_WALK_ONNX_2.onnx in the scripts folder")
    s.add_argument("--scripts", default=str(HOME / "so_duck" / "runtime" / "scripts"), help="the fork's scripts folder")
    s.add_argument("--seller", default=str(RUNTIME), help="the seller's copy of the runtime")
    s.add_argument("--again", action="store_true", help="every step, also those that have passed")
    for name in ("status", "holds", "on", "off"):
        s = sub.add_parser(name)
        s.add_argument("--port", required=True)
        s.add_argument("--servos", choices=("legs", "arm", "all"), default="all")
        if name == "off":
            s.add_argument("--supported", action="store_true", help="the robot is on its stand and the arm on its pad or held")
    s = sub.add_parser("step")
    s.add_argument("--port", required=True)
    s.add_argument("--id", type=int, required=True)
    s.add_argument("--config", help="saved arm calibration, otherwise assumes zero offsets and checks both signs")
    s.add_argument("--deg", type=float, help="servo degrees, default 5 for gripper and 10 for arm axes")
    s.add_argument("--hold", type=float, default=1.0)
    s.add_argument("--dir", default=str(HOME / "soduck_servos"))
    s = sub.add_parser("run")
    where = s.add_mutually_exclusive_group(required=True)
    where.add_argument("--port")
    where.add_argument("--sim", action="store_true")
    s.add_argument("--motions", default=str(DATA / "motions.json"))
    s.add_argument("--config", help="calibration file, default ~/duck_config.json")
    s.add_argument("--bench-study-fixture", action="store_true",
                   help="stage 2 only, with unpowered legs secured at the study hub on the stand")
    s.add_argument("--no-pad", action="store_true")
    s.add_argument("--record")
    s = sub.add_parser("hours")
    s.add_argument("--kept", help="take this copy of the count if the Duck's own is gone or older, and say no more")
    s.add_argument("--file", help="the count's file; ~/soduck_hours.json without one")
    sub.add_parser("asked")
    s = sub.add_parser("inspected")
    s.add_argument("--interval", type=float, help="hours of walking to the next inspection")
    s.add_argument("--file", help="the count's file; ~/soduck_hours.json without one")
    s = sub.add_parser("gamepad")
    s.add_argument("--scripts", default=str(HOME / "so_duck" / "runtime" / "scripts"), help="the fork's scripts folder")
    s = sub.add_parser("changed")
    s.add_argument("part", choices=("all", "cells", *PARTS))
    s.add_argument("--limit", type=float, help="hours of walking until this one is changed too")
    s.add_argument("--file", help="the count's file; ~/soduck_hours.json without one")
    return p


def main(argv=None):
    args = parser().parse_args(argv)
    if args.command == "identify":
        from .gamepad import identify
        identify(args.seconds)
        return 0
    return {"check": cmd_check, "dump": cmd_dump, "setup": cmd_setup, "prepare": cmd_prepare, "legs": cmd_legs,
            "offsets": cmd_offsets, "limits": cmd_limits, "figures": cmd_figures, "run": cmd_run, "stage": cmd_stage, "status": cmd_status, "holds": cmd_holds, "on": cmd_on,
            "off": cmd_off, "step": cmd_step, "hours": cmd_hours, "inspected": cmd_inspected, "asked": cmd_asked, "changed": cmd_changed, "gamepad": cmd_gamepad}[args.command](args)
