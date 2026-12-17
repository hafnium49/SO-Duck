"""The program's command line: python -m soduck <command>, from robot/ (or with robot/ on the path).

    identify [--seconds 30]
        Stage 1: print each gamepad control's index as it is used, to correct the mapping table.
    check [--port P] [--policy F] [--gait F] [--imu-calibration F] [--motions F]
        The start checks of DESIGN 7.5, one message each. Writes nothing to any servo.
    dump --port P --id N [--dir D]
        Read every register of one servo and file it as JSON. Writes nothing to the servo.
    setup --port P --id N --joint J [--dir D] [--write]
        The arm's preparation (BRINGUP.md), on the follower arm's own board with that one servo
        alone on it. Dumps the servo first, then shows what it would write. With --write: the
        new ID, offsets and limits cleared, the settings table (config.arm_settings, the torque
        limit from data/torque_limits.json), centred at 2048, every register read back.
    status --port P [--servos legs|arm|all]
        All seventeen (or a group): position, voltage, temperature, load, torque, offset, limits, gains,
        torque and temperature limits, return delay; the bus voltage; any old head ID. Writes nothing.
    on --port P [--servos legs|arm|all]
        Torque on where each servo is, at low stiffness for a second, then its own P. Nothing moves.
    off --port P [--servos legs|arm|all] --supported
        Torque off. Refused without --supported: the arm falls and a standing robot folds.
    step --port P --id N [--deg D] [--config FILE] [--hold 1.0] [--dir D]
        Stage 2's step test of one arm servo on the follower arm's board: a step and back, recorded and filed.
    run (--port P | --sim) [--bench-study-fixture] [--config F] [--motions F] [--no-pad] [--record F] [--com-contract F]
        The arm program without the walking policy: modes, stored motions and free control, from
        the terminal and the gamepad. The robot's walking runs through the fork's walking script
        instead (robot/INSTALL.md). --sim runs against the simulated bus, the arm on its pad.
    hours [--file F]
        The hours walked since the last inspection, and whether one is due (MAINTENANCE.md).
    inspected [--interval H] [--file F]
        An inspection was done: the count starts again. --interval sets the hours to the next ones.

Nothing moves until start (A held, or `start` typed), and only from the pad or a hub.
"""

import argparse
import json
import sys
import time
from pathlib import Path

from . import config
from . import feetech as ft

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


# ------------------------------------------------------------------ dump and setup
def dump(bus, servo_id):
    """Every register of one servo, read one by one."""
    out = {}
    for name in ft.REGISTERS:
        out[name] = bus.read_register(servo_id, name)
    return out


def _file(directory, servo_id, registers, what="dump"):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    path, n = directory / f"servo_{servo_id}_{what}_{stamp}.json", 1
    while path.exists():                      # never overwrite a filed dump
        path, n = directory / f"servo_{servo_id}_{what}_{stamp}_{n}.json", n + 1
    path.write_text(json.dumps({"id": servo_id, "registers": registers}, indent=2) + "\n", encoding="utf-8")
    return path


def cmd_dump(args, bus=None, say=print):
    bus = bus or _bus(args.port)
    if not bus.ping(args.id):
        say(f"servo {args.id} does not answer")
        return 1
    path = _file(args.dir, args.id, dump(bus, args.id))
    say(f"filed: {path}")
    return 0


def plan(joint, torque_limits):
    """(new ID, registers in the order they are written) for one arm servo's preparation."""
    if joint == config.JAW:
        limit = torque_limits["gripper"]["torque_limit"]
    else:
        limit = torque_limits["joints"][joint]["torque_limit"]
    table = config.arm_settings(joint, limit, 0, (0, 4095))
    ordered = {"Homing_Offset": 0, "Min_Position_Limit": 0, "Max_Position_Limit": 4095}
    ordered.update({k: v for k, v in table.items() if not k.startswith("_") and k not in ordered})
    return config.ARM_IDS[joint], ordered


def cmd_setup(args, bus=None, say=print, settle_s=2.0):
    bus = bus or _bus(args.port)
    joint = args.joint
    if joint not in config.ARM_IDS:
        say(f"no arm joint {joint!r}; one of: {', '.join(config.ARM_IDS)}")
        return 1
    answering = [i for i in range(0, 253) if bus.ping(i)]
    if answering != [args.id]:
        say(f"servos answering on this bus: {answering}. Set up one servo at a time, alone on the follower arm's board.")
        return 1
    before = dump(bus, args.id)
    say(f"filed before writing anything: {_file(args.dir, args.id, before)}")
    for name in config.PROTECTION_READ_ONLY:
        if name in before:
            say(f"  read, kept: {name} = {before[name]}")
    torque_limits = json.loads((DATA / "torque_limits.json").read_text(encoding="utf-8"))
    new_id, registers = plan(joint, torque_limits)
    say(f"{joint}: ID {args.id} -> {new_id}")
    for name, value in registers.items():
        say(f"  {name}: {before.get(name)} -> {value}")
    if not args.write:
        say("nothing written (add --write)")
        return 0
    bus.write_register(args.id, "Torque_Enable", 0)
    bus.unlock(args.id)
    if new_id != args.id:
        from .bus import BusError
        try:                                   # the answer may come from either ID: confirmed by pings instead
            bus.write_register(args.id, "ID", new_id)
        except BusError:
            pass
        if not bus.ping(new_id) or bus.ping(args.id):
            say(f"the ID did not change to {new_id}")
            return 1
    errors = {name: bus.write_register(new_id, name, value) for name, value in registers.items()}
    bus.lock(new_id)
    bus.write_register(new_id, "Goal_Position", ft.CENTRE)
    bus.write_register(new_id, "Torque_Enable", 1)
    time.sleep(settle_s)
    position = bus.read_register(new_id, "Present_Position")
    bus.write_register(new_id, "Torque_Enable", 0)
    after = dump(bus, new_id)
    _file(args.dir, new_id, after, "after")
    wrong = {n: (v, after.get(n)) for n, v in registers.items() if after.get(n) != v or errors[n]}
    for name, (want, got) in wrong.items():
        say(f"  read back {name} = {got}, wanted {want} (status {errors[name]})")
    say(f"centred: position {position} (2048 wanted); torque off")
    ok = not wrong and abs(position - ft.CENTRE) <= 2 and after.get("ID") == new_id
    say("read-back equals the table" if ok else "NOT as the table: see above")
    return 0 if ok else 1


# ------------------------------------------------------------------ run
def sim_bus(sets):
    """The simulated bus with every servo where the first set's pad has it: legs at the hub's, arm on the pad, jaw closed."""
    from .bus import Bus
    from .hwi import HWI
    from .simbus import SimPort, SimServo
    stored = next(iter(sets.values()))
    probe = HWI(bus=Bus(SimPort([])))
    positions = {config.LEG_IDS[n]: ft.rad_to_steps(a) for n, a in zip(config.STUDY_LEGS, stored.hub[:10])}
    positions |= {config.ARM_IDS[n]: probe._arm_steps(n, a) for n, a in zip(config.ARM, stored.park[10:])}
    positions[config.ARM_IDS[config.JAW]] = probe._arm_steps(config.JAW, 0.0)
    port = SimPort([SimServo(i, position=p, Return_Delay_Time=0) for i, p in positions.items()])
    return port, Bus(port)


def cmd_run(args, say=print, stdin=None, max_cycles=None):
    from . import library
    from .com import HeadInputs
    from .commands import Terminal
    from .controller import Controller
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
    from .arm import FreeControl, load_arm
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
        port, bus = sim_bus(sets)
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
        pad = Device(Device.load_map(mapping) if mapping.exists() else None)
        pad.start()
    terminal = Terminal(stdin or sys.stdin).start()
    controller = Controller(hwi, sets, restance, arm=arm, free=FreeControl(arm), pad=pad, terminal=terminal,
                            head_inputs=HeadInputs.load(args.com_contract), say=say,
                            feet_tolerance=tolerance)
    checks = controller.start_checks(files=[("stored motions", motions)], devices=[] if args.sim else [("servo board", args.port)])
    for _, _, text in checks:
        say(text)
    if args.bench_study_fixture:
        say("stage 2 idle: start only at the study hub with the jaw closed")
    else:
        say("idle: type start (or hold A) with the arm on its pad or the robot at a hub; help lists the commands")
    cycles = 0
    try:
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
        say("stopped by Ctrl-C: torque left as it was; the servos hold their last goals")
    finally:
        if args.record:
            controller.recorder.save(args.record)
            say(f"recorded: {args.record}")
        if pad is not None:
            pad.stop()
    return 0


# ------------------------------------------------------------------ status, on, off, step (soduck/servotools.py)
def cmd_status(args, bus=None, say=print):
    from . import servotools
    bus = bus or _bus(args.port)
    rows, summary = servotools.status(bus, servotools.GROUPS[args.servos])
    for line in servotools.status_lines(rows, summary):
        say(line)
    return 0 if not summary["missing"] and not summary["old_head_ids"] else 1


def cmd_on(args, bus=None, say=print, wait=time.sleep):
    from . import servotools
    bus = bus or _bus(args.port)
    try:
        servotools.turn_on(bus, servotools.GROUPS[args.servos], wait=wait)
    except RuntimeError as exc:
        say(str(exc))
        return 1
    say(f"torque on, {args.servos}: held where they were, own P restored after {servotools.LOW_P_S:.0f} s")
    return 0


def cmd_off(args, bus=None, say=print):
    from . import servotools
    bus = bus or _bus(args.port)
    try:
        servotools.turn_off(bus, servotools.GROUPS[args.servos], supported=args.supported)
    except RuntimeError as exc:
        say(str(exc))
        return 1
    say(f"torque off, {args.servos}")
    return 0


def cmd_step(args, bus=None, say=print, now=time.monotonic, wait=time.sleep):
    from . import servotools
    from .hwi import validate_calibration
    try:
        saved = None
        if args.config:
            saved = json.loads(Path(args.config).expanduser().read_text(encoding="utf-8"))
            validate_calibration(saved, bench=True)
        bus = bus or _bus(args.port)
        result = servotools.step_test(bus, args.id, args.deg, args.hold, now=now, wait=wait, calibration=saved)
    except (ValueError, RuntimeError, OSError) as exc:
        say(str(exc))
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
    due, message = Hours(args.file).status()
    say(message)
    return 1 if due else 0


def cmd_inspected(args, say=print):
    from .upkeep import Hours
    hours = Hours(args.file)
    try:
        interval = hours.inspected(args.interval)
    except ValueError as exc:
        say(f"not recorded: {exc}")
        return 2
    say(f"inspection recorded at {hours.data['walked_s'] / 3600:.1f} h walked; the next is due after {interval:.1f} h more")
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
    for name in ("status", "on", "off"):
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
    s.add_argument("--com-contract")
    s = sub.add_parser("hours")
    s.add_argument("--file", help="the count's file; ~/soduck_hours.json without one")
    s = sub.add_parser("inspected")
    s.add_argument("--interval", type=float, help="hours of walking to the next inspection")
    s.add_argument("--file", help="the count's file; ~/soduck_hours.json without one")
    return p


def main(argv=None):
    args = parser().parse_args(argv)
    if args.command == "identify":
        from .gamepad import identify
        identify(args.seconds)
        return 0
    return {"check": cmd_check, "dump": cmd_dump, "setup": cmd_setup, "run": cmd_run, "status": cmd_status, "on": cmd_on,
            "off": cmd_off, "step": cmd_step, "hours": cmd_hours, "inspected": cmd_inspected}[args.command](args)
