"""The arm's servos made ready: prepare, legs, offsets, limits and figures (BRINGUP.md).

    prepare   All seven arm servos, out of any arm, on the follower arm's board: identity, settings table, centre.
              The new seventh first, alone; then the follower's six in one chain when each answers on its own ID.
    legs      The ten legs' return delay to its minimum. Nothing else of theirs is changed.
    offsets   Stage 2: each joint's zero and direction, set by hand on its mark, into duck_config.json.
    limits    Stage 2: each arm servo's own angle limits, from those offsets.
    figures   Stage 2: the saturation stop's figures, from recordings of the arm's stored motions.

What a person does is only what a program cannot: plug, hold, set a joint on its mark. Everything else is read, worked
out, written, read back and filed here. Every command refuses before it writes when something is not as expected.

One servo moves at a time, in prepare and in offsets.
"""

import copy
import gzip
import json
import math
import os
import queue
import re
import sys
import threading
import time
import unicodedata
from collections import deque
from pathlib import Path

import numpy as np

from . import config
from . import feetech as ft
from .bus import BusError, PortError

FOLLOWER_IDS = dict(zip(("shoulder_yaw", "shoulder_pitch", "forearm_pitch", "wrist_flex", "wrist_roll", config.JAW),
                        range(1, 7)))       # an SO-101 follower's IDs, 1 at the base to 6 at the gripper
NEW_JOINT = "forearm_roll"                  # the joint a follower does not have
WIGGLE_DEG = 15.0                           # what a prepared servo does to show which one it is
TURN_DEG_S = 45.0                       # (call) to a middle that may be half a turn away: slow enough to pull a hand back
LAGS_DEG = 15.0                         # (call) a bare servo stays a few degrees behind at that speed
TOOTH_DEG = 360 / 25                        # the output shaft's 25 teeth
FAULT_BITS = 1 << 1 | 1 << 2 | 1 << 3 | 1 << 5   # of a servo's status byte: sensor, heat, current, overload. Not the voltage, which a leg's own limit of
                                            # 8.0 V sets on a full battery, nor bit 4, which some tables give as "torque on". What was written is read back anyway
OFFSET_MAX_DEG = TOOTH_DEG / 2 + 1.0        # more than half a tooth from zero: the horn is a tooth off
STILL_DEG = 0.3                             # a joint held on its mark moves less than this over the samples
OFF_MARK_DEG = 1.0                          # (call) since the Enter: further, and the hand has taken it off its mark
SWING_MIN_DEG = 10.0                        # the swing by hand that shows a joint's direction
NOD_DEG = 8.0                               # what a joint turns itself to show the direction that was stored

# Where a hand sets each joint, and which way is positive in the model. The robot is on its stand, its trunk level. "The
# gauge" is the purchase list's angle gauge, zeroed on the flat roof, for the wrist roll on the stand's board; "the thread" is a thread with the 100 g weight on it.
# The faces and their angles are the model's in its zero pose (hollow/tests/test_zero_marks.py). The order: the two joints
# that the gauge reads first, then the yaw, sighted along the forearm laid forward.
ZERO = (
    ("shoulder_pitch", "the upper arm", "forward", "its flat rear face upright (gauge: 90), the gauge on the upper half of the face"),
    ("forearm_pitch", "the forearm", "forward", "its flat rear face, beside the roll servo, upright (gauge: 90), the gauge hanging over at the bottom"),
    ("shoulder_yaw", "the forearm, now lying forward", "to the robot's left",
     "straight ahead over the sheet's centre line, by eye: the thread measures it afterwards"),
    ("forearm_roll", "the gripper", "to the robot's right",
     "straight back over the centre line of the stand's tail shelf, by eye: the thread measures it afterwards"),
    ("wrist_flex", "the gripper", "upward at its tip", "its flat top level along the robot (gauge: 0), the gauge on its middle"),
    ("wrist_roll", "the gripper", "clockwise, seen from behind the robot, its tip pointing at you",
     "its flat top 2.8 degrees higher on the robot's right side (gauge: 2.8)"),
    (config.JAW, "the moving jaw", "open", "closed, tip on tip"),
)
MARK_DEG = {config.JAW: config.JAW_SHUT_DEG}   # where the model has a joint on its mark, if not at zero
BY_THREAD = ("shoulder_yaw", "forearm_roll")
BY_EYE_DEG = 5.0                            # (call) how far off its line one of these may be set by eye
YAW_POSE = {"forearm_pitch": 90.0}          # deg: the forearm laid forward, so that the yaw is measured over the board's front edge

PITCHES = ("shoulder_pitch", "forearm_pitch", "wrist_flex")      # one above the other, all positive the same way

# The second look, once the joint holds itself and both hands are free: a hand that sank while it put the gauge down, a gauge on a tie or a
# rim, a line judged by eye. A zero up to half a tooth off would be stored, and nothing would say so before the pickup misses.
READS = {"shoulder_pitch": 90.0, "forearm_pitch": 90.0, "wrist_flex": 0.0, "wrist_roll": 2.8}      # what the gauge shows on the mark
GIVES_DEG = 4.0                             # (call) more than a sound joint gives under the arm's own weight here, 1.6 at the forearm
STEERS_DEG = 2.5                            # (call) so far a joint turns itself to its mark at the second look: more is another face, or a gauge set to zero elsewhere
AGAIN_DEG = 0.5                             # (call) as near as the gauge, 0.2, and a hand are
YAW_MM, YAW_MIDDLE_MM, FOREARM_MM = 2.1, -0.8, 65.0       # over the board's front edge: a degree, where the forearm's middle is (left +), its width
ROLL_MM = 3.5                               # at the jaw's tips: a degree, to the robot's right


class Refused(RuntimeError):
    """A step that does not go on. Its text says why and what to do."""


# ------------------------------------------------------------------ what a hand does
# With a Japanese keyboard's input method on, y and n come as ｙ and ん, and digits in full width.
KANA = {"あ": "a", "ん": "n", "んn": "n", "の": "no", "いえs": "yes", "いぇs": "yes", "はい": "y", "いいえ": "n"}


def typed(line):
    """What was typed, as the prompts mean it."""
    line = unicodedata.normalize("NFKC", line).strip()
    return KANA.get(line.lower(), line)


class Hands:
    """Says what to do by hand and waits for Enter. Tests replace it with a scripted one."""

    def __init__(self, stream=None, say=print):
        self.stream, self.say = stream or sys.stdin, say
        self.lines, self.thread, self.line = queue.Queue(), None, ""
        if hasattr(self.stream, "reconfigure"):          # half a character, left by a backspace, is no reason to hear nothing more
            self.stream.reconfigure(errors="replace")

    def _start(self):
        if self.thread is None:
            self.thread = threading.Thread(target=self._read, daemon=True)
            self.thread.start()

    def _read(self):
        for line in self.stream:
            self.lines.put(line)
        self.lines.put(None)

    def _take(self, block):
        try:
            line = self.lines.get(block=block)
        except queue.Empty:
            return False
        if line is None:
            self.lines.put(None)
            raise Refused("the terminal closed: start the command again with ssh -t")
        return typed(line)

    def ask(self, text):
        """Say what to do, wait for Enter and return what was typed before it."""
        self._start()
        while not self.lines.empty():           # an Enter typed before the question is not its answer
            self._take(False)
        self.say(text)
        return self._take(True)

    def watch(self, text, sample, wait=time.sleep, period_s=0.02):
        """As ask, calling sample() until Enter comes. Returns the samples."""
        self._start()
        while not self.lines.empty():
            self._take(False)
        self.say(text)
        out = [sample()]
        while True:
            self.line = self._take(False)       # what was typed before the Enter
            if self.line is not False:
                break
            wait(period_s)
            out.append(sample())
        out.append(sample())
        return out


# ------------------------------------------------------------------ prepare
def scan(bus):
    return [i for i in range(0, 253) if bus.ping(i, wait=False)]        # with a wait for late answers it would take ten seconds


def file_registers(directory, servo_id, registers, what="dump"):
    from .servotools import file_record
    return file_record(directory, servo_id, {"id": servo_id, "registers": registers}, what)


def dump(bus, servo_id):
    """Every register of one servo, read one by one."""
    return {name: bus.read_register(servo_id, name) for name in ft.REGISTERS}


def torque_limits():
    path = Path(__file__).resolve().parent / "data" / "torque_limits.json"
    return json.loads(path.read_text(encoding="utf-8"))


def plan(joint, limits):
    """(new ID, registers in the order they are written) for one servo's preparation: an arm's, or a leg's spare."""
    if joint in config.LEG_IDS:
        return config.LEG_IDS[joint], dict(config.NEW_LEG_SERVO)
    limit = (limits["gripper"] if joint == config.JAW else limits["joints"][joint])["torque_limit"]
    table = config.arm_settings(joint, limit, 0, (0, 4095))
    ordered = {"Homing_Offset": 0, "Min_Position_Limit": 0, "Max_Position_Limit": 4095}
    ordered.update({k: v for k, v in table.items() if not k.startswith("_") and k not in ordered})
    return config.ARM_IDS[joint], ordered


def write_checked(bus, servo_id, registers):
    """Write registers so that they last, read each back. Returns {name: (wanted, read)} for those that differ."""
    bus.write_register(servo_id, "Torque_Enable", 0)
    bus.unlock(servo_id)
    try:
        status = {name: bus.write_register(servo_id, name, value) for name, value in registers.items()}
    finally:
        bus.lock(servo_id)
    after = bus.read_registers(servo_id, registers)
    return {n: (v, after[n]) for n, v in registers.items() if after[n] != v or status[n] & FAULT_BITS}


def prepare_one(bus, servo_id, joint, directory, say=print, wait=time.sleep, settle_s=2.0, before=None, wiggle=True):
    """One servo, known to be the only one with this ID: file, ID, table, centre, read back. True when all of it holds."""
    before = dump(bus, servo_id) if before is None else before
    new_id, registers = plan(joint, torque_limits())
    bus.write_register(servo_id, "Torque_Enable", 0)
    if new_id != servo_id:
        bus.unlock(servo_id)
        try:                                   # the answer may come from either ID: confirmed by pings instead
            bus.write_register(servo_id, "ID", new_id)
        except BusError:
            pass
        there, still = bus.ping(new_id), bus.ping(servo_id)
        if not there and not still:                # its power or its plug went just then: that servo forgets nothing
            raise BusError(f"servo {servo_id} did not answer any more as it got its new ID {new_id}")
        if not there or still:
            say(f"the ID did not change to {new_id}")
            return False
    wrong = write_checked(bus, new_id, registers)
    turn_to(bus, new_id, ft.CENTRE, wait)
    wait(settle_s)
    if wiggle:
        for offset in (WIGGLE_DEG, -WIGGLE_DEG, 0.0):
            bus.write_register(new_id, "Goal_Position", ft.rad_to_steps(math.radians(offset)))
            wait(0.6)
    position = bus.read_register(new_id, "Present_Position")
    bus.write_register(new_id, "Torque_Enable", 0)
    after = dump(bus, new_id)
    file_registers(directory, new_id, after, "after")
    for name, (want, got) in wrong.items():
        say(f"  read back {name} = {got}, wanted {want}")
    say(f"centred: position {position} (2048 wanted); torque off")
    ok = not wrong and abs(position - ft.CENTRE) <= 2 and after.get("ID") == new_id
    say("read-back equals the table" if ok else "NOT as the table: see above")
    return ok


def turn_to(bus, servo_id, goal, wait=time.sleep):
    """To a place that may be half a turn away, evenly. On one bare goal it swung at 300 deg/s, and somebody who had left the arm in one piece leaned over it."""
    for again in (True, True, False):
        bus.write_register(servo_id, "Torque_Enable", 0)
        read = bus.read_register(servo_id, "Present_Position") % ft.STEPS_PER_TURN
        here = min(max(read, 20), ft.STEPS_PER_TURN - 20)
        bus.write_register(servo_id, "Goal_Position", here)
        bus.write_register(servo_id, "Torque_Enable", 1)
        n = max(1, math.ceil(abs(goal - here) * 360 / ft.STEPS_PER_TURN / TURN_DEG_S / config.LOOP_S))
        for k in range(1, n + 1):
            asked = round(here + (goal - here) * k / n)
            bus.write_register(servo_id, "Goal_Position", asked)
            wait(config.LOOP_S)
            if (k < 5 or k % 5 == 0) and (short := abs(bus.read_register(servo_id, "Present_Position") - asked) * 360 / ft.STEPS_PER_TURN) > LAGS_DEG:
                bus.write_register(servo_id, "Torque_Enable", 0)
                if again and here != read and k < 5:        # at the turn's end it reads now 0 and now 4095, and set off the long way round: from where it is now, the short one
                    wait(0.2)
                    break
                raise Refused(f"servo {servo_id} stays {short:.0f} degrees behind as it turns: something hangs on its shaft or holds it. Press the stop, take everything off its shaft, then run the same command again; what was done stays done. "
                              "If nothing was on it and it says so again, turn the shaft by hand with the stop pressed: one that binds, slips or runs free is broken, and another servo takes its place")
        else:
            return


def cuts_the_supply(bus, ids, hands, wait, reconnect=None):
    """Before anything heavier than a bare servo moves: a stop that is not in the supply's lead stops nothing, and all the rest looks the same.
    Some boards go away from the PC with their supply. Those come back with it, and one whose USB cable is out does not."""
    still = []
    for again in ("", "It was not to be told. Push the USB cable of the arm's board home, and press the stop until it stays down. "):
        hands.ask(f"{again}Press the stop and leave it pressed, nothing unplugged yet, then press Enter: it is tried now whether it cuts the supply.")
        wait(1.0)
        if still is None:
            _anew(reconnect)
        still = heard(bus, ids)
        if still == []:
            return
    if still:
        raise Refused(NOT_IN_LINE.format(", ".join(map(str, still))))
    hands.ask("Release the stop, still nothing unplugged, then press Enter: it is seen whether the board comes back with its supply.")
    back = _back(bus, ids, wait, reconnect)
    if back != list(ids):
        hands.ask("Nothing came back. " + ("Turn the stop's button until it springs out" if back == [] else "Turn the stop's button until it springs out, and push the board's USB cable home at both ends") + ", then press Enter.")
        back = _back(bus, ids, wait, reconnect)
    if back != list(ids):
        raise Refused("with the stop released the servo does not answer, so whether the stop cuts the supply is not known. Press the stop, push the plugs of the stop, the supply and the servo home, then run the same command again" if back == [] else
                      "the arm's board does not answer, so whether the stop cuts the supply is not known. Push the board's USB cable home at both ends, then run the same command again")
    for again in ("It is back. ", "The servo still answers: the stop is not pressed yet. "):          # a cable that came home at the third step looks like a board that did
        hands.ask(f"{again}Press the stop again and leave it pressed, then press Enter.")
        wait(1.0)
        if not (still := heard(bus, ids)):
            return
    raise Refused(NOT_IN_LINE.format(", ".join(map(str, still))))


def _back(bus, ids, wait, reconnect):
    """heard(), for a board that the PC may need some seconds to find again."""
    for _ in range(LOOKS):
        wait(1.0)
        _anew(reconnect)
        if (answer := heard(bus, ids)) == list(ids):
            break
    return answer


def _found(bus, reconnect, wait, last=True):
    """scan(), through the port opened anew. A board that went away with its supply is not there again at once, and not at all while the stop is still pressed.
    last: whether that ends the command; else nothing is found, and the person is asked to see to it."""
    if reconnect is None:
        return scan(bus)
    for left in reversed(range(LOOKS)):
        try:
            return scan(reconnect())
        except (PortError, OSError):
            if not left and last:
                raise
            wait(1.0)
    return []


def _anew(reconnect):
    try:
        if reconnect is not None:
            reconnect()
    except (BusError, OSError):
        pass


def heard(bus, ids):
    """Which of these answer, or None where the board itself does not: that says nothing of them."""
    try:
        return [i for i in ids if bus.ping(i)]
    except (BusError, OSError):
        return None


def turn_again(bus, servo_id, wait=time.sleep):
    """Once more a little both ways, for a person who looked at the screen."""
    bus.write_register(servo_id, "Torque_Enable", 1)
    for offset in (WIGGLE_DEG, -WIGGLE_DEG, 0.0):
        bus.write_register(servo_id, "Goal_Position", ft.rad_to_steps(math.radians(offset)))
        wait(0.6)
    bus.write_register(servo_id, "Torque_Enable", 0)


def chain_of(found):
    """{joint: ID answering} when `found` is the follower's six, each once, on its old or its new ID; else None."""
    chain = {}
    for joint, old in FOLLOWER_IDS.items():
        at = [i for i in (old, config.ARM_IDS[joint]) if i in found]
        if len(at) != 1:
            return None
        chain[joint] = at[0]
    return chain if len(found) == len(chain) else None


def _supply(bus, ids):
    problem = config.supply_problem([bus.read_register(i, "Present_Voltage") / 10 for i in ids])
    if problem:
        raise Refused(problem)


def prepare_spare(bus, directory, joint, hands, say=print, wait=time.sleep, reconnect=None):
    """One servo in place of a dead one, of the arm or of a leg: its ID, its settings and its middle. True when read back so."""
    ids, joint = config.ARM_IDS | config.LEG_IDS, {"elbow": "forearm_pitch"}.get(joint, joint)
    if joint not in ids:
        raise Refused(f"no joint {joint!r}; one of: {', '.join(ids)}")
    hands.ask(f"The stop pressed, it and the 7.5 V supply on the arm's own board, as for the seven. Plug in only the servo that will be {joint}, nothing on its shaft. "
              "On its label or its bag stands STS3215 with 7.4 V, and C001 if it names a type: C044 and C046 are 7.4 V too, and too weak. "
              "Then put the supply's mains plug in and release the stop, then press Enter.")
    if reconnect is not None:
        reconnect()
    servo_id = _alone(bus, joint, scan(bus))
    if joint in config.LEG_IDS and servo_id in config.ARM_IDS.values():
        raise Refused(f"this servo was prepared for the arm (ID {servo_id}), with the arm's limits: a leg takes one of the head's old ones, or a new one")
    if servo_id == ids[joint] and hands.ask(f"This servo has the number {servo_id} already. If it is the new one, also where this command was cut off before, press Enter. If it is the one that came out of the robot, or nobody knows, type n and Enter.").lower().startswith("n"):
        raise Refused(f"the old servo {servo_id} is not to go in again: the stop pressed, take it off, cross its number out and plug in the new one")
    _supply(bus, [servo_id])
    _kind(bus, [servo_id], hands)
    say(f"\n{joint}{ELBOW * (joint == 'forearm_pitch')}: ID {servo_id} -> {ids[joint]}. The servo turns now, to its middle and a little both ways.")
    before = dump(bus, servo_id)
    say(f"filed before writing anything: {file_registers(directory, servo_id, before)}")
    if not prepare_one(bus, servo_id, joint, directory, say, wait, before=before):
        raise Refused(f"{joint} is not as the table: see above. Run the same command again")
    if joint in config.LEG_IDS:
        _as_a_leg(bus, joint, ids[joint], before, say, wait)
    say(f"Write {ids[joint]} on it. The stop pressed, the supply's mains plug pulled. No shaft is turned by hand until its horn is on. " + (
        "It stands now as this joint does with the robot on its stand and both soles in their outlines. Hold the leg so, and the horn goes on the tooth that fits best. MAINTENANCE.md, Changing a servo, says how. " +
        ("Then stage 1, for the foot switches were unplugged, and those after it: stage 3 stores the rest as its zero." if joint.endswith(("hip_yaw", "hip_roll")) else "Then stage 2, for the arm was off, and stage 3, which stores the rest as its zero, and those after it." if joint.endswith("hip_pitch") else "Then stage 3, which stores the rest as its zero, and those after it.")
        if joint in config.LEG_IDS else "Its horn as hollow/BUILD.md, Indexing the horns, says, and the way in as MAINTENANCE.md, Changing a servo. " +
        ("Then stage 1, for the foot switches were unplugged, stage 2, which finds its zero, and those after it." if joint == "shoulder_yaw" else "Then stage 2, which finds its zero, stage 3 and those after it.")))
    return True


def _as_a_leg(bus, joint, servo_id, before, say, wait):
    """A leg's servo keeps its own torque limits, but not another robot's lower ones, such as LeRobot's for a gripper. And it ends where its joint stands on
    the stand: the horn's teeth are 14.4 degrees apart, the twin stands bent there, and a horn put on at the servo's middle beside it was up to five teeth off."""
    full = {"Max_Torque_Limit": 1000, "Torque_Limit": 1000, "Protection_Current": 500, "Overload_Torque": 80}            # the last two as the makers' table has them for a new one
    if any(before.get(n, full[n]) < full[n] for n in ("Max_Torque_Limit", "Overload_Torque")):
        say(f"it was set up weaker for something else ({', '.join(f'{n} {before.get(n)}' for n in full)}): set to a new one's values")
        if wrong := write_checked(bus, servo_id, full):
            raise Refused(f"{joint} did not take them ({wrong}). Run the same command again")
    from . import library
    goal = ft.rad_to_steps(float(library.load()[0]["study"].hub[config.STUDY_LEGS.index(joint)]))
    turn_to(bus, servo_id, goal, wait)
    wait(1.5)
    there = bus.read_register(servo_id, "Present_Position")
    bus.write_register(servo_id, "Torque_Enable", 0)
    if there is None or not abs(there - goal) <= 5:
        raise Refused(f"{joint} did not turn to the place that it has on the stand ({there}, {goal} wanted). Run the same command again")


def _kind(bus, ids, hands):
    """A servo of the 12 V kind turns at 7.5 V too, only weaker, and nothing before stage 2 would show it. Two of them read 14.0 V as
    their own highest supply (github.com/commanderfun/STS3215, REGISTER_REFERENCE.md); one builder
    found 8.0 V in the 7.4 V kind. So the label decides, before the table is written over the reading."""
    high = {i: bus.read_register(i, "Max_Voltage_Limit") / 10 for i in ids}
    if max(high.values()) >= 12.0:
        typed = hands.ask(f"The servo with ID {', '.join(str(i) for i, v in high.items() if v >= 12.0)} allows itself {max(high.values()):.1f} V, as the 12 V kind does, which is too weak at this robot's voltage. "
                          "Look at the label on its case or on its bag. It has to be STS3215 with 7.4 V (C001). If it says so, press Enter. If it says 12 V, type n and Enter.")
        if typed:
            raise Refused("a servo of the 12 V kind is too weak here: press the stop, take it off and send it back, and run the same command again with one of the 7.4 V kind")


OTHER_RATES = (500_000, 250_000, 128_000, 115_200, 76_800, 57_600, 38_400)       # the servo's own, besides 1,000,000


def _another_rate(bus):
    """The rate at which a servo answers that is silent at ours, or None: one that was set up for something else."""
    port, usual, byte_s = bus.port, getattr(bus.port, "baudrate", None), bus.byte_s
    if usual is None:
        return None
    try:
        for rate in OTHER_RATES:
            try:
                port.baudrate = rate
            except (ValueError, OSError):        # not every board and driver can
                continue
            bus.byte_s = 10 / rate
            if any(bus.ping(i, wait=False) for i in range(21)):       # new ones have 1, and a robot counts its own from there
                return rate
    finally:
        port.baudrate, bus.byte_s = usual, byte_s
    return None


def _alone(bus, joint, found):
    """The one servo on the bus, if it may become `joint`."""
    rate = None if found else _another_rate(bus)
    if rate is not None:
        raise Refused(f"a servo answers at {rate} baud, and this robot's bus runs at 1000000: it was set up for something else. Start a session on this repository, and show it this line")
    if not found:
        raise Refused("no servo answers. Press the stop, push the one servo's plug home at both ends, and see that the supply is on. "
                      "Then run the same command again. Two servos on one ID look like none too: leave only one plugged in")
    if len(found) != 1:
        raise Refused(f"one servo wanted, {len(found)} IDs answer: {found}. Two servos on one ID also look like none or "
                      "a wrong one: leave only one plugged in")
    taken = {i: n for n, i in (config.ARM_IDS | config.LEG_IDS).items() if n != joint}
    if found[0] in taken:
        raise Refused(f"this servo is already prepared as {taken[found[0]]} (ID {found[0]}): plug in the one for {joint}")
    return found[0]


LOOKS = 5                                 # seconds that a board gets to show itself on the USB again
NOT_IN_LINE = ("the stop is pressed, and servo {} still answers: it does not cut the supply. Pull the supply's mains plug. The short adapter with the stop goes between the 7.5 V supply and the arm's board "
               "(WIRING.md, Power for stage 2). Then run the same command again")
ELBOW = " (the elbow)"                    # as hollow/BUILD.md calls it


def prepare(bus, directory, hands, say=print, wait=time.sleep, reconnect=None):
    """All seven. Returns the joints prepared, in order. Raises Refused at the first that is not as the table.

    reconnect: called after each change of plugs, for a board whose serial port went away with its supply."""
    done, firmware = [], {}

    def one(joint, servo_id, last):
        say(f"\n{joint}{ELBOW * (joint == 'forearm_pitch')}: ID {servo_id} -> {config.ARM_IDS[joint]}. One servo turns now, to its middle and a little both ways.")
        before = dump(bus, servo_id)
        firmware[joint] = before["Firmware_Major_Version"], before["Firmware_Minor_Version"]
        say(f"filed before writing anything: {file_registers(directory, servo_id, before)}")
        if not prepare_one(bus, servo_id, joint, directory, say, wait, before=before):
            raise Refused(f"{joint} is not as the table: see above. Press the stop, push every servo's plug home at both ends, then run the same command again; what was done stays done. Twice at the same servo: it does not keep its settings, and another one takes its place")
        done.append(joint)
        if not last:
            while hands.ask(f"Write {config.ARM_IDS[joint]} on the servo that just turned ({joint}). Then press Enter. If you did not see which it was, type a and Enter: it turns once more.").strip():
                wait(1.0)                                # the eyes back on the servos
                turn_again(bus, config.ARM_IDS[joint], wait)
        else:
            say(f"Write {config.ARM_IDS[joint]} on the servo that just turned ({joint}).")

    # the new one first, alone: a supply lead with + and - turned round then ends one servo, not seven
    hands.ask("Servos out of any arm, nothing on their shafts. On each one's label or bag stands STS3215 with 7.4 V, and C001 if it names a type: C044 and C046 are too weak. "
              "The board on dry wood or card, no wire end, screw or tool under or beside it. The stop between the supply and the board pressed: plug in only the new "
              "seventh servo, the one that was in no arm, so that a fault in the supply's lead meets one servo and not seven. Then put the supply's mains plug in "
              "and release the stop, then press Enter. It is the first power through your own wiring: if the servo or the board gets hot, smells or smokes, press the stop and pull the mains plug.")
    found = _found(bus, reconnect, wait, last=False)
    if not found:                               # mostly the stop, still pressed: that is no reason to begin again
        hands.ask("The servo does not answer. Press the stop, push the plug home at both ends, and see that the supply is on. Then release the stop and press Enter.")
        found = _found(bus, reconnect, wait)
    servo_id = _alone(bus, NEW_JOINT, found)
    if servo_id in FOLLOWER_IDS.values() and servo_id != 1:      # a new one answers on 1. Taken here, two would end as the seventh
        raise Refused(f"this servo has the follower's ID {servo_id}: it is one of its six. Press the stop, plug in the new one, that was in no arm, and run the same command again")
    _supply(bus, [servo_id])
    _kind(bus, [servo_id], hands)
    one(NEW_JOINT, servo_id, last=True)
    cuts_the_supply(bus, [config.ARM_IDS[NEW_JOINT]], hands, wait, reconnect)
    hands.ask("Take that servo off, the stop still pressed, and plug the follower's six servos in one chain into the board. Lay them in a row, their shafts up, a flag of tape on each shaft: one after the other turns, and you write its number on it. Release the stop, then press Enter.")
    found = _found(bus, reconnect, wait, last=False)
    if not found:                               # seven servos one by one would be a poor way to find the stop still pressed
        hands.ask("No servo answers. Press the stop, push each plug of the chain home, and see that the supply is on. Then release the stop and press Enter.")
        found = _found(bus, reconnect, wait)
    chain = chain_of(found)
    if chain:
        _supply(bus, chain.values())
        _kind(bus, chain.values(), hands)
        say("the follower's six answer, each on its own ID")
        for k, (joint, servo_id) in enumerate(chain.items()):
            one(joint, servo_id, last=k == len(chain) - 1)
        rest = []
    else:
        say(f"answering: {found or 'none'}. The follower's six should answer on 1 to 6, each on its own: two servos with one "
            "ID hide each other. So one at a time.")
        rest = [j for j in config.ARM_IDS if j != NEW_JOINT]
    for k, joint in enumerate(rest):
        hands.ask(f"Press the stop, plug in only the servo that will be {joint}, release the stop, then press Enter.")
        servo_id = _alone(bus, joint, _found(bus, reconnect, wait))
        _supply(bus, [servo_id])
        _kind(bus, [servo_id], hands)
        one(joint, servo_id, last=k == len(rest) - 1)
    kinds = {joint: firmware[joint] for joint in done}
    if len(set(kinds.values())) > 1:             # LeRobot refuses to run such a chain: some of their versions have not understood each other
        say("the servos' own programs differ: " + ", ".join(f"{j} {a}.{b}" for j, (a, b) in kinds.items()) + ". That may be harmless. If stage 2 finds answers missing with every plug home, show these lines to a session")
    say(f"\nall {len(done)} arm servos are ready: press the stop, and pull the supply's mains plug")
    return done


# ------------------------------------------------------------------ legs
def legs(bus, directory, write, say=print):
    """The legs' return delay (config.leg_settings), everything else left as it is. True when read back so."""
    ids = list(config.LEG_IDS.values())
    silent = [i for i in ids if not bus.ping(i)]
    if silent:
        raise Refused(f"leg servos not answering: {silent}; nothing written")
    before = {i: dump(bus, i) for i in ids}
    on = [i for i in ids if before[i]["Torque_Enable"]]
    if on:
        raise Refused(f"torque is on at {on}: nothing written. Switch it off first (off --servos legs --supported)")
    for i in ids:
        file_registers(directory, i, before[i])
    say(f"filed: every register of the ten leg servos, in {directory}")
    todo = {i: {n: v for n, v in config.leg_settings().items() if before[i][n] != v} for i in ids}
    todo = {i: v for i, v in todo.items() if v}
    for i, registers in todo.items():
        say(f"  {i}: " + ", ".join(f"{n} {before[i][n]} -> {v}" for n, v in registers.items()))
    if not todo:
        say("the legs already hold these settings; nothing to write")
        return True
    if not write:
        say("nothing written (add --write)")
        return True
    ok = True
    live = {"Present_Position", "Present_Velocity", "Present_Load", "Present_Voltage", "Present_Temperature",
            "Present_Current", "Status", "Moving"}
    for i, registers in todo.items():
        wrong = write_checked(bus, i, registers)
        after = dump(bus, i)
        file_registers(directory, i, after, "after")
        changed = {n for n in after if after[n] != before[i][n]} - set(registers) - live - {"Lock"}
        if wrong or changed:
            ok = False
            say(f"  {i}: NOT as asked: {wrong or ''} {('changed too: ' + ', '.join(sorted(changed))) if changed else ''}")
    say("read back: the return delay as asked, every other setting as it was" if ok else "stop: see above")
    return ok


# ------------------------------------------------------------------ duck_config.json
def load_config(path):
    path = Path(path).expanduser()
    if not path.exists():
        return {}
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise Refused(f"{path} does not hold a settings object; nothing written")
    return data


def merge_config(path, **keys):
    """Put keys into the file, keeping all others. The file as first found is kept beside it; the write is whole or not at all."""
    path = Path(path).expanduser()
    data = load_config(path)
    first = path.with_name(path.name + ".before_arm")
    if path.exists() and not first.exists():
        first.write_bytes(path.read_bytes())
    data.update(keys)
    draft = path.with_name(path.name + ".new")
    with open(draft, "w", encoding="utf-8") as stream:
        stream.write(json.dumps(data, indent=2, allow_nan=False) + "\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(draft, path)
    return data


# ------------------------------------------------------------------ offsets
def _all_hold(bus):
    """A servo that let go or started anew leaves its joint to the hand, and the next marks are set on an arm that has moved."""
    ids = list(config.ARM_IDS.values())
    on = bus.read_each(ids, "Torque_Enable")
    loose = [i for i in ids if not on.get(i)]
    if loose:
        raise Refused(f"no torque in servo {loose[0]}" if loose[0] in on else f"arm servos not answering: {[i for i in ids if i not in on]}")


def _all_seven(bus):
    ids = list(config.ARM_IDS.values())
    state, missing, _ = bus.read_twice(ids)
    if missing:
        raise Refused(f"arm servos not answering: {missing}")
    problem = config.supply_problem([s["voltage"] for s in state.values()])
    if problem:
        raise Refused(problem)
    return state


def _glide(bus, servo_id, start, goal, wait, speed_deg_s=30.0):
    """Move one servo's goal evenly from start to goal, both in steps."""
    n = max(1, math.ceil(abs(goal - start) * 360 / ft.STEPS_PER_TURN / speed_deg_s / config.LOOP_S))
    for k in range(1, n + 1):
        bus.write_register(servo_id, "Goal_Position", round(start + (goal - start) * k / n))
        wait(config.LOOP_S)
    wait(0.5)


def direction(samples, final):
    """+1 or -1: the way (in servo steps) the hand swung the joint before it set it on `final`; None if not clear."""
    deg = [(s - final) * 360 / ft.STEPS_PER_TURN for s in samples]
    up, down = max(0.0, max(deg)), max(0.0, -min(deg))
    if max(up, down) < SWING_MIN_DEG or min(up, down) > max(up, down) / 2:
        return None
    return 1 if up > down else -1


def _nods(bus, joint, positive, zero, sign, hands, wait):
    """The joint turns itself its positive way and back, and a person says whether that was it. One swing by hand settles the
    direction, and a hand can swing the wrong way: a joint taken the wrong way round would pass every check of a load or an
    error, which are the same mirrored, and then reach to the other side."""
    i = config.ARM_IDS[joint]
    hands.ask(f"Hands off: on Enter {joint} turns itself {NOD_DEG:g} degrees and back. Watch which way it goes first.")
    out = zero + round(sign * NOD_DEG * ft.STEPS_PER_TURN / 360)
    _glide(bus, i, zero, out, wait)
    _glide(bus, i, out, zero, wait)
    return _yes(hands, f"Did it go first {positive}? Type y or n, then press Enter.")


def _gap(bus, i, mark, zero, hands, wait):
    """The jaw goes from its mark to its zero, and a ruler says whether that is where the model has it."""
    hands.ask("Hands off: on Enter the jaw opens a little.")
    _glide(bus, i, mark, zero, wait)
    return _yes(hands, "Hold a ruler to the gripper's two tips. Are they 14.5 to 17 mm apart where they are closest? Type y or n, then press Enter.")


AS_DIGITS = str.maketrans(",\u3002\uff61\u2212\u30fc\u2010\u2013", "...----")    # a comma, a Japanese keyboard's full stops, and what stands for a minus


def _number(hands, text):
    for _ in range(5):
        try:
            value = float(re.sub(r"\s*(\u00b0|deg|degrees|mm)$", "", hands.ask(text).translate(AS_DIGITS)))
        except ValueError:
            value = math.nan
        if math.isfinite(value):
            return value
        text = "A number is meant, like 89.8. " + text.removeprefix("A number is meant, like 89.8. ")
    raise Refused("no number was typed, five times over: have the gauge, the thread and the ruler at hand and start the same command again")


def _thread(joint, hands, say):
    """How far the joint is from its mark by the plumb line, deg, its positive way."""
    if joint == "forearm_roll":
        return _number(hands, "Hold the thread with the weight over the middle of the closed jaw's tips. How many mm to the robot's right of the tail shelf's centre line does it hang? "
                              "To its left with a minus, on the line 0. Type it, then press Enter.") / ROLL_MM
    for _ in range(5):
        left, right = (_number(hands, f"Hold the thread with the weight against the forearm's {side} side (the robot's {side}), over the front edge of the stand's board. How many mm from the A3 sheet's centre line does it hang? "
                                      "Type it, then press Enter.") for side in ("left", "right"))
        if abs(left + right - FOREARM_MM) <= 4.0:
            return ((left - right) / 2 - YAW_MIDDLE_MM) / YAW_MM
        say(f"the two make {left + right:g} mm, and the forearm is {FOREARM_MM:g} wide there: measure both again")
    raise Refused(f"the forearm's two sides do not make {FOREARM_MM:g} mm, five times over: see that the thread hangs free along the forearm's own sides, then start the same command again")


def _as_held(bus, stood, wait):
    """The joints back where they stood while a hand held them on the mark: let go, they give under their load, and the gauge would show that."""
    ids, goal, near = list(stood), dict(stood), 2
    for _ in range(12):
        now = {i: bus.read_register(i, "Present_Position") for i in ids}
        if all(abs(now[i] - stood[i]) <= near for i in ids):
            return
        for i in ids:
            goal[i] += max(-6, min(6, stood[i] - now[i]))
            if abs(goal[i] - stood[i]) * 360 / ft.STEPS_PER_TURN > GIVES_DEG:
                raise Refused(f"servo {i} does not hold its place: it stands {abs(now[i] - stood[i]) * 360 / ft.STEPS_PER_TURN:.1f} deg off. Support the arm, press the stop, and look "
                              "whether something pulls at it. Then the same command again")
            bus.write_register(i, "Goal_Position", goal[i])
        wait(0.3)


def _second_look(bus, joint, sign, zero, stood, hands, wait, say):
    """The mark measured with both hands free. stood: where every joint of the arm stood when the mark was read, steps. Returns the zero in steps,
    by the thread moved to where it belongs, or None: once more by hand."""
    i = config.ARM_IDS[joint]
    if joint in READS:
        goals = {n: bus.read_register(n, "Goal_Position") for n in stood}
        _as_held(bus, stood, wait)
        way, last, found = 1, None, None
        for turns in range(4):
            read = _number(hands, f"Hands off: {joint} holds itself. Lay the gauge on that face once more, no cable or tie under it and its display to the side it faced when it was set to zero. "
                                  "Type what it reads, then press Enter.")
            off = abs(abs(read) - READS[joint])
            if joint == "wrist_roll" and not _yes(hands, "Is the robot's right side of that face the higher one? Type y or n, then press Enter."):
                say("then it leans the wrong way: once more")
                break
            if off <= AGAIN_DEG and turns:               # the hand's mark and this gauge did not agree: which of them was off, only a gauge set anew says
                read = _number(hands, "By that reading it stands on its mark. To be sure, set the gauge to zero anew where you set it before, then lay it on the same face again, nothing under it. Type what it reads, then press Enter.")
                off = abs(abs(read) - READS[joint])
                if off > AGAIN_DEG:
                    say(f"then the gauge was off before: {off:.1f} deg from {READS[joint]:g} now. Once more")
                    break
            if off <= AGAIN_DEG:
                found = zero if turns == 0 else int(np.median([bus.read_register(i, "Present_Position") for _ in range(10)]))
                break
            # A hand that holds a joint on its mark and presses Enter too is off by a degree now and then. The joint goes there by itself, and as the gauge
            # does not say to which side it leans, the first turn may be the wrong one: then it reads twice as much. Anything else is no turn that the gauge saw
            if off > STEERS_DEG * (1 if last is None else 2) or turns == 3 or last is not None and AGAIN_DEG < abs(off - 2 * last) and off > max(last / 2, AGAIN_DEG + 0.3):
                say(f"that is {off:.1f} deg from {READS[joint]:g}: once more")
                break
            way = -way if last is not None and off > last else way
            here = bus.read_register(i, "Goal_Position")
            goal, last = here + way * round(off * ft.STEPS_PER_TURN / 360), off
            hands.ask(f"That is {off:.1f} deg from {READS[joint]:g}. Gauge and hands away: on Enter {joint} turns itself by so much. If the gauge then reads twice as far off, that was the wrong way, and it goes back.")
            _glide(bus, i, here, goal, wait)
        now = {n: bus.read_register(n, "Goal_Position") for n in goals}
        if found is not None and turns:
            goals[i] = found
        if now != goals:                                 # as before: the next joint is marked against them
            hands.ask("Gauge and hands away: on Enter the arm settles back by a degree or two.")
            for k in range(1, 26):
                for n, at in goals.items():
                    bus.write_register(n, "Goal_Position", round(now[n] + (at - now[n]) * k / 25))
                wait(config.LOOP_S)
        return found
    say(f"Hands off: {joint} holds itself.")
    for turns in range(4):
        off = _thread(joint, hands, say)
        if abs(off) <= AGAIN_DEG:                        # where it stands, not where it was sent: the gears' friction leaves up to half a degree between them
            return int(np.median([bus.read_register(i, "Present_Position") for _ in range(10)]))
        goal = zero - round(sign * off * ft.STEPS_PER_TURN / 360)
        if abs(math.degrees(ft.steps_to_rad(goal))) > OFFSET_MAX_DEG:
            raise _tooth(joint, ft.steps_to_rad(goal))
        if turns < 3:
            hands.ask(f"That is {off:+.1f} deg off. Hands and thread away: on Enter {joint} turns itself there.")
            _glide(bus, i, zero, goal, wait)
            zero = goal
    say("the thread does not come to its line: once more")
    return None


def _yes(hands, text):
    while True:
        said = hands.ask(text).lower()
        if said in ("y", "yes", "n", "no"):
            return said[0] == "y"


def _hold(bus, ids, wait):
    from .servotools import turn_on
    try:
        turn_on(bus, ids, wait=wait)
    except RuntimeError as exc:
        raise BusError(str(exc)) from None


def _leans(joint, stood, signs, offs):
    """How far the joints under this one lean its link by themselves, rad: held servos give one to two degrees under the arm's weight."""
    under = PITCHES[:PITCHES.index(joint)] if joint in PITCHES else ()
    return sum(signs[j] * (ft.steps_to_rad(stood[config.ARM_IDS[j]]) - offs[j]) for j in under if j in signs and j in offs)


def teeth(degrees):
    n = max(1, round(abs(degrees) / TOOTH_DEG)) if math.isfinite(degrees) else 1
    return "a tooth" if n == 1 else f"{n} teeth"


def _tooth(joint, offset):
    return Refused(f"{joint} sits {math.degrees(offset):+.1f} deg from its servo's middle, more than half a tooth "
                   f"({TOOTH_DEG / 2:.1f}): its horn is {teeth(math.degrees(offset))} off. Support the arm, switch off, index that horn again "
                   "(hollow/BUILD.md), then run offsets again")


def offsets(bus, path, hands, joints=None, say=print, wait=time.sleep):
    """Each joint's zero and direction. The arm holds itself; only the joint in hand is free. Returns (signs, offsets)."""
    if joints and set(joints) - set(config.ARM_IDS):
        raise Refused(f"no arm joint {sorted(set(joints) - set(config.ARM_IDS))}")
    _all_seven(bus)
    saved = load_config(path)
    signs, offs = dict(saved.get("arm_signs") or {}), dict(saved.get("arm_offsets") or {})
    hands.ask("First set the angle gauge to zero on the flat roof, along the robot, front to back, between the parking pad and the cord, the stop's plug laid aside: nothing may lie under it. Then stand the arm up in its zero pose (hollow/BUILD.md): upper arm and forearm "
              "upright, the gripper level and pointing back over the tail, the jaw closed. Hold the arm, press Enter, and keep holding until this says hands off.")
    _hold(bus, list(config.ARM_IDS.values()), wait)
    wait(0.5)
    say("the arm holds itself: hands off")
    for joint, part, positive, mark in ZERO:
        if joints and joint not in joints:
            continue
        i = config.ARM_IDS[joint]
        posed = []
        for other, degrees in (YAW_POSE if joint == "shoulder_yaw" else {}).items():
            if other not in signs or other not in offs:
                raise Refused(f"{joint} needs {other}'s zero first")
            hands.ask(f"Hands off: {other.replace('_', ' ')} lays the forearm forward now. Press Enter.")
            home = ft.rad_to_steps(offs[other])
            there = ft.rad_to_steps(signs[other] * math.radians(degrees) + offs[other])
            _glide(bus, config.ARM_IDS[other], home, there, wait)
            posed.append((config.ARM_IDS[other], there, home))
        gaps = looks = 0
        while True:
            if joint == "wrist_roll":                     # the only mark that is read across the robot
                hands.ask("\nSet the gauge to zero anew, this time across the robot, side to side: on the stand's board, beside the post. On the roof it would ride on the hold-down cord, and the wrist would be off by as much.")
            hands.ask(f"\n{joint}: take hold of {part}. On Enter this joint goes free, the others hold.")
            bus.write_register(i, "Torque_Enable", 0)
            path_steps = hands.watch(f"Swing it about 20 degrees {positive}. Swing it back and set it: {mark}. {'Lay the gauge aside, hold' if 'gauge' in mark else 'Hold'} it "
                                     "still and press Enter.", lambda: bus.read_register(i, "Present_Position"), wait)
            held = []                                # until ten readings in a fifth of a second agree: the Enter shakes the other hand too
            for _ in range(150):
                held.append(bus.read_register(i, "Present_Position"))
                if len(held) >= 10 and (max(held[-10:]) - min(held[-10:])) * 360 / ft.STEPS_PER_TURN <= STILL_DEG:
                    break
                wait(0.02)
            zero = int(np.median(held[-10:]))
            stood = {n: zero if n == i else bus.read_register(n, "Present_Position") for n in config.ARM_IDS.values()}
            bus.write_register(i, "Goal_Position", zero)
            bus.write_register(i, "Torque_Enable", 1)
            _all_hold(bus)                           # the mark was set against the other joints
            shake, moved = ((max(held[-10:]) - min(held[-10:])) * 360 / ft.STEPS_PER_TURN, abs(zero - held[0]) * 360 / ft.STEPS_PER_TURN)
            sign = direction(path_steps, zero)
            leans = _leans(joint, stood, signs, offs)     # rad: a face is set upright against the world, and what stands under it gives a little
            offset = ft.steps_to_rad(zero) - (sign or 0) * (math.radians(MARK_DEG.get(joint, 0.0)) - leans)
            if shake > STILL_DEG or moved > OFF_MARK_DEG:
                say(f"it moved {max(shake, moved):.1f} deg while it was read: once more")
            elif sign is None:
                say("the swing was too small or went both ways: once more")
            elif abs(math.degrees(offset)) > OFFSET_MAX_DEG + (BY_EYE_DEG if joint in BY_THREAD else 0.0):
                raise _tooth(joint, offset)              # by eye the mark itself is some degrees off, and the thread looks at it next
            elif not _nods(bus, joint, positive, zero, sign, hands, wait):
                say("then the hand swung it the other way: once more")
            elif joint in MARK_DEG and not _gap(bus, i, zero, ft.rad_to_steps(offset), hands, wait):
                gaps += 1
                if gaps == 3:
                    raise Refused("the gripper's tips do not stand 16 mm apart at its zero, three times over: write down what the ruler says, "
                                  "and start a session on this repository with it")
                say("then its tips did not touch when it was read: once more, and press them together")
            elif joint in MARK_DEG:                   # the jaw has had the ruler
                break
            else:
                zero = _second_look(bus, joint, sign, zero, stood, hands, wait, say)
                if zero is not None:
                    offset = ft.steps_to_rad(zero) + sign * leans
                    if abs(math.degrees(offset)) > OFFSET_MAX_DEG:
                        raise _tooth(joint, offset)
                    break
                looks += 1
                if looks == 3:
                    if joint in BY_THREAD:
                        raise Refused(f"{joint}: the thread did not come to its line, three times over. See that the thread hangs free and still, the ruler lies square to the centre line and "
                                      "nothing pulls at the arm, then start the same command again. If it comes back, write down what the ruler says and start a session on this repository with it")
                    raise Refused(f"{joint}: the second look did not agree with the mark, three times over. Set the gauge to zero anew and see that nothing lies under it, then start the same command "
                                  "again. If it comes back, write down what the gauge reads and start a session on this repository with it")
        signs[joint], offs[joint] = sign, round(offset, 6)
        merge_config(path, arm_signs=signs, arm_offsets=offs)
        say(f"{joint}: zero {math.degrees(offset):+.2f} deg, direction {'+' if sign > 0 else '-'}; stored")
        for other, there, home in posed:
            hands.ask("Hands off: the forearm goes back up. Press Enter.")
            _glide(bus, other, there, home, wait)
    if joints and "shoulder_yaw" in joints and "forearm_roll" not in joints:
        say("the forearm roll's line hangs on the yaw: set that zero again too (--joint forearm_roll)")
    say(f"stored in {Path(path).expanduser()}. The arm still holds itself")
    return signs, offs


# ------------------------------------------------------------------ limits
def limit_steps(joint, sign, offset):
    """(lowest, highest) servo position of one joint: the study's ranges and the build limits, through its zero and direction."""
    if joint == config.JAW:
        low, high = config.JAW_RANGE_DEG
    else:
        low, high = config.ARM_RANGES_DEG[joint]
        b_low, b_high = config.BUILD_LIMITS_DEG.get(joint, (None, None))
        low, high = low if b_low is None else max(low, b_low), high if b_high is None else min(high, b_high)
    ends = sorted(ft.rad_to_steps(sign * math.radians(a) + offset) for a in (low, high))
    if ends[0] < 0 or ends[1] >= ft.STEPS_PER_TURN:
        raise Refused(f"{joint}: its range runs past the servo's turn ({ends}); index its horn again")
    return tuple(ends)


def limits(bus, path, directory, hands=None, say=print, wait=time.sleep):
    """Each arm servo's own angle limits, written when hands is given. True when each is read back as written."""
    from .hwi import validate_calibration
    saved = load_config(path)
    try:
        validate_calibration({k: v for k, v in saved.items() if k != "saturation"}, bench=True)
    except ValueError as exc:
        raise Refused(f"no usable zeros and directions in {path} ({exc}): run offsets first") from None
    ids = list(config.ARM_IDS.values())
    table = {j: limit_steps(j, saved["arm_signs"][j], saved["arm_offsets"][j]) for j in config.ARM_IDS}
    for tries in range(4):
        state = _all_seven(bus)
        outside = [j for j, (low, high) in table.items() if not low <= state[config.ARM_IDS[j]]["position"] <= high]
        if not outside or hands is None or tries == 3 or any(bus.read_register(i, "Torque_Enable") for i in ids):
            break                                        # an arm left limp by a stop lies anywhere, and only a hand can stand it up
        hands.ask(f"The arm lies outside its limits ({', '.join(outside)}). Stand it up in its zero pose: upper arm and forearm upright, the gripper level and "
                  "pointing back over the tail, the jaw closed. Press Enter with the other hand, and keep holding.")
    for joint, ends in table.items():
        say(f"  {config.ARM_IDS[joint]} {joint}: {ends[0]} to {ends[1]}, now at {state[config.ARM_IDS[joint]]['position']}")
    if outside:
        raise Refused(f"outside its own limits now: {', '.join(outside)}. A servo would drive itself back in: set the arm in "
                      "its zero pose first")
    if hands is None:
        say("nothing written (add --write)")
        return True
    if any(bus.read_register(i, "Torque_Enable") for i in ids):
        hands.ask("Each joint goes free for a moment while its limits are written, one after the other; the rest hold. Hold the arm with one hand at the "
                  "forearm, press Enter with the other, and keep holding until this says hands off.")
        held = True
    else:
        held = False
    ok = True
    for joint, ends in table.items():
        i = config.ARM_IDS[joint]
        wrong = write_checked(bus, i, {"Min_Position_Limit": ends[0], "Max_Position_Limit": ends[1]})
        if wrong:
            ok = False
            say(f"  {joint}: NOT as written: {wrong}")
        if held:
            _hold(bus, [i], wait)
    if held:
        say("the arm holds itself again: hands off")
    for i in ids:
        file_registers(directory, i, dump(bus, i), "limits")
    say("every limit read back as written" if ok else "stop: see above")
    return ok


# ------------------------------------------------------------------ figures
STOP_V = 6.6                                # the lowest voltage the arm moves at
MOVE_MIN_DEG = 10.0                         # a joint that moved less gives no figure


def payload_sag(arm, sets):
    """{arm joint: deg} that the payload adds to its error at STOP_V, at most, over the stored motions' ends. Stage 2 runs with
    an empty gripper, and the sag's correction does not know what the gripper holds until the arm rests."""
    from .settle import gravity, stiffness
    arm, most = copy.copy(arm), np.zeros(6)
    for stored in sets.values():
        for motion in stored.library.values():
            q = motion.postures[-1]
            arm.set_stance(q[:10])
            most = np.maximum(most, np.abs(gravity(arm, q[10:], 0.0, arm.payload) - gravity(arm, q[10:])))
    return dict(zip(config.ARM, np.degrees(most / stiffness(STOP_V)).tolist()))


FULL_SHARE = 0.05                       # (call) of a recording's readings that may be full duty: gears that break loose, one or two together


def figures(paths, predicted, torque_limit, payload):
    """The saturation stop's figures from recordings of stage 2. predicted: data/saturation.json.
    torque_limit: {arm joint: its Torque_Limit}. payload: payload_sag(). Returns ({"max_time_s", "max_error_deg"}, lines to say)."""
    margin, floor = predicted["margin"], predicted["floor_deg"]
    goals, worst, share = [], np.zeros(6), np.zeros(6)
    for path in paths:
        silent, running, full_duty, rows = [], deque(maxlen=5), np.zeros(6), 0
        with (gzip.open if str(path).endswith(".gz") else open)(path, "rt", encoding="utf-8") as stream:
            for number, line in enumerate(stream, 1):
                row = json.loads(line)
                if row.get("mode") != "moving" or row.get("arm") is None or row.get("present") is None:
                    continue
                if row.get("missing") or row.get("feedback_fault"):
                    silent.append(number)                # one lost answer is the wire's, and its row tells nothing
                    if len(silent) > 3:
                        raise Refused(f"{path}, lines {silent}: a servo did not answer in this recording; record the motion again")
                    continue
                volts = row.get("voltage")
                if not (isinstance(volts, (int, float)) and volts > 0):
                    raise Refused(f"{path}, line {number}: a reading is not a number (the voltage)")
                arm, present = np.asarray(row["arm"], float), np.asarray(row["present"], float)[10:]
                loads = np.array([abs(row["load"][str(config.ARM_IDS[j])]) / torque_limit[j] for j in config.ARM])
                error = np.degrees(np.abs(arm - present)) * max(1.0, volts / STOP_V)
                if not (np.isfinite(error).all() and np.isfinite(loads).all()):
                    raise Refused(f"{path}, line {number}: a reading is not a number")
                goals.append(arm)
                running.append(loads)                    # the middle one of five: a gear that breaks loose is one reading of full duty, and no limit
                full_duty, rows, worst = full_duty + (loads >= 0.95), rows + 1, np.maximum(worst, error)
                if rows >= running.maxlen:
                    share = np.maximum(share, np.median(running, axis=0))
        if 0 < rows < running.maxlen:                    # too few to tell a spike
            share = np.maximum(share, np.max(running, axis=0))
        share = np.where(full_duty > FULL_SHARE * rows, 1.0, share) if rows else share
    if not goals:
        raise Refused("no moving arm in these recordings: run stored motions with --record first")
    travel = np.degrees(np.ptp(np.array(goals), axis=0))
    still = [j for j, t in zip(config.ARM, travel) if not t >= MOVE_MIN_DEG]
    if still:
        raise Refused(f"not moved by {MOVE_MIN_DEG:.0f} deg in these recordings: {', '.join(still)}. Record motions that move them")
    full = [j for j, s in zip(config.ARM, share) if not s < 0.95]
    if full:
        raise Refused(f"at its torque limit in these recordings: {', '.join(full)}. That is a stop rule, not a figure")
    out, lines, loose = {}, [], []
    for j, e, s in zip(config.ARM, worst, share):
        out[j] = round(max(float(floor), margin * (float(e) + payload[j])), 1)
        before = predicted["joints"][j]["max_error_deg"]
        lines.append(f"  {j}: behind by {e:.1f} deg at most (at {STOP_V} V), stop at {out[j]} (predicted {before}); "
                     f"load {100 * s:.0f} % of its limit")
        if not out[j] <= before:
            loose.append(j)
    if loose:
        raise Refused("\n".join(lines + [f"further behind than predicted: {', '.join(loose)}. Nothing stored: the gains or the load "
                                         "are not as the design has them. Keep the recordings"]))
    return {"max_time_s": predicted["max_time_s"], "max_error_deg": out}, lines
