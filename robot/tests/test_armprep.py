"""prepare, legs, offsets, limits and figures (soduck/armprep.py) and the supply's voltage, on the simulated bus."""

import io
import json
import math

import numpy as np
import pytest

from soduck import arm as armlib
from soduck import armprep, cli, config, library
from soduck import feetech as ft
from soduck.bus import Bus
from soduck.simbus import SimPort, SimServo, World


def args(*argv):
    return cli.parser().parse_args(list(argv))


class Person:
    """Hands that act: each prompt is noted, and `act` may change what is plugged in or where a joint stands."""

    def __init__(self, port, act=lambda text: None, swing=lambda text: []):
        self.port, self.act, self.swing, self.asked = port, act, swing, []

    def ask(self, text):
        self.asked.append(text)
        return self.act(text) or ("y" if "Type y or n" in text else "")

    def watch(self, text, sample, wait=None, period_s=0.02):
        self.asked.append(text)
        out = [sample()]
        for servo_id, steps in self.swing(text):
            self.port.servos[servo_id].true_position = steps
            self.port.servos[servo_id].set("Present_Position", steps)
            out.append(sample())
        return out


class Recorder(SimPort):
    """A bus that notes which servos were turning at once."""

    def __init__(self, servos):
        super().__init__(servos)
        self.together = set()

    def step(self, dt):
        before = {i: s.true_position for i, s in self.servos.items()}
        super().step(dt)
        self.together.add(tuple(sorted(i for i, s in self.servos.items() if abs(s.true_position - before[i]) > 0.5)))


def waiter(port):
    def wait(seconds):
        for _ in range(max(1, round(seconds / 0.02))):
            port.step(0.02)
    return wait


# ------------------------------------------------------------------ prepare
def plugs(port, chain, seventh, singles=None):
    """What a person plugs in at each prompt of prepare."""
    def act(text):
        if "nothing unplugged yet" in text:
            port.servos = {}                         # the stop is pressed
        elif "in one chain" in text:
            port.servos = {s.id: s for s in chain}
        elif "plug in only" in text:
            if singles is not None:
                joint = next(j for j in config.ARM_IDS if j in text or (j == armprep.NEW_JOINT and "new seventh" in text))
                servo = singles[joint]
            else:
                servo = seventh
            port.servos = {servo.id: servo}
    return act


def run_prepare(tmp_path, port, act, *more):
    said, person = [], Person(port, act)
    code = cli.cmd_prepare(args("prepare", "--port", "x", "--dir", str(tmp_path), *more), Bus(port), said.append, person, waiter(port))
    return code, said, person


def test_a_stop_that_is_not_in_the_supplys_lead_ends_the_preparation(tmp_path):
    """The supply's own plug fits the board too, and then all the rest looks the same: the stop would have stopped nothing."""
    chain, seventh, port = [SimServo(i) for i in range(1, 7)], SimServo(1), Recorder([])
    act = plugs(port, chain, seventh)
    code, said, person = run_prepare(tmp_path, port, lambda text: None if "nothing unplugged yet" in text else act(text))
    assert sum("nothing unplugged yet" in t for t in person.asked) == 2                     # Enter may have come before the stop
    assert code == 1 and any("the stop is pressed, and servo 43 still answers" in t and "goes between the 7.5 V supply and the arm's board" in t for t in said), said[-4:]
    assert not any("in one chain" in t for t in person.asked)


@pytest.mark.parametrize("back", [True, False])
def test_the_stops_trial_is_made_again_when_enter_came_early_or_the_board_was_out(tmp_path, back):
    """With the board's USB cable out nobody answers either, and a stop that was in no lead passed for one that works."""
    chain, seventh, port = [SimServo(i) for i in range(1, 7)], SimServo(1), Recorder([])
    act, write, trials = plugs(port, chain, seventh), port.write, []

    def gone(data):
        raise OSError("device gone")

    def hands(text):
        if "nothing unplugged yet" not in text:
            port.write = write
            return act(text)
        trials.append(1)
        port.write = gone if len(trials) == 1 or not back else write
        return None if len(trials) == 1 else act(text)
    code, said, person = run_prepare(tmp_path, port, hands)
    assert len(trials) == 2 and "USB cable" in [t for t in person.asked if "nothing unplugged yet" in t][1]
    assert code == (0 if back else 1) and any("whether the stop cuts the supply is not known" in t for t in said) == (not back), said[-3:]
    assert any("Release the stop, still nothing unplugged" in t for t in person.asked) == (not back)
    trials[:] = []
    port, chain, seventh = Recorder([]), [SimServo(i) for i in range(1, 7)], SimServo(1)
    act = plugs(port, chain, seventh)
    code, said, _ = run_prepare(tmp_path / "early", port, lambda text: trials.append(1) if "nothing unplugged yet" in text and not trials else act(text))
    assert code == 0, said[-3:]


@pytest.mark.parametrize("what, done", [("goes with its supply", True), ("the cable was out", True), ("the cable is broken", False), ("not in line", False), ("not in line, the cable out", False), ("pressed too late", True), ("slow", True), ("left pressed", True), ("left pressed for good", False), ("left pressed for good, the cable late", False)])
def test_a_board_that_goes_away_with_its_supply_and_a_cable_that_was_out(what, done):
    """Each opening of the port is its own: one that broke stays broken. A board that lives off the servos' supply would have ended every preparation."""
    here, slow = {"supply": True, "cable": True}, []

    def opened():
        port = SimPort([SimServo(43)])
        write, was = port.write, here["cable"] and (here["supply"] or what not in goes)
        if what == "slow" and here["supply"] and len(asked) == 3 and len(slow) < 3:             # the PC takes its time to find it again
            slow.append(1)
            was = False
        if not was:
            raise OSError("no such device")

        def through(data):
            nonlocal was
            was = was and here["cable"] and (here["supply"] or what not in goes)
            if not was:
                raise OSError("device gone")
            port.servos[43].mute = not here["supply"]
            return write(data)
        port.write = through
        return Bus(port)
    goes, asked = ("goes with its supply", "slow", "pressed too late", "left pressed", "left pressed for good"), []
    held = {"bus": opened()}

    class Lazy:
        def __getattr__(self, name):
            return getattr(held["bus"], name)

    def ask(text):
        asked.append(text)
        if "Press the stop and leave" in text:
            here["supply"] = what.startswith("not in line")
            here["cable"] = {"the cable was out": len(asked) > 1, "the cable is broken": False, "not in line, the cable out": False, "left pressed for good, the cable late": False}.get(what, True)
        elif "Release the stop" in text:
            here["supply"], here["cable"] = not what.startswith("left pressed"), what != "the cable is broken"
        elif "Nothing came back" in text:
            here["supply"] = not what.startswith("left pressed for good")
        elif "Press the stop again" in text:
            here["supply"] = what.startswith("not in line") or what == "pressed too late" and "It is back" in text
    from types import SimpleNamespace
    trial = lambda: armprep.cuts_the_supply(Lazy(), [43], SimpleNamespace(ask=ask), lambda s: None, lambda: held.update(bus=opened()))  # noqa: E731
    if done:
        trial()
        assert not here["supply"]                                                    # the next prompt takes the servo off with the stop pressed
    else:
        with pytest.raises(armprep.Refused, match={"the cable is broken": "USB cable home", "left pressed for good": "USB cable home", "left pressed for good, the cable late": "the servo does not answer"}.get(what, "still answers")):
            trial()
    assert len(asked) == {"goes with its supply": 4, "slow": 4, "the cable is broken": 4, "not in line, the cable out": 5, "pressed too late": 5, "left pressed": 5, "left pressed for good": 4, "left pressed for good, the cable late": 4}.get(what, 2), asked


def test_a_board_that_is_gone_at_the_chain_since_the_stop_is_still_pressed_gets_its_question(tmp_path, monkeypatch):
    """The command ended there with advice for the USB cable, which was home."""
    from soduck.bus import PortError
    chain, seventh, port, up = [SimServo(i) for i in range(1, 7)], SimServo(1), Recorder([]), [True]
    port.close = lambda: None
    act = plugs(port, chain, seventh)

    def opened(*_):
        if not up[0]:
            raise PortError("the servo board's USB port fails: no such device")
        return Bus(port)
    monkeypatch.setattr(cli, "_bus", opened)

    def hands(text):
        act(text)
        up[0] = "in one chain" not in text
    said, person = [], Person(port, hands)
    code = cli.cmd_prepare(args("prepare", "--port", "x", "--dir", str(tmp_path)), None, said.append, person, waiter(port))
    assert code == 0 and any("No servo answers" in t for t in person.asked), said[-3:]


def test_a_servo_that_something_holds_is_not_called_one_that_forgets_its_settings(tmp_path):
    """It was to have its plugs pushed home, and then to be thrown away."""
    chain, seventh, port = [SimServo(i) for i in range(1, 7)], SimServo(1, position=600), Recorder([])
    real = seventh.step

    def step(dt):
        if seventh.true_position < 1200:
            return real(dt)
        seventh.true_position = 1200
        seventh.set("Present_Position", 1200)
    seventh.step = step
    code, said, _ = run_prepare(tmp_path, port, plugs(port, chain, seventh))
    assert code == 1 and "take everything off its shaft" in " ".join(said) and not any("does not keep its settings" in t for t in said) and "another servo takes its place" in " ".join(said), said[-3:]


def test_a_servo_goes_to_its_middle_slowly_and_one_that_something_holds_lets_go(tmp_path):
    """In an arm that nobody had taken apart a link swung round at 300 degrees a second."""
    class Watched(Recorder):
        def step(self, dt):
            before = {i: s.true_position for i, s in self.servos.items()}
            super().step(dt)
            fastest.append(max((abs(s.true_position - before[i]) * 360 / ft.STEPS_PER_TURN / dt for i, s in self.servos.items() if i in before and abs(before[i] - ft.CENTRE) > 250), default=0.0))      # beyond the little both ways
    fastest, port = [], Watched([])
    chain = [SimServo(i, position=100 if i % 2 else 4000) for i in range(1, 7)]
    code, said, _ = run_prepare(tmp_path, port, plugs(port, chain, SimServo(1, position=3900)))
    assert code == 0 and 30 < max(fastest) < 90, (said[-3:], max(fastest))
    port = Watched([SimServo(43, position=1000)])
    turned = []
    real = port.step
    port.step = lambda dt: (turned.append(1), None if len(turned) > 40 else real(dt))[1]                    # held after 0.8 s
    with pytest.raises(armprep.Refused, match="degrees behind as it turns"):
        armprep.turn_to(Bus(port), 43, ft.CENTRE, waiter(port))
    assert not port.servos[43].get("Torque_Enable")
    fastest[:], port = [], Watched([SimServo(43, position=0)])                                              # at the turn's end, read once from its other side
    bus, seen, turns, was = Bus(port), [], [0.0], port.step

    def step(dt):
        before = port.servos[43].true_position
        was(dt)
        turns[0] += abs(port.servos[43].true_position - before) * 360 / ft.STEPS_PER_TURN
    port.step = step
    read = bus.read_register
    bus.read_register = lambda i, name: 4095 if name == "Present_Position" and not seen and not seen.append(1) else read(i, name)
    armprep.turn_to(bus, 43, ft.CENTRE, waiter(port))                                                       # it was called broken, of a healthy servo, after a swing the long way round
    way = 360 / ft.STEPS_PER_TURN * ft.CENTRE
    assert abs(port.servos[43].true_position - ft.CENTRE) < 60 and turns[0] < way + 20, (port.servos[43].true_position, turns)


def test_prepare_takes_the_seventh_alone_and_then_the_followers_six_in_one_chain(tmp_path):
    chain = [SimServo(i, position=1500 + 100 * i, Max_Temperature_Limit=80, Overload_Torque=25, Unloading_Condition=0,
                      Homing_Offset=5 * i) for i in range(1, 7)]
    seventh = SimServo(1, position=700)
    port = Recorder([])
    code, said, person = run_prepare(tmp_path, port, plugs(port, chain, seventh))
    assert code == 0, said
    assert ["seventh" in t for t in person.asked if "plug" in t.lower() and "nothing unplugged yet" not in t] == [True, False]   # two plug-ins for seven servos, a supply lead turned round meets one
    got = {s.id: s for s in chain + [seventh]}
    assert set(got) == set(config.ARM_IDS.values()) and chain[0].id == 40 and chain[3].id == 44 and seventh.id == 43
    limits = armprep.torque_limits()
    for joint, i in config.ARM_IDS.items():
        servo = got[i]
        assert servo.get("Lock") == 1, joint                                       # or every later write would wear the EEPROM
        servo.power_cycle()                                                        # saved, not only in effect
        _, table = armprep.plan(joint, limits)
        assert {n: servo.get(n) for n in table} == table, joint
        assert servo.get("Present_Position") == ft.CENTRE and servo.get("Torque_Enable") == 0
    assert got[41].get("Max_Temperature_Limit") == 70 and got[41].get("Unloading_Condition") == 44
    assert got[46].get("Protection_Current") == 250 and got[41].get("Protection_Current") == 500
    assert max(len(t) for t in port.together) == 1                                 # one servo turned at a time
    assert len(list(tmp_path.glob("*_dump_*.json"))) == 7 and len(list(tmp_path.glob("*_after_*.json"))) == 7


@pytest.mark.parametrize("typed", ["a", "あ", "aa"])
def test_a_servo_that_nobody_saw_turn_turns_once_more(tmp_path, typed):
    """Six alike lie on the table, and one shaft turns for some seconds while the person reads the screen: a guess builds two of them into each other's joints."""
    chain, port, turned = [SimServo(i) for i in range(1, 7)], Recorder([]), []
    act = plugs(port, chain, SimServo(1))

    def person(text):
        act(text)
        if "Write 42 on the servo" in text and len(turned) < 2:
            assert "If you did not see which it was, type a" in text
            turned.append(len(port.together))
            port.together.clear()
            return typed
        if len(turned) == 2 and "Write 42" in text:
            turned.append(set(port.together))
        return None
    code, said, _ = run_prepare(tmp_path, port, person)
    assert code == 0 and turned[2] >= {(42,)} and turned[2] <= {(), (42,)}, turned
    assert all(s.get("Torque_Enable") == 0 and s.get("Present_Position") == ft.CENTRE for s in chain)


def test_prepare_goes_on_after_it_stopped_half_way(tmp_path):
    chain = [SimServo(i) for i in (40, 41, 3, 4, 5, 6)]
    seventh = SimServo(1)
    port = Recorder([])
    code, said, _ = run_prepare(tmp_path, port, plugs(port, chain, seventh))
    assert code == 0 and sorted(s.id for s in chain) == [40, 41, 42, 44, 45, 46]


@pytest.mark.parametrize("how", ["the power", "the USB cable", "Ctrl-C"])
def test_prepare_finishes_after_it_was_cut_off_anywhere(tmp_path, how):
    """The same command again: every servo has its ID and its table, whichever message was the last. All 2061 were tried once, with each of the three, on 2026-12-26."""
    limits = armprep.torque_limits()
    for at in range(5, 2060, 137):
        chain, seventh = [SimServo(i, position=1500 + 100 * i, Max_Temperature_Limit=80, Homing_Offset=5 * i) for i in range(1, 7)], SimServo(1, position=700)
        every, port, sent = [*chain, seventh], Recorder([]), [0]
        write = port.write

        def cut(data):
            sent[0] += 1
            if sent[0] == at and how == "Ctrl-C":
                raise KeyboardInterrupt
            if sent[0] == at and how == "the USB cable":
                raise OSError("gone")
            for s in every if sent[0] == at else ():
                s.mute = True
            return write(data)
        port.write = cut
        try:
            run_prepare(tmp_path, port, plugs(port, chain, seventh))
        except KeyboardInterrupt:
            pass
        assert sent[0] >= at
        for s in every:
            s.power_cycle()
            s.mute = False
        code, said, _ = run_prepare(tmp_path, port, plugs(port, chain, seventh))
        assert code == 0, (at, said[-3:])
        assert {s.id for s in every} == set(config.ARM_IDS.values()) and seventh.id == config.ARM_IDS[armprep.NEW_JOINT], at
        for s in every:
            s.power_cycle()
            _, table = armprep.plan(next(j for j, i in config.ARM_IDS.items() if i == s.id), limits)
            assert {n: s.get(n) for n in table} == table, (at, s.id)


def test_prepare_takes_them_one_at_a_time_when_the_chain_hides_one(tmp_path):
    singles = {j: SimServo(1) for j in config.ARM_IDS}
    port = Recorder([])
    code, said, person = run_prepare(tmp_path, port, plugs(port, [SimServo(i) for i in (1, 2, 3, 4, 5)], None, singles))
    assert code == 0, said
    assert any("one at a time" in s for s in said) and sum("plug in only" in t for t in person.asked) == 7
    assert {j: s.id for j, s in singles.items()} == config.ARM_IDS


@pytest.mark.parametrize("chain, seventh, why", [
    ([SimServo(i) for i in range(1, 7)], SimServo(41), "already prepared as shoulder_pitch"),
    ([SimServo(i, Present_Voltage=50) for i in range(1, 7)], SimServo(1), "5.0 V at the servos, below 6.6 V"),
    ([SimServo(i, Present_Voltage=121) for i in range(1, 7)], SimServo(1), "a 12 V supply harms"),
    ([SimServo(i, Present_Voltage=121) for i in range(1, 7)], SimServo(1, Present_Voltage=121), "a 12 V supply harms"),
])
def test_prepare_refuses(tmp_path, chain, seventh, why):
    port = Recorder([])
    before, new = [bytes(s.mem) for s in chain], bytes(seventh.mem)
    code, said, person = run_prepare(tmp_path, port, plugs(port, chain, seventh))
    assert code == 1 and why in said[-1], said
    if "supply" in why or "5.0" in why:
        assert [bytes(s.mem) for s in chain] == before                             # nothing written
    if seventh.get("Present_Voltage") == 121:                                      # and with the wrong supply the six are never plugged in
        assert bytes(seventh.mem) == new and len(person.asked) == 1


def test_one_of_the_followers_six_is_not_taken_for_the_new_one(tmp_path):
    """It would become the seventh, and the new one too at the next try: two on one ID, and no way out was named. A stage breaker found it."""
    chain, port = [SimServo(i) for i in range(1, 7)], Recorder([])
    code, said, person = run_prepare(tmp_path, port, plugs(port, chain, chain[3]))
    assert code == 1 and "it is one of its six" in said[-1] and [s.id for s in chain] == [1, 2, 3, 4, 5, 6] and len(person.asked) == 1
    new = SimServo(1)
    assert run_prepare(tmp_path, port, plugs(port, chain, new))[0] == 0 and new.id == 43


def test_prepare_stops_at_a_servo_that_does_not_keep_a_setting(tmp_path):
    chain = [SimServo(i) for i in range(1, 7)]
    stuck = chain[2]
    write = stuck.write_bytes

    def keep(address, data):
        return 0 if address == ft.REGISTERS["P_Coefficient"][0] else write(address, data)

    stuck.write_bytes = keep
    port = Recorder([])
    code, said, person = run_prepare(tmp_path, port, plugs(port, chain, SimServo(1)))
    assert code == 1 and "forearm_pitch is not as the table" in said[-1]
    assert any("P_Coefficient = 32, wanted 16" in s for s in said)
    assert [s.id for s in chain[3:]] == [4, 5, 6]                                  # those after it untouched


# ------------------------------------------------------------------ legs
def test_legs_get_the_return_delay_and_nothing_else(tmp_path):
    port = SimPort([SimServo(i, position=2000 + i, P_Coefficient=30, Homing_Offset=i) for i in config.LEG_IDS.values()])
    before = {i: bytes(s.saved) for i, s in port.servos.items()}
    said = []
    assert cli.cmd_legs(args("legs", "--port", "x", "--dir", str(tmp_path)), Bus(port), said.append) == 0
    assert said[-1] == "nothing written (add --write)" and {i: bytes(s.saved) for i, s in port.servos.items()} == before
    assert cli.cmd_legs(args("legs", "--port", "x", "--dir", str(tmp_path), "--write"), Bus(port), said.append) == 0, said
    address = ft.REGISTERS["Return_Delay_Time"][0]
    for i, s in port.servos.items():
        s.power_cycle()
        assert s.get("Return_Delay_Time") == 0
        differ = {k for k in range(ft.EEPROM_END) if s.saved[k] != before[i][k]}
        assert differ == {address}
    assert cli.cmd_legs(args("legs", "--port", "x", "--dir", str(tmp_path), "--write"), Bus(port), said.append) == 0
    assert "nothing to write" in said[-1]


@pytest.mark.parametrize("break_it, why", [
    (lambda p: setattr(p.servos[13], "mute", True), "not answering: [13]"),
    (lambda p: p.servos[21].set("Torque_Enable", 1), "torque is on at [21]")])
def test_legs_refuses_before_writing(tmp_path, break_it, why):
    port = SimPort([SimServo(i) for i in config.LEG_IDS.values()])
    break_it(port)
    said = []
    assert cli.cmd_legs(args("legs", "--port", "x", "--dir", str(tmp_path), "--write"), Bus(port), said.append) == 1
    assert why in said[-1] and all(s.get("Return_Delay_Time") == 250 for s in port.servos.values())


# ------------------------------------------------------------------ offsets and limits
TRUE_SIGNS = {"shoulder_yaw": 1, "shoulder_pitch": -1, "forearm_pitch": 1, "forearm_roll": -1, "wrist_flex": 1,
              "wrist_roll": -1, "gripper": 1}
TRUE_ZERO_DEG = {"shoulder_yaw": 3.0, "shoulder_pitch": -5.0, "forearm_pitch": 6.5, "forearm_roll": 0.5, "wrist_flex": -2.0,
                 "wrist_roll": 7.0, "gripper": -1.0}


def steps_at(joint, model_deg):
    return ft.rad_to_steps(math.radians(TRUE_SIGNS[joint] * model_deg + TRUE_ZERO_DEG[joint]))


def arm_port(**registers):
    return SimPort([SimServo(i, position=ft.CENTRE + 20, P_Coefficient=16, **registers) for i in config.ARM_IDS.values()])


def swinger(port, swing_deg=20.0, zero=TRUE_ZERO_DEG):
    """A person who swings the joint the prompt is about `swing_deg` the asked way and sets it on its mark."""
    order = iter(j for j, *_ in armprep.ZERO)
    state = {}

    def act(text):
        if "take hold of" in text:
            state["joint"] = text.split(":")[0].strip()
        joint = state.get("joint")
        if joint is None or "then press Enter" not in text or "Type y or n" in text:
            return None
        stands = (port.servos[config.ARM_IDS[joint]].true_position - ft.CENTRE) * 360 / ft.STEPS_PER_TURN
        off = TRUE_SIGNS[joint] * (stands - zero[joint])                                # where the joint really is, deg its positive way
        if "Type what it reads" in text:
            return f"{armprep.READS[joint] + off:.1f}"
        if "forearm's left side" in text:
            return f"{32.5 + armprep.YAW_MIDDLE_MM + armprep.YAW_MM * off:.0f}"
        if "forearm's right side" in text:
            return f"{32.5 - armprep.YAW_MIDDLE_MM - armprep.YAW_MM * off:.0f}"
        return f"{armprep.ROLL_MM * off:.0f}" if "How many mm to the robot's right" in text else None

    def swing(text):
        joint = state["joint"]
        mark = TRUE_SIGNS[joint] * armprep.MARK_DEG.get(joint, 0.0)                 # the jaw's tips touch short of its zero
        end = ft.rad_to_steps(math.radians(mark + zero[joint]))
        out = ft.rad_to_steps(math.radians(mark + TRUE_SIGNS[joint] * swing_deg + zero[joint]))
        assert port.servos[config.ARM_IDS[joint]].get("Torque_Enable") == 0
        assert all(s.get("Torque_Enable") == 1 for i, s in port.servos.items() if i != config.ARM_IDS[joint])
        state["yaw_at"] = port.servos[42].get("Present_Position") if joint == "shoulder_yaw" else state.get("yaw_at")
        return [(config.ARM_IDS[joint], round(out + (end - out) * k / 5)) for k in range(6)]

    act.state, act.order = state, order
    return act, swing


def test_offsets_finds_each_zero_and_direction_and_keeps_the_file(tmp_path):
    port = arm_port()
    act, swing = swinger(port)
    path = tmp_path / "duck_config.json"
    path.write_text(json.dumps({"joints_offsets": {"left_knee": 0.03}, "start_paused": True}))
    first = path.read_bytes()
    said, person = [], Person(port, act, swing)
    assert cli.cmd_offsets(args("offsets", "--port", "x", "--config", str(path)), Bus(port), said.append, person, waiter(port)) == 0, said
    data = json.loads(path.read_text())
    assert data["arm_signs"] == TRUE_SIGNS
    for j, zero in TRUE_ZERO_DEG.items():
        assert math.degrees(data["arm_offsets"][j]) == pytest.approx(zero, abs=0.05)
    assert data["joints_offsets"] == {"left_knee": 0.03} and data["start_paused"] is True        # upstream's keys kept
    assert (tmp_path / "duck_config.json.before_arm").read_bytes() == first
    assert act.state["yaw_at"] == pytest.approx(steps_at("forearm_pitch", 90.0), abs=3)           # the yaw is sighted along it
    assert all(s.get("Torque_Enable") == 1 for s in port.servos.values())                         # it still holds itself
    assert port.servos[42].get("Present_Position") == pytest.approx(steps_at("forearm_pitch", 0.0), abs=3)
    from soduck.hwi import validate_calibration
    validate_calibration(data, bench=True)


@pytest.mark.parametrize("apart, tries", [((2.0, 0.0), 2), ((5.0, 5.0, 5.0), 3)])
def test_tips_that_did_not_touch_are_found_with_a_ruler(tmp_path, apart, tries):
    """The mark is a hand's, and the closed jaw stands open by design: only a measure shows that it stands where the model has it."""
    port, path = arm_port(), tmp_path / "duck_config.json"
    path.write_text("{}")
    left, jaw = list(apart), port.servos[config.ARM_IDS[config.JAW]]
    act, swing = swinger(port, zero=TRUE_ZERO_DEG | {config.JAW: TRUE_ZERO_DEG[config.JAW]})

    def hand(text):
        moves = swing(text)
        if act.state["joint"] == config.JAW:
            off = round(TRUE_SIGNS[config.JAW] * left.pop(0) * ft.STEPS_PER_TURN / 360)
            moves = [(i, steps + off) for i, steps in moves]
        return moves

    def reads(text):
        said = act(text)
        if "Hold a ruler" in text:
            open_deg = TRUE_SIGNS[config.JAW] * ((jaw.true_position - ft.CENTRE) * 360 / ft.STEPS_PER_TURN - TRUE_ZERO_DEG[config.JAW])
            return "y" if 15 <= 15.8 + 1.39 * open_deg <= 17 else "n"              # 1.39 mm a degree, as from touching to 15.8 mm
        return said
    said, person = [], Person(port, reads, hand)
    code = cli.cmd_offsets(args("offsets", "--port", "x", "--config", str(path)), Bus(port), said.append, person, waiter(port))
    assert sum("Hold a ruler" in t for t in person.asked) == tries
    stored = json.loads(path.read_text())["arm_offsets"]
    if tries == 3:
        assert code == 1 and "three times over" in said[-1] and config.JAW not in stored, said[-3:]
    else:
        assert code == 0 and math.degrees(stored[config.JAW]) == pytest.approx(TRUE_ZERO_DEG[config.JAW], abs=0.05)


def test_the_yaw_is_sighted_in_a_pose_the_guard_accepts():
    from soduck import bench
    guard = armlib.load_arm()
    guard.set_stance(library.load()[0]["study"].hub[:10])
    for k in range(0, 91, 3):
        q = np.zeros(6)
        q[config.ARM.index("forearm_pitch")] = math.radians(k * armprep.YAW_POSE["forearm_pitch"] / 90)
        ok, reasons = guard.check(q, 0.0, *guard.fk(q))
        assert ok, (k, reasons)
    assert bench.ArmOnly.fixture == "study"


@pytest.mark.parametrize("swing_deg, zero, why", [
    (20.0, dict(TRUE_ZERO_DEG, shoulder_pitch=14.4 - 5.0), "its horn is a tooth off"),
])
def test_offsets_refuses_a_horn_on_the_wrong_tooth(tmp_path, swing_deg, zero, why):
    port = arm_port()
    act, swing = swinger(port, swing_deg, zero)
    path, said = tmp_path / "duck_config.json", []
    code = cli.cmd_offsets(args("offsets", "--port", "x", "--config", str(path)), Bus(port), said.append,
                           Person(port, act, swing), waiter(port))
    assert code == 1 and why in said[-1] and not path.exists()
    assert port.servos[41].get("Torque_Enable") == 1                                              # held, not dropped


@pytest.mark.parametrize("shakes, asked", [([3, -4, 3, -2, 2], 0), ([1.5] * 12, 1), ([4, -4] * 100, 1)], ids=["one tremble", "it is pulled off its mark", "it never stops"])
def test_a_joint_is_read_once_the_hand_is_still_and_not_off_its_mark(tmp_path, shakes, asked):
    """The other hand presses Enter, and the one on the arm feels it. Steps of the servo (0.09 degrees), one reading after the other."""
    port, said, left = arm_port(), [], list(shakes)
    act, swing = swinger(port, 20.0)
    servo, moved = port.servos[41], waiter(port)

    def wait(seconds):
        moved(seconds)
        if seconds == 0.02 and left and not servo.get("Torque_Enable"):
            servo.true_position += left.pop(0)
            servo.set("Present_Position", round(servo.true_position))
    path = tmp_path / "c.json"
    code = cli.cmd_offsets(args("offsets", "--port", "x", "--config", str(path), "--joint", "shoulder_pitch"), Bus(port), said.append, Person(port, act, swing), wait)
    assert code == 0 and len([t for t in said if "deg while it was read: once more" in t]) == asked, said
    assert math.degrees(json.loads(path.read_text())["arm_offsets"]["shoulder_pitch"]) == pytest.approx(TRUE_ZERO_DEG["shoulder_pitch"], abs=0.25)


def zeros_with(tmp_path, joint, act=None, swing=None, **registers):
    """offsets for one joint with a person of one's own; the forearm's zero is known already."""
    port, said = arm_port(**registers), []
    for j, i in config.ARM_IDS.items():                  # the arm stands in its zero pose, as the first prompt asks
        port.servos[i].true_position = steps_at(j, 0.0)
        port.servos[i].set("Present_Position", steps_at(j, 0.0))
    own_act, own_swing = swinger(port)
    path = tmp_path / "c.json"
    path.write_text(json.dumps({"arm_signs": TRUE_SIGNS, "arm_offsets": {j: math.radians(d) for j, d in TRUE_ZERO_DEG.items()}}))
    person = Person(port, act(port, own_act) if act else own_act, swing(own_swing) if swing else own_swing)
    code = cli.cmd_offsets(args("offsets", "--port", "x", "--config", str(path), "--joint", joint), Bus(port), said.append, person, waiter(port))
    return code, math.degrees(json.loads(path.read_text())["arm_offsets"][joint]), said, person


def set_off(joint, *degrees):
    """A hand that sets the joint so many degrees off its mark, one after the other."""
    left = list(degrees)

    def swing(own):
        def by_hand(text):
            off = left.pop(0) if left else 0.0
            return [(i, at + round(TRUE_SIGNS[joint] * off * ft.STEPS_PER_TURN / 360)) for i, at in own(text)]
        return by_hand
    return swing


@pytest.mark.parametrize("joint", list(armprep.READS))
def test_a_joint_that_sank_before_the_enter_is_found_by_the_second_look(tmp_path, joint):
    """The gauge is laid aside for the Enter. Up to half a tooth of it would be stored, and no other check says so."""
    inward = -2.0 * TRUE_SIGNS[joint] * (1 if TRUE_ZERO_DEG[joint] > 0 else -1)                # away from the tooth's limit
    code, zero, said, person = zeros_with(tmp_path, joint, swing=set_off(joint, inward))
    assert code == 0 and [t for t in person.asked if "That is 2.0 deg from" in t], said
    assert zero == pytest.approx(TRUE_ZERO_DEG[joint], abs=0.1) and sum("Swing it" in t for t in person.asked) == 1            # it turns there by itself


@pytest.mark.parametrize("joint, tolerance", [("shoulder_yaw", 0.5), ("forearm_roll", 0.5)])
@pytest.mark.parametrize("off", [3.5, -3.5])
def test_a_joint_set_by_eye_goes_to_its_line_by_itself(tmp_path, joint, tolerance, off):
    code, zero, said, person = zeros_with(tmp_path, joint, swing=set_off(joint, off))
    assert code == 0 and zero == pytest.approx(TRUE_ZERO_DEG[joint], abs=tolerance), (zero, said)
    assert sum("Swing it" in t for t in person.asked) == 1 and sum("turns itself there" in t for t in person.asked) == 1


@pytest.mark.parametrize("true, off, stored", [(6.8, 2.5, True), (-6.8, -2.5, True), (10.5, -0.3, False), (9.0, 1.0, False)])
@pytest.mark.parametrize("joint", armprep.BY_THREAD)
def test_a_horn_on_its_tooth_set_by_eye_a_little_off_is_no_tooth_off(tmp_path, monkeypatch, joint, true, off, stored):
    """8 degrees by eye and 6.8 by the thread: the horn was to be indexed anew. The thread's own reading is held against half a tooth."""
    monkeypatch.setitem(TRUE_ZERO_DEG, joint, true)
    code, zero, said, person = zeros_with(tmp_path, joint, swing=set_off(joint, off * TRUE_SIGNS[joint]))
    assert (code == 0) == stored, said
    assert zero == pytest.approx(true, abs=0.5) if stored else "a tooth off" in said[-1]


def test_the_arm_settles_back_from_the_second_look_only_when_told(tmp_path):
    """It was held up to where the hand had it. The goals went back in one write, the gauge still on the face."""
    from soduck.simbus import World
    seen, bus = [], {}

    def heavy(port, own):
        bus["port"] = port
        port.world = World(armlib.load_arm(), 1.0, 0.02, signs=TRUE_SIGNS, offsets={j: math.radians(d) for j, d in TRUE_ZERO_DEG.items()})

        def act(text):
            seen.append((text, [s.get("Goal_Position") for s in port.servos.values()]))
            return own(text)
        return act
    code, zero, said, person = zeros_with(tmp_path, "forearm_pitch", act=heavy, swing=set_off("forearm_pitch"))
    read, back = ([g for t, g in seen if words in t] for words in ("Lay the gauge on that face once more", "settles back"))
    assert read and back and read[0] == back[0], [t for t, _ in seen]
    assert [s.get("Goal_Position") for s in bus["port"].servos.values()] != read[0]


@pytest.mark.parametrize("off, looks", [(0.0, 1), (1.7, 1), (-1.2, 1), (0.7, 1), (3.0, 2)])
@pytest.mark.parametrize("joint", ["shoulder_pitch", "forearm_pitch", "wrist_flex"])
def test_what_a_joint_gives_under_its_load_hides_no_wrong_mark_and_makes_none(tmp_path, joint, off, looks):
    """Off by a hand's degree or two it turns itself to the mark, to either side. The hand carried it when it was read; then the servos do, one to two degrees lower, and the lower joints with it. A face is set upright, and a
    gauge read, against the world: what the shoulder gives is not the forearm's zero."""
    from soduck.simbus import World
    chain = armprep.PITCHES[:armprep.PITCHES.index(joint) + 1]
    bus = {}

    def lean(joints):
        return sum(TRUE_SIGNS[j] * ((bus["port"].servos[config.ARM_IDS[j]].true_position - ft.CENTRE) * 360 / ft.STEPS_PER_TURN - TRUE_ZERO_DEG[j]) for j in joints)

    def heavy(port, own):
        bus["port"] = port
        port.world = World(armlib.load_arm(), 1.0, 0.02, signs=TRUE_SIGNS, offsets={j: math.radians(d) for j, d in TRUE_ZERO_DEG.items()})
        return lambda text: f"{armprep.READS[joint] + lean(chain):.1f}" if "Type what it reads" in text else own(text)
    away = off * (-1 if TRUE_ZERO_DEG[joint] * TRUE_SIGNS[joint] > 0 else 1)
    left = [away]

    def upright(own):
        def by_hand(text):
            turn = (left.pop(0) if left else 0.0) - lean(chain[:-1])
            return [(i, at + round(TRUE_SIGNS[joint] * turn * ft.STEPS_PER_TURN / 360)) for i, at in own(text)]
        return by_hand
    code, zero, said, person = zeros_with(tmp_path, joint, act=heavy, swing=upright)
    assert code == 0 and sum("Swing it" in t for t in person.asked) == looks, (zero, said)
    assert zero == pytest.approx(TRUE_ZERO_DEG[joint], abs=0.55 if 0 < abs(off) < 3 else 0.25)       # as near as the second look asks


@pytest.mark.parametrize("joint", ["shoulder_pitch", "wrist_flex"])
def test_a_gauge_that_lay_badly_moves_no_sound_mark(tmp_path, joint):
    """A cable under it read 2 degrees too much, and the joint went there and was stored so. Set to zero anew it says otherwise."""
    badly = [True]

    def act(port, own):
        def answers(text):
            said = own(text)
            if "Type what it reads" in text:
                if "set the gauge to zero anew" in text:
                    badly[0] = False
                    return said
                return f"{float(said) + 2.0 * badly[0]:.1f}"
            return said
        return answers
    code, zero, said, person = zeros_with(tmp_path, joint, act=act)
    assert code == 0 and any("then the gauge was off before" in t for t in said) and zero == pytest.approx(TRUE_ZERO_DEG[joint], abs=0.5), (zero, said)


def test_a_turn_that_friction_cut_short_is_made_up_by_one_more(tmp_path):
    """Sent 1 degree it went 0.4, as gears do: the mark was thrown away and begun by hand, three times over, and then the gauge was blamed."""
    left = [1.0, 0.6, 0.2, 0.2]
    code, zero, said, person = zeros_with(tmp_path, "forearm_pitch", act=lambda port, own: lambda text: (own(text), f"{armprep.READS['forearm_pitch'] + left.pop(0):.1f}")[1]
                                          if "Type what it reads" in text else own(text))
    assert code == 0 and not left and sum("Swing it" in t for t in person.asked) == 1, said


def test_a_gauge_that_never_agrees_ends_the_marks(tmp_path):
    code, zero, said, person = zeros_with(tmp_path, "forearm_pitch", act=lambda port, own: lambda text: (own(text), "88.9")[1] if "Type what it reads" in text else own(text))
    assert code == 1 and "three times over" in said[-1] and sum("Swing it" in t for t in person.asked) == 3 and zero == pytest.approx(TRUE_ZERO_DEG["forearm_pitch"])


def test_a_wrist_that_leans_the_wrong_way_is_not_stored(tmp_path):
    """2.8 to the left reads as 2.8 to the right does."""
    lean = iter(["n", "y"])
    code, zero, said, person = zeros_with(tmp_path, "wrist_roll", act=lambda port, own: lambda text: (own(text), next(lean))[1] if "the higher one" in text else own(text))
    assert code == 0 and "then it leans the wrong way: once more" in said and sum("Swing it" in t for t in person.asked) == 2, said


def test_the_yaw_turns_itself_nowhere_beyond_half_a_tooth(tmp_path):
    def act(port, own):
        return lambda text: (own(text), "60" if "left side" in text else "5")[1] if "sheet's centre line does it hang" in text else own(text)
    code, zero, said, person = zeros_with(tmp_path, "shoulder_yaw", act=act)
    assert code == 1 and "a tooth off" in said[-1] and not [t for t in person.asked if "turns itself there" in t]


@pytest.mark.parametrize("typed, why", [("", "no number was typed"), ("ninety", "no number was typed"), ("nan", "no number was typed"), ("20", "do not make 65 mm")])
def test_what_is_no_measure_ends_and_says_so(tmp_path, typed, why):
    def act(port, own):
        return lambda text: (own(text), typed)[1] if "sheet's centre line does it hang" in text else own(text)
    code, zero, said, _ = zeros_with(tmp_path, "shoulder_yaw", act=act)
    assert code == 1 and why in said[-1] and zero == pytest.approx(TRUE_ZERO_DEG["shoulder_yaw"]), said


def test_numbers_as_a_japanese_keyboard_types_them():
    for line, value in (("８９．７", 89.7), ("89,7", 89.7), ("−3", -3.0), ("ー３", -3.0), ("-0.2", -0.2), ("89。8", 89.8), ("89｡8", 89.8), ("‐2", -2.0), ("89.8°", 89.8), ("2mm", 2.0), ("2 mm", 2.0)):
        assert armprep._number(type("One", (), {"ask": lambda self, text, line=line: armprep.typed(line)})(), "?") == value


@pytest.mark.parametrize("when", ["take hold of", "Swing it about"])
def test_a_servo_that_lets_go_meanwhile_ends_the_marks(tmp_path, when):
    """Its link hangs in the hand, and the next joints would be marked against it."""
    port, said, asked = arm_port(), [], []
    act, swing = swinger(port, 20.0)

    def lets_go(text):
        if when in text and "shoulder_pitch" == act.state.get("joint"):
            port.servos[43].power_cycle()

    def swung(text):
        path = swing(text)
        lets_go(text)
        return path

    def acted(text):
        asked.append(text)
        act(text)
        if when == "take hold of":
            lets_go(text)
    path = tmp_path / "c.json"
    person = Person(port, acted, swung if when != "take hold of" else lambda text: [(41, steps_at("shoulder_pitch", d)) for d in (0, 10, 20, 10, 0)])
    code = cli.cmd_offsets(args("offsets", "--port", "x", "--config", str(path), "--joint", "shoulder_pitch"), Bus(port), said.append, person, waiter(port))
    assert code == 1 and "no torque in servo 43" in said[-1] and not path.exists() and len([t for t in asked if "take hold of" in t]) == 1, said


def test_offsets_asks_again_when_the_swing_says_nothing(tmp_path):
    port = arm_port()
    act, swing = swinger(port, 20.0)
    small, calls = swinger(port, 4.0)[1], []

    def clumsy(text):
        calls.append(text)
        return swing(text) if len(calls) > 1 else [(41, ft.rad_to_steps(math.radians(a))) for a in (-5.0, -8.0, -5.0)]

    said, person = [], Person(port, act, clumsy)
    code = cli.cmd_offsets(args("offsets", "--port", "x", "--config", str(tmp_path / "c.json"), "--joint", "shoulder_pitch"),
                           Bus(port), said.append, person, waiter(port))
    assert code == 0 and "the swing was too small or went both ways: once more" in said and small


def test_a_joint_swung_the_wrong_way_is_seen_when_it_turns_itself(tmp_path):
    """One swing by hand settles a direction, and a person can swing the wrong way. The joint then shows what was stored."""
    port, joint = arm_port(), "wrist_roll"
    servo = port.servos[config.ARM_IDS[joint]]
    act, swing = swinger(port)
    swings, been = [], []

    def mirrored_once(text):
        swings.append(text)
        way = swing(text)
        end = way[-1][1]
        return way if len(swings) > 1 else [(i, 2 * end - at) for i, at in way]

    def watching(text):
        told = act(text)
        if "turns itself" in text:
            been.clear()
        if "Type y or n" in text:
            degrees = [(at - servo.true_position) * 360 / ft.STEPS_PER_TURN * TRUE_SIGNS[joint] for at in been]
            assert max(abs(d) for d in degrees) == pytest.approx(armprep.NOD_DEG, abs=0.5)
            return "y" if max(degrees) > -min(degrees) else "n"
        return told

    step = port.step
    port.step = lambda dt: (step(dt), been.append(servo.true_position))[0]
    path, said = tmp_path / "c.json", []
    code = cli.cmd_offsets(args("offsets", "--port", "x", "--config", str(path), "--joint", joint), Bus(port), said.append,
                           Person(port, watching, mirrored_once), waiter(port))
    assert code == 0 and len(swings) == 2, said
    assert json.loads(path.read_text())["arm_signs"] == {joint: TRUE_SIGNS[joint]}
    assert any("once more" in t for t in said)


def test_the_joints_may_turn_themselves_that_far():
    for joint, *_ in armprep.ZERO:
        low, high = config.JAW_RANGE_DEG if joint == config.JAW else config.ARM_RANGES_DEG[joint]
        assert low < 0 < armprep.NOD_DEG < high


@pytest.mark.parametrize("samples, want", [([2048, 2300, 2048], 1), ([2048, 1800, 2048], -1), ([2048, 2100, 2048], None),
                                           ([2048, 2300, 1850, 2048], None)])
def test_direction(samples, want):
    assert armprep.direction(samples, 2048) == want


def calibrated(tmp_path):
    path = tmp_path / "duck_config.json"
    path.write_text(json.dumps({"arm_signs": TRUE_SIGNS, "arm_offsets": {j: math.radians(d) for j, d in TRUE_ZERO_DEG.items()}}))
    return path


def test_limits_stand_at_the_ranges_ends_and_clear_every_stored_posture(tmp_path):
    path = calibrated(tmp_path)
    port = arm_port(Torque_Enable=1)
    said, freed = [], []

    def act(text):
        freed.append([s.get("Torque_Enable") for s in port.servos.values()])

    command = args("limits", "--port", "x", "--config", str(path), "--dir", str(tmp_path / "s"), "--write")
    assert cli.cmd_limits(command, Bus(port), said.append, Person(port, act), waiter(port)) == 0, said
    assert freed == [[1] * 7]                                                     # it lets go only after Enter
    assert all(s.get("Torque_Enable") == 1 and s.get("P_Coefficient") == 16 for s in port.servos.values())
    sets, _, _ = library.load()
    for joint, i in config.ARM_IDS.items():
        port.servos[i].power_cycle()
        low, high = port.servos[i].get("Min_Position_Limit"), port.servos[i].get("Max_Position_Limit")
        assert 0 <= low < high <= 4095
        if joint == config.JAW:
            continue
        k = 10 + config.ARM.index(joint)
        for stored in sets.values():
            for motion in stored.library.values():
                for angle in (motion.postures[:, k].min(), motion.postures[:, k].max()):
                    assert low + 1 <= steps_at(joint, math.degrees(angle)) <= high - 1
    yaw = port.servos[40]
    assert yaw.get("Min_Position_Limit") == steps_at("shoulder_yaw", -105.0)      # the build limit, not the range's -108
    pitch = port.servos[41]                                                       # turned round: the sign is -1
    assert pitch.get("Min_Position_Limit") == steps_at("shoulder_pitch", 98.75)


def test_limits_refuses_without_zeros_or_with_a_joint_outside(tmp_path):
    port = arm_port()
    said = []
    path = tmp_path / "none.json"
    assert cli.cmd_limits(args("limits", "--port", "x", "--config", str(path), "--write"), Bus(port), said.append, Person(port)) == 1
    assert "run offsets first" in said[-1]
    path = calibrated(tmp_path)
    port.servos[41].set("Present_Position", steps_at("shoulder_pitch", -95.0))
    assert cli.cmd_limits(args("limits", "--port", "x", "--config", str(path), "--write"), Bus(port), said.append, Person(port)) == 1
    assert "outside its own limits now: shoulder_pitch" in said[-1]
    assert all(s.get("Min_Position_Limit") == 0 for s in port.servos.values())


# ------------------------------------------------------------------ the supply and stage 2
def stage_2(tmp_path, decivolts, commands="start\ngo 02\n", cycles=500, record=None):
    """cli run with the fixture, as at stage 2, the arm at the study hub on its own supply."""
    from unittest.mock import patch
    sets, _, _ = library.load()
    hub = sets["study"].hub[10:]
    path = calibrated(tmp_path)
    port = SimPort([SimServo(config.ARM_IDS[n], position=steps_at(n, math.degrees(a)), Present_Voltage=decivolts, Return_Delay_Time=0,
                             P_Coefficient=16, Torque_Limit=v, Max_Torque_Limit=v)
                    for n, a, v in zip(config.ARM + ("gripper",), list(hub) + [0.0],
                                       [armprep.plan(j, armprep.torque_limits())[1]["Torque_Limit"] for j in config.ARM_IDS])])
    port.world = World(armlib.load_arm(), 1.1, 0.03, signs=TRUE_SIGNS, offsets={j: math.radians(d) for j, d in TRUE_ZERO_DEG.items()})
    bus, said, now = Bus(port), [], [0.0]
    read = bus.read_state

    def read_and_step(*a, **k):
        port.step(config.LOOP_S)
        return read(*a, **k)

    bus.read_state = read_and_step
    more = ["--record", str(record)] if record else []
    command = args("run", "--port", str(tmp_path), "--no-pad", "--bench-study-fixture", "--config", str(path), *more)

    def clock():
        now[0] += config.LOOP_S / 2
        return now[0]

    with patch.object(cli, "_bus", return_value=bus), patch.object(cli.time, "monotonic", clock):
        code = cli.cmd_run(command, said.append, io.StringIO(commands), max_cycles=cycles)
    return code, said, port


@pytest.mark.parametrize("decivolts, starts, why", [
    (75, True, "supply: 7.5 V at the servos"),
    (50, False, "supply: 5.0 V at the servos, below 6.6 V"),
    (121, False, "supply: 12.1 V at the servos, above 8.8 V")])
def test_stage_2_runs_on_its_7v5_supply_and_says_what_is_wrong_with_another(tmp_path, decivolts, starts, why):
    code, said, port = stage_2(tmp_path, decivolts, cycles=40 if not starts else 500)
    assert code == 0 and any(s.startswith(why) for s in said), said
    moved = abs(port.servos[41].get("Goal_Position") - steps_at("shoulder_pitch", math.degrees(library.load()[0]["study"].hub[11])))
    assert ("started in Arm at the hub" in said) == starts and (moved > 20) == starts
    if not starts:
        assert all(s.get("Torque_Enable") == 0 for s in port.servos.values())
        assert "start refused: a start check failed" in said


def test_on_stage_2s_stand_a_typed_run_keeps_the_guards_own_support(tmp_path, monkeypatch):
    from soduck import arm
    made, real = [], arm.FreeControl

    def kept(*a, **k):
        made.append(real(*a, **k))
        return made[-1]
    monkeypatch.setattr(arm, "FreeControl", kept)
    stage_2(tmp_path, 75, cycles=3)
    assert [f.margins for f in made] == [(0.005, 0.005)]


def test_a_12v_supply_is_refused_before_a_step_test():
    from soduck import servotools
    port = SimPort([SimServo(42, Present_Voltage=120)])
    with pytest.raises(RuntimeError, match="12 V supply harms"):
        servotools.step_test(Bus(port), 42, 5, wait=lambda _: None)
    assert port.servos[42].get("Torque_Enable") == 0


@pytest.mark.parametrize("volts, problem", [([7.5] * 7, None), ([8.4], None), ([6.5], "below"), ([float("nan")], "below"),
                                            ([], "no voltage"), ([7.5, 7.5, 12.0], None), ([12.0], "above")])
def test_supply_problem(volts, problem):
    got = config.supply_problem(volts)
    assert (got is None) if problem is None else problem in got


# ------------------------------------------------------------------ figures
PREDICTED = json.loads((cli.DATA / "saturation.json").read_text(encoding="utf-8"))
FULL = {j: 1000 for j in config.ARM}


PAYLOAD = armprep.payload_sag(armlib.load_arm(), library.load()[0])


def recording(tmp_path, error_deg=2.0, volts=7.5, load=200, still=(), **change):
    """A made recording: every joint swings 40 degrees, its reading behind by error_deg."""
    path = tmp_path / "rec.jsonl"
    with open(path, "w", encoding="utf-8") as stream:
        for k in range(100):
            goal = [0.0 if j in still else math.radians(40) * k / 99 for j in config.ARM]
            row = {"mode": "moving", "arm": goal, "present": [0.0] * 10 + [g - math.radians(error_deg) for g in goal],
                   "load": {str(i): load for i in config.ARM_IDS.values()}, "voltage": volts, "missing": [], "feedback_fault": None}
            stream.write(json.dumps(row | change) + "\n")
    return path


def test_figures_scale_to_the_stop_voltage_and_are_stored(tmp_path):
    path, config_path, said = recording(tmp_path, 3.0), calibrated(tmp_path), []
    assert cli.cmd_figures(args("figures", str(path), "--config", str(config_path)), said.append) == 0
    assert "saturation" not in json.loads(config_path.read_text())
    assert cli.cmd_figures(args("figures", str(path), "--config", str(config_path), "--write"), said.append) == 0, said
    stored = json.loads(config_path.read_text())["saturation"]
    assert stored["max_time_s"] == 0.2 and stored["max_error_deg"]["shoulder_pitch"] == round(1.5 * (3.0 * 7.5 / 6.6 + PAYLOAD["shoulder_pitch"]), 1)
    from soduck.hwi import validate_calibration
    validate_calibration(json.loads(config_path.read_text()), bench=True)
    out, _ = armprep.figures([recording(tmp_path, 0.5)], PREDICTED, FULL, dict.fromkeys(config.ARM, 0.0))
    assert set(out["max_error_deg"].values()) == {3.0}                            # never below the floor


@pytest.mark.parametrize("change, why", [
    (dict(error_deg=20.0), "further behind than predicted"), (dict(load=960), "at its torque limit"),
    (dict(still=("wrist_roll",)), "not moved by 10 deg in these recordings: wrist_roll"),
    (dict(volts=None), "not a number"), (dict(mode="arm"), "no moving arm"), (dict(missing=[44]), "did not answer")])
def test_figures_refuses(tmp_path, change, why):
    config_path, said = calibrated(tmp_path), []
    before = config_path.read_bytes()
    code = cli.cmd_figures(args("figures", str(recording(tmp_path, **change)), "--config", str(config_path), "--write"), said.append)
    assert code == 1 and why in said[-1], said
    assert config_path.read_bytes() == before


@pytest.mark.parametrize("change, rows, why", [
    ({"load": {str(i): 1000 for i in config.ARM_IDS.values()}}, (20, 50, 51), None),                    # a gear breaks loose: a reading or two of full duty
    ({"load": {str(i): 1000 for i in config.ARM_IDS.values()}}, (50, 51, 52), "at its torque limit"),
    ({"load": {str(i): 1000 for i in config.ARM_IDS.values()}}, tuple(range(10, 90, 10)), "at its torque limit"),        # twice in a while it is no spike
    ({"missing": [44]}, (20, 50, 80), None), ({"missing": [44]}, (20, 40, 60, 80), "did not answer")])
def test_figures_live_with_what_a_sound_arm_does_now_and_then(tmp_path, change, rows, why):
    path = recording(tmp_path)
    lines = [json.loads(line) for line in path.read_text().splitlines()]
    path.write_text("\n".join(json.dumps(r | (change if k in rows else {})) for k, r in enumerate(lines)))
    if why is None:
        assert armprep.figures([path], PREDICTED, FULL, PAYLOAD)[0]
    else:
        with pytest.raises(armprep.Refused, match=why):
            armprep.figures([path], PREDICTED, FULL, PAYLOAD)


def test_figures_from_a_stage_2_run(tmp_path):
    record = tmp_path / "run.jsonl"
    code, said, _ = stage_2(tmp_path, 75, record=record, cycles=900)
    rows = [json.loads(line) for line in record.read_text().splitlines()]
    assert any(r["mode"] == "moving" for r in rows) and rows[0]["voltage"] == 7.5
    try:
        out, lines = armprep.figures([record], PREDICTED, {j: v["torque_limit"] for j, v in armprep.torque_limits()["joints"].items()}, PAYLOAD)
    except armprep.Refused as exc:
        assert "not moved by" in str(exc)                                         # one path alone does not move every joint
    else:
        assert out["max_error_deg"]["shoulder_pitch"] >= 3.0 and lines


def test_hands_waits_for_enter_and_ignores_one_typed_early():
    import os
    import threading
    import time
    read, write = os.pipe()
    said = []
    hands = armprep.Hands(os.fdopen(read), said.append)
    out = os.fdopen(write, "w", buffering=1)
    hands._start()
    out.write("too early\n")
    time.sleep(0.2)
    threading.Timer(0.3, lambda: out.write("ready\n")).start()
    assert hands.ask("Plug it in.") == "ready" and said == ["Plug it in."]
    threading.Timer(0.2, lambda: out.write("\n")).start()
    count = iter(range(1000))
    assert len(hands.watch("Swing it.", lambda: next(count))) > 3
    out.close()
    with pytest.raises(armprep.Refused, match="terminal closed"):
        hands.ask("Again.")


def test_the_servo_board_is_found_by_its_usb_chip(monkeypatch):
    from types import SimpleNamespace as Port
    from soduck import bus
    board, other = Port(device="COM5", vid=0x1A86, pid=0x55D3), Port(device="COM3", vid=0x8087, pid=0x1)
    assert bus.find_port([other, board]) == "COM5"
    for ports, words in (([other], "no servo board"), ([board, Port(device="COM7", vid=0x1A86, pid=0x7523)], "2 servo boards")):
        with pytest.raises(ValueError, match=words):
            bus.find_port(ports)
    said = []
    monkeypatch.setattr(bus, "find_port", lambda: (_ for _ in ()).throw(ValueError("no servo board is plugged in")))
    assert cli.cmd_prepare(cli.parser().parse_args(["prepare"]), say=said.append) == 1 and said[0].startswith("STOP: no servo board is plugged in") and "with its supply on" in said[0]


@pytest.mark.parametrize("line, means", [("ｙ\n", "y"), (" Ｎ \n", "N"), ("ん\n", "n"), ("はい\n", "y"), ("いいえ\n", "n"), ("１５．８\n", "15.8"), ("\n", ""), ("no\n", "no")])
def test_an_answer_typed_with_the_japanese_input_on_is_understood(line, means):
    import os
    assert armprep.typed(line) == means
    read, write_end = os.pipe()
    hands = armprep.Hands(os.fdopen(read, encoding="utf-8"), lambda text: os.write(write_end, line.encode("utf-8")))
    assert hands.ask("Type y or n") == means


def test_half_a_character_does_not_end_the_hearing(tmp_path):
    """A backspace over a kana, on a terminal that deletes byte by byte, leaves bytes that are no letter."""
    path = tmp_path / "typed"
    path.write_bytes(b"\xe3\x81\ny\n")
    with open(path, encoding="utf-8") as stream:             # strict, as Python opens a terminal
        hands = armprep.Hands(stream, lambda text: None)
        hands._start()
        hands.thread.join(5)
        assert hands._take(True) not in ("y", "n", "") and hands._take(True) == "y"


# ------------------------------------------------------------------ one spare (MAINTENANCE.md, Spares worth keeping)
@pytest.mark.parametrize("joint, before", [("left_knee", 31), ("right_hip_yaw", 1), ("left_hip_roll", 1), ("forearm_pitch", 1)])
def test_a_spare_gets_its_number_and_its_middle_and_a_legs_nothing_else(tmp_path, joint, before):
    """No command could write a leg's number, so a leg servo that died was the end of the robot."""
    spare = SimServo(before, position=900, Homing_Offset=40, P_Coefficient=20, Return_Delay_Time=250)
    limits = spare.get("Max_Torque_Limit"), spare.get("Overload_Torque")
    port = Recorder([spare])
    code, said, _ = run_prepare(tmp_path, port, lambda text: None, joint)
    assert code == 0, said
    spare.power_cycle()
    want, table = armprep.plan(joint, armprep.torque_limits())
    assert spare.id == want == (config.ARM_IDS | config.LEG_IDS)[joint] and {n: spare.get(n) for n in table} == table
    leg = joint in config.LEG_IDS
    from soduck import library
    stands = ft.rad_to_steps(library.load()[0]["study"].hub[config.STUDY_LEGS.index(joint)]) if leg else ft.CENTRE        # a leg's, as its joint is on the stand: the horn goes on there
    assert abs(spare.get("Present_Position") - stands) <= 3 and not spare.get("Torque_Enable")
    assert not leg or (spare.get("Max_Torque_Limit"), spare.get("Overload_Torque")) == limits
    assert ("both soles in their outlines" in said[-1]) == leg and f"Write {want} on it" in said[-1] and ("Then stage 1" in said[-1]) == ("hip_" in joint)


def test_a_legs_spare_that_was_a_grippers_gets_its_torque_back(tmp_path):
    """With LeRobot's limits for a gripper it holds half and lets go at a quarter, and it was taken for a knee without a word."""
    weak = SimServo(1, position=900, Max_Torque_Limit=500, Torque_Limit=500, Protection_Current=250, Overload_Torque=25)
    code, said, _ = run_prepare(tmp_path, Recorder([weak]), lambda text: None, "left_knee")
    weak.power_cycle()
    assert code == 0 and any("set up weaker" in line for line in said), said
    assert [weak.get(n) for n in ("Max_Torque_Limit", "Torque_Limit", "Protection_Current", "Overload_Torque")] == [1000, 1000, 500, 80]


@pytest.mark.parametrize("typed, code", [("n", 1), ("", 0), ("y", 0)])
def test_a_servo_that_has_the_number_already_may_be_the_old_one(tmp_path, typed, code):
    old = SimServo(42, position=900)
    asked = []

    def answer(text):
        asked.append(text)
        return typed if "has the number 42 already" in text else None
    got, said, _ = run_prepare(tmp_path, Recorder([old]), answer, "elbow")                  # by the name that the build guide has for it
    assert got == code and sum("has the number 42 already" in t for t in asked) == 1 and ("cross its number out" in said[-1]) == bool(code), said


@pytest.mark.parametrize("servos, joint, why", [([42], "left_knee", "prepared for the arm|already prepared"), ([23], "right_knee", "already prepared as left_knee"), ([1, 30], "left_knee", "one servo wanted"),
                                                 ([], "left_knee", "no servo answers"), ([1], "knee", "no joint 'knee'")])
def test_what_is_not_a_spare_for_that_joint_is_left_as_it_is(tmp_path, servos, joint, why):
    import re
    port = Recorder([SimServo(i) for i in servos])
    code, said, _ = run_prepare(tmp_path, port, lambda text: None, joint)
    assert code == 1 and re.search(why, said[-1]) and sorted(port.servos) == servos, said


@pytest.mark.parametrize("who", ["seventh", "chain"])
def test_a_servo_of_the_12_v_kind_is_asked_about_before_its_reading_is_written_over(tmp_path, who):
    """It turns at 7.5 V too, only weaker, and `prepare` said PASS to it (a reader who opened the parcels, 2026-12-27)."""
    chain, seventh = [SimServo(i) for i in range(1, 7)], SimServo(1)
    odd = seventh if who == "seventh" else chain[2]
    odd.set("Max_Voltage_Limit", 140)
    port = Recorder([])
    code, said, person = run_prepare(tmp_path, port, plugs(port, chain, seventh))
    asked = [t for t in person.asked if "14.0 V, as the 12 V kind" in t]
    assert code == 0 and len(asked) == 1, said
    assert ("ID 1 allows" if who == "seventh" else "ID 3 allows") in asked[0]
    person = run_prepare(tmp_path, port, plugs(port, chain, seventh))[2]                # prepared, it has the arm's own limit
    assert not any("12 V kind" in t for t in person.asked)


def test_a_12_v_servo_is_not_prepared(tmp_path):
    chain, seventh = [SimServo(i) for i in range(1, 7)], SimServo(1)
    seventh.set("Max_Voltage_Limit", 140)
    port = Recorder([])
    act = plugs(port, chain, seventh)
    code, said, person = run_prepare(tmp_path, port, lambda text: "n" if "12 V kind" in text else act(text))
    assert code == 1 and "12 V kind is too weak here" in said[-1] and seventh.get("Max_Voltage_Limit") == 140 and seventh.id == 1, said


class Rated(Recorder):
    """A port whose one servo runs at another rate than the bus."""
    rate = 115_200

    @property
    def baudrate(self):
        return self._rate

    @baudrate.setter
    def baudrate(self, value):
        self._rate = value

    def write(self, data):
        for s in self.servos.values():
            s.mute = self._rate != self.rate
        return super().write(data)


def test_a_servo_at_another_rate_is_named_and_not_called_a_loose_plug(tmp_path):
    chain, seventh = [SimServo(i) for i in range(1, 7)], SimServo(1)
    port = Rated([])
    port.baudrate = 1_000_000
    code, said, _ = run_prepare(tmp_path, port, plugs(port, chain, seventh))
    assert code == 1 and "answers at 115200 baud" in said[-1] and port.baudrate == 1_000_000 and seventh.id == 1, said


@pytest.mark.parametrize("version, told", [((3, 9), True), ((3, 10), False)])
def test_servos_whose_own_programs_differ_are_named(tmp_path, version, told):
    """3.9 beside 3.10 has given garbled answers (huggingface/lerobot, issue 1010)."""
    chain, seventh = [SimServo(i) for i in range(1, 7)], SimServo(1)
    for s in [*chain, seventh]:
        s.set("Firmware_Major_Version", 3), s.set("Firmware_Minor_Version", 10)
    chain[4].set("Firmware_Major_Version", version[0]), chain[4].set("Firmware_Minor_Version", version[1])
    port = Recorder([])
    code, said, _ = run_prepare(tmp_path, port, plugs(port, chain, seventh))
    lines = [t for t in said if "own programs differ" in t]
    assert code == 0 and len(lines) == told and (not told or "3.9" in lines[0] and "3.10" in lines[0])
