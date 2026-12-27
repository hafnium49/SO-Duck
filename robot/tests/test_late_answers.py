"""Answers that come late, on a clock of the test's own. An answer says of which servo it is, but not of which register, nor which write it
confirms. So outside the loop a late one is waited for, and in the loop, where each servo is asked for one register, it is not."""
import io
import math
import types

import numpy as np
import pytest

from soduck import cli, config, library, settle, stage, stage_arm
from soduck import bus as buslib
from soduck import feetech as ft
from soduck.arm import load_arm
from soduck.bench import ArmBus, ArmOnly
from soduck.cli import saturation_data
from soduck.simbus import duck
from test_armprep import calibrated
from test_policy_in_walk import controller
from test_walk_faults import walks  # noqa: F401

NAMES = ["ID", "Return_Delay_Time", "P_Coefficient", "Max_Temperature_Limit", "Torque_Enable", "Lock"]


class Slow:
    """The simulated servos behind a port whose answers come late(k) seconds after question k, for k from 0."""
    def __init__(self, sim, late):
        self.sim, self.late, self.timeout = sim, late, 0.01
        self.clock, self.asked, self.on_its_way, self.here = 0.0, 0, [], b""

    def reset_input_buffer(self):
        self._arrive()
        self.here = b""

    def _arrive(self):
        while self.on_its_way and self.on_its_way[0][0] <= self.clock:
            self.here += self.on_its_way.pop(0)[1]

    def write(self, data):
        self.sim.write(data)
        answer = self.sim.read(4096)
        if answer:
            self.on_its_way.append((self.clock + self.late(self.asked), answer))
        self.asked += 1
        return len(data)

    def read(self, size):
        end = self.clock + self.timeout
        self._arrive()
        while len(self.here) < size and self.on_its_way and self.on_its_way[0][0] <= end:
            self.clock = max(self.clock, self.on_its_way[0][0])
            self._arrive()
        if len(self.here) < size:
            self.clock = end
        out, self.here = self.here[:size], self.here[size:]
        return out


@pytest.mark.parametrize("late", [lambda k: 0.001, lambda k: 0.006, lambda k: 0.013, lambda k: 0.0145 if k == 0 else 0.0012,
                                  lambda k: 0.0145 if k % 3 == 0 else 0.0012, lambda k: 0.015, lambda k: 0.020, lambda k: 0.026,
                                  lambda k: {0: 0.015, 1: 0.012}.get(k, 0.0012)],
                         ids=["1 ms", "6 ms", "13 ms", "one of 14.5 ms", "every third", "15 ms", "20 ms", "26 ms", "the first two"])
def test_a_late_answer_is_never_taken_for_the_next_registers(late):
    sim = duck([41])
    want = {n: sim.servos[41].get(n) for n in NAMES}
    assert len(set(want.values())) > 3
    bus = buslib.Bus(Slow(sim, late))
    assert bus.read_registers(41, NAMES) == want and bus.read_registers(41, reversed(NAMES)) == want


@pytest.mark.parametrize("ms", [4.2, 8.0, 12.0, 15.0, 25.0])
def test_a_late_confirmation_is_not_taken_for_that_of_a_write_that_was_lost(ms):
    sim = duck([41])
    write, lost = sim.write, ft.REGISTERS["D_Coefficient"][0]
    sim.write = lambda data: None if data[4] == ft.WRITE and data[5] == lost else write(data)
    bus = buslib.Bus(Slow(sim, lambda k: ms / 1000))
    assert bus.write_register(41, "P_Coefficient", 16) == 0
    with pytest.raises(buslib.BusError, match="did not acknowledge"):
        bus.write_register(41, "D_Coefficient", 7)


def test_a_damaged_answer_is_not_waited_for_a_second_time():
    sim = duck([41])
    read = sim.read
    sim.read = lambda n: (lambda x: x[:-1] + bytes([x[-1] ^ 1]) if x else x)(read(n))
    port = Slow(sim, lambda k: 0.0008)
    with pytest.raises(buslib.BusError):
        buslib.Bus(port).read_register(41, "Lock")
    assert port.clock < 0.003


@pytest.mark.parametrize("silent, most_ms", [(list(config.ARM_IDS), 22), (["left_knee"], 18), (list(config.ALL_IDS), 23)])
def test_servos_that_fall_silent_before_the_look_at_their_torque_do_not_hold_the_loop_up(walks, silent, most_ms):  # noqa: F811
    """An arm whose branch comes loose between the cycle's reading and that look: with a wait for a late answer of each, the legs got no
    new goal for a fifth of a second, in the middle of a step."""
    c, port, run = walks()
    ms, read, watches = [0.0], port.read, c._watches

    def timed(size):
        out = read(size)
        ms[0] += 1e3 * port.timeout if len(out) < size else 0.6 + 0.01 * len(out)
        return out
    port.read = timed

    def then_silent(*args):
        for name in silent:
            port.servos[config.ALL_IDS[name]].mute = True
        return watches(*args)
    run(20)
    c._watches, c.next_let_go, c.leg_turn = then_silent, 0.0, list(config.LEG_IDS).index("left_knee") - 1
    ms[0], asked = 0.0, c.hwi.bus.stats["asked_again"]
    run(1)
    assert c.hwi.bus.stats["asked_again"] - asked >= len(set(silent) & {*config.ARM_IDS, "left_knee"}) and ms[0] < most_ms, ms
    assert c.hwi.bus.patient                             # and outside the loop it waits


def test_stage_2s_bus_hurries_too():
    bus = buslib.Bus(duck([41]))
    arm = ArmBus(bus)
    arm.patient = False
    assert not bus.patient and not arm.patient


@pytest.mark.parametrize("hears", [False, True], ids=["unplugged", "hears but is not heard"])
@pytest.mark.parametrize("phase", range(0, 27, 5))
def test_a_park_after_a_silence_in_mid_step_moves_no_leg_at_once(walks, phase, hears):  # noqa: F811
    """The leg's goal at the silence is not known here to a cycle, and one that hears without being heard follows them all."""
    c, port, run = walks(settle=settle.Settle.predicted(load_arm(), saturation_data()))
    name = "left_knee"
    servo, zero, answer, dumb, turn = port.servos[config.LEG_IDS[name]], c.hwi.joints_offsets[name], port._answer, [False], [phase]
    port._answer = lambda s, *a, **k: None if dumb[0] and s is servo else answer(s, *a, **k)
    goal = lambda: math.degrees(ft.steps_to_rad(servo.get("Goal_Position")) - zero)
    stand = {n: ft.steps_to_rad(port.servos[i].true_position) - c.hwi.joints_offsets[n] for n, i in config.LEG_IDS.items()}

    def quiet(on):
        dumb[0] = on and hears
        return (name,) if on and not hears else ()

    def steps(n, on):
        for _ in range(n):
            run(1, mute=quiet(on))
            turn[0] += 1
            c.hwi.set_position_all(stand | {name: stand[name] + 0.25 * math.sin(2 * math.pi * turn[0] * config.LOOP_S / 0.54)})
            port.step(config.LOOP_S)
    steps(27, False)
    steps(40, True)
    run(1, "pause", mute=quiet(True))
    for on in (True, False):
        for _ in range(100):
            run(1, mute=quiet(on), stick=False)
            port.step(config.LOOP_S)
    assert math.degrees(c.hwi.goals[name]) == pytest.approx(goal(), abs=0.1)
    del c.still.update                                   # they stand still, by their readings
    at = [goal()]
    for n in range(100):
        run(1, *(["park"] if n == 0 else []), stick=False)
        at.append(goal())
        port.step(config.LOOP_S)
    assert max(abs(b - a) for a, b in zip(at, at[1:])) < 2.0


@pytest.mark.parametrize("names", [["left_knee"], list(config.LEG_IDS)], ids=["one", "both legs"])
def test_leg_servos_that_answer_once_and_are_gone_again_end_no_walk_and_cost_one_wait(walks, names):  # noqa: F811
    """The plug of a branch that flickers: they answer the cycle's reading, and not the question for their goals. The program ended there with
    a NameError, the legs in mid-stride: nobody had seen that question fail."""
    c, port, run = walks()
    c.hwi.set_position_all({n: ft.steps_to_rad(port.servos[i].true_position) - c.hwi.joints_offsets[n] for n, i in config.LEG_IDS.items()})
    run(3, mute=names)
    for n in names:
        port.servos[config.LEG_IDS[n]].mute = False
    ms, asked, read, write = [0.0], [0], port.read, port.write

    def timed(size):
        out = read(size)
        ms[0] += 1e3 * port.timeout if len(out) < size else 0.6 + 0.01 * len(out)
        return out

    def gone_again(data):
        asked[0] += 1
        for n in names:
            port.servos[config.LEG_IDS[n]].mute = asked[0] > 1
        return write(data)
    port.read, port.write, kept = timed, gone_again, dict(c.hwi.goals)
    c.hwi.reads = 4                                      # the next one asks the silent ones too
    c.hwi.read()
    assert not c.hwi.missing and c.hwi.goals == kept and asked[0] == 2 and ms[0] < 15, (asked, ms)


def test_a_goal_whose_answer_is_lost_is_asked_for_in_the_next_cycle(walks):  # noqa: F811
    """A plug that has just come back is where an answer gets lost, and with the walk paused nothing else would set that goal right."""
    name, (c, port, run) = "left_knee", walks()
    servo, zero = port.servos[config.LEG_IDS[name]], c.hwi.joints_offsets[name]
    stand = {n: ft.steps_to_rad(port.servos[i].true_position) - c.hwi.joints_offsets[n] for n, i in config.LEG_IDS.items()}
    c.hwi.set_position_all(stand)
    run(3, mute=(name,))
    servo.mute = False
    servo.set("Goal_Position", ft.rad_to_steps(stand[name] + zero + math.radians(10.0)))         # it heard, and nobody heard it
    asked, write = [0], port.write

    def lost(data):
        asked[0] += 1
        servo.mute = asked[0] == 2                       # the first answer of its goal
        return write(data)
    port.write, c.hwi.reads = lost, 4
    c.hwi.read()
    assert asked[0] == 2 and not c.hwi.missing and c.hwi.goals[name] == pytest.approx(stand[name])
    c.hwi.read()
    assert asked[0] == 4 and c.hwi.goals[name] == pytest.approx(stand[name] + math.radians(10.0), abs=0.002)
    c.hwi.read()
    assert asked[0] == 5                                 # and then no more


def test_a_leg_servo_that_lost_its_power_is_not_asked_for_a_goal_it_no_longer_has(walks):  # noqa: F811
    c, port, run = walks()
    name, stand = "left_knee", {n: ft.steps_to_rad(port.servos[i].true_position) - c.hwi.joints_offsets[n] for n, i in config.LEG_IDS.items()}
    c.hwi.set_position_all(stand)
    run(3, mute=(name,))
    port.servos[config.LEG_IDS[name]].mute = False
    assert c.hwi.quiet[config.LEG_IDS[name]] >= 2
    port.servos[config.LEG_IDS[name]].set("Goal_Position", 0)
    c.hwi.read()
    assert c.hwi.goals[name] == pytest.approx(stand[name]) and not c.hwi.missing


def test_a_port_that_fails_in_the_start_checks_ends_the_run_with_words(tmp_path, monkeypatch):
    sim, said = duck(list(config.ARM_IDS.values())), []
    write, written = sim.write, [0]

    def fails(data):
        written[0] += 1
        if written[0] > 9:
            raise OSError(5, "Input/output error")
        return write(data)
    sim.write = fails
    monkeypatch.setattr(cli, "_bus", lambda port: buslib.Bus(sim))
    args = types.SimpleNamespace(motions=str(library.MOTIONS), bench_study_fixture=True, sim=False,
                                 config=str(calibrated(tmp_path)), port="x", record=None, no_pad=True)
    assert cli._run(args, say=said.append, stdin=io.StringIO(""), max_cycles=5) == 1
    assert "push the board's USB plug home at both ends" in said[-1] and "may still hold from a run before: support the arm" in said[-1]


def test_a_shutdown_leaves_no_stiffness_to_be_sent(tmp_path):
    c, port, _ = controller(tmp_path, None)
    c.low_p_until, c.low_p_sent, c.powered = 1.0, True, True
    c._let_go(types.SimpleNamespace(messages=[], torque_off=True, halt=True))
    assert c.low_p_until is None and not c.low_p_sent


@pytest.mark.parametrize("ms", [6, 12])
def test_a_servo_that_answers_late_is_there_and_one_that_is_not_is_not(ms):
    """Stage 3 began with "silent: [46]" on a busy computer, and sent the builder to the gripper's plug."""
    bus = buslib.Bus(Slow(duck([41, 42]), lambda k: ms / 1000))
    assert bus.ping(41) and not bus.ping(43) and bus.ping(42)


class OneByOne(Slow):
    """Each servo's answer comes after the one before it, as on the wire."""
    def write(self, data):
        super().write(data)
        if self.on_its_way:
            comes, answer = self.on_its_way.pop()
            size = answer[3] + 4
            for at in range(0, len(answer), size):
                comes = max(comes, self.on_its_way[-1][0] if self.on_its_way else 0.0) + 0.0005
                self.on_its_way.append((comes, answer[at:at + size]))
        return len(data)


@pytest.mark.parametrize("ms", [0.8, 6.0, 10.0])
def test_an_answer_from_before_start_does_not_say_that_a_servo_has_let_go(tmp_path, ms):
    """Start asks which legs have no torque and gives it to them. What was still on its way then says that they have none."""
    c, port, _ = controller(tmp_path, None)
    late, said, write, asked = [0.0008], [], port.write, []
    slow = OneByOne(port, lambda k: late[0])
    slow.servos, c.hwi.bus.port, c.say = port.servos, slow, said.append

    def written(data):                                   # the first question for Torque_Enable alone is answered late
        if data[4] == ft.SYNC_READ and data[5] == ft.REGISTERS["Torque_Enable"][0]:
            asked.append(data)
            late[0] = ms / 1000 if len(asked) == 1 else 0.0008
        else:
            late[0] = 0.0008
        write(data)
    port.write = written
    c.hwi.set_kps([30] * 14)
    c.machine.mode, c.powered = "park", False
    for i in config.ALL_IDS.values():
        port.servos[i].set("Torque_Enable", 0)
    for k in range(60):
        start = slow.clock
        c.cycle(now=k * config.LOOP_S)
        slow.clock = max(slow.clock, start + config.LOOP_S)
    assert len(asked) > 2 and all(port.servos[i].get("Torque_Enable") for i in config.ALL_IDS.values())
    assert not c.let_go and not any("torque off" in str(line) for line in said), said


@pytest.mark.parametrize("in_the_loop", [False, True])
@pytest.mark.parametrize("ms", [0.9, 1.2, 1.7])
def test_a_late_state_answer_does_not_push_the_registers_answers_one_place_on(ms, in_the_loop):
    """Its first bytes were taken for a damaged answer to the next question, and from then on each register read as the one before it."""
    sim = duck([41, 42, 43])
    bus = buslib.Bus(Slow(sim, lambda k: {0: 0.006, 1: ms / 1000}.get(k, 0.0012)))
    bus.patient = not in_the_loop
    assert bus.read_twice([41, 42, 43])[1] == []
    bus.patient = True
    want = {n: sim.servos[41].get(n) for n in NAMES}
    assert bus.read_registers(41, NAMES) == want


def test_the_walks_write_does_not_wait_for_what_the_loops_question_still_owes():
    sim = duck([41, 42])
    sim.servos[42].mute = True
    bus = buslib.Bus(Slow(sim, lambda k: 0.0008))
    bus.patient = False
    assert bus.read_twice([41, 42])[1] == [42]
    bus.patient, before = True, bus.port.clock
    bus.sync_write("Goal_Position", {41: 2000})
    assert bus.port.clock == before and sim.servos[41].get("Goal_Position") == 2000


@pytest.mark.parametrize("lost, heard", [(2, True), (3, False)])
def test_where_none_is_heard_that_was_heard_a_moment_ago_all_are_asked_once_more(walks, lost, heard):  # noqa: F811
    """A computer or a servo board that is busy for a hundredth of a second stopped the arm, and the stop button was asked about.
    One that is off costs one long turn, and no more."""
    c, port, _ = walks()
    assert c.hwi.read()
    asked, read = [], port.read

    def deaf(size):
        data = read(size)
        asked.append(size)
        return b"" if len([n for n in asked if n < 512]) <= lost else data         # 512: what is waited out
    port.read = deaf
    assert c.hwi.read() is heard and len(asked) == 4 and len(c.hwi.missing) == (0 if heard else 17), (asked, c.hwi.missing)
    if not heard:
        port.read = lambda size: asked.append(size) or read(size) and b""
        c.hwi.read()
        assert len(asked) == 5


def test_the_arm_alone_on_its_stand_is_asked_once_more_too():
    port = duck(list(config.ARM_IDS.values()))
    hwi = ArmOnly(buslib.Bus(port), types.SimpleNamespace(json_config=None), np.zeros(10))
    assert hwi.read()
    asked, read = [], port.read

    def deaf(size):
        data = read(size)
        asked.append(size)
        return b"" if len([n for n in asked if n < 512]) <= 2 else data
    port.read = deaf
    assert hwi.read() and len(asked) == 4


def test_a_bus_that_flickers_does_not_get_one_long_turn_after_the_other(walks):  # noqa: F811
    """Each third question was heard, so no servo ever counted as silent, and the walk went on at 58 ms a turn."""
    c, port, _ = walks()
    assert c.hwi.read()
    asked, seen, read = [0], [], port.read

    def flickers(size):
        data = read(size)
        if size >= 512:
            return b""
        asked[0] += 1
        return b"" if asked[0] <= 2 else data
    port.read = flickers
    for _ in range(100):
        asked[0] = 0
        c.hwi.read()
        seen.append((asked[0], len(c.hwi.missing)))
    assert sum(n >= 3 for n, _ in seen) <= 2 and sum(m == 17 for _, m in seen) >= 49, seen


def test_an_answer_to_the_loops_second_question_is_waited_out_too():
    """The second question was served by the first one's late answer, and its own came after what had been waited for."""
    sim = duck([41, 42, 43])
    bus = buslib.Bus(Slow(sim, lambda k: {0: 0.006, 1: 0.011}.get(k, 0.0012)))
    with buslib.hurried(bus):
        assert bus.read_twice([41, 42, 43])[1] == []
    want = {n: sim.servos[41].get(n) for n in NAMES}
    assert bus.read_registers(41, NAMES) == want


def test_servos_that_answer_late_are_there():
    """A stop that spoke of the one that is missing was told as the stop button, for the others were not waited for."""
    sim = duck(list(config.ARM_IDS.values()))
    sim.servos[46].mute = True
    assert stage.heard_from_none(types.SimpleNamespace(bus=lambda: buslib.Bus(Slow(sim, lambda k: 0.014))), 2) is None
    for servo in sim.servos.values():
        servo.mute = True
    assert stage.heard_from_none(types.SimpleNamespace(bus=lambda: buslib.Bus(Slow(sim, lambda k: 0.014))), 2).what == "no servo answers"


@pytest.mark.parametrize("ms", [6, 10])
def test_a_usb_that_answers_late_does_not_stop_the_arm_that_is_timed(ms):
    """The question to one servo has a shorter time than the loop's to all, and the late answer was taken for that to the next."""
    sim = duck(list(config.ARM_IDS.values()))
    rig = types.SimpleNamespace(bus=lambda bus=buslib.Bus(Slow(sim, lambda k: ms / 1000)): bus)
    stage_arm.bus_cost(rig, list(sim.servos), repeats=5)
    sim.servos[44].mute = True
    with pytest.raises(stage.Stop, match="44"):
        stage_arm.bus_cost(rig, list(sim.servos), repeats=5)
