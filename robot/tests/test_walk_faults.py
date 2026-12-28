"""What goes wrong while the policy walks, and how the program ends: a fall with a silent servo, a servo that lets go, a plug that
comes and goes, Ctrl-C, a terminal or a port that is gone. Each of these once put the simulated robot down or left it walking."""

import gc
import math
import os
import signal
import sys
import types

import numpy as np
import pytest

from soduck import config, simbus
from soduck import controller as controlled
from soduck import feetech as ft
from soduck import gamepad as gp
from soduck import settle
from soduck.arm import load_arm
from soduck.cli import saturation_data
from soduck.modes import OWN_STOP_S

from test_policy_in_walk import STICK, controller, rocking
from test_program import HUB, PARK
from test_walk import FakeImu, START, live_walker, needs_upstream

KNEE = config.LEG_IDS["left_knee"]


@pytest.fixture
def walks(tmp_path):
    """run(cycles, ...) goes on with a walk whose stick is held over; run.said is what the program told."""
    def begin(imu=rocking, **options):
        c, port, _ = controller(tmp_path, imu, **options)
        c.still.update, c.raw, c.say = lambda *a: False, (0.0, 0.0), lambda text: run.said.append(text)
        k = [0]

        def run(cycles, *kinds, mute=(), stick=True):
            """kinds: pressed or typed in the first of these cycles. Returns the steps."""
            steps = []
            for n in range(cycles):
                for name, i in config.ALL_IDS.items():
                    port.servos[i].mute = name in (mute(k[0]) if callable(mute) else mute)
                c.inject += [STICK] * stick + [gp.Intent(kind) for kind in kinds if n == 0]
                steps.append(c.cycle(now=k[0] * config.LOOP_S))
                k[0] += 1
            return steps
        run.said = []
        run(20)
        return c, port, run
    return begin


def speed(step):
    return step.commands[0] if step.policy else 0.0


# ------------------------------------------------------------------ what the legs do
@pytest.mark.parametrize("mute", [(), ("left_ankle",), ("shoulder_pitch",)])
def test_a_fall_moves_no_leg_whichever_servo_is_silent(walks, mute):
    """The pose sent before the walk is the hub: at full stiffness ten legs would snap to it, into the hands that hold the robot."""
    c, port, run = walks()
    c.machine._goal = HUB.copy()
    stride = HUB[:10] + np.radians([0, 5, 20, -25, 10, 0, 5, -20, 25, -10])
    for n, a in zip(config.STUDY_LEGS, stride):
        port.servos[config.LEG_IDS[n]].true_position = ft.rad_to_steps(a)
        port.servos[config.LEG_IDS[n]].set("Present_Position", ft.rad_to_steps(a))
    c.hwi.set_legs(stride)
    run(40, mute=mute)
    c.fall.fallen = True
    run(5, mute=mute)
    assert c.machine.mode == "fallen"
    assert max(abs(math.degrees(c.hwi.goals[n] - a)) for n, a in zip(config.STUDY_LEGS, stride)) < 0.5


def test_a_start_beside_servos_that_still_hold_makes_no_leg_soft(tmp_path):
    for holding in (True, False):
        c, port, _ = controller(tmp_path, None)
        c.hwi.set_kps([30] * 14)
        c.machine.mode, c.powered = "park", False
        for i in config.ALL_IDS.values():
            port.servos[i].set("Torque_Enable", int(holding))
        seen = []
        for k in range(100):
            c.cycle(now=k * config.LOOP_S)
            seen.append(port.servos[KNEE].get("P_Coefficient"))
        assert min(seen) == (30 if holding else controlled.LOW_P) and seen[-1] == 30


def test_the_legs_that_are_limp_at_the_start_stiffen_gently_though_another_holds(tmp_path):
    c, port, _ = controller(tmp_path, None)
    c.hwi.set_kps([30] * 14)
    c.machine.mode, c.powered = "park", False
    for i in config.ALL_IDS.values():
        port.servos[i].set("Torque_Enable", int(i == KNEE))
    c.cycle(now=0.0)
    assert {i: port.servos[i].get("P_Coefficient") for i in config.LEG_IDS.values()} == {i: 30 if i == KNEE else controlled.LOW_P for i in config.LEG_IDS.values()}


@pytest.mark.parametrize("lost", [1, 2])
def test_one_lost_write_leaves_no_leg_soft(tmp_path, lost):
    c, port, _ = controller(tmp_path, None)
    c.hwi.set_kps([30] * 14)
    c.machine.mode, c.powered = "park", False
    for i in config.ALL_IDS.values():
        port.servos[i].set("Torque_Enable", 0)
    write, dropped = port.write, []

    def lossy(data):
        q = ft.parse_instruction(data)
        if q and q[1] == ft.SYNC_WRITE and q[2][0] == ft.REGISTERS["P_Coefficient"][0] and q[2][3] == 30 and len(dropped) < lost:
            dropped.append(1)
            return len(data)
        return write(data)
    port.write = lossy
    for k in range(150):
        c.cycle(now=k * config.LOOP_S)
    assert len(dropped) == lost and port.servos[KNEE].get("P_Coefficient") == (30 if lost == 1 else controlled.LOW_P)


def drops_the_first(port, register):
    """The first write of this register to many servos is lost on the wire. Nothing would have answered it."""
    write, lost = port.write, []

    def lossy(data):
        if data[4] == ft.SYNC_WRITE and data[5] == ft.REGISTERS[register][0] and not lost:
            lost.append(1)
            return len(data)
        return write(data)
    port.write = lossy
    return lost


@pytest.mark.parametrize("register", ["P_Coefficient", "Goal_Position"])
def test_one_lost_write_before_the_torque_lets_no_leg_jump(tmp_path, register):
    """The goal of a servo after a power cycle is 0: with the torque it would swing there, and at full stiffness."""
    c, port, _ = controller(tmp_path, None)
    c.hwi.set_kps([30] * 14)
    c.machine.mode, c.powered = "park", False
    for servo in port.servos.values():
        servo.power_cycle()
    lost, before = drops_the_first(port, register), {i: port.servos[i].true_position for i in config.LEG_IDS.values()}
    c.cycle(now=0.0)
    assert lost and all(port.servos[i].get("P_Coefficient") == controlled.LOW_P for i in before)
    for k in range(1, 20):
        port.step(config.LOOP_S)
        c.cycle(now=k * config.LOOP_S)
    assert all(abs(port.servos[i].true_position - at) < 40 for i, at in before.items())


def test_a_leg_silent_while_the_others_stiffen_does_not_stay_soft(tmp_path):
    """Its plug loose for a second, just as the gains go out: it would carry the robot at a fraction of its stiffness, and nothing says so."""
    c, port, _ = controller(tmp_path, None)
    c.hwi.set_kps([30] * 14)
    c.machine.mode, c.powered = "park", False
    for i in config.ALL_IDS.values():
        port.servos[i].set("Torque_Enable", 0)
    for k in range(200):
        port.servos[KNEE].mute = 25 <= k < 100
        c.cycle(now=k * config.LOOP_S)
        if k == 90:                                      # the others do not wait for it
            assert port.servos[config.LEG_IDS["right_knee"]].get("P_Coefficient") == 30 and port.servos[KNEE].get("P_Coefficient") == controlled.LOW_P
    assert port.servos[KNEE].get("P_Coefficient") == 30 and c.low_p_until is None


# ------------------------------------------------------------------ the walk ends
@pytest.mark.parametrize("name, silent_bits", [("left_knee", False), ("right_hip_yaw", True), ("shoulder_pitch", False)])
def test_a_servo_that_lets_go_ends_the_walk(walks, name, silent_bits):
    c, port, run = walks()
    servo = port.servos[config.ALL_IDS[name]]
    if silent_bits:                                      # a servo that says nothing of it: each leg's is asked in its turn
        servo.set("Torque_Enable", 0)
    else:
        servo.let_go()
    steps = run(round(11.0 * config.LOOP_HZ))
    stops = next(k for k, s in enumerate(steps) if speed(s) == 0.0) * config.LOOP_S
    assert stops < (10.5 if silent_bits else 1.1) and speed(steps[-1]) == 0.0
    assert any("torque off by itself" in t for t in run.said) and any("Hold the robot by its body" in t for t in run.said)


@pytest.mark.parametrize("name", ["left_knee", "shoulder_pitch"])
@pytest.mark.parametrize("bit", [2, 5])
def test_an_overloaded_servo_that_holds_on_with_a_fifth_of_its_torque_ends_the_walk_too(walks, name, bit):
    """The maker's table has it so, and the program waited for a register that then may never read off."""
    c, port, run = walks()
    servo = port.servos[config.ALL_IDS[name]]
    servo.let_go(bit, keeps=200)
    steps = run(100)
    assert servo.get("Torque_Enable") == 1
    assert next(k for k, s in enumerate(steps) if speed(s) == 0.0) * config.LOOP_S < 0.5
    assert any("torque off by itself" in t for t in run.said)
    run(100, "pause")                                    # nor does anybody walk on with it
    assert speed(run(60)[-1]) == 0.0


@pytest.mark.parametrize("name", ["left_knee", "shoulder_pitch"])
@pytest.mark.parametrize("keeps", [None, 200])
def test_a_jammed_servo_that_pushes_again_with_every_goal_ends_the_walk(walks, monkeypatch, name, keeps):
    """By the data sheet the next position command clears an overload, and the walk sends fifty a second: it pushed for two seconds, let go for one
    cycle and pushed again, each time in one reading, and nothing said so until the servo was hot."""
    from soduck import simbus
    monkeypatch.setattr(simbus, "GOAL", ["on", "clears"])
    c, port, run = walks()
    servo = port.servos[config.ALL_IDS[name]]

    def gives_way():
        servo.let_go(keeps=keeps)
        run(1)
        c.hwi.set_legs(HUB[:10])                         # as the walking script does it every cycle, with the policy's
    for _ in range(3):                                   # once in a while may be a stumble
        gives_way()
        assert speed(run(round((controlled.AGAIN_S + 1) / config.LOOP_S))[-1]) > 0.05 and servo.get("Torque_Enable") and not servo.get("Status"), run.said[-3:]
    for _ in range(2):
        gives_way()
        steps = run(100)
    assert speed(steps[-1]) == 0.0 and any(f"servo {servo.id}: torque off by itself" in t for t in run.said), run.said[-3:]


def test_an_overload_that_comes_and_goes_is_told_too_and_the_grippers_ends_no_walk(walks):
    c, port, run = walks()
    read, n = c.hwi.bus.read_twice, [0]

    def flickers(*args, **more):
        found, missing, errors = read(*args, **more)
        n[0] += 1
        return found, missing, errors | {config.ARM_IDS[config.JAW]: 1 << 5} | ({KNEE: 1 << 5} if n[0] > 150 and n[0] % 2 else {})
    c.hwi.bus.read_twice = flickers
    assert speed(run(140)[-1]) > 0.05 and not any("torque off" in t for t in run.said)
    assert speed(run(100)[-1]) == 0.0 and any(f"servo {KNEE}: torque off by itself, or down to a little of it (overload)" in t for t in run.said)


def test_one_garbled_status_byte_ends_no_walk(walks):
    c, port, run = walks()
    read = c.hwi.bus.read_twice
    n = [0]

    def garbled(*args, **more):
        found, missing, errors = read(*args, **more)
        n[0] += 1
        return found, missing, errors | ({13: 1 << 5} if n[0] % 20 == 0 else {}) | {i: 1 | 1 << 4 for i in found if i != 13}      # a full battery, and "torque on" by some tables
    c.hwi.bus.read_twice = garbled
    assert speed(run(150)[-1]) > 0.05 and not any("torque off" in t for t in run.said)


@pytest.mark.parametrize("locked", [0, 1])
def test_the_soft_start_is_never_saved(tmp_path, locked):
    """One table has a servo's lock open after power-on: then each start would write the low stiffness to its store, and a cut there leaves soft legs."""
    c, port, _ = controller(tmp_path, None)
    c.machine.mode, c.powered = "park", False
    for servo in port.servos.values():
        servo.starts_locked = locked
        servo.power_cycle()
        servo.set("P_Coefficient", 32)
        servo.saved[:] = servo.mem[:len(servo.saved)]
    write, lost = port.write, []

    def lossy(data):                                     # the first one is lost on the wire, and nothing would have answered it
        if data[4] == ft.SYNC_WRITE and data[5] == ft.REGISTERS["Lock"][0] and not lost:
            lost.append(1)
            return len(data)
        return write(data)
    port.write = lossy
    c.cycle(now=0.0)
    assert lost
    legs = [port.servos[i] for i in config.LEG_IDS.values()]
    assert any(s.get("P_Coefficient") < 32 for s in legs)
    for s in legs:
        s.power_cycle()
        assert s.get("P_Coefficient") == 32


@pytest.mark.parametrize("name", ["left_knee", "right_hip_yaw", "shoulder_pitch"])
def test_nobody_walks_on_a_servo_that_has_let_go_until_it_reads_with_its_torque(walks, name):
    """It is looked for once a second, a leg's once in ten: between two looks A used to walk the robot on it."""
    c, port, run = walks()
    servo = port.servos[config.ALL_IDS[name]]
    servo.set("Torque_Enable", 0)
    run(round(11.0 * config.LOOP_HZ))
    assert c.machine.paused
    for wait in (110, 130, 170, 115):
        run(wait)
        assert not any(speed(s) for s in run(100, "pause"))
    servo.set("Torque_Enable", 1)
    run(150)
    assert speed(run(20, "pause")[-1]) > 0


def test_a_hot_servo_ends_the_walk_and_is_told_once_a_second(walks):
    c, port, run = walks(temperature_limits=dict.fromkeys(config.ALL_IDS.values(), 70))
    port.servos[KNEE].set("Present_Temperature", 61)
    steps = run(500)
    assert speed(steps[3]) == 0.0 == speed(steps[-1]) and c.machine.paused
    assert 9 <= sum("too hot" in t for t in run.said) <= 12
    run(150, "pause")                                    # A does not walk on it
    assert c.machine.paused


def test_legs_that_are_warm_finish_a_walk_and_start_none(walks):
    """A knee near the watch's figure would end the next walk in mid-room: it is told before."""
    c, port, run = walks(temperature_limits=dict.fromkeys(config.ALL_IDS.values(), 70))
    port.servos[config.ARM_IDS["wrist_roll"]].set("Present_Temperature", 50)       # the arm's do not count
    port.servos[KNEE].set("Present_Temperature", 47)
    assert speed(run(300)[-1]) > 0 and not any("cool below" in t for t in run.said)
    run(200, "pause")
    assert c.machine.paused
    assert not any(speed(s) for s in run(200, "pause")) and c.machine.paused
    assert [t for t in run.said if "cool below" in t] == ["the left knee reads 47 C: let the legs cool below 45 before the next walk"]
    port.servos[KNEE].set("Present_Temperature", 44)
    assert speed(run(150, "pause")[-1]) > 0


def test_a_battery_that_stays_critical_ends_the_walk_and_a_peak_does_not(walks):
    c, port, run = walks()

    def volts(v):
        for servo in port.servos.values():
            servo.set("Present_Voltage", round(10 * v))
    volts(7.4)
    assert speed(run(300)[-1]) > 0
    volts(6.4)
    assert speed(run(100)[-1]) > 0                       # two seconds of it are the sag of some steps
    volts(7.4)
    assert speed(run(300)[-1]) > 0
    volts(6.4)
    steps = run(400)
    assert speed(steps[-1]) == 0.0 and next(k for k, s in enumerate(steps) if not speed(s)) * config.LOOP_S == pytest.approx(4.7, abs=0.7)
    assert not any(speed(s) for s in run(200, "pause")) and sum("battery critical: not walking" in t for t in run.said) == 2
    volts(7.4)
    run(200)
    assert speed(run(20, "pause")[-1]) > 0


@pytest.mark.parametrize("flat, of, ends", [(1, 2, True), (3, 4, True), (1, 4, False)])
def test_a_battery_that_reads_critical_every_other_second_ends_the_walk_too(walks, flat, of, ends):
    c, port, run = walks()
    second, steps = [0], []
    for second in range(40):
        for servo in port.servos.values():
            servo.set("Present_Voltage", 65 if second % of < flat else 74)
        steps += run(50)
    assert (not speed(steps[-1])) == ends


def test_nobody_walks_on_from_a_stand_once_the_battery_reads_critical(walks):
    c, port, run = walks()
    run(120, "pause")
    for servo in port.servos.values():
        servo.set("Present_Voltage", 64)
    while c.battery.level != "critical":
        run(1)
    assert c.machine._critical_s < 0.1 and not any(speed(s) for s in run(60, "pause"))


def test_a_robot_started_colder_than_at_stage_3_walks_only_on_more_battery(walks):
    """The walk's own warmth changes nothing afterwards, and one sensor that reads nonsense neither."""
    c, port, run = walks()
    c.battery_at_stage_3 = {"dip_v": 1.5, "walks_from_v": 7.7, "coldest_c": 40}         # warm from the work before: counted as 25
    for servo in port.servos.values():
        servo.set("Present_Temperature", 15)
    port.servos[41].set("Present_Temperature", 1)
    run(5)
    assert c.machine.walks_from_v == pytest.approx(6.2 + 1.5 * 1.3) and c.machine.colder_by == 10 and c.battery_at_stage_3 is None
    for servo in port.servos.values():
        servo.set("Present_Temperature", 38)
        servo.set("Present_Voltage", 79)
    run(150, "pause")
    assert not any(speed(s) for s in run(60, "pause"))
    assert any("needs 8.2 V: charge it. It is 10 degrees colder than at stage 3" in t for t in run.said), run.said[-5:]


def test_a_walk_starts_only_on_the_battery_that_stage_3_asks_for(walks):
    """Its sag at a walk's peaks is this battery's own: at 6.7 V a weak one takes the Pi down with it."""
    c, port, run = walks()
    c.machine.walks_from_v = 7.7
    run(150, "pause")
    for volts, walks_on in ((7.6, False), (7.8, True)):
        for servo in port.servos.values():
            servo.set("Present_Voltage", round(10 * volts))
        run(60)
        assert any(speed(s) for s in run(60, "pause")) == walks_on
    assert any("7.6 V" in t and "7.7 V" in t for t in run.said)


def test_a_asks_each_leg_whether_it_still_holds(walks):
    """A leg servo that let go without a word while the robot stood: found before the first step."""
    c, port, run = walks()
    run(100, "pause")
    assert c.machine.held
    c.next_let_go = 1e9
    port.servos[config.LEG_IDS["right_hip_roll"]].set("Torque_Enable", 0)
    assert not any(speed(s) for s in run(200, "pause"))


def test_a_hot_arm_does_not_end_the_steps_on_a_silent_leg(walks):
    c, port, run = walks(temperature_limits=dict.fromkeys(config.ALL_IDS.values(), 70))
    run(30, mute=("left_knee",))
    port.servos[config.ARM_IDS["wrist_roll"]].set("Present_Temperature", 65)
    assert speed(run(50, mute=("left_knee",))[-1]) == pytest.approx(0.08) and c.machine.stepping_on


def test_no_silent_leg_is_asked_whether_it_let_go(walks):
    """The answer that does not come would cost the loop its time, twice."""
    c, port, run = walks()
    gone, asked, read = list(config.LEG_IDS)[:3], [], c.hwi.bus.read_each
    run(20, mute=gone)
    c.hwi.bus.read_each = lambda ids, name: asked.extend(ids) or read(ids, name)
    run(1100, mute=gone)
    assert len(set(asked)) == 14 and not set(asked) & {config.LEG_IDS[n] for n in gone}


def test_the_steps_on_a_silent_leg_end_once_the_robot_is_in_the_hands(walks):
    c, port, run = walks()
    run(30, mute=("left_knee",))
    assert c.machine.stepping_on
    c.feet = lambda: (False, False)
    run(round(2.5 / config.LOOP_S), mute=("left_knee",))
    assert c.machine.held and not c.machine.stepping_on


@pytest.mark.parametrize("walked", [True, False])
def test_only_a_robot_in_its_stride_steps_on_as_the_program_ends(walks, walked):
    c, port, run = walks()
    if not walked:
        run(5, stick=False)
        c.still.update = lambda *a: True                 # told to stand, and it stands
        run(5, stick=False)
    run(5, mute=("left_knee",), stick=walked)            # not yet long enough for the walk to have ended by it
    assert c.missed and not c.machine.held
    said = []
    controlled.to_a_stand(c, lambda: run(1, mute=("left_knee",), stick=False)[0] and None, said.append)
    assert c.machine.held and any("Take hold of the robot" in t for t in said) == walked


@pytest.mark.parametrize("why", ["A was pressed", "the arm's servo"])
def test_no_steps_as_the_program_ends_where_a_stop_is_no_fall(walks, why):
    c, port, run = walks()
    gone = ("wrist_roll",) if why == "the arm's servo" else ("left_knee",)
    run(3, *(["pause"] if why == "A was pressed" else []), mute=gone)
    assert c.missed and not c.machine.held
    said = []
    controlled.to_a_stand(c, lambda: run(1, mute=gone, stick=False)[0] and None, said.append)
    assert c.machine.held and not said


def test_a_leg_servo_that_answers_again_goes_on_from_the_goal_it_really_got(walks):
    """The steps on its silence send goals that it never hears. A park that took them as in force moved the leg by the difference
    within one cycle, 6 degrees (random_faults.py walks 1000009)."""
    arm = load_arm()
    c, port, run = walks(settle=settle.Settle.predicted(arm, saturation_data()))
    name = "left_hip_pitch"
    servo, zero = port.servos[config.LEG_IDS[name]], c.hwi.joints_offsets[name]
    goal = lambda: math.degrees(ft.steps_to_rad(servo.get("Goal_Position")) - zero)
    stand = {n: ft.steps_to_rad(port.servos[i].true_position) - c.hwi.joints_offsets[n] for n, i in config.LEG_IDS.items()}
    c.hwi.set_position_all(stand)
    got = goal()
    run(40, mute=(name,))
    c.hwi.set_position_all(stand | {name: stand[name] + math.radians(6.0)})
    assert goal() == got and math.degrees(c.hwi.goals[name]) == pytest.approx(got, abs=0.1)
    run(1, "pause", mute=(name,))
    run(200, stick=False)                                # the plug is back, and the legs are held as they are
    del c.still.update                                   # and stand still, by their readings
    at = [goal()]
    for n in range(200):
        run(1, *(["park"] if n == 0 else []), stick=False)
        at.append(goal())
    assert c.machine.mode in ("moving", "park") and max(abs(b - a) for a, b in zip(at, at[1:])) < 0.5
    c.hwi.set_position_all(stand | {name: stand[name] + math.radians(6.0)})
    assert goal() == pytest.approx(got + 6.0, abs=0.1) and math.degrees(c.hwi.goals[name]) == pytest.approx(got + 6.0, abs=0.1)


def test_each_time_a_leg_goes_silent_the_steps_go_on_for_their_whole_time(walks):
    c, port, run = walks()
    for _ in range(2):
        assert speed(run(400, mute=("left_knee",))[-1]) == pytest.approx(0.08)
        run(200)                                         # the plug is back: it stands
        run(150, stick=False)
        run(1, "pause", stick=False)
        assert speed(run(60)[-1]) > 0.08


def loses_the_first(port, register, value):
    write, dropped = port.write, []

    def lossy(data):
        q = ft.parse_instruction(data)
        if q and q[1] == ft.SYNC_WRITE and q[2][0] == ft.REGISTERS[register][0] and q[2][3] == value and not dropped:
            dropped.append(1)
            return len(data)
        return write(data)
    port.write = lossy
    return dropped


def test_the_torque_goes_off_and_a_fall_softens_the_arm_though_one_write_is_lost(walks):
    c, port, run = walks()
    c.fall_limits = dict.fromkeys(config.ARM_IDS.values(), 150)
    c.hwi.set_legs(HUB[:10])
    lost = loses_the_first(port, "Torque_Limit", 150)
    c.fall.fallen = True
    run(3)
    assert lost and {port.servos[i].get("Torque_Limit") for i in config.ARM_IDS.values()} == {150}
    c, port, run = walks()
    c.hwi.set_legs(HUB[:10])
    c.machine.mode, c.machine.hold = "park", PARK.copy()
    lost = loses_the_first(port, "Torque_Enable", 0)
    assert run(1, "shutdown", stick=False)[0].halt
    assert lost and not any(s.get("Torque_Enable") for s in port.servos.values())


def test_stop_typed_in_walk_stops_and_never_starts(walks):
    c, port, run = walks()
    assert speed(run(5, "stop")[-1]) == 0.0 and c.machine.paused
    run(150, "stop")
    assert c.machine.paused
    c.machine.paused = c.machine.held = False
    run(5)
    run(30, mute=("left_knee",))
    assert c.machine.stepping_on
    assert speed(run(5, "stop", mute=("left_knee",))[-1]) == 0.0 and not c.machine.stepping_on


@pytest.mark.parametrize("wait_s, walks_on", [(2.4, False), (OWN_STOP_S + 2.4, True)])
def test_the_a_that_was_asked_for_does_not_start_the_walk_again(walks, wait_s, walks_on):
    """"Take hold of its body, then press A." The servo is back, and the robot has stopped, before the hand is there."""
    c, port, run = walks()
    run(50, mute=("left_knee",))
    assert c.machine.stepping_on
    run(round(wait_s * config.LOOP_HZ))                  # it counts as back 2 s after its first answer
    assert c.machine.paused
    steps = run(100, "pause")
    assert any(speed(s) > 0 for s in steps) == walks_on
    assert any("Hands off, A again walks on" in t for t in run.said) == (not walks_on)


# ------------------------------------------------------------------ a plug that comes and goes
@pytest.mark.parametrize("every, ends", [(2, True), (4, True), (5, True), (10, True), (50, False)])
def test_a_servo_that_misses_many_readings_ends_the_walk(walks, every, ends):
    c, port, run = walks()
    steps = run(1500, mute=lambda k: ("left_knee",) if k % every == 0 else ())
    assert (speed(steps[-1]) == 0.0) == ends


def test_a_servo_that_stays_silent_costs_the_loop_its_time_only_now_and_then(walks):
    for gone, most in ((("left_knee",), 26), (tuple(config.ARM_IDS), 26)):
        c, port, run = walks()
        run(50, mute=gone)
        before, waited = c.hwi.bus.stats["missed"], 0
        for _ in range(100):
            run(1, mute=gone)
            waited += c.hwi.bus.stats["missed"] > before
            before = c.hwi.bus.stats["missed"]
            assert set(c.hwi.missing) == {config.ALL_IDS[n] for n in gone}
        assert 15 <= waited <= most
        run(10)
        assert not c.hwi.missing                         # and it is seen when it answers again


def test_a_flaky_plug_does_not_write_the_hours_at_every_cycle(tmp_path, monkeypatch):
    from soduck import upkeep
    now = [100.0]
    monkeypatch.setattr(upkeep, "time", types.SimpleNamespace(monotonic=lambda: now[0], strftime=upkeep.time.strftime))
    h, saves = upkeep.Hours(tmp_path / "h.json"), []
    save = h.save
    h.save = lambda sync=True: saves.append(now[0]) or save(sync)
    for k in range(501):
        h.saw({}, {KNEE: "did not answer"} if k % 2 else {}, False)
        h.file()
        now[0] += config.LOOP_S
    assert 9 <= len(saves) <= 12
    now[0] += 1.0
    h.saw({}, {}, False)
    h.file()
    assert upkeep.Hours(tmp_path / "h.json").data["since"]["trips"][f"{KNEE}: did not answer"] == 250


def test_a_leg_whose_plug_flickered_before_the_walk_is_stepped_on_too(walks):
    c, port, run = walks()
    run(60, stick=False, mute=lambda k: ("left_knee",) if k % 7 == 0 else ())
    run(60, mute=lambda k: ("left_knee",) if k % 7 == 0 else ())
    assert speed(run(30, mute=("left_knee",))[-1]) == pytest.approx(0.08)


@pytest.mark.parametrize("how", ["link", "park"])
def test_the_end_of_the_steps_is_told_when_the_link_or_a_park_ends_them(walks, how):
    c, port, run = walks()
    run(30, mute=("left_knee",))
    assert c.machine.stepping_on
    if how == "link":
        c.pad, c.pad_seen = types.SimpleNamespace(latest=None), True
    run(200, *(["park"] if how == "park" else []), mute=("left_knee",), stick=False)
    assert any("hold the robot by its body: it stops" in t for t in run.said) and not c.machine.stepping_on
    if how == "park":                                    # a leg that is not read never reads as standing still
        run(200, mute=("left_knee",))                    # a gamepad says "walk" in every cycle, whatever its stick does
        assert sum("the park waits for it" in t for t in run.said) == 1
        run(1, "pause", mute=("left_knee",), stick=False)
        assert sum("the park waits for it" in t for t in run.said) == 2
        run(1, "stop", mute=("left_knee",), stick=False)
        assert not c.machine.parking


# ------------------------------------------------------------------ the program ends, or something under it does
def walked_to(tmp_path, monkeypatch, cycles, **options):
    walker, said = live_walker(tmp_path, monkeypatch, 10 ** 9, START, **options)
    c = walker.controller
    c._read_soles = lambda: setattr(c, "raw", (0.0, 0.0))
    walker.begin()
    for k in range(cycles):
        if k > 180:
            c.inject.append(STICK)
        walker.once()
    assert walker.last_commands[0] > 0 and not c.machine.held
    return walker, c


@needs_upstream
def test_a_robot_in_somebodys_hands_does_not_balance_on_them(tmp_path, monkeypatch):
    """Snatched up while it walked, the policy went on; and A pressed by a sleeve on the way to the floor began it."""
    walker, c = walked_to(tmp_path, monkeypatch, 240)
    c.feet = lambda: (False, False)
    for _ in range(round(4.0 * config.LOOP_HZ)):
        c.inject.append(STICK)
        walker.once()
    assert held_up(walker, c) and sum("neither foot switch" in t for t in c.messages) == 1, list(c.messages)[-4:]
    c.inject.append(gp.Intent("pause"))
    walker.once()
    for _ in range(50):
        walker.once()
    assert held_up(walker, c) and sum("neither foot switch" in t for t in c.messages) == 2
    c.feet = lambda: (True, True)
    for _ in range(20):
        walker.once()
    c.inject.append(gp.Intent("pause"))
    walker.once()
    assert not c.machine.paused


def held_up(walker, c):
    return c.machine.mode == "walk" and c.machine.held and all(s.get("Torque_Enable") == 1 for s in walker.hwi.bus.port.servos.values())


@needs_upstream
@pytest.mark.parametrize("again", [False, True])
def test_ctrl_c_brings_the_robot_to_a_stand(tmp_path, monkeypatch, again):
    before = signal.signal(signal.SIGINT, signal.default_int_handler)        # a shell's background job starts with it ignored
    walker, c = walked_to(tmp_path, monkeypatch, 240)
    once, n = walker.once, [0]

    def pressed():
        n[0] += 1
        if n[0] == 5:
            raise KeyboardInterrupt
        if n[0] == 20 and again:
            os.kill(os.getpid(), signal.SIGINT)
        return once()
    walker.once, walker.begin = pressed, lambda: None
    shook = []
    c.shake = lambda: shook.append(held_up(walker, c))
    walker.run()
    assert held_up(walker, c) and n[0] > 20
    assert shook[-1:] == [True]                              # whoever holds the gamepad does not see that the PC's line is gone
    after = signal.signal(signal.SIGINT, before)
    assert after is signal.default_int_handler


@needs_upstream
def test_the_program_does_not_end_before_a_slow_stand_is_held(tmp_path, monkeypatch):
    """In the simulation the policy balances for up to 3.4 s after a stop, until the soles are read."""
    walker, c = walked_to(tmp_path, monkeypatch, 240)
    since = [0]

    def slowly(status):
        since[0] += c.machine.paused
        c.machine.held = since[0] > 3.5 * config.LOOP_HZ
        return c.machine.held
    c.machine._policy_off = slowly
    controlled.to_a_stand(c, walker.once, controlled.heard)
    assert held_up(walker, c)


@needs_upstream
def test_a_terminal_that_is_gone_cuts_no_stop_short(tmp_path, monkeypatch):
    walker, c = walked_to(tmp_path, monkeypatch, 240)
    from soduck import walk
    infer = walker.policy.infer
    walker.policy = types.SimpleNamespace(infer=lambda obs: setattr(walk.time, "now", walk.time.now + 0.024) or infer(obs))      # over its time

    class Gone:
        def write(self, text):
            raise OSError("terminal gone")

        flush = write
    out = sys.stdout
    try:
        sys.stdout = Gone()
        controlled.to_a_stand(c, walker.once, controlled.heard)
    finally:
        sys.stdout = out
    assert held_up(walker, c)


@pytest.mark.parametrize("how", ["SIGHUP", "SIGQUIT"])
def test_a_lost_ssh_ends_the_walking_script_as_ctrl_c_does(tmp_path, monkeypatch, capsys, how):
    """And so does Ctrl-\\, which is pressed for it: it killed the program in mid-stride."""
    from soduck import walk
    before = {n: signal.getsignal(n) for n in (signal.SIGHUP, signal.SIGTERM, signal.SIGQUIT)} if hasattr(signal, "SIGHUP") else {}
    if not before:
        pytest.skip("no SIGHUP here")
    seen = []

    class Walker:
        halted = False

        def __init__(self, *args, **options):
            pass

        def run(self):
            try:
                os.kill(os.getpid(), getattr(signal, how))
                signal.pause()
            except KeyboardInterrupt:
                seen.append("as by hand")
                seen.append(gc.isenabled())              # nor does Python's search for memory interrupt the walk (test_speed.py)
    monkeypatch.setitem(sys.modules, "soduck_upstream_walk", types.SimpleNamespace(__file__=str(tmp_path / "x.py")))
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(walk.policy, "load", lambda *a: None)
    monkeypatch.setattr(walk.policy, "load_cleared", lambda *a: None)
    monkeypatch.setattr(walk.bus, "find_port", lambda: "a port")     # pyserial is not on every computer that runs the tests
    monkeypatch.setattr(walk, "not_brought_up", lambda record: "stage 5 has not passed")
    assert walk.main(Walker, ["--onnx_model_path", "x.onnx"]) == 2 and not seen
    monkeypatch.setattr(walk, "not_brought_up", lambda record: None)

    def busy(port):
        raise OSError("Could not exclusively lock port x")
    monkeypatch.setattr(walk.bus, "open_serial", busy)
    assert walk.main(Walker, ["--onnx_model_path", "x.onnx"]) == 2 and not seen
    assert "Another command may have the servo board" in capsys.readouterr().out
    monkeypatch.setattr(walk.bus, "open_serial", lambda port: types.SimpleNamespace(close=lambda: None))
    try:
        assert walk.main(Walker, ["--onnx_model_path", "x.onnx", "--serial_port", "x"]) == 0
    finally:
        for number, handler in before.items():
            signal.signal(number, handler)
    assert seen == ["as by hand", False] and gc.isenabled()


@needs_upstream
def test_one_failed_read_of_the_port_does_not_end_the_walk(tmp_path, monkeypatch):
    walker, c = walked_to(tmp_path, monkeypatch, 240)
    port = walker.hwi.bus.port
    read = port.read

    def bad(n):
        port.read = read
        raise OSError("device reports readiness to read but returned no data")
    port.read = bad
    walked = len(walker.seen)
    for _ in range(20):
        c.inject.append(STICK)
        walker.once()
    assert port.read == read and len(walker.seen) >= walked + 18 and walker.last_commands[0] > 0


def unplugged(port, error):
    """Every call of the port raises, as it does on a USB cable that was pulled out."""
    def raises(*args):
        raise error
    port.reset_input_buffer = port.write = port.read = raises


@needs_upstream
@pytest.mark.parametrize("kind", ["OSError", "termios"])
def test_a_usb_cable_pulled_out_in_a_walk_is_named_and_the_hours_are_kept(tmp_path, monkeypatch, kind):
    """termios.error, which pyserial lets through as it empties the port, is no OSError."""
    from soduck import bus as buslib
    walker, c = walked_to(tmp_path, monkeypatch, 240)
    error = OSError("write failed: Input/output error") if kind == "OSError" else buslib._TERMIOS_ERROR(5, "Input/output error")
    unplugged(walker.hwi.bus.port, error)
    once, n = walker.once, [0]

    def pressed():
        n[0] += 1
        if n[0] == 100:
            raise KeyboardInterrupt
        return once()
    walker.once, walker.begin = pressed, lambda: None
    said = []
    c.say = said.append
    walker.run()
    assert c.machine.held and any("USB port fails" in t and "Input/output" in t for t in said)
    assert sum("USB port fails" in t for t in said) <= 5
    assert (tmp_path / "hours.json").exists()


@needs_upstream
def test_an_error_in_the_program_is_told_after_the_stand(tmp_path, monkeypatch):
    walker, c = walked_to(tmp_path, monkeypatch, 240)
    infer, n = walker.policy.infer, [0]

    def fails_once(obs):
        n[0] += 1
        if n[0] == 5:
            raise RuntimeError("the policy's runtime")
        return infer(obs)
    walker.policy, walker.begin = types.SimpleNamespace(infer=fails_once), lambda: None
    with pytest.raises(RuntimeError, match="the policy's runtime"):
        walker.run()
    assert held_up(walker, c) and (tmp_path / "hours.json").exists()


@pytest.mark.parametrize("fault, words", [("a leg lets go", "torque off by itself"), ("all silent", controlled.NO_SERVO), ("the port", "USB port fails")])
def test_what_needs_a_persons_hands_shakes_the_gamepad(walks, fault, words):
    """Whoever walks beside the robot looks at it. These stood on the PC's screen only."""
    c, port, run = walks()
    shook, knee = [], port.servos[KNEE]
    c.shake = lambda: shook.append(run.said[-1])
    run(30)
    assert not shook
    if fault == "a leg lets go":
        knee.let_go(5)
    if fault == "the port":
        unplugged(port, OSError("gone"))
    for _ in range(60):
        run(2, mute=tuple(config.ALL_IDS) if fault == "all silent" else ())
    assert any(words in t for t in shook), (shook, run.said)


def test_a_shutdown_that_no_servo_can_hear_is_not_called_done(tmp_path):
    c, port, _ = controller(tmp_path, None)
    said = []
    c.say, c.machine.mode, c.machine.hold = said.append, "park", PARK.copy()
    c.cycle(now=0.0)
    unplugged(port, OSError("gone"))
    c.inject.append(gp.Intent("shutdown"))
    step = c.cycle(now=0.02)
    assert not step.halt and c.powered and any("may still hold" in t for t in said) and not any("torque off with" in t for t in said)
    c.cycle(now=0.04)
    c.inject.append(gp.Intent("shutdown"))               # the stop pressed, as it asked
    assert c.cycle(now=0.06).halt and not c.powered


@needs_upstream
def test_an_observation_that_is_no_number_never_reaches_the_policy(tmp_path, monkeypatch):
    walker, c = walked_to(tmp_path, monkeypatch, 240)
    get, walked, goals = walker.get_obs, len(walker.seen), dict(walker.hwi.goals)
    walker.get_obs = lambda: get() * math.nan
    walker.once()
    assert len(walker.seen) == walked and walker.hwi.goals == goals
    walker.get_obs = get
    walker.once()
    assert len(walker.seen) == walked + 1


@needs_upstream
def test_a_clock_that_is_set_back_stops_no_cycle(tmp_path, monkeypatch):
    walker, c = walked_to(tmp_path, monkeypatch, 240)
    from soduck import walk
    waits, sleep = [], walk.time.sleep
    monkeypatch.setattr(walk.time, "sleep", lambda s: waits.append(s) or sleep(s))
    monkeypatch.setattr(walk.time, "time", lambda: walk.time.now - 1.5 * bool(waits))
    for _ in range(5):
        walker.once()
    assert max(waits) <= config.LOOP_S + 1e-9


@needs_upstream
@pytest.mark.parametrize("mode", ["walk", "arm"])
@pytest.mark.parametrize("turns, asked", [(0.0, None), (2.0, "walk"), (None, "walk"), ("the plug", "walk")])
def test_a_robot_that_goes_over_as_its_walk_is_ended_is_asked_about(tmp_path, monkeypatch, turns, asked, mode):
    """Its legs were held, so it was taken for one that stands, and the mark that makes the next command ask was taken off as it fell."""
    from soduck import stage
    walker, c = walked_to(tmp_path, monkeypatch, 240)
    walker.brought_up, walker.alone = stage.Progress(tmp_path / "rec", "d"), True
    walker.once()
    c.inject.append(gp.Intent("pause"))
    for _ in range(250):
        walker.once()
    assert c.machine.held and walker.brought_up.floor() == "walk"
    if mode == "arm":
        for k in range(43):
            c.inject.extend([gp.Intent("park")] * (k < 3))
            walker.once()
    assert c.machine.mode == mode
    once, n, tilt, read, rate = walker.once, [], [0.0], [], turns if isinstance(turns, float) else 0.0

    def imu():
        if turns is None and n:
            raise OSError("its plug is out")
        if turns == "the plug" and len(n) == 5:
            return read[-1]                              # upstream's own, whose plug goes: what it read last, for ever
        tilt[0] = min(85.0, tilt[0] + rate * bool(n))
        a = math.radians(tilt[0])
        read.append([0.0, math.radians(rate * 50) * (0 < tilt[0] < 80), 0.0, 9.81 * math.sin(a), 0.0, 9.81 * math.cos(a) + 0.001 * (len(read) % 3)])
        return read[-1]
    c.imu = imu

    def turn():
        n.append(1)
        if len(n) == 5:
            raise KeyboardInterrupt
        return once()
    walker.once, walker.begin = turn, lambda: None
    walker.run()
    assert stage.Progress(tmp_path / "rec", "d").floor() == asked


@needs_upstream
@pytest.mark.parametrize("fills", ["before the walk", "as it stands again", "before a fall"])
def test_a_card_that_is_full_ends_no_walk_and_what_is_not_written_is_said(tmp_path, monkeypatch, fills):
    from soduck import stage
    walker, c = walked_to(tmp_path, monkeypatch, 240)
    said, save = [], stage.Progress.save
    monkeypatch.setattr(c, "say", said.append)
    c.inject.append(gp.Intent("pause"))
    for _ in range(250):
        walker.once()
    walker.brought_up, walker.alone = stage.Progress(tmp_path / "rec", "d"), True

    def full(*_):
        raise OSError(28, "No space left on device")
    if fills == "before the walk":
        monkeypatch.setattr(stage.Progress, "save", full)
    walker.once()
    c.inject.append(gp.Intent("pause"))
    for _ in range(150):
        walker.once()
        c.inject.append(STICK)
    assert c.machine.mode == "walk" and walker.last_commands[0] > 0 and any("not written down" in t and "if its power goes while it walks" in t for t in said) == (fills == "before the walk"), said
    monkeypatch.setattr(stage.Progress, "save", full)
    if fills == "before a fall":
        c.fall.fallen = True
        for _ in range(5):
            walker.once()
        assert c.machine.mode == "fallen" and sum("the fall is not written down" in t for t in said) == 1, said
    walker.begin = lambda: None
    once, n = walker.once, []

    def turn():
        n.append(1)
        if len(n) == 1:
            raise KeyboardInterrupt
        return once()
    walker.once = turn
    walker.run()
    assert fills != "as it stands again" or any("the next walk asks whether it fell" in t for t in said), said
    monkeypatch.setattr(stage.Progress, "save", save)


@needs_upstream
def test_a_slow_computer_does_not_fill_the_screen(tmp_path, monkeypatch, capsys):
    """Upstream says it at every turn that takes too long: on a Pi that is a little too slow, fifty lines a second, and no other is seen."""
    walker, c = walked_to(tmp_path, monkeypatch, 240)
    from soduck import walk
    infer, turns = walker.policy.infer, 400

    def slow(obs):
        walk.time.now += 0.024                           # s, of the 0.020 that a turn has
        return infer(obs)

    def sleeps(seconds):                                 # for no longer than it is told to
        walk.time.now += seconds
        walk.time.port.step(0.024 + seconds)
    walker.policy.infer = slow
    monkeypatch.setattr(walk.time, "sleep", sleeps)
    capsys.readouterr()
    began = walk.time.now
    for _ in range(turns):
        c.inject.append(STICK)
        walker.once()
    told = [line for line in capsys.readouterr().out.splitlines() if "budget exceeded" in line]
    assert 2 <= len(told) <= (walk.time.now - began) / 5 + 1, told
    assert "exceeded by 0.004" in told[0] and "times since the last such line" in told[-1]
    assert not c.machine.held                            # a little late: it walks on


@needs_upstream
def test_a_moment_without_power_as_the_robot_steps_on_is_a_cut(tmp_path, monkeypatch):
    """The policy went on over the last readings, its goals switched the legs on again one by one, and nobody called it a cut."""
    monkeypatch.setattr(simbus, "GOAL", "on")
    walker, c = walked_to(tmp_path, monkeypatch, 240)
    servos, status = c.hwi.bus.port.servos, c._status

    def turn():
        c.inject.append(STICK)
        walker.once()
    servos[13].mute = True
    for _ in range(15):
        turn()
    assert c.machine.stepping_on
    for servo in servos.values():
        servo.power_cycle()
        servo.mute = True
    for _ in range(3):
        turn()
    for i in (12, 22, 23):
        servos[i].true_position -= 15 * 4096 / 360
    was = {i: servo.true_position for i, servo in servos.items()}

    def wakes(*args):                                    # after the last reading without an answer, and before its goals
        out = status(*args)
        for servo in servos.values():
            servo.mute = False
        return out
    c._status = wakes
    for _ in range(50):
        turn()
    assert c.cut and all(abs(servo.true_position - was[i]) < 1 for i, servo in servos.items())


@needs_upstream
def test_a_walk_ends_on_a_computer_that_is_far_too_slow(tmp_path, monkeypatch):
    """At 40 ms a turn a fall was seen at 64 degrees, at 60 ms at 84, and nothing but a line on the PC said so."""
    walker, c = walked_to(tmp_path, monkeypatch, 240)
    from soduck import walk
    infer = walker.policy.infer

    def slow(obs):
        walk.time.now += 0.024                           # and the simulated sleep takes a whole turn more
        return infer(obs)
    walker.policy.infer = slow
    for _ in range(100):
        c.inject.append(STICK)
        walker.once()
    assert c.machine.held and sum("the computer is late" in t for t in c.messages) == 1, list(c.messages)[-4:]


def test_the_servos_follow_without_a_ramp_of_their_own_from_every_start(tmp_path):
    """New ones have been seen with a limit on their acceleration, and one of the two registers starts anew with the power. The legs' too: the seller's
    script sets theirs to 0, nobody knows when it last ran, and the policy was cleared on legs that follow at once."""
    c, port, _ = controller(tmp_path, None)
    c.machine.mode, c.powered = "park", False
    for servo in port.servos.values():
        servo.set("Acceleration", 30), servo.set("Maximum_Acceleration", 50)
    c.cycle(now=0.0)
    assert {(port.servos[i].get("Acceleration"), port.servos[i].get("Maximum_Acceleration")) for i in config.ALL_IDS.values()} == {(0, 0)}
