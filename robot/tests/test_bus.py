"""Protocol, bus and hardware layer against the simulated bus."""

import math

import numpy as np
import pytest

from soduck import config
from soduck import feetech as ft
from soduck.bus import Bus, BusError
from soduck.hwi import HWI
from soduck.simbus import SimPort, SimServo, duck


def test_packets_match_the_protocol_examples():
    # rustypot's test (feetech.rs): read 2 bytes from address 56 of servo 1
    assert ft.packet(1, ft.READ, bytes([56, 2])).hex() == "ffff0104023802be"
    sync = ft.sync_read_packet([1, 2], 56, 2)
    assert sync[:5] == bytes([0xFF, 0xFF, 0xFE, 6, ft.SYNC_READ]) and sync[-1] == ft.checksum(sync[2:-1])


@pytest.mark.parametrize("name,value", [("Present_Velocity", -300), ("Present_Velocity", 300), ("Homing_Offset", -2047),
                                        ("Present_Load", -1000), ("Goal_Position", 4095)])
def test_signed_registers_round_trip(name, value):
    assert ft.decode(name, ft.encode(name, value)) == value


def test_sync_read_names_the_missing_servo():
    port = duck(config.ALL_IDS.values())
    port.servos[43].mute = True
    bus = Bus(port)
    state, missing, errors = bus.read_state(config.ALL_IDS.values())
    assert missing == [43] and len(state) == 16 and not errors


def test_read_timeout_is_milliseconds_not_a_second():
    bus = Bus(duck([1]))
    assert bus.read_timeout(17, 8) < 0.025


def test_eeprom_writes_take_effect_but_persist_only_unlocked():
    port = duck([5])
    bus = Bus(port)
    assert bus.write_register(5, "P_Coefficient", 2) == 0             # locked: takes effect ...
    assert bus.read_register(5, "P_Coefficient") == 2
    port.servos[5].power_cycle()
    assert bus.read_register(5, "P_Coefficient") == 32                # ... but is not saved
    bus.unlock(5)
    assert bus.write_register(5, "Return_Delay_Time", 0) == 0
    bus.lock(5)
    port.servos[5].power_cycle()
    assert bus.read_register(5, "Return_Delay_Time") == 0


def test_return_delay_dominates_the_wire_time():
    ids = list(config.ALL_IDS.values())
    slow, fast = duck(ids), duck(ids, Return_Delay_Time=0)
    for port in (slow, fast):
        Bus(port).read_state(ids)
    assert slow.wire_s - fast.wire_s == pytest.approx(17 * 500e-6)   # the factory delay, once per answer
    assert fast.wire_s < 0.003                                       # the bytes alone, at 1 Mbaud


def test_hwi_reports_head_joints_at_their_targets_and_writes_no_head_servo():
    # the old head IDs are on the simulated bus so that a write to them would show
    port = duck([*config.ALL_IDS.values(), *config.OLD_HEAD_IDS])
    hwi = HWI(bus=Bus(port))
    hwi.set_position_all({"left_knee": 0.5, "head_pitch": 0.3})
    port.step(1.0)
    hwi.bus.sync_write("Torque_Enable", {i: 1 for i in config.ALL_IDS.values()})
    port.step(1.0)
    pos = hwi.get_present_positions()
    names = list(config.POLICY_JOINTS)
    assert pos[names.index("head_pitch")] == pytest.approx(0.3)
    assert pos[names.index("left_knee")] == pytest.approx(0.5, abs=0.003)
    vel = hwi.get_present_velocities()
    assert vel[names.index("head_pitch")] == 0.0
    for i in config.OLD_HEAD_IDS:
        assert port.servos[i].get("Goal_Position") == ft.CENTRE and not port.servos[i].get("Torque_Enable")


def test_a_lost_answer_is_asked_for_once_more_and_a_silent_servo_is_not_waited_for_twice():
    port = duck(config.ALL_IDS.values())
    answer, lost = port._answer, [22]
    port._answer = lambda s, *a, **k: lost.remove(s.id) if s.id in lost else answer(s, *a, **k)
    hwi = HWI(bus=Bus(port))
    assert hwi.read() and hwi.asked_again == 1 and hwi.missing == []
    for ask in (lambda b: b.ping(22), lambda b: b.read_register(22, "Lock") == 1, lambda b: b.write_register(22, "Lock", 1) == 0):
        lost.append(22)
        assert ask(hwi.bus) and not lost
    port.servos[22].mute = True
    assert not hwi.read() and hwi.asked_again == 1 and hwi.missing == [22]
    assert not hwi.read() and hwi.asked_again == 0           # known by now, and the loop has no time for it
    port.servos[22].mute = False
    port._answer, hwi.missing = (lambda s, *a, **k: lost.remove(s.id) if s.id in lost else answer(s, *a, **k)), []
    lost += config.ALL_IDS.values()
    assert hwi.read() and hwi.asked_again == 17              # a question that nobody heard


def test_hwi_returns_none_when_a_leg_servo_is_missing_and_names_it():
    port = duck(config.ALL_IDS.values())
    port.servos[22].mute = True
    hwi = HWI(bus=Bus(port))
    assert hwi.get_present_positions() is None
    assert hwi.missing == [22]


def test_a_missing_arm_servo_does_not_stop_the_legs():
    port = duck(config.ALL_IDS.values())
    port.servos[45].mute = True
    hwi = HWI(bus=Bus(port))
    assert hwi.get_present_positions() is not None
    assert hwi.missing == [45]


def test_servo_sags_by_its_stiffness():
    s = SimServo(1, P_Coefficient=16, Torque_Enable=1)
    s.external_nm = lambda servo: 0.5
    port = SimPort([s])
    for _ in range(100):
        port.step(0.02)
    sag_rad = (s.true_position - ft.CENTRE) * 2 * math.pi / 4096
    assert sag_rad == pytest.approx(0.5 / (0.661 * 16), rel=0.02)


def test_overloaded_servo_lets_go():
    s = SimServo(1, Torque_Enable=1, Overload_Torque=20, Protection_Time=10)
    s.external_nm = lambda servo: 1.5
    port = SimPort([s])
    for _ in range(20):
        port.step(0.02)
    assert s.get("Torque_Enable") == 0 and s.get("Status") >> 5 & 1


def test_hwi_reads_offsets_as_upstreams_duck_config_holds_them():
    class DuckConfig:                         # upstream's attribute names (mini_bdx_runtime/duck_config.py)
        joints_offset = {"left_knee": 0.1}
        json_config = {"joints_offsets": {"left_knee": 0.1}, "arm_offsets": {"wrist_flex": 0.2}, "arm_signs": {"wrist_flex": -1}}
    hwi = HWI(DuckConfig(), bus=Bus(duck(config.ALL_IDS.values())))
    assert hwi.joints_offsets["left_knee"] == 0.1
    assert hwi.arm_offsets["wrist_flex"] == 0.2 and hwi.arm_signs["wrist_flex"] == -1


def test_one_read_a_cycle_serves_the_controller_and_the_observation():
    port = duck(config.ALL_IDS.values())
    hwi = HWI(bus=Bus(port))
    hwi.read()
    reads = hwi.bus.stats["reads"]
    assert hwi.get_present_positions() is not None and hwi.get_present_velocities() is not None
    assert hwi.bus.stats["reads"] == reads                       # the read was used, not repeated
    hwi.get_present_positions()
    assert hwi.bus.stats["reads"] == reads + 1                   # without a fresh read(), it reads as upstream


def test_a_port_that_works_again_is_no_longer_told_as_failed():
    from soduck.bus import PORT_ERRORS
    port = SimPort([SimServo(40)])
    bus, writes = Bus(port), port.write
    bus.forgiving = True                                 # as in the loop

    def pulled(_):
        raise PORT_ERRORS[0]("the cable is out")
    port.write = pulled
    assert bus.read_state([40])[1] == [40] and "the cable is out" in bus.port_error
    port.write = writes
    assert not bus.read_state([40])[1] and bus.port_error is None


def test_one_register_of_several_servos_is_one_question_and_one_more_for_those_who_were_not_heard():
    port = SimPort([SimServo(i, Torque_Enable=i % 2) for i in (40, 41, 42)])
    bus, asked, write = Bus(port), [], port.write

    def once(data):
        asked.append(data)
        port.servos[41].mute = len(asked) == 1
        write(data)
    port.write = once
    assert bus.read_each([40, 41, 42], "Torque_Enable") == {40: 0, 41: 1, 42: 0} and len(asked) == 2
    assert bus.read_each([40, 43], "Torque_Enable") == {40: 0} and bus.read_each([], "Torque_Enable") == {}


def spoilt(port, answers):
    """A wrong bit in the last byte of the answer to these questions, counted from 0."""
    asked, read = [], port.read

    def some(size):
        asked.append(size)
        data = read(size)
        return data[:-1] + bytes([data[-1] ^ 1]) if data and len(asked) - 1 in answers else data
    port.read = some
    return asked


@pytest.mark.parametrize("damaged, asked", [((0,), 2), ((0, 1), 3), ((0, 1, 2), 3)])
def test_an_answer_that_comes_damaged_twice_is_asked_for_a_third_time(damaged, asked):
    """On the wire one bit in a hundred thousand may be wrong: stage 3 takes 70 minutes, and must not send the builder to look for a loose plug."""
    port = SimPort([SimServo(i, Present_Position=100 * i, Lock=1) for i in (40, 41)])
    bus, seen = Bus(port), spoilt(port, damaged)
    found, missing, _ = bus.read_twice([40, 41])
    assert len(seen) == asked and missing == ([41] if asked == len(damaged) else []) and found[40]["position"] == 4000
    seen.clear()
    if asked == len(damaged):
        with pytest.raises(BusError):
            bus.read_register(41, "Lock")
    else:
        assert bus.read_register(41, "Lock") == 1
    assert len(seen) == asked


def test_a_damaged_answer_and_then_a_late_one_are_no_loose_plug():
    port = SimPort([SimServo(i) for i in (40, 41)])
    bus, seen, read = Bus(port), spoilt(port, (0,)), port.read
    bus.patient = False                                  # as in the loop
    port.read = lambda size: read(size) and b"" if len(seen) == 1 else read(size)
    assert bus.read_twice([40, 41])[1] == [] and len(seen) == 3


def test_a_silent_servo_is_not_asked_a_third_time():
    port = SimPort([SimServo(40), SimServo(41)])
    port.servos[41].mute = True
    bus, seen = Bus(port), spoilt(port, ())
    bus.patient = False                                  # as in the loop
    assert bus.read_twice([40, 41])[1] == [41] and len(seen) == 2
    seen.clear()
    with pytest.raises(BusError):
        bus.read_register(41, "Lock")
    assert len(seen) == 2


def test_a_damaged_answer_is_no_reason_not_to_take_hold():
    """One spoilt answer in the only look before the torque ended stage 2 with an error of the program's own."""
    from soduck import servotools
    port = duck([40, 41])
    bus, read, first = Bus(port), port.read, []

    def once(size):
        data = read(size)
        if data and not first:
            first.append(1)
            data = data[:5] + bytes([data[5] ^ 4]) + data[6:]
        return data
    port.read = once
    servotools.turn_on(bus, [40, 41], wait=port.step)
    assert first and all(s.get("Torque_Enable") for s in port.servos.values())


def test_a_position_below_zero_is_read_as_that():
    """With a homing offset the servo counts on below zero, the sign in bit 15: -5 was read as 32,773, eight turns away."""
    assert ft.decode("Present_Position", (1 << 15 | 5).to_bytes(2, "little")) == -5
    assert ft.decode_state((1 << 15 | 5).to_bytes(2, "little") + bytes(6))["position"] == -5
    assert ft.encode("Goal_Position", -5) == (1 << 15 | 5).to_bytes(2, "little")         # held where it is, it is sent back so
    assert ft.decode("Present_Position", (4095).to_bytes(2, "little")) == 4095
