"""What the walking simulation of spikes/walking asked of the program.

The policy is stopped before the legs are held; a dead IMU is noticed fast and the policy is told how
the robot stood; only a policy cleared in the simulation walks, and only as fast as it was cleared for;
and the walking stance is where that policy stops.
"""

import dataclasses
import json
import math
import types

import numpy as np
import pytest

from soduck import config, library, policy
from soduck import feetech as ft
from soduck import gamepad as gp
from soduck.controller import ZERO_READS, Controller
from soduck.modes import HOLD_AFTER_S, ModeMachine, Status
from soduck.motions import Motion
from soduck.watches import ImuWatch

from test_program import HUB, PARK, T1, motions_file

STICK = gp.Intent("walk", (0.15, 0.0, 0.0, False))


def walking(standing_still=False):
    """A machine whose policy walks, and its status."""
    m = ModeMachine({"hub_to_park": Motion([HUB, PARK]), "hub_to_1": Motion([HUB, T1])}, HUB, PARK)
    m.mode, m.paused, m.held, m.need_centre = "walk", False, False, False
    return m, Status(present=HUB.copy(), jaw=0.9, standing_still=standing_still)


def let_go_and_walk(m, st):
    """A, with the stick still held over: the robot stands on the policy until the sticks have been let go."""
    st.sticks_centred = False
    out = m.cycle([STICK, gp.Intent("pause")], st)
    assert not out.paused and not any(out.walk[:3]) and any("let go of both sticks" in s for s in out.messages)
    assert not any(m.cycle([STICK], st).walk[:3])
    st.sticks_centred = True
    m.cycle([], st)
    st.sticks_centred = False
    assert m.cycle([STICK], st).walk == STICK.value


# ------------------------------------------------------------------ the policy stops before the legs are held
def test_a_pause_stops_the_policy_before_it_holds_the_legs():
    m, st = walking()
    assert m.cycle([STICK], st).walk == STICK.value
    out = m.cycle([STICK, gp.Intent("pause")], st)
    assert out.walk == (0.0, 0.0, 0.0, False) and not out.paused     # told to stop, still balancing
    for _ in range(50):                                              # legs in stride are not frozen
        out = m.cycle([STICK], st)
        assert out.walk == (0.0, 0.0, 0.0, False) and not out.paused
    st.standing_still = True
    assert m.cycle([STICK], st).paused
    st.standing_still = False                                        # held legs stay held: a knock starts no policy
    assert m.cycle([STICK], st).paused
    let_go_and_walk(m, st)


def held_at(m, st, *kinds, cycles=round(3 * HOLD_AFTER_S * config.LOOP_HZ)):
    """The cycle from which the legs are held, and stay so."""
    held = [m.cycle([STICK] + ([gp.Intent(k) for k in kinds] if n == 0 else []), st).paused for n in range(cycles)]
    first = held.index(True)
    assert all(held[first:])
    return first


def test_the_legs_are_held_in_the_end_even_if_they_never_read_as_still():
    for kinds, change in ((("pause",), {}), ((), {"link_lost": True}), (("park",), {}), (("park",), {"imu_ok": False}), ((), {"silent": True})):
        m, st = walking()
        for k, v in change.items():
            setattr(st, k, v)
        assert held_at(m, st, *kinds) == pytest.approx(HOLD_AFTER_S * config.LOOP_HZ, abs=2)
    m, st = walking()                                                # the legs held with a dead IMU: a park switches nothing on again
    st.imu_ok = False
    held_at(m, st)
    assert held_at(m, st, "park", cycles=20) == 0
    st.standing_still = True
    m.cycle([], st)
    assert m.mode == "arm" and m.parking


def test_a_servo_that_does_not_answer_ends_the_walk(tmp_path):
    from soduck.com import HeadInputs
    contract = policy.shipped().popitem()[1]
    c, port, _ = controller(tmp_path, None, head_inputs=HeadInputs(dict(contract.head, inputs=[["x", 1.0, 0.0], ["y", 1.0, 0.0], ["z", 1.0, 0.0], ["zero", 0.0, 0.0]])))
    c.still.update = lambda *a: False
    steps = []
    for k in range(100):
        if k == 10:
            port.servos[config.ARM_IDS["wrist_roll"]].mute = True
        steps.append(c.cycle(now=k * config.LOOP_S))
    inputs = np.array([s.commands[3:] for s in steps])
    assert np.abs(inputs[0, :3]).max() > 0.01 and np.allclose(inputs, inputs[0])      # the last whole reading, not zeros
    assert not steps[15].paused and steps[-1].paused and any("does not answer" in m for s in steps for m in s.messages)


def test_a_servo_that_answers_now_and_then_ends_the_walk_too(tmp_path):
    c, port, _ = controller(tmp_path, None)
    c.still.update = lambda *a: False
    steps = []
    for k in range(150):
        port.servos[config.LEG_IDS["left_knee"]].mute = k >= 10 and k % 5 != 0
        steps.append(c.cycle(now=k * config.LOOP_S))
    assert not steps[14].paused and steps[-1].paused


def test_the_policy_stops_on_the_last_reading_of_a_silent_leg(tmp_path):
    c, port, _ = controller(tmp_path, None)
    c.still.update = lambda *a: False
    for k in range(60):
        port.servos[config.LEG_IDS["left_knee"]].mute = k >= 10
        c.cycle(now=k * config.LOOP_S)
        if k in (5, 12, 40):
            q, v = c.hwi.get_present_positions(), c.hwi.get_present_velocities()
            assert (q is None and v is None) == (k == 12)            # one lost reading is skipped, as upstream does
    assert v[list(c.hwi.joints).index("left_knee")] == 0.0


def test_a_park_from_walk_with_a_silent_servo_waits_with_the_legs_held_and_never_jumps_to_the_hub():
    m, st = walking(standing_still=True)
    stood = HUB + np.r_[np.full(10, 0.2), np.zeros(6)]                # where the policy stops: 11 degrees from the hub
    st.present = stood.copy()
    m.cycle([], st)
    st.present, st.silent = None, True
    for _ in range(100):
        out = m.cycle([gp.Intent("park")], st)
        assert out.pose is None and out.paused and m.mode == "walk"
    assert any("the park waits" in s for s in out.messages)
    st.present, st.silent = stood.copy(), False
    out = m.cycle([], st)
    assert m.mode == "arm" and np.allclose(out.pose[:10], stood[:10])


def test_walk_starts_only_with_the_arm_at_the_carry_posture():
    for off, mode in ((4.0, "walk"), (6.0, "arm")):
        m, st = walking(standing_still=True)
        m.sag = np.radians([5.0] * 10 + [12.0] * 6)
        m.mode, m.arm_mode, m.hold = "arm", "stored", HUB.copy()
        st.present = HUB.copy()
        m.cycle([], st)
        st.present = HUB - np.radians(np.eye(16)[11] * off)
        out = m.cycle([gp.Intent("mode", "walk")], st)
        assert m.mode == mode and any("carry posture" in s for s in out.messages) == (mode == "arm")


def test_a_lost_link_stops_the_policy_before_it_holds_the_legs():
    m, st = walking()
    st.link_lost = True
    out = m.cycle([STICK], st)
    assert out.walk == (0.0, 0.0, 0.0, False) and not out.paused and out.arm is not None
    st.standing_still = True
    assert m.cycle([], st).paused
    st.link_lost = False
    assert m.cycle([STICK], st).paused                               # the link back starts nothing


def test_a_dead_imu_stops_the_policy_and_holds_the_legs_after_a_moment_even_if_they_still_move():
    m, st = walking()
    st.imu_ok = False
    assert held_at(m, st) == pytest.approx(HOLD_AFTER_S * config.LOOP_HZ, abs=2)
    st.imu_ok = True
    out = m.cycle([STICK], st)                                       # a reading that comes back starts nothing by itself
    assert out.paused and out.walk == (0.0, 0.0, 0.0, False)
    let_go_and_walk(m, st)


def test_no_walk_starts_with_a_dead_imu():
    m, st = walking(standing_still=True)
    m.paused = m.held = True
    st.imu_ok = False
    out = m.cycle([STICK, gp.Intent("pause")], st)
    assert out.paused and out.walk == (0.0, 0.0, 0.0, False) and any("IMU" in s for s in out.messages)


def test_walk_mode_starts_with_the_legs_held():
    m, st = walking(standing_still=True)
    m.mode, m.arm_mode, m.hold = "arm", "stored", HUB.copy()
    m.cycle([gp.Intent("mode", "walk")], st)
    st.standing_still = False
    out = m.cycle([], st)
    assert m.mode == "walk" and out.paused


# ------------------------------------------------------------------ the IMU
def test_a_frozen_imu_is_noticed_sooner_while_walking():
    watch, reading = ImuWatch(), np.array([0.1, 0, 0, 0, 0, 9.8])
    answers = [watch.update(0.02, reading, frozen_s=ImuWatch.WALKING_S) for _ in range(12)]
    assert answers.index("frozen") * 0.02 == pytest.approx(0.1)
    watch = ImuWatch()
    assert [watch.update(0.02, reading) for _ in range(30)].index("frozen") * 0.02 == pytest.approx(0.5)


def controller(tmp_path, imu, **options):
    from soduck.arm import load_arm
    from soduck.bus import Bus
    from soduck.hwi import HWI
    from soduck.simbus import duck
    sets, restance, data = library.load(motions_file(tmp_path))
    port = duck(list(config.ALL_IDS.values()))
    for servo in port.servos.values():
        servo.set("Torque_Enable", 1)
    lines = []
    c = Controller(HWI(bus=Bus(port)), sets, restance, arm=load_arm(), imu=imu, terminal=types.SimpleNamespace(pending=lambda: lines),
                   feet_tolerance=library.feet_tolerance(data), say=lambda s: None, **options)
    c.machine.mode, c.machine.paused, c.machine.held, c.machine.need_centre = "walk", False, False, False
    c.powered = True
    return c, port, lines


def test_standing_still_is_read_from_the_legs_through_noise_and_missed_readings():
    from soduck.controller import StillWatch
    rng = np.random.default_rng(3)

    def stands(motion, noise=0.0, misses=0, zero=True, cycles=60):
        watch, out = StillWatch(), []
        for k in range(cycles):
            legs = np.full(10, 0.3) + motion(k * config.LOOP_S) + rng.normal(0, noise, 10)
            out.append(watch.update(k * config.LOOP_S, None if misses and k % misses == 0 else legs, zero))
        return out
    still = stands(lambda t: 0.0)
    assert still.index(True) * config.LOOP_S == pytest.approx(0.5) and all(still[25:])
    assert all(stands(lambda t: 0.0, noise=0.01, misses=5)[26:])
    assert not any(stands(lambda t: 0.0, zero=False))
    assert not any(stands(lambda t: 0.1 * math.sin(2 * math.pi * t / 0.54)))          # a stride
    assert not any(stands(lambda t: 0.1 * math.sin(2 * math.pi * t * 10)))            # shaking
    assert not any(stands(lambda t: 0.15 * t))                                        # sinking
    for hz in (0.5, 1.0, 2.0, 4.0):
        assert stands(lambda t: math.radians(1.3) * math.sin(2 * math.pi * t * hz), noise=0.002).count(True) >= 25, hz      # worn gears hunt
    for hz in (2.0, 4.0):                                                                    # and one that hunts while it gives way does not stand
        assert not any(stands(lambda t: 0.19 * t + math.radians(0.6) * math.sin(2 * math.pi * t * hz), noise=0.002)), hz
    assert not any(stands(lambda t: 0.0, misses=1))                                   # no legs read


def test_the_policy_is_told_how_the_robot_stood_once_the_imu_is_dead(tmp_path):
    lean = 9.81 * np.array([0.0, math.sin(0.26), math.cos(0.26)])
    n, dead = [0], [None]

    def imu():
        n[0] += 1
        if dead[0] == "zero":
            return np.zeros(6)
        if dead[0] == "frozen":
            return np.array([0.7, 0.2, 0.0, 3.0, 2.0, 7.0])
        if dead[0] == "gone":
            raise OSError("no answer")
        return np.r_[0.01 * np.sin(n[0] + np.arange(3)), lean]

    for how, cycles in (("zero", ZERO_READS + 1), ("gone", 1), ("frozen", 6)):
        n[0], dead[0] = 0, None
        c, port, _ = controller(tmp_path, imu)
        t = 0.0
        for _ in range(100):                                         # it stands under the policy: that is remembered
            step = c.cycle(now=t)
            t += config.LOOP_S
        assert step.policy and step.imu is None
        c.still.update = lambda *a: False                            # now it walks
        dead[0] = how
        steps = []
        for _ in range(cycles):
            steps.append(c.cycle(now=t))
            t += config.LOOP_S
        if how == "zero":                                            # never the zeros themselves, from the first on: the last reading, then the stance
            assert all(s.imu is not None and np.allclose(s.imu[3:], lean, atol=0.05) for s in steps)
        assert steps[-1].policy and steps[-1].commands[:3] == [0.0, 0.0, 0.0]
        assert steps[-1].imu is not None and np.allclose(steps[-1].imu[:3], 0) and np.allclose(steps[-1].imu[3:], lean, atol=0.05)


# ------------------------------------------------------------------ how fast it may walk
def test_the_sticks_and_every_command_stay_inside_what_the_policy_was_cleared_for(tmp_path):
    limits = policy.Cleared("0" * 64, x=(-0.05, 0.1), y=(-0.08, 0.12), yaw=(-0.5, 0.4), fast_gait=False)
    c = gp.Controls(t=0.0, left_x=1.0, left_y=-1.0, right_x=-1.0, held={"LB"})
    walk = next(i for i in gp.intents("walk", c, limits=limits) if i.kind == "walk")
    assert walk.value == (-0.05, 0.12, -0.5, False)
    full = next(i for i in gp.intents("walk", c) if i.kind == "walk")
    assert full.value == (-0.15, 0.2, -1.0, True)
    control, _, _ = controller(tmp_path, None, limits=limits)
    control.raw = (0.0, 0.0)
    control.inject = [gp.Intent("walk", (0.15, -0.2, 1.0, True))]    # whoever asks
    step = control.cycle(now=0.0)
    assert step.commands[:3] == [0.1, -0.08, 0.4] and not step.fast


def cleared(tmp_path, sha, **change):
    data = {"policy_sha256": sha, "x": [-0.1, 0.15], "y": [-0.2, 0.2], "yaw": [-1.0, 1.0], "fast_gait": True,
            "carry": "fold_waypoint", "source": "a test", "trials": 9, "falls": 0, "contract_sha256": "c" * 64} | change
    path = tmp_path / "walk.cleared.json"
    path.write_text(json.dumps({k: v for k, v in data.items() if v is not None}), encoding="utf-8")
    return path


def test_a_policy_not_cleared_in_the_simulation_is_refused(tmp_path):
    file = tmp_path / "walk.onnx"
    file.write_bytes(b"a policy")
    contract = policy.Contract(policy.digest(file), None, True, None, file_sha256="c" * 64)
    with pytest.raises(policy.Refused, match="not been cleared"):
        policy.load_cleared(file, contract)
    cleared(tmp_path, "0" * 64)
    with pytest.raises(policy.Refused, match="another policy"):
        policy.load_cleared(file, contract)
    cleared(tmp_path, policy.digest(file))
    found = policy.load_cleared(file, contract)
    assert found.x == (-0.1, 0.15) and found.fast_gait and found.gait == 1.0
    for bad in (dict(x=[-0.1, 0.3]), dict(x=None), dict(yaw=[0.2, 1.0]), dict(y=[-0.1, float("nan")]), dict(y=[-0.1]),
                dict(fast_gait="no"), dict(gait=0.9), dict(gait=1.4), dict(gait=True), dict(gait="fast"), dict(gait=float("nan")), dict(carry="overhead"), dict(carry=None), dict(falls=1), dict(falls=None), dict(trials=0),
                dict(trials=True), dict(contract_sha256=None), dict(stand={"legs": [0.6] + [0.0] * 9}), dict(stand={"legs": [0.0] * 9}),
                dict(stand={"legs": [0.0, 0.0, 0.6] + [0.0] * 7})):          # hip yaw and hip pitch past their ranges
        cleared(tmp_path, policy.digest(file), **bad)
        with pytest.raises(policy.Refused):
            policy.load_cleared(file, contract)
    cleared(tmp_path, policy.digest(file), gait=1.2)
    assert policy.load_cleared(file, contract).gait == 1.2
    with pytest.raises(policy.Refused, match="another contract"):    # the same policy, run in another way
        policy.load_cleared(file, dataclasses.replace(contract, file_sha256="d" * 64))
    with pytest.raises(TypeError):                                    # which contract is never left open
        policy.load_cleared(file)


def test_a_clearance_beside_the_policy_that_is_not_the_one_that_ships_stops_the_program(tmp_path, monkeypatch):
    """Which of the two is meant is not for the program to guess: a wider one left by an earlier run, or one made again after a change."""
    file, shipped = tmp_path / "walk.onnx", tmp_path / "shipped"
    file.write_bytes(b"a policy")
    contract = policy.Contract(policy.digest(file), None, True, None, file_sha256="c" * 64)
    shipped.mkdir()
    cleared(tmp_path, policy.digest(file), x=[-0.05, 0.05], fast_gait=False).rename(shipped / f"{policy.digest(file)}.json")
    monkeypatch.setattr(policy, "CLEARED", shipped)
    found = policy.load_cleared(file, contract)
    assert found.x == (-0.05, 0.05) and not found.fast_gait
    for change in ({}, dict(x=[-0.05, 0.05], fast_gait=False, falls=0, trials=10)):       # wider; or only made again
        beside = cleared(tmp_path, policy.digest(file), **change)
        with pytest.raises(policy.Refused, match="walk.cleared.json beside the policy is not the clearance that ships with the program"):
            policy.load_cleared(file, contract)
    beside.write_bytes(next(shipped.iterdir()).read_bytes().replace(b", ", b",\r\n "))     # the same one, written another way
    assert policy.load_cleared(file, contract) == found


# ------------------------------------------------------------------ where the policy stops
def test_the_walking_stance_is_read_where_the_policy_stops_and_settles_to_the_hub(tmp_path):
    stand = HUB.copy()
    stand[[2, 7]] = 0.25, 0.1                                        # legs the hub's tolerance does not reach
    path = motions_file(tmp_path)
    data = json.loads(path.read_text(encoding="utf-8"))
    data["sets"]["walking"]["stand"] = {"legs": stand[:10].tolist(), "mm": 5.0, "deg": 3.0}
    path.write_text(json.dumps(data), encoding="utf-8")
    sets, _, data = library.load(path)
    assert library.stands(data) == {"walking": (tuple(stand[:10]), (5.0, 3.0))}
    from soduck.arm import load_arm, stance_of
    arm, hubs = load_arm(), {"walking": HUB[:10]}
    tolerance = library.feet_tolerance(data)
    assert stance_of(arm, stand[:10], hubs, tolerance) is None
    assert stance_of(arm, stand[:10], hubs, tolerance, library.stands(data)) == "walking"
    assert stance_of(arm, HUB[:10], hubs, tolerance, library.stands(data)) == "walking"
    far = stand[:10].copy()
    far[2] += 0.3
    assert stance_of(arm, far, hubs, tolerance, library.stands(data)) is None


# ------------------------------------------------------------------ servos that sag under the robot's weight
SAG = np.r_[np.full(10, math.radians(2.5)), np.radians([0, 9, 3, 0, 1, 0])]     # what the readings lag the goals by


def sagging(limits=True):
    m = ModeMachine({"hub_to_park": Motion([HUB, PARK]), "hub_to_1": Motion([HUB, T1])}, HUB, PARK)
    if limits:
        m.sag = np.r_[np.full(10, math.radians(5)), np.radians([12, 22, 15, 11, 9, 6])]
    m.mode, m.arm_mode, m.hold = "arm", "stored", HUB.copy()
    st = Status(present=HUB - SAG, jaw=0.0)

    def go(*kinds, n=1):
        intents = [gp.Intent(k) for k in kinds]
        for _ in range(n):
            out = m.cycle(intents, st)
            intents = []
            if out.pose is not None:
                st.present = out.pose - SAG
            if out.jaw is not None:
                st.jaw = out.jaw
        return out
    go()
    return m, st, go


def test_a_robot_that_sags_reaches_a_target_and_comes_back():
    m, st, go = sagging()
    go("go", n=300)
    assert m.mode == "arm" and np.allclose(m.hold, T1)               # it left the hub although it reads 9 deg off it
    out = go("go")
    assert m.mode == "moving" and np.abs(out.pose - T1).max() < 0.01  # back from the goal: no jump to where it reads
    go(n=300)
    assert m.mode == "arm" and np.allclose(m.hold, HUB)
    go("park", n=400)
    assert m.mode == "park" and np.allclose(m.hold, PARK)


def test_a_reading_further_off_than_any_sag_is_believed():
    m, st, go = sagging()
    st.present = HUB - SAG
    st.present[11] -= math.radians(20)
    m.cycle([gp.Intent("go")], st)
    assert m.mode == "arm"
    m, st, go = sagging(limits=False)
    go("go")
    assert m.mode == "arm"


def test_a_sagging_arm_that_a_watch_stopped_goes_on_or_parks():
    for then, end in (("go", HUB), ("park", PARK)):
        m, st, go = sagging()
        go("go", n=20)
        m.cycle([gp.Intent("stop", why="watch")], st)
        out = go()                                                   # held at the reading, and sagging again from there
        assert m.mode == "arm" and np.abs(out.pose - st.present).max() < math.radians(9.1)
        go(then, n=500)
        assert m.mode == ("arm" if then == "go" else "park") and np.allclose(m.hold, end)


def test_a_watch_holds_the_arm_where_it_reads_not_where_its_goal_is():
    m, st, go = sagging()
    go("go", n=20)
    before, sent = st.present.copy(), m._sent.copy()
    out = m.cycle([gp.Intent("stop", why="watch")], st)
    assert np.allclose(out.pose[10:], before[10:]) and not np.allclose(before[10:], sent[10:])
    assert np.allclose(out.pose[:10], sent[:10])                     # the legs carry the robot: they stay where they were sent


def test_the_walks_arm_goal_counts_and_the_policys_legs_do_not():
    m, st = walking(standing_still=True)
    m.sag = np.r_[np.full(10, math.radians(5)), np.radians([12, 22, 15, 11, 9, 6])]
    m._sent = np.r_[HUB[:10] + 0.02, HUB[10:]]                       # legs last held by the program long ago
    st.present = HUB - SAG
    m.cycle([STICK], st)
    m.cycle([STICK], st)
    assert np.allclose(st.at[10:], HUB[10:]) and np.allclose(st.at[:10], st.present[:10])


def test_the_controller_takes_the_sag_from_the_saturation_figures(tmp_path):
    c, _, _ = controller(tmp_path, None)
    assert not c.machine.sag[10:].any()                              # none is known before the start checks
    c.start_checks()
    figures = json.loads((library.MOTIONS.parent / "saturation.json").read_text())["joints"]
    assert np.allclose(np.degrees(c.machine.sag[10:]), [figures[n]["error_held_deg"] + 1.0 for n in config.ARM])
    assert np.allclose(np.degrees(c.machine.sag[:10]), 5.0)


def test_a_dead_imu_is_said_once_and_again_to_a_press():
    m, st = walking()
    st.imu_ok = False
    said = [any("IMU" in s for s in m.cycle([STICK] + ([gp.Intent("pause")] if k == 60 else []), st).messages) for k in range(100)]
    assert [k for k, v in enumerate(said) if v] == [0, 60]


def test_a_start_says_when_the_stored_walking_motions_are_for_another_stop(tmp_path):
    from soduck import walk
    stand = tuple(HUB[:10])
    other = (0.3,) + stand[1:]
    limits = {"x": (-0.1, 0.1), "y": (-0.1, 0.1), "yaw": (-1.0, 1.0), "fast_gait": True}
    sets, _, data = library.load(motions_file(tmp_path))
    assert walk.stop_check(sets, data, policy.Cleared("0" * 64, **limits, stand=stand)) == \
        ("walking stance", True, "walking stance: the policy stops where the stored motions expect it")
    what, ok, text = walk.stop_check(sets, data, policy.Cleared("0" * 64, **limits, stand=other))
    assert ok and "will not change to Arm" in text                   # said, not refused: the walk itself is cleared
    what, ok, text = walk.stop_check(sets, data, policy.Cleared("0" * 64, **limits))
    assert ok and "not known" in text


# ------------------------------------------------------------------ soles that read off level: a leg's zero
def gravity(arm, legs):
    """What the accelerometer reads with the left sole flat on a level floor."""
    from soduck.arm import sole_frames
    return 9.81 * sole_frames(arm, legs)[0][:3, 2]


def test_the_soles_are_read_against_level_from_the_legs_and_the_imu():
    from soduck.arm import load_arm, soles_off
    arm = load_arm()
    legs_at = library.load()[0]["study"].hub[:10]
    up = gravity(arm, legs_at)
    assert np.allclose(soles_off(arm, legs_at, up), 0.0, atol=0.3)   # the study's hub: both soles flat
    ankles = [n in (4, 9) for n in range(10)]
    for legs, expected in ((ankles, (6.0, 6.0)), ([n == 9 for n in range(10)], (0.0, 6.0)), ([n == 3 for n in range(10)], (6.0, 0.0))):
        off = soles_off(arm, legs_at + np.radians(6.0) * np.array(legs), up)
        assert np.allclose(np.abs(off), expected, atol=0.4), off
    tipped = soles_off(arm, legs_at, [up[0] * math.cos(0.1) + up[2] * math.sin(0.1), up[1], up[2] * math.cos(0.1) - up[0] * math.sin(0.1)])
    assert abs(tipped[0] - tipped[1]) < 0.3 and abs(tipped[0]) == pytest.approx(math.degrees(0.1), abs=0.4)    # a slope: both alike


@pytest.mark.parametrize("soles, walks", [(None, False), ((0.0, 0.0), True), ((4.0, 0.5), True), ((4.0, -4.0), False), ((5.0, 0.0), False), ((0.0, -5.0), False),
                                          ((float("nan"), 0.0), False), ((0.0, float("nan")), False)])
def test_the_robot_does_not_walk_on_soles_that_read_off_level(soles, walks):
    m, st = walking()
    st.soles = soles
    said = []
    for _ in range(20):
        out = m.cycle([STICK], st)
        said += out.messages
        assert out.walk == (STICK.value if walks else (0.0, 0.0, 0.0, False)) and not out.paused      # the policy goes on balancing
    assert sum("not walking" in s for s in said) == (0 if walks else 1)
    st.soles = (0.0, 0.0)
    assert m.cycle([STICK], st).walk == STICK.value


def on_a_slope(up, ahead, left):
    """What the accelerometer reads when the floor under level gravity `up` falls away by so many degrees, ahead and to the left."""
    a, b = math.radians(ahead), math.radians(left)
    pitch = np.array([[math.cos(a), 0, -math.sin(a)], [0, 1, 0], [math.sin(a), 0, math.cos(a)]])
    roll = np.array([[1, 0, 0], [0, math.cos(b), -math.sin(b)], [0, math.sin(b), math.cos(b)]])
    return pitch @ roll @ np.asarray(up, float)


def test_the_floors_slope_is_read_from_both_soles():
    from soduck.arm import floor_off, load_arm, sole_frames, soles_off
    arm = load_arm()
    legs_at = library.load()[0]["study"].hub[:10]
    up = gravity(arm, legs_at)
    assert np.allclose(floor_off(arm, legs_at, up), 0.0, atol=0.3)
    for ahead, left in ((4, 0), (-4, 0), (0, 4), (0, -4), (3, -3)):
        assert np.allclose(floor_off(arm, legs_at, on_a_slope(up, ahead, left)), (ahead, left), atol=0.4), (ahead, left)
    assert max(np.abs(soles_off(arm, legs_at, on_a_slope(up, 0, 6)))) < 0.1              # toes that turn in do not make a twist of it
    hips = library.load()[0]
    for stance in ("study", "walking"):                                                  # a hip's zero that is off sideways is no twist either (a stage breaker's)
        hub = hips[stance].hub[:10]
        level = sum(S[:3, 2] for S in sole_frames(arm, hub)) / 2
        for n in (1, 6):
            off = soles_off(arm, hub + np.radians(5.0) * (np.arange(10) == n), level)
            assert abs(off[0] - off[1]) < 0.4, (stance, n, off)
    one = legs_at + np.radians(4.0) * np.array([n == 4 for n in range(10)])
    assert math.hypot(*floor_off(arm, one, up)) == pytest.approx(2.0, abs=0.3)           # one leg's zero counts half


@pytest.mark.parametrize("floor, walks, said", [(None, True, None), ((0.9, -0.5), True, None), ((2.0, 2.0), True, "a level one is safer"), ((0.0, 3.4), True, "a level one is safer"), ((3.6, 0.0), False, "4 deg off level, down ahead of the robot: not walking"),
                                                ((-3.6, 0.0), False, "down behind the robot"), ((0.0, 3.6), False, "down to its left"), ((1.0, -3.6), False, "down to its right"),
                                                ((float("nan"), 0.0), False, "not walking")])
def test_the_robot_does_not_walk_on_a_floor_that_slopes(floor, walks, said):
    m, st = walking()
    st.floor, seen = floor, []
    for _ in range(20):
        out = m.cycle([STICK], st)
        seen += [t for t in out.messages if "floor" in t]
        assert out.walk == (STICK.value if walks else (0.0, 0.0, 0.0, False)) and not out.paused      # the policy goes on balancing
    assert len(seen) == bool(said) and all(said in t for t in seen), seen
    st.floor = (0.0, 0.0)
    assert m.cycle([STICK], st).walk == STICK.value


@pytest.mark.parametrize("slope, walks", [((2.0, 0.0), True), ((0.0, 5.0), False), ((-4.2, 0.0), False)])
def test_a_floor_that_slopes_is_seen_while_the_robot_stands(tmp_path, slope, walks):
    c, port, up = standing_robot(tmp_path)
    up[0] = on_a_slope(up[0], *slope)
    for k in range(170):
        c.cycle(now=k * config.LOOP_S)
    assert np.allclose(c.floor, slope, atol=0.6), c.floor
    c.inject.append(STICK)
    assert (c.cycle(now=170 * config.LOOP_S).commands[0] > 0) == walks


@pytest.mark.parametrize("feet, after", [((True, True), 45), ((True, False), 500), ((True, True), 60), ((True, True), 150)])
def test_a_robot_carried_to_another_floor_does_not_walk_on_what_it_read_before(tmp_path, feet, after):
    c, port, up = standing_robot(tmp_path)
    level, t = up[0], [0]

    def go(cycles):
        for _ in range(cycles):
            c.cycle(now=t[0] * config.LOOP_S)
            t[0] += 1
    go(170)
    assert c.floor is not None and c.raw is not None
    c.feet = lambda: (False, False)
    go(150)
    assert c.machine.paused                      # in somebody's hands it does not go on
    up[0], c.feet = on_a_slope(level, 0.0, 8.0), lambda: feet
    go(5)
    c.inject.append(gp.Intent("pause"))
    go(after)
    assert not c.machine.paused
    c.inject.append(STICK)
    step = c.cycle(now=t[0] * config.LOOP_S)
    assert step.commands[0] == 0.0 and any("not walking" in s for s in step.messages), step.messages


def test_a_held_robot_with_one_switch_open_may_be_carried_too(tmp_path):
    """A hand under one sole, or a stuck switch: only both feet off the floor took back what was read of the floor before."""
    c, port, up = standing_robot(tmp_path)
    level, t = up[0], [0]

    def go(cycles):
        for _ in range(cycles):
            c.cycle(now=t[0] * config.LOOP_S)
            t[0] += 1
    go(170)
    assert c.raw is not None
    c.machine.paused = c.machine.held = True
    go(5)
    c.feet = lambda: (True, False)
    go(30)
    up[0], c.feet = on_a_slope(level, 0.0, 6.0), lambda: (True, True)
    go(5)
    assert c.raw is None and c.floor is None


@pytest.mark.parametrize("open_for, read", [(2, True), (4, False)])
def test_a_switch_that_bounces_does_not_begin_the_reading_again(tmp_path, open_for, read):
    c, port, up = standing_robot(tmp_path)
    for k in range(170):
        c.feet = lambda k=k: (True, not 60 <= k % 90 < 60 + open_for)
        c.cycle(now=k * config.LOOP_S)
    assert (c.raw is not None) == read


@pytest.mark.parametrize("off_deg, walks", [(0.0, True), (6.0, False)])
def test_ankles_whose_zeros_are_off_are_seen_while_the_robot_stands(tmp_path, off_deg, walks):
    n, up = [0], [None]

    def imu():
        n[0] += 1
        return np.r_[0.01 * np.sin(n[0] + np.arange(3)), up[0]]

    c, port, _ = controller(tmp_path, imu)
    up[0] = gravity(c.arm, HUB[:10])
    c.feet = lambda: (True, True)
    for name in ("left_ankle", "right_ankle"):                       # it stands with flat soles, and the ankles read off
        port.servos[config.LEG_IDS[name]].true_position += ft.rad_to_steps(math.radians(off_deg)) - ft.CENTRE
        port.servos[config.LEG_IDS[name]].set("Present_Position", ft.rad_to_steps(math.radians(off_deg)))
    t = 0.0
    for _ in range(170):
        c.cycle(now=t)
        t += config.LOOP_S
    assert np.allclose(np.abs(c.soles), off_deg, atol=0.8), c.soles
    c.inject.append(STICK)
    step = c.cycle(now=t)
    assert (step.commands[0] > 0) == walks


# ------------------------------------------------------------------ a silent leg servo in stride
def test_a_robot_whose_leg_servo_goes_silent_in_stride_steps_on_until_a_is_pressed():
    from soduck.modes import STEP_ON
    m, st = walking()
    m.cycle([STICK], st)
    st.silent = st.leg_silent = True
    said = []
    for _ in range(100):
        out = m.cycle([gp.Intent("walk", (0.0, 0.2, 0.0, True))], st)            # whatever the stick asks
        said += out.messages
        assert out.walk == STEP_ON and not out.paused
    assert sum("Take hold of the robot, then press B" in s for s in said) == 1
    out = m.cycle([STICK, gp.Intent("pause")], st)
    assert m.paused and out.walk == (0.0, 0.0, 0.0, False) and not out.paused    # a stand first, as after any stop
    for _ in range(round(2 * HOLD_AFTER_S * config.LOOP_HZ)):
        out = m.cycle([STICK], st)
    assert out.paused and m.cycle([STICK, gp.Intent("pause")], st).walk == (0.0, 0.0, 0.0, False)     # no walk on a silent servo


@pytest.mark.parametrize("change", [{"silent": False, "leg_silent": False}, {"imu_ok": False}, {"leg_silent": False}])
def test_stepping_on_ends_in_a_stand_when_the_servo_is_back_or_the_imu_dies_too(change):
    m, st = walking()
    st.silent = st.leg_silent = True
    m.cycle([STICK], st)
    for k, v in change.items():
        setattr(st, k, v)
    for _ in range(3):
        assert m.cycle([STICK], st).walk == (0.0, 0.0, 0.0, False) and m.paused


def silence(c, port, mute, cycles=100, stick=lambda k: True):
    """The commands of a walk in which mute(k) names the joints that answer nothing in cycle k."""
    c.still.update, c.raw, out = lambda *a: False, (0.0, 0.0), []
    for k in range(cycles):
        gone = mute(k)
        for name, i in config.ALL_IDS.items():
            port.servos[i].mute = name in gone
        if stick(k):
            c.inject.append(STICK)
        step = c.cycle(now=k * config.LOOP_S)
        out.append(step.commands[0] if step.policy else 0.0)
    return out


def rocking():
    return np.r_[0.01 * np.random.rand(3), 0, 0, 9.81]


@pytest.mark.parametrize("gone, steps_on", [(["left_knee"], True), (["right_hip_yaw"], True), (["shoulder_pitch"], False), (["left_knee", "right_ankle"], False),
                                            (["left_knee", "gripper"], False), (list(config.ALL_IDS), False)])
def test_only_one_silent_leg_makes_it_step_on(tmp_path, gone, steps_on):
    c, port, _ = controller(tmp_path, rocking)
    seen = silence(c, port, lambda k: gone if k >= 5 else [])
    assert seen[4] > 0 and seen[-1] == (pytest.approx(0.08) if steps_on else 0.0)        # it walked until then


def test_a_robot_that_was_told_to_stand_does_not_step_on(tmp_path):
    c, port, _ = controller(tmp_path, rocking)
    assert silence(c, port, lambda k: ["left_knee"] if k >= 20 else [], stick=lambda k: k < 15)[-1] == 0.0


@pytest.mark.parametrize("every", [10, 25])
def test_a_servo_that_answers_now_and_then_does_not_end_it(tmp_path, every):
    c, port, _ = controller(tmp_path, rocking)
    assert silence(c, port, lambda k: ["left_knee"] if k >= 20 and k % every else [], cycles=300)[-1] == pytest.approx(0.08)


def test_it_steps_on_for_ten_seconds_at_the_most(tmp_path):
    c, port, _ = controller(tmp_path, rocking)
    seen = silence(c, port, lambda k: ["left_knee"] if k >= 5 else [], cycles=700)
    assert sum(v == pytest.approx(0.08) for v in seen) * config.LOOP_S == pytest.approx(10.0, abs=0.1) and seen[-1] == 0.0


# ------------------------------------------------------------------ soles twisted against each other: the ankles' zeros
@pytest.mark.parametrize("twist, mode, moved", [(0.8, "walk", 0.0), (2.0, "walk", 1.0), (-3.0, "walk", -1.5), (3.8, "walk", 1.9), (6.0, "walk", 0.0), (2.0, "arm", 0.0)])
def test_a_twist_that_the_legs_read_under_the_policy_goes_out_of_the_ankles_zeros(tmp_path, twist, mode, moved):
    n = [0]

    def imu():
        n[0] += 1
        return np.r_[0.01 * np.sin(n[0] + np.arange(3)), up]

    c, port, _ = controller(tmp_path, imu)
    up = gravity(c.arm, HUB[:10])
    c.feet, c.machine.mode = lambda: (True, True), mode
    for name, sign in (("left_ankle", 1), ("right_ankle", -1)):      # read: soles that lie flat on the floor stand twisted
        servo = port.servos[config.LEG_IDS[name]]
        servo.true_position += ft.rad_to_steps(sign * math.radians(twist) / 2) - ft.CENTRE
        servo.set("Present_Position", int(servo.true_position))
    raw = dict(c.hwi.joints_offsets)
    t, said, moves = 0.0, [], []
    for _ in range(600):
        before = c.hwi.joints_offsets["left_ankle"]
        c.cycle(now=t)
        said += [s for s in c.messages if "twisted" in s and s not in said]
        moves.append(abs(c.hwi.joints_offsets["left_ankle"] - before))
        t += config.LOOP_S
    done = {k: math.degrees(v - raw[k]) for k, v in c.hwi.joints_offsets.items() if v != raw[k]}
    assert done == ({} if not moved else {"left_ankle": pytest.approx(moved, abs=0.2), "right_ankle": pytest.approx(-moved, abs=0.2)})
    assert max(moves) <= math.radians(0.5) * config.LOOP_S * 1.001   # no jump under a robot that stands
    assert any("moved by" in s for s in said) == bool(moved)
    assert c.horn_moved == (abs(twist) > 2.5 and mode == "walk")
    if moved:
        assert abs(c.soles[0] - c.soles[1]) < 0.3
        assert c.raw[0] - c.raw[1] == pytest.approx(twist, abs=0.3)      # what is judged is what the zeros said


def test_a_bad_zero_is_not_corrected_away(tmp_path):
    """One ankle 6 degrees off: shared out between both it would read 3 and 3, and walk."""
    n = [0]

    def imu():
        n[0] += 1
        return np.r_[0.01 * np.sin(n[0] + np.arange(3)), up]

    c, port, _ = controller(tmp_path, imu)
    up, c.feet = gravity(c.arm, HUB[:10]), lambda: (True, True)
    servo = port.servos[config.LEG_IDS["right_ankle"]]
    servo.true_position += ft.rad_to_steps(math.radians(6.0)) - ft.CENTRE
    servo.set("Present_Position", int(servo.true_position))
    for k in range(500):
        c.cycle(now=k * config.LOOP_S)
    c.inject.append(STICK)
    assert c.cycle(now=500 * config.LOOP_S).commands[0] == 0.0 and c.untwisted == 0.0


def test_soles_that_were_never_read_are_not_taken_for_level(tmp_path):
    c, port, _ = controller(tmp_path, rocking)
    c.feet = lambda: (True, False)                                   # a foot switch that stays open
    said = []
    for k in range(200):
        c.inject.append(STICK) if k > 150 else None
        step = c.cycle(now=k * config.LOOP_S)
        said += step.messages
    assert step.commands[0] == 0.0 and any("not walking until it has stood still" in s for s in said)


@pytest.mark.parametrize("then", ["pause", "arm"])
def test_the_twist_goes_out_without_a_jump_after_a_pause_too(tmp_path, then):
    """In Walk with the policy off nothing writes the legs' goals. Zeros moved there would all come at once with the next goal."""
    from soduck import settle
    from soduck.arm import load_arm
    from soduck.cli import saturation_data
    n = [0]

    def imu():
        n[0] += 1
        return np.r_[0.01 * np.sin(n[0] + np.arange(3)), up]

    c, port, _ = controller(tmp_path, imu, settle=settle.Settle.predicted(load_arm(), saturation_data()))
    up, c.feet = gravity(c.arm, HUB[:10]), lambda: (True, True)
    for name, sign in (("left_ankle", 1), ("right_ankle", -1)):
        servo = port.servos[config.LEG_IDS[name]]
        servo.true_position += ft.rad_to_steps(sign * math.radians(1.9)) - ft.CENTRE
        servo.set("Present_Position", int(servo.true_position))
    for servo in port.servos.values():
        servo.set("Torque_Enable", 1)
    c.cycle(now=0)
    c.hwi.set_legs(c.hwi.posture16()[:10])
    c.inject.append(gp.Intent("pause"))
    goal = []
    for k in range(1, 900):
        if k == 500:
            c.inject.append(gp.Intent("pause") if then == "pause" else gp.Intent("mode", "arm"))
        step = c.cycle(now=k * config.LOOP_S)
        if step.policy:                                              # as the walking script does: the policy's goals, every cycle
            c.hwi.set_legs([c.hwi.goals[name] for name in config.STUDY_LEGS])
        goal.append(port.servos[config.LEG_IDS["left_ankle"]].get("Goal_Position") * 360 / ft.STEPS_PER_TURN)
    assert np.abs(np.diff(goal)).max() < 0.3
    assert c.untwisted == pytest.approx(1.9, abs=0.2)


def test_held_legs_that_give_way_after_a_pause_are_not_read_as_a_twist(tmp_path):
    """The policy's stand has read the soles flat. The legs held after it sag, the two feet not alike, and that is no error of their zeros."""
    n = [0]

    def imu():
        n[0] += 1
        return np.r_[0.01 * np.sin(n[0] + np.arange(3)), up]

    c, port, _ = controller(tmp_path, imu)
    up, c.feet = gravity(c.arm, HUB[:10]), lambda: (True, True)
    said = []
    for k in range(850):
        if k == 200:
            assert c.raw is not None and not c.was_held
            c.inject.append(gp.Intent("pause"))
        if 250 <= k < 300:                                          # 1.5 degrees in each ankle, over a second
            for name, sign in (("left_ankle", 1), ("right_ankle", -1)):
                servo = port.servos[config.LEG_IDS[name]]
                servo.true_position += sign * math.degrees(math.radians(1.5) / 50) / 360 * ft.STEPS_PER_TURN
                servo.set("Present_Position", int(servo.true_position))
        if k == 550:
            assert c.was_held
            c.inject.append(gp.Intent("park"))
        said += c.cycle(now=k * config.LOOP_S).messages
    assert c.machine.mode == "park" and c.untwisted == 0.0 and not any("twisted" in s for s in said), said


# ------------------------------------------------------------------ a gyro from the legs, for a dead IMU
def test_the_legs_gyro_turns_the_way_gravity_does():
    """Gravity's direction in the trunk moves as u x w while the trunk turns at w."""
    from soduck.arm import LegGyro, load_arm, sole_frames
    arm, rng = load_arm(), np.random.default_rng(1)
    for side in (0, 1):
        feet = (side == 0, side == 1)
        for _ in range(20):
            a, b = HUB[:10].copy(), HUB[:10].copy()
            b[5 * side:5 * side + 5] += rng.normal(0, 0.01, 5)
            gyro = LegGyro(arm)
            assert not gyro.rate(a, feet, 0.02).any()
            w = gyro.rate(b, feet, 0.02) / LegGyro.SHARE
            before, after = (sole_frames(arm, q)[side][:3, 2] for q in (a, b))
            assert np.allclose((after - before) / 0.02, np.cross((before + after) / 2, w), atol=0.03)
    gyro = LegGyro(arm)
    gyro.rate(HUB[:10], (True, False), 0.02)
    swing = HUB[:10] + np.r_[np.zeros(5), np.full(5, 0.1)]
    assert not gyro.rate(swing, (True, False), 0.02).any()           # the other leg swings: the trunk stands
    assert np.abs(gyro.rate(HUB[:10] + 0.5, (True, False), 0.02)).max() <= LegGyro.SHARE * LegGyro.LIMIT
    assert not gyro.rate(HUB[:10], (False, True), 0.02).any() and not gyro.rate(None, None, 0.02).any()


def test_with_both_feet_down_the_legs_gyro_does_not_drop_out():
    """It took the lower foot, and with noise in the joints that is now the one and now the other: most of the time it said nothing."""
    from soduck.arm import LegGyro, load_arm
    gyro, rng = LegGyro(load_arm()), np.random.default_rng(1)
    gyro.rate(HUB[:10], (True, True), 0.02)
    said = [gyro.rate(HUB[:10] + rng.normal(0, 0.005, 10), (True, True), 0.02) for _ in range(30)]
    assert all(np.any(w) for w in said)
    up = gyro.rate(HUB[:10], (False, False), 0.02)                   # a robot in the air, or switches that stay open: the lower foot
    assert np.isfinite(up).all() and sum(gyro.down) == 1


def test_a_dead_imu_gives_the_policy_the_turning_of_the_legs(tmp_path):
    dead, n = [False], [0]

    def imu():
        n[0] += 1
        return np.zeros(6) if dead[0] else np.r_[0.01 * np.sin(n[0] + np.arange(3)), 0, 0, 9.81]

    c, port, _ = controller(tmp_path, imu)
    c.feet = lambda: (True, False)
    for k in range(20):
        c.cycle(now=k * config.LOOP_S)
    dead[0], c.still.update = True, lambda *a: False
    turned = []
    for k in range(20, 26 + ZERO_READS):                             # the first few are taken for a slip of the wire
        servo = port.servos[config.LEG_IDS["left_ankle"]]
        servo.set("Present_Position", servo.get("Present_Position") + 8)                  # 0.7 deg a cycle: 0.61 rad/s
        turned.append(c.cycle(now=k * config.LOOP_S).imu)
    assert not turned[ZERO_READS][:3].any() and np.linalg.norm(turned[-1][:3]) == pytest.approx(0.3 * 0.61, abs=0.02)
    assert np.allclose(turned[-1][3:], (0, 0, 9.81), atol=0.1)


def test_a_dead_imu_is_told_the_policys_lean_and_not_the_held_legs(tmp_path):
    """The held legs stand level and this policy leans. A robot that walks off at once has only been read on held legs."""
    dead, n, up = [False], [0], [np.array([0.0, 0.0, 9.81])]

    def imu():
        n[0] += 1
        return np.zeros(6) if dead[0] else np.r_[0.01 * np.sin(n[0] + np.arange(3)), up[0]]

    legs = HUB[:10].copy()
    legs[[1, 6]] += 0.2                                              # both hips rolled: a trunk that leans
    limits = policy.Cleared("0" * 64, x=(-0.15, 0.15), y=(-0.2, 0.2), yaw=(-1.0, 1.0), fast_gait=True, stand=tuple(legs))
    c, _, _ = controller(tmp_path, imu, limits=limits)
    c.machine.paused = c.machine.held = True
    for k in range(100):                                             # a stand on held legs
        c.cycle(now=k * config.LOOP_S)
    c.machine.paused = c.machine.held = False
    for k in range(100, 110):                                        # the policy is on for a fifth of a second
        c.cycle(now=k * config.LOOP_S)
    assert np.allclose(c._standing_reading()[3:], 9.81 * c.lean) and abs(c.lean[1]) > 0.1
    up[0] = np.array([0.0, -2.0, 9.6])                               # and then stands, as this robot's IMU reads it
    for k in range(110, 260):
        c.cycle(now=k * config.LOOP_S)
    dead[0] = True
    assert np.allclose(c.cycle(now=260 * config.LOOP_S).imu, (0, 0, 0, 0, -2.0, 9.6), atol=0.01)


# ------------------------------------------------------------------ what the second review of this found
def leg_off(port, joint, deg):
    servo = port.servos[config.LEG_IDS[joint]]
    servo.true_position += ft.rad_to_steps(math.radians(deg)) - ft.CENTRE
    servo.set("Present_Position", int(servo.true_position))


def standing_robot(tmp_path, **options):
    """A robot that stands on both feet with a live IMU, gravity as the hub's legs have it."""
    n, up = [0], [None]

    def imu():
        n[0] += 1
        return np.r_[0.01 * np.sin(n[0] + np.arange(3)), up[0]]

    c, port, _ = controller(tmp_path, imu, **options)
    up[0], c.feet = gravity(c.arm, HUB[:10]), lambda: (True, True)
    return c, port, up


def test_a_flaky_servo_does_not_keep_the_walk_of_before(tmp_path):
    """It missed every eleventh reading for a while, so all never answered; the stick was let go long before it went silent for good."""
    c, port, _ = controller(tmp_path, rocking)
    c.raw, walked = (0.0, 0.0), []
    for k in range(700):
        port.servos[config.LEG_IDS["left_knee"]].mute = k in (20, 21) or 20 < k < 400 and k % 11 == 1 or k >= 400
        if k < 30:
            c.inject.append(STICK)
        walked.append(c.cycle(now=k * config.LOOP_S).commands[0])
    assert walked[10] > 0 and not any(walked[60:])


@pytest.mark.parametrize("twist", [2.5, 3.8])
def test_a_walk_begun_while_the_zeros_move_goes_on(tmp_path, twist):
    c, port, _ = standing_robot(tmp_path)
    leg_off(port, "left_ankle", twist / 2)
    leg_off(port, "right_ankle", -twist / 2)
    walked = []
    for k in range(500):
        if k >= 130:
            c.inject.append(STICK)
            c.still.update = lambda *a: False
        walked.append(c.cycle(now=k * config.LOOP_S).commands[0])
    assert all(walked[131:]) and c.untwisted == pytest.approx(twist / 2, abs=0.2)


def test_held_legs_say_nothing_of_the_soles(tmp_path):
    """Legs held in Walk read their own goals. The policy lays the feet flat, and only then a bad ankle shows."""
    c, port, _ = standing_robot(tmp_path)
    c.machine.paused = c.machine.held = True
    leg_off(port, "left_ankle", 1.9)                                 # under a held robot this may be its load
    for k in range(100):
        c.cycle(now=k * config.LOOP_S)
    assert c.raw is None and c.untwisted == 0.0
    c.inject.append(gp.Intent("pause"))
    leg_off(port, "left_ankle", 4.1)
    walked = []
    for k in range(100, 300):
        c.inject.append(STICK)
        walked.append(c.cycle(now=k * config.LOOP_S).commands[0])
    assert not any(walked) and c.raw[0] == pytest.approx(6.0, abs=0.5)


def test_a_robot_told_to_walk_at_once_stands_first_and_then_walks(tmp_path):
    c, _, _ = standing_robot(tmp_path)
    walked, said = [], []
    for k in range(200):
        c.inject.append(STICK)
        step = c.cycle(now=k * config.LOOP_S)
        walked.append(step.commands[0])
        said += step.messages
    first = next(k for k, v in enumerate(walked) if v)
    assert 2.4 < first * config.LOOP_S < 3.0 and all(walked[first:])
    assert sum("not walking until it has stood still" in s for s in said) == 1


def test_an_accelerometer_that_reads_nothing_is_a_dead_imu(tmp_path):
    """Its gyro lived on, and no gravity at all read as level soles."""
    c, port, up = standing_robot(tmp_path)
    leg_off(port, "left_ankle", 6.0)
    leg_off(port, "right_ankle", 6.0)
    up[0] = np.zeros(3)
    for k in range(150):
        c.cycle(now=k * config.LOOP_S)
    c.inject.append(STICK)
    assert c.cycle(now=3.0).commands[0] == 0.0 and c.raw is None and not c.stood and not c.balanced


def test_one_missed_reading_of_another_servo_does_not_end_the_steps(tmp_path):
    c, port, _ = controller(tmp_path, rocking)
    seen = silence(c, port, lambda k: (["left_knee"] if k >= 5 else []) + (["gripper"] if k == 60 else []), cycles=200)
    assert seen[-1] == pytest.approx(0.08)


def test_the_end_of_the_steps_is_told(tmp_path):
    for then, words in ((lambda k: ["left_knee", "right_knee"] if k >= 60 else ["left_knee"], "it stops walking now"), (lambda k: [] if k >= 60 else ["left_knee"], "answers again")):
        c, port, _ = controller(tmp_path, rocking)
        said, tell = [], c._tell
        c._tell = lambda text, *shake: (said.append(text), tell(text, *shake))
        seen = silence(c, port, lambda k: then(k) if k >= 5 else [], cycles=200)
        assert seen[50] == pytest.approx(0.08) and seen[-1] == 0.0
        assert sum(words in s for s in said) == 1, said


@pytest.mark.parametrize("press", ["arm", "park"])
def test_the_twist_is_read_before_the_arm_may_reach(tmp_path, press):
    """Y or Park just after a stop: the arm waits for the reading, two seconds on the policy, and the twist goes out on the way to the hub."""
    from soduck import settle
    from soduck.arm import load_arm
    from soduck.cli import saturation_data
    c, port, _ = standing_robot(tmp_path, settle=settle.Settle.predicted(load_arm(), saturation_data()))
    leg_off(port, "left_ankle", 1.0)
    leg_off(port, "right_ankle", -1.0)
    for servo in port.servos.values():
        servo.set("Torque_Enable", 1)
    c.raw, said, left, balanced = (0.0, 0.0), [], None, []
    for k in range(500):
        if k < 50:
            c.inject.append(STICK)
        if k == 78:                                                  # it has stood for half a second, not for two and a half
            c.inject.append(gp.Intent("mode", "arm") if press == "arm" else gp.Intent("park"))
        step = c.cycle(now=k * config.LOOP_S)
        said += step.messages
        if left is None and c.machine.mode != "walk":
            left = k
        balanced += [step.policy] if left is None else []
    assert 150 < left < 210 and c.untwisted == pytest.approx(1.0, abs=0.2)
    assert all(balanced[:-1])                                       # it is read while the policy balances, not on held legs
    assert not any("staying in Walk" in s for s in said) and any("zeros are moved by" in s for s in c.messages)


def test_a_pause_holds_the_legs_once_the_robot_has_stood_for_two_seconds(tmp_path):
    """Half a second of stillness is not yet the policy's stand: held there, one of the worst simulated robots fell in 2 of 128 changes to Arm."""
    c, port, _ = standing_robot(tmp_path)
    c.raw, held = (0.0, 0.0), None
    for k in range(300):
        if k < 50:
            c.inject.append(STICK)
        if k == 50:
            c.inject.append(gp.Intent("pause"))
        if not c.cycle(now=k * config.LOOP_S).policy and held is None:
            held = k
    assert 50 + 100 < held < 50 + 150


def cycles_of(c, t, cycles, *intents):
    for _ in range(cycles):
        c.inject.extend(intents)
        step = c.cycle(now=t[0] * config.LOOP_S)
        t[0] += 1
        yield step


@pytest.mark.parametrize("axis", [0, 1, 2])
def test_a_gyro_axis_that_dies_ends_the_walk_and_no_press_starts_it_again(tmp_path, axis):
    """The watch alone was tested, not that the program tells it when the robot walks (controller.stepping)."""
    c, port, up = standing_robot(tmp_path)
    live = c.imu

    def dead():
        r = np.array(live())
        r[axis] = 0.02
        return r
    t = [0]
    c.imu = dead
    assert not any("IMU" in m for s in cycles_of(c, t, 170) for m in s.messages)          # standing still it says nothing of an axis that keeps still
    moving = [any(s.commands[:3]) for s in cycles_of(c, t, 60, STICK)]
    assert moving[0] and 0.45 <= sum(moving) * config.LOOP_S <= 0.6, sum(moving)
    list(cycles_of(c, t, 100))                                                            # to a stand, the stick let go
    list(cycles_of(c, t, 1, gp.Intent("pause")))
    list(cycles_of(c, t, 100))
    assert not any(any(s.commands[:3]) for s in cycles_of(c, t, 20, STICK) if s.commands is not None)


def test_a_dead_axis_stays_dead_until_it_moves():
    """Otherwise the stop that it causes would clear it, and the robot would walk on."""
    w, n = ImuWatch(), [0]

    def told(steps, x=0.02):
        n[0] += 1
        return w.update(config.LOOP_S, np.r_[x, 0.01 * math.sin(n[0]), 0.01 * math.cos(n[0]), 0.0, 0.1 * math.sin(n[0]), 9.8], steps=steps)
    assert [told(True) for _ in range(40)].index("the gyro's x axis is dead") * config.LOOP_S == pytest.approx(ImuWatch.AXIS_S, abs=0.021)
    assert told(False) and told(False)
    assert told(False, 0.03) is None and told(True, 0.03) is None


def test_one_foot_that_touches_badly_under_the_policy_does_not_take_the_reading_back(tmp_path):
    """Only held legs are carried: under the policy a switch that stays open for a second is a bad switch, not another floor."""
    c, port, up = standing_robot(tmp_path)
    t = [0]
    list(cycles_of(c, t, 170))
    read = c.raw
    assert read is not None and not c.was_held
    c.feet = lambda: (True, False)
    list(cycles_of(c, t, 80))
    assert c.raw is read


def test_a_robot_carried_with_held_legs_is_not_read_on_them(tmp_path):
    """Set down on another floor the held legs do not lay the soles flat: no reading until the policy has stood."""
    c, port, up = standing_robot(tmp_path)
    t = [0]
    list(cycles_of(c, t, 170))
    c.machine.paused = c.machine.held = True
    list(cycles_of(c, t, 5))
    assert c.was_held
    c.feet = lambda: (False, False)
    list(cycles_of(c, t, 60))
    c.feet = lambda: (True, True)
    list(cycles_of(c, t, 250))
    assert c.was_held and c.raw is None and c.floor is None


def test_an_empty_reading_between_the_controllers_and_the_policys_is_not_given_to_it():
    from soduck.walk import StandInImu
    readings = [{"gyro": np.full(3, 0.1 * k), "accelero": np.array([0.0, 0.0, g])} for k, g in enumerate((9.81, 0.0, 9.7))]
    imu = StandInImu(types.SimpleNamespace(get_data=lambda: readings.pop(0)))
    assert [imu.get_data()["accelero"][2] for _ in range(3)] == [9.81, 9.81, 9.7]
    imu.instead = [0.0, 0.0, 0.0, 1.0, 0.0, 9.6]
    assert imu.get_data()["accelero"].tolist() == [1.0, 0.0, 9.6]


def test_what_the_imu_read_before_it_was_gone_is_not_its_reading_afterwards(tmp_path):
    reads = [None]

    def imu():
        if reads[0] is None:
            raise OSError("no answer")
        return reads[0]

    c, port, _ = controller(tmp_path, imu)
    good = np.r_[0.01, 0.02, 0.03, 0.0, 0.0, 9.81]
    seen = []
    for k, reads[0] in enumerate((good, np.zeros(6), good + 0.001, None, np.zeros(6))):
        c.cycle(now=k * config.LOOP_S)
        seen.append(None if c.last_imu is None or not any(c.last_imu[3:]) else c.last_imu[5])
    assert seen == [9.81, 9.81, pytest.approx(9.811), None, None]
