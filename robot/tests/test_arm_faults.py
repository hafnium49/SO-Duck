"""What goes wrong while the arm moves or holds, the robot standing on its legs: each of these once dropped the arm, snapped it to an old goal,
let the legs go, or left a person with a message that was not true. test_walk_faults.py has the same for the walk."""

import math
from collections import Counter
from types import SimpleNamespace

import numpy as np
import pytest

from soduck import arm as armlib
from soduck import config, controller, library, settle
from soduck import feetech as ft
from soduck import gamepad as gp
from soduck.bus import Bus
from soduck.drive import Drive
from soduck.hwi import HWI
from soduck.modes import ModeMachine, Status
from soduck.stage import Stop
from soduck.stage_robot import policy_runs

from test_program import HUB, half_way_setup
from test_settle import ARM, DATA, PREDICTED, RESTANCE, SETS, STUDY, Run
from test_walk import START, live_walker, needs_upstream

JAW = config.ARM_IDS[config.JAW]


class Pad:
    def __init__(self, run):
        self.run, self.on, self.axes, self.hat = run, True, {}, (0, 0)
        self.since = None
        self.buttons = dict.fromkeys(("A", "B", "X", "Y", "LB", "RB"), False)

    @property
    def latest(self):
        return gp.Sample(self.run.t, dict(self.axes), dict(self.buttons), self.hat, connected=self.on, changed_t=self.since)

    def hold(self, name, seconds):
        self.buttons[name] = True
        self.run.go(seconds=seconds)
        self.buttons[name] = False
        self.run.go(seconds=0.1)


def begun(*lines, seconds=0.1, **options):
    """At the study hub, the legs stiff, a gamepad there; then the lines typed."""
    run = Run(**options)
    run.go("start", seconds=2.5)
    run.c.pad = Pad(run)
    run.go("stored", *lines, seconds=seconds)
    return run


def volts(run, tenths):
    for servo in run.port.servos.values():
        servo.set("Present_Voltage", tenths)


def live_imu(run, tilt=lambda: 0.0, spike=lambda: None):
    """The IMU of a robot whose soles are flat, tipped over by tilt() degrees; spike(): one garbage reading instead."""
    last = [None]

    def imu():
        a = math.radians(tilt())
        up = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]]) @ settle.up_in_trunk(ARM, run.joints()[:10])
        gyro, last[0] = np.zeros(3) if last[0] is None else np.cross(up, last[0]) / config.LOOP_S, up
        bad = spike()
        return np.array(bad, float) if bad is not None else np.r_[gyro, 9.81 * up] + 1e-3 * np.random.default_rng(round(1000 * run.t)).normal(size=6)
    run.c.imu = imu


def between_the_jaws(run, degrees):
    """An object that keeps the jaw `degrees` open. The gripper pushes with the duty of its error and lets go, as its settings have it,
    after 2 s above Overload_Torque (25 %). Returns a function that takes the object out and presses the jaw to where its goal is."""
    jaw, over = run.port.servos[JAW], [0.0]
    step, at = jaw.step, ft.rad_to_steps(math.radians(degrees))
    jaw.set("Torque_Limit", config.GRIPPER_LIMITS["Torque_Limit"])

    def held(dt):
        step(dt)
        jaw.true_position = max(jaw.true_position, at)
        jaw.set("Present_Position", round(jaw.true_position))
        push = (at - jaw.get("Goal_Position")) * 2 * math.pi / 4096 * settle.DUTY_PER_RAD_P * jaw.get("P_Coefficient")
        pushes = jaw.get("Torque_Enable") and jaw.true_position <= at + 1 and 100 * push > config.GRIPPER_LIMITS["Overload_Torque"]
        over[0] = over[0] + dt if pushes else 0.0
        if over[0] > 2.0:
            jaw.let_go()
    jaw.step = held

    def out():
        jaw.step = step
        jaw.true_position = float(jaw.get("Goal_Position"))
        jaw.set("Present_Position", round(jaw.true_position))
    return out


# ------------------------------------------------------------------ 1: the whole robot snaps
@pytest.mark.parametrize("where", ["hub_to_park", "hub_to_13"])
def test_in_idle_a_gamepad_that_is_lost_moves_nothing(where):
    """After Ctrl-C the servos hold; the program is started again, and before any start the gamepad goes to sleep."""
    run = Run()
    for name, angle in zip(config.JOINTS_16, STUDY.library[where].postures[-1]):
        run.put(config.ALL_IDS[name], angle)
    for servo in run.port.servos.values():
        servo.set("Goal_Position", servo.get("Present_Position"))
        servo.set("Torque_Enable", 1)
    run.c.pad = Pad(run)
    run.go(seconds=0.5)
    before = run.joints()
    run.c.pad.on = False
    run.go(seconds=1.0)
    assert run.c.machine.mode == "idle" and not run.c.powered
    assert np.degrees(np.abs(run.joints() - before)).max() < 3.0


# ------------------------------------------------------------------ 2, 3: the fall watch
def test_one_garbage_reading_of_the_gyro_is_no_fall():
    """2000 deg/s on three axes for 20 ms, gravity unchanged before and after: no robot turns so. The arm must not get its torque cut."""
    run, spike = begun(), [None]
    live_imu(run, spike=lambda: spike.pop() if len(spike) > 1 else None)
    run.go(seconds=2.0)
    run.go("go 13", seconds=27.0)
    before = run.joints()
    spike.append([34.9, 34.9, 34.9, 0.0, 0.0, 9.81])
    run.go(seconds=2.0)
    assert np.degrees(np.abs(run.joints() - before)).max() < 5.0, run.said[-1]
    assert run.c.machine.mode != "fallen"


@pytest.mark.parametrize("feet", [(False, True), (True, False)])
def test_a_fall_is_seen_though_a_foot_switch_stays_open(feet):
    run, tilt = begun(), [0.0]
    live_imu(run, tilt=lambda: tilt[0])
    run.c.feet = lambda: feet
    run.go(seconds=3.0)
    run.go("go 13", seconds=4.0)
    for k in range(60):                                      # over within 1.2 s, and it stays there
        tilt[0] = 1.5 * k
        run.go(seconds=config.LOOP_S)
    run.go(seconds=3.0)
    assert run.c.machine.mode == "fallen" or any("foot switch" in t for t in run.said), (run.c.machine.mode, run.said[-2:])


# ------------------------------------------------------------------ 4: something in the jaws
def test_a_park_with_something_in_the_jaws_can_still_be_done_once_it_is_out():
    """'parking: waiting for the jaw to close (press B first, then empty the gripper)': meanwhile the gripper pushes itself into its overload."""
    run = begun("jaw open", seconds=2.0)
    take_out = between_the_jaws(run, 9.0)
    run.go("park", seconds=6.0)
    take_out()
    run.go("park", seconds=15.0)
    assert run.c.machine.mode == "park", Counter(run.said).most_common(5)


def test_the_robot_comes_back_from_a_pickup_whose_cube_is_too_large():
    motion = STUDY.library["hub_to_pickup"]
    run = begun("go pickup", leg_sag_deg={"left_knee": 1.0, "right_knee": 1.0})
    player = run.c.machine.player
    assert run.go(seconds=60, until=lambda: player.motion is not None and player.t > motion.widest_t + 0.5)
    take_out = between_the_jaws(run, 9.0)                    # 27 mm where 20 were expected
    assert run.go(seconds=60, until=lambda: run.c.machine.mode == "arm")
    run.go(seconds=1.0)
    take_out()
    run.go("go pickup", seconds=30.0)                        # A: back to the hub
    off = np.degrees(np.abs(run.joints() - STUDY.hub)).max()
    assert off < 5.0, (round(off), Counter(run.said).most_common(5))


@pytest.mark.parametrize("stopped", [False, True])
def test_the_way_back_with_the_cube_does_not_ask_for_the_next_pickup(stopped):
    """It said "press A again there": a person did, with a hand under the cube, and three seconds after the jaw was empty the arm set off."""
    motion = STUDY.library["hub_to_pickup"]
    run = begun("go pickup")
    assert run.go(seconds=60, until=lambda: run.c.machine.player.motion is not None and run.c.machine.player.t > motion.widest_t + 0.5)
    between_the_jaws(run, 3.3)                               # the 20 mm cube
    if stopped:                                              # by B, on the lift
        assert run.go(seconds=60, until=lambda: run.c.machine.player.motion is not None and run.c.machine.player.t > run.c.machine.player.motion.duration - 0.7)
        run.go("stop", seconds=2.0)
    assert run.go(seconds=60, until=lambda: run.c.machine.mode == "arm")
    run.go("go pickup", seconds=30.0)
    assert np.degrees(np.abs(run.joints() - STUDY.hub)).max() < 5.0
    assert any("hands away until it stands there" in t for t in run.said) and not any("press A again" in t for t in run.said), Counter(run.said).most_common(5)


# ------------------------------------------------------------------ 5: leaving the pad
def off_the_pad_with_the_jaw_held():
    run = begun("park", seconds=16.0)
    assert run.c.machine.mode == "park"
    take_out = between_the_jaws(run, 4.0)
    run.go(seconds=0.5)
    run.c.pad.hold("Y", 1.2)
    assert any("waiting for the jaw" in t and "hold B first" in t for t in run.said)
    return run, take_out


def test_the_b_that_a_wait_on_the_pad_asks_for_does_not_let_the_legs_go():
    run, _ = off_the_pad_with_the_jaw_held()
    run.c.pad.buttons["B"] = True                            # a firm press
    legs = [run.port.servos[i] for i in config.LEG_IDS.values()]
    run.go(seconds=1.2, until=lambda: not all(s.get("Torque_Enable") for s in legs))
    assert all(s.get("Torque_Enable") for s in legs), run.said[-2:]


def test_a_wait_for_the_jaw_on_the_pad_goes_on_once_the_jaw_is_free():
    run, take_out = off_the_pad_with_the_jaw_held()
    take_out()
    run.go(seconds=5.0)
    assert run.c.machine.mode == "moving" or run.c.machine.pending is None, "it still waits, and says so to nobody"


@pytest.mark.parametrize("where", ["on the pad", "at the hub, a park", "at the hub, a reach"])
def test_the_hand_that_frees_the_jaw_gets_three_seconds_before_the_arm_sets_off(where):
    """The fingers hold what a hand has to take out, and the motion waits for nothing but the jaw's reading."""
    if where == "on the pad":
        run, take_out = off_the_pad_with_the_jaw_held()
    else:
        run = begun("jaw open", seconds=2.0)
        take_out = between_the_jaws(run, 9.0)
        run.go("park" if where.endswith("park") else "go 13", seconds=1.0)
    m = run.c.machine
    run.go(seconds=0.8 if where.endswith("reach") else 4.0)        # a quick hand, and a slow one
    take_out()
    free = run.go(seconds=3.0, until=lambda: any("hands away: the jaw is free" in t for t in run.said))
    at = run.joints()
    run.go(seconds=0.5)
    run.c.pad.buttons["X"] = True                            # an impatient press
    run.go(seconds=0.3)
    run.c.pad.buttons["X"] = False
    run.go(seconds=1.9)
    assert free and m.mode != "moving" and np.degrees(np.abs(run.joints() - at)).max() < 0.5, run.said[-3:]
    assert run.go(seconds=1.0, until=lambda: m.mode == "moving"), run.said[-3:]
    told = [t for t in run.said if "jaw is free" in t or "waiting for the jaw" in t]
    free = next(n for n, t in enumerate(told) if "jaw is free" in t)
    assert all("jaw is free" in t for t in told[free:]), told        # nobody is sent back to the gripper meanwhile


def test_b_in_those_three_seconds_ends_the_wait():
    run = begun("jaw open", seconds=2.0)
    take_out = between_the_jaws(run, 9.0)
    run.go("go 13", seconds=4.0)
    take_out()
    assert run.go(seconds=3.0, until=lambda: any("hands away: the jaw is free" in t for t in run.said))
    run.go("stop", seconds=6.0)
    assert run.c.machine.mode == "arm" and run.c.machine.pending is None, run.said[-3:]


def test_a_jaw_that_nothing_keeps_open_starts_the_motion_at_once():
    run = begun("jaw open", seconds=3.0)
    assert run.go("park", seconds=2.5, until=lambda: run.c.machine.mode == "moving"), run.said[-3:]
    assert not any("hands away" in t for t in run.said)


def test_a_shutdown_on_the_floor_says_first_that_the_legs_let_go():
    run = begun("park", seconds=16.0)
    run.c.feet = lambda: (True, True)                        # it stands on both feet
    run.go(seconds=0.2)
    n = len(run.said)
    run.c.lines.append("shutdown")
    legs = [run.port.servos[i] for i in config.LEG_IDS.values()]
    run.go(seconds=0.1, until=lambda: not all(s.get("Torque_Enable") for s in legs))
    assert all(s.get("Torque_Enable") for s in legs) and any("hold the robot by its body" in t for t in run.said[n:]), run.said[n:]
    run.go(seconds=31.0)                                     # an answer that comes this late may be meant for something else
    run.go("shutdown", seconds=0.2, until=lambda: not all(s.get("Torque_Enable") for s in legs))
    assert all(s.get("Torque_Enable") for s in legs)
    run.c.lines.append("shutdown")
    run.go(seconds=0.2, until=lambda: not run.c.powered)
    assert not any(s.get("Torque_Enable") for s in legs)


# ------------------------------------------------------------------ 6, 7, 8: a trip
def test_no_motion_starts_while_a_servo_is_known_to_have_let_go():
    run = begun("go 13", seconds=6.0)
    run.port.servos[config.ARM_IDS["shoulder_yaw"]].let_go()
    run.go(seconds=1.5)
    assert run.c.let_go == {40} and run.c.machine.mode == "arm"
    moved = []
    for _ in range(3):
        run.go("go 13", seconds=0.1, until=lambda: moved.append(run.c.machine.mode))
        run.go(seconds=1.4)
    assert "moving" not in moved, run.said[-3:]


def test_a_trip_is_not_followed_by_another_push_of_the_stick_that_is_still_over():
    run = begun("free", seconds=0.3)
    run.c.pad.axes = {"left_y": -1.0}
    run.go(seconds=1.0)
    for i in (41, 42):                                       # a hand holds the arm
        servo = run.port.servos[i]
        def held(dt, servo=servo, step=servo.step, at=servo.true_position):
            step(dt)
            servo.true_position = at
            servo.set("Present_Position", round(at))
        servo.step = held
    assert run.go(seconds=10.0, until=lambda: "stopped: holding" in run.said)
    run.go(seconds=0.2)
    n, off = len(run.said), 0.0
    for _ in range(400):
        run.go(seconds=config.LOOP_S)
        off = max(off, float(np.degrees(np.abs(run.c.arm_targets - run.joints()[10:])).max()))
    assert off < 3.0, (round(off, 1), run.said[n:])


def test_a_leg_far_off_its_goal_stops_the_reach():
    """The knee gives way by 20 degrees and stays there, answering and with its torque on: a slipped horn, or a load beyond it."""
    run = begun("go 13", seconds=4.0)
    knee = run.port.servos[config.LEG_IDS["left_knee"]]
    step, slip = knee.step, [0.0]

    def slips(dt):
        step(dt)
        slip[0] = min(slip[0] + 20 * dt, 20.0)
        knee.true_position = knee.get("Goal_Position") - slip[0] * 4096 / 360
        knee.set("Present_Position", round(knee.true_position))
    knee.step = slips
    n, t = len(run.said), run.c.machine.player.t
    run.go(seconds=8.0)
    m = run.c.machine
    off = math.degrees(abs(run.joints()[3] - (m._goal if m._goal is not None else m.hold)[3]))
    assert m.mode != "moving" and any("left_knee stands" in t for t in run.said[n:]), f"the knee is {off:.0f} deg off, and the reach went on for {m.player.t - t:.0f} s without a word"


def test_a_leg_that_is_held_off_its_goal_stops_the_arm_once_and_does_not_sink():
    """A watch's stop takes the readings for the new hold. The leg would follow its own error down, step by step."""
    run = begun("go 13", seconds=4.0)
    knee = run.port.servos[config.LEG_IDS["left_knee"]]
    step = knee.step
    knee.step = lambda dt: (step(dt), setattr(knee, "true_position", knee.get("Goal_Position") - 228), knee.set("Present_Position", round(knee.true_position)))
    target = run.c.machine.player.motion.postures[:, 3]
    run.go(seconds=6.0)
    m = run.c.machine
    assert sum("left_knee stands" in t for t in run.said) == 1 and m.mode == "arm", run.said[-3:]
    assert target.min() - 1e-6 <= m.hold[3] <= target.max() + 1e-6
    knee.step = step                                         # what held it is gone
    run.go(seconds=2.0)
    assert run.go("park", seconds=60.0, until=lambda: m.mode == "park"), run.said[-3:]


# ------------------------------------------------------------------ 9: the battery
def test_a_battery_that_turns_critical_in_a_reach_is_told_and_turns_it_back():
    run = begun("go 66", seconds=1.0)
    volts(run, 64)
    n, t = len(run.said), run.t
    assert run.go(seconds=6.0, until=lambda: any("battery critical" in s for s in run.said[n:])), "not a word, and the arm goes on outward"


def test_an_arm_on_its_way_out_on_a_critical_battery_ends_on_its_pad():
    run = begun("go 66", seconds=3.0)
    volts(run, 64)
    assert run.go(seconds=60.0, until=lambda: run.c.machine.mode == "park"), run.said[-3:]
    assert any("the arm stops here" in t for t in run.said) and run.t < 40


def test_an_arm_on_its_way_back_on_a_critical_battery_is_not_stopped():
    run = begun("go 13", seconds=27.0)
    run.go("go 13", seconds=1.0)                             # A: back to the hub
    volts(run, 64)
    assert run.go(seconds=60.0, until=lambda: run.c.machine.mode == "park"), run.said[-3:]
    assert "battery critical: the arm parks after this motion" in run.said and "stopped: holding" not in run.said


@pytest.mark.parametrize("servo", [41, 13])
@pytest.mark.parametrize("seconds", [3.0, 25.0])
def test_a_servo_that_is_too_hot_sends_the_arm_home(servo, seconds):
    """Held out where it was, the load kept the servo warm, no park was taken, and the stop would have dropped the arm. On its way out, or at its target."""
    run = begun("go 13", seconds=seconds)
    run.port.servos[servo].set("Present_Temperature", 61)
    assert run.go(seconds=60.0, until=lambda: run.c.machine.mode == "park"), run.said[-5:]
    assert f"servo {servo}: too hot" in run.said and any(t.startswith("a servo is too hot: the arm") or t == "a servo is too hot: parking" for t in run.said), run.said[-8:]
    assert not any("battery" in t or "parking cancelled" in t for t in run.said)
    run.c.lines.append("unpark")
    run.go(seconds=2.0)
    assert run.c.machine.mode == "park" and "a servo is too hot: the arm stays on its pad. Let it cool" in run.said


def laid(off):
    """The arm on its pad, these servos so many degrees off, as a hand left it."""
    run = Run()
    for name, angle in zip(config.STUDY_LEGS + config.ARM, STUDY.park):
        i = (config.LEG_IDS | config.ARM_IDS)[name]
        run.put(i, angle + math.radians(off.get(i, 0.0)))
    return run


def test_the_hand_that_lays_the_arm_is_told_the_joint_that_is_too_far_off():
    """The wrist's 7.5 degrees may be, the shoulder's 2.6 may not: named by the larger one, the person turned the wrist and was refused again."""
    run = laid({41: 2.6, 44: 7.5})
    run.go("start", seconds=0.5)
    assert run.said[-1].endswith("the shoulder pitch is 2.6 deg off"), run.said


def test_a_stop_ends_the_wrists_way_on_the_pad_and_y_takes_it_up_again():
    run, goal = laid({44: 7.5}), lambda: run.port.servos[44].get("Goal_Position")
    run.go("start", seconds=0.3)
    run.go("stop", seconds=0.1)
    stopped = goal()
    run.go(seconds=2.0)
    assert goal() == stopped
    run.go("unpark", seconds=2.5)
    assert run.c.machine.mode == "park" and "the wrist turns to its place on the pad: Y again in two seconds" in run.said
    assert run.go("unpark", seconds=40.0, until=lambda: run.c.machine.mode == "arm"), run.said[-3:]


def test_a_wrist_that_does_not_come_to_its_place_is_named():
    run = laid({44: 7.5})
    run.port.servos[44].step = lambda dt: None
    run.go("start", seconds=3.0)
    run.go("unpark", seconds=1.0)
    assert run.c.machine.mode == "park" and "the wrist flex does not come to its place on the pad: 7.5 deg off" in run.said[-1], run.said


@pytest.mark.parametrize("off, starts", [({44: 6.0, 45: -6.0}, True), ({43: 7.5}, True), ({44: 10.0}, False), ({41: 3.0}, False)])
def test_an_arm_that_a_hand_laid_on_its_pad_starts(off, starts):
    """No hand sets six joints to two degrees. The servos turn the wrist the rest of the way, and what is still too far off is named."""
    run = laid(off)
    run.go("start", seconds=3.0)
    assert (run.c.machine.mode == "park") is starts, run.said
    if starts:
        run.go("unpark", seconds=60.0, until=lambda: run.c.machine.mode == "arm")
        assert run.c.machine.mode == "arm", run.said[-5:]
    else:
        name = {44: "wrist flex", 41: "shoulder pitch"}[next(iter(off))]
        assert any(f"hand first: the {name} is {abs(next(iter(off.values()))):.1f} deg off" in t for t in run.said), run.said


@pytest.mark.parametrize("cycles, cancelled", [(2, False), (6, True)])
def test_a_reading_of_nothing_for_a_moment_is_no_dead_imu(cycles, cancelled):
    run, n = begun(), [0]

    def plain():
        n[0] += 1
        return np.r_[0.001 * math.sin(n[0]), 0.0, 0.0, 0.001 * math.sin(n[0]), 0.0, 9.81]
    run.c.imu = plain
    run.go("park", seconds=2.0)
    assert run.c.machine.mode == "moving", run.said
    run.c.imu = lambda: np.zeros(6)
    run.go(seconds=0.02 * cycles)
    run.c.imu = plain
    run.go(seconds=0.5)
    assert ("parking cancelled" in run.said) is cancelled, run.said[-5:]


def test_an_arm_at_rest_gives_five_seconds_before_it_parks_for_a_warm_servo():
    """A hand may be in there: heat comes without the "low" that a battery gives first. One reading at the limit moves nothing at all."""
    run = begun("go 13", seconds=27.0)
    assert run.c.machine.mode == "arm"
    servo, was = run.port.servos[43], run.joints()
    for k in range(10):
        servo.set("Present_Temperature", 55 if k % 2 else 54)          # the arm's sit in printed PLA, and it softens from there
        run.go(seconds=0.5)
    assert np.degrees(np.abs(run.joints() - was)).max() < 0.5 and not any("parks" in t for t in run.said)
    servo.set("Present_Temperature", 56)
    run.go(seconds=5.5)
    assert np.degrees(np.abs(run.joints() - was)).max() < 0.5 and "a servo is too hot: hands away from the arm, it parks in 5 s" in run.said
    assert run.go(seconds=60.0, until=lambda: run.c.machine.mode == "park"), run.said[-3:]


def test_a_servo_that_is_hot_because_something_holds_it_is_not_driven_on():
    """Sent home, its goal ran 17 degrees past the joint. A stage breaker found it."""
    run = begun("go 13", seconds=27.0)
    servo = run.port.servos[42]
    servo.step = lambda dt: None                         # whatever holds it
    servo.set("Present_Temperature", 61)
    furthest = 0.0
    for _ in range(600):
        run.go(seconds=0.02)
        at = np.array([ft.steps_to_rad(servo.get(name)) for name in ("Goal_Position", "Present_Position")])
        furthest = max(furthest, abs(math.degrees(at[0] - at[1])))
    assert run.c.machine.mode == "arm" and "servo 42: held back from its target" in run.said and furthest < 8.0, (furthest, run.said[-4:])


def test_zeros_that_come_again_and_again_are_told():
    """One in four readings was enough to hide them. A stage breaker found it."""
    run, n = begun(), [0]

    def imu():
        n[0] += 1
        return np.r_[0.001 * math.sin(n[0]), 0.0, 0.0, 0.001 * math.sin(n[0]), 0.0, 9.81] if n[0] % 4 == 0 else np.zeros(6)
    run.c.imu = imu
    run.go(seconds=2.0)
    assert any("IMU fault" in t for t in run.said), run.said


def test_a_hot_servo_with_another_trip_stops_the_arm_as_before():
    run = begun("go 13", seconds=4.0)
    run.port.servos[41].set("Present_Temperature", 61)
    run.port.servos[42].mute = True
    n = len(run.said)
    run.go(seconds=1.0)
    assert run.c.machine.mode == "arm" and run.c.machine.player.motion is None, run.said[n:]


def test_a_critical_battery_is_told_while_the_link_is_lost():
    run = begun("go 13", seconds=4.0)
    run.c.pad.on = False
    run.go(seconds=1.0)
    volts(run, 60)
    n = len(run.said)
    run.go(seconds=10.0)
    assert any("battery" in t for t in run.said[n:])


def test_one_low_reading_of_the_battery_does_not_send_the_arm_home():
    run = begun("go 51", seconds=25.0)
    assert run.c.machine.mode == "arm"
    volts(run, 65)
    assert run.go(seconds=1.1, until=lambda: run.c.battery.volts < 6.6)
    volts(run, 76)
    run.go(seconds=3.0)
    assert run.c.battery.level == "ok" and run.c.machine.mode == "arm", run.said[-1]


# ------------------------------------------------------------------ 10: what is told
@pytest.mark.parametrize("why", ["hot", "link", "jaw"])
def test_a_state_that_lasts_is_not_told_fifty_times_a_second(why):
    """At fifty lines a second the one line that says which servo it was is off the screen, and `status` forgets it."""
    run = begun("jaw open" if why == "jaw" else "go 13", seconds=4.0)
    n = len(run.said)
    if why == "hot":
        run.port.servos[44].set("Present_Temperature", 62)
    elif why == "link":
        run.c.pad.on = False
    else:
        between_the_jaws(run, 3.3)                           # the 20 mm cube
        run.c.lines.append("park")
    run.go(seconds=2.0)
    line, times = Counter(run.said[n:]).most_common(1)[0]
    assert times <= 4, (line, times)


@needs_upstream
def test_ctrl_c_in_a_reach_says_that_the_servos_still_hold(tmp_path, monkeypatch, capsys):
    walker, said = live_walker(tmp_path, monkeypatch, 10 ** 9, {2: "start", 5: "unpark"})
    once, n = walker.once, [0]

    def pressed():
        n[0] += 1
        if n[0] == 40:
            raise KeyboardInterrupt
        return once()
    walker.once = pressed
    walker.run()
    assert walker.controller.machine.mode == "arm"           # stopped along its path first
    assert all(s.get("Torque_Enable") for s in walker.hwi.bus.port.servos.values())
    told = (capsys.readouterr().out.split("Starting")[-1] + " ".join(said[-1:]))
    assert "hold" in told and "TURNING OFF" not in told, told


# ------------------------------------------------------------------ 11: the first torque
def test_one_lost_write_does_not_leave_the_robot_without_torque():
    run = Run()
    write, lost = run.port.write, []

    def lossy(data):
        asked = ft.parse_instruction(data)
        if asked and asked[1] == ft.SYNC_WRITE and asked[2][0] == ft.REGISTERS["Torque_Enable"][0] and not lost:
            lost.append(1)
            return len(data)
        return write(data)
    run.port.write = lossy
    run.go("start", seconds=3.0)
    assert lost and all(s.get("Torque_Enable") for s in run.port.servos.values()), Counter(run.said).most_common(3)


def test_a_program_started_again_keeps_its_grip():
    """The servos hold the cube after Ctrl-C. Start takes the jaw's reading for its goal, and a servo on its goal does not push."""
    run = begun("jaw open", seconds=2.0)
    between_the_jaws(run, 3.3)
    run.go("jaw 0.8", seconds=2.0)
    jaw = run.port.servos[JAW]
    before = jaw.get("Goal_Position")
    arm = armlib.load_arm()
    run.c = controller.Controller(HWI(bus=Bus(run.port)), {"study": STUDY}, {}, arm=arm, free=armlib.FreeControl(arm),
                                  settle=settle.Settle.predicted(arm, PREDICTED), say=run.said.append, feet_tolerance=library.feet_tolerance(DATA))
    run.c.start_checks()
    run.go("start", seconds=2.0)
    assert run.c.machine.mode == "arm"
    assert jaw.get("Goal_Position") <= before + 5, f"{(jaw.get('Goal_Position') - before) * 360 / 4096:.1f} deg looser"


@needs_upstream
def test_the_walking_script_takes_the_battery_that_a_walk_needs_from_stage_3(tmp_path, monkeypatch):
    import json

    from soduck import walk
    (tmp_path / "record" / "stage3").mkdir(parents=True)
    (tmp_path / "record" / "stage3" / "battery.json").write_text(json.dumps({"dip_v": 1.5, "walks_from_v": 7.7}))
    monkeypatch.setattr(walk, "RECORD", tmp_path / "record")
    walker, _ = live_walker(tmp_path, monkeypatch, 10, {})
    assert walker.controller.machine.walks_from_v == 7.7
    monkeypatch.setattr(walk, "RECORD", tmp_path / "none")
    (tmp_path / "again").mkdir()
    walker, _ = live_walker(tmp_path / "again", monkeypatch, 10, {})
    assert walker.controller.machine.walks_from_v == 0.0
    monkeypatch.setattr(walk, "RECORD", tmp_path / "record")
    (tmp_path / "record" / "stage3" / "battery.json").write_text("{")                  # a card that was cut off while it wrote: the limit was gone without a word
    (tmp_path / "third").mkdir()
    walker, said = live_walker(tmp_path / "third", monkeypatch, 10, {})
    assert walker.controller.machine.walks_from_v == 8.0


# ------------------------------------------------------------------ faults that the repairs of the above had
def slips(run, name, by_deg, seconds=0.5):
    """That leg servo's horn slips by so much and stays there: it answers, its torque on."""
    servo, slip = run.port.servos[config.LEG_IDS[name]], [0.0]
    step = servo.step

    def stepped(dt):
        step(dt)
        slip[0] = min(slip[0] + by_deg / seconds * dt, by_deg)
        servo.true_position = servo.get("Goal_Position") - slip[0] * 4096 / 360
        servo.set("Present_Position", round(servo.true_position))
    servo.step = stepped


def legs_hold(run):
    return all(run.port.servos[i].get("Torque_Enable") for i in config.LEG_IDS.values())


# ------------------------------------------------------------------ the shutdown that asks
def test_a_shutdown_asked_long_ago_does_not_count_after_the_arm_has_worked():
    """B held on the pad, the robot on its feet: 'hold B again'. The person goes on working instead, and parks a minute later."""
    run = begun("park", seconds=16.0)
    run.c.feet = lambda: (True, True)
    run.go("shutdown", seconds=0.5)
    assert legs_hold(run) and any("hold the robot by its body" in t for t in run.said)
    run.go("unpark", seconds=25.0, until=lambda: run.c.machine.mode == "arm")
    run.go("stored", "go 13", seconds=30.0)
    run.go("go 13", seconds=30.0)
    assert run.go("park", seconds=30.0, until=lambda: run.c.machine.mode == "park"), run.said[-3:]
    run.go(seconds=1.0)
    n = len(run.said)
    run.go("shutdown", seconds=0.2, until=lambda: not legs_hold(run))
    assert legs_hold(run), (round(run.t), run.said[n:])


def test_a_shutdown_asked_before_the_link_was_lost_for_minutes_does_not_count():
    run = begun("park", seconds=16.0)
    run.c.feet = lambda: (True, True)
    run.go("shutdown", seconds=0.5)
    run.c.pad.on = False
    run.go(seconds=90.0)
    n = len(run.said)
    run.go("shutdown", seconds=0.2, until=lambda: not legs_hold(run))
    assert legs_hold(run), run.said[n:]


# ------------------------------------------------------------------ the fall watch
@pytest.mark.parametrize("where", ["arm", "idle"])
def test_a_robot_set_down_on_one_foot_first_is_not_fallen(where):
    """Carried leaning, one sole meets the floor first, then it is set upright on both."""
    run = begun() if where == "arm" else Run()
    tilt, feet = [0.0], [(True, True)]
    live_imu(run, tilt=lambda: tilt[0])
    run.c.feet = lambda: feet[0]
    run.go(seconds=2.0)
    feet[0] = (False, False)
    for k in range(100):
        tilt[0] = 0.4 * k
        run.go(seconds=config.LOOP_S)
    run.go(seconds=0.5)
    feet[0] = (True, False)
    run.go(seconds=0.2)
    for k in range(75):
        tilt[0] = 40.0 * (1 - (k + 1) / 75)
        run.go(seconds=config.LOOP_S)
    feet[0] = (True, True)
    run.go(seconds=1.0)
    assert not run.c.fall.fallen and run.c.machine.mode == where, run.said[-2:]


# ------------------------------------------------------------------ the battery
def jogged_off_a_stopped_reach():
    run = begun("go 13", seconds=4.0)
    run.go("stop", seconds=1.5)
    run.go("free", seconds=0.2)
    run.go("move 0 0 30 100", seconds=4.0)
    run.go("stored", seconds=1.0)
    return run


def test_a_critical_battery_on_the_way_back_along_a_jog_does_not_strand_the_arm():
    run = jogged_off_a_stopped_reach()
    m = run.c.machine
    volts(run, 64)
    run.go(seconds=1.9)                                  # two of its last five seconds are low: it turns critical in the next one
    assert run.c.battery.level != "critical"
    run.c.lines.append("go 13")                          # A: back to the hub
    assert run.go(seconds=1.2, until=lambda: m.mode == "moving"), run.said[-4:]
    assert run.go(seconds=80.0, until=lambda: m.mode == "park"), Counter(run.said[-8:])


def test_a_critical_battery_after_a_lost_link_on_the_way_back_is_told_truly():
    """'the arm parks after this motion': but the motion waits for an A that this line does not ask for."""
    run = begun("go 13", seconds=27.0)
    run.go("go 13", seconds=3.0)
    run.c.pad.on = False
    run.go(seconds=1.5)
    run.c.pad.on = True
    run.go(seconds=0.5)
    run.c.pad.hold("A", 0.2)
    volts(run, 64)
    n = len(run.said)
    run.go(seconds=60.0, until=lambda: run.c.machine.mode == "park")
    assert run.c.machine.mode == "park" or any("press A" in t for t in run.said[n:]), (run.c.machine.mode, run.said[n:])


def test_a_dip_in_the_first_second_does_not_send_the_arm_home():
    """The middle one of a single reading is that reading."""
    run = Run()
    volts(run, 64)
    run.go("start", seconds=0.9)
    volts(run, 76)
    run.go(seconds=3.0)
    assert run.c.machine.mode == "arm" and "battery critical: parking" not in run.said, run.said


def test_an_arm_does_not_leave_its_pad_on_a_critical_battery():
    run = begun("park", seconds=16.0)
    volts(run, 64)
    run.go(seconds=6.0)
    assert run.c.battery.level == "critical"
    n = len(run.said)
    run.go("unpark", seconds=2.0)
    assert run.c.machine.mode == "park", run.said[n:]


# ------------------------------------------------------------------ a leg that gives way
def test_a_leg_that_slips_while_the_arm_goes_to_its_pad_does_not_leave_it_in_the_air():
    run = begun("park", seconds=1.5)
    assert run.c.machine.mode == "moving" and run.c.machine.after == "park"
    slips(run, "left_knee", 20.0)
    run.go(seconds=20.0)
    run.go("park", seconds=20.0, until=lambda: run.c.machine.mode == "park")
    assert run.c.machine.mode == "park", run.said[-5:]


def test_a_jog_does_not_go_on_with_a_leg_far_off_its_goal():
    run = begun("free", seconds=0.3)
    slips(run, "left_knee", 20.0)
    run.go(seconds=2.0)
    assert any("left_knee stands" in t for t in run.said)
    before = run.c.machine.hold.copy()
    run.c.pad.axes = {"left_y": -1.0}
    run.go(seconds=3.0)
    moved = math.degrees(np.abs(run.c.machine.hold - before).max())
    assert moved < 1.0, (round(moved, 1), run.said[-2:])


def test_a_second_leg_that_slips_is_told_too():
    run = begun("free", seconds=0.3)
    slips(run, "left_knee", 12.0)
    run.go(seconds=2.0)
    slips(run, "right_knee", 25.0)
    run.go(seconds=3.0)
    assert any("right_knee stands" in t for t in run.said), [t for t in run.said if "stands" in t]


# ------------------------------------------------------------------ the jaw
@pytest.mark.parametrize("every", [15, 18])
def test_a_gripper_that_misses_a_reading_now_and_then_does_not_push_itself_off(every):
    """Its plug flickers: every miss starts the count of BLOCKED_S anew, at the full goal."""
    run = begun("jaw open", seconds=2.0)
    between_the_jaws(run, 9.0)
    run.c.lines.append("jaw 0")
    jaw = run.port.servos[JAW]
    for k in range(400):
        jaw.mute = k % every == 0
        run.go(seconds=config.LOOP_S)
    jaw.mute = False
    assert jaw.get("Torque_Enable"), run.said[-3:]


def test_a_jaw_with_noise_and_play_keeps_the_cube():
    run = begun("jaw open", seconds=2.0)
    between_the_jaws(run, 9.0)
    jaw, noise = run.port.servos[JAW], np.random.default_rng(3)
    step = jaw.step
    jaw.step = lambda dt: (step(dt), jaw.set("Present_Position", jaw.get("Present_Position") + int(noise.integers(-1, 2))))
    run.go("jaw 0", seconds=2.0)
    goals = []
    run.go(seconds=10.0, until=lambda: goals.append(jaw.get("Goal_Position")))
    at = ft.rad_to_steps(math.radians(9.0))
    assert jaw.get("Torque_Enable") and at - 35 < min(goals) and max(goals) < at - 20, (at, min(goals), max(goals))


def test_a_blocked_jaw_is_never_pushed_with_its_full_goal_again():
    run = begun("jaw open", seconds=2.0)
    between_the_jaws(run, 9.0)
    jaw, short = run.port.servos[JAW], []
    run.go("jaw 0", seconds=1.0)
    run.go(seconds=4.0, until=lambda: short.append(jaw.get("Present_Position") - jaw.get("Goal_Position")))
    assert max(short) * 360 / 4096 < 3.0


def test_a_jaw_that_was_blocked_opens_at_its_full_pace():
    run = begun("jaw open", seconds=2.0)
    jaw = run.port.servos[JAW]
    wide = jaw.get("Goal_Position")
    between_the_jaws(run, 9.0)
    run.go("jaw 0", seconds=2.0)
    assert jaw.get("Present_Position") - jaw.get("Goal_Position") < 35          # eased
    run.go("jaw open", seconds=0.1)
    assert jaw.get("Goal_Position") == wide


def test_what_lasts_is_told_again_every_few_seconds():
    run = begun("go 13", seconds=4.0)
    run.c.pad.on = False
    n = len(run.said)
    run.go(seconds=11.0)
    assert sum(t.startswith("link lost: holding") for t in run.said[n:]) == 3


def test_a_command_typed_without_the_link_is_answered():
    run = begun("go 13", seconds=27.0)
    run.c.pad.on = False
    run.go(seconds=1.0)
    run.go("park", seconds=1.0)
    assert run.c.machine.mode == "arm" and any("nothing typed starts a motion either" in t for t in run.said)


def test_a_second_slip_of_the_leg_is_told_again():
    run = begun(seconds=0.5)
    knee = run.port.servos[config.LEG_IDS["left_knee"]]
    step = knee.step
    shook = []
    run.c.shake = lambda: shook.append(run.said[-1])         # it asks for a person's hands
    for times in (1, 2):
        slips(run, "left_knee", 20.0)
        run.go(seconds=2.0)
        assert sum("left_knee stands" in t for t in run.said) == times == sum("left_knee stands" in t for t in shook)
        knee.step = step
        run.go(seconds=1.0)


# ------------------------------------------------------------------ and one state further on
TO_PAD = "keep it until the arm is on its pad"


def told(run, n=0):
    return [t for t in run.said[n:] if "stands" in t and "deg off its goal" in t]


# ---------------------------------------------------------------- a leg that slips "on the way home"
def test_an_arm_that_leaves_its_pad_stops_when_a_leg_slips():
    run = begun("park", seconds=16.0)
    m = run.c.machine
    assert m.mode == "park"
    run.go("unpark", seconds=1.0)
    assert m.mode == "moving"
    slips(run, "left_knee", 20.0)
    run.go(seconds=30.0)
    assert not (TO_PAD in " ".join(told(run)) and m.mode == "arm" and np.allclose(m.hold[10:], STUDY.hub[10:], atol=1e-3)), \
        ("told to hold it until the arm is on its pad; the arm went off the pad, to the hub", m.mode, run.said[-4:])


def test_a_jog_does_not_go_on_for_ever_on_one_unchanged_sample():
    """A radio that is gone gives the last values on until the system notices, and a stick at its rim, a d-pad or a trigger looks no different then."""
    run = begun("free", seconds=1.0)
    run.go(seconds=1.0)
    m = run.c.machine
    run.c.pad.axes, run.c.pad.since = {"left_x": -1.0}, run.t
    at = m.hold.copy()
    run.go(seconds=2.5)
    assert np.abs(m.hold - at)[10:].max() > 0.02
    run.go(seconds=1.5)
    at = m.hold.copy()
    run.go(seconds=5.0)
    assert np.array_equal(at, m.hold) and sum("the gamepad has read the same" in t for t in run.said) == 1, run.said
    run.c.pad.axes, run.c.pad.since = {}, run.t
    run.go(seconds=0.2)
    run.c.pad.axes, run.c.pad.since = {"left_x": 1.0}, run.t
    run.go(seconds=1.0)
    assert np.abs(m.hold - at)[10:].max() > 0.01


def test_an_arm_on_its_way_is_not_cut_off_dead_when_the_program_ends():
    run = begun("go 13", seconds=6.0)
    m, n = run.c.machine, []
    assert m.mode == "moving"
    before = m.hold.copy() if m._goal is None else m._goal.copy()

    def cycle():
        run.go(seconds=config.LOOP_S)
        n.append(m._goal.copy())
    controller.to_a_stand(run.c, cycle, run.said.append)
    steps = np.abs(np.diff(np.array([before, *n])[:, 10:], axis=0)).max(axis=1)
    assert m.mode == "arm" and 3 < len(n) < 100 and steps[0] > 3 * steps[-2] and steps[-1] < 1e-3, (len(n), steps)


def test_a_leg_held_in_a_move_between_the_stances_is_told_truly():
    """On the stand, both feet free, a block or a hand in the way: nothing goes to a pad."""
    run = begun(seconds=0.2)
    m = run.c.machine
    m.sets, m.restance, m.stance = dict(SETS), dict(RESTANCE), "study"
    for move in m.restance.values():
        move.between = True                                  # as ModeMachine.__init__ has it
    m._use_set(SETS["study"])
    run.c.hubs = {k: s.hub[:10] for k, s in SETS.items()}
    run.c.feet = lambda: (False, False)
    run.go(seconds=0.5)
    leg = run.port.servos[config.LEG_IDS[config.STUDY_LEGS[0]]]
    step, at = leg.step, leg.true_position
    leg.step = lambda dt: (step(dt), setattr(leg, "true_position", at), leg.set("Present_Position", round(at)))
    run.go("stance walking", seconds=6.0)
    assert any("something holds servo 20" in t for t in run.said) and m.mode == "arm", (m.mode, run.said[-3:])


def on_the_stand():
    run = begun(seconds=0.2)
    m = run.c.machine
    m.sets, m.restance, m.stance = dict(SETS), dict(RESTANCE), "study"
    for move in m.restance.values():
        move.between = True
    m._use_set(SETS["study"])
    run.c.hubs = {k: s.hub[:10] for k, s in SETS.items()}
    run.c.feet = lambda: (False, False)
    run.go(seconds=0.5)
    return run


def caught(run, name):
    """A finger in that joint: the servo stands, whatever it is asked for. Returns how far it is asked beyond that, in degrees."""
    leg = run.port.servos[config.LEG_IDS[name]]
    step, at = leg.step, leg.true_position
    leg.step = lambda dt: (step(dt), setattr(leg, "true_position", at), leg.set("Present_Position", round(at)))
    return (lambda: abs(leg.get("Goal_Position") - at) * 360 / 4096), (lambda: setattr(leg, "step", step))


@pytest.mark.parametrize("b", [False, True])
@pytest.mark.parametrize("name, into_s", [("left_knee", 0.0), ("left_knee", 0.6), ("right_ankle", 0.6), ("left_hip_pitch", 1.0), ("left_ankle", 0.3)])
def test_a_finger_in_a_leg_joint_is_not_pressed_on(name, into_s, b):
    """Half of the joints travel too little for the ten degrees of a leg that gives way: they pushed on at full torque, after B too."""
    run = on_the_stand()
    run.go("stance walking", seconds=0.02 + into_s)
    pushes, freed = caught(run, name)
    n = len(run.said)
    run.go(seconds=0.4)
    run.go(*["stop"] * b, seconds=2.2)
    assert pushes() < 0.5 and run.c.machine.mode == "arm" and sum("something holds servo" in t for t in run.said[n:]) == 1, (pushes(), run.said[n:])
    run.go(seconds=5.0)
    assert pushes() < 0.5
    freed()
    run.go("stance walking", seconds=6.0)
    assert np.abs(run.joints()[:10] - SETS["walking"].hub[:10]).max() < math.radians(1.0) and run.c.machine.stance == "walking", run.said[n:]


@pytest.mark.parametrize("name, into_s", [("right_ankle", 0.6), ("left_ankle", 1.0), ("right_ankle", 1.0), ("left_knee", 1.2), ("left_hip_yaw", 1.6)])
@pytest.mark.parametrize("line", ["park", "stance walking", "stance study", None])
def test_a_finger_that_is_still_there_is_not_pressed_on_by_the_next_command(name, into_s, line):
    """The way back to the hub, the way to the pad, or the trim alone, for as long as nobody did anything, went on against it with ten degrees and more."""
    run = on_the_stand()
    run.go("stance walking", seconds=into_s)
    pushes, _ = caught(run, name)
    run.go(seconds=3.0)
    run.go(*[line] * (line is not None), seconds=8.0)
    assert pushes() < 3.5, (pushes(), run.said[-3:])


def test_the_other_legs_go_on_carrying_what_they_carry_as_one_is_let_go():
    run = on_the_stand()
    run.c.legs.trim = np.zeros(10)
    run.c.legs.trim[7] = math.radians(6.0)
    out = SimpleNamespace(pose=run.c.machine.hold.copy())
    out.pose[2] += math.radians(8.0)                         # the left hip's pitch, far behind
    run.c.legs_went, run.c.caught_s = True, 2.0
    assert run.c._caught(out) and run.c.legs.trim[7] == pytest.approx(math.radians(6.0)) and run.c.legs.trim[2] == 0.0


def test_the_name_of_the_stance_in_use_leads_the_legs_home_and_not_the_arm():
    run = on_the_stand()
    run.go("stored", "go 13", seconds=27.0)
    m = run.c.machine
    at, n = m.hold.copy(), len(run.said)
    assert not np.allclose(at[10:], m.hub[10:], atol=0.1)
    run.go("stance study", seconds=3.0)
    assert np.array_equal(at, m.hold) and any("already in the study stance" in t for t in run.said[n:]), run.said[n:]


def test_a_finger_in_a_leg_joint_while_the_arm_lies_on_its_pad():
    run = on_the_stand()
    run.go("park", seconds=16.0)
    m = run.c.machine
    assert m.mode == "park"
    away = m.hold.copy()
    away[3] += math.radians(8.0)                             # the knee
    m.leg_goal = away[:10]
    pushes, _ = caught(run, "left_knee")
    run.go(seconds=3.0)
    assert m.mode == "park" and pushes() < 0.5 and any("something holds servo 23" in t and "hold Y again" in t for t in run.said), (pushes(), run.said[-3:])


def test_legs_that_a_heavy_robot_pulls_at_are_not_taken_for_held_ones():
    """The move between the stances with two degrees of sag in two joints: followed within a degree."""
    run = on_the_stand()
    for name, deg in (("left_knee", 2.0), ("right_hip_roll", -2.0)):
        servo = run.port.servos[config.LEG_IDS[name]]
        servo.external_nm = lambda s, d=math.radians(deg): d * 0.661 * max(s.get("P_Coefficient"), 1)
    run.go(seconds=2.0)
    run.go("stance walking", seconds=5.0)
    assert run.c.machine.stance == "walking" and not any("something holds" in t for t in run.said), run.said[-3:]


@pytest.mark.parametrize("how", ["B", "hub"])
def test_a_person_is_not_told_to_wait_for_a_pad_that_the_arm_does_not_go_to(how):
    run = begun("go 13", seconds=27.0)
    m = run.c.machine
    if how == "hub":                                         # A: back to the hub, and there it ends
        run.go("go 13", seconds=2.0)
        slips(run, "left_knee", 20.0)
    else:                                                    # B, pressed at once by the one who sees the leg go
        run.go("go 13", seconds=27.0)
        run.go("go 13", seconds=2.5)
        slips(run, "left_knee", 20.0, seconds=0.2)
        run.go(seconds=0.45)
        run.go("stop", seconds=0.02)
    run.go(seconds=60.0)
    assert told(run)
    assert m.mode in ("park",) or TO_PAD not in " ".join(told(run)), (m.mode, told(run), run.said[-2:])


def test_a_park_from_a_reach_with_a_slipped_leg_gets_to_the_pad_it_promises():
    run = begun("go 13", seconds=27.0)
    m = run.c.machine
    run.go("park", seconds=2.0)
    assert m.mode == "moving"
    slips(run, "left_knee", 20.0)
    run.go(seconds=80.0, until=lambda: m.mode == "park")
    assert m.mode == "park" or TO_PAD not in " ".join(told(run)), (m.mode, m.parking, told(run), run.said[-4:])


# ---------------------------------------------------------------- the critical battery and a paused arm
def test_a_paused_arm_does_not_set_off_the_moment_the_battery_turns_critical():
    """A pauses it, and a hand goes in. The line says that it parks 'after this motion', not that the motion goes on now."""
    run = begun("go 13", seconds=27.0)
    m = run.c.machine
    run.go("go 13", seconds=2.0)
    run.go("pause", seconds=2.0)
    assert m.player.at_rest and m.mode == "moving"
    volts(run, 64)
    at = m._goal.copy()
    assert run.go(seconds=8.0, until=lambda: any("battery critical" in t for t in run.said))
    run.go(seconds=1.0)
    moved = np.degrees(np.abs(m._goal - at)).max()
    assert moved < 0.5, (f"{moved:.1f} deg within 1 s of the line", run.said[-1])


def test_the_a_that_the_card_asks_for_after_a_lost_link_does_not_strand_the_arm():
    """OPERATOR.md, link restored: 'press A once more to go on'. The arm has set off by itself by then, and A pauses it for good."""
    run = begun("go 13", seconds=27.0)
    m = run.c.machine
    run.go("go 13", seconds=3.0)
    run.c.pad.on = False
    run.go(seconds=1.0)
    volts(run, 64)
    run.go(seconds=5.0)
    run.c.pad.on = True
    run.go(seconds=0.5)
    run.c.pad.hold("A", 0.2)                                 # link restored
    run.go(seconds=0.8)
    run.c.pad.hold("A", 0.2)                                 # once more, to go on
    n = len(run.said)
    run.go(seconds=60.0, until=lambda: m.mode == "park")
    assert m.mode == "park", (m.mode, "paused", m.player.paused, "said since:", run.said[n:])


@pytest.mark.parametrize("what", ["park", "way back"])
def test_y_held_parks_after_a_lost_link_on_a_critical_battery_as_the_line_says(what):
    """'battery critical, and the link is lost: centre both sticks and press A, then hold Y to park.'"""
    run = begun("go 13", seconds=27.0)
    m = run.c.machine
    volts(run, 71)
    run.go("park" if what == "park" else "go 13", seconds=3.0)
    if what == "way back":
        volts(run, 64)
        assert run.go(seconds=6.0, until=lambda: any("after this motion" in t for t in run.said))
    run.c.pad.on = False
    volts(run, 64)
    run.go(seconds=5.0)
    assert any("then hold Y to park" in t for t in run.said)
    run.c.pad.on = True
    run.go(seconds=0.5)
    run.c.pad.hold("A", 0.2)
    n = len(run.said)
    run.go(seconds=1.0)
    run.c.pad.hold("Y", 1.2)
    run.go(seconds=80.0, until=lambda: m.mode == "park")
    assert m.mode == "park", (m.mode, "parking", m.parking, "paused", m.player.paused, "said since:", run.said[n:])


def test_an_arm_that_waited_for_its_jaw_does_not_leave_its_pad_on_a_critical_battery():
    run = begun("park", seconds=16.0)
    take_out = between_the_jaws(run, 4.0)
    run.go(seconds=0.5)
    run.go("unpark", seconds=1.0)
    m = run.c.machine
    assert m.pending is not None
    volts(run, 64)
    run.go(seconds=6.0)
    assert run.c.battery.level == "critical"
    take_out()
    run.go(seconds=2.0)
    assert m.mode == "park", run.said[-3:]


def machine_at(half_way=False):
    """A machine started at a hub, in stored motions."""
    sets, restance, study_hub = half_way_setup()
    m = ModeMachine(sets=sets, restance=restance)
    st = Status(present=(study_hub if half_way else HUB).copy(), jaw=0.0, stance="study" if half_way else "walking", feet_off_ground=half_way)
    step(m, st, [gp.Intent("start")], 5)
    m.arm_mode = "stored"
    return m, st


def step(m, st, intents=(), cycles=1):
    said = []
    for k in range(cycles):
        out = m.cycle(list(intents) if k == 0 else [], st)
        if out.pose is not None:
            st.present = np.asarray(out.pose, float).copy()
        if out.jaw is not None:
            st.jaw, st.jaw_open = out.jaw, out.jaw >= m.jaw_open - 0.05
        said += out.messages
    return said


def test_the_arm_parks_after_this_motion_also_on_its_way_to_walk():
    m, st = machine_at()
    step(m, st, [gp.Intent("go")], 600)
    assert m.mode == "arm" and not np.allclose(st.present, HUB)
    st.jaw_open = True
    said = step(m, st, [gp.Intent("mode", "walk")], 3)
    assert m.mode == "moving" and m.after == "walk", said
    st.battery = "critical"
    said = step(m, st, cycles=3000)
    assert "battery critical: the arm parks after this motion" not in said or m.mode == "park", (m.mode, list(dict.fromkeys(said)))


def test_legs_paused_between_the_stances_do_not_set_off_by_themselves():
    """A pauses the legs, to take a block out from between them; the battery turns critical, and in that cycle they go on."""
    m, st = machine_at(half_way=True)
    m.arm_mode = "free"
    step(m, st, [gp.Intent("stance", "walking")], 15)
    step(m, st, [gp.Intent("pause")], 200)
    assert m.mode == "moving" and m.player.at_rest
    at = st.present.copy()
    st.battery = "critical"
    said = step(m, st, cycles=50)
    assert np.degrees(np.abs(st.present - at)).max() < 0.5, (round(float(np.degrees(np.abs(st.present - at)).max()), 1), said[:3])


# ---------------------------------------------------------------- the jaw
@pytest.mark.parametrize("pull", [0.12, 0.2, 0.3])
def test_a_gentle_pull_of_the_trigger_on_a_large_object_does_not_push_the_gripper_off(pull):
    """The goal walks away from the blocked jaw; each 2.5 degrees of that start the count of BLOCKED_S anew, at the full goal."""
    run = begun("jaw open", seconds=2.0)
    between_the_jaws(run, 30.0)
    run.go(seconds=0.2)
    run.c.pad.axes = {"left_trigger": -1.0, "right_trigger": -1.0}
    run.go(seconds=0.1)
    run.c.pad.axes = {"left_trigger": -1.0, "right_trigger": 2 * pull - 1}
    jaw, short = run.port.servos[JAW], []
    run.go(seconds=12.0, until=lambda: short.append((jaw.get("Present_Position") - jaw.get("Goal_Position")) * 360 / 4096) or not jaw.get("Torque_Enable"))
    assert jaw.get("Torque_Enable"), (f"let go after {run.t:.1f} s, pushed {max(short):.0f} deg beyond", run.said[-2:])


# ---------------------------------------------------------------- a stage's command that drives the program
def driven(run, on_say=lambda text: None):
    """The stages' own loop (drive.Drive) around this run."""
    said = []

    def wait(seconds):
        run.port.step(config.LOOP_S)
        run.t += config.LOOP_S
    drive = Drive(SimpleNamespace(clock=lambda: run.t, wait=wait, say=lambda text: (said.append(text), on_say(text))))
    drive.controller, run.c.terminal, run.c.say = run.c, drive, drive.say
    return drive, said


def test_the_stage_switches_off_though_the_gamepad_slept_meanwhile():
    """stage_robot.park_low: 'on Enter everything lets go'. The gamepad must be woken first, which takes a person 15 s."""
    run = begun("park", seconds=16.0)
    run.c.feet = lambda: (True, True)                        # the blocks pushed under the feet
    run.c.pad.on = False
    run.go(seconds=0.5)
    drive, said = driven(run)
    woke = run.t + 15.0
    cycle = drive.cycle

    def awake():
        run.c.pad.on = run.t >= woke
        run.c.pad.buttons["A"] = woke + 0.5 <= run.t < woke + 0.7
        return cycle()
    drive.cycle = awake
    drive.machine.off_asked_s = 180.0                         # as park_low has it
    try:
        drive.type("shutdown", lambda: drive.halted, "the shutdown", 10.0)
    except Stop as stop:
        pytest.fail(f"{stop.what}. What to do: {stop.do}; {said[-3:]}")
    assert drive.halted


def test_a_battery_too_low_for_the_walk_is_what_the_stage_stops_for():
    run = begun(seconds=0.2)
    m = run.c.machine
    m.mode, m.paused, m.held, m.walks_from_v = "walk", True, True, 7.7
    volts(run, 74)
    run.go(seconds=2.0)
    drive, _ = driven(run)
    with pytest.raises(Stop) as stop:
        policy_runs(drive, True)
    assert "battery" in stop.value.do.lower(), (stop.value.what, stop.value.do)


# ------------------------------------------------------------------ found by random_faults.py
@pytest.mark.parametrize("by", ["a hand", "a silent servo"])
def test_a_jogs_way_back_that_is_stopped_goes_on(by):
    """It was lost from there: no park went, with a battery that turns critical neither."""
    run = begun("move -7 -12 -19 150", seconds=5.0)
    m = run.c.machine
    for _ in range(2):                                   # stopped twice, one after the other
        run.go("park", seconds=1.0)
        assert m.mode == "moving", run.said[-3:]
        if by == "a hand":
            run.go("stop", seconds=1.5)
        else:
            servo = run.port.servos[config.LEG_IDS["right_hip_yaw"]]
            servo.mute = True
            run.go(seconds=1.0)
            servo.mute = False
            run.go(seconds=1.0)
        assert m.mode == "arm" and not np.allclose(m.hold, STUDY.hub, atol=1e-3)
    volts(run, 64)
    assert run.go(seconds=60.0, until=lambda: m.mode == "park"), run.said[-4:]


def test_a_park_that_the_legs_do_not_allow_says_what_to_do():
    run = begun(seconds=0.5)
    slips(run, "left_hip_roll", 25.0)
    run.go(seconds=2.0)
    n = len(run.said)
    run.go("park", seconds=2.0)
    assert run.c.machine.mode == "arm" and any("press the stop: the arm drops" in t for t in run.said[n:]), run.said[n:]


@pytest.mark.parametrize("name", ["GRIPPER", "a leg", "the wrist"])
def test_with_a_servo_that_has_let_go_nothing_is_begun_and_the_hand_is_asked_for(name):
    """A park waited for the jaw of a gripper without torque, was cancelled by the next look at the torques, and said neither why nor what to do.
    A jog went on with the arm on six servos."""
    run = begun(seconds=0.5)
    m = run.c.machine
    run.port.servos[{"GRIPPER": JAW, "a leg": config.LEG_IDS["left_knee"], "the wrist": config.ARM_IDS["wrist_flex"]}[name]].let_go()
    if name != "a leg":
        run.go(seconds=1.5)
    else:
        run.go(seconds=11.0)                             # the legs are asked in turn
    assert run.c.let_go
    hold = m.hold.copy()
    for line in ("park", "go 13", "move 10 0 20 100"):
        n = len(run.said)
        run.go(line, seconds=5.5)
        assert any("hold the body (tied to its stand: the arm), press the stop: the arm drops" in t for t in run.said[n:]), (line, run.said[n:])
        assert m.mode == "arm" and np.degrees(np.abs(m.hold - hold)).max() < 0.1, line


@pytest.mark.parametrize("mode, kinds", [("park", ("go", "mode", "stance", "start", "none")), ("arm", ("start", "unpark", "shutdown", "legs")),
                                         ("moving", ("stance", "mode", "start")), ("idle", ("go", "park", "mode"))])
def test_a_press_that_does_nothing_gets_a_word(mode, kinds):
    for kind in kinds:
        m, st = machine_at()
        if mode == "park":
            step(m, st, [gp.Intent("park")], 1500)
        elif mode == "moving":
            step(m, st, [gp.Intent("go")], 5)
        elif mode == "idle":
            m, st = ModeMachine(sets=half_way_setup()[0]), Status(present=HUB.copy(), jaw=0.0)
        assert m.mode == mode
        assert step(m, st, [gp.Intent(kind, "walk" if kind == "mode" else "walking" if kind == "stance" else None)], 2), (mode, kind)


def test_a_flat_battery_whose_park_waits_for_the_jaw_goes_on_saying_so():
    m, st = machine_at()
    reach = m.library["hub_to_1"]
    reach.jaw = reach.start_jaw = reach.end_jaw = (0.0, 0.0)
    step(m, st, [gp.Intent("go")], 60)
    step(m, st, [gp.Intent("stop")], 100)
    st.battery, st.jaw = "critical", 0.6
    for _ in range(3):
        said = []
        for _ in range(500):                             # the jaw held open: it reads no goal
            out = m.cycle([], st)
            said += out.messages
        assert m.mode == "arm" and any("waiting for the jaw" in t for t in said[-3:]), said[-3:]


def test_a_trip_does_not_take_a_leg_that_gives_way_for_where_the_robot_is_to_stand():
    """The ankle stands 20 degrees off under its load, then the wrist lets go: held at the reading, the ankle would go as far again."""
    run = begun("free", seconds=1.0)
    slips(run, "left_ankle", 20.0)
    run.go(seconds=1.5)
    before = run.joints()[4]
    run.port.servos[config.ARM_IDS["wrist_flex"]].let_go()
    run.go(seconds=3.0)
    assert run.c.let_go and abs(math.degrees(run.joints()[4] - before)) < 3.0, (math.degrees(run.joints()[4] - before), run.said[-3:])


# ------------------------------------------------------------------ and what a fourth reader found in the repairs of these
def test_a_jog_that_passes_the_hub_keeps_a_way_back():
    """Jogged out, on the way back stopped short of the hub, then jogged through the hub and out on its other side: the trail began at that stop."""
    run = begun("move 30 0 0 80", seconds=4.0)
    m = run.c.machine
    run.go("stored", "go 13", seconds=0.3)
    assert run.go(seconds=9.0, until=lambda: np.degrees(np.abs(m._goal - m.hub)).max() < 7.0) and m.mode == "moving"
    run.go("stop", seconds=1.5)
    away, near = lambda: np.degrees(np.abs(m.hold - m.hub)).max(), []
    assert m.mode == "arm" and away() > 2.5
    run.c.lines.append("move -30 0 0 160")
    run.go(seconds=5.0, until=lambda: near.append(away()))
    assert min(near) < 2.0 and away() > 5.0, (min(near), away())
    volts(run, 64)
    assert run.go(seconds=80.0, until=lambda: m.mode == "park"), run.said[-3:]


@pytest.mark.parametrize("where, press, word", [
    ("idle, fallen", "start", "fallen"), ("fallen", "start", "fallen"), ("fallen", "park", "fallen"), ("walk, asked for Arm", "mode", "stands still first"),
    ("walk, parking", "park", "stands still first"), ("arm", "mode", "in Arm already"), ("flat battery", "go", "battery critical")])
def test_the_word_that_a_press_gets_is_true(where, press, word):
    m, st = machine_at()
    if where == "idle, fallen":
        m, st = ModeMachine(sets=half_way_setup()[0]), Status(present=HUB.copy(), jaw=0.0, fallen=True)
    elif where == "fallen":
        st.fallen = True
        step(m, st, [], 3)
    elif where.startswith("walk"):
        st.jaw_open, st.jaw = True, m.jaw_open
        step(m, st, [gp.Intent("mode", "walk")], 5)
        assert m.mode == "walk"
        m.paused = m.held = False
        st.reading, st.standing_still = "Arm" in where, "Arm" in where
    elif where == "flat battery":
        step(m, st, [gp.Intent("go")], 60)
        step(m, st, [gp.Intent("stop")], 100)
        m.arm_mode, st.battery = "stored", "critical"
        st.present = st.present + np.r_[np.zeros(2), np.radians(8), np.zeros(13)]
        stands = st.present.copy()
        for _ in range(700):
            m.cycle([], st)
            st.present = stands.copy()
        assert m.mode == "arm" and m._park_refused
    for _ in range(3):                                   # the first time and each time after
        stands = st.present.copy()
        said = [t for k in range(4) for t in m.cycle([gp.Intent(press, "arm" if press == "mode" else None)] if k == 0 else [], st).messages]
        st.present = stands
        assert said and (word in said[0] or said[0] == "parking"), said


def test_with_a_servo_that_has_let_go_the_legs_on_the_pad_stay_too():
    m, st = machine_at()
    step(m, st, [gp.Intent("park")], 1500)
    assert m.mode == "park"
    st.present, st.feet_off_ground, st.let_go = st.present + np.r_[np.full(10, np.radians(4)), np.zeros(6)], True, (12,)
    m.hold = st.present.copy()
    assert any("no torque in servo 12" in t for t in step(m, st, [gp.Intent("legs")], 1)) and m.leg_goal is None


def held_back(joint="wrist_flex", line="go 13", seconds=4.0):
    """On the way a hand holds one joint until the arm stops, and lets it go: the arm is held where it read, on no path."""
    run = begun(line, seconds=seconds)
    m, servo = run.c.machine, run.port.servos[config.ARM_IDS[joint]]
    assert m.mode == "moving"
    step, at = servo.step, servo.true_position

    def held(dt):
        step(dt)
        servo.true_position = at
        servo.set("Present_Position", round(at) % 4096)
    servo.step = held
    assert run.go(seconds=6.0, until=lambda: m.mode == "arm"), run.said[-3:]
    run.go(seconds=1.0)
    servo.step = step
    run.go(seconds=1.0)
    return run


@pytest.mark.parametrize("joint", ["wrist_flex", "forearm_pitch"])      # 9 and 15 degrees behind as they stop
def test_an_arm_that_was_held_back_goes_home_when_it_is_asked(joint):
    run = held_back(joint)
    m = run.c.machine
    assert not callable(m._way_to_hub(Status(present=m.hold, stance=m.stance)))
    run.go("park", seconds=0.2)
    assert run.go(seconds=60.0, until=lambda: m.mode == "park"), run.said[-4:]


def test_a_flat_battery_alone_does_not_push_an_arm_that_was_held_back():
    run = held_back()
    m = run.c.machine
    hold = m.hold.copy()
    volts(run, 64)
    run.go(seconds=20.0)
    assert m.mode == "arm" and np.array_equal(m.hold, hold) and any("something held the arm back" in t for t in run.said), run.said[-3:]
    run.go("park", seconds=0.2)                          # a person's is another matter
    assert run.go(seconds=60.0, until=lambda: m.mode == "park"), run.said[-4:]


def test_a_jog_from_where_the_arm_was_held_back_keeps_the_way():
    run = held_back()
    m = run.c.machine
    run.go("move 5 5 15 60", seconds=3.0)
    assert np.degrees(np.abs(m.hold - m._held_from[-1][0])).max() > 3.0
    run.go("park", seconds=0.2)
    assert run.go(seconds=60.0, until=lambda: m.mode == "park"), run.said[-4:]


def test_the_way_onto_the_path_is_the_guards():
    """What the guard refuses on the few degrees, a jaw through the trunk for one, is not gone."""
    free = armlib.FreeControl(armlib.load_arm())
    hub = STUDY.hub
    there = hub + np.r_[np.zeros(11), np.radians(6.0), np.zeros(4)]
    assert free.line(there, hub, 0.0) is not None and free.line(hub + np.r_[np.zeros(11), np.radians(20.0), np.zeros(4)], hub, 0.0) is None
    assert free.line(there + np.r_[np.radians(4), np.zeros(15)], hub, 0.0) is None                      # the legs do not go along
    low = hub.copy()
    low[11] = free.arm.high[1] + 0.05                                                                    # beyond the joint's end
    assert free.line(low, low - np.r_[np.zeros(11), np.radians(6.0), np.zeros(4)], 0.0) is None


@pytest.mark.parametrize("press", ["pause", "go"])
def test_a_paused_motion_does_not_go_on_beside_a_servo_that_has_let_go(press):
    m, st = machine_at()
    step(m, st, [gp.Intent("go")], 20)
    step(m, st, [gp.Intent("go")], 100)
    assert m.mode == "moving" and m.player.at_rest
    st.let_go, at = (45,), st.present.copy()
    assert any("no torque in servo 45" in t for t in step(m, st, [gp.Intent(press)], 50))
    assert np.allclose(st.present, at) and m.player.paused


def test_a_servo_without_torque_is_told_as_that_and_not_as_an_arm_that_something_touches():
    """Found by random_stages.py: far behind its target is seen before the next look at the torques, once a second."""
    run = begun("go 13", seconds=1.5)
    assert run.c.machine.mode == "moving"
    servo, step = run.port.servos[41], run.port.servos[41].step
    servo.let_go()

    def falls(dt):
        step(dt)
        servo.true_position -= 400 * dt
        servo.set("Present_Position", round(servo.true_position))
    servo.step, run.c.next_let_go = falls, run.t + 60
    n = len(run.said)
    run.go(seconds=1.5)
    told = [t for t in run.said[n:] if t.startswith("servo 41")]
    assert told and all("torque off by itself" in t for t in told) and run.c.machine.mode == "arm"


# ------------------------------------------------------------------ found by the reviewer of 2026-12-26
def test_a_flat_battery_does_not_finish_the_way_back_that_b_has_stopped():
    """A hand holds the arm, the park goes back towards it, and B: from then on nothing pushes against the hand but at a person's word."""
    run = begun("go 13", seconds=4.0)
    m, servo = run.c.machine, run.port.servos[config.ARM_IDS["forearm_pitch"]]
    step, at = servo.step, servo.true_position

    def held(dt):
        step(dt)
        servo.true_position = at
        servo.set("Present_Position", round(at) % 4096)
    servo.step = held
    assert run.go(seconds=9.0, until=lambda: m.mode == "arm")
    run.go(seconds=1.0)
    volts(run, 64)
    run.go(seconds=5.0)
    run.go("park", seconds=0.5)
    assert m.mode == "moving" and m.player.motion.name == "back onto the path"
    run.go("stop", seconds=1.0)
    assert m.mode == "arm" and not run.go(seconds=30.0, until=lambda: m.mode == "moving")
    servo.step = step
    run.go(seconds=1.0)
    assert run.go("park", seconds=60.0, until=lambda: m.mode == "park"), run.said[-5:]


def test_after_a_jog_out_of_a_dead_end_the_hub_gives_the_whole_margin_back():
    run = held_back()
    m, free = run.c.machine, run.c.machine.free
    run.go("free", seconds=0.2)
    m._held_from = []
    arm_edges = free.arm.support_d.copy()
    free.kept, free.keeps = (0.006, 0.006), (0.006, 0.006)       # as at a dead end with little support
    free.arm.support_d = arm_edges + 0.02
    free.jogger.q = m.hub[10:].copy()
    free.leave_trail(lambda posture: np.allclose(posture[10:], m.hub[10:]))
    fresh = armlib.FreeControl(armlib.load_arm())
    fresh.take_over(np.r_[free.legs, m.hub[10:]], free.jaw)
    assert free.kept is None and free.keeps == free.margins and np.allclose(free.arm.support_d, fresh.arm.support_d)


def test_free_control_stays_shut_on_a_leaning_trunk_where_a_park_still_goes():
    run = held_back()
    m = run.c.machine
    assert m._stuck() and not m._lost()
    m.free.leans, m.free_ready = (lambda pose: True), False
    assert m._leans()
    m._held_from = []                                          # and where none does, the jog is the way out
    assert m._lost() and not m._leans()


def test_the_legs_on_the_pad_do_not_go_on_beside_a_servo_that_has_let_go():
    m, st = machine_at()
    m.mode, m.leg_goal = "park", m.hold[:10] + 0.2
    st.feet_off_ground = True
    step(m, st, [], 3)
    st.let_go, at = (23,), m.hold.copy()
    assert any("no torque in servo 23" in t for t in step(m, st, [], 5))
    assert np.allclose(m.hold, at) and m.leg_goal is None


def test_a_press_in_a_paused_motion_is_told_how_it_goes_on():
    m, st = machine_at()
    step(m, st, [gp.Intent("go")], 20)
    step(m, st, [gp.Intent("go")], 100)
    assert m.player.paused
    assert "the arm has paused on its way: A goes on, B ends it" in step(m, st, [gp.Intent("mode", "walk")], 5)


@pytest.mark.parametrize("lifted", [True, False])
def test_half_way_between_the_stances_the_way_back_onto_the_move_is_found_too(lifted):
    """Something held an arm joint in the change of the stance. Park had a way from there, and `stance` said there was none. With the feet on the floor the legs do not move for it."""
    sets, restance, _ = library.load()
    m = ModeMachine(sets=sets, restance=restance, free=armlib.FreeControl(armlib.load_arm()))
    m.mode, m.arm_mode, m.stance = "arm", "stored", "study"
    st = Status(present=m.hub.copy(), jaw=0.0, jaw_open=False, stance="study", feet_off_ground=True)
    m.hold = m.hub.copy()
    step(m, st, [gp.Intent("stance", "walking")], round(m.restance["study", "walking"].duration / 2 / config.LOOP_S))
    assert m.mode == "moving" and m.half_way is False
    st.present = st.present + np.r_[0, 0, math.radians(2.0), np.zeros(9), math.radians(8.0), np.zeros(3)]
    step(m, st, [gp.Intent("stop", why="watch")], 1)
    step(m, st, [], 20)
    assert m.mode == "arm" and m.half_way and not callable(m._way_to_hub(st))
    st.feet_off_ground, legs = lifted, m.hold[:10].copy()
    line = m._line_back(st)
    assert (line is not None) == lifted                           # a leg too far off for the path to go on: on the floor nothing is begun
    if not lifted:
        hold = m.hold.copy()
        assert any("set the robot on its stand first" in t for t in step(m, st, [gp.Intent("stance", "walking")], 50)) and np.array_equal(m.hold, hold)
    else:
        assert not np.allclose(line.postures[-1][:10], legs)
        said = step(m, st, [gp.Intent("stance", "walking")], 3000)
        assert m.mode == "arm" and m.stance == "walking", said


# ------------------------------------------------------------------ found by the second reader of 2026-12-26, in the repairs above
@pytest.mark.parametrize("between", ["b", "stored", "silent"])
def test_a_jog_after_a_jog_or_after_b_in_the_line_keeps_the_way_home(between):
    run = held_back("forearm_pitch", "go 20", 1.5)
    m, there = run.c.machine, run.c.machine.hold.copy()
    if between == "b":                                           # B while it goes back onto the path
        run.go("park", seconds=0.4)
        run.go("stop", seconds=1.5)
    run.go("free", seconds=0.2)
    run.go("move 5 5 15 30", seconds=1.5)
    if between == "stored":                                      # RB twice
        run.go("stored", seconds=0.5)
        run.go("free", seconds=0.5)
    elif between == "silent":
        run.port.servos[44].mute = True
        run.go(seconds=0.4)
        run.port.servos[44].mute = False
        run.go(seconds=0.5)
    if between != "b":
        run.go("move 5 5 15 30", seconds=1.5)
    assert np.degrees(np.abs(m.hold - there)).max() > 3.0
    run.go("park", seconds=0.3)
    assert run.go(seconds=60.0, until=lambda: m.mode == "park"), run.said[-5:]


def knee_and_wrist_held(deg=4.5):
    """(run, set down or lift). On the stand something holds the left knee this far off its goal, and the wrist until the watch stops the arm; then both are let go."""
    run = begun("go 13", seconds=7.0)
    feet = [(False, False)]
    run.c.feet = lambda: feet[0]
    m, k = run.c.machine, config.STUDY_LEGS.index("left_knee")

    def hold(i):
        servo = run.port.servos[i]
        step, at = servo.step, servo.true_position

        def held(dt):
            step(dt)
            servo.true_position = at
            servo.set("Present_Position", round(at) % 4096)
        servo.step = held
        return lambda: setattr(servo, "step", step)
    knee = hold(config.LEG_IDS["left_knee"])
    assert run.go(seconds=20, until=lambda: abs(run.joints()[k] - m._sent[k]) > math.radians(deg))
    wrist = hold(config.ARM_IDS["wrist_flex"])
    assert run.go(seconds=8, until=lambda: m.mode == "arm")
    run.go(seconds=1)
    knee()
    wrist()
    run.go(seconds=1)
    return run, lambda down: feet.__setitem__(0, (down, down))


def test_on_the_stand_a_leg_that_was_held_back_too_does_not_shut_the_arm_out():
    """The knee stood 4.5 degrees off its goal as the arm's watch tripped. Neither Y, nor A, nor the stick led out."""
    run, _ = knee_and_wrist_held()
    run.go("park", seconds=0.3)
    assert run.go(seconds=60.0, until=lambda: run.c.machine.mode == "park"), run.said[-5:]


@pytest.mark.parametrize("deg, goes", [(1.2, True), (2.6, False)])       # near enough for the path to go on from there, or not
def test_a_line_begun_on_the_stand_does_not_move_the_legs_once_they_carry_the_robot(deg, goes):
    sets, restance, _ = library.load()
    m = ModeMachine(sets=sets, restance=restance, free=armlib.FreeControl(armlib.load_arm()))
    m.mode, m.arm_mode, m.stance = "arm", "stored", "study"
    st = Status(present=m.hub.copy(), jaw=0.0, jaw_open=False, stance="study", feet_off_ground=True)
    m.hold = m.hub.copy()
    step(m, st, [gp.Intent("stance", "walking")], round(m.restance["study", "walking"].duration / 2 / config.LOOP_S))
    st.present = st.present + np.r_[0, 0, math.radians(deg), np.zeros(9), math.radians(8.0), np.zeros(3)]
    step(m, st, [gp.Intent("stop", why="watch")], 1)
    step(m, st, [], 20)
    step(m, st, [gp.Intent("park")], 8)
    assert m.mode == "moving"
    step(m, st, [gp.Intent("stop")], 60)
    assert m.mode == "arm" and np.ptp(m._free_backs[-1].postures[:, :10], axis=0).max() > 0
    st.feet_off_ground, st.on_feet, legs, arm = False, True, m.hold[:10].copy(), m.hold[10:].copy()
    said = step(m, st, [gp.Intent("park")], 200)
    assert np.allclose(m.hold[:10], legs) and (np.abs(m.hold[10:] - arm).max() > math.radians(1)) == goes
    assert goes or any("set the robot on its stand" in t for t in said)


def test_an_arm_that_never_came_where_the_motion_ended_is_not_pushed_on():
    """The way back onto the path is over in a second, before the watch sees that the arm did not follow. The hold then stood 20 degrees ahead."""
    run = begun("go 13", seconds=1.5)
    m, servo = run.c.machine, run.port.servos[config.ARM_IDS["forearm_pitch"]]
    step, before = servo.step, servo.true_position
    run.go(seconds=0.6)
    at, sign = servo.true_position, np.sign(servo.true_position - before)

    def edge(dt):
        step(dt)
        if (servo.true_position - at) * sign > 0:
            servo.true_position = at
            servo.set("Present_Position", round(at) % 4096)
    servo.step = edge
    assert run.go(seconds=8.0, until=lambda: m.mode == "arm")
    run.go(seconds=1.0)
    for _ in range(2):
        run.go("park", seconds=0.2)
        run.go(seconds=12.0)
        assert m.mode == "arm" and abs(ft.steps_to_rad(servo.get("Goal_Position")) - ft.steps_to_rad(servo.true_position)) < math.radians(4), run.said[-4:]


def test_a_flat_battery_offers_no_a():
    run = held_back()
    volts(run, 64)
    run.go(seconds=6.0)
    told = [t for t in run.said if "held the arm back, off its path" in t]
    assert told and "hold Y to park" in told[-1] and "press A" not in told[-1]


@pytest.mark.parametrize("press", ["jaw", "arm_mode"])
def test_x_and_rb_get_a_word_while_the_arm_moves_and_while_it_has_paused(press):
    m, st = machine_at()
    step(m, st, [gp.Intent("go")], 5)
    assert m.mode == "moving" and not m.player.paused
    value = {"jaw": "toggle", "arm_mode": "free"}[press]
    assert "the arm still moves: press B, or wait, then again" in step(m, st, [gp.Intent(press, value)], 1)
    step(m, st, [gp.Intent("go")], 100)
    assert m.player.paused and "the arm has paused on its way: A goes on, B ends it" in step(m, st, [gp.Intent(press, value)], 1)


def test_one_a_brings_an_arm_home_over_the_jog_the_line_and_the_path():
    run = held_back("forearm_pitch", "go 20", 1.5)
    m = run.c.machine
    run.go("free", seconds=0.2)
    run.go("move 5 5 15 30", seconds=1.5)
    run.go("stored", seconds=0.3)
    run.c.pad.hold("A", 0.2)
    run.go(seconds=30, until=lambda: m.mode == "arm" and np.abs(m.hold - m.hub).max() < 1e-6)
    assert np.abs(m.hold - m.hub).max() < 1e-6, run.said[-4:]


@pytest.mark.parametrize("bit", [5, None])
def test_a_leg_whose_servo_has_let_go_is_told_as_that_and_not_as_a_loose_horn(bit):
    run = begun("go 13", seconds=4.0)
    servo = run.port.servos[config.LEG_IDS["left_knee"]]
    step, at = servo.step, servo.true_position
    run.c.next_let_go, n = run.t + 60, len(run.said)
    if bit is None:
        servo.set("Torque_Enable", 0)
    else:
        servo.let_go(bit)

    def gives_way(dt):
        step(dt)
        if abs(servo.true_position - at) < 30 * 4096 / 360:
            servo.true_position += 60 * 4096 / 360 * dt
        servo.set("Present_Position", round(servo.true_position) % 4096)
    servo.step = gives_way
    run.go(seconds=3.0)
    told = [t for t in run.said[n:] if "servo 23" in t or "off its goal" in t]
    assert told and "servo 23: torque off by itself" in told[0] and "Take hold of the robot by its body" in told[0] and not any("horn" in t for t in told), told


def test_beside_the_hub_the_margin_widens_as_far_as_the_arm_has_it_and_only_at_rest():
    """Within the two degrees that count as the study hub some places have less support than the whole margin. With all of it no step passed there."""
    hub, rng = STUDY.hub, np.random.default_rng(0)
    probe, tried = armlib.FreeControl(armlib.load_arm()), 0
    probe.take_over(hub, 0.0)
    own = probe.arm.margin_min
    for _ in range(3000):
        q = hub[10:] + rng.choice((-1, 1), 6) * math.radians(1.95)  # the far corners: with the arm of 2026-12-27 only they have less
        probe.arm.set_stance(hub[:10])
        front, inside = probe._edges(q, 0.0)
        if inside[~front].min() > probe.margins[1] - 0.0005:
            continue
        tried += 1
        free = armlib.FreeControl(armlib.load_arm())
        free.take_over(np.r_[hub[:10], q], 0.0, stuck=True)
        free.kept = free.keeps = (own, own)
        free.leave_trail(lambda posture: True)
        assert own <= free.keeps[1] < free.margins[1] and free.kept == free.keeps
        moved = 0
        for way in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)):
            for _ in range(25):
                there = free.step({"move": way, "turn": (0, 0, 0)}, 0.0)[0]
            moved += np.abs(there - np.r_[hub[:10], q]).max() > math.radians(0.5)
        assert moved
        if tried == 4:
            break
    assert tried == 4
    free = armlib.FreeControl(armlib.load_arm())
    free.take_over(hub, 0.0)
    free.kept = free.keeps = (own, own)
    free.step({"move": (0, 0, 1), "turn": (0, 0, 0)}, 0.0)
    assert free.moving
    free.leave_trail(lambda posture: True)
    assert free.keeps == (own, own)                              # in the middle of a move the edges stay where they are


# ------------------------------------------------------------------ found by the third reader of 2026-12-26, in the repairs of the second one's
@pytest.mark.parametrize("how", ["runs", "paused", "waits for the jaw"])
def test_legs_that_a_way_back_takes_along_stop_as_a_foot_touches(how):
    """Set down in the middle of it, or before it began, the robot stood on legs that went on by up to eight degrees."""
    run, down = knee_and_wrist_held()
    m = run.c.machine
    out = between_the_jaws(run, 12) if how == "waits for the jaw" else None
    run.go(seconds=0.5)
    run.go("go 13", seconds=0.3)
    if how == "paused":
        run.go("pause", seconds=1.0)
        assert m.mode == "moving" and m.player.paused
    down(True)
    run.go(seconds=0.1)
    legs = m._sent[:10].copy()
    if how == "paused":
        run.go("go 13", seconds=0.1)
    if out is not None:
        out()
    run.go(seconds=3.0)
    assert m.mode == "arm" and np.degrees(np.abs(m._sent[:10] - legs)).max() < 0.2, run.said[-5:]
    assert any("a foot touches while the legs move" in t or "set the robot on its stand" in t for t in run.said)
    down(False)
    run.go(seconds=0.5)
    run.go("park", seconds=0.3)
    assert run.go(seconds=60.0, until=lambda: m.mode == "park"), run.said[-5:]


@pytest.mark.parametrize("deg", [1.0, 3.0])
def test_on_the_floor_a_way_that_only_the_stand_can_end_is_not_begun(deg):
    """It had gone the arm's part of the way, and then no press led on, on the stand neither."""
    run, down = knee_and_wrist_held(deg)
    m = run.c.machine
    down(True)
    run.go(seconds=0.5)
    hold = m.hold.copy()
    run.go("park", seconds=3.0)
    assert np.array_equal(m.hold, hold) and "set the robot on its stand, both feet hanging free, then hold Y" in run.said[-1]
    assert not m._lost()
    down(False)
    run.go(seconds=0.5)
    run.go("park", seconds=0.3)
    assert run.go(seconds=60.0, until=lambda: m.mode == "park"), run.said[-5:]


@pytest.mark.parametrize("press", [("jaw", "toggle"), ("jaw_to", 0.5), ("arm_mode", "free"), ("select", 1)])
def test_what_acts_at_rest_gets_a_word_where_it_does_not(press):
    sets, restance, _ = library.load()
    m = ModeMachine(sets=sets, restance=restance, free=armlib.FreeControl(armlib.load_arm()))
    m.mode, m.arm_mode, m.stance, m.hold = "arm", "stored", "study", m.hub.copy()
    st = Status(present=m.hub.copy(), jaw=0.5, jaw_open=False, stance="study")       # something is in the gripper
    m.cycle([gp.Intent("go")], st)
    assert m.pending is not None
    assert "it waits for the jaw still: B first, then empty the gripper" in m.cycle([gp.Intent(*press)], st).messages
    m, st = machine_at()
    step(m, st, [gp.Intent("park")], 3000)
    assert m.mode == "park" and any("that does nothing in Park" in t for t in step(m, st, [gp.Intent(*press)], 1))


def test_a_flat_battery_sends_no_arm_off_that_has_a_joint_without_torque():
    """Nobody asks here: the battery does. It would move for up to a second, until the next look at the torques."""
    m, st = machine_at()
    step(m, st, [gp.Intent("go")], 3000)
    assert m.mode == "arm" and not np.allclose(m.hold, m.hub)
    st.let_go, st.battery, at = (45,), "critical", st.present.copy()
    for _ in range(100):
        step(m, st, [], 1)
        assert m.mode == "arm" and np.allclose(st.present, at)


HELD_OVER = {"a stick": ("axes", {"left_y": -1.0}), "the d-pad": ("hat", (0, 1)), "a trigger": ("axes", {"right_trigger": 1.0})}


def moved(run, seconds):
    """How far the arm and the jaw go from now on (deg)."""
    was = np.r_[run.joints()[10:], ft.steps_to_rad(run.port.servos[JAW].true_position)]
    run.go(seconds=seconds)
    return math.degrees(np.abs(np.r_[run.joints()[10:], ft.steps_to_rad(run.port.servos[JAW].true_position)] - was).max())


@pytest.mark.parametrize("what", HELD_OVER)
def test_a_stop_ends_what_the_other_hand_still_holds_over(what):
    run = begun("jaw open", "free", seconds=2.0)
    run.go(seconds=0.5)
    setattr(run.c.pad, *HELD_OVER[what])
    run.go(seconds=0.6)
    run.c.pad.hold("B", 0.2)
    run.go(seconds=0.8)                                      # the jog brakes
    assert moved(run, 1.5) < 0.3
    run.c.pad.axes, run.c.pad.hat = {}, (0, 0)
    run.go(seconds=0.2)
    setattr(run.c.pad, *HELD_OVER[what])
    assert moved(run, 0.8) > 1.0                             # let go once, it goes on


@pytest.mark.parametrize("what", HELD_OVER)
def test_free_control_and_a_gamepad_that_comes_on_late_begin_with_everything_let_go(what):
    run = begun("jaw open", seconds=2.0)
    setattr(run.c.pad, *HELD_OVER[what])
    if what != "a trigger":                                  # which moves the jaw with the stored motions too
        run.c.pad.hold("RB", 0.2)
        assert moved(run, 1.0) < 0.3
    late = begun("jaw open", "free", seconds=2.0)
    late.c.pad_seen, late.c.pad = False, Pad(late)
    setattr(late.c.pad, *HELD_OVER[what])
    assert moved(late, 1.0) < 0.3


def test_b_ends_a_motion_that_waits_for_the_link_too():
    run = begun("park", seconds=1.5)
    assert run.c.machine.mode == "moving"
    run.c.pad.on = False
    run.go(seconds=1.5)
    run.c.pad.on = True
    run.go(seconds=0.2)
    run.c.pad.hold("B", 0.2)
    run.go(seconds=1.0)
    run.c.pad.hold("A", 0.2)                                 # the link is back
    assert run.c.machine.mode == "arm" and moved(run, 1.0) < 0.3


def test_what_is_held_over_as_the_link_comes_back_moves_nothing():
    run = begun("jaw open", "free", seconds=2.0)
    run.c.pad.on = False
    run.go(seconds=1.0)
    run.c.pad.on, run.c.pad.hat = True, (0, 1)
    run.go(seconds=0.2)
    run.c.pad.hold("A", 0.2)
    assert any("link restored" in t for t in run.said) and moved(run, 1.0) < 0.3
