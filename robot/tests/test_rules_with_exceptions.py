"""Rules of the program that had an exception, each with the fault that hid behind it. A reader found them on the simulated bus."""

import math

import numpy as np
import pytest

from random_faults import ARM_IDS, JAW, SETS, Story, Walking, Walks, volts
from soduck import config, simbus
from soduck.stage_arm import friction_nm
from test_arm_faults import Pad

STEPS = 4096 / 360


def told(story, since, words):
    return [t for t in story.run.said[since:] if words in t]


def out(story):
    """The arm out at its first target, at rest."""
    story.watch.look = lambda: None
    story.run.go("go " + story.run.c.machine.targets[0], seconds=22)
    assert story.run.c.machine.mode == "arm"
    return story


def kept(servo, at):
    """Something holds this joint at this step, whatever its servo does. Gives what frees it."""
    step = servo.step

    def held(dt):
        step(dt)
        servo.true_position = at
        servo.set("Present_Position", round(at) % 4096)
    servo.step = held
    return lambda: setattr(servo, "step", step)


@pytest.mark.parametrize("joint, deg", [(1, 1.5), (1, -1.5), (2, 1.5)])
def test_a_resting_arm_does_not_push_harder_and_harder_on_what_is_in_its_way(joint, deg):
    """1.5 degrees off its target nothing was said, and the servo pushed with all it has until it let go: "held back" asked for 2, the torque was watched on the move."""
    s = Story(1)
    s.run.world.gears = friction_nm                      # the load that the servo tells is then its motor's, as on a real one
    out(s)
    servo, n = s.run.port.servos[ARM_IDS[joint]], len(s.run.said)
    kept(servo, servo.true_position + deg * STEPS)
    full = 0
    for _ in range(20 * 50):
        s.go(0.02)
        full += abs(servo.get("Present_Load")) >= 0.95 * servo.get("Torque_Limit")
    assert told(s, n, f"servo {servo.id}: ") and servo.get("Torque_Enable") and full < 0.5 * 50, (full, s.run.said[n:])
    assert abs(servo.get("Goal_Position") - servo.true_position) < 4 * STEPS


@pytest.mark.parametrize("deg", [-1.5, -4.0])
def test_a_joint_that_was_held_and_let_go_comes_back_to_its_target(deg):
    """The correction waits until the joint has come nearer by half: the friction of its gears alone can keep it from that, and it stayed low without a word."""
    s = Story(1)
    s.run.world.gears = friction_nm
    out(s)
    servo = s.run.port.servos[ARM_IDS[1]]
    s.go(2.0)
    at, n = servo.true_position, len(s.run.said)
    free = kept(servo, at + deg * STEPS)
    s.go(6.0)
    free()
    s.go(26.0)
    assert told(s, n, "servo 41: ") and abs(servo.true_position - at) < 0.3 * STEPS and servo.get("Torque_Enable")


def test_a_lean_on_a_resting_arm_is_told_once_a_second():
    """The words hold a figure that grows, and each was taken for news: 94 lines and 91 shakes of the gamepad in four seconds."""
    s = Story(1)
    s.watch.look = lambda: None
    s.run.world.gears, s.run.world.friction_nm = friction_nm, 0.04
    volts(s.run, 74)
    s.run.go("go 34", seconds=22)
    servo, n = s.run.port.servos[ARM_IDS[1]], len(s.run.said)
    kept(servo, servo.true_position - 10 * STEPS)
    s.go(4.0)
    assert 1 <= len(told(s, n, "servo 41: ")) <= 9, s.run.said[n:]


def test_the_word_of_a_flat_battery_fits_a_fallen_robot():
    s = Story(1)
    s.watch.look = lambda: None
    s.tilt = 90.0
    s.go(3.0)
    assert s.run.c.machine.mode == "fallen"
    n = len(s.run.said)
    volts(s.run, 64)
    s.go(30.0)
    assert told(s, n, "battery critical: press the stop") and not told(s, n, "hold Y")


@pytest.mark.parametrize("how", ["link", "pause"])
def test_what_stopped_the_arm_is_not_pushed_while_the_link_is_lost_or_it_is_paused(how):
    s = Story(1)
    s.watch.look = lambda: None
    s.run.c.lines.append("go " + s.run.c.machine.targets[0])
    s.go(3.2)
    servo = s.run.port.servos[ARM_IDS[1]]
    s.hold(servo)
    s.go(1.0)
    if how == "link":
        s.run.c.pad.on = False
    else:
        s.run.c.lines.append("pause")
    s.go(15.0)
    assert told(s, 0, "servo 41: ") and abs(servo.get("Goal_Position") - servo.true_position) < 4 * STEPS


@pytest.mark.parametrize("lights", [False, True])
def test_an_arm_whose_plug_was_out_for_a_moment_does_not_snap_back_up(monkeypatch, lights):
    """Its servos came back without their torque, the arm hanging by then. If a goal alone switches one on, which nobody has seen yet, they went back at full speed."""
    monkeypatch.setattr(simbus, "GOAL", "on" if lights else "off")
    s = out(Story(1))
    servos, behind = s.run.port.servos, [*ARM_IDS, JAW]
    s.go(1.0)

    def falls(servo):                                    # the simulated one does not, without its torque
        step = servo.step

        def stepped(dt):
            load = servo.external_nm(servo)
            if not servo.get("Torque_Enable") and abs(load) > 0.15:
                servo.true_position += math.copysign(60.0 * dt * STEPS, load)
            step(dt)
        servo.step = stepped
    for i in ARM_IDS:
        falls(servos[i])
    for i in behind:
        servos[i].power_cycle()
        servos[i].mute = True
    s.go(0.6)
    for i in behind:
        servos[i].mute = False
    was, fastest, n = {i: servos[i].true_position for i in ARM_IDS}, 0.0, len(s.run.said)
    for _ in range(100):
        s.go(0.02)
        now = {i: servos[i].true_position for i in ARM_IDS}
        fastest, was = max([fastest] + [abs(now[i] - was[i]) / STEPS / 0.02 for i in now]), now
    assert fastest < 65.0 and not any(servos[i].get("Torque_Enable") for i in behind)
    assert set(ARM_IDS) <= s.run.c.let_go and told(s, n, "torque off by itself")
    s.go(3.0)
    s.run.c.lines.append("go " + s.run.c.machine.targets[0])
    s.go(1.0)
    assert not any(servos[i].get("Torque_Enable") for i in behind)


@pytest.mark.parametrize("where", ["arm, a dead IMU", "arm, a silent servo", "park", "walk, a dead IMU"])
def test_a_flat_battery_is_told_whatever_else_lasts(where):
    s = Walks(1) if "walk" in where else Story(1)
    if "arm" in where:
        out(s)
    elif where == "park":
        s.run.go("park", seconds=30)
    else:
        s.press("A", 0.2)
        s.go(2.0)
    s.watch.look = lambda: None
    s.dead = "IMU" in where
    if "silent" in where:
        s.run.port.servos[ARM_IDS[5]].mute = True
    s.go(5.0)
    n = len(s.run.said)
    volts(s.run, 64)
    s.go(50.0)
    assert len(told(s, n, "battery critical")) >= 2, s.run.said[n:]


def test_the_arm_stops_as_the_robot_goes_over_with_its_stand():
    """Its feet off the floor, it was taken for one in somebody's hands, and the reach went on."""
    class Stand(Walks):
        @staticmethod
        def begin():
            run = Walking()
            run.go("start", seconds=2.5)
            run.c.pad = Pad(run)
            return run
    s = Stand(1)
    s.watch.look = lambda: None
    s.feet = (False, False)
    s.go(3.0)
    s.run.c.lines += ["stored"]
    s.go(0.1)
    s.run.c.lines += ["go " + SETS["walking"].targets[0]]
    s.go(0.6)
    assert s.run.c.machine.mode == "moving"
    for k in range(50):
        s.tilt = 90 * k / 49
        s.go(0.02)
    s.go(0.2)
    there = s.run.joints().copy()
    s.go(4.0)
    assert told(s, 0, "the robot lies on its side") and np.degrees(np.abs(s.run.joints() - there)).max() < 3.0


def test_a_walk_ends_with_the_arm_pulled_off_its_place():
    """It was asked for that as the walk began, and then no more: a snagged tether, and the policy walked on."""
    s = Walks(1)
    s.watch.look = lambda: None
    stick = {"left_y": 0.8, "left_x": 0.0, "right_x": 0.0, "right_y": 0.0}
    s.press("A", 0.2)
    s.go(3.0)
    s.run.c.pad.axes = stick
    s.go(1.5)
    assert s.run.step.policy and any(s.run.step.commands[:3])
    servo = s.run.port.servos[ARM_IDS[1]]
    kept(servo, servo.true_position + 25 * STEPS)
    s.go(1.5)
    assert not any(s.run.step.commands[:3]) and told(s, 0, "off its place for walking")


def test_a_hot_servo_is_taken_home_though_another_misses_an_answer_now_and_then():
    """Each miss began the five seconds anew: they were announced twenty times in a minute, and the arm stayed out."""
    s = out(Story(1))
    s.run.port.servos[ARM_IDS[1]].set("Present_Temperature", 72)
    loose = s.run.port.servos[config.ARM_IDS["wrist_flex"]]
    for _ in range(25):
        s.go(2.96)
        loose.mute = True
        s.go(0.04)
        loose.mute = False
        if s.run.c.machine.mode == "park":
            break
    assert s.run.c.machine.mode == "park"
