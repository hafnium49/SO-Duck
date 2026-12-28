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
    s.go(1.4)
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


# ------------------------------------------------------------------ and what the next reader found
LEFT = [config.LEG_IDS[n] for n in config.LEGS_LEFT]
FORWARD = {"left_y": 0.8, "left_x": 0.0, "right_x": 0.0, "right_y": 0.0}


def walking():
    s = Walks(1)
    s.watch.look = lambda: None
    s.press("A", 0.2)
    s.go(2.5)
    s.run.c.pad.axes = dict(FORWARD)
    s.go(1.5)
    assert s.run.step.policy and any(s.run.step.commands[:3])
    return s


@pytest.mark.parametrize("turn", [0.02, 0.04, 0.06, 0.1])
def test_a_fall_is_seen_as_soon_on_a_late_computer(turn):
    """Every turn counted as 20 ms, however long it took: at 60 ms a fall at 200 degrees a second was seen at 84 degrees."""
    s = walking()
    r, c, over, turns = s.run, s.run.c, [0.0, 0.0], [0]

    def imu():
        turns[0] += 1
        return np.array([0, -over[1], 0, 9.81 * math.sin(over[0]), 0, 9.81 * math.cos(over[0])]) + 1e-3 * np.sin(turns[0] + np.arange(6))
    c.imu = imu

    def cycle():
        r.step = c.cycle(now=r.t)
        for _ in range(round(turn / config.LOOP_S)):
            r.port.step(config.LOOP_S)
        r.t += turn
    for _ in range(8):
        cycle()
    over[1] = math.radians(200)
    while c.machine.mode != "fallen" and over[0] < 2.0:
        over[0] += over[1] * turn
        cycle()
    assert c.machine.mode == "fallen" and math.degrees(over[0]) < 36 + 200 * turn


@pytest.mark.parametrize("lights", [False, True])
@pytest.mark.parametrize("walks", [False, True])
def test_a_leg_whose_plug_was_out_for_a_moment_stays_limp_and_is_told_at_once(monkeypatch, walks, lights):
    """A goal switched it on, and it went back to its place at full speed. If not, the program learned of it up to ten seconds later, and reached out over it."""
    monkeypatch.setattr(simbus, "GOAL", "on" if lights else "")
    s = walking() if walks else Story(1)
    s.watch.look = lambda: None
    s.go(0.5)
    servos, n = s.run.port.servos, len(s.run.said)
    for i in LEFT:
        servos[i].power_cycle()
        servos[i].mute = True
    s.go(0.6)
    servos[LEFT[-1]].true_position -= 15 * STEPS
    for i in LEFT:
        servos[i].mute = False
    was = {i: servos[i].true_position for i in LEFT}
    s.go(0.3)                                            # one that is silent is asked in every fifth turn only
    s.run.c.lines.append("go " + s.run.c.machine.targets[0])
    arm = s.run.joints()[10:]
    s.go(3.0)
    assert set(LEFT) <= s.run.c.let_go and told(s, n, "torque off by itself. Take hold")
    assert max(abs(servos[i].true_position - was[i]) for i in LEFT) < 1 and not any(servos[i].get("Torque_Enable") for i in LEFT)
    assert np.degrees(np.abs(s.run.joints()[10:] - arm)).max() < 2.0
    assert not walks or not any(s.run.step.commands[:3])


@pytest.mark.parametrize("cycles", [1, 4])
@pytest.mark.parametrize("chain", ["left leg", "arm's last three", "arm"])
def test_a_plug_that_takes_the_others_answers_with_it_costs_its_own_chain_alone(monkeypatch, chain, cycles):
    """All were silent, and three of the arm's were asked for all: a leg went back at full speed, or sound legs were left as they stood in mid-stride."""
    monkeypatch.setattr(simbus, "GOAL", "on")
    s = Story(1)
    s.watch.look = lambda: None
    s.go(1.0)
    servos, n = s.run.port.servos, len(s.run.said)
    behind = LEFT if "leg" in chain else [44, 45, 46] if "three" in chain else [*ARM_IDS, JAW]
    for i, servo in servos.items():
        servo.mute = True
        if i in behind:
            servo.power_cycle()
    s.go(0.02 * cycles)
    if "leg" in chain:
        servos[LEFT[-1]].true_position -= 15 * STEPS
    was = {i: servos[i].true_position for i in behind}
    for servo in servos.values():
        servo.mute = False
    s.go(1.0)
    assert set(behind) == s.run.c.let_go and not s.run.c.cut and told(s, n, "torque off by itself")
    assert max(abs(servos[i].true_position - was[i]) for i in behind) < 1
    assert all(bool(servo.get("Torque_Enable")) == (i not in behind) for i, servo in servos.items())


def deaf_to_the_question(s, servo, times=math.inf):
    """This servo answers what it reads, and not whether it kept its torque."""
    ask, asked = s.run.c.hwi.bus.read_each, []

    def read_each(ids, name):
        out = ask(ids, name)
        if name == "Torque_Enable" and servo in out:
            asked.append(1)
            if len(asked) <= times:
                del out[servo]
        return out
    s.run.c.hwi.bus.read_each = read_each


def test_a_servo_that_does_not_say_whether_it_kept_its_torque_gets_no_goal_after_a_dark_moment(monkeypatch):
    """It got that turn's, went back at full speed, and the arm reached out."""
    monkeypatch.setattr(simbus, "GOAL", "on")
    s = Story(1)
    s.watch.look = lambda: None
    s.go(1.0)
    servos, knee = s.run.port.servos, LEFT[3]
    for servo in servos.values():
        servo.mute = True
    servos[knee].power_cycle()
    s.go(0.1)
    servos[knee].true_position -= 15 * STEPS
    was = servos[knee].true_position
    deaf_to_the_question(s, knee, times=1)
    for servo in servos.values():
        servo.mute = False
    s.go(1.0)
    assert abs(servos[knee].true_position - was) < 1 and s.run.c.let_go == {knee}


def test_a_servo_that_never_says_it_counts_as_silent():
    """It stayed without goals and without a word, and the arm set off without it."""
    s = Story(1)
    s.watch.look = lambda: None
    s.go(1.0)
    elbow = ARM_IDS[2]
    deaf_to_the_question(s, elbow)
    s.run.port.servos[elbow].mute = True
    s.go(0.02)
    s.run.port.servos[elbow].mute = False
    s.go(3.0)
    there, n = s.run.joints().copy(), len(s.run.said)
    s.run.c.lines.append("go " + s.run.c.machine.targets[0])
    s.go(5.0)
    assert told(s, n, f"servo {elbow}: did not answer") and np.degrees(np.abs(s.run.joints() - there)).max() < 1.0


@pytest.mark.parametrize("cycles", [1, 2])
def test_a_held_leg_gets_no_goal_from_the_first_answer_that_it_misses(monkeypatch, cycles):
    """It heard the goals of the turn in which it did not answer."""
    monkeypatch.setattr(simbus, "GOAL", "on")
    s = Story(1)
    s.watch.look = lambda: None
    s.go(1.0)
    servos, sent = s.run.port.servos, s.run.c._send_legs
    for i in LEFT:
        servos[i].power_cycle()
        servos[i].mute = True
        servos[i].true_position -= 15 * STEPS

    def back_before_the_goals(*args):
        cycle.append(1)
        for i in LEFT:
            servos[i].mute = len(cycle) < cycles
        return sent(*args)
    cycle = []
    s.run.c._send_legs = back_before_the_goals
    s.go(1.0)
    assert set(LEFT) <= s.run.c.let_go and not any(servos[i].get("Torque_Enable") for i in LEFT)


@pytest.mark.parametrize("damped", [True, False])
def test_a_leg_that_missed_a_few_answers_goes_on_with_its_gains(damped):
    s = Story(1)
    s.watch.look = lambda: None
    s.go(2.0)
    servo = s.run.port.servos[LEFT[3]]
    if damped:                                           # as the walking script does
        s.run.c.hwi.set_kds([0] * len(config.POLICY_JOINTS))
    servo.mute = True
    s.go(0.2)
    servo.mute = False
    servo.set("D_Coefficient", 32)
    s.go(0.3)
    assert not s.run.c.let_go and not s.run.c.hwi.no_goals and servo.get("D_Coefficient") == (0 if damped else 32)


@pytest.mark.parametrize("walks", [False, True])
def test_a_robot_that_goes_over_with_both_switches_open_is_told_at_rest_too(walks):
    s = Walks(1) if walks else Story(1)
    s.watch.look = lambda: None
    s.feet = (False, False)
    s.go(2.0)
    s.tilt, n = 90.0, len(s.run.said)
    s.go(3.0)
    assert len(told(s, n, "the robot lies on its side: press the stop")) == 1


# ------------------------------------------------------------------ the way home for a flat battery or a hot servo, with a servo that misses answers
def on_its_way_home(why, joint, every=25):
    """The arm on its way to the pad by itself, and that joint's servo misses one answer in so many (two a second, or never)."""
    s = out(Story(1))
    s.run.world.gears = friction_nm
    if why == "hot":
        s.run.port.servos[ARM_IDS[1]].set("Present_Temperature", 72)
    else:
        volts(s.run, 64)
    servo, turns, step = s.run.port.servos[config.ARM_IDS.get(joint, config.LEG_IDS.get(joint))], [0], s.run.port.step

    def stepped(dt):
        turns[0] += 1
        if every and turns[0] % every < 2:
            servo.mute = turns[0] % every == 0
        step(dt)
    s.run.port.step = stepped
    m = s.run.c.machine
    for _ in range(40 * 50):
        s.go(0.02)
        if m.mode == "moving" and m.heading == "pad" and 1.0 < m.player.t:
            return s, servo, turns
    raise AssertionError(s.run.said[-8:])


@pytest.mark.parametrize("why", ["hot", "flat"])
@pytest.mark.parametrize("joint", ["wrist_flex", "gripper", "left_knee"])
def test_the_arm_comes_home_by_itself_though_a_servo_misses_two_answers_a_second(why, joint):
    """Each missed answer stopped it, and nobody presses on that way: it had to set off anew twice a second, and after a minute and a half it was still out."""
    s, _, _ = on_its_way_home(why, joint)
    n = len(s.run.said)
    for _ in range(20):
        s.go(1.0)
        if s.run.c.machine.mode == "park":
            break
    assert s.run.c.machine.mode == "park" and told(s, n, "did not answer")


def test_a_missed_answer_still_stops_the_arm_on_any_other_way():
    s = out(Story(1))
    s.run.go("go " + s.run.c.machine.targets[1], seconds=0.1)
    s.go(1.0)
    assert s.run.c.machine.mode == "moving"
    servo = s.run.port.servos[config.ARM_IDS["wrist_flex"]]
    servo.mute = True
    s.go(0.02)
    servo.mute = False
    s.go(0.1)
    assert s.run.c.machine.mode == "arm" and not s.run.c.hwi.passed_over


@pytest.mark.parametrize("joint", ["wrist_flex", "left_knee"])
def test_a_servo_that_goes_silent_for_good_stops_the_way_home(joint):
    s, servo, _ = on_its_way_home("hot", joint, every=0)
    servo.mute = True
    s.go(0.2)
    assert s.run.c.machine.mode == "arm" and not s.run.c.hwi.passed_over


@pytest.mark.parametrize("held, flaky", [(1, "wrist_flex"), (3, "wrist_flex"), (2, "left_knee")])
def test_what_holds_a_joint_stops_the_way_home_as_soon_with_a_servo_that_misses_answers(held, flaky):
    after = []
    for every in (0, 25):
        s, _, _ = on_its_way_home("hot", flaky, every)
        servo = s.run.port.servos[ARM_IDS[held]]
        kept(servo, servo.true_position)
        turns = 0
        while s.run.c.machine.mode == "moving" and turns < 400:
            s.go(0.02)
            turns += 1
        after.append(turns)
    assert after[1] <= after[0] + 1 < 400, after


def test_a_leg_that_gives_way_is_seen_as_soon_with_a_servo_that_misses_answers():
    after = []
    for every in (0, 25):
        s, _, _ = on_its_way_home("flat", "wrist_flex", every)
        n, servo = len(s.run.said), s.run.port.servos[config.LEG_IDS["left_knee"]]
        kept(servo, servo.true_position + 14 * STEPS)
        turns = 0
        while not told(s, n, "left_knee") and turns < 400:
            s.go(0.02)
            turns += 1
        after.append(turns)
    assert after[1] <= after[0] + 1 < 400, after


def test_b_stops_the_way_home_in_the_turn_of_a_missed_answer():
    s, servo, _ = on_its_way_home("hot", "wrist_flex", every=0)
    servo.mute = True
    s.press("B", 0.02)
    servo.mute = False
    s.go(1.0)
    assert s.run.c.machine.mode == "arm" and told(s, 0, "stopped: holding")


def test_a_servo_that_comes_back_limp_stops_the_way_home():
    s, servo, _ = on_its_way_home("hot", "wrist_flex", every=0)
    servo.mute = True
    s.go(0.02)
    servo.set("Torque_Enable", 0)
    servo.mute = False
    s.go(0.1)
    assert s.run.c.machine.mode == "arm" and not servo.get("Torque_Enable")


@pytest.mark.parametrize("silent_next", [False, True])
def test_a_servo_that_comes_back_limp_is_asked_again_when_the_question_got_lost(silent_next):
    """The program knew that it was limp, lost its second answer in that turn, and asked again a second later: the arm went on for so long."""
    s, servo, _ = on_its_way_home("hot", "wrist_flex", every=0)
    port, words, answer = s.run.port, [], s.run.port._answer
    servo.mute = True
    s.go(0.02)
    servo.set("Torque_Enable", 0)
    servo.mute = False

    def one_word_more(which, error=0, data=b""):
        words.extend([1] if which is servo else [])
        if which is not servo or len(words) <= 2:        # its state, and that it is limp
            answer(which, error, data)
    port._answer = one_word_more
    s.go(0.02)
    port._answer = answer
    assert len(words) > 2 and servo.id in s.run.c.let_go
    servo.mute = silent_next
    s.go(0.02)
    servo.mute = False
    s.go(0.06)
    assert s.run.c.machine.mode == "arm"


def test_the_arm_comes_home_on_a_battery_that_reads_better_on_the_way():
    s, _, _ = on_its_way_home("flat", "wrist_flex")
    volts(s.run, 68)
    for _ in range(20):
        s.go(1.0)
        if s.run.c.machine.mode == "park":
            break
    assert s.run.c.battery.level != "critical" and s.run.c.machine.mode == "park"


def test_the_arm_comes_home_though_a_plug_in_its_chain_misses_two_answers_a_second():
    s, _, _ = on_its_way_home("hot", "wrist_roll", every=0)
    last = [s.run.port.servos[config.ARM_IDS[n]] for n in ("wrist_roll", "gripper")]
    for _ in range(40):
        for servo in last:
            servo.mute = True
        s.go(0.02)
        for servo in last:
            servo.mute = False
        s.go(0.48)
        if s.run.c.machine.mode == "park":
            break
    assert s.run.c.machine.mode == "park"


def test_the_whole_arm_silent_stops_it_at_once():
    s, _, _ = on_its_way_home("hot", "wrist_roll", every=0)
    for i in ARM_IDS:
        s.run.port.servos[i].mute = True
    s.go(0.04)
    assert s.run.c.machine.mode == "arm" and not s.run.c.hwi.passed_over


def test_a_limp_servo_that_never_says_so_again_costs_the_loop_no_more_than_a_question_a_second():
    s = out(Story(1))
    bus, servo, asked = s.run.c.hwi.bus, s.run.port.servos[ARM_IDS[3]], [0]
    servo.set("Torque_Enable", 0)
    s.go(1.1)
    assert servo.id in s.run.c.let_go
    read = bus.read_each

    def deaf(ids, register):
        said = read(ids, register)
        if register == "Torque_Enable" and servo.id in ids:
            asked[0] += 1
            said.pop(servo.id, None)
        return said
    bus.read_each = deaf
    s.go(10.0)
    assert 10 <= asked[0] <= 25 and servo.id in s.run.c.let_go


def test_a_motion_of_a_persons_own_stops_at_a_missed_answer_once_the_battery_reads_well_again():
    """The way back to the hub for another target, begun by a person: a dip of the battery on that way must not take the stop from it."""
    s = out(Story(1))
    m = s.run.c.machine
    s.run.go("go " + m.targets[1], seconds=0.1)
    assert m.mode == "moving" and m.heading is not None
    volts(s.run, 64)
    while s.run.c.battery.level != "critical":
        s.go(0.02)
    volts(s.run, 78)
    while s.run.c.battery.level != "ok" and m.mode == "moving":
        s.go(0.02)
    assert m.mode == "moving" and m.heading is not None and not m.parking
    servo = s.run.port.servos[config.ARM_IDS["wrist_flex"]]
    servo.mute = True
    s.go(0.02)
    servo.mute = False
    s.go(0.02)
    assert m.mode == "arm"
