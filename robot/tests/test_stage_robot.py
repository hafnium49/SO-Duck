"""Stages 3 to 6 on the simulated bus: a whole pass of each, and a STOP for each kind of failure."""

import gzip
import json
import math
import os
import random
import signal
import sys
import types
import xml.etree.ElementTree as ET
from collections import deque
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from soduck import armprep, config, library, policy, settle, simbus, stage, stage_arm, stage_robot, watches
from soduck.simbus import DUTY_LOAD
from stage_rig import Person, Port, RobotRig, deaf_to, gives_way, ignores_writes, looked_over, passed, robot_servos, stops_short, switch, world
from test_stage_arm import stopped
from test_walk import needs_upstream, policy_files

LOADED = library.load()
PAD = {"hold Y until": ("Y", {}, 1.3), "Hold B until": ("B", {}, 1.3)}
SATURATION = {"max_time_s": 0.2, "max_error_deg": {j: v for j, v in zip(config.ARM, (12, 22, 15.5, 11, 9, 6))}}


def duck(tmp_path, number, targets=("20",), legs_off=None, answers=None, load=None, volts=78):
    """A robot and a person who does what each prompt asks."""
    sets, restance, data = LOADED
    port = Port(robot_servos(sets, volts, legs_off))
    ones, zeros = dict.fromkeys(config.ARM_IDS, 1), dict.fromkeys(config.ARM_IDS, 0.0)
    port.world = world(signs=ones, zeros=zeros, **{"load_scale": DUTY_LOAD * 7.4 / 7.8, **(load or {})})
    person = Person(port)
    rig = RobotRig(tmp_path, port, person, sets, restance, library.feet_tolerance(data))
    body = rig.body

    def feet(value):
        return lambda p: (setattr(body, "feet", (value, value)), setattr(body, "carried", 25)) and "y"

    def cube(p):
        jaw = p.servos[46]
        step, opened = jaw.step, []

        def blocked(dt):                                  # once the jaw has been open over it, the cube keeps it 3.3 degrees open
            step(dt)
            if jaw.true_position > 2048 + 300:
                opened.append(1)
            if opened:
                jaw.true_position = max(jaw.true_position, 2048 + 38)
                jaw.set("Present_Position", int(jaw.true_position))
        jaw.step = blocked
        rig.free_jaw = lambda: setattr(jaw, "step", step)

    person.answers = {
        "Release the stop": lambda p: switch(p, True), "Press the stop.": lambda p: switch(p, False), "Release it again": lambda p: switch(p, True),
        "Pull both blocks": feet(False), "Set the blocks back": feet(True), "back onto its stand": feet(False), "Push the blocks under its feet": feet(True),
        "Set the robot down on the floor template": feet(True), "on Enter the legs change their stance": feet(False), "Set it down on the floor": feet(True), "set it down on the place that you measured, clear of the mat": feet(True),
        "20 mm cube into its square": cube, "The jaw opens on Enter": lambda p: rig.free_jaw(),
        "press A on the gamepad and let it go": lambda p: body.presses.extend(
            [("A", {}, 0.1), (None, {}, 3.0), (None, {"left_y": -0.8}, 2.2), (None, {}, 60.0)]),
    }
    person.answers = dict(answers or {}) | person.answers | dict(answers or {})
    rig.on_say = {k: (lambda r, v=v: body.presses.append(v)) for k, v in PAD.items()}
    rig.on_say["Press down lightly on both feet"] = lambda r: setattr(body, "feet", (True, True))
    rig.targets, rig.pickups, rig.stand_s = targets, 1, 2.5
    rig.config.write_text(json.dumps({"arm_signs": ones, "arm_offsets": zeros, "joints_offsets": dict.fromkeys(config.STUDY_LEGS, 0.0),
                                      "saturation": SATURATION, "start_paused": True} | ({"soles_untwist_deg": 0.0} if number > 3 else {})))
    (rig.record / "stage3").mkdir(parents=True, exist_ok=True)
    (rig.record / "stage3" / "legs.json").write_text(json.dumps([0.0] * 10))                            # for a test that leaves out the step that reads them
    passed(rig, number)
    return rig, port


def take(rig, number, *keys):
    """Run a stage, or only the steps named besides those that every start takes."""
    steps = [s for s in stage_robot.STAGES[number] if not keys or s.every or s.key in keys]
    return stage.run(number, steps, rig)


def tail(rig):
    return "\n".join(rig.said[-30:])


TAKES_HOLD = ("The arm lies on its pad with the jaw closed", "Pull both blocks out", "on Enter the arm comes off its pad")
LETS_GO = ("back onto its stand", "Push the blocks under its feet")


def asked_for(rig, *words):
    """Each of these was asked for, in this order: what takes hold, moves or lets go next to a hand is told first."""
    asked = iter(rig.hands.asked)
    for part in words:
        assert any(part in text for text in asked), f"not asked, or not in its place: {part}"


# ------------------------------------------------------------------ stage 3
def test_stage_3_passes(tmp_path):
    rig, port = duck(tmp_path, 3, targets=("20", "29", "19"))
    assert take(rig, 3) == 0, tail(rig)
    assert rig.verdict(3)[0].startswith("PASS: stage 3")
    assert not any(s.get("Torque_Enable") for s in port.servos.values())
    assert all(port.servos[i].get("Return_Delay_Time") == 0 for i in config.LEG_IDS.values())
    assert set(json.loads((rig.folder / "delays.json").read_text())["later"]) >= set(config.ARM)
    asked_for(rig, "Push each sole flat into its outline", *TAKES_HOLD[:2], "Tie the thread with the 100 g weight", "Let the weight hang", "Take the weight and its thread off", "Set the blocks back under the feet")
    assert sum("Hands clear of the robot: its legs move now" in t for t in rig.said) == 3 and any("Hold B until everything lets go" in t for t in rig.said)


@pytest.mark.parametrize("legs_off, passes, words", [
    pytest.param({}, True, (), id="as the model"),
    pytest.param({"left_knee": 6.0, "right_knee": 6.0, "left_ankle": -5.0, "right_ankle": -5.0}, True, (), id="the trunk 5 mm too high"),
    pytest.param({"left_ankle": 6.0}, False, ("twin", "ankle, the left one or the right one"), id="one ankle 6 degrees off"),
    pytest.param({"right_hip_roll": -5.0}, False, ("twin", "hip roll, the left one"), id="one hip"),
    pytest.param({"left_hip_roll": 3.5, "right_hip_roll": -3.5}, False, ("twin", "hip roll, the left one"), id="both hips splayed, 7 degrees between the soles"),
    pytest.param({"left_hip_roll": -2.5, "right_hip_roll": -2.5, "left_hip_pitch": -0.25, "right_hip_pitch": -0.33, "left_knee": 1.67, "right_knee": -1.75, "left_ankle": -1.0, "right_ankle": 1.0},
                 True, (), id="the trunk leans by 2.5 degrees, the legs sound"),
    pytest.param({"left_hip_yaw": 6.0, "right_hip_yaw": 6.0}, False, ("turned the same way", "turned on the stand"), id="both feet turned to the left"),
    pytest.param({"left_knee": 14.4, "right_knee": 14.4}, False, ("stand's posture",), id="both knees a tooth off")])
def test_the_legs_zeros_are_checked_and_never_changed(tmp_path, legs_off, passes, words):
    rig, _ = duck(tmp_path, 3, legs_off=legs_off)
    before = json.loads(rig.config.read_text())
    rig.hands.answers["a new servo"] = rig.hands.answers["otherwise than the stand makes them"] = lambda p: "n"
    assert take(rig, 3, "zeros") == (0 if passes else 1), tail(rig)
    now = json.loads(rig.config.read_text())
    assert abs(now.pop("soles_untwist_deg", 0.0)) < 0.12 and now == before        # test_soles.py: when it is another
    if not passes:
        stopped(rig, 3, *words)
        assert sum("into its outline" in t for t in rig.hands.asked) == 2       # set in anew once before it counts


@pytest.mark.parametrize("joint, off, told", [("left_ankle", 0.8, False), ("left_ankle", 2.0, False), ("left_hip_roll", 2.0, True)])
def test_soles_twisted_beyond_what_the_reaches_were_tried_with_are_told(tmp_path, joint, off, told):
    """Nose up and down the ankles take it out. From side to side they cannot."""
    rig, _ = duck(tmp_path, 3, legs_off={joint: off})
    assert take(rig, 3, "zeros") == 0, tail(rig)
    said = "\n".join(rig.said)
    assert "the soles against each other" in said and ("stage 4 begins with the reaches that need the least of it" in said) == told


@pytest.mark.parametrize("degrees", [0.5, 1.6, 1.9, 2.1, 6.0])
def test_the_legs_go_to_their_stance_before_the_arm_leaves_its_pad(tmp_path, degrees):
    """The stand leaves the legs a little off: the arm stays on its pad until they are there and hands were asked away."""
    rig, port = duck(tmp_path, 3, legs_off={"left_hip_pitch": degrees, "right_hip_pitch": -degrees})
    pads = {}
    arm = [port.servos[i] for i in config.ARM_IDS.values()]
    act = rig.hands.answers
    act["Pull both blocks"] = lambda p, a=act["Pull both blocks"]: (a(p), pads.update(before=[s.true_position for s in arm]))[0]
    act["the arm comes off its pad"] = lambda p: pads.update(after=[s.true_position for s in arm], legs=[abs(rig.controller.hwi.posture16()[k] - LOADED[0]["study"].park[k]) for k in range(10)])
    assert take(rig, 3, "hold") == 0, tail(rig)
    assert max(abs(a - b) for a, b in zip(pads["before"], pads["after"])) < 12 and math.degrees(max(pads["legs"])) < 0.3


def test_a_foot_that_touches_while_the_legs_move_is_asked_free(tmp_path):
    rig, _ = duck(tmp_path, 3, legs_off={"left_knee": 6.0, "right_knee": 6.0})
    when(rig, "the legs go to the study", lambda q: setattr(q.body, "feet", (True, False)))
    rig.hands.answers["A foot touches something"] = lambda p: setattr(rig.body, "feet", (False, False))
    assert take(rig, 3, "hold") == 0, tail(rig)
    asked, = [t for t in rig.hands.asked if "A foot touches something" in t]
    assert asked.index("cord off first") < asked.index("the tail lifted") < asked.index("the cord on again")


def test_legs_that_stand_far_from_any_stance_are_not_moved(tmp_path):
    """Pushed off the blocks after their zeros were read, say. No way from there was checked."""
    rig, port = duck(tmp_path, 3, legs_off={"left_knee": 12.0})
    knee = servo(rig, config.LEG_IDS["left_knee"])
    before = knee.true_position
    assert take(rig, 3, "hold") == 1 and abs(knee.true_position - before) < 12, tail(rig)
    assert "Set both feet into their outlines" in stopped(rig, 3, "the legs stand too far from their stance")["do"]


@pytest.mark.parametrize("number", [3, 4])
def test_a_servo_that_does_not_answer_as_the_voltages_are_read(tmp_path, monkeypatch, number):
    """Its plug came off since the start's own checks: named, before a missing voltage becomes a wrong one."""
    rig, port = duck(tmp_path, number)
    real = stage_robot.idle_volts

    def off(rig, sheet):
        servo(rig, 13).mute = True
        return real(rig, sheet)
    monkeypatch.setattr(stage_robot, "idle_volts", off)
    assert take(rig, number, "stop") == 1
    assert "plug" in stopped(rig, number, "servos not answering: [13]")["do"]


def test_a_robot_is_set_down_anew_without_its_hold_down_cord(tmp_path):
    """At stage 3 the cord holds it on the stand: nobody can lift it off so."""
    rig, _ = duck(tmp_path, 3, legs_off={"left_knee": 6.0})
    take(rig, 3, "zeros")
    asked, = [t for t in rig.hands.asked if "Once more" in t]
    assert asked.index("cord off") < asked.index("lift the robot") < asked.index("the cord on again")


def test_a_gamepad_that_slept_is_woken_and_its_press_starts_nothing(tmp_path):
    rig, _ = duck(tmp_path, 3)
    rig.hands.answers["Tie the thread"] = lambda p: setattr(rig, "pad_gone", True)

    def wake(r):
        r.pad_gone = False
        r.body.presses.append(("A", {}, 0.1))
    rig.on_say["The gamepad's link is lost"] = wake
    seen = []
    rig.on_say["link restored"] = lambda r: seen.append((r.held.machine.mode, r.held.machine.selected))
    rig.hands.answers["Let the weight hang"] = lambda p: seen.append((rig.held.machine.mode, rig.held.machine.selected))
    assert take(rig, 3, "voltage") == 0, tail(rig)
    assert len(seen) == 2 and seen[0] == seen[1] and seen[0][0] == "arm"
    assert sum("link lost" in t for t in rig.said) <= 2                       # said once, not at every cycle


def test_a_gamepad_that_stays_away_ends_the_stage_with_what_to_do(tmp_path):
    rig, _ = duck(tmp_path, 3)
    rig.hands.answers["Tie the thread"] = lambda p: setattr(rig, "pad_gone", True)
    assert take(rig, 3, "voltage") == 1
    assert "fresh batteries" in stopped(rig, 3, "the gamepad's link did not come back")["do"]


def test_a_jaw_shut_by_hand_is_closed(tmp_path):
    """"The jaw closed", says the prompt, and a hand brings its tips together. The program calls 0 closed, where they are 16 mm apart."""
    rig, port = duck(tmp_path, 3)
    jaw = port.servos[46]
    jaw.true_position -= config.ARM_SIGNS[config.JAW] * -config.JAW_SHUT_DEG * 4096 / 360
    jaw.set("Present_Position", round(jaw.true_position))
    assert take(rig, 3, "hold") == 0, tail(rig)
    assert abs(math.degrees(rig.held.controller.hwi.jaw() if rig.held else 0.0)) < 1.0


def jaw_zero_off(rig, degrees, closed=False):
    """The program reads the jaw this much further shut than it stands. closed: and it lies closed on the pad, as the program reads it."""
    if closed:
        jaw = servo(rig, 46)
        jaw.true_position += config.ARM_SIGNS[config.JAW] * degrees * 4096 / 360
        jaw.set("Present_Position", round(jaw.true_position))
    data = json.loads(rig.config.read_text())
    data["arm_offsets"][config.JAW] = data["arm_offsets"].get(config.JAW, 0.0) + config.ARM_SIGNS[config.JAW] * math.radians(degrees)
    rig.config.write_text(json.dumps(data))


@pytest.mark.parametrize("off", [0.0, 0.7, 1.4])
def test_the_robot_does_not_park_with_the_cube_in_its_jaws(tmp_path, off):
    """On the cube the jaw stands 3.3 degrees open. Closed was once taken up to 3.0: a zero 0.4 degrees off was enough to park with it."""
    rig, _ = duck(tmp_path, 6)
    jaw_zero_off(rig, off)
    seen = []

    def parks(p):
        rig.held.lines.append("park")
        for _ in range(500):
            rig.held.cycle()
            seen.extend(rig.held.heard)
        seen.append(rig.held.machine.mode)
        raise KeyboardInterrupt
    rig.hands.answers["Is the cube in the gripper"] = parks
    assert take(rig, 6, "down", "pickups") == 1
    assert any("waiting for the jaw to close" in t for t in seen) and seen[-1] != "park", (seen, tail(rig))


def test_a_stop_with_the_weight_on_the_arm_says_to_take_it_off(tmp_path):
    rig, _ = duck(tmp_path, 3)
    rig.hands.answers["Does the weight hang free"] = "n"
    assert take(rig, 3, "voltage") == 1
    assert any("One hand under the arm, take the weight and its thread off the jaw with the other. " in t for t in rig.said[-3:]), tail(rig)
    (tmp_path / "again").mkdir()
    rig, _ = duck(tmp_path / "again", 3)
    rig.on_say["Walk is refused in the study"] = lambda r: (_ for _ in ()).throw(KeyboardInterrupt())
    assert take(rig, 3, "voltage", "modes") == 1
    assert not any("Take the weight" in t for t in rig.said[-3:]), tail(rig)


def test_what_the_program_says_of_a_leg_a_servo_or_the_battery_has_its_own_advice():
    from soduck.drive import what_to_do
    from soduck.modes import LEG_OFF
    for text, advice in (("something holds servo 23: left_knee, so the legs stay", "turn freely by hand"), ("neither foot switch reads a floor", "on both feet"),
                         ("servo 23: left_knee stands 12 deg off its goal. Take hold", "horn slips"), (LEG_OFF, "horn slips"),
                         ("no torque in servo 42: nothing moves until a restart", "let it cool"), ("the battery reads 7.1 V, and by stage 3's reading", "Charge"),
                         ("battery critical: the arm stops here, and then it parks", "Charge"), ("the feet are off their place: hold Y to park", "holds a leg joint"),
                         ("servo 41 (shoulder_pitch): torque off by itself (overload)", "let it cool"),
                         ("servo 23: torque off by itself. Take hold of the robot by its body", "Hold the robot by its body with one hand"),
                         ("no torque in servo 23: nothing moves until a restart", "Hold the robot by its body"),
                         ("no step test: 12.1 V at the servos, above 8.8 V: a 12 V supply harms 7.4 V servos. Switch it off now", "mains plug"), ("servo 41 does not answer", "plugs"),
                         ("the robot lies on its side: the arm and the legs stop", "as after any fall"), ("the arm stands 24 deg off its place for walking", "nothing touches the arm"),
                         ("no step test: 6.2 V at the servos, below 6.6 V", "check its plugs")):
        assert advice in what_to_do(text), text


def test_a_start_with_the_jaw_open_says_what_to_do(tmp_path):
    rig, _ = duck(tmp_path, 4)
    jaw_zero_off(rig, -3.0)
    assert take(rig, 4) == 1
    stopped(rig, 4, "close the jaw by hand first", "press its tips together", "take stage 2 again")


def test_a_jaw_that_does_not_move_is_found_as_the_arm_leaves_its_pad(tmp_path):
    rig, port = duck(tmp_path, 4)
    jaw = port.servos[46]
    jaw.true_position += config.ARM_SIGNS[config.JAW] * config.JAW_SHUT_DEG * 4096 / 360
    jaw.set("Present_Position", round(jaw.true_position))
    gives_way(jaw, 0.0)
    assert take(rig, 4) == 1
    stopped(rig, 4, "the jaw closes: not done")


def test_the_arm_may_trail_its_goal_as_it_arrives_with_the_weight(tmp_path):
    """100 g pull the arm some 4 degrees behind on the way back. The stage once looked at the first moment of rest and stopped a sound robot there."""
    rig, port = duck(tmp_path, 3)
    rig.hands.answers["Let the weight hang"] = lambda p: setattr(p.world, "payload", 0.1)
    rig.hands.answers["Take the weight and its thread off"] = lambda p: setattr(p.world, "payload", 0.0)
    assert take(rig, 3, "voltage") == 0, tail(rig)


def test_a_weight_that_is_too_heavy_is_named(tmp_path):
    rig, port = duck(tmp_path, 3)
    rig.hands.answers["Let the weight hang"] = lambda p: setattr(p.world, "payload", 0.3)
    assert take(rig, 3, "voltage") == 1
    stopped(rig, 3, "servo 44 (wrist_flex): ", "weigh what hangs on the jaw")


def test_a_dead_foot_switch_at_the_setting_down_is_named(tmp_path):
    rig, _ = duck(tmp_path, 4)
    soles = rig.soles_seen
    rig.soles_seen = lambda: (False, soles()[1])
    assert take(rig, 4, "template", "set_down") == 1
    stopped(rig, 4, "both foot switches are closed: no (the left foot's open)", "it is its switch")


@pytest.mark.parametrize("ohm, sound", [(0.12, True), (0.2, True), (0.45, False)])
def test_the_batterys_resistance_is_read_as_the_arm_lifts(tmp_path, ohm, sound):
    """The arm rests in its heaviest posture on its gears' friction, and draws a third there of what it does as it sets off back. Read at rest,
    a sound battery stopped the stage: the arm drew too little to say anything."""
    rig, _ = duck(tmp_path, 3)
    battery_of(rig, ohm, gears=stage_arm.friction_nm)
    assert take(rig, 3, "voltage") == (0 if sound else 1), tail(rig)
    assert json.loads((rig.folder / "battery.json").read_text())["walks_from_v"] == pytest.approx(max(7.0, 6.2 + stage_robot.PEAK_A * ohm), abs=0.4)


def test_a_foot_switch_that_reads_closed_for_one_cycle_is_no_foot(tmp_path):
    """118 motions are 150,000 cycles. The stage stopped at the first of them in which the wire picked something up."""
    rig, _ = duck(tmp_path, 3)
    step, left = rig.sim.step, [40]

    def picks_up(dt):
        step(dt)
        if rig.held is not None and rig.held.machine.mode == "moving" and left[0] >= 0:
            left[0] -= 1
            rig.body.feet = (left[0] == 0, False)
    rig.sim.step = picks_up
    assert take(rig, 3, "study") == 0, tail(rig)
    assert left[0] < 0


def test_a_gamepad_that_falls_asleep_over_the_weights_question_costs_nothing(tmp_path):
    """The battery is read from the moment the arm sets off back, and it sets off when the gamepad is there again."""
    rig, _ = duck(tmp_path, 3)
    asleep, step = [], rig.sim.step

    def sleeps(p):
        rig.pad_gone = True
        rig.held.run(3.0)
        return "y"

    def wakes(dt):
        step(dt)
        if asleep and rig.pad_gone and rig.now - asleep[0] > 105:
            rig.pad_gone = False
            rig.body.presses += [(None, {}, 1.0), ("A", {}, 0.2)]
    rig.sim.step = wakes
    rig.hands.answers = {"Does the weight hang free": sleeps} | rig.hands.answers
    rig.on_say["The gamepad's link is lost"] = lambda r: asleep.append(r.now)
    assert take(rig, 3, "voltage") == 0, tail(rig)
    assert asleep


def test_a_gamepad_that_slept_before_the_robot_is_put_away_is_woken(tmp_path):
    rig, _ = duck(tmp_path, 3)
    asleep = []

    def sleeps(r):
        asleep.append(1)
        r.pad_gone = True

    def wake(r):
        r.pad_gone = False
        r.body.presses += [("A", {}, 0.1), (None, {}, 0.5), ("Y", {}, 1.3)]
    rig.on_say["hold Y until"] = sleeps
    rig.on_say["The gamepad's link is lost"] = wake
    assert take(rig, 3, "off") == 0, tail(rig)
    assert asleep


def test_the_batterys_own_discharge_is_not_its_sag(tmp_path):
    rig, _ = duck(tmp_path, 3)
    rig.hands.answers["Tie the thread"] = lambda p: sag(rig, 74, config.ALL_IDS.values())        # 0.4 V lower than when the stage began
    assert take(rig, 3, "voltage") == 0, tail(rig)


def test_postures_reached_are_not_taken_again_and_the_gamepad_is_kept_awake(tmp_path, monkeypatch):
    monkeypatch.setattr(stage_robot, "PAD_AWAKE_S", 5.0)
    rig, _ = duck(tmp_path, 3, targets=("20", "29", "19"))
    when(rig, "study 29: the legs", lambda q: setattr(q, "pad_gone", True))
    names = [n for n in LOADED[0]["study"].targets if n in rig.targets]
    assert take(rig, 3, "study") == 1
    stopped(rig, 3, "link lost")
    first = [n for n in names if any(f"study {n}: the legs" in t for t in rig.said)]
    rig.said.clear()
    rig.pad_gone, rig.body.feet = False, (True, True)
    for s in rig.sim.servos.values():
        s.power_cycle()
    port_at_start(rig)
    assert take(rig, 3, "study") == 0, tail(rig)
    again = [n for n in names if any(f"study {n}: the legs" in t for t in rig.said)]
    assert set(first) | set(again) == set(names) and len(set(first) & set(again)) == 1            # only the one it stopped at
    assert any("Press LB on the gamepad" in t for t in rig.hands.asked)


def sags_with_the_load(rig, volts):
    step = rig.sim.step

    def under_load(dt):
        step(dt)
        if rig.held is not None and rig.held.machine.mode == "moving":
            sag(rig, volts, config.ALL_IDS.values())
        elif rig.held is not None and abs(rig.held.machine.hold - rig.held.machine.hub).max() < 0.01:      # at the hub it comes back
            sag(rig, 78, config.ALL_IDS.values())
    rig.sim.step = under_load


def slow_at(call):
    """A policy that takes 16 ms at that one call, not at the last."""
    calls = []
    return lambda: calls.append(1) or stage.time.sleep(0.016 if len(calls) == call else 0.0)


def battery_of(rig, ohm, seed=0, falls=0.0, gears=None):
    """What each servo reads of a battery with this resistance: its own few hundredths off, in steps of 0.1 V, while the arm draws what its currents and loads say. falls: V a second, by itself.
    gears: the arm's friction. Without any its servos carry all of its weight at rest too."""
    rig.sim.world.gears = gears
    step, rnd = rig.sim.step, random.Random(seed)
    off, began = {i: rnd.uniform(-0.05, 0.05) for i in config.ALL_IDS.values()}, rig.now

    def under_load(dt):
        step(dt)
        row = rig.held.rows[-1] if rig.held is not None and rig.held.rows else {}
        amps = stage_robot.AMP * sum(min(row["current_raw"].get(i, 0) & 0x7FFF, 1000) * abs(row["load"].get(i, 0)) / 1000 for i in config.ARM_IDS.values()) if row.get("load") else 0.0
        for i in off:
            servo(rig, i).set("Present_Voltage", round(10 * (7.9 - ohm * amps - falls * (rig.now - began) + off[i] + rnd.gauss(0, 0.03))))
    rig.sim.step = under_load


def port_at_start(rig):
    """A person puts the arm back on its pad and the feet on the blocks."""
    for fresh in robot_servos(LOADED[0]):
        s = servo(rig, fresh.id)
        s.true_position = fresh.true_position
        s.set("Present_Position", int(fresh.true_position))


def servo(rig, i):
    return rig.sim.servos[i]


def when(rig, words, act):
    """Do `act` when the stage first says these words."""
    done = []

    def once(r):
        if not done:
            done.append(1)
            act(r)
    rig.on_say[words] = once


def once_parked(rig, act):
    """Do `act` a moment after the arm has come to lie on its pad from its hub."""
    step, seen = rig.sim.step, [0, 0]

    def watching(dt):
        step(dt)
        m = rig.held.machine if rig.held is not None else None
        seen[0] = max(seen[0], int(m is not None and m.mode == "walk"))
        if seen[0] and m is not None and m.mode == "park" and seen[1] < 5 and rig.held.at_pad():
            seen[1] += 1
            if seen[1] == 5:
                act()
    rig.sim.step = watching


def sag(rig, volts=72, ids=tuple(config.ARM_IDS.values())):
    for i in ids:
        servo(rig, i).set("Present_Voltage", volts)


def leg(rig, name):
    return servo(rig, config.LEG_IDS[name])


def short_of(rig, target, stance="study", by_deg=1.1):
    """The arm's first joint is stopped so far before that posture: less than the watch of what holds the arm back acts on (1.2 degrees)."""
    end = LOADED[0][stance].library[f"hub_to_{target}"].postures[-1][10]
    stops_short(servo(rig, 40), 2048 + end * 4096 / (2 * math.pi), by_deg)


def on_the_way_to(rig, target, act, from_s=0.5):
    """Do `act` once, when the arm is on its way to that posture, so far into the motion."""
    step, done = rig.sim.step, []

    def stepped(dt):
        step(dt)
        m = rig.held.machine if rig.held is not None else None
        if m is not None and not done and m.mode == "moving" and m.player.motion is m.library.get(f"hub_to_{target}") and m.player.t > from_s:
            done.append(1)
            act(rig)
    rig.sim.step = stepped


def takes_any_feet(rig):
    rig.controller.feet_tolerance = {"study": (0.0, 0.0), "walking": (100.0, 60.0)}


def takes_any_jaw(rig):
    rig.controller.machine.jaw_open = 0.0


def last_try(rig, act):
    """The robot is set down with a foot in the air until the stage asks for the last time: then act()."""
    n = []
    return {"Set the robot down on the floor template": lambda p: None, "Lift the robot once more": lambda p: (n.append(1), act() if len(n) == 2 else None)[1] and None}


def opens(rig, feet, cycles=10, tilt=None):
    """These foot switches for so many cycles of the next motion, the trunk leaning so meanwhile."""
    step, left, was = rig.sim.step, [cycles], rig.body.tilt
    tilt = was if tilt is None else tilt

    def stepped(dt):
        if left[0] >= 0:
            rig.body.feet, rig.body.tilt = (feet, tilt) if left[0] else ((True, True), was)
            left[0] -= 1
        step(dt)
    rig.sim.step = stepped


def up_and_down_again(rig):
    for feet, cycles in (((False, False), 50), ((True, True), 50)):
        rig.body.feet = feet
        for _ in range(cycles):
            rig.held.cycle()


def flickers(rig):
    """A loose plug: the left foot's switch reads closed for one cycle in three."""
    n = []

    class Loose(tuple):
        def __iter__(self):
            n.append(1)
            return iter((len(n) % 3 == 0, True))
    rig.body.feet = Loose((False, True))


def walks_at_once(rig):
    """A program that leaves its pause by itself as soon as it is in Walk."""
    machine, seen = rig.controller.machine, []
    cycle = machine.cycle

    def cycled(*args):
        out = cycle(*args)
        if machine.mode == "walk" and not seen:
            seen.append(1)
            machine.paused = machine.held = False
        return out
    machine.cycle = cycled


STAGE_3 = [
    ("a leg gives way as the servos take hold", ("hold",), lambda r: when(r, "started in Park", lambda q: gives_way(leg(q, "left_knee"), 7.0)), ("the legs hold their posture within",)),
    ("a finger in a leg joint as the legs go to their stance", ("hold",), lambda r: when(r, "both feet hang free: yes", lambda q: gives_way(leg(q, "left_knee"), 7.0)),
     ("something holds servo 23", "If something of yours is caught there, press the stop",)),
    ("a leg gives way as the feet hang", ("hold",), lambda r: when(r, "the legs stand at their stance", lambda q: gives_way(leg(q, "left_knee"), 7.0)), ("hanging, the legs hold their stance within",)),
    ("a foot touches during a reach", ("study",), lambda r: when(r, "study 20: the legs", lambda q: setattr(q.body, "feet", (True, False))), ("study 20: the feet touched nothing",)),
    ("the arm held short of a posture", ("study",), lambda r: when(r, "The stored postures, the study", lambda q: short_of(q, "20")), ("study 20: the arm off its target",)),
    ("a leg gives way during a reach", ("study",), lambda r: on_the_way_to(r, "20", lambda q: gives_way(leg(q, "left_knee"), -5.6)), ("left_knee stands", "horn slips")),
    ("a leg gives way a little during a reach", ("study",), lambda r: on_the_way_to(r, "20", lambda q: gives_way(leg(q, "left_knee"), -1.5)), ("study 20: the legs off theirs",)),
    ("no stored posture", ("study",), lambda r: setattr(r, "targets", ()), ("every stored posture of the study stance was reached", "0")),
    ("nothing recorded", ("delays",), lambda r: None, ("each arm joint's delay is measured", "shoulder_yaw")),
    ("feet anywhere are the walking stance", ("modes",), lambda r: when(r, "Walk, Arm and Park", takes_any_feet), ("Walk is refused in the study's stance",)),
    ("a closed jaw is an open one", ("modes",), lambda r: when(r, "Walk is refused in the study's stance: yes", takes_any_jaw), ("Walk is refused with the jaw closed",)),
    ("Walk begins to walk", ("modes",), lambda r: when(r, "   . Walk mode, paused", lambda q: (setattr(q.body, "feet", (True, False)), q.body.presses.append(("A", {}, 0.1)))), ("Walk starts paused",)),
    ("the arm held short of its hub after Walk", ("modes",), lambda r: when(r, "Walk starts paused", lambda q: gives_way(servo(q, 40), 1.5)), ("Arm after Walk: the arm off its hub",)),
    ("the arm slides off its pad", ("modes",), lambda r: once_parked(r, lambda: gives_way(servo(r, 40), 3.0)), ("parked on the pad",)),
    ("a leg sags while the arm is parked", ("modes",), lambda r: when(r, "parked on the pad: yes", lambda q: gives_way(leg(q, "left_knee"), 3.0)), ("back at the hub",)),
    ("B never held", ("off",), lambda r: r.on_say.pop("Hold B until"), ("holding B switches the robot off",)),
    ("stop does not cut", ("stop",), lambda r: r.hands.answers.update({"Press the stop.": lambda p: None}), ("stop cuts all",)),
    ("a silent servo", ("stop",), lambda r: r.hands.answers.update({"Release the stop": lambda p: (switch(p, True), setattr(p.servos[13], "mute", True))}), ("all seventeen", "13")),
    ("an old head servo", ("stop",), lambda r: r.sim.servos.update({31: __import__("soduck.simbus").simbus.SimServo(31)}), ("old head",)),
    ("a servo that reads another voltage", ("stop",), lambda r: servo(r, 22).set("Present_Voltage", 85), ("voltage readings agree", "22")),
    ("a battery not charged", ("stop",), lambda r: sag(r, 68, config.ALL_IDS.values()), ("the battery",)),
    ("a foot switch that closes for a moment only", ("soles",), lambda r: r.on_say.update({"Press down lightly on both feet": flickers}), ("foot switch",)),
    ("a foot switch open", ("soles",), lambda r: r.on_say.pop("Press down lightly on both feet"), ("foot switch",)),
    ("the belly comes off the plate in a reach", ("soles", "study"), lambda r: on_the_way_to(r, "20", lambda q: setattr(q.body, "tilt", 9.0)), ("study 20: the trunk leaned on its stand by", "press the stop")),
    ("the trunk not on its stand", ("soles",), lambda r: setattr(r.body, "tilt", 8.0), ("leans",)),
    ("missed answers", ("bus",), lambda r: r.on_say.update({"two minutes": lambda q: setattr(servo(q, 45), "mute", True)}), ("missed two answers running", "45")),
    ("answers missed now and then", ("bus",), lambda r: (setattr(r, "probe_s", 0.4), misses(r, 45, 3)), ("loops with a missed answer, from [45]", "at most 1 wanted")),
    ("two arm servos that hear late", ("study", "walking", "delays"), lambda r: (setattr(r, "targets", ("20", "66")), [slow_to_hear(servo(r, i), 8) for i in (42, 44)]), ("the latest arm joint", "at most 80 wanted")),
    ("a loop that is slow once in a while", ("bus",), lambda r: (setattr(r, "probe_s", 0.4), setattr(r, "infer", lambda: slow_at(3))), ("the loop, 99th percentile",)),
    ("a slow loop", ("bus",), lambda r: setattr(r, "infer", lambda: lambda: __import__("time").sleep(0.016)), ("the loop",)),
    ("a block left under a foot", ("study",), lambda r: setattr(r.body, "feet", (True, True)) or r.hands.answers.update({"Pull both blocks": lambda p: None}), ("both feet hang free",)),
    ("the weight not hung on", ("voltage",), lambda r: r.hands.answers.update({"Does the weight hang free": "n"}), ("weight hang free", "says nothing of the lead")),
    ("a sagging lead", ("voltage",), lambda r: r.hands.answers.update({"Let the weight hang": lambda p: sag(r)}), ("drop along the arm",)),
    ("an arm that draws next to nothing", ("voltage",), lambda r: setattr(r.sim.world, "load_scale", 0.001), ("the arm draws from the battery", "at least 0.15 wanted")),
    ("a sagging battery", ("voltage",), lambda r: r.hands.answers.update({"Let the weight hang": lambda p: sags_with_the_load(r, 73)}), ("battery sags",)),
    ("a battery that holds the arm and no walk", ("voltage",), lambda r: battery_of(r, 2.1 / stage_robot.PEAK_A),
     ("so a walk needs a battery of", "at most 8.1 wanted", "too weak for a walk")),
    ("a flat battery", ("study",), lambda r: when(r, "study 20", lambda q: [s.set("Present_Voltage", 63) for s in q.sim.servos.values()]), ("battery critical",)),
    ("the IMU freezes", ("study",), lambda r: when(r, "study 20", lambda q: setattr(q.body, "imu", lambda: [0.0, 0.0, 0.0, 0.0, 0.0, 9.8])), ("IMU",)),
    ("the shutdown leaves a servo on", ("off",), lambda r: when(r, "until everything lets go", lambda q: setattr(servo(q, 43), "write_bytes", lambda a, d: 0)), ("torque is off all",)),
    ("the gamepad goes while the arm moves", ("study",), lambda r: r.hands.answers.update({"comes off its pad": lambda p: setattr(r, "pad_gone", True)}), ("link lost",)),
    ("no gamepad", ("off",), lambda r: setattr(r, "pad_there", False), ("gamepad is connected",)),
    ("torque on as the power comes", ("stop",), lambda r: r.hands.answers.update({"Release the stop": lambda p: (switch(p, True), p.servos[44].set("Torque_Enable", 1))}), ("no torque after power-on",)),
    ("a servo that does not come back", ("stop",), lambda r: r.hands.answers.update({"Release it again": lambda p: (switch(p, True), setattr(p.servos[21], "mute", True))}), ("all seventeen answer again",)),
    ("a leg setting that is not taken", ("legs",), lambda r: setattr(servo(r, 13), "write_bytes", lambda a, d: 0), ("return delay is 0",)),
    ("a delay longer than the walking simulation's", ("study", "walking", "delays"), lambda r: (cleared(r, delay_ms_max=30), [slow_to_hear(v, 3) for v in r.sim.servos.values()]), ("the loop's delay", "at most 30 wanted")),
    ("Y never held", ("off",), lambda r: r.on_say.pop("hold Y until"), ("holding Y parks the arm",)),
    ("a joint that does not come home to the pad", ("off",), lambda r: when(r, "the gamepad is connected", lambda q: stops_short(servo(q, 42), q.held.controller.hwi._arm_steps("forearm_pitch", LOADED[0]["study"].park[12]), 4.0)),
     ("the arm lies as its pad has it", "lay it back by hand")),
]


@pytest.mark.parametrize("keys, change, words", [pytest.param(*c[1:], id=c[0]) for c in STAGE_3])
def test_stage_3_stops(tmp_path, keys, change, words):
    rig, _ = duck(tmp_path, 3)
    change(rig)
    assert take(rig, 3, *keys) == 1
    stopped(rig, 3, *words)


def test_after_a_stop_for_late_servos_the_postures_are_recorded_anew(tmp_path):
    """The delays are judged on recordings. Those from before the repair said the same at every try: the stage could never pass."""
    keys = ("study", "walking", "delays")
    rig, _ = duck(tmp_path, 3)
    dict((c[0], c[2]) for c in STAGE_3)["two arm servos that hear late"](rig)
    assert take(rig, 3, *keys) == 1
    stopped(rig, 3, "the latest arm joint")
    assert not {"study", "walking"} & set(rig.progress.steps(3)) and not rig.progress.parts(3)
    rig, _ = duck(tmp_path, 3)                                                # put right, and with one posture fewer than before
    assert take(rig, 3, *keys) == 0, tail(rig)
    assert [p.name for p in sorted(rig.folder.glob("study_*.gz"))] == ["study_20.jsonl.gz"]


@pytest.mark.parametrize("before", ["Release the stop", "Release it again"])
def test_the_servos_get_no_power_while_the_sellers_program_runs(tmp_path, before):
    """It can have started after stage.sh looked for it: two programs on one bus."""
    rig, port = duck(tmp_path, 3)
    rig.old_program = lambda: before == "Release the stop" or any("Press the stop." in t for t in rig.hands.asked)
    assert take(rig, 3, "stop") == 1
    stopped(rig, 3, "the seller's program does not run")
    assert not any(before in t for t in rig.hands.asked)


def test_a_robot_set_down_badly_is_set_down_once_more(tmp_path):
    """In place, with the servos holding: a stop would put it back on its stand and start the stage anew."""
    rig, _ = duck(tmp_path, 4)
    down, tries = rig.hands.answers["Set the robot down on the floor template"], []
    rig.hands.answers["Set the robot down on the floor template"] = lambda p: None
    rig.hands.answers["Lift the robot once more"] = lambda p: (tries.append(1), down(p))[1]
    assert take(rig, 4, "down") == 0, tail(rig)
    assert len(tries) == 1


def test_a_reach_the_battery_refuses_is_no_posture_reached(tmp_path):
    """At rest at the hub the arm looks as it does at a target: on its goal, in Arm mode, nothing waiting."""
    rig, _ = duck(tmp_path, 3, targets=("20", "29"), volts=72)
    when(rig, "study 20: the legs", lambda r: sag(r, 69, config.ALL_IDS.values()))
    assert take(rig, 3, "study") == 1, tail(rig)
    record = stopped(rig, 3, "motion to 29", "battery low")
    assert "Charge the battery" in record["do"]
    assert stage.Progress(rig.record, stage.program_digest()).parts(3) == ["study 20"]          # the one that was
    assert not any("every stored posture" in t for t in rig.said)


@pytest.mark.parametrize("silent, said", [(True, "did not set off"), (False, "that does nothing here and now")])
def test_a_reach_that_does_not_set_off_stops_whatever_the_program_says(tmp_path, silent, said):
    rig, _ = duck(tmp_path, 3)

    def deaf(r):
        r.held.machine._run = lambda *a, **k: False
        if silent:
            r.held.machine._answer = lambda *a: None
    when(rig, "The stored postures, the study", deaf)
    assert take(rig, 3, "study") == 1, tail(rig)
    stopped(rig, 3, "motion to 20", said)


def test_a_delay_without_the_walking_simulations_limit_is_only_noted(tmp_path):
    rig, _ = duck(tmp_path, 3)
    rig.gate_file = tmp_path / "none.json"
    assert take(rig, 3, "study", "walking", "delays") == 0, tail(rig)
    row = next(r for r in rig.verdict(3)[1]["readings"] if r["name"].startswith("the loop's delay"))
    assert "ok" not in row and math.isfinite(row["value"]), row


def test_the_loops_delay_is_told_from_a_servos_lag_and_its_friction(tmp_path):
    """The walking simulation's 60 ms were added to servos that lag by themselves. The whole lag, with the friction's in it, was held
    against them, and that stopped every sound robot at stage 3, for good (review of PR #115)."""
    sys.path.insert(0, str(Path(config.__file__).parents[1] / "tools"))
    import latency
    servo = ET.parse(Path(config.__file__).parents[2] / "collision/inputs/so101.xml").getroot().find(".//default[@class='sts3215']")
    assert latency.OWN_LAG_S == pytest.approx(float(servo.find("joint").get("damping")) / (config.ARM_GAINS["P_Coefficient"] * simbus.STIFFNESS_NM_RAD_PER_P), abs=5e-4)
    for friction, cycles in ((0.04, 0), (0.1, 3), (0.15, 5)):
        (tmp_path / str(cycles)).mkdir()
        rig, port = duck(tmp_path / str(cycles), 3, targets=("20", "66"), load={"friction": friction})
        for s in port.servos.values():
            slow_to_hear(s, cycles)
        rig.gate_file = tmp_path / "none.json"
        assert take(rig, 3, "study", "delays") == 0, tail(rig)
        found = json.loads((rig.folder / "delays.json").read_text())
        assert min(j["delay_ms"] for j in found["whole"].values() if j["goal_range_deg"] > 60) > 20 * cycles
        assert abs(stage_robot.loop_delay(found["later"]) - 20 * cycles) < 15, found["later"]
    good = {n: {"later_ms": 20.0, "rms_deg": 0.3} for n in config.ARM}
    assert stage_robot.loop_delay(good) == 20
    for unknown in ({}, dict(list(good.items())[:2]), good | dict.fromkeys(list(good)[:4], {"later_ms": 0.0, "rms_deg": 2.0})):
        assert math.isnan(stage_robot.loop_delay(unknown)), unknown


@pytest.mark.parametrize("behind_ms, stops", [(500.0, True), (120.0, False)])
def test_a_joint_too_slow_for_any_sound_servos_figure_stops_stage_3(tmp_path, monkeypatch, behind_ms, stops):
    """One that crawls goes unlike the servo that was fitted, so its fitted delay counts for nothing: it once left the comparison with a note only."""
    rig, _ = duck(tmp_path, 3)
    monkeypatch.syspath_prepend(str(Path(stage_robot.__file__).resolve().parents[1] / "tools"))
    import latency
    slow = "shoulder_pitch"
    monkeypatch.setattr(latency, "load", lambda path, keys: None)
    monkeypatch.setattr(latency, "analyse", lambda rows: {"joints": {n: {"goal_range_deg": 60.0, "delay_ms": behind_ms if n == slow else 90.0} for n in config.ARM}})
    monkeypatch.setattr(latency, "later", lambda recordings: list(recordings) and {n: {"later_ms": 30.0, "rms_deg": 2.7 if n == slow else 0.3} for n in config.ARM})
    (tmp := rig.record / "stage3").mkdir(parents=True, exist_ok=True)
    (tmp / "study_20.jsonl.gz").write_text("")
    assert take(rig, 3, "delays") == int(stops), tail(rig)
    if stops:
        stopped(rig, 3, "shoulder_pitch, which goes unlike a sound servo", "at most 80 wanted", "turn shoulder_pitch by hand")


def slow_to_hear(s, cycles):
    """The servo gets each goal so many cycles late."""
    heard, move = deque([s.get("Goal_Position")] * (cycles + 1), maxlen=cycles + 1), s.step

    def step(dt):
        now = s.get("Goal_Position")
        heard.append(now)
        s.set("Goal_Position", heard[0])
        move(dt)
        s.set("Goal_Position", now)
    s.step = step


# ------------------------------------------------------------------ stage 4
@pytest.mark.parametrize("board, side, stops", [(5.0, 0.0, False), (-7.0, 0.0, False), (12.0, 0.0, True), (0.0, 4.0, True)])
def test_a_turned_imu_board_is_told_from_a_trunk_that_leans(tmp_path, board, side, stops):
    """A board turned by 3.7 degrees about the vertical passes stage 1, and at the 55 degrees of posture 27 it read as a trunk that
    leans 3 degrees to one side, each time (review of PR #115). side: the trunk goes over by that much once the arm reaches out."""
    rig, _ = duck(tmp_path, 4, targets=("20", "27"))
    rig.body.board = board
    if side:
        when(rig, "study 20: the legs", lambda r: setattr(r.body, "side", side))
    code = take(rig, 4, "template", "set_down", "study")
    if not stops:
        assert code == 0, tail(rig)
        row = next(r for r in rig.verdict(4)[1]["readings"] if r["name"].startswith("the IMU's board"))
        assert abs(row["value"] - abs(board)) < 0.7 and abs(stage_robot.kept_board(rig) + board) < 0.7, row
        return
    assert code == 1
    stopped(rig, 4, "trunk leaned" if side else "the IMU's board reads as turned", "soles flat")


@pytest.mark.parametrize("told", [True, False])
def test_an_accelerometer_that_reads_gravity_too_large_is_no_lean(tmp_path, told):
    """0.9 m/s2 too much along its up axis passes stage 1. At posture 27, which leans the trunk by some 50 degrees, that read as four degrees of lean, and
    the stop named soles and leg servos."""
    rig, _ = duck(tmp_path, 4, targets=("20", "27"))
    plain = rig.body.imu
    rig.body.imu = lambda: [a + 0.9 * (k == 5) for k, a in enumerate(plain())]
    armprep.merge_config(rig.config, stage_3_up=[0.0, 0.0, 10.71 if told else 9.81])
    assert take(rig, 4, "template", "set_down", "study") == (0 if told else 1), tail(rig)
    assert told or "the trunk leaned by" in rig.said[-1]


@pytest.mark.parametrize("scale, tips", [(0.92, 6.0), (1.08, 0.0), (0.92, 0.0), (1.0, 6.0)])
def test_an_accelerometer_whose_scale_is_off_hides_no_robot_that_tips(tmp_path, scale, tips):
    """Its error taken for one of the up axis alone, a robot that tipped by 6 degrees in the far reach passed, and a sound one stopped. The stage breaker found it."""
    rig, _ = duck(tmp_path, 4, targets=("20", "27"))
    plain = rig.body.imu
    if tips:
        when(rig, "study 20: the legs", lambda r: setattr(r.body, "side", tips))
    rig.body.imu = lambda: [a * (scale if k > 2 else 1.0) for k, a in enumerate(plain())]
    armprep.merge_config(rig.config, stage_3_up=[0.0, 0.0, 9.81 * scale])
    assert take(rig, 4, "template", "set_down", "study") == (1 if tips else 0), tail(rig)


def test_what_real_servos_scatter_by_stops_nothing(tmp_path):
    """Three steps between the furthest of seventeen and the arm's: 7.4 V beside 7.1 is no fault, and whether it passed hung on how the computer rounds."""
    for arm, leg in ((74, 71), (79, 76), (83, 80), (84, 81), (75, 79)):
        (tmp_path / str(arm)).mkdir()
        rig, _ = duck(tmp_path / str(arm), 3)
        for i in config.ALL_IDS.values():
            servo(rig, i).set("Present_Voltage", leg if i == 22 else arm)
        assert take(rig, 3, "legs") == 0, (arm, leg, tail(rig))


def test_a_robot_that_tips_in_a_far_reach_is_no_turned_board(tmp_path):
    """The sole goes onto its edge as the trunk leans far, and comes back. Fitted to that reach the board seemed turned, and at a second
    try, whose fit began with it, 6 degrees passed. A stage breaker found it."""
    rig, port = duck(tmp_path, 4, targets=("20", "27"))
    plain = rig.body.imu

    def imu():
        lean = math.degrees(math.acos(min(1.0, rig.body.up()[2])))
        rig.body.side = 6.0 * max(0.0, lean - 10) / 45
        return plain()
    rig.body.imu = imu
    for _ in range(2):
        assert take(rig, 4, "template", "set_down", "study") == 1, tail(rig)
        stopped(rig, 4, "study 27: the trunk leaned")
        switch(port, False)
        port_at_start(rig)
        rig.body.feet, rig.on_floor, rig.held, rig._bus, rig.live = (True, True), None, None, None, False       # another process
    assert abs(stage_robot.kept_board(rig)) < 1


@pytest.mark.parametrize("number, prompt", [(4, "on Enter the legs change their stance"), (4, "back onto its stand"), (5, "back onto its stand")])
def test_open_foot_switches_alone_do_not_say_that_the_robot_hangs(tmp_path, number, prompt):
    """Their common wire comes off while the robot stands on the floor: on Enter its legs would let go (review of PR #115)."""
    rig, port = duck(tmp_path, number)
    cleared(rig)
    rig.hands.answers[prompt] = lambda p: setattr(rig.body, "feet", (False, False))
    assert take(rig, number) == 1, tail(rig)
    stopped(rig, number, "on its stand")
    assert any("was not seen to move" in t for t in rig.hands.asked)
    assert all(port.servos[i].get("Torque_Enable") for i in config.LEG_IDS.values())


def test_a_moved_foot_that_the_program_would_take_for_a_stance_stops(tmp_path):
    """Two ways to be fooled: a tolerance too wide, and the policy's own stopping place, which the program reads as the stance too."""
    for n, change in enumerate((lambda c: setattr(c, "feet_tolerance", {"study": (2.0, 1.0), "walking": (100.0, 60.0)}),
                                lambda c: setattr(c, "stands", {"walking": (tuple(c.hubs["walking"]), (100.0, 60.0))}))):
        (tmp_path / str(n)).mkdir()
        rig, _ = duck(tmp_path / str(n), 4)
        when(rig, "the feet read as the walking stance", lambda r: change(r.controller))
        assert take(rig, 4, "feet") == 1, tail(rig)
        stopped(rig, 4, "a step wide", "beyond the feet's tolerance")


def test_a_foot_turned_in_the_readings_is_in_no_stance_the_program_knows():
    """The program reads the walking stance in two places, at the hub and where the policy stops. Wherever the feet stand when they
    pass as that stance, and however the leg servos read, the turned joint has to take them out of both."""
    import numpy as np
    from soduck import arm as armlib
    sets, _, data = LOADED
    arm, hubs, rng = armlib.load_arm(), {name: s.hub[:10] for name, s in sets.items()}, np.random.default_rng(3)

    def read(legs):
        return armlib.stance_of(arm, legs, hubs, library.feet_tolerance(data), library.stands(data))
    for around in (hubs["walking"], library.stands(data)["walking"][0]):
        for spread, count in ((0.0, 1), (0.8, 100), (2.0, 100)):
            while count:
                legs = np.array(around) + np.radians(rng.uniform(-spread, spread, 10))
                if read(legs) == "walking":
                    count -= 1
                    turned = stage_robot.displaced(arm, legs, hubs["walking"])
                    assert [read(moved) for _, moved in turned] == [None, None]
                    before = armlib.feet_offset(arm, legs, hubs["walking"])                    # and further off, not back towards the place
                    after = [armlib.feet_offset(arm, moved, hubs["walking"])[measure] for measure, (_, moved) in enumerate(turned)]
                    assert after[0] > before[0] and after[1] > before[1]


def test_from_feet_off_their_place_the_arm_does_not_reach(tmp_path):
    """The foot is planted there, a leg joint more than the 5 degrees off its goal that a held leg may sag (controller.LEG_SAG_DEG)."""
    from soduck import arm as armlib
    from soduck import feetech as ft
    rig, port = duck(tmp_path, 4)

    def planted(rig, sheet):
        drive = stage_robot.onto_floor(rig, sheet, "walking")
        servo = port.servos[config.LEG_IDS["right_hip_yaw"]]
        step, there = servo.step, servo.true_position + 12.0 * ft.STEPS_PER_TURN / 360

        def held(dt):
            step(dt)
            servo.true_position = there
            servo.set("Present_Position", int(round(there)))
        servo.step = held
        drive.watching = False
        drive.run(2.0)
        c = drive.controller
        assert armlib.stance_of(c.arm, c.hwi.posture16()[:10], c.hubs, c.feet_tolerance, c.stands) is None
        before = c.hwi.posture16()[10:]
        drive.lines.append("go 20")
        drive.run(10.0)
        sheet.check("the arm stays", bool(abs(c.hwi.posture16()[10:] - before).max() < math.radians(1.0)))
    steps = [s for s in stage_robot.STAGES[4] if s.every and s.key == "stop"] + [stage.Step("planted", "a foot off its place", planted)]
    assert stage.run(4, steps, rig) == 0, tail(rig)


def test_the_moved_feet_are_read_as_the_program_reads_them(tmp_path, monkeypatch):
    from soduck import arm as armlib
    seen, real = [], armlib.stance_of
    rig, _ = duck(tmp_path, 4)
    monkeypatch.setattr(armlib, "stance_of", lambda *a: (seen.append(a[4] if len(a) > 4 else None), real(*a))[1])
    assert take(rig, 4, "feet") == 0, tail(rig)
    assert seen and all(stands == library.stands(LOADED[2]) for stands in seen)



def test_the_moved_feet_start_from_where_the_robots_feet_are(tmp_path):
    """The step reads the legs. Feet that already stand off their place are no proof that a moved one is refused."""
    rig, _ = duck(tmp_path, 4)
    assert take(rig, 4, "feet") == 0, tail(rig)
    assert any("the feet read as the walking stance" in t for t in rig.said)
    (tmp_path / "again").mkdir()
    rig, _ = duck(tmp_path / "again", 4)

    def turned(r):
        read = r.controller.hwi.posture16

        def posture16():
            out = read()
            if out is not None:
                out = out.copy()
                out[config.STUDY_LEGS.index("right_hip_yaw")] += math.radians(8.0)
            return out
        r.controller.hwi.posture16 = posture16
    set_down = []                                        # in the study's stance, then in the walking one: from then on
    rig.on_say["and turned by"] = lambda r: (set_down.append(1), len(set_down) == 2 and turned(r))
    assert take(rig, 4, "feet") == 1, tail(rig)
    stopped(rig, 4, "the feet read as the walking stance")


@pytest.mark.parametrize("off", [{"right_hip_yaw": -3.5}, {"right_hip_yaw": 3.5}, {"left_hip_yaw": -3.5, "right_hip_yaw": -0.1},
                                 {"left_hip_yaw": 3.5, "right_hip_yaw": 0.1}], ids=str)
def test_feet_that_stand_a_little_turned_are_not_turned_back_by_the_step(tmp_path, off):
    """Inside the tolerance the stage accepts them. A turn added the other way would bring the foot nearer to its place."""
    rig, _ = duck(tmp_path, 4)

    def turned(r):
        read = r.controller.hwi.posture16

        def posture16():
            out = read()
            if out is not None:
                out = out.copy()
                for joint, degrees in off.items():
                    out[config.STUDY_LEGS.index(joint)] += math.radians(degrees)
            return out
        r.controller.hwi.posture16 = posture16
    set_down = []
    rig.on_say["and turned by"] = lambda r: (set_down.append(1), len(set_down) == 2 and turned(r))
    assert take(rig, 4, "feet") == 0, tail(rig)


def test_stage_4_passes(tmp_path):
    rig, port = duck(tmp_path, 4, targets=("20", "27", "43"))           # 27 and 43 lean the trunk by 55 and 36 degrees, as stored
    assert take(rig, 4) == 0, tail(rig)
    assert rig.verdict(4)[0].startswith("PASS: stage 4")
    asked_for(rig, "Open the mat", *TAKES_HOLD[:2], "Lift the robot by its sides, high up", TAKES_HOLD[2], "set it on its stand", "off the stand, the tail first. Keep one of your own feet on the stand's board", *LETS_GO)
    assert any("Set it down on the floor" in t and "off the stand, the tail first" in t for t in rig.hands.asked)
    assert not any(s.get("Torque_Enable") for s in port.servos.values())


@pytest.mark.parametrize("change, words", [
    pytest.param(lambda r: r.hands.answers.update({"Hold a ruler": "n"}), ("100.5 mm", "Print the A3 sheet again"), id="the sheet's scale"),
    pytest.param(lambda r: r.hands.answers.update({"Set the robot down on the floor template": lambda p: None}), ("foot switches are closed",), id="a foot in the air"),
    pytest.param(lambda r: r.hands.answers.update({"Is each sole inside": "n"}), ("inside its outline",), id="a sole outside"),
    pytest.param(lambda r: r.hands.answers.update({"Set the robot down on the floor template": lambda p: (setattr(r.body, "feet", (True, True)), gives_way(leg(r, "left_hip_roll"), 1.5))}),
                 ("the feet from their stored places", "left_hip_roll stands 1.5 deg off"), id="the feet a little apart"),
    pytest.param(lambda r: r.hands.answers.update(last_try(r, lambda: (setattr(r.body, "feet", (True, True)), gives_way(leg(r, "right_hip_yaw"), 1.3)))),
                 ("and turned by",), id="a foot a little turned"),
    pytest.param(lambda r: r.hands.answers.update({"Push the blocks under its feet": lambda p: ignores_writes(p.servos[43])}),
                 ("the torque is off all seventeen", "[43]"), id="the shutdown leaves a servo on"),
    pytest.param(lambda r: r.hands.answers.update({"Push the blocks under its feet": lambda p: when(r, "torque off with the finger", lambda q: setattr(servo(q, 43), "mute", True))}),
                 ("servo 43",), id="a servo goes silent as the torque goes"),
    pytest.param(lambda r: r.hands.answers.update({"on Enter the legs change their stance": lambda p: None}), ("on its stand for the change of stance", "nothing touches the soles"), id="Enter without putting it on the stand for the other stance"),
    pytest.param(lambda r: r.hands.answers.update({"back onto its stand": lambda p: None}), ("back on its stand", "standing on the floor, it would fall"), id="Enter without lifting it"),
    pytest.param(lambda r: r.hands.answers.update({"back onto its stand": lambda p: up_and_down_again(r)}), ("back on its stand",), id="lifted, and set down on the floor again"),
    pytest.param(lambda r: r.hands.answers.update({"back onto its stand": lambda p: setattr(r.body, "feet", (False, True))}), ("back on its stand",), id="one foot still on the floor"),
    pytest.param(lambda r: when(r, "study 20: the legs", lambda q: setattr(q.body, "feet", (True, False))), ("the right foot's switch open for",), id="a foot's switch opens and stays so"),
    pytest.param(lambda r: when(r, "study 20: the legs", lambda q: opens(q, (True, False), cycles=30, tilt=2.6)), ("sole off the floor",), id="a sole opens as the robot tips"),
    pytest.param(lambda r: when(r, "study 20: the legs", lambda q: opens(q, (False, False))), ("sole off the floor",), id="both soles open"),
    pytest.param(lambda r: when(r, "study 20: the legs", lambda q: setattr(q.body, "tilt", 6.0)), ("trunk leaned",), id="it leans"),
    pytest.param(lambda r: when(r, "study 20: the legs", lambda q: setattr(q.body, "tilt", 50.0)), ("fallen", "After any fall"), id="it falls")])
def test_stage_4_stops(tmp_path, change, words):
    rig, _ = duck(tmp_path, 4)
    change(rig)
    assert take(rig, 4) == 1
    stopped(rig, 4, *words)
    assert any("Then lift the robot by its sides" in t for t in rig.said) or "100.5 mm" in words[0]    # there nothing had torque yet


@pytest.mark.parametrize("frees_itself", [False, True])
def test_a_switch_that_sticks_closed_costs_the_reaches_that_it_was_blind_for(tmp_path, frees_itself):
    """The stage named no switch, and the reaches counted: with the switch mended the same command passed, over a foot that had been off the floor."""
    rig, port = duck(tmp_path, 4, targets=("20",))
    starts, seen, stuck = {i: s.true_position for i, s in port.servos.items()}, rig.soles_seen, []
    rig.soles_seen = lambda: (bool(stuck) or seen()[0], seen()[1])
    when(rig, "study 20: the legs", lambda r: stuck.append(1))
    if frees_itself:                                     # as the robot is lifted once more
        rig.hands.answers = {"Both feet did not hang free": lambda p: stuck.clear() or "y", "Was something under that sole": "n", **rig.hands.answers}
    assert take(rig, 4) == 1
    stopped(rig, 4, "the left foot's switch reads closed with that foot in the air", "is measured again")
    assert "study" not in rig.progress.steps(4) and not rig.progress.parts(4)
    assert frees_itself == any("Was something under that sole" in t for t in rig.hands.asked)
    stuck.clear()
    switch(port, False)
    rig.held, rig.on_floor, rig.body.feet = None, None, (True, True)
    for i, s in port.servos.items():
        s.true_position = starts[i]
    rig.said.clear()
    assert take(rig, 4) == 0 and any("study 20: the arm off its target" in t for t in rig.said), tail(rig)


def test_a_block_that_was_under_a_sole_costs_nothing(tmp_path):
    rig, _ = duck(tmp_path, 4, targets=("20",))
    seen, touches = rig.soles_seen, []
    rig.soles_seen = lambda: (bool(touches) or seen()[0], seen()[1])
    when(rig, "study 20: the legs", lambda r: touches.append(1))
    rig.hands.answers = {"Both feet did not hang free": lambda p: touches.clear() or "y", "Was something under that sole": "y", **rig.hands.answers}
    assert take(rig, 4) == 0 and any("Was something under that sole" in t for t in rig.hands.asked), tail(rig)


@pytest.mark.parametrize("tries, passes", [(1, True), (3, False)])
def test_a_robot_that_sits_crooked_on_its_stand_keeps_its_torque(tmp_path, tries, passes):
    """A y to "does its belly lie on the plate", and it slid off as everything let go, with the mark of the floor already gone."""
    rig, port = duck(tmp_path, 4, targets=("20",))
    armprep.merge_config(rig.config, stage_3_up=[0.0, 0.0, 9.81])
    down, asked = rig.hands.answers["back onto its stand"], []

    def crooked(p):
        asked.append(sum(s.get("Torque_Enable") for s in p.servos.values()))
        down(p)
        rig.body.tilt = 15.0 if len(asked) <= tries else 0.0
        return "y"
    rig.hands.answers["back onto its stand"] = rig.hands.answers["It leans otherwise than"] = crooked
    assert take(rig, 4) == (0 if passes else 1), tail(rig)
    assert all(n == 17 for n in asked) and len(asked) == (2 if passes else 3)
    if not passes:
        stopped(rig, 4, "back on its stand")


@pytest.mark.parametrize("lies, fell", [(85.0, True), (45.0, False)])
def test_a_fall_that_ends_after_the_stop_was_pressed_is_seen(tmp_path, lies, fell):
    """Pressed as it tipped over, at a few degrees: the stage ended in that moment, and a y to the next command's question cleared the robot. 45: carried nose down to its stand."""
    rig, port = duck(tmp_path, 4, targets=("20",))
    armprep.merge_config(rig.config, stage_3_up=[0.0, 0.0, 9.81])
    when(rig, "study 20: the legs", lambda q: (switch(q.sim, False), setattr(q.body, "tilt", 4.0), setattr(q, "tips", lies)))
    plain = rig.body.imu

    def imu():
        if getattr(rig, "tips", None):
            rig.body.tilt = min(rig.tips, rig.body.tilt + 2.0)
        return plain()
    rig.body.imu = imu
    assert take(rig, 4) == 1
    kept = stage.Progress(rig.record, stage.program_digest())
    last, record = rig.verdict(4)
    assert "no servo answers" in record["what"] and (kept.fell() == 4) == fell and (kept.floor() == 4) == (not fell), (record["what"], kept.data)
    assert ("After any fall" in record["do"]) == fell


def test_a_robot_that_was_picked_up_again_at_once_has_fallen_all_the_same(tmp_path):
    """Whoever sees it lie there takes it up within two seconds: only the last half second of three was judged."""
    rig, port = duck(tmp_path, 4, targets=("20",))
    armprep.merge_config(rig.config, stage_3_up=[0.0, 0.0, 9.81])
    when(rig, "study 20: the legs", lambda q: (switch(q.sim, False), setattr(q.body, "tilt", 4.0), setattr(q, "tips", 85.0)))
    tipping(rig, 100)
    assert take(rig, 4) == 1
    assert stage.Progress(rig.record, stage.program_digest()).fell() == 4, tail(rig)[-600:]


def test_a_robot_that_goes_over_and_whose_arm_is_held_as_it_lands_has_fallen(tmp_path):
    """Its STOP was the arm's, "held back from its target", or that it lies on its side: put upright again, the same command went on to its PASS with nobody asking about the fall."""
    rig, _ = duck(tmp_path, 3, targets=("20",))
    tipping(rig)

    def go(port):
        port.tips = 85.0
        arm = servo(port, 41)
        was, step = arm.true_position, arm.step

        def held(dt):
            step(dt)
            arm.true_position = was
            arm.set("Present_Position", round(was))
        arm.step = held
    on_the_way_to(rig, "20", go)
    assert take(rig, 3, "soles", "study") == 1
    assert stage.Progress(rig.record, stage.program_digest()).fell() == 3
    record = rig.verdict(3)[1]
    assert "lies on its side" in record["what"] and record["what"].endswith("; and the robot fell") and record["do"].startswith(stage.FELL), record


def test_after_the_stop_the_look_at_the_trunk_moves_nothing_and_starts_nothing(tmp_path):
    """For a second it ran the loop on: legs on their way to the other stance turned 5 degrees further under a caught hand, and an A set the policy walking again."""
    rig, port = duck(tmp_path, 3, targets=("20",))
    armprep.merge_config(rig.config, stage_3_up=[0.0, 0.0, 9.81])
    stood, real = [], port.step

    def legs():
        return np.array([port.servos[i].true_position for i in config.LEG_IDS.values()]) * 360 / 4096

    def step(dt):
        real(dt)
        if rig.held is not None and rig.held.machine.leg_goal is not None and not stood:
            stood.append(legs())
            raise KeyboardInterrupt
    port.step = step
    assert take(rig, 3, "soles", "study") == 1 and stood
    assert np.abs(legs() - stood[0]).max() < 0.5
    (tmp_path / "walk").mkdir()
    rig, port = duck(tmp_path / "walk", 5)
    cleared(rig)
    walking(rig, {"left_y": -0.8}, 60.0)
    fast, held, plain = [], [], port.step

    def stride(dt):
        plain(dt)
        rows = rig.held.rows if rig.held is not None else ()
        fast.extend([1] * bool(rows and rows[-1].get("policy") and (rows[-1].get("command") or [0])[0] > 0.05))
        if len(fast) == 30 and not held:
            held.append(rig.held)
            raise KeyboardInterrupt
    port.step = stride
    look = rig_look(rig, lambda: rig.body.presses.__setitem__(slice(None), [("A", {}, 0.1), (None, {"left_y": -0.8}, 60.0)]))
    with look:
        assert take(rig, 5) == 1
    assert held[0].machine.paused and held[0].machine.held and not held[0].rows[-1]["policy"]


@contextmanager
def rig_look(rig, act):
    """act() as the look at the trunk after a stop begins."""
    from soduck import drive
    real = drive.seen_lying
    drive.seen_lying = lambda *a: (act(), real(*a))[1]
    try:
        yield
    finally:
        drive.seen_lying = real


def test_a_second_ctrl_c_does_not_lose_the_fall(tmp_path):
    """The look says nothing for a second, so it is pressed again. The same command then went on to its PASS."""
    rig, _ = duck(tmp_path, 3, targets=("20",))
    tipping(rig)
    armprep.merge_config(rig.config, stage_3_up=[0.0, 0.0, 9.81])

    def go(port):
        port.tips = 85.0
        raise KeyboardInterrupt
    on_the_way_to(rig, "20", go)
    wait, n = rig.wait, []

    def pressed(seconds):
        n.append(1)
        if len(n) == 25:
            os.kill(os.getpid(), signal.SIGINT)
        return wait(seconds)
    with rig_look(rig, lambda: setattr(rig, "wait", pressed)):
        assert take(rig, 3, "soles", "study") == 1
    assert stage.Progress(rig.record, stage.program_digest()).fell() == 3


def test_an_imu_whose_plug_goes_as_the_robot_falls_does_not_say_that_it_stands(tmp_path):
    """Upstream's gives its last reading for ever, and that was one of a robot that stood."""
    rig, _ = duck(tmp_path, 3, targets=("20",))

    def go(port):
        last = port.body.imu()
        port.body.imu = lambda: last
        raise KeyboardInterrupt
    on_the_way_to(rig, "20", go)
    assert take(rig, 3, "soles", "study") == 1
    assert rig.verdict(3)[1]["what"] == stage.BY_HAND and stage.Progress(rig.record, stage.program_digest()).floor() == 3


def test_a_start_check_that_stops_stage_3_asks_nothing_about_a_fall(tmp_path):
    """No servo holds yet. For a calibration file that was not there the next command asked whether the robot had fallen."""
    rig, _ = duck(tmp_path, 3)
    plain = rig.robot

    def robot(drive):
        plain(drive)
        drive.controller.start_checks_ok, drive.controller.start_failed = False, "IMU calibration: no such file"
    rig.robot = robot
    assert take(rig, 3, "soles", "study") == 1 and "start check failed" in rig.verdict(3)[1]["what"]
    assert stage.Progress(rig.record, stage.program_digest()).floor() is None


def test_stage_3_asks_whether_it_fell_where_the_imu_could_not_tell(tmp_path):
    """It goes over with its stand and the IMU's plug comes loose: nothing in the readings said so, and nobody was asked."""
    rig, _ = duck(tmp_path, 3, targets=("20",))
    on_the_way_to(rig, "20", lambda port: setattr(port.body, "imu", lambda: [0.0] * 6))
    assert take(rig, 3, "soles", "study") == 1
    assert "IMU" in rig.verdict(3)[1]["what"] and stage.Progress(rig.record, stage.program_digest()).floor() == 3
    again, _ = duck(tmp_path, 3, targets=("20",))
    assert take(again, 3, "soles", "study") == 0 and sum("stayed without a fall or a drop" in t for t in again.hands.asked) == 1


def tipping(rig, picked_up=None):
    """The trunk goes over once rig.tips is set, and stands again after so many readings."""
    plain, n = rig.body.imu, []

    def imu():
        if getattr(rig, "tips", None):
            n.append(1)
            rig.body.tilt = min(rig.tips, rig.body.tilt + 2.0) if picked_up is None or len(n) < picked_up else 3.0
        return plain()
    rig.body.imu = imu


@pytest.mark.parametrize("stopped", [True, False])
def test_a_robot_that_goes_over_with_its_stand_has_fallen(tmp_path, stopped):
    """At stage 3 no word of a floor is kept, and nothing asked about it: it was to be pressed onto its tape again."""
    rig, port = duck(tmp_path, 3, targets=("20",))
    tipping(rig)
    on_the_way_to(rig, "20", lambda q: (stopped and switch(port, False), setattr(q, "tips", 85.0)))
    assert take(rig, 3, "soles", "study") == 1
    last, record = rig.verdict(3)
    assert stage.Progress(rig.record, stage.program_digest()).fell() == 3 and "After any fall" in record["do"], record
    assert "where the robot lies" in "\n".join(rig.said[-6:]) and "The stand holds the body" not in "\n".join(rig.said), rig.said[-6:]


def test_a_robot_that_rolls_onto_one_foot_as_it_reaches_is_no_turned_board(tmp_path):
    """The other foot is up while the trunk leans: fitted to that the board seemed turned, the trunk stood where the legs have it, and the sole pressed lightly. A stage breaker found it."""
    rig, _ = duck(tmp_path, 4, targets=("20", "27"))
    soles, plain, reaching = rig.soles_seen, rig.body.imu, []
    from soduck.arm import load_arm
    hub = settle.up_in_trunk(load_arm(), np.array(LOADED[0]["study"].hub[:10]))
    rig.on_say["before study"] = lambda r: reaching.append(r.now)
    lean = lambda: stage_robot.lean(rig.body.up(), hub) if reaching else 0.0      # noqa: E731

    def imu():
        rig.body.side = 6.0 * min(1.0, max(0.0, lean() - 3) / 45)
        return plain()
    rig.soles_seen, rig.body.imu = lambda: tuple(a and (left or lean() < 3) for a, left in zip(soles(), (True, False))), imu
    assert take(rig, 4, "template", "set_down", "study") == 1, tail(rig)
    stopped(rig, 4, "a sole off the floor")


@pytest.mark.parametrize("open_for, said", [(6, "a sole off the floor for: 0.12 s"), (4, "no IMU reading beside the legs'")])
def test_a_foot_that_lifts_is_the_word_even_where_the_imu_is_silent(open_for, said):
    rows = [{"feet": (k >= open_for, True), "imu": None, "present": [0.0] * 17} for k in range(40)]
    with pytest.raises(stage.Stop) as end:
        stage_robot.floor_check(stage.Sheet(lambda text: None), rows, True, None, "study 20", None)
    assert said in end.value.what


def test_a_sole_that_presses_lightly_far_out_is_said_and_not_stopped(tmp_path):
    """All the weight on the other foot, or on the toes: a switch opens, and the trunk stands where its legs have it on flat soles."""
    rig, _ = duck(tmp_path, 4)
    when(rig, "study 20: the legs", lambda q: opens(q, (True, False), cycles=200))
    assert take(rig, 4) == 0, tail(rig)
    assert any("a sole pressed lightly for: 4.00 s" in t for t in rig.said), [t for t in rig.said if "sole" in t][-5:]


def test_after_a_fall_nothing_goes_on_before_stage_2_has_passed_anew(tmp_path):
    """The look at the mount takes the arm off its horn, so its zero is a new one, and only stages 2 and 3 see what the fall did to a joint."""
    rig, _ = duck(tmp_path, 4)
    when(rig, "study 20: the legs", lambda q: setattr(q.body, "tilt", 50.0))
    assert take(rig, 4) == 1
    last, _ = rig.verdict(4)
    assert "the neck mount first, then the forearm link" in last and "it goes on from here" not in last, last
    for number in (4, 3, 5, 4):                             # nor a stage before or after it, nor at the second try
        rig, _ = duck(tmp_path, number)
        assert take(rig, number) == 1 and not rig.hands.asked, tail(rig)
        stopped(rig, number, "the robot fell in stage 4, and stage 2 has not been passed since")
    rig, _ = duck(tmp_path, 4)
    looked_over(rig)
    assert take(rig, 4) == 0, tail(rig)


def test_a_reading_that_stops_a_fallen_robot_is_told_as_a_fall_too(tmp_path):
    rig, _ = duck(tmp_path, 4)

    def falls(r):
        r.held.controller.fall.fallen = True
        raise stage.Stop("a joint is behind its target", "See that nothing touches the arm")
    when(rig, "study 20: the legs", falls)
    assert take(rig, 4) == 1
    stopped(rig, 4, "a joint is behind its target; and the robot fell", "the neck mount first")
    assert rig.progress.fell() == 4


def test_the_words_after_a_second_fall_at_the_same_reading_are_the_falls_alone(tmp_path, monkeypatch):
    monkeypatch.setattr(stage, "failed_at", lambda rows: "the trunk leaned by")
    for _ in range(2):
        rig, _ = duck(tmp_path, 4)

        def falls(r):
            r.held.controller.fall.fallen = True
            raise stage.Stop("the trunk leaned by 9 deg", "Set both soles flat")
        when(rig, "study 20: the legs", falls)
        looked_over(rig)
        assert take(rig, 4) == 1
        last = rig.verdict(4)[0]
        assert "and the robot fell" in last and "same reading" not in last and "goes on from here" not in last, last


@pytest.mark.parametrize("ohm, sound, falls", [(0.12, True, 0.0), (0.2, True, 0.0), (0.2, True, 0.0005), (0.45, False, 0.0), (0.6, False, 0.0)])
def test_the_battery_that_a_walk_needs_is_told_from_its_resistance(tmp_path, ohm, sound, falls):
    """In steps of 0.1 V, and with the arm drawing a share of its current at the hub already: at 0.45 ohm a walk's peaks take 9.1 V, more than two full cells give."""
    rig, _ = duck(tmp_path, 3)
    battery_of(rig, ohm, falls=falls)
    assert take(rig, 3, "voltage") == (0 if sound else 1), tail(rig)
    need = json.loads((rig.folder / "battery.json").read_text())["walks_from_v"]
    assert need == pytest.approx(max(7.0, 6.2 + stage_robot.PEAK_A * ohm), abs=0.4)
    if not sound:
        stopped(rig, 3, "so a walk needs a battery of", "too weak for a walk")


def test_a_cold_robot_is_warmed_before_its_battery_is_blamed(tmp_path):
    """Sound cells at 10 C may give way twice as much as at 25. The stage had the owner buy parts."""
    rig, _ = duck(tmp_path, 3)
    battery_of(rig, 0.45)
    for s in rig.sim.servos.values():
        s.set("Present_Temperature", 11)
    assert take(rig, 3, "voltage") == 1
    stopped(rig, 3, "so a walk needs a battery of", "The robot is cold, 11 C", "warm room for an hour")
    assert json.loads((rig.folder / "battery.json").read_text())["coldest_c"] == 11


def test_what_the_cells_give_way_by_slowly_counts_too(tmp_path):
    """0.12 V lower after the load than before it: taken for the battery's own discharge, a walk of minutes found it lower still."""
    needs = []
    for falls in (0.0, 0.003):
        folder = tmp_path / str(falls)
        folder.mkdir()
        rig, _ = duck(folder, 3)
        battery_of(rig, 0.2, falls=falls)
        take(rig, 3, "voltage")
        needs.append(json.loads((rig.folder / "battery.json").read_text())["dip_v"])
    assert needs[1] > needs[0] + 0.05, needs


def test_a_robot_that_is_colder_than_at_stage_3_needs_more_battery(tmp_path):
    assert watches.walks_from({"dip_v": 1.5, "walks_from_v": 7.7}, 10) == (7.7, 0.0)                       # an older record
    assert watches.walks_from({"dip_v": 1.5, "walks_from_v": 7.7, "coldest_c": 20}, 25) == (7.7, 0.0)
    need, colder = watches.walks_from({"dip_v": 1.5, "walks_from_v": 7.7, "coldest_c": 20}, 10)
    assert need == pytest.approx(6.2 + 1.5 * 1.3) and colder == 10
    assert watches.walks_from({"dip_v": 0.3, "walks_from_v": 7.0, "coldest_c": 20}, 10)[0] == 7.0
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    (rig.record / "stage3" / "battery.json").write_text(json.dumps({"dip_v": 1.5, "walks_from_v": 7.7, "coldest_c": 25}))
    for s in rig.sim.servos.values():
        s.set("Present_Temperature", 15)
    assert take(rig, 5) == 1
    stopped(rig, 5, "the battery, for a walk's peaks", "10 degrees colder than at stage 3", "warm room")


def test_a_gripper_that_always_reads_the_same_voltage_does_not_hide_a_bad_lead(tmp_path):
    """The lead was told by the gripper's reading alone."""
    rig, _ = duck(tmp_path, 3)
    step = rig.sim.step

    def drops(dt):
        step(dt)
        lifts = rig.held is not None and rig.held.machine.mode == "moving"
        for i in config.ARM_IDS.values():
            servo(rig, i).set("Present_Voltage", 72 if lifts and i != config.ARM_IDS[config.JAW] else 78)
    rig.sim.step = drops
    assert take(rig, 3, "voltage") == 1, tail(rig)
    stopped(rig, 3, "the drop along the arm, to servo 4", "press every plug")


def test_a_stop_with_the_cube_in_the_jaw_says_to_take_it_out(tmp_path):
    rig, _ = duck(tmp_path, 6)
    rig.hands.answers["Is the cube in the gripper"] = "n"
    assert take(rig, 6) == 1, tail(rig)
    assert "Take the cube out of the jaw" in " ".join(rig.said[-6:]), tail(rig)


def test_with_the_cube_away_a_stop_does_not_ask_for_it(tmp_path):
    rig, _ = duck(tmp_path, 6)
    rig.pickups = 2
    real = rig.hands.answer

    def answer(text):
        if "Pickup 2 of 2" in text:
            raise KeyboardInterrupt
        return real(text)
    rig.hands.answer = answer
    assert take(rig, 6) == 1, tail(rig)
    assert "Take the cube out of the jaw" not in " ".join(rig.said[-6:]), tail(rig)


def test_a_robot_set_down_on_the_cord_once_is_set_down_again_and_goes_on(tmp_path):
    rig, _ = duck(tmp_path, 4, targets=("20",))
    down = rig.hands.answers["Set the robot down on the floor template"]
    rig.hands.answers["Set the robot down on the floor template"] = lambda p: (down(p) if callable(down) else down, setattr(rig.body, "tilt", 6.0))[0]
    rig.hands.answers = {"no cord or cable under them": lambda p: setattr(rig.body, "tilt", 0.0) or ""} | rig.hands.answers
    assert take(rig, 4, "template", "set_down", "study") == 0, tail(rig)


def test_a_plug_that_gives_way_only_where_the_lead_is_stretched_is_found(tmp_path):
    """The lead was looked at only in the two seconds in which the arm draws the most, and it is not stretched then."""
    rig, _ = duck(tmp_path, 3)
    battery_of(rig, 0.1)
    step = rig.sim.step

    def stretched(dt):
        step(dt)
        m = rig.held.machine if rig.held is not None else None
        if m is not None and m.mode == "moving":
            pose = rig.held.rows[-1]["arm"] if rig.held.rows else None
            if pose is not None and math.degrees(pose[1]) > 70.0:
                for i in config.ARM_IDS.values():
                    servo(rig, i).set("Present_Voltage", 63)
    rig.sim.step = stretched
    assert take(rig, 3, "voltage") == 1
    stopped(rig, 3, "the drop along the arm", "press every plug")


def test_an_absurd_current_does_not_hide_a_weak_battery(tmp_path):
    """One reading of 0x7FFF as the arm lifts made 8.7 V that a walk needs into 7.8 V."""
    rig, _ = duck(tmp_path, 3)
    battery_of(rig, 0.45)
    step, count = rig.sim.step, [0]

    def absurd(dt):
        step(dt)
        if rig.held is not None and rig.held.machine.mode == "moving":
            count[0] += 1
            if count[0] % 60 == 0:
                servo(rig, 41).set("Present_Current", 0x7FFF)
    rig.sim.step = absurd
    assert take(rig, 3, "voltage") == 1
    stopped(rig, 3, "so a walk needs a battery of", "too weak for a walk")


def test_a_battery_that_does_not_come_back_after_the_load_is_told(tmp_path):
    """Measured between a look before and one after it, half of what such a battery loses is missing from its sag."""
    rig, _ = duck(tmp_path, 3)
    battery_of(rig, 0.1, falls=0.008)
    assert take(rig, 3, "voltage") == 1
    stopped(rig, 3, "after the load the battery stands lower by", "Charge the battery")


def interrupted_by_hand(rig):
    raise KeyboardInterrupt


def stop_pressed_in_the_fall(rig):
    rig.body.tilt = 30.0                                    # not yet a fall to the program, and it sees nothing after this
    raise stage.Stop("no servo answers", "Release the stop")


@pytest.mark.parametrize("ends", [stop_pressed_in_the_fall, interrupted_by_hand], ids=["the stop pressed", "the line lost"])
def test_a_fall_that_nothing_records_is_asked_about(tmp_path, ends):
    """The hand is at the stop when a robot falls, so the readings mostly end before 35 degrees. The next command asks, whichever it is."""
    rig, _ = duck(tmp_path, 4)
    when(rig, "study 20: the legs", ends)
    assert take(rig, 4) == 1 and rig.progress.fell() is None and rig.progress.floor() == 4
    rig.progress.data["passed"]["2"] = {"at": "anew, by somebody who told nobody of the fall"}
    rig.progress.save()
    for number, asked in ((3, 1), (4, 0), (3, 0)):
        rig, _ = duck(tmp_path, number, answers={"without a fall or a drop": "n"})
        assert take(rig, number) == 1 and len(rig.hands.asked) == asked, tail(rig)
        stopped(rig, number, "the robot fell in stage 4, and stage 2 has not been passed since", "the neck mount first")
    rig, _ = duck(tmp_path, 4)
    looked_over(rig)
    assert take(rig, 4) == 0 and not any("without a fall or a drop" in q for q in rig.hands.asked), tail(rig)
    assert "back on its stand first" in stage.UPRIGHT and "limp at the stop does not count" in stage.UPRIGHT       # a yes takes the mark off, and the stop itself drops the arm
    assert rig.progress.floor() is None


def test_a_stop_on_the_floor_with_no_fall_goes_on(tmp_path):
    rig, _ = duck(tmp_path, 4)
    when(rig, "study 20: the legs", interrupted_by_hand)
    assert take(rig, 4) == 1
    for again in (True, False):                             # asked once: then it is known, although this try ended before the robot was set down again
        rig, _ = duck(tmp_path, 4, answers={"Release the stop": lambda p: interrupted_by_hand(p)} if again else {})
        assert take(rig, 4) == again and any("without a fall or a drop" in q for q in rig.hands.asked) == again, tail(rig)


def test_a_fall_that_could_not_be_written_down_is_asked_about(tmp_path, monkeypatch):
    for fault, said in ((OSError(28, "No space left on device"), "No space left"), (KeyboardInterrupt(), "ended by hand")):
        with monkeypatch.context() as m:
            m.setattr(stage.Progress, "set_fell", lambda *a: (_ for _ in ()).throw(fault))
            rig, _ = duck(tmp_path, 4)
            when(rig, "study 20: the legs", lambda q: setattr(q.body, "tilt", 50.0))
            assert take(rig, 4) == 1 and any("not written down" in t and said in t for t in rig.said), tail(rig)
        assert stage.Progress(rig.record, rig.progress.digest).floor() == 4


def test_a_command_that_is_refused_leaves_the_recording_of_the_fall(tmp_path):
    rig, _ = duck(tmp_path, 4)
    when(rig, "study 20: the legs", lambda q: setattr(q.body, "tilt", 50.0))
    assert take(rig, 4) == 1
    kept = {name: (rig.folder / name).read_bytes() for name in (stage.LAST, stage.HANDED)}
    rig, _ = duck(tmp_path, 4)
    assert take(rig, 4) == 1 and {name: (rig.folder / name).read_bytes() for name in kept} == kept


def test_a_part_inside_the_body_means_stages_2_and_3_if_the_arm_came_off(tmp_path):
    rig, _ = duck(tmp_path, 4)
    when(rig, "study 20: the legs", lambda q: setattr(q.body, "imu", lambda: (_ for _ in ()).throw(OSError("no answer"))))
    assert take(rig, 4) == 1
    assert "Inside the body" in rig.verdict(4)[0] and "take stage 1 before the arm goes back on, and then stages 2 and 3" in rig.verdict(4)[0], rig.verdict(4)[0]


def test_reaching_starts_with_the_best_supported_posture(tmp_path):
    rig, _ = duck(tmp_path, 4, targets=("19", "20", "29"))
    assert take(rig, 4, "study") == 0, tail(rig)
    order = [t.split()[1].rstrip(":") for t in rig.said if t.startswith("   study") and "arm off" in t]
    arm = rig.controller.arm
    margins = []
    for name in order:
        q = LOADED[0]["study"].library[f"hub_to_{name}"].postures[-1]
        arm.set_stance(q[:10])
        margins.append(float(arm.balance(*arm.fk(q[10:], 0.0))[0]))
    assert len(order) == 3 and margins == sorted(margins, reverse=True)


# ------------------------------------------------------------------ stage 5
@pytest.mark.parametrize("change, named", [
    ({"commands": [{"say": "forward", "axis": "x", "sign": 1, "seconds": 2, "speed": 2.0}]}, "commands' speed"),
    ({"commands": [{"say": "forward", "axis": "x", "sign": 1, "seconds": 2, "speed": "half"}]}, "commands' speed"),
    ({"commands": [{"say": "forward", "axis": "up", "sign": 1, "seconds": 2}]}, "commands"),
    ({"arm_error_deg_max": {"shoulder_yaw": 4.0}}, "arm_error_deg_max"), ({"tilt_deg_max": -3}, "tilt_deg_max"),
    ({"look_ahead_deg_max": "9"}, "look_ahead_deg_max"), ({"model_sha256": "abc"}, "model_sha256")])
def test_a_file_of_limits_that_is_not_whole_is_refused_by_name(tmp_path, change, named):
    rig, _ = duck(tmp_path, 5)
    cleared(rig, **change)
    with pytest.raises(stage.Stop) as why:
        stage_robot.gate(rig)
    assert named in why.value.what, why.value.what


def cleared(rig, **change):
    """What the walking simulation cleared, made up."""
    import hashlib
    rig.policy = rig.config.with_name("policy.onnx")
    rig.policy.write_bytes(b"a policy")
    data = {"policy_sha256": hashlib.sha256(b"a policy").hexdigest(), "tilt_deg_max": 12, "seconds_at_limit_max": 0.6,
            "arm_error_deg_max": dict.fromkeys(config.ARM, 12.0), "delay_ms_max": 90, "stop_s_max": 2.0,
            "commands": [{"say": "forward, slowly", "axis": "x", "sign": 1, "seconds": 2}], "source": "a test"}
    contract, _ = policy_files(rig.policy, cleared={"model_sha256": "a" * 64})
    data |= {"model_sha256": "a" * 64, "contract_sha256": hashlib.sha256(contract.read_bytes()).hexdigest()} | change
    rig.gate_file = rig.config.with_name("walk_gate.json")
    rig.gate_file.write_text(json.dumps(data))
    (rig.record / "stage3").mkdir(parents=True, exist_ok=True)
    (rig.record / "stage3" / "delays.json").write_text(json.dumps({"later": {n: {"later_ms": 60.0, "rms_deg": 0.3} for n in config.ARM}}))
    (rig.record / "stage3" / "battery.json").write_text(json.dumps({"dip_v": 0.8, "walks_from_v": 7.0}))


def test_stage_5_passes_with_a_cleared_policy(tmp_path):
    rig, port = duck(tmp_path, 5)
    cleared(rig)
    assert take(rig, 5) == 0, tail(rig)
    assert rig.verdict(5)[0].startswith("PASS: stage 5")
    asked_for(rig, *TAKES_HOLD, "Set it down on the floor", "Three seconds after Enter the policy runs", "Now the arm reaches to three places", *LETS_GO, "Look at the neck mount")


def test_stage_5_walks_every_cleared_command_the_policy_paused_in_between(tmp_path):
    rig, port = duck(tmp_path, 5)
    cleared(rig, commands=[{"say": "forward, slowly", "axis": "x", "sign": 1, "seconds": 2}, {"say": "forward again", "axis": "x", "sign": 1, "seconds": 2}])
    paused, walk = [], rig.hands.answers["press A on the gamepad and let it go"]
    rig.hands.answers["press A on the gamepad and let it go"] = lambda p: (paused.append(rig.held.machine.paused), walk(p))[1]
    assert take(rig, 5) == 0, tail(rig)
    assert paused == [True, True]


def walking(rig, axes, seconds=2.2):
    rig.hands.answers["press A on the gamepad and let it go"] = lambda p: rig.body.presses.extend(
        [("A", {}, 0.1), (None, {}, 3.0), (None, axes, seconds), (None, {}, 60.0)])


def test_a_press_of_a_that_was_lost_is_asked_for_again_and_the_stage_goes_on(tmp_path):
    """It came while the loop rested, say. Without a word the robot would only stand there, and after a minute and a half stage 5 would end.
    A is a switch: a second press that crosses with the line would end the walk, so the first is answered as it comes."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    go, told = rig.hands.answers["press A on the gamepad and let it go"], []
    rig.hands.answers["press A on the gamepad and let it go"] = lambda p: None
    rig.on_say["The robot does not walk yet"] = lambda r: (told.append(r.clock()), go(None) if len(told) == 2 else None)
    assert take(rig, 5) == 0, tail(rig)
    assert len(told) == 2 and told[1] - told[0] == pytest.approx(15, abs=0.1)
    assert sum("The A was heard. Do not press it again" in t for t in rig.said) == 1


def test_no_a_is_asked_for_once_a_person_has_stopped_the_walk(tmp_path):
    """The robot may be in a hand by then. And after a lost link one press brings back the link only."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    rig.hands.answers["press A on the gamepad and let it go"] = lambda p: rig.body.presses.extend(
        [("A", {}, 0.1), (None, {}, 3.0), (None, {"left_y": -0.8}, 0.5), ("A", {}, 0.1), (None, {}, 100.0)])
    assert take(rig, 5) == 1
    said = "\n".join(rig.said)
    assert "does not walk yet" not in said and said.count("The walk was stopped before its time") == 1
    stopped(rig, 5, "walked")


def test_a_gamepad_that_never_came_is_named_and_not_the_press_of_a(tmp_path):
    """Four times it said that the A was not heard, press it once more; and the STOP said to press A as well."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    rig.pad_gone = True
    assert take(rig, 5) == 1
    assert "batteries" in stopped(rig, 5, "no gamepad is heard")["do"]
    assert sum("no gamepad is heard: switch it on" in t for t in rig.said) == 4 and not any("the A was not heard" in t for t in rig.said)


def test_an_a_that_only_brings_the_link_back_is_said_to(tmp_path):
    said, link = [], types.SimpleNamespace(lost=True)
    unheard = stage_robot.Unheard(types.SimpleNamespace(say=said.append), types.SimpleNamespace(controller=types.SimpleNamespace(link=link)))
    for _ in range(90 * config.LOOP_HZ):
        unheard.look(False)
    assert len(said) == 4 and all("a second time for the walk" in t for t in said)


@pytest.mark.parametrize("push, passes", [(-0.9, True), (-0.6, False)])
def test_a_walk_is_judged_by_the_ranges_its_policy_was_cleared_for(tmp_path, push, passes):
    """A stick well over asks for 0.13 m/s where the clearance ends at 0.15. Held against the gamepad's own 0.2 that was too little to count, and stage 5 stopped a sound robot."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig, commands=[{"say": "sideways to its left", "axis": "y", "sign": 1, "speed": 0.67, "seconds": 2}])
    walking(rig, {"left_x": push})
    go = rig.hands.answers["press A on the gamepad and let it go"]

    def narrow(p):
        rig.held.controller.limits = policy.Cleared("", (-0.15, 0.15), (-0.15, 0.15), (-0.8, 0.8), False)
        go(p)
    rig.hands.answers["press A on the gamepad and let it go"] = narrow
    assert take(rig, 5) == (0 if passes else 1), tail(rig)
    if not passes:
        stopped(rig, 5, "sideways to its left: walked")


def test_a_policy_that_stands_still_on_its_command_has_not_walked(tmp_path):
    """The owner's policy walks nowhere on 0.10 m/s to its right, and the stage took the time on the stick for a walk."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    rig.steps = lambda commands: False
    assert take(rig, 5) == 1
    stopped(rig, 5, "forward, slowly: each foot left the floor: 0 times", "Push the stick further over")


def round_to_its_left(rig):
    cleared(rig, commands=[{"say": "round to its left", "axis": "yaw", "sign": 1, "seconds": 2}])
    walking(rig, {"right_x": -0.9})


@pytest.mark.parametrize("change, words", [
    (lambda r: (cleared(r), setattr(r, "lifts_feet", (True, False))), "each foot left the floor"),                     # it treads on the spot, or drags a foot
    (lambda r: (cleared(r), setattr(r, "gyro_axes", (1.0, 0.03, 1.0))), "about its quietest axis the trunk turned"),
    (lambda r: (cleared(r), setattr(r, "gyro_axes", (1.0, 0.0, 1.0))), "IMU not working"),                             # exactly one value: the program itself sees that
    (lambda r: (round_to_its_left(r), setattr(r, "gyro_axes", (1.0, 1.0, 0.1))), "turned that way by"),
    (lambda r: (cleared(r), setattr(r, "stride", jitter())), "the legs stood still on it for")])
def test_a_walk_has_steps_and_an_imu_that_tells_of_them(tmp_path, change, words):
    rig, _ = duck(tmp_path, 5)
    change(rig)
    walk = rig.gate_file.read_text().replace('"seconds": 2}', '"seconds": 3}')
    rig.gate_file.write_text(walk)
    walking(rig, {"right_x": -0.9} if '"axis": "yaw"' in walk else {"left_y": -0.9}, 3.4)
    assert take(rig, 5) == 1, tail(rig)
    stopped(rig, 5, words, *["The other foot stepped as it should"] * (words == "each foot left the floor"))


def jitter():
    noise = np.random.default_rng(1)
    return lambda commands: np.radians(noise.normal(0.0, 0.5, 10) * any(commands[:3]))


def test_a_turn_on_the_spot_passes_too(tmp_path):
    rig, _ = duck(tmp_path, 5)
    round_to_its_left(rig)
    assert take(rig, 5) == 0, tail(rig)


def test_how_often_each_foot_left_the_floor():
    def rows(left, right):
        return [{"feet": [a == "x", b == "x"], "imu": [0.0] * 6} for a, b in zip(left, right)]
    assert stage_robot.steps_of(rows("xxooooxxooooxx", "xxxxxxooooxxxx"))["lifts"] == 1
    assert stage_robot.steps_of(rows("xxoxxoxxoxxoxx", "xxooooxxooooxx"))["lifts"] == 0             # a switch that bounces is no step
    assert stage_robot.steps_of([])["lifts"] == 0 and math.isnan(stage_robot.steps_of([{"feet": None}])["gyro_rad_s"])


def test_how_long_the_legs_stood_still(tmp_path):
    def rows(angles):
        return [{"present": [a] * 10 + [0.0] * 7} for a in angles]
    still, going = [0.001 * (n % 2) for n in range(60)], [0.1 * math.sin(2 * math.pi * n / 27) for n in range(200)]
    assert stage_robot.stood_s(rows(going)) < 0.2 and stage_robot.stood_s([]) == 0
    assert stage_robot.stood_s(rows(going + still + going)) == pytest.approx(1.3, abs=0.2)        # with the turn of the step before and after
    assert stage_robot.stood_s([{"present": None}] + rows(still)) == pytest.approx(1.2, abs=0.03)


def test_stage_5_is_walked_on_the_floor_not_on_the_stand(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    assert take(rig, 5) == 0
    down, policy = [next(n for n, t in enumerate(rig.hands.asked) if part in t) for part in ("Set it down on the floor", "the policy runs")]
    assert down < policy and "off the stand" in rig.hands.asked[down] and any("the tether" in t and "No servo holds" in t for t in rig.hands.asked[:down])


@pytest.mark.parametrize("number", [4, 5])
def test_the_legs_change_their_stance_on_the_stand(tmp_path, number):
    """Not in the hands: they would both be at the robot, and none at Enter."""
    rig, _ = duck(tmp_path, number)
    if number == 5:
        cleared(rig)
    seen, answers = [], rig.hands.answers
    answers["Set it down on the floor"] = lambda p, down=answers["Set it down on the floor"]: (seen.append((rig.held.machine.stance, rig.body.feet)), down(p))[1]
    assert take(rig, number) == 0
    assert seen == [("walking", (False, False))]


@pytest.mark.parametrize("fault, words", [
    ("a servo does not answer", ("did not answer",)), ("the IMU goes", ("IMU",)), ("the gamepad goes", ("link lost",)), ("ended by hand", ("ended by hand",)),
    ("ended by hand, A pressed too", ("ended by hand",))])
def test_whatever_stops_a_walk_brings_it_to_a_stand_first(tmp_path, fault, words):
    rig, port = duck(tmp_path, 5)
    cleared(rig)
    walking(rig, {"left_y": -0.8}, 60.0)
    count, once = [0], []

    def step(dt, real=port.step):
        real(dt)
        drive = rig.held
        if drive is not None and drive.rows and drive.rows[-1].get("policy") and (drive.rows[-1].get("command") or [0])[0] > 0.05:
            count[0] += 1
        if count[0] == 30 and not once:
            once.append(drive)
            if fault == "a servo does not answer":
                servo(rig, 12).mute = True
            elif fault == "the IMU goes":
                rig.body.imu = lambda: [0.0] * 6
            elif fault == "the gamepad goes":
                rig.pad_gone = True
            else:
                if "A pressed" in fault:                              # the operator's own stop: it would start the policy again
                    rig.body.presses[:0] = [(None, {"left_y": -0.8}, 0.3), ("A", {"left_y": -0.8}, 0.1), (None, {"left_y": -0.8}, 60.0)]
                raise KeyboardInterrupt
    port.step = step
    assert take(rig, 5) == 1
    stopped(rig, 5, *words)
    drive = once[0]
    assert drive.machine.paused is True and drive.rows[-1]["policy"] is False
    if fault in ("a servo does not answer", "ended by hand"):               # the other two pause it by themselves
        assert any(r.get("policy") and r["command"][0] == 0 for r in list(drive.rows)[-160:])


def test_a_stalled_loop_is_not_taken_for_a_pause(tmp_path):
    rig, port = duck(tmp_path, 5)
    cleared(rig)
    walked = [0]

    def step(dt, real=port.step):
        real(dt)
        drive = rig.held
        if drive is not None and drive.rows and drive.rows[-1].get("policy") and (drive.rows[-1].get("command") or [0])[0] > 0.05:
            walked[0] += 1
            if walked[0] == 40:
                rig.now += 1.2
    port.step = step
    assert take(rig, 5) == 1
    stopped(rig, 5, "forward, slowly: the longest wait for a cycle: 1.2")
    assert "Run the same command again. If it repeats, keep the record, start a session" in rig.verdict(5)[1]["do"]           # once is no fault to look for


def test_a_stop_that_was_not_seen_to_stand_still_does_not_pass(tmp_path):
    from soduck.controller import StillWatch
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    robot, let_go, shaken = rig.robot, [], []

    class Late(StillWatch):
        """Never seen to stand after the stick was let go."""
        def update(self, t, *more):
            out = super().update(t, *more)
            if let_go:
                out = self.standing = False
            return out
    rig.robot = lambda drive: (robot(drive), setattr(drive.controller, "still", Late()), setattr(drive.controller, "shake", lambda: shaken.append(len(let_go))))
    rig.on_say["Let the stick go"] = lambda r: let_go.append(r.now)
    assert take(rig, 5) == 1
    assert 0 in shaken                                   # the gamepad says it first: nobody bent down behind the robot reads the PC
    stopped(rig, 5, "stands still after", "nan", "its legs swing to and fro")          # its sticks at rest and its soles down: no stick rests off its middle


@pytest.mark.parametrize("walk, feet, trembles", [([0, 0, 0], [True, True], True), ([0.1, 0, 0], [True, True], False), ([0, 0, 0], [True, False], False)])
def test_what_does_not_stand_still_is_told_by_its_sticks_and_its_soles(walk, feet, trembles):
    rows = [{"t": 0.02 * k, "walk": walk if k > 60 else [0, 0, 0], "feet": feet if 80 < k < 90 else [True, True]} for k in range(150)]
    assert stage_robot.on_both_soles(rows) is trembles


def filed(path):
    with gzip.open(path, "rt", encoding="utf-8") as stream:
        return [json.loads(line) for line in stream]


def test_a_stick_against_its_rim_walks_only_as_far_as_a_late_loss_allows(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    robot = rig.robot
    rig.robot = lambda drive: (robot(drive), setattr(drive.controller, "rim_share", 0.2))
    seen = []
    walking(rig, {"left_y": -1.0}, 1.0)
    take(rig, 5)
    seen = [r["command"][0] for path in rig.folder.glob("walk_*.jsonl.gz") for r in filed(path) if r.get("command")] or \
        [r["command"][0] for r in rig.controller.recorder.rows if r.get("command")]
    assert max(seen) == pytest.approx(0.2 * 0.15, rel=0.05)


def test_stage_5_waits_for_the_walking_simulation(tmp_path):
    rig, port = duck(tmp_path, 5)
    rig.gate_file = tmp_path / "none.json"
    assert take(rig, 5) == 1
    stopped(rig, 5, "no walking policy is cleared", "Nothing by hand")
    assert not rig.hands.asked and not port.log


@pytest.mark.parametrize("change, words", [
    pytest.param(lambda r: cleared(r, policy_sha256="0" * 64), ("policy on the Pi",), id="another policy"),
    pytest.param(lambda r: cleared(r, tilt_deg_max=float("nan")), ("not complete", "tilt_deg_max"), id="a limit that is no number"),
    pytest.param(lambda r: cleared(r, commands=[]), ("not complete", "commands"), id="no command"),
    pytest.param(lambda r: cleared(r, model_sha256="b" * 64), ("walked with the parts", ), id="walked with other parts"),
    pytest.param(lambda r: cleared(r, contract_sha256="b" * 64), ("walked with the contract", ), id="walked with another contract"),
    pytest.param(lambda r: cleared(r, model_sha256=None), ("not complete", "model_sha256"), id="walked with unknown parts"),
    pytest.param(lambda r: cleared(r, delay_ms_max=40), ("loop's delay",), id="slower servos than simulated"),
    pytest.param(lambda r: (cleared(r), (r.record / "stage3" / "battery.json").write_text('{"walks_from_v": 7.9}')), ("the battery, for a walk's peaks", "Charge the battery"), id="a battery too low for a walk's peaks"),
    pytest.param(lambda r: (cleared(r), (r.record / "stage3" / "battery.json").unlink()), ("the battery, for a walk's peaks", "Take stage 3 again"), id="a sag never measured"),
    pytest.param(lambda r: (cleared(r), (r.record / "stage3" / "delays.json").unlink()), ("loop's delay", "nan"), id="no measured delay"),
    pytest.param(lambda r: (cleared(r), when(r, "forward, slowly for", lambda q: None), r.hands.answers.update(
        {"press A on the gamepad and let it go": lambda p: None})), ("walked",), id="never walked"),
    pytest.param(lambda r: (cleared(r), setattr(r, "steps", lambda commands: (setattr(r.body, "tilt", 24.0 * any(commands[:3])), any(commands[:3]))[1])),
                 ("forward, slowly: the trunk tilted",), id="it tilts as it walks"),
    pytest.param(lambda r: (cleared(r), r.hands.answers.update({"after Enter the policy runs": lambda p: setattr(r.body, "tilt", 15.0)})), ("off level",), id="it stands tilted"),
    pytest.param(lambda r: (cleared(r), r.policy.with_suffix(".contract.json").unlink()), ("no contract for the policy file",), id="a contract that is not there"),
    pytest.param(lambda r: (cleared(r), r.policy.with_suffix(".cleared.json").unlink()), ("has not been cleared",), id="a policy without a clearance"),
    pytest.param(lambda r: (cleared(r), walking(r, {"left_y": -0.3})), ("walked",), id="a stick barely over"),
    pytest.param(lambda r: (cleared(r), walking(r, {"left_y": -0.8, "left_x": -0.8})), ("walked",), id="a slanted stick"),
    pytest.param(lambda r: (cleared(r, arm_error_deg_max=dict.fromkeys(config.ARM, 0.5)), setattr(r.sim.world, "gears", None), setattr(r.sim.world, "scale", 1.6)), ("behind by",), id="the arm lags")])
def test_stage_5_stops(tmp_path, change, words):
    rig, _ = duck(tmp_path, 5)
    change(rig)
    assert take(rig, 5) == 1
    stopped(rig, 5, *words)


def slow_loop(rig):
    """Every cycle of the policy takes 30 ms: no single one is late."""
    step = rig.sim.step

    def stepped(dt):
        step(dt)
        if rig.held is not None and rig.held.rows and rig.held.rows[-1].get("policy"):
            rig.now += 0.01
    rig.sim.step = stepped


def strained(rig):
    """The arm's first joint works against something and does not give way: its load reads the limit it may take."""
    s = servo(rig, 40)
    step = s.step

    def stepped(dt):
        step(dt)
        s.set("Present_Load", s.get("Torque_Limit"))
    s.step = stepped


@pytest.mark.parametrize("change, words", [
    pytest.param(slow_loop, ("standing: the loop's period, 95th percentile: 30", "Run the same command again"), id="a slow loop"),
    pytest.param(lambda r: r.hands.answers.update({"after Enter the policy runs": lambda p: strained(r)}), ("standing: shoulder_yaw at its torque limit for",), id="a joint at its limit"),
    pytest.param(lambda r: when(r, "From Walk to Arm and back", lambda q: when(q, "   . Arm mode", walks_at_once)), ("Walk again, paused",), id="Walk begins to walk")])
def test_stage_5_stops_on_what_only_the_walk_shows(tmp_path, change, words):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    change(rig)
    assert take(rig, 5) == 1, tail(rig)
    stopped(rig, 5, *words)


@pytest.mark.parametrize("deaf", [False, True])
@pytest.mark.parametrize("fault, heard, words", [
    pytest.param(lambda r: when(r, "Let the stick go", lambda q: setattr(q.body, "imu", lambda: [math.nan] * 6)), "IMU not working", "forward, slowly: without an IMU reading for", id="the IMU"),
    pytest.param(lambda r: when(r, "Let the stick go", silent_for_a_cycle), "did not answer", "forward, slowly: every servo answered every time", id="a servo")])
def test_what_a_watch_stops_first_the_walks_own_figures_show_too(tmp_path, monkeypatch, deaf, fault, heard, words):
    """The program says each of these in the cycle in which it happens, and the stage stops on its word. The figures are there for a stage that does not hear it."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    if deaf:
        deaf_to(monkeypatch, heard)
    fault(rig)
    assert take(rig, 5) == 1, tail(rig)
    stopped(rig, 5, words if deaf else heard)


def silent_for_a_cycle(rig):
    """Servo 13 answers nothing in one cycle, asked twice, and nothing in the next."""
    s, answer, reads = servo(rig, 13), rig.sim._answer, []
    s.mute = True

    def back(other, *args, **kwargs):
        answer(other, *args, **kwargs)
        if other.id == 46:                                # the last one asked in each cycle
            reads.append(1)
            s.mute = len(reads) < 2
    rig.sim._answer = back


def misses(rig, i, every):
    """One servo loses every so-manieth of its answers, never two running."""
    answer, n = rig.sim._answer, [0]

    def lossy(s, *args, **kwargs):
        n[0] += s.id == i
        if s.id != i or n[0] % every:
            answer(s, *args, **kwargs)
    rig.sim._answer = lossy


@pytest.mark.parametrize("number, i, words, keys", [
    (4, 42, "study 20: the arm off", ("template", "set_down", "study")), (5, 13, "the policy runs in three seconds", ()), (5, 13, "Let the stick go", ()), (5, 42, "the feet from their stored places", ())])
def test_an_answer_lost_alone_costs_no_stage(tmp_path, number, i, words, keys):
    """The bus test passes a rate that loses one in stages 3 and 4 nearly every time, and each was a stop (review of PR #115)."""
    rig, _ = duck(tmp_path, number, targets=("20", "29"))
    if number == 5:
        cleared(rig)
    when(rig, words, lambda r: misses(r, i, 400))
    assert take(rig, number, *keys) == 0, tail(rig)
    assert rig.bus().stats["asked_again"] > 0


def test_an_a_pressed_on_the_stand_starts_no_policy(tmp_path):
    """Both feet hang free there, as in somebody's hands."""
    rig, _ = duck(tmp_path, 3)
    when(rig, "   . Walk mode, paused", lambda q: q.body.presses.append(("A", {}, 0.1)))
    assert take(rig, 3, "modes") == 0 and any("neither foot switch reads a floor" in t for t in rig.said), tail(rig)


@pytest.mark.parametrize("number, i, words, keys", [(3, 45, "both feet hang free: yes", ("study",)), (4, 45, "both foot switches are closed", ("template", "set_down", "study")), (6, 12, "both foot switches are closed", ())])
def test_a_plug_that_works_loose_in_a_reach_stops_the_stage(tmp_path, number, i, words, keys):
    rig, _ = duck(tmp_path, number)
    when(rig, words, lambda r: misses(r, i, 3))
    assert take(rig, number, *keys) == 1
    stopped(rig, number, "asked for twice", "Check the plugs")


@pytest.mark.parametrize("before", ["the policy runs in three seconds", "Let the stick go"])
def test_a_knee_too_warm_for_another_walk_is_told_as_that(tmp_path, before):
    """The program starts no walk on it. Without words of its own the stage told the person to press A again, or to ask the builder."""
    rig, port = duck(tmp_path, 5)
    cleared(rig, commands=[{"say": "forward, slowly", "axis": "x", "sign": 1, "seconds": 2}, {"say": "forward again", "axis": "x", "sign": 1, "seconds": 2}])
    when(rig, before, lambda r: port.servos[config.LEG_IDS["left_knee"]].set("Present_Temperature", 47))
    assert take(rig, 5) == 1
    stopped(rig, 5, "the left knee reads 47 C: let the legs cool below 45", "ten minutes on its stand with the power off")


def test_a_plug_that_works_loose_in_the_walks_stops_stage_5(tmp_path):
    """Each answer comes when it is asked for twice, so the program walks on; the walk's figures tell."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    when(rig, "Let the stick go", lambda r: misses(r, 13, 10))
    assert take(rig, 5) == 1
    stopped(rig, 5, "asked for twice", "Check the plugs")


@pytest.mark.parametrize("cycles, stops", [(2, False), (8, True)])
def test_a_question_lost_on_the_wire_counts_as_one(tmp_path, cycles, stops):
    """It silences all seventeen at once: one such in a walk was seventeen loose plugs, and the stage stopped."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)

    def lossy(r):
        bus = r.held.controller.hwi.bus
        read, n = bus.read_state, [0, 0]

        def deaf(ids, electrical=False):                 # to a question for all of them, now and then
            n[0] += len(ids) == 17
            if len(ids) == 17 and n[1] < cycles and n[0] % 5 == 0:
                n[0], n[1] = n[0] + 1, n[1] + 1
                return {}, list(ids), {}
            return read(ids, electrical)
        bus.read_state = deaf
    when(rig, "Let the stick go", lossy)
    assert take(rig, 5) == int(stops), tail(rig)
    if stops:
        stopped(rig, 5, "cycles in which most had to be asked for twice", "Check the plugs")


@pytest.mark.parametrize("deg", [14.0, 26.0])
def test_a_walk_that_sways_more_than_its_simulation_is_told_and_one_half_way_to_a_fall_stops(tmp_path, deg):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    when(rig, "Let the stick go", lambda r: setattr(r.body, "tilt", deg))
    when(rig, "forward, slowly: that is more than in the simulation", lambda r: setattr(r.body, "tilt", 0.0))
    assert take(rig, 5) == int(deg > 20), tail(rig)
    if deg > 20:
        stopped(rig, 5, "forward, slowly: the trunk tilted", "Run the same command again")
    else:
        assert any("more than in the simulation: 12 deg there. It is in the record" in t for t in rig.said)


def test_a_walk_that_tilts_too_far_stops_the_stage(tmp_path):
    """No sound walk of the simulation comes to the limit since the gyro is in the figure, so none is walked again for it."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    when(rig, "Let the stick go", lambda r: setattr(r.body, "tilt", 24.0))
    assert take(rig, 5) == 1
    stopped(rig, 5, "forward, slowly: the trunk tilted")


@pytest.mark.parametrize("deg, stops", [(1.4, False), (3.0, True)])
def test_a_joints_resting_error_is_not_the_walks_doing(tmp_path, deg, stops):
    """The simulated yaw joint is behind by half a degree at most, and a real one may stand a degree off already in stage 4."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig, arm_error_deg_max=dict.fromkeys(config.ARM, 4.0) | {"shoulder_yaw": 0.5})
    step = servo(rig, 40).step
    when(rig, "Let the stick go", lambda r: gives_way(servo(r, 40), deg))
    when(rig, "From Walk to Arm and back", lambda r: setattr(servo(r, 40), "step", step))
    assert take(rig, 5) == int(stops), tail(rig)
    if stops:
        stopped(rig, 5, "shoulder_yaw behind by")


# ------------------------------------------------------------------ stage 6
def test_stage_5_goes_on_after_a_stop_in_its_last_step(tmp_path):
    """The walks are not walked again: the robot is on its stand, takes hold, parks and lets go."""
    rig, port = duck(tmp_path, 5)
    cleared(rig)
    blocks = rig.hands.answers["Push the blocks under its feet"]
    rig.hands.answers["Push the blocks under its feet"] = lambda p: ignores_writes(p.servos[43])
    assert take(rig, 5) == 1
    stopped(rig, 5, "the torque is off all seventeen")
    del port.servos[43].write_bytes
    rig.hands.answers["Push the blocks under its feet"] = blocks
    switch(port, False)
    port_at_start(rig)
    rig.body.feet, rig.on_floor, rig.held, rig._bus, rig.live = (True, True), None, None, None, False       # another process
    rig.said.clear(), rig.hands.asked.clear()
    assert take(rig, 5) == 0, tail(rig)
    assert not any("walk it" in t or "Lift the robot" in t for t in rig.hands.asked) and any("Push the blocks under its feet" in t for t in rig.hands.asked)


@pytest.mark.parametrize("number", (4, 6))
def test_no_reach_that_is_judged_begins_before_it_is_known_how_the_trunk_stands(tmp_path, monkeypatch, number):
    """The stages typed their reaches 0.7 to 1.6 s after the arm had come to its hub. The legs then lean against nothing on that reach, and did so on none
    of them: a robot that the owner's reaches keep up by it was judged, and could tip over, without."""
    from soduck import controller
    knew, leant = [], controller.Controller._leant

    def watched(self, target, lifted):
        waits, out = bool(self.hub_seen), leant(self, target, lifted)
        if waits and not self.hub_seen and self.machine.mode == "moving" and self.machine.heading != "pad" and not lifted and not self.open_n:
            knew.append(self.upright.reference is not None)
        return out
    monkeypatch.setattr(controller.Controller, "_leant", watched)
    rig, _ = duck(tmp_path, number, **({"targets": ("20", "27")} if number == 4 else {}))
    assert take(rig, number) == 0, tail(rig)
    assert knew and all(knew), knew


@pytest.mark.parametrize("closes", (True, False))
def test_a_stage_that_waits_for_the_trunk_does_not_go_on_over_an_open_foot(tmp_path, monkeypatch, closes):
    """One open reading of a foot switch ended the wait: the reach was judged without what the legs lean against, or played with the robot in the air."""
    from soduck import drive as driving
    began, knew, stands = [], [], driving.Drive.stands

    def opened(self, floor, **more):
        if floor and not began:
            began.append(self)
            self.controller.upright.forget()
            self.controller.hub_seen.clear()
            self.run(0.4)
            rig.body.feet = (False, True)
            self.run(0.02 if closes else 0.1)
            if closes:
                rig.body.feet = (True, True)
        stands(self, floor, **more)
        if floor:
            knew.append(self.controller.upright.reference is not None)
    monkeypatch.setattr(driving.Drive, "stands", opened)
    rig, _ = duck(tmp_path, 4, targets=("20",))
    assert (take(rig, 4) == 0) is closes, tail(rig)
    assert all(knew) and bool(knew) is closes and (closes or any("a sole is off the floor" in t for t in rig.said)), (knew, tail(rig))


@pytest.mark.parametrize("period, passes", ((2.0, True), (3.5, False)))
def test_no_reach_begins_from_a_trunk_whose_stand_is_not_known(tmp_path, monkeypatch, period, passes):
    """A swing of 3.5 s has no middle that the program finds: the wait ran out, and the reach went on without what the legs lean against."""
    from soduck import drive as driving
    waits, began, stands = [], [], driving.Drive.stands

    def rocks(self, floor, **more):
        if floor and not began:
            began.append(rig.now)
            self.controller.upright.forget()
            self.controller.hub_seen.clear()
            still, rig.body.imu = rig.body.imu, lambda: turned(still(), 1.5 * math.sin(2 * math.pi * (rig.now - began[0]) / period))
            try:
                stands(self, floor, **more)
            finally:
                rig.body.imu = still
                waits.append(rig.now - began[0])
        else:
            stands(self, floor, **more)

    def turned(reading, tilt):
        a, (x, z) = math.radians(tilt), (reading[3], reading[5])
        rate = math.radians(1.5) * 2 * math.pi / period * math.cos(2 * math.pi * (rig.now - began[0]) / period)
        return [reading[0], reading[1] - rate, reading[2], x * math.cos(a) + z * math.sin(a), reading[4], z * math.cos(a) - x * math.sin(a)]
    monkeypatch.setattr(driving.Drive, "stands", rocks)
    rig, _ = duck(tmp_path, 4, targets=("20",))
    code = take(rig, 4)
    assert (code == 0) is passes and waits[0] < 13.0, (waits, tail(rig))
    if not passes:
        stopped(rig, 4, "does not come to rest", "Hands off the robot")
        assert not any("reached" in t for t in rig.said)


def test_stage_6_passes(tmp_path):
    rig, port = duck(tmp_path, 6)
    goals = []
    rig.on_say["still held at the hub"] = lambda r: goals.append(servo(r, 46).get("Goal_Position") - 2048)
    assert take(rig, 6) == 0, tail(rig)
    assert rig.verdict(6)[0].startswith("PASS: stage 6")
    asked_for(rig, *TAKES_HOLD[:2], "Set the robot down on the floor template", TAKES_HOLD[2], "set the 20 mm cube", "The jaw opens on Enter", "your hand out of the jaw: the jaw closes", *LETS_GO)
    assert any("pickup 1: corrected at the cube: yes" in t for t in rig.said)
    assert goals == [pytest.approx((3.33 - 2.5) * 4096 / 360, abs=1.5)]          # the jaw's goal lies beyond the cube: it squeezes
    assert abs(port.servos[46].get("Goal_Position") - 2048) <= 1                  # and no longer once it has let go


@pytest.mark.parametrize("change, words", [
    pytest.param(lambda r: r.hands.answers.update({"20 mm cube into its square": lambda p: None}), ("jaw stands open on the cube",), id="no cube"),
    pytest.param(lambda r: jaw_zero_off(r, -3.0, closed=True), ("jaw stands open on the cube", "the jaw's zero has moved"), id="the jaw's zero off the other way"),
    pytest.param(lambda r: r.hands.answers.update({"20 mm cube into its square": lambda p, cube=r.hands.answers["20 mm cube into its square"]:
                 (cube(p), setattr(r.controller.machine.player, "rests", lambda motion: []))}), ("corrected at the cube", "0 of 4", "stored angles alone"), id="a pickup without its correction"),
    pytest.param(lambda r: r.hands.answers.update({"20 mm cube into its square": lambda p, cube=r.hands.answers["20 mm cube into its square"]:
                 (cube(p), setattr(r.controller.machine.player, "rests", lambda motion: settle.rests(motion)[:1]))}), ("corrected at the cube", "1 of 4"), id="a pickup corrected only once"),
    pytest.param(lambda r: on_the_way_to(r, "pickup", lambda q: gives_way(leg(q, "left_knee"), 7.0), from_s=22.0), ("pickup 1: the legs off their posture",), id="a leg gives way under the cube"),
    pytest.param(lambda r: when(r, "the jaw stands open on the cube", lambda q: q.free_jaw()), ("pickup 1: still held at the hub",), id="the cube is lost on the way"),
    pytest.param(lambda r: r.hands.answers.update({"The jaw opens on Enter": lambda p: None}), ("the jaw closes: not done", "between the jaws"), id="the cube is not taken away"),
    pytest.param(lambda r: r.hands.answers.update({"Is the cube in the gripper": "n"}), ("cube in the gripper", "Set the cube into its square anew"), id="no cube in it"),
    pytest.param(lambda r: r.hands.answers.update({"Did the arm touch only the cube": "n"}), ("Did the arm touch only", "pick up nothing more"), id="it touched something")])
def test_stage_6_stops(tmp_path, change, words):
    rig, _ = duck(tmp_path, 6)
    change(rig)
    assert take(rig, 6) == 1
    stopped(rig, 6, *words)


def test_a_pickup_the_battery_refuses_says_so_at_once(tmp_path):
    rig, _ = duck(tmp_path, 6, volts=72)
    when(rig, "and turned by", lambda r: sag(r, 69, config.ALL_IDS.values()))
    assert take(rig, 6) == 1, tail(rig)
    record = stopped(rig, 6, "the pickup did not start", "battery low")
    assert "Charge the battery" in record["do"]


def test_a_stage_begun_again_has_not_passed_until_it_passes(tmp_path):
    rig, port = duck(tmp_path, 3)
    progress = stage.Progress(rig.record, stage.program_digest())
    for n in (3, 4):
        progress.set_passed(n, "before")
    port.servos[13].mute = True
    rig.hands.answers["Release the stop"] = lambda p: (switch(p, True), setattr(p.servos[13], "mute", True))
    assert take(rig, 3, "stop") == 1
    progress = stage.Progress(rig.record, stage.program_digest())
    assert progress.passed(2) and not progress.passed(3) and not progress.passed(4)


def test_a_pass_of_another_program_does_not_open_the_next_stage(tmp_path):
    from soduck.cli import stage_steps
    rig, port = duck(tmp_path, 5)
    passes = stage.Progress(rig.record, "old-gate")
    for n in range(1, 5):
        passes.set_passed(n, "before")
    assert [passes.passed(n) for n in range(1, 5)] == [True] * 4
    assert stage.run(5, stage_steps(5), rig, digest="new-gate") == 1
    stopped(rig, 5, "stage 3 passed with another version of the program")
    assert not rig.hands.asked and not port.log
    now = stage.Progress(rig.record, "new-gate")
    assert now.passed(1) and now.passed(2) and not now.passed(3) and not now.passed(4)
    passes.set_passed(5, "before")
    cleared_since = stage.Progress(rig.record, "old-another gate")                # the walking simulation's answer alone is new
    assert cleared_since.passed(3) and cleared_since.passed(4) and not cleared_since.passed(5)


def test_the_programs_digest_keeps_the_walking_answer_apart(tmp_path):
    for name in ("a.py", "motions.json"):
        (tmp_path / name).write_text("1")
    first = stage.program_digest(tmp_path).split("-")
    (tmp_path / "walk_gate.json").write_text("{}")
    gated = stage.program_digest(tmp_path).split("-")
    (tmp_path / "motions.json").write_text("2")
    moved = stage.program_digest(tmp_path).split("-")
    assert first[0] == gated[0] != moved[0] and first[1] != gated[1] == moved[1]


@pytest.mark.parametrize("number", [2, 3, 4, 5, 6])
def test_each_stage_waits_for_the_one_before(tmp_path, number):
    rig, port = duck(tmp_path, number)
    (rig.record / "stages.json").unlink()
    from soduck.cli import stage_steps
    assert stage.run(number, stage_steps(number), rig) == 1
    stopped(rig, number, "stage 1 has not passed")
    assert not rig.hands.asked and not port.log


# ------------------------------------------------------------------ the walking script's own loop under a stage
@needs_upstream
def test_a_stage_drives_the_walking_script_itself(tmp_path, monkeypatch):
    """Rig.robot as on the Pi: upstream's script through soduck.walk, its policy running, on the simulated bus."""
    import numpy as np
    from soduck import bus as buslib
    from soduck import gamepad, walk
    from test_walk import OBS_SIZE, checkout, stand_ins
    rig, port = duck(tmp_path, 5)
    body = rig.body

    class Soles:
        def get(self):
            return np.array(body.feet)

    class Quiet:                                          # no gamepad: the stage types
        def __init__(self, *a, **k):
            self.latest = None

        def start(self):
            pass

        def rumble(self):
            pass

    upstream = checkout(tmp_path, "upstream")
    stand_ins(monkeypatch, upstream, Soles)

    class Imu(sys.modules["mini_bdx_runtime.raw_imu"].Imu):          # the rig's: hands that carry the robot turn it
        def get_data(self):
            read = np.array(body.imu())
            return {"gyro": read[:3], "accelero": read[3:]}
    monkeypatch.setitem(sys.modules, "mini_bdx_runtime.raw_imu", SimpleNamespace(Imu=Imu))
    (upstream / "scripts" / "imu_calib_data.pkl").write_bytes(b"")
    cleared(rig)
    rig.policy = tmp_path / "policy.onnx"
    rig.policy.write_bytes(b"stands still at the hub")
    policy_files(rig.policy)
    from soduck.hwi import HWI
    first, hub = HWI(bus=SimpleNamespace()).init_pos, dict(zip(config.STUDY_LEGS, LOADED[0]["walking"].hub[:10]))
    action = np.array([(hub.get(n, first[n]) - first[n]) / 0.25 for n in config.POLICY_JOINTS])
    seen = []
    monkeypatch.setitem(sys.modules, "mini_bdx_runtime.onnx_infer",
                        SimpleNamespace(OnnxInfer=lambda path, **kw: SimpleNamespace(infer=lambda obs: seen.append(len(obs)) or action.copy())))
    rig.gate = json.loads(rig.gate_file.read_text())
    monkeypatch.setattr(buslib, "open_serial", lambda *a, **k: port)
    monkeypatch.setattr(gamepad, "Device", Quiet)
    monkeypatch.setattr(walk, "I2C_DEVICE", str(rig.config))
    monkeypatch.setattr(walk, "time", SimpleNamespace(time=lambda: rig.now, monotonic=lambda: rig.now, perf_counter=lambda: rig.now,
                                                      sleep=lambda s: rig.pass_time(config.LOOP_S)))
    rig.scripts, rig.port = upstream / "scripts", str(rig.config)
    rig.robot = lambda drive: stage.Rig.robot(rig, drive)
    monkeypatch.chdir(tmp_path)
    body.feet = (True, True)
    steps = [s for s in stage_robot.STAGES[5] if s.key in ("stop", "stand", "off")]
    assert stage.run(5, steps, rig) == 0, tail(rig)
    walked = filed(rig.folder / "stand.jsonl.gz")
    assert sum(r["policy"] for r in walked) >= 45 and set(seen) == {OBS_SIZE}
    assert any("walked 0.0 h since the last inspection" in t for t in rig.said) and not any("Before you walk" in t or "It has walked." in t for t in rig.said)
    assert json.loads((tmp_path / "soduck_hours.json").read_text())["walked_s"] == pytest.approx(sum(r["policy"] for r in walked) * config.LOOP_S, abs=0.1)     # saved as the drive closes
    assert Path.cwd() == rig.scripts                                        # upstream's script reads files of its own by their bare names


def test_a_pause_that_took_effect_before_the_link_went_is_not_typed_again(tmp_path):
    from soduck.drive import Drive
    from types import SimpleNamespace as NS
    machine, link = NS(paused=False), NS(lost=False)
    drive = Drive.__new__(Drive)
    drive.lines, drive.heard, drive.controller, drive.halted = [], [], NS(machine=machine, link=link, powered=True, pad=object()), False
    drive.linked = lambda: setattr(link, "lost", False)
    typed = []

    def cycle():
        while drive.lines:
            typed.append(drive.lines.pop(0))
            machine.paused, link.lost = not machine.paused, True
    drive.cycle = cycle
    drive.type("pause", lambda: machine.paused is True, "the pause", 1.0)
    assert machine.paused is True and typed == ["pause"]


def test_a_battery_that_sags_in_a_jog_of_stage_3_is_named(tmp_path, monkeypatch):
    """The refused jog is dropped. The stage waited for it for 40 s, and then said that the guard had never refused."""
    rig, port = duck(tmp_path, 3)
    real = stage_arm.jog_until_refused

    def sags(drive, *args, **kwargs):
        cycle, count = drive.cycle, []

        def one():
            count.append(1)
            for s in port.servos.values():
                s.set("Present_Voltage", 69 if 20 < len(count) <= 250 else 78)
            return cycle()
        drive.cycle = one
        return real(drive, *args, **kwargs)
    monkeypatch.setattr(stage_arm, "jog_until_refused", sags)
    assert take(rig, 3, "refusals") != 0
    record = stopped(rig, 3, "battery low")
    assert "Charge the battery" in record["do"], record["do"]


def test_every_jog_of_stage_3_keeps_the_guards_own_support(tmp_path, monkeypatch):
    """Free control runs at the hub before the first of them, and took the new figure only when it started again."""
    kept, real = [], stage_arm.jog_until_refused
    monkeypatch.setattr(stage_arm, "jog_until_refused", lambda drive, *args, **kwargs: (real(drive, *args, **kwargs), kept.append(drive.machine.free.keeps))[0])
    rig, _ = duck(tmp_path, 3)
    assert take(rig, 3, "refusals") == 0, tail(rig)
    assert kept == [(0.005, 0.005)] * 7


@pytest.mark.parametrize("unseen", ["arm against itself", "body or legs"])
def test_the_guard_has_to_see_the_robot_and_not_only_its_support(tmp_path, monkeypatch, unseen):
    """With what free control keeps on the feet, five of the six jogs ended at the support, so this passed with a guard that sees no body.
    With the guard's own support none of the six ended at the body, so it still passed with one that sees the arm and no body."""
    from soduck import guard
    real, words = guard.Arm.check, f"comes to {unseen!r} first: no"

    def blind(self, *args, **kwargs):
        found = real(self, *args, **kwargs)
        reasons = [r for r in found[1] if r != unseen]
        return (not reasons, reasons, *found[2:])
    monkeypatch.setattr(guard.Arm, "check", blind)
    rig, _ = duck(tmp_path, 3)
    assert take(rig, 3, "refusals") != 0 and any(words in t for t in rig.said), tail(rig)


def test_stage_5_does_not_walk_on_soles_that_read_off_level(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    down = rig.hands.answers["Set it down on the floor"]
    rig.hands.answers["Set it down on the floor"] = lambda p: (down(p), setattr(rig.body, "tilt", 6.0))[0]
    assert take(rig, 5) == 1
    stopped(rig, 5, "a sole reads nose up or down off level by at most: 5.")


@pytest.mark.parametrize("looks, limit, words", [
    (lambda hub: hub * math.nan, {}, "posture by at most: nan"), (lambda hub: hub + 1.7, {}, "posture by at most: 97"),
    (lambda hub: hub + 0.7, {"look_ahead_deg_max": 30}, "posture by at most: 40")], ids=["no number", "wild", "past the simulation's"])
def test_a_policy_that_goes_astray_on_the_robots_readings_never_has_the_legs(tmp_path, looks, limit, words):
    rig, _ = duck(tmp_path, 5)
    cleared(rig, **limit)
    rig.looks = looks
    assert take(rig, 5) == 1
    stopped(rig, 5, words)
    assert not any(r.get("policy") for r in rig.controller.recorder.rows)


def test_a_policy_that_does_not_answer_on_the_robots_readings_never_has_the_legs(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    rig.look = lambda drive, step: None
    assert take(rig, 5) == 1
    stopped(rig, 5, "answered on the robot's own readings for: 0")


@pytest.mark.parametrize("number", [4, 6])
@pytest.mark.parametrize("way", ["tilt", "side"])
def test_a_robot_set_down_leaning_is_not_taken_for_upright(tmp_path, number, way):
    """A foot on the cord, both switches closed. Its own first posture was the zero of every lean after it, so it passed at 20 degrees."""
    rig, _ = duck(tmp_path, number)
    down = rig.hands.answers["Set the robot down on the floor template"]
    rig.hands.answers["Set the robot down on the floor template"] = lambda p: (down(p) if callable(down) else down, setattr(rig.body, way, 6.0))[0]
    assert take(rig, number) == 1, tail(rig)
    stopped(rig, number, "the floor under it slopes by", "no cord, cable or fold lies under a foot")


@pytest.mark.parametrize("number, prompt", [(4, "arm comes off its pad"), (6, "arm comes off its pad"), (6, "Pickup 1")])
def test_a_robot_that_tips_after_it_was_set_down_is_seen_before_the_next_reach(tmp_path, number, prompt):
    """The first rows of a reach were its upright, so it reached leaning by 15 degrees and passed."""
    rig, _ = duck(tmp_path, number)
    before, told = rig.hands.answers.get(prompt), []

    def tips(text):
        told.append(text)
        rig.body.tilt = 15.0 if all(rig.body.feet) else 0.0
        return before(text) if callable(before) else before or ""
    rig.hands.answers = {prompt: tips} | rig.hands.answers | {prompt: tips}
    assert take(rig, number) == 1, tail(rig)
    assert told
    stopped(rig, number, "the floor under it slopes by", "no cord, cable or fold lies under a foot")


@pytest.mark.parametrize("number", [3, 4])
def test_a_servo_that_does_not_read_its_warmth_moves_nothing(tmp_path, number):
    rig, _ = duck(tmp_path, number)
    leg(rig, "left_knee").set("Present_Temperature", 0)
    assert take(rig, number) == 1, tail(rig)
    stopped(rig, number, "the coldest servo is 23", "servo 23 does not read its own warmth")


def in_a_walk(rig, after_s, act):
    """act() once, so long after the policy was first told to walk."""
    step, seen = rig.sim.step, []

    def stepped(dt):
        step(dt)
        if any(rig.told) and not seen:
            seen.append(rig.now)
        if len(seen) == 1 and rig.now - seen[0] > after_s:
            seen.append(rig.now)
            act()
    rig.sim.step = stepped


@pytest.mark.parametrize("name", ["left_hip_yaw", "right_ankle"])
def test_a_leg_servo_that_lets_go_in_a_walk_ends_that_walk(tmp_path, name):
    """The program's own look comes to each leg every ten seconds. The walk was filed as passed, and never walked again."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    in_a_walk(rig, 0.3, leg(rig, name).power_cycle)
    assert take(rig, 5) == 1, tail(rig)
    stopped(rig, 5, "torque")
    assert "walks" not in rig.progress.steps(5) and not rig.progress.parts(5)


def test_a_servo_whose_warmth_is_lost_in_a_walk_is_found_at_its_end(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    in_a_walk(rig, 0.3, lambda: leg(rig, "left_knee").set("Present_Temperature", 0))
    assert take(rig, 5) == 1, tail(rig)
    stopped(rig, 5, "the coldest servo is 23", "servo 23 does not read its own warmth")


def test_a_knee_too_warm_for_the_reach_costs_no_second_walk(tmp_path, monkeypatch):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)

    def warm(*_, **__):
        raise stage.Stop("the left knee is warm", "Let it cool")
    monkeypatch.setattr(stage_robot, "seen_to_stand", warm)
    assert take(rig, 5) == 1, tail(rig)
    assert "walks" in rig.progress.steps(5)


def test_a_walk_that_passed_is_not_asked_for_again_after_a_stop(tmp_path):
    """Each way of the ten warms the legs: begun from the first way each time, the last ones may never come."""
    rig, port = duck(tmp_path, 5)
    way = {"axis": "x", "sign": 1, "seconds": 2}
    cleared(rig, commands=[way | {"say": say} for say in ("to the north", "to the west", "to the south")])
    real, asked = rig.hands.answer, []

    def answer(text):
        asked.append(text)
        if "to the south" in text:
            raise KeyboardInterrupt
        return real(text)
    rig.hands.answer = answer
    assert take(rig, 5) == 1 and "walks" not in rig.progress.steps(5), tail(rig)
    assert set(rig.progress.parts(5)) == {"walk to the north", "walk to the west"}
    switch(port, False)                                  # the robot back on its stand, and the command again
    port_at_start(rig)
    rig.body.feet, rig.on_floor, rig.held, rig._bus, rig.live, rig.tethered = (True, True), None, None, None, False, False
    rig.body.presses.clear()
    asked.clear()
    rig.hands.answer = lambda text: (asked.append(text), real(text))[1]
    assert take(rig, 5) == 0, tail(rig)
    assert not any("to the north" in q or "to the west" in q for q in asked) and any("to the south" in q for q in asked)


def test_a_leg_joint_that_stands_still_in_a_walk_is_found(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    servo_ = leg(rig, "left_hip_yaw")
    step = servo_.step

    def held(dt):
        at = servo_.true_position
        step(dt)
        if any(rig.told):
            servo_.true_position = at
            servo_.set("Present_Position", int(at))
    servo_.step = held
    assert take(rig, 5) == 1, [r for r in rig.verdict(5)[1]["readings"] if "moves with" in r["name"]]
    stopped(rig, 5, "every leg joint moves with its goal", "left_hip_yaw", "run stage 3 again")
    assert not rig.progress.passed(3)                    # a hip's zero that has moved shows nowhere in stage 5


def test_stage_5_does_not_walk_on_soles_that_read_apart(tmp_path):
    """Each within 4.5 deg of level, and more than 4 deg between the two: the ankles give in opposite directions."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    down = rig.hands.answers["Set it down on the floor"]

    def twisted(p):
        for name, nm in (("left_ankle", 0.65), ("right_ankle", -0.65)):
            servo(rig, config.LEG_IDS[name]).external_nm = lambda _, nm=nm: nm
        return down(p)
    rig.hands.answers["Set it down on the floor"] = twisted
    assert take(rig, 5) == 1, tail(rig)
    stopped(rig, 5, "the soles' twist has changed since stage 3 by")


def test_a_new_run_reads_the_soles_again_before_the_reach_after_the_walks(tmp_path):
    """The walks passed in an earlier run, and an ankle's horn has slipped since: the legs held since the hub read their own goals and say nothing of it."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    set_down = [part for part in rig.hands.answers if "et it down on" in part]

    def slipped(p, was=None):
        for name, nm in (("left_ankle", 0.65), ("right_ankle", -0.65)):
            servo(rig, config.LEG_IDS[name]).external_nm = lambda _, nm=nm: nm
        return was(p) if callable(was) else was
    for part in set_down:
        rig.hands.answers[part] = lambda p, was=rig.hands.answers[part]: slipped(p, was)
    assert take(rig, 5, "after") == 1, tail(rig)
    stopped(rig, 5, "before the reach: the soles' twist has changed since stage 3 by")


def test_the_stand_is_not_judged_by_what_was_read_on_held_legs(tmp_path):
    """A foot switch that opens just after the policy starts: nothing is read then, however long the person waited before."""
    rig, port = duck(tmp_path, 5)
    cleared(rig)
    seen = [0]

    def step(dt, real=port.step):
        real(dt)
        drive = rig.held
        if drive is not None and drive.rows and drive.rows[-1].get("policy"):
            seen[0] += 1
            if seen[0] == 8:
                rig.body.feet = (True, False)
    rig.hands.answers["Three seconds after Enter the policy runs, and the robot stands by itself for ten"] = lambda p: [rig.held.cycle() for _ in range(45)] and None
    port.step = step
    assert take(rig, 5) == 1 and seen[0] > 100
    stopped(rig, 5, "a sole reads nose up or down off level by at most: nan")


def test_a_tilt_that_is_not_a_number_is_not_left_out():
    from soduck.stage_robot import walk_figures
    row = dict(policy=True, load={i: 0 for i in config.ARM_IDS.values()})
    rows = [row | dict(imu=[0, 0, 0, 0, 0, 9.81])] * 30 + [row | dict(imu=[0, 0, 0, 0, 0, 0])] * 30
    limits = {i: 1000 for i in config.ARM_IDS.values()}
    assert math.isnan(walk_figures(rows, limits)["tilt_deg"]) and walk_figures(rows[:30], limits)["tilt_deg"] == 0.0


def test_a_gyro_that_tells_no_number_is_not_read_as_level_nor_a_pause_as_tilt():
    from soduck.stage_robot import walk_figures
    row, limits = dict(policy=True, load={i: 0 for i in config.ARM_IDS.values()}), {i: 1000 for i in config.ARM_IDS.values()}
    at = lambda deg, k, gyro=0.0: row | dict(t=k * config.LOOP_S, imu=[gyro, 0, 0, 0, 9.81 * math.sin(math.radians(deg)), 9.81 * math.cos(math.radians(deg))])        # noqa: E731
    assert not walk_figures([at(0, k, math.nan if k == 5 else 0.0) for k in range(10)] + [at(40, k) for k in range(10, 160)], limits)["tilt_deg"] < 35
    going = lambda start: [at(min(15.0, 0.6 * k), start + k, math.radians(30) if 0 < k <= 25 else 0.0) for k in range(75)]        # noqa: E731
    assert walk_figures(going(0) + going(300), limits)["tilt_deg"] == pytest.approx(15, abs=0.5)               # set upright in the pause


def test_the_steps_of_a_walk_are_not_read_as_tilt():
    """Pushes of half a g sideways, a fifth of a second long each way, on a level trunk that stood still before; and a trunk that really goes over to 30 degrees in one second."""
    from soduck.stage_robot import walk_figures
    row, limits = dict(policy=True, load={i: 0 for i in config.ARM_IDS.values()}), {i: 1000 for i in config.ARM_IDS.values()}
    shaken = [row | dict(imu=[0, 0, 0, 0, 4.9 * (0 if k < 25 else 1 if (k // 10) % 2 else -1), 9.81]) for k in range(200)]
    assert walk_figures(shaken, limits)["tilt_deg"] < 14                         # the accelerometer alone: 26.5
    angles = [math.radians(min(30.0, max(0.0, 0.6 * (k - 25)))) for k in range(85)]             # it stands for half a second first
    rate = math.radians(30.0)
    for sign in (1, -1):
        tipped = [row | dict(imu=[sign * rate if 25 < k <= 75 else 0, 0, 0, 0, sign * 9.81 * math.sin(a), 9.81 * math.cos(a)]) for k, a in enumerate(angles)]
        assert walk_figures(tipped, limits)["tilt_deg"] == pytest.approx(30, abs=1)


def test_a_walk_that_ends_with_a_silent_leg_servo_steps_on_until_a_hand_can_have_the_robot(tmp_path):
    rig, port = duck(tmp_path, 5)
    cleared(rig)
    walking(rig, {"left_y": -0.8}, 60.0)
    count, held = [0], []

    def step(dt, real=port.step):
        real(dt)
        drive = rig.held
        if drive is not None and drive.rows and drive.rows[-1].get("policy") and (drive.rows[-1].get("command") or [0])[0] > 0.05:
            count[0] += 1
        if count[0] == 30 and not held:
            held.append(drive)
            servo(rig, config.LEG_IDS["left_knee"]).mute = True
    port.step = step
    assert take(rig, 5) == 1
    assert any("Take hold of the robot by its body" in t for t in rig.said)
    rows = [r for r in held[0].rows if r.get("command") is not None][-400:]
    on = [r for r in rows if r["policy"] and r["command"][0] == pytest.approx(0.08)]
    assert 2.5 < len(on) * config.LOOP_S < 3.5
    assert rows[-1]["policy"] is False and held[0].machine.paused


def test_a_usb_port_that_fails_before_a_drive_runs_is_told_as_the_cable(tmp_path):
    """Found by random_stages.py: it was told as a fault of the command itself, to be brought to the builder."""
    rig, port = duck(tmp_path, 4)

    def gone(*_):
        raise OSError("device reports readiness to read but returned no data")
    rig.hands.answers["Press the stop."] = lambda p: setattr(port, "write", gone)
    assert take(rig, 4) == 1
    assert "USB cable" in stopped(rig, 4, "USB port fails")["do"] and not (rig.folder / "error.txt").exists()


@pytest.mark.parametrize("breaks, words, do", [
    pytest.param(lambda port: setattr(port, "write", lambda *_: (_ for _ in ()).throw(OSError("gone"))), "USB port fails", "USB cable", id="the port"),
    pytest.param(lambda port: switch(port, False), "no servo answers", "If the stop is pressed", id="the stop"),
    pytest.param(lambda port: setattr(port.servos[22], "mute", True), "servos not answering: [22]", "plugs of that servo", id="one servo")])
def test_servos_that_fall_silent_under_a_drive_are_told_by_their_cause(tmp_path, breaks, words, do):
    rig, port = duck(tmp_path, 4)
    when(rig, "study 20:", lambda r: breaks(port))
    assert take(rig, 4, "study") == 1
    assert do in stopped(rig, 4, words)["do"]


@pytest.mark.parametrize("counts, code", [(3.0, 0), (0.1, 1)])
def test_a_stage_5_that_goes_on_at_its_walks_has_the_robot_stand_first(tmp_path, counts, code):
    """Found by random_stages.py: the first stand, in which the program reads the soles, was passed before. The stick pushed at once was a walk too short."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    rig.hands.answers["press A on the gamepad and let it go"] = lambda p: rig.body.presses.extend(
        [("A", {}, 0.1), (None, {}, counts), (None, {"left_y": -0.8}, 2.2), (None, {}, 60.0)])
    assert take(rig, 5, "walks") == code, tail(rig)
    assert any("count to four" in t.lower() for t in rig.hands.asked)
    if code:
        assert "count to four" in stopped(rig, 5, "walked")["do"]


def test_a_leg_joint_that_something_holds_as_the_legs_change_is_named(tmp_path):
    """Found by random_stages.py: 'the feet are off their place', and a session with the builder to find out which."""
    rig, port = duck(tmp_path, 3)
    ankle = port.servos[config.LEG_IDS["left_ankle"]]

    def held(r):
        at = ankle.true_position
        ankle.step = lambda dt: ankle.set("Present_Position", int(at))
    when(rig, "to their other stance", held)
    assert take(rig, 3, "walking") == 1
    record = stopped(rig, 3, "something holds servo 24", "left_ankle")
    assert "a cable" in record["do"]


def test_a_leg_joint_that_gives_way_as_the_legs_have_changed_is_named(tmp_path):
    rig, port = duck(tmp_path, 3)
    when(rig, "at the other stance's hub", lambda r: gives_way(port.servos[config.LEG_IDS["left_ankle"]], 7.0))
    assert take(rig, 3, "walking") == 1
    record = stopped(rig, 3, "stance, the legs off theirs")
    assert "left_ankle" in record["do"] and "a cable" in record["do"]


def test_the_stop_pressed_in_a_walk_is_not_told_as_one_servo(tmp_path):
    rig, port = duck(tmp_path, 5)
    cleared(rig)
    walk = rig.hands.answers["press A on the gamepad and let it go"]
    cycles = []

    def cut(dt, step=port.step):
        step(dt)
        cycles.append(rig.held is not None and rig.held.machine.mode == "walk" and not rig.held.machine.paused)
        if sum(cycles) == 100:
            switch(port, False)
    port.step = cut
    rig.hands.answers["press A on the gamepad and let it go"] = lambda p: walk(p)
    assert take(rig, 5, "walks") == 1
    assert "If the stop is pressed" in stopped(rig, 5, "no servo answers")["do"] and not any("servo 20: " in t for t in rig.said)


@pytest.mark.parametrize("number, prompt", [(4, "Release the stop"), (4, "Release it again")])
def test_a_stop_that_stays_in_is_told_as_the_stop(tmp_path, number, prompt):
    rig, port = duck(tmp_path, number, answers={prompt: lambda p: None})
    if prompt == "Release the stop":
        switch(port, False)
    assert take(rig, number) == 1
    assert "If the stop is pressed" in stopped(rig, number, "no servo answers")["do"]


@pytest.mark.parametrize("joint, do", [("right_hip_pitch", "holds a leg joint"), ("shoulder_yaw", "touches the arm")])
def test_a_joint_that_is_off_at_the_hub_is_named(tmp_path, monkeypatch, joint, do):
    rig, port = duck(tmp_path, 4)
    from soduck import drive
    settle = drive.Drive.settle

    def settled(d, what):
        settle(d, what)
        if what == "the hub" and any("study 20: the arm off" in t for t in rig.said):
            servo = port.servos[{**config.LEG_IDS, **config.ARM_IDS}[joint]]
            at = servo.true_position + 8 * 4096 / 360
            servo.step = lambda dt: servo.set("Present_Position", int(at))
            servo.step(0)
            d.controller.hwi.read()
    monkeypatch.setattr(drive.Drive, "settle", settled)
    assert take(rig, 4, "study") == 1
    assert do in stopped(rig, 4, f"the hub: {joint} stands")["do"]


@pytest.mark.parametrize("asked, row, do", [
    ("Look at the neck mount", "Is it whole, with no crack", "the second mount goes in"), ("Lay a fingernail", "Does the bar stay still", "the bar has cracked through"),
    ("rock the mount", "Is it free of any knock", "four neck screws")])
def test_a_crack_after_the_first_walks_ends_the_walking(tmp_path, asked, row, do):
    rig, port = duck(tmp_path, 5)
    rig.hands.answers[asked] = "n"
    assert stage.run(5, [s for s in stage_robot.STAGES[5] if s.key == "mount"], rig) == 1
    assert do in stopped(rig, 5, row)["do"]
    assert stage_robot.STAGES[5][-1].key == "mount" and stage_robot.STAGES[5][-1].every


@pytest.mark.parametrize("at, name, do", [("rock the mount gently", "free of any knock", "at the brackets with their screws"),
                                          ("Now the two other parts", "Are both whole", "Changing the forearm link and the shoulder part")])
def test_a_knock_or_a_crack_in_the_arms_own_parts_ends_the_walking_too(tmp_path, at, name, do):
    rig, _ = duck(tmp_path, 5)
    rig.hands.answers[at] = "n"
    assert stage.run(5, [s for s in stage_robot.STAGES[5] if s.key == "mount"], rig) == 1
    assert do in stopped(rig, 5, name)["do"]


def test_a_stage_5_that_stopped_after_its_walks_begins_with_the_look_at_the_mount(tmp_path):
    rig, port = duck(tmp_path, 5)
    cleared(rig)
    rig.hands.asked.clear()
    look = "Look at the neck mount"

    def ctrl_c(_):
        raise KeyboardInterrupt
    when(rig, "From Walk to Arm and back", ctrl_c)              # after the walks
    assert take(rig, 5) == 1 and not any(look in t for t in rig.hands.asked)
    again = [s for s in stage_robot.STAGES[5] if s.key == "again"]
    for asked in (1, 1):                                         # and once it was looked at, not again
        assert stage.run(5, again, rig) in (0, 1)
        assert sum(look in t for t in rig.hands.asked) == asked


LEVEL = [0.0, 0.0, 0.0, 0.0, 0.0, 9.81]


def test_a_missing_foot_reading_is_no_step():
    rows = [{"feet": f, "imu": LEVEL} for f in ([True, True], [True, True], None, None, None, None, None, [True, True]) * 4]
    assert stage_robot.steps_of(rows)["lifts"] == 0


def test_one_jolt_does_not_make_a_dead_axis_live():
    rows = [{"feet": [True, True], "imu": [0.3 * math.sin(n / 4), 0.3 * math.cos(n / 4), 0.0 if n != 77 else 2.0, 0.0, 0.0, 9.81]} for n in range(250)]
    assert stage_robot.steps_of(rows)["gyro_rad_s"] < stage_robot.GYRO_RAD_S


def test_only_the_cycles_in_which_the_policy_ran_count():
    held = types.SimpleNamespace(walk_share=1.0, limits=None)
    forward = {"say": "forward", "axis": "x", "sign": 1, "speed": 0.5}
    rows = [{"policy": p, "command": [0.15, 0.0, 0.0]} for p in (True, False, True)]
    assert len(stage_robot.on_command_rows(rows, held, forward)) == 2


def test_a_turn_the_wrong_way_does_not_pass(tmp_path):
    """The sign was in the check, and no test needed it."""
    rig, _ = duck(tmp_path, 5)
    round_to_its_left(rig)
    rig.gyro_axes = (1.0, 1.0, -1.0)
    rig.gate_file.write_text(rig.gate_file.read_text().replace('"seconds": 2}', '"seconds": 3}'))
    walking(rig, {"right_x": -0.9}, 3.4)
    assert take(rig, 5) == 1, tail(rig)
    stopped(rig, 5, "turned that way by")


def test_the_first_stand_is_on_the_mat_and_the_walks_on_the_bare_floor(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    assert take(rig, 5) == 0, tail(rig)
    asked = [next(n for n, t in enumerate(rig.hands.asked) if words in t) for words in (
        "Choose the place and measure it", "lay the thin board on its middle", "on the board on the mat", "ten seconds: by then",
        "clear of the mat, facing the clear side", "Now take up the mat", "walk it forward")]
    assert asked == sorted(asked)                        # nothing stands on a floor that nobody has measured
    assert sum("take up the mat" in t for t in rig.hands.asked) == 1


def test_a_run_that_begins_with_the_walks_goes_to_the_bare_floor_at_once(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    assert take(rig, 5, "stop", "walks", "off") == 0, tail(rig)
    assert not any("clear of the mat" in t or "on the board on the mat" in t for t in rig.hands.asked)
    asked = [next(n for n, t in enumerate(rig.hands.asked) if words in t) for words in ("Choose the place and measure it", "on the place that you measured, facing")]
    assert asked == sorted(asked)


def test_a_foot_that_is_not_down_beside_the_mat_stops_the_stage(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    rig.hands.answers["set it down on the place that you measured, clear of the mat"] = lambda p: setattr(rig.body, "feet", (True, False))
    assert take(rig, 5) == 1
    stopped(rig, 5, "on the bare floor both foot switches are closed")
    assert sum("A foot switch is open. Lift the robot once more" in t for t in rig.hands.asked) == 2


def test_a_foot_that_comes_down_at_the_second_try_goes_on(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    rig.hands.answers["set it down on the place that you measured, clear of the mat"] = lambda p: setattr(rig.body, "feet", (True, False))
    rig.hands.answers["set it down on that place anew"] = lambda p: setattr(rig.body, "feet", (True, True))
    assert take(rig, 5) == 0, tail(rig)


def test_a_robot_that_steps_on_its_spot_is_seen_by_the_person_alone(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    rig.hands.answers["by the length of its foot"] = lambda p: "n"
    assert take(rig, 5) == 1
    stopped(rig, 5, "Did it go forward", "on its spot")


def test_a_walk_to_its_side_is_asked_about_too(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig, commands=[{"say": "sideways to its left", "axis": "y", "sign": 1, "seconds": 2}])
    walking(rig, {"left_x": -0.9}, 2.4)
    rig.hands.answers["by the length of its foot"] = lambda p: "n"
    assert take(rig, 5) == 1, tail(rig)
    stopped(rig, 5, "Did it go sideways to its left", "on its spot")


def test_the_second_look_at_the_soles_on_the_mat_stays_on_the_board(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    rig.hands.answers["Three seconds after Enter the policy runs, and the robot stands by itself for ten"] = lambda p: setattr(rig.body, "feet", (True, False))
    take(rig, 5, "stand")
    again = [t for t in rig.hands.asked if "The soles could not be read" in t]
    assert again and "board" in again[0] and "level floor" not in again[0], again


def test_the_person_is_told_where_to_be_for_each_way_the_robot_goes(tmp_path):
    """Backward it comes at whoever stands behind it, and in a turn the cord of one who stands still winds round the arm."""
    words = {("x", 1): "Walk along behind it", ("x", -1): "comes towards you", ("y", 1): "to that side with it", ("y", -1): "to that side with it",
             ("yaw", 1): "Go round with it", ("yaw", -1): "Go round with it"}
    said = []
    rig = types.SimpleNamespace(ask=said.append)
    drive = types.SimpleNamespace(rows=[], cycle=lambda: {}, controller=types.SimpleNamespace(raw=(9.0, 9.0), floor=(0.0, 0.0), walk_share=1.0, limits=None))
    for (axis, sign), where in words.items():
        assert stage_robot.walk_it(rig, drive, {"say": "that way", "axis": axis, "seconds": 5}, stage_robot.AXES[axis], sign) is None
        assert where in said[-1] and "press A on the gamepad and let it go" in said[-1] and "press the stop" in said[-1]
    assert "never by its arm" in said[0] and all(len(t) < 0.7 * len(said[0]) for t in said[1:]), [len(t) for t in said]       # the whole of it once


def test_a_stage_left_at_a_prompt_before_the_servos_take_hold_says_what_to_press(tmp_path):
    """It said: what the line above says. The line above said: release the stop."""
    rig, _ = duck(tmp_path, 4)

    def leaves(prompt):
        raise KeyboardInterrupt
    rig.hands.answers["Hold a ruler to both of the template's bars"] = leaves
    assert take(rig, 4) == 1
    stopped(rig, 4, "ended by hand", "Press the stop and leave it pressed")
    assert not any("Then lift the robot" in t for t in rig.said)
