"""A stop that sends the person to a screw or to a new part: what was measured with the old one counts no more."""
import itertools
import json
import math
import time
from types import SimpleNamespace

import numpy as np
import pytest

from soduck import config, handover, stage, stage_robot
from test_stage_arm import bench, only
from test_stage_robot import cleared, duck, in_a_walk, leg, servo, tail, take


@pytest.mark.parametrize("question, first", [("no crack and no white line", 1), ("stay still under the nail", 1), ("free of any knock or click", 1), ("Are both whole", 2)])
def test_a_part_that_cracked_takes_the_stages_back_that_its_change_undoes(tmp_path, question, first):
    """The same command, with a yes, gave PASS on the arm just put back on."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    real = rig.hands.answer
    rig.hands.answer = lambda text: (real(text), "n")[1] if question in text else real(text)
    assert take(rig, 5) == 1, tail(rig)
    assert [n for n in range(1, 6) if rig.progress.passed(n)] == list(range(1, first))
    assert f"Then take stage {first} again, and those after it." in rig.said[-1] and "same command" not in rig.said[-1]
    assert take(rig, 5) == 1 and f"stage {first} has not passed" in rig.said[-1]


def a_leg_off_its_goal(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    servo_ = leg(rig, "left_hip_yaw")
    step, begun = servo_.step, []

    def slipped():
        begun.append(servo_.true_position + 14 * 4096 / 360)

    def held(dt):
        step(dt)
        if begun:
            servo_.true_position = begun[0]
            servo_.set("Present_Position", int(begun[0]))
    servo_.step = held
    rig.on_say["walking 20: the arm off"] = lambda _: slipped()
    assert take(rig, 5) == 1, tail(rig)
    assert "off its goal" in tail(rig) and "horn" in tail(rig)
    return rig


@pytest.mark.parametrize("answer, passes", [("n", False), ("y", True)])
def test_after_a_stop_over_a_legs_joint_the_next_command_asks_for_its_horn(tmp_path, answer, passes):
    """A hip's zero that has moved in yaw shows in nothing that is read later: 3.5 degrees passed."""
    rig = a_leg_off_its_goal(tmp_path)
    assert rig.progress.passed(3) and rig.progress.asks() == ["horn"]
    real, asked = rig.hands.answer, []
    rig.hands.answer = lambda text: (asked.append(text), answer)[1] if "are the legs' servos and horns as they were" in text else real(text)
    take(rig, 5)
    assert len(asked) == 1 and not rig.progress.asks()
    assert rig.progress.passed(3) is passes
    if not passes:
        assert "stage 3 has not passed" in rig.said[-1] and "Run stage 3 first" in rig.said[-1]


def test_the_pass_of_stage_2_does_not_come_back_out_of_the_pcs_old_file(tmp_path):
    """It is looked at before each stage from 3 on, and gave back what the cracked link had taken: stage 3 passed on an arm that nobody had measured."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    kept, data = stage.Progress(rig.record, stage.program_digest()), json.loads(rig.config.read_text())
    (rig.record / "stage2").mkdir(exist_ok=True)
    (rig.record / "stage2" / handover.FILE).write_text(json.dumps({"after": kept.data["passed"]["1"], "passed": kept.data["passed"]["2"], "config": {k: data[k] for k in handover.FOUND}}))
    real = rig.hands.answer
    rig.hands.answer = lambda text: (real(text), "n")[1] if "Are both whole" in text else real(text)
    assert take(rig, 5) == 1, tail(rig)
    kept = stage.Progress(rig.record, stage.program_digest())
    assert not handover.to_pi(rig.record, rig.config, kept, lambda text: None) and not kept.passed(2)
    anew = json.loads((rig.record / "stage2" / handover.FILE).read_text())
    (rig.record / "stage2" / handover.FILE).write_text(json.dumps(anew | {"passed": anew["passed"] | {"at": "later"}}))      # taken again
    kept.ask("arm", "forearm", "shoulder", "body")
    assert handover.to_pi(rig.record, rig.config, kept, lambda text: None) and kept.passed(2)
    assert kept.asks() == ["body"]                        # the rest is measured: asked again after each new stage 2, it would never end


def test_a_silent_leg_servo_may_have_been_replaced(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    rig.on_say["] From Walk to Arm and back"] = lambda r: setattr(leg(r, "left_knee"), "mute", True)
    assert take(rig, 5) == 1, tail(rig)
    assert "servo 23" in rig.said[-1] and "Inside the body" in rig.said[-1] and rig.progress.asks() == ["arm", "horn"]


def test_a_silent_arm_servo_asks_for_the_arm_and_not_for_the_legs(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    rig.on_say["] From Walk to Arm and back"] = lambda r: setattr(servo(r, 42), "mute", True)
    assert take(rig, 5) == 1 and rig.progress.asks() == ["arm"], tail(rig)


def test_another_gamepad_than_stage_1_learned_starts_nothing(tmp_path):
    """Its left stick may count the other way: pushed forward, the robot was told to walk back."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    (rig.record / "stage1").mkdir(exist_ok=True)
    (rig.record / "stage1" / "gamepad.json").write_text(json.dumps({"name": "one"}))
    real = rig.robot

    def robot(drive):
        real(drive)
        rig.pad.name = names.pop(0)
    rig.robot, names = robot, ["another", "one"]
    assert take(rig, 5) == 1 and "another gamepad than stage 1 learned: another in place of one" in rig.said[-1], tail(rig)
    rig.held = None
    assert take(rig, 5) == 0, tail(rig)


def test_another_gamepad_taken_up_in_a_walk_ends_the_stage(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)

    def swap():
        rig.pad.name, rig.pad.stranger = "one", "another"
    in_a_walk(rig, 0.5, swap)
    assert take(rig, 5) == 1, tail(rig)
    assert "another gamepad, another, and stage 1 learned the controls of one" in rig.said[-1] and "stage.sh gamepad" in rig.said[-1]


def test_the_question_for_the_horns_outlives_the_command(tmp_path):
    kept = stage.Progress(tmp_path, "a digest")
    kept.ask("horn")
    assert stage.Progress(tmp_path, "a digest").asks() == ["horn"]


def test_a_gamepad_that_sleeps_as_the_arm_is_steered_to_the_guard_is_asked_for(tmp_path):
    """The guard was blamed: "never refused", and a session to be started."""
    rig, _ = duck(tmp_path, 3)

    def back(r):
        r.pad_gone = False
        r.body.presses[:] = [("A", {}, 0.2)]
    rig.on_say["The gamepad's link is lost"] = back
    rig.on_say["] The guard near the body"] = lambda r: setattr(r, "pad_gone", True)
    assert take(rig, 3, "refusals") == 0, tail(rig)
    assert any("The gamepad's link is lost" in t for t in rig.said)


PLUGS = stage.PLUGS


@pytest.mark.parametrize("what, do, keys", [
    ("all seventeen servos answer: no (silent: [20])", PLUGS, ["arm", "body", "horn"]), ("servo 20: torque off by itself", "Let it cool", ["horn"]), ("servo 42 did not answer for 0.25 s", PLUGS, ["arm"]),
    ("all seventeen servos answer: no (silent: [40, 41, 42, 43, 44, 45, 46])", PLUGS, ["arm", "lead"]), ("no servo answers", stage.ALL_SILENT, []),
    ("standing: cycles in which an answer had to be asked for twice: 80 of 500", PLUGS, ["arm", "horn"]), ("walking 20: servo 42 did not answer", PLUGS, ["arm"]),
    ("the drop along the arm: 0.50 V", "make the arm's lead anew from a spare cable", ["lead"]), ("the servo board's USB port fails", stage.USB_CABLE, ["arm", "body"]),
    ("both foot switches close on the blocks: no", "If one switch stays open, check its plug at the Pi (MAINTENANCE.md, Inside the body)", ["arm", "body"]),
    ("forward: stands still after: nan s", stage_robot.TREMBLES, ["horn"]),
    ("walking 20: a sole off the floor for: 0.12 s (at most 0.1 wanted)", "The next time, set both soles flat", []),
    ("the floor slopes by: 3.90 deg", stage_robot.SAME_SLOPE, ["arm", "body"]), ("the left foot's switch open for: 4.00 s", stage_robot.SWITCH_OPEN, ["arm", "body"]),
    ("standing: cycles in which an answer had to be asked for twice: 80 of 500", stage.NOISE, ["arm"]),
    ("left_hip_yaw: its zero would be +22.0 degrees", "take that servo out once more, bash robot/stage.sh prepare left_hip_yaw turns it", ["arm", "body", "horn"]),
    ("left_hip_pitch: its zero would be +22.0 degrees", "take that servo out once more, bash robot/stage.sh prepare left_hip_pitch turns it", ["arm", "horn"]),
    ("right_knee: its zero would be +22.0 degrees", "take that servo out once more, bash robot/stage.sh prepare right_knee turns it", ["horn"]),
    ("the servos' voltage readings agree within (the furthest is 20): 1.00 V", "The Duck switched off, press home the plugs of servo 20 and of the one before it", ["arm", "horn"]),
    ("forward: servo 12, or one behind it, reads lower", "press that servo's plugs home and those of the one before it", ["arm", "horn"]),
    ("servo 23: torque off by itself (undervoltage)", "Nothing blocked that servo. So push its plugs home at both ends", ["arm", "horn"]),
    ("no IMU reading for 0.20 s", "Press the Pi's expansion board onto its header", ["body"])])
def test_what_a_stop_sends_the_person_to(what, do, keys):
    assert sorted(stage.sent_to(stage.Stop(what, do))) == keys
    assert stage.sent_to(stage.Stop(what, do), 2) <= {"arm"} | ({"body"} if "[20]" in what else set())


@pytest.mark.parametrize("key, first", [(k, v[0]) for k, v in stage.TOUCHED.items() if k != "fell"])
def test_what_was_touched_takes_its_stages_back_and_what_was_not_takes_none(tmp_path, key, first):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    question, real = stage.TOUCHED[key][1], rig.hands.answer
    for answer in ("y", "n"):
        stage.Progress(rig.record, stage.program_digest()).ask(key)
        rig.hands.answer = lambda text, answer=answer: answer if question in text else real(text)
        assert take(rig, 5) == (answer == "n"), tail(rig)
        kept = stage.Progress(rig.record, stage.program_digest())
        assert not kept.asks() and [n for n in (1, 2, 3, 4) if kept.passed(n)] == [n for n in (1, 2, 3, 4) if answer == "y" or n < first]
    assert f"Run stage {first} first" in rig.said[-1]


def test_a_new_part_is_asked_for_until_the_stages_were_taken(tmp_path, monkeypatch):
    from soduck import cli
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    said = []
    args = cli.parser().parse_args(["changed", "all", "--file", str(tmp_path / "hours.json")])
    assert cli.cmd_changed(args, said.append) == 0 and "Now stage 1, with the arm still off" in said[-1]
    assert stage.Progress(tmp_path, stage.program_digest()).asks() == ["mount"]
    args = cli.parser().parse_args(["changed", "forearm", "--file", str(tmp_path / "hours.json")])
    assert cli.cmd_changed(args, said.append) == 0 and "Now stage 1, with the arm still off" in said[-1]       # a second answer sent past the first one's stage 1
    kept = stage.Progress(tmp_path, stage.program_digest())
    assert kept.asks() == ["forearm", "mount"]
    kept.withdraw(2)
    assert kept.asks() == ["mount"]
    kept.withdraw(1)
    assert not kept.asks()
    assert cli.cmd_changed(args, said.append) == 0 and said[-1].startswith("With the arm back on: stages 2 and 3")


def test_the_walking_program_walks_only_a_robot_that_was_brought_up(tmp_path):
    kept = stage.Progress(tmp_path, stage.program_digest())
    why = lambda: stage.not_brought_up(tmp_path) or ""      # noqa: E731
    assert "stage 1 has not passed" in why()
    for n in range(1, 6):
        kept.set_passed(n, f"day {n}")
    assert not why()
    kept.digest = "another"                              # an update of the program
    kept.set_passed(3, "day 3")
    assert "stage 3 passed with another version" in why()
    kept.digest = stage.program_digest()
    for n in range(3, 6):
        kept.set_passed(n, f"day {n}")
    kept.ask("horn")
    assert "bash robot/stage.sh walk asks" in why()
    kept.asked("horn")
    kept.set_floor(5)
    assert "on the floor" in why()
    kept.set_fell(5)
    assert "the robot fell in stage 5" in why()


def test_a_fall_in_the_walking_program_takes_stage_2_back(tmp_path):
    kept = stage.Progress(tmp_path, stage.program_digest())
    for n in range(1, 6):
        kept.set_passed(n, f"day {n}")
    kept.ask("body")
    kept.set_fell(stage.WALK)
    assert "the robot fell in a walk" in stage.not_brought_up(tmp_path)
    (tmp_path / "robot").mkdir()
    rig, _ = duck(tmp_path / "robot", 5)
    progress = stage.Progress(rig.record, stage.program_digest())
    progress.ask("body")
    progress.set_fell(stage.WALK)
    assert take(rig, 5) == 1 and "the robot fell in a walk" in rig.said[-1] and "Then stage 1 first, while the arm is off" in rig.said[-1]


def test_where_nothing_was_touched_the_pass_stands(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    kept = stage.Progress(rig.record, stage.program_digest())
    kept.set_passed(5, "a day")
    kept.ask("horn")
    real, rig.hands.answer = rig.hands.answer, lambda text: "y"
    assert take(rig, 5) == 0 and "pass stands" in rig.said[-1] and stage.not_brought_up(rig.record) is None
    assert not (rig.folder / "battery.json").exists()
    kept = stage.Progress(rig.record, stage.program_digest())
    kept.ask("horn")
    rig.hands.answer = lambda text: "n"
    assert take(rig, 5) == 1 and "stage 3 has not passed" in rig.said[-1]


def test_a_stop_in_stage_6_does_not_cost_stage_5(tmp_path):
    """The cube was missing. `walk` sent to stage 5 for its question, and stage 5 took its pass back and began anew."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    kept = stage.Progress(rig.record, stage.program_digest())
    kept.set_passed(5, "a day")
    kept.set_floor(6)
    rig.hands.answer = lambda text: "y"
    assert take(rig, 5) == 0 and "pass stands" in rig.said[-1] and stage.not_brought_up(rig.record) is None
    kept = stage.Progress(rig.record, stage.program_digest())
    kept.set_floor(6)
    rig.hands.answer = lambda text: "n"
    assert take(rig, 5) == 1 and "the robot fell in stage 6" in rig.said[-1]


def test_a_stage_that_the_stop_sent_back_to_is_taken_and_does_not_stand(tmp_path):
    """Stage 5: "tighten it, then run stage 3 again". Stage 3 asked whether the robot fell, and then said that nothing was touched."""
    rig, _ = duck(tmp_path, 3)
    kept = stage.Progress(rig.record, stage.program_digest())
    kept.set_passed(3, "a day")
    kept.set_passed(4, "a day")
    kept.set_floor(5)

    def slipped(rig, sheet):
        raise stage.Stop("the soles read otherwise", stage_robot.SLIPPED)
    assert stage.run(5, [stage.Step("soles", "The soles", slipped)], rig) == 1 and stage.Progress(rig.record, stage.program_digest()).data["sent"] == {"at": 5, "to": 3}
    kept = stage.Progress(rig.record, stage.program_digest())
    kept.set_floor(5)
    rig.hands.answer = lambda text: "y"
    ran = []
    steps = [stage.Step("zeros", "The zeros", lambda rig, sheet: ran.append(1))]
    assert stage.run(3, steps, rig) == 0 and ran, rig.said[-3:]
    kept = stage.Progress(rig.record, stage.program_digest())
    kept.set_floor(5)
    assert "sent" not in kept.data and stage.run(3, steps, rig) == 0 and len(ran) == 1 and "pass stands" in rig.said[-1]


def test_an_inspection_asks_for_new_cells_and_a_new_lead_too(tmp_path, monkeypatch):
    """New cells give way otherwise, and stage 3's old reading of the battery stayed in use: every pass stood."""
    from soduck import cli
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    kept = stage.Progress(tmp_path, stage.program_digest())
    for n in range(1, 7):
        kept.set_passed(n, "a day")
    said, asked = [], []
    hands = SimpleNamespace(ask=lambda text: (asked.append(text), "n" if "same cells" in text else "y")[1])
    command = ["inspected", "--file", str(tmp_path / "h.json")]
    assert cli.cmd_inspected(cli.parser().parse_args(command), said.append, hands) == 0
    assert len(asked) == 6 and any("stage 3 has not passed" in t for t in said) and not stage.Progress(tmp_path, stage.program_digest()).asks(), said
    assert cli.cmd_inspected(cli.parser().parse_args([*command, "--interval", "500"]), said.append, hands) == 2 and "20 hours at the most" in said[-1]
    assert cli.cmd_inspected(cli.parser().parse_args([*command, "--interval", "10"]), said.append, hands) == 0


@pytest.mark.parametrize("key", ["cells", "lead"])
def test_new_cells_bring_back_the_step_that_measures_them_and_the_later_stages(tmp_path, key):
    """All of stage 3 came again, zeros, postures and modes. And with stage 3 half way, nothing asked for them."""
    keys = [s.key for s in stage_robot.STAGES[3]]
    kept = stage.Progress(tmp_path, stage.program_digest())
    for n in range(1, 7):
        kept.set_passed(n, "a day")
    kept.changed(key)
    assert kept.passed(2) and not any(kept.passed(n) for n in (3, 4, 5, 6)) and kept.steps(3) == [k for k in keys if k != "voltage"]
    kept.set_steps(3, keys[:-3])
    kept.changed(key)
    assert kept.steps(3) == [k for k in keys[:-3] if k != "voltage"]
    kept.changed("horn")
    assert kept.steps(3) == []


def test_new_cells_do_not_answer_for_the_horns(tmp_path):
    """"n" to the cells took the horns' question away, and stage 3 passed with its one step on the old zeros."""
    rig, _ = duck(tmp_path, 3)
    kept = stage.Progress(rig.record, stage.program_digest())
    for n in (1, 2, 3):
        kept.set_passed(n, "a day")
    kept.ask("horn", "arm", "lead", "cells", "body")
    ran, asked = [], []
    rig.hands.answer = lambda text: (asked.append(text), "n" if "same cells" in text or "legs' servos and horns" in text else "y")[1]
    steps = [stage.Step(s.key, s.title, lambda rig, sheet, k=s.key: ran.append(k)) for s in stage_robot.STAGES[3]]
    assert stage.run(3, steps, rig) == 0 and ran == [s.key for s in steps] and any("legs' servos and horns" in t for t in asked)


def test_new_cells_do_not_shorten_a_stage_3_that_a_stop_ordered(tmp_path):
    kept = stage.Progress(tmp_path, stage.program_digest())
    for n in range(1, 6):
        kept.set_passed(n, "a day")
    kept.data["sent"] = {"at": 5, "to": 3}
    kept.changed("cells")
    assert kept.steps(3) == []


def test_an_inspection_asks_about_a_stage_that_is_half_way_too(tmp_path, monkeypatch):
    from types import SimpleNamespace

    from soduck import cli
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    kept = stage.Progress(tmp_path, stage.program_digest())
    for n in (1, 2):
        kept.set_passed(n, "a day")
    kept.set_steps(3, ["legs", "zeros", "voltage"])
    hands = SimpleNamespace(ask=lambda text: "n" if "same cells" in text else "y")
    cli.cmd_inspected(cli.parser().parse_args(["inspected", "--file", str(tmp_path / "h.json")]), lambda text: None, hands)
    assert stage.Progress(tmp_path, stage.program_digest()).steps(3) == ["legs", "zeros"]


@pytest.mark.parametrize("answer", ["y", "n"])
def test_stage_2_half_way_asks_whether_the_arm_came_off_meanwhile(tmp_path, answer):
    """Ended for the evening after the zeros, the arm off and on again: it went on with the old zero, and passed."""
    rig, _ = duck(tmp_path, 2)
    kept = stage.Progress(rig.record, stage.program_digest())
    kept.set_passed(1, "a day")
    kept.set_steps(2, ["offsets"])
    rig.hands.answer = lambda text: answer
    ran = []
    steps = [stage.Step("offsets", "The zeros", lambda rig, sheet: ran.append("offsets")), stage.Step("loads", "The loads", lambda rig, sheet: ran.append("loads"))]
    assert stage.run(2, steps, rig) == 0 and ran == (["loads"] if answer == "y" else ["offsets", "loads"])


def test_a_horn_that_slipped_since_the_bring_up_is_asked_for_after_the_walk(tmp_path, monkeypatch):
    from test_walk import START, live_walker
    walker, _ = live_walker(tmp_path, monkeypatch, 340, START)
    walker.brought_up = stage.Progress(tmp_path, "a digest")
    walker.controller.horn_moved = True
    walker.run()
    kept = stage.Progress(tmp_path, "a digest")
    assert kept.asks() == ["horn"] and kept.sent() == {"at": None, "to": 5}


def test_what_the_legs_read_in_a_walk_is_not_answered_by_a_look(tmp_path):
    """The soles read 2 degrees otherwise, the horns felt firm: y, "stage 5's pass stands", and the next walk said the same again."""
    rig, _ = duck(tmp_path, 5)
    kept = stage.Progress(rig.record, stage.program_digest())
    for n in range(1, 6):
        kept.set_passed(n, "a day")
    kept.ask("horn")
    kept.data["sent"] = {"at": None, "to": 5}
    kept.save()
    rig.hands.answer = lambda text: "y"
    kept.asked("horn")
    kept.save()
    assert "the soles read otherwise" in stage.not_brought_up(rig.record)
    kept.ask("horn")
    ran = []
    assert stage.run(5, [stage.Step("soles", "The soles", lambda rig, sheet: ran.append(1))], rig) == 0 and ran == [1]
    assert stage.not_brought_up(rig.record) is None


@pytest.mark.parametrize("then", ["stage 6", "stage 2"])
def test_a_stop_of_stage_6_that_names_an_earlier_stage_holds_the_walk_until_one_of_the_two_passes(tmp_path, then):
    """ "Its zero has moved: take stage 2 again", and the walk started on the old zero."""
    rig, _ = duck(tmp_path, 6)
    kept = stage.Progress(rig.record, stage.program_digest())
    for n in range(1, 6):
        kept.set_passed(n, "a day")

    def off(rig, sheet):
        if not went:
            raise stage.Stop("the jaw", "Its zero has moved: take stage 2 again, which sets it")
    went, steps = [], [stage.Step("jaw", "The jaw", off)]
    assert stage.run(6, steps, rig) == 1 and "stage 6 stopped and named stage 2" in stage.not_brought_up(rig.record)
    if then == "stage 6":
        went.append(1)
        assert stage.run(6, steps, rig) == 0 and stage.not_brought_up(rig.record) is None
    else:
        kept = stage.Progress(rig.record, stage.program_digest())
        kept.withdraw(2)
        assert kept.sent() == {} and "stage 2 has not passed" in stage.not_brought_up(rig.record)


@pytest.mark.parametrize("passed", [True, False])
def test_a_walk_sees_that_stage_2_was_taken_again_on_the_pc(tmp_path, passed):
    """It started on the arm's zeros of before: only stages 3 to 6 looked at what this PC had found since."""
    from soduck import handover
    kept = stage.Progress(tmp_path, stage.program_digest())
    for n in range(1, 6):
        kept.set_passed(n, "a day")
    kept.data["sent"] = {"at": 6, "to": 2}
    kept.save()
    config = tmp_path / "duck_config.json"
    config.write_text(json.dumps({"arm_offsets": "old"}))
    (tmp_path / "stage2").mkdir()
    new = {"after": kept.data["passed"]["1"], "passed": {"at": "b day", "digest": "x"} if passed else None, "at": "b day", "config": dict.fromkeys(handover.FOUND, "new")}
    (tmp_path / "stage2" / handover.FILE).write_text(json.dumps(new))
    assert (handover.not_brought_up(tmp_path, config) or "").startswith("stage 3 has not passed" if passed else "stage 2 has not passed")
    assert json.loads(config.read_text())["arm_offsets"] == ("new" if passed else "old") and not stage.Progress(tmp_path, stage.program_digest()).sent()


@pytest.mark.parametrize("answer", ["y", "n"])
def test_an_arm_servo_that_dies_in_stage_2_is_asked_for_in_stage_2(tmp_path, answer):
    """A new one there kept the zero and the settings of the old one: "passed before"."""
    rig, port = bench(tmp_path)
    kept = stage.Progress(rig.record, stage.program_digest())
    kept.set_steps(2, ["set_up", "settings"])
    kept.ask("arm")
    real, asked = rig.hands.answer, []
    rig.hands.answer = lambda text: (asked.append(text), answer)[1] if "did the arm stay on the robot all the time" in text else real(text)
    stage.run(2, only("set_up", "settings"), rig)
    assert len(asked) == 1 and any("passed before" in t for t in rig.said) is (answer == "y")


@pytest.mark.parametrize("silent, blind, keys", [([23], False, ["arm", "horn"]), ([42], False, ["arm"]), ([], True, ["arm", "body"]), ([], False, [])])
def test_what_went_silent_in_the_walking_program_is_asked_for(tmp_path, monkeypatch, silent, blind, keys):
    """It said that every servo still held, and walked again on whatever had been put in."""
    import types

    import numpy as np
    from test_walk import START, FakeImu, live_walker

    class Dies(FakeImu):
        def get_data(self):
            data = super().get_data()
            if blind and self.n > 200:                       # its wire is off: what it read last comes for ever
                data = {"gyro": np.zeros(3), "accelero": np.array([0.0, 0.0, 9.81])}
            return data
    walker, said = live_walker(tmp_path, monkeypatch, 340, START, imu=Dies)
    walker.brought_up = stage.Progress(tmp_path, "a digest")
    once, turns = walker.once, []

    def later(self):
        turns.append(1)
        if len(turns) == 300:
            for i in silent:
                walker.hwi.bus.port.servos[i].mute = True
        return once()
    walker.once = types.MethodType(later, walker)
    walker.run()
    kept = stage.Progress(tmp_path, "a digest")
    assert kept.asks() == keys and kept.floor() == (stage.WALK if blind else None), said[-5:]


def test_whether_the_robot_fell_is_asked_before_stage_1_too(tmp_path):
    """Else the arm went back on after stages 1 and 2, and stage 3 sent it off again."""
    rig, _ = duck(tmp_path, 5)
    kept = stage.Progress(rig.record, stage.program_digest())
    kept.set_floor(5)
    asked = []
    rig.hands.answer = lambda text: (asked.append(text), "n")[1] if "without a fall" in text else ""
    assert stage.run(1, (), rig) == 1                       # for the look at the robot, which comes before it
    assert len(asked) == 1 and "Stage 5 stopped with the robot on the floor" in asked[0]
    stage.run(1, (), rig)
    kept = stage.Progress(rig.record, stage.program_digest())
    assert len(asked) == 1 and kept.floor() is None and not kept.passed(2) and "body" not in kept.asks()       # stage 1 looks at that itself


def ended(tmp_path, monkeypatch, cycles, typed, fault=None, at=300, **kwargs):
    """A run of the walking program with a fault put in at a cycle: what it left for the next command, and what it said."""
    import types

    from test_walk import live_walker
    walker, said = live_walker(tmp_path, monkeypatch, cycles, typed, **kwargs)
    walker.brought_up = stage.Progress(tmp_path, "a digest")
    once, turns = walker.once, []

    def later(self):
        turns.append(1)
        if len(turns) == at and fault is not None:
            fault(walker)
        return once()
    walker.once = types.MethodType(later, walker)
    return walker, said, lambda: stage.Progress(tmp_path, "a digest")


def silent(*ids):
    def fault(walker):
        for i in ids:
            walker.hwi.bus.port.servos[i].mute = True
    return fault


def test_a_servo_that_died_is_asked_for_after_a_shutdown_too(tmp_path, monkeypatch):
    """The usual way out, holding B, halts the Pi and said nothing."""
    from test_walk import START
    walker, said, kept = ended(tmp_path, monkeypatch, 420, {2: START[2], 340: "shutdown", 345: "shutdown"}, silent(23), at=200)
    walker.run()
    assert walker.halted and kept().asks() == ["arm", "horn"], said[-5:]


def test_a_servo_that_died_is_asked_for_when_the_recording_cannot_be_saved(tmp_path, monkeypatch, capsys):
    from test_walk import START

    def full(path):
        raise OSError(28, "No space left on device")
    walker, said, kept = ended(tmp_path, monkeypatch, 340, START, silent(42))
    walker.record = tmp_path / "a.jsonl"
    monkeypatch.setattr(walker.controller.recorder, "save", full)
    walker.run()
    out = capsys.readouterr().out
    assert kept().asks() == ["arm"] and "the recording was not saved" in out and "not every servo holds" in out


def test_a_servo_that_died_is_asked_for_after_an_error_of_the_program(tmp_path, monkeypatch, capsys):
    from test_walk import START
    walker, said, kept = ended(tmp_path, monkeypatch, 400, START, silent(23))
    seen = walker.see_faults

    def breaks():
        seen()
        if walker.faults:
            walker.see_faults = seen
            raise ValueError("an error of the program")
    walker.see_faults = breaks
    with pytest.raises(ValueError):
        walker.run()
    assert kept().asks() == ["arm", "horn"] and "not every servo holds" in capsys.readouterr().out


def test_the_stop_pressed_in_the_walking_program_asks_nothing(tmp_path, monkeypatch):
    """With the stop pressed every servo is silent, and none of them is broken."""
    from test_walk import START
    walker, said, kept = ended(tmp_path, monkeypatch, 400, START, lambda w: silent(*w.hwi.ids)(w))
    walker.run()
    assert kept().asks() == [] and kept().floor() is None and stage.not_brought_up(tmp_path) != ""


def test_a_leg_that_the_controller_told_of_is_asked_for(tmp_path, monkeypatch):
    from test_walk import START
    walker, said, kept = ended(tmp_path, monkeypatch, 340, START, lambda w: setattr(w.controller, "leg_told", True))
    walker.run()
    assert "horn" in kept().asks()


def test_after_a_fall_in_a_walk_stage_1_stops_once_for_the_look(tmp_path):
    rig, _ = duck(tmp_path, 5)
    kept = stage.Progress(rig.record, stage.program_digest())
    kept.set_floor(stage.WALK)
    rig.hands.answer = lambda text: "n" if "without a fall" in text else ""
    said = []
    rig.say = said.append
    step = [stage.Step("a", "A step", lambda rig, sheet: None)]
    assert stage.run(1, step, rig) == 1 and "After any fall" in "\n".join(said)
    assert stage.run(1, step, rig) == 0


def test_a_dead_imu_that_was_only_a_plug_costs_no_stage(tmp_path):
    """Stage 5 lost its pass and began from its first step, although nothing had fallen and nothing was changed."""
    rig, _ = duck(tmp_path, 6)
    kept = stage.Progress(rig.record, stage.program_digest())
    kept.ask("body")
    kept.set_floor(stage.WALK)
    rig.hands.answer = lambda text: "y"
    assert stage.run(5, (), rig) == 0 and stage.Progress(rig.record, stage.program_digest()).passed(5)
    assert stage.not_brought_up(rig.record) is None


@pytest.mark.parametrize("sudo, off", [(0, 1), (1, 2)])
def test_b_held_switches_the_pi_off_without_asking_for_a_password(monkeypatch, sudo, off):
    import subprocess
    from types import SimpleNamespace

    from soduck import walk
    ran = []
    monkeypatch.setattr(subprocess, "run", lambda command, **more: (ran.append(command), SimpleNamespace(returncode=sudo if command[0] == "sudo" else 0))[1])
    walk._halt()
    assert len(ran) == off and ran[0][:2] == ["sudo", "-n"]


def test_a_walk_without_a_servo_board_says_so(tmp_path, monkeypatch, capsys):
    from soduck import bus, policy, walk
    from test_walk import live_upstream
    upstream = live_upstream(tmp_path, monkeypatch)
    rlwalk = walk.upstream_rlwalk(upstream / "scripts")
    monkeypatch.chdir(upstream / "scripts")
    monkeypatch.setattr(policy, "load", lambda *a: None)
    monkeypatch.setattr(policy, "load_cleared", lambda *a: None)
    monkeypatch.setattr(walk, "not_brought_up", lambda record: None)

    def none():
        raise ValueError("no servo board is plugged into this computer")
    monkeypatch.setattr(bus, "find_port", none)
    assert walk.main(rlwalk, ["--onnx_model_path", "x.onnx"]) == 2 and "not walking: no servo board" in capsys.readouterr().out


@pytest.mark.parametrize("held", [True, False])
def test_the_walking_program_says_what_an_earlier_run_left_holding(tmp_path, monkeypatch, capsys, held):
    """Ctrl-C, then the same command and another Ctrl-C: it said that it was turning off, and all seventeen servos held."""
    def left(walker):
        for servo in walker.hwi.bus.port.servos.values():
            servo.set("Torque_Enable", int(held))
    walker, said, kept = ended(tmp_path, monkeypatch, 60, {}, left, at=5)
    walker.run()
    out = capsys.readouterr().out
    assert ("the servos hold, from before this start" in out) == held and ("TURNING OFF" in out) != held


@pytest.mark.parametrize("deg, answer, passes, words", [(6.0, "l", True, "its zero is"), (-6.0, "l", True, "its zero is"), (6.0, "n", False, "against its twin"), (13.0, "l", False, "a tooth off")])
def test_a_new_leg_servos_zero_is_stored_as_its_twins(tmp_path, deg, answer, passes, words):
    """Its horn lands up to half a tooth off, stage 3 allows 4 degrees, and nothing could store it."""
    rig, _ = duck(tmp_path, 3, legs_off={"left_knee": deg})
    real = rig.hands.answer
    asked = []
    rig.hands.answer = lambda text: (asked.append(text), answer)[1] if "a new servo" in text else "n" if "than the stand makes them" in text else real(text)
    assert (take(rig, 3, "zeros") == 0) == passes, tail(rig)
    assert len(asked) == 1 and "The two knee joints" in asked[0] and any(words in t for t in rig.said), rig.said[-6:]
    zero = json.loads(rig.config.read_text())["joints_offsets"]["left_knee"]
    assert abs(zero - (math.radians(deg) if passes else 0.0)) < math.radians(0.3)


def test_a_trunk_off_its_place_does_not_put_the_new_zero_into_the_sound_leg(tmp_path):
    """It moves both legs alike, so the sound ankle read further off than the new one, was named, and took its zero."""
    rig, _ = duck(tmp_path, 3, legs_off={"left_ankle": 5.0 - 6.0, "right_ankle": 5.0})
    real = rig.hands.answer
    rig.hands.answer = lambda text: "l" if "Type l, r or n" in text else real(text)
    take(rig, 3, "zeros")
    zeros = json.loads(rig.config.read_text())["joints_offsets"]
    assert abs(zeros["left_ankle"] - math.radians(-6.0)) < math.radians(0.3) and zeros["right_ankle"] == 0, rig.said[-6:]


@pytest.mark.parametrize("roll, again", [(2.5, True), (1.5, False)])
def test_soles_that_lean_against_each_other_sideways_are_seated_once_more(tmp_path, roll, again):
    rig, _ = duck(tmp_path, 3, legs_off={"left_hip_roll": roll / 2, "right_hip_roll": -roll / 2})
    asked, real = [], rig.hands.answer
    rig.hands.ask = (lambda text, ask=rig.hands.ask: (asked.append(text), ask(text))[1])
    assert take(rig, 3, "zeros") == 0, rig.said[-4:]
    assert any("inner and outer edge" in t and "lean 2.5 degrees" in t for t in rig.said + asked) == again


@pytest.mark.parametrize("joint", ["hip_roll", "hip_yaw"])
def test_a_trunk_that_leans_or_is_turned_does_not_go_into_a_new_hip_s_zero(tmp_path, joint):
    """Both hips read it alike. Held as mirrored it was stored twice over: 8.5 degrees for 5, and the second reading agreed with itself."""
    rig, _ = duck(tmp_path, 3, legs_off={f"left_{joint}": 5.0 + 1.75, f"right_{joint}": 1.75})
    real = rig.hands.answer
    rig.hands.answer = lambda text: "l" if "Type l, r or n" in text else real(text)
    assert take(rig, 3, "zeros") == 0, rig.said[-4:]
    zeros = json.loads(rig.config.read_text())["joints_offsets"]
    assert abs(zeros[f"left_{joint}"] - math.radians(5.0)) < math.radians(0.3) and zeros[f"right_{joint}"] == 0, zeros


@pytest.mark.parametrize("then, stored", [("l", {"left_knee": 6.0}), ("n", {})])
def test_the_wrong_leg_typed_is_asked_about_once_more(tmp_path, then, stored):
    """Seen from the front the sides are swapped: the sound knee took the zero, and stage 3 passed with both 6 degrees off."""
    rig, _ = duck(tmp_path, 3, legs_off={"left_knee": 6.0})
    real, typed = rig.hands.answer, iter(["", "ｒ", then])
    asked = []
    rig.hands.answer = lambda text: (asked.append(text), next(typed))[1] if "Type l, r or n" in text else "n" if "than the stand makes them" in text else real(text)
    assert (take(rig, 3, "zeros") == 0) == bool(stored), rig.said[-4:]
    assert len(asked) == 3 and "looks like the other leg" in asked[2] and "left knee reads +6" in asked[2]
    zeros = json.loads(rig.config.read_text())["joints_offsets"]
    assert all(abs(math.degrees(z) - stored.get(n, 0.0)) < 0.3 for n, z in zeros.items()), zeros


def gauge(rig, post="89.9", plate="0.1", over="-1"):
    rig.hands.answers |= {"the gauge read against the post's wide side": lambda p: post, "on the plate, from side to side": lambda p: plate, "How many mm more is it in front": lambda p: over}


@pytest.mark.parametrize("seed", range(6))
def test_a_duck_whose_legs_were_never_trimmed_gets_its_zeros_from_the_stand(tmp_path, seed):
    """All 14 zeros in the owner's configuration are 0, and a horn goes on by teeth of 14.4 degrees. It walked so. Stage 3 sent it to a session, the head off."""
    off = np.random.default_rng(seed).uniform(-6.0, 6.0, 10).round(1)
    off[[0, 5]] += [0.0, 4.5][seed == 5] * np.sign(off[[0, 5]].mean())
    names = config.STUDY_LEGS
    rig, _ = duck(tmp_path, 3, legs_off=dict(zip(names, off.tolist())))
    rig.hands.answers["a new servo"] = lambda p: "n"
    gauge(rig)
    code = take(rig, 3, "zeros")
    asked = [t for t in rig.hands.asked if "otherwise than the stand makes them, twice over" in t]
    zeros = json.loads(rig.config.read_text())["joints_offsets"]
    noted = [r for r in rig.verdict(3)[1]["readings"] if "its zero set from the stand" in r["name"]]
    assert len(noted) == 10 and all(r["value"][0] == 0.0 for r in noted)
    left = off - np.degrees([zeros.get(n, 0.0) for n in names])
    assert code == 0, (off, rig.said[-3:])
    assert len(asked) == 1 and "no zeros against that" in asked[0]
    for k in range(5):                                   # what is left is alike in both legs, and a quarter of what was
        assert abs(left[k] - stage_robot.TWINS[k] * left[k + 5]) < 0.5 and abs(abs(left[k]) - 0.25 * abs(off[k] + stage_robot.TWINS[k] * off[k + 5]) / 2) <= 0.4, (names[k], off, left)


def test_a_duck_that_was_never_trimmed_gets_through_the_whole_of_stage_3(tmp_path, monkeypatch):
    """The later readings of the stage, both feet pressed down and the trunk's lean, are with the zeros just set. Its soles read 1.4 degrees
    otherwise at the second seating, though no joint by more than 0.7: with a limit of 1 one sound Duck in four got no offer and an end."""
    horns = {"left_knee": 6.0, "left_ankle": 5.0, "right_hip_pitch": -4.0, "right_hip_yaw": 5.0}
    rig, port = duck(tmp_path, 3, legs_off=horns)
    rig.body.horns = np.radians([horns.get(n, 0.0) for n in config.STUDY_LEGS])
    read, n = stage_robot.off_zero, itertools.count()
    monkeypatch.setattr(stage_robot, "off_zero", lambda *a: read(*a) + (np.eye(10)[3] + np.eye(10)[4]) * 0.7 * (next(n) == 1))
    rig.hands.answers["a new servo"] = lambda p: "n"
    gauge(rig)
    assert take(rig, 3) == 0, rig.said[-4:]
    line, record = rig.verdict(3)
    before, now = next(r["value"] for r in record["readings"] if r["name"].startswith("left_knee: its zero set"))
    assert before == 0.0 and abs(now - 6.0) < 1.5


HORNS = dict(zip(config.STUDY_LEGS, (1.0, -1.0, 5.0, 3.0, -2.0, 0.0, 1.0, 3.0, -4.0, 2.0)))


def never_trimmed(folder, stages=3, **more):
    rig, _ = duck(folder, stages, legs_off={n: a + more.get(n, 0.0) for n, a in HORNS.items()})
    rig.body.horns = np.radians(list(HORNS.values()))
    rig.hands.answers["a new servo"] = lambda p: "n"
    gauge(rig)
    return rig


def test_a_trunk_too_high_on_the_stand_is_not_stored_as_two_crooked_legs(tmp_path):
    """Its belly 7 mm over the plate: both knees read 9 degrees alike. With 5 mm the whole of stage 3 passed, the knees' zeros 5 degrees wrong, and no later stage could see it."""
    up = np.array([0.0, 0.0, 0.51, -1.21, 0.71, 0.0, 0.0, -0.51, -1.21, 0.71]) * -7.5
    rig = never_trimmed(tmp_path, **dict(zip(config.STUDY_LEGS, up.tolist())))
    before = json.loads(rig.config.read_text())["joints_offsets"]
    assert take(rig, 3, "zeros") == 1 and any("the trunk lies off its place" in t for t in rig.said), rig.said[-3:]
    assert json.loads(rig.config.read_text())["joints_offsets"] == before


@pytest.mark.parametrize("joint, more, name", [(1, 3.9, "the soles sideways against each other, with the new zeros"), (0, 3.8, "a joint against its twin in the other leg, at most (hip yaw")])
def test_new_zeros_that_no_later_seating_confirms_are_taken_back(tmp_path, monkeypatch, joint, more, name):
    """A sole on its edge, or turned in its outline, at the seating that was stored: 4 degrees between twins passed, as before the zeros were set."""
    rig = never_trimmed(tmp_path)
    before = json.loads(rig.config.read_text())["joints_offsets"]
    read, n = stage_robot.off_zero, itertools.count()
    monkeypatch.setattr(stage_robot, "off_zero", lambda *a: read(*a) + np.eye(10)[joint] * [1.5, more, 0.0, 0.0, 0.0, 0.0][min(next(n), 5)])
    assert take(rig, 3, "zeros") == 1
    assert any(r["name"].startswith(name) and not r["ok"] for r in rig.verdict(3)[1]["readings"]), rig.said[-3:]
    assert json.loads(rig.config.read_text())["joints_offsets"] == before and any("not confirmed" in t for t in rig.said)
    assert not any("its zero set from the stand" in r["name"] for r in rig.verdict(3)[1]["readings"])


@pytest.mark.parametrize("more, passes", [(0.0, True), (3.8, False)])
def test_new_zeros_for_the_soles_alone_are_confirmed_as_closely(tmp_path, monkeypatch, more, passes):
    """Three joints 2 degrees off each, no pair apart by itself, and the soles by 6: the other way to ten new zeros."""
    rig, _ = duck(tmp_path, 3, legs_off={"left_hip_pitch": 2.0, "left_knee": 2.0, "left_ankle": 2.0})
    rig.hands.answers["a new servo"] = lambda p: "n"
    gauge(rig)
    before = json.loads(rig.config.read_text())["joints_offsets"]
    read = stage_robot.off_zero
    monkeypatch.setattr(stage_robot, "off_zero", lambda *a: read(*a) + np.eye(10)[0] * more * (json.loads(rig.config.read_text())["joints_offsets"] != before))
    assert (take(rig, 3, "zeros") == 0) == passes, rig.said[-3:]
    assert any("left_knee: its zero is" in t for t in rig.said) and (json.loads(rig.config.read_text())["joints_offsets"] == before) != passes


def test_zeros_that_a_seating_confirmed_stay_when_the_step_is_taken_again(tmp_path):
    rig = never_trimmed(tmp_path)
    assert take(rig, 3, "zeros") == 0, rig.said[-3:]
    now = json.loads(rig.config.read_text())["joints_offsets"]
    assert max(abs(math.degrees(a)) for a in now.values()) > 3
    rig.said.clear()
    assert take(rig, 3, "zeros") == 0 and not any("are back" in t for t in rig.said), rig.said[-3:]
    assert json.loads(rig.config.read_text())["joints_offsets"] == now


def test_zeros_taken_back_are_the_running_programs_too(tmp_path):
    """A stop sent back from the soles' step to the zeros': the program is up already, and would go on with the ones that were not confirmed."""
    config_file, hwi = tmp_path / "c.json", SimpleNamespace(joints_offsets={"left_knee": 0.1})
    config_file.write_text(json.dumps({"joints_offsets": {"left_knee": 0.1}}))
    (tmp_path / stage_robot.ZEROS_SET).write_text(json.dumps({"confirmed": False, "key": "joints_offsets", "before": {"left_knee": 0.02}}))
    rig = SimpleNamespace(folder=tmp_path, config=config_file, held=SimpleNamespace(controller=SimpleNamespace(hwi=hwi)), say=lambda text: None,
                          file=lambda name, data: (tmp_path / name).write_text(json.dumps(data)))
    stage_robot.zeros_back(rig)
    assert hwi.joints_offsets["left_knee"] == 0.02 and json.loads(config_file.read_text())["joints_offsets"]["left_knee"] == 0.02
    assert json.loads((tmp_path / stage_robot.ZEROS_SET).read_text())["confirmed"]


def test_a_stop_between_the_new_zeros_and_their_seating_leaves_the_old_ones(tmp_path):
    """Else the next run passed on one seating, and no record said that ten zeros had been changed."""
    rig = never_trimmed(tmp_path)
    before, ask = json.loads(rig.config.read_text())["joints_offsets"], rig.hands.ask

    def stop(text):
        if "Now with the new zeros" in text:
            raise KeyboardInterrupt
        return ask(text)
    rig.hands.ask = stop
    assert take(rig, 3, "zeros") == 1
    assert json.loads(rig.config.read_text())["joints_offsets"] != before
    rig.hands.ask, rig.zeros_set = ask, {}
    assert take(rig, 3, "zeros") == 0, rig.said[-3:]
    assert any("those from before are back" in t for t in rig.said)
    assert len([r for r in rig.verdict(3)[1]["readings"] if "its zero set from the stand" in r["name"]]) == 10


@pytest.mark.parametrize("post, plate, over, words", [("88.5", "0", "0", "the stand leans"), ("0", "0", "0", "set to zero on the post"), ("90", "1.5", "0", "the stand leans"), ("90", "0", "6", "the trunk sits turned")])
def test_a_crooked_stand_does_not_make_crooked_legs(tmp_path, post, plate, over, words):
    """The post's foot 1.9 mm out of square: a sound Duck's knees took 6 degrees each, and no reading of stages 3 to 5 was outside its limit afterwards."""
    rig, _ = duck(tmp_path, 3, legs_off={"left_knee": 6.3, "right_knee": 6.0, "left_hip_yaw": 5.0, "right_hip_yaw": 5.0})
    before = json.loads(rig.config.read_text())["joints_offsets"]
    gauge(rig, post, plate, over)
    assert take(rig, 3, "zeros") == 1 and any(words in t for t in rig.said), rig.said[-3:]
    assert json.loads(rig.config.read_text())["joints_offsets"] == before


@pytest.mark.parametrize("case, answer", [("it reads otherwise the second time", "y"), ("it reads a sole otherwise", "y"), ("a tooth off", "y"), ("no", "n")])
def test_what_no_horn_does_is_not_stored(tmp_path, monkeypatch, case, answer):
    rig, _ = duck(tmp_path, 3, legs_off={"left_knee": 13.5, "left_ankle": 7.0} if case == "a tooth off" else {"left_knee": 6.0, "left_ankle": 5.0})
    before = json.loads(rig.config.read_text())["joints_offsets"]
    if case.startswith("it reads"):
        read, n = stage_robot.off_zero, itertools.count()
        by = np.eye(10)[3] * 3.0 if "time" in case else np.eye(10)[2:5].sum(axis=0) * 1.6       # no joint by 2.5, and the sole by 4.8 (nose up or down)
        monkeypatch.setattr(stage_robot, "off_zero", lambda *a: read(*a) + by * (next(n) % 2))
    rig.hands.answers["otherwise than the stand makes them"] = lambda p: answer
    gauge(rig)
    assert take(rig, 3, "zeros") == 1
    assert json.loads(rig.config.read_text())["joints_offsets"] == before, rig.said[-3:]
    assert any("otherwise than the stand makes them" in t for t in rig.hands.asked) == (not case.startswith("it reads"))
    assert not case == "a tooth off" or "a tooth off" in rig.said[-1], rig.said[-1]


def test_two_joints_off_are_the_stands_or_the_feets_and_store_nothing(tmp_path):
    rig, _ = duck(tmp_path, 3, legs_off={"left_knee": 6.0, "right_ankle": -6.0})
    rig.hands.answers["otherwise than the stand makes them"] = lambda p: "n"
    assert take(rig, 3, "zeros") == 1 and not any("a new servo" in t for t in rig.hands.asked)


@pytest.mark.parametrize("answer, goes_on", [("y", True), ("n", False)])
def test_stage_2_asks_about_the_body_before_the_arm_goes_back_on(tmp_path, answer, goes_on):
    """After a fall the look pulls the foot switches' plugs. Asked at stage 3 alone, the arm was on again by then, and came off once more."""
    there, pc = tmp_path / "there", tmp_path / "pc"
    there.mkdir()
    pi = stage.Progress(there, "a digest")
    pi.set_passed(1, "then")
    pi.ask("body")
    (there / "duck_config.json").write_text("{}")
    rig, _ = bench(tmp_path)
    kept = stage.Progress(rig.record, stage.program_digest())
    handover.to_pc(there, tmp_path / "c.json", kept)
    asked = []
    rig.hands.answer = lambda text: (asked.append(text), answer)[1] if "inside of the body" in text else ""
    assert (stage.run(2, (), rig) == 0) == goes_on and len(asked) == 1
    assert stage.Progress(rig.record, stage.program_digest()).passed(1) == goes_on


@pytest.mark.parametrize("answer, goes_on", [("y", True), ("n", False)])
def test_stage_2_asks_whether_stage_1_saw_the_new_mount(tmp_path, answer, goes_on):
    """`changed mount`, then straight to stage 2: the PC did not know, and stage 3 sent back to stage 1, for which the arm comes off once more."""
    there = tmp_path / "there"
    there.mkdir()
    pi = stage.Progress(there, "a digest")
    pi.set_passed(1, "then")
    pi.ask("mount")
    (there / "duck_config.json").write_text("{}")
    rig, _ = bench(tmp_path)
    handover.to_pc(there, tmp_path / "c.json", stage.Progress(rig.record, stage.program_digest()))
    asked = []
    rig.hands.answer = lambda text: (asked.append(text), answer)[1] if "since the new neck mount went on" in text else ""
    assert (stage.run(2, (), rig) == 0) == goes_on and len(asked) == 1
    handover.to_pc(there, tmp_path / "c.json", stage.Progress(rig.record, stage.program_digest()))       # the same command again
    assert stage.Progress(rig.record, stage.program_digest()).asks() == ([] if goes_on else ["mount"])
    if goes_on:                                          # passed and handed over. The next new one, or fall, comes without a stage 2 in between
        (tmp_path / "c.json").write_text(json.dumps({k: {} for k in handover.FOUND}))
        handover.pack(tmp_path / "c.json", stage.Progress(rig.record, stage.program_digest()), tmp_path)
        handover.to_pc(there, tmp_path / "c.json", stage.Progress(rig.record, stage.program_digest()))
        assert stage.Progress(rig.record, stage.program_digest()).asks() == ["mount"]


@pytest.mark.parametrize("typed, words, walks", [("y\ny\nｙ\nY\ny\nyes\n", "every pass stands", True), ("y\ny\n", "still to be answered", False), ("", "Nothing is recorded", None)])
def test_the_inspections_questions_at_a_real_terminal(tmp_path, monkeypatch, capsys, typed, words, walks):
    """With hands handed in by the test, a missing import went unseen: every inspection would have ended in a crash, and no walk after it."""
    from soduck import cli
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    monkeypatch.setattr("sys.stdin", (time.sleep(0.2) or line for line in typed.splitlines(True)))             # typed ahead it is no answer
    kept = stage.Progress(tmp_path, stage.program_digest())
    for n in range(1, 6):
        kept.set_passed(n, f"day {n}")
    code = cli.main(["inspected", "--file", str(tmp_path / "hours.json")])
    out = capsys.readouterr().out
    assert code == (0 if walks else 1) and words in out and (stage.not_brought_up(tmp_path) is None) == (walks is not False), out
    assert (tmp_path / "hours.json").exists() == (walks is not None)


def test_an_inspection_during_the_bring_up_blames_nothing(tmp_path, monkeypatch):
    from soduck import cli
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    stage.Progress(tmp_path, stage.program_digest()).set_passed(1, "day 1")
    said = []
    cli.cmd_inspected(cli.parser().parse_args(["inspected", "--file", str(tmp_path / "hours.json")]), said.append, SimpleNamespace(ask=lambda text: "y"))
    assert said[-1].startswith("It does not walk yet: stage 2 has not passed")


@pytest.mark.parametrize("answer", ["y", "n"])
def test_a_fall_that_only_the_floor_told_of_is_asked_about_after_a_new_stage_2_too(tmp_path, answer):
    """The stop pressed in the fall, straight to stage 2 on the PC, and on the Duck the question was dropped: the robot walked on parts that nobody had looked at."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    kept, real = stage.Progress(rig.record, stage.program_digest()), rig.hands.answer
    kept.set_floor(5)
    found = {"after": kept.data["passed"]["1"], "passed": {"at": "the day after", "digest": stage.program_digest()}, "at": "the day after", "after_floor": True, "config": dict.fromkeys(handover.FOUND, 1)}
    (rig.record / "stage2").mkdir(exist_ok=True)
    (rig.record / "stage2" / handover.FILE).write_text(json.dumps(found))
    assert handover.to_pi(rig.record, tmp_path / "c.json", kept) and kept.floor() is None and "fell" in kept.asks()
    for n in (3, 4):
        kept.set_passed(n, "a day later")
    kept.ask("fell")
    rig.hands.answer = lambda text: answer if "stage 2 has been taken since. Are you sure" in text else real(text)
    assert take(rig, 5) == (answer == "n"), tail(rig)
    kept = stage.Progress(rig.record, stage.program_digest())
    assert "fell" not in kept.asks() and bool(kept.data.get("look")) == (answer == "n") and kept.passed(4)
    if answer == "n":
        assert "the look after it is not recorded" in stage.not_brought_up(rig.record)


def test_after_the_look_the_screen_asks_for_stage_2_and_not_for_the_look_again(tmp_path):
    kept = stage.Progress(tmp_path, stage.program_digest())
    kept.set_fell(5)
    assert "is looked over before anything else" in stage.not_brought_up(tmp_path)
    kept.data["look"] = False
    kept.save()
    assert "Now stage 2" in stage.not_brought_up(tmp_path) and "looked over" not in stage.not_brought_up(tmp_path)
    old = json.loads((tmp_path / "stages.json").read_text())
    del old["look"]                                      # saved by a program from before the mark
    (tmp_path / "stages.json").write_text(json.dumps(old))
    assert stage.Progress(tmp_path, stage.program_digest()).data["look"] is True


def test_a_look_that_is_due_comes_back_after_an_older_program_has_saved(tmp_path):
    """The second PC's older program saves only what it knows: the fall, and not the mark. The PC reads the same file for stage 2."""
    from soduck import handover
    kept = stage.Progress(tmp_path, stage.program_digest())
    for n in (1, 2):
        kept.set_passed(n, f"day {n}")
    kept.changed("fell")
    assert kept.fell() is None and kept.passed(2)                            # stage 2's pass is as good as before
    old = json.loads((tmp_path / "stages.json").read_text())
    del old["look"]
    (tmp_path / "stages.json").write_text(json.dumps(old))
    kept = stage.Progress(tmp_path, stage.program_digest())
    assert kept.data["look"] is True and kept.fell() is None and kept.passed(2)
    kept.data["look"] = False                                                # cli.cmd_inspected
    kept.save()
    assert stage.Progress(tmp_path, stage.program_digest()).data["look"] is False
    kept.set_fell(4)
    kept.changed("fell")
    assert kept.fell() == 4                                                  # a fall that is open stays what it is


@pytest.mark.parametrize("fell", ["in a stage", "in a walk", "before a new stage 2", "never"])
def test_an_inspection_after_a_fall_asks_for_each_part_that_was_to_be_looked_at(tmp_path, monkeypatch, fell):
    """One y to "mended, or it found nothing" passed an inspection that nobody had made, and nothing asks for the forearm link before a walk."""
    from soduck import cli, upkeep
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    progress = stage.Progress(tmp_path, stage.program_digest())
    progress.set_steps(3, ["set_up"])
    hours = upkeep.Hours(tmp_path / "hours.json")
    if fell in ("in a stage", "before a new stage 2"):
        progress.set_fell(5)
        if fell != "in a stage":
            progress.set_passed(2, "the day after")
            assert "the look after it is not recorded" in stage.not_brought_up(tmp_path)
    elif fell == "in a walk":
        hours.fell()
    asked, said = [], []

    def person(text):
        asked.append(text)
        return "n" if "It fell. Have you looked" in text else "y"
    code = cli.cmd_inspected(cli.parser().parse_args(["inspected", "--file", str(tmp_path / "hours.json")]), said.append, SimpleNamespace(ask=person))
    assert code == 0 and any("It fell. Have you looked" in t for t in asked) == (fell != "never")
    assert bool(stage.Progress(tmp_path, stage.program_digest()).data.get("unmended")) == (fell != "never")
    assert any("inspection recorded" in t for t in said) == (fell == "never"), said


def test_an_inspection_after_a_fall_does_not_call_the_robot_ready(tmp_path, monkeypatch):
    from soduck import cli
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    kept = stage.Progress(tmp_path, stage.program_digest())
    for n in range(1, 6):
        kept.set_passed(n, f"day {n}")
    kept.set_fell(stage.WALK)
    said = []
    cli.cmd_inspected(cli.parser().parse_args(["inspected", "--file", str(tmp_path / "hours.json")]), said.append, SimpleNamespace(ask=lambda text: "y"))
    assert "the robot fell in a walk, and stage 2 has not been passed since" in said[-1], said


def test_what_an_inspection_found_and_nobody_mended_keeps_the_robot_from_walking(tmp_path, monkeypatch):
    """A loose neck screw, found away from home: five times "nothing was changed", and the program called the robot ready."""
    from soduck import cli
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    kept = stage.Progress(tmp_path, stage.program_digest())
    for n in range(1, 6):
        kept.set_passed(n, f"day {n}")
    said, command = [], cli.parser().parse_args(["inspected", "--file", str(tmp_path / "hours.json")])
    assert cli.cmd_inspected(command, said.append, SimpleNamespace(ask=lambda text: "n")) == 0
    assert "not recorded" in said[-1] and not (tmp_path / "hours.json").exists() and "is not mended" in stage.not_brought_up(tmp_path)
    assert cli.cmd_inspected(command, said.append, SimpleNamespace(ask=lambda text: "y")) == 0
    assert stage.not_brought_up(tmp_path) is None and (tmp_path / "hours.json").exists()


def test_a_fault_that_waits_is_not_forgotten_by_an_answer_that_records_nothing(tmp_path, monkeypatch):
    from soduck import cli
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    kept = stage.Progress(tmp_path, stage.program_digest())
    for n in range(1, 6):
        kept.set_passed(n, f"day {n}")
    kept.withdraw(1)                                     # stage 1 was begun again: the question still comes
    said, parser = [], cli.parser()
    yes, no = (SimpleNamespace(ask=lambda text, a=a: a) for a in "yn")
    file = ["--file", str(tmp_path / "hours.json")]
    assert cli.cmd_inspected(parser.parse_args(["inspected", *file]), said.append, no) == 0
    for wrong in ("0", "-1", "nan"):
        assert cli.cmd_inspected(parser.parse_args(["inspected", f"--interval={wrong}", *file]), said.append, yes) == 2
    (tmp_path / "hours.json").write_text("{")
    assert cli.cmd_inspected(parser.parse_args(["inspected", *file]), said.append, yes) == 2             # the count cannot be read: nothing is recorded
    assert stage.Progress(tmp_path, "x").data["unmended"]
    (tmp_path / "hours.json").unlink()
    assert cli.cmd_inspected(parser.parse_args(["inspected", *file]), said.append, yes) == 0
    assert not stage.Progress(tmp_path, "x").data.get("unmended")


@pytest.mark.parametrize("number, stops", [(3, False), (4, True), (5, True), (6, True)])
def test_no_stage_on_the_floor_goes_on_with_what_an_inspection_left_open(tmp_path, number, stops):
    rig, _ = duck(tmp_path, number)
    kept = stage.Progress(rig.record, stage.program_digest())
    kept.data["unmended"] = True
    kept.save()
    taken = []
    code = stage.run(number, [stage.Step("one", "one", lambda rig, sheet: taken.append(1))], rig)
    assert code == stops and bool(taken) != stops and any("is not mended" in t for t in rig.said) == stops, rig.said[-4:]
    assert stage.Progress(rig.record, "x").data["unmended"]                          # only the inspection's own answer takes it away


@pytest.mark.parametrize("answers, passes, words", [("yyyyy", 5, "every pass stands"), ("nyy", 2, "stage 3 has not passed, or has been taken back"), ("yn?y", 1, "stage 2 has not passed, or has been taken back"), ("yyyyn", 0, "The arm comes off for stage 1")])
def test_an_inspection_that_tightened_a_horn_s_screw_has_its_stage_come_again(tmp_path, monkeypatch, answers, passes, words):
    """The zero had moved, and it walked on: a hip's shows in nothing that is read later."""
    from soduck import cli
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    kept = stage.Progress(tmp_path, stage.program_digest())
    for n in range(1, 6):
        kept.set_passed(n, f"day {n}")
    said, left = [], iter("y" + answers)
    hands = SimpleNamespace(ask=lambda text: next(left))
    assert cli.cmd_inspected(cli.parser().parse_args(["inspected", "--file", str(tmp_path / "hours.json")]), said.append, hands) == 0
    kept = stage.Progress(tmp_path, stage.program_digest())
    assert [n for n in range(1, 6) if kept.passed(n)] == list(range(1, passes + 1)) and not kept.asks() and words in said[-1], said
    assert (stage.not_brought_up(tmp_path) is None) == (passes == 5)


@pytest.mark.parametrize("servo, asks", [(12, {"horn", "arm"}), (42, {"arm"}), (40, {"arm", "body"}), (10, {"horn", "arm", "body"}), (20, {"horn", "arm", "body"}), (21, {"horn", "arm", "body"}), (13, {"horn", "arm"})])
def test_a_servo_that_goes_in_with_the_hips_out_asks_for_stage_1_too(servo, asks):
    """The foot switches are unplugged for it, and only stage 1 looks at them."""
    for what, do in ((f"feedback stop: servos not answering: [{servo}]", stage.PLUGS), (f"servo {servo}: torque off by itself", "push its plugs home at both ends. If it comes again, it gets a new one")):
        assert stage.sent_to(stage.Stop(what, do), 5) == asks
        assert stage.sent_to(stage.Stop(what, do), 2) == asks & {"arm", "body"}
    every = sorted(config.ARM_IDS.values())
    assert "body" not in stage.sent_to(stage.Stop(f"servos not answering: {every}", stage.PLUGS), 5)          # the fuse


@pytest.mark.parametrize("off, teeth", [(-22.9, "2 teeth"), (71.6, "5 teeth"), (14.0, "a tooth"), (-92.0, "6 teeth")])
def test_a_leg_horn_on_a_wrong_tooth_is_told_by_how_many(off, teeth):
    with pytest.raises(stage.Stop) as stop:
        stage_robot.one_zero("left_knee", {}, off, 11.2)
    assert f"its horn is {teeth} off" in stop.value.do and ("a quarter turn round" in stop.value.do) == (off == -92.0) and "prepare left_knee turns it" in stop.value.do


def asked(monkeypatch, folder, *answers):
    """`python -m soduck asked`, which `stage.sh walk` runs where something is open."""
    from soduck import cli
    monkeypatch.setattr(stage, "RECORD", folder)
    left, questions, said = list(answers), [], []

    def ask(text):
        questions.append(text)
        if not left:
            raise EOFError
        return left.pop(0)
    code = cli.cmd_asked(cli.parser().parse_args(["asked"]), said.append, SimpleNamespace(ask=ask))
    return code, questions, said, stage.Progress(folder, stage.program_digest())


def up_to_5(folder):
    kept = stage.Progress(folder, stage.program_digest())
    for n in range(1, 6):
        kept.set_passed(n, f"day {n}")
    return kept


def test_before_a_walk_what_a_repair_left_open_is_asked_at_once(tmp_path, monkeypatch):
    """The refusal sent to stage 5, which had the stand moved to the floor before it asked, and then sent back to the table for stage 3."""
    up_to_5(tmp_path).ask("horn", "cells")
    code, questions, said, kept = asked(monkeypatch, tmp_path, "what", "y", "y")
    assert code == 0 and len(questions) == 3 and "every pass stands" in said[-1] and not kept.asks() and stage.not_brought_up(tmp_path) is None
    kept.ask("horn")
    code, questions, said, kept = asked(monkeypatch, tmp_path, "n")
    assert code == 0 and "stage 3 has not passed" in said[-1] and kept.passed(2) and not kept.passed(3)


def test_a_question_without_an_answer_stays_open(tmp_path, monkeypatch):
    up_to_5(tmp_path).ask("horn", "cells")
    code, _, said, kept = asked(monkeypatch, tmp_path, "y")
    assert code == 1 and "still to be answered" in said[-1] and kept.asks() == ["horn"] and stage.not_brought_up(tmp_path)


@pytest.mark.parametrize("answer", ["y", "n"])
def test_before_a_walk_a_robot_left_on_the_floor_is_asked_about(tmp_path, monkeypatch, answer):
    up_to_5(tmp_path).set_floor(stage.WALK)
    assert "stage.sh walk asks whether it fell" in stage.not_brought_up(tmp_path)
    code, questions, said, kept = asked(monkeypatch, tmp_path, answer)
    assert code == 0 and "Are you sure that the robot itself stayed without a fall" in questions[0] and len(questions) == 1
    if answer == "y":
        assert stage.not_brought_up(tmp_path) is None and kept.passed(5)
    else:
        assert kept.fell() == stage.WALK and "the robot fell in a walk" in said[-1] and "stage.sh inspected, before the first of the stages" in said[-1]


def test_a_new_part_after_an_inspection_that_found_something_says_what_else_is_missing(tmp_path, monkeypatch):
    """Stage 4 stopped for it, two evenings later and with the mat out."""
    from soduck import cli
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    kept, said = up_to_5(tmp_path), []
    args = cli.parser().parse_args(["changed", "mount", "--file", str(tmp_path / "hours.json")])
    assert cli.cmd_changed(args, said.append) == 0 and not any("stage.sh inspected" in t for t in said)
    kept = stage.Progress(tmp_path, stage.program_digest())
    kept.data["unmended"] = True
    kept.save()
    assert cli.cmd_changed(args, said.append) == 0 and any("now also bash robot/stage.sh inspected" in t for t in said)


def test_new_cells_are_one_command_and_file_no_inspection(tmp_path, monkeypatch):
    """The page sent to `inspected` for it, which began the inspection's hours anew although nobody had looked."""
    from soduck import cli
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    up_to_5(tmp_path)
    said, args = [], cli.parser().parse_args(["changed", "cells", "--file", str(tmp_path / "hours.json")])
    assert cli.cmd_changed(args, said.append) == 0 and "measures only what a walk needs of the new cells" in said[-1]
    kept = stage.Progress(tmp_path, stage.program_digest())
    assert kept.passed(2) and not kept.passed(3) and [s.key for s in stage_robot.STAGES[3] if s.key not in kept.steps(3)] == ["voltage"]
    assert not (tmp_path / "hours.json").exists()


def test_an_inspection_after_a_stop_on_the_floor_asks_whether_it_fell_first(tmp_path, monkeypatch):
    """It ended in: walk asks whether it fell. And the walk is set up on the floor, with the arm that had just come off."""
    from soduck import cli
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    up_to_5(tmp_path).set_floor(5)
    left, questions, said = ["n", "y", "y", "n", "y", "y", "y"], [], []
    hands = SimpleNamespace(ask=lambda text: (questions.append(text), left.pop(0))[1])
    assert cli.cmd_inspected(cli.parser().parse_args(["inspected", "--file", str(tmp_path / "hours.json")]), said.append, hands) == 0
    assert "Are you sure that the robot itself stayed without a fall" in questions[0] and "stage 2 has" in said[-1]
    assert stage.Progress(tmp_path, stage.program_digest()).floor() is None


@pytest.mark.parametrize("key, clears", [("horn", True), ("cells", False)])
def test_a_repair_answered_before_a_walk_gives_every_reach_another_try_too(tmp_path, monkeypatch, key, clears):
    from soduck import armprep, cli
    monkeypatch.setattr(cli, "HOME", tmp_path)
    armprep.merge_config(tmp_path / "duck_config.json", left_out={"study": ["92"]})
    up_to_5(tmp_path).ask(key)
    asked(monkeypatch, tmp_path, "n")
    assert bool(json.loads((tmp_path / "duck_config.json").read_text())["left_out"]) != clears
