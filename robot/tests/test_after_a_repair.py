"""A stop that sends the person to a screw or to a new part: what was measured with the old one counts no more."""
import pytest

from soduck import stage
from test_stage_robot import cleared, duck, leg, tail, take


@pytest.mark.parametrize("question, first", [("no crack and no white line", 1), ("stay still under the nail", 1), ("Are both whole", 2)])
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
    assert rig.progress.passed(3) and rig.progress.horn() == 5
    real, asked = rig.hands.answer, []
    rig.hands.answer = lambda text: (asked.append(text), answer)[1] if "Is every horn of the legs" in text else real(text)
    take(rig, 5)
    assert len(asked) == 1 and rig.progress.horn() is None
    assert rig.progress.passed(3) is passes
    if not passes:
        assert "stage 3 has not passed" in rig.said[-1] and "Run stage 3 first" in rig.said[-1]


def test_the_question_for_the_horns_outlives_the_command(tmp_path):
    kept = stage.Progress(tmp_path, "a digest")
    kept.set_horn(4)
    assert stage.Progress(tmp_path, "a digest").horn() == 4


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
