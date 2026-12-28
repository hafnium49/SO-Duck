"""What the PC takes from the Pi for stage 2, and the Pi from the PC after it (soduck/handover.py)."""

import json
from pathlib import Path

import pytest

from soduck import handover, stage

FIRST = {"at": "2026-12-24 10:00:00", "digest": "a"}
FOUND = {"arm_signs": {"shoulder_yaw": -1}, "arm_offsets": {"shoulder_yaw": 0.1}, "saturation": {"max_time_s": 0.2}}


@pytest.fixture
def two(tmp_path):
    """The Pi after stage 1 and the PC with what was fetched from it."""
    pi, pc, fetched = tmp_path / "pi", tmp_path / "pc", tmp_path / "fetched"
    for f in (pi / "stage2", pc / "stage2", fetched):
        f.mkdir(parents=True)
    (pi / "duck_config.json").write_text(json.dumps({"start_paused": True, "stage_1": {"free_control": False}}))
    there = stage.Progress(pi, "a")
    there.data["passed"]["1"] = FIRST
    there.save()
    for name in ("duck_config.json", "stages.json"):
        (fetched / name).write_bytes((pi / name).read_bytes())
    return pi, pc, fetched


def on_pc(pc, fetched):
    here = stage.Progress(pc, "a")
    handover.to_pc(fetched, pc / "duck_config.json", here)
    return here


def after_stage_2(pi, pc, fetched, when="2026-12-24 12:00:00"):
    here = on_pc(pc, fetched)
    config = pc / "duck_config.json"
    config.write_text(json.dumps(json.loads(config.read_text()) | FOUND))
    here.set_passed(2, when)
    sent = handover.pack(config, here, pc / "stage2")
    (pi / "stage2" / handover.FILE).write_bytes(sent.read_bytes())


def take(pi):
    there = stage.Progress(pi, "a")
    return handover.to_pi(pi, pi / "duck_config.json", there, say=lambda text: None), stage.Progress(pi, "a")


def test_there_and_back(two):
    pi, pc, fetched = two
    after_stage_2(pi, pc, fetched)
    taken, there = take(pi)
    data = json.loads((pi / "duck_config.json").read_text())
    assert taken and there.passed(2) and data == {"start_paused": True, "stage_1": {"free_control": False}} | FOUND
    there.set_passed(3, "later")
    assert take(pi)[0] is False and take(pi)[1].passed(3)                   # once: a later stage's pass stays
    after_stage_2(pi, pc, fetched, "2026-12-25 09:00:00")                   # stage 2 passed again: stage 3 has to follow again
    taken, there = take(pi)
    assert taken and there.passed(2) and not there.passed(3)


def test_the_pc_keeps_what_stage_2_stored_and_takes_the_rest(two):
    pi, pc, fetched = two
    on_pc(pc, fetched)
    (pc / "duck_config.json").write_text(json.dumps(FOUND | {"start_paused": False}))
    on_pc(pc, fetched)
    assert json.loads((pc / "duck_config.json").read_text()) == {"start_paused": True, "stage_1": {"free_control": False}} | FOUND


def test_nothing_passes_without_stage_1_or_after_another(two):
    pi, pc, fetched = two
    after_stage_2(pi, pc, fetched)
    there = stage.Progress(pi, "a")
    there.set_passed(1, "2026-12-26 08:00:00")                              # stage 1 anew: the old stage 2 does not count
    taken, there = take(pi)
    assert taken is False and not there.passed(2)
    (fetched / "stages.json").write_bytes((pi / "stages.json").read_bytes())
    here = on_pc(pc, fetched)
    assert here.passed(1) and not here.passed(2)
    (fetched / "stages.json").write_text("not json")
    assert not on_pc(pc, fetched).passed(1)


def test_a_stage_2_begun_again_takes_the_pass_back_on_the_duck_too(two):
    pi, pc, fetched = two
    after_stage_2(pi, pc, fetched)
    there = take(pi)[1]
    there.set_passed(3, "later")
    there.set_steps(4, ["down"])
    here = on_pc(pc, fetched)
    handover.begun(here, pc / "stage2")
    (pi / "stage2" / handover.FILE).write_bytes((pc / "stage2" / handover.FILE).read_bytes())
    taken, there = take(pi)
    assert taken is False and there.passed(1) and not there.passed(2) and not there.passed(3) and there.steps(4) == []


def test_new_zeros_have_every_later_step_taken_again(two):
    pi, pc, fetched = two
    after_stage_2(pi, pc, fetched)
    there = take(pi)[1]
    there.set_steps(3, ["legs", "study"])                                   # stage 3 stopped half way on the old zeros
    after_stage_2(pi, pc, fetched, "2026-12-25 09:00:00")
    assert take(pi)[1].steps(3) == []
    there = take(pi)[1]
    there.set_steps(4, ["down"])
    there.set_passed(3, "now")
    assert stage.Progress(pi, "a").steps(4) == []


@pytest.mark.parametrize("damage", ["not json", "[]", "{}", json.dumps({"after": FIRST, "passed": {"at": "x"}, "config": {"arm_signs": {}}})])
def test_a_damaged_file_gives_no_pass(two, damage):
    pi, _, _ = two
    before = (pi / "duck_config.json").read_bytes()
    (pi / "stage2" / handover.FILE).write_text(damage)
    taken, there = take(pi)
    assert taken is False and not there.passed(2) and (pi / "duck_config.json").read_bytes() == before


def test_a_fall_is_over_only_with_a_new_pass_of_stage_2_and_stage_3_follows_it(two):
    pi, pc, fetched = two
    after_stage_2(pi, pc, fetched)
    _, there = take(pi)
    for n in (3, 4):
        there.set_passed(n, "before the fall")
    there.set_fell(4)
    assert take(pi)[1].fell() == 4                                          # the file of the pass before it is still there, and changes nothing
    handover.begun(on_pc(pc, fetched), pc / "stage2")
    (pi / "stage2" / handover.FILE).write_bytes((pc / "stage2" / handover.FILE).read_bytes())
    assert not take(pi)[1].passed(2)
    after_stage_2(pi, pc, fetched, "2026-12-26 09:00:00")
    there = take(pi)[1]
    assert there.fell() is None and there.passed(2) and not there.passed(3) and not there.passed(4)


def test_a_stage_2_run_at_once_after_a_fall_is_not_taken_back_by_the_question_about_the_floor(two):
    """The stop was pressed as it fell. Whoever went straight to stage 2 was asked at stage 3 whether it fell, and an honest answer took the new pass back."""
    pi, pc, fetched = two
    after_stage_2(pi, pc, fetched)
    _, there = take(pi)
    there.data["floor"] = 4
    there.save()
    assert take(pi)[1].floor() == 4                                         # the old pass again: the question stays
    (fetched / "stages.json").write_bytes((pi / "stages.json").read_bytes())
    assert on_pc(pc, fetched).asks() == ["body"]                            # and stage 2 asks about the look inside, before the arm goes back on
    after_stage_2(pi, pc, fetched, "2026-12-26 09:00:00")
    there = take(pi)[1]
    assert there.floor() is None and there.passed(2) and there.asks() == ["body", "fell"]            # whether it fell is asked by itself: an n takes no pass back


def test_a_stage_2_from_before_the_fall_leaves_the_question_about_the_floor(two):
    """Passed on the PC, and then a walk ended on the floor before stage 3 took that pass over."""
    pi, pc, fetched = two
    after_stage_2(pi, pc, fetched)
    take(pi)
    after_stage_2(pi, pc, fetched, "2026-12-26 09:00:00")
    there = stage.Progress(pi, "a")
    there.data["floor"] = stage.WALK
    there.save()
    there = take(pi)[1]
    assert there.floor() == stage.WALK and there.passed(2)


@pytest.mark.parametrize("half", [True, False])
def test_a_link_changed_in_the_middle_of_stage_2_is_asked_about_on_the_pc(two, half):
    """It went on with the shoulder yaw's old zero, and its pass answered the Duck's question."""
    pi, pc, fetched = two
    on_pc(pc, fetched).set_steps(2, ["set_up", "offsets"] if half else [])
    stage.Progress(pi, "a").ask("forearm", "arm")
    (fetched / "stages.json").write_bytes((pi / "stages.json").read_bytes())
    assert on_pc(pc, fetched).asks() == (["arm", "forearm"] if half else [])
    if not half:                                                            # nor in the middle of this stage 2, which began after the change
        on_pc(pc, fetched).set_steps(2, ["set_up", "offsets"])
        assert on_pc(pc, fetched).asks() == []


def test_another_pcs_old_pass_does_not_come_back(two):
    """Stage 2 passed on one PC, later on another, then a stage run from the first: its old zeros came back, and a fall was forgotten with them."""
    pi, pc, fetched = two
    after_stage_2(pi, pc, fetched)
    old = (pi / "stage2" / handover.FILE).read_bytes()
    assert take(pi)[0]
    after_stage_2(pi, pc, fetched, "2027-02-20 12:00:00")
    taken, there = take(pi)
    assert taken and there.data["passed"]["2"]["at"].startswith("2027-02-20")
    there.set_fell(stage.WALK)
    (pi / "stage2" / handover.FILE).write_bytes(old)
    taken, there = take(pi)
    assert taken is False and there.fell() == stage.WALK and there.data["passed"]["2"]["at"].startswith("2027-02-20")
    after_stage_2(pi, pc, fetched, "2027-03-01 12:00:00")
    taken, there = take(pi)
    assert taken and there.fell() is None


def test_a_newer_program_says_what_it_would_end(tmp_path):
    there = stage.Progress(tmp_path, "old-gate")
    for n in range(1, 5):
        there.set_passed(n, "then")
    there.add_part(5, "a posture")
    assert stage.undone_by_this(tmp_path, tmp_path) == "passed: 3, 4; begun: 5"
    assert stage.undone_by_this(tmp_path, Path(stage.__file__).parent) == ""              # it is there already
    now = stage.Progress(tmp_path, stage.program_digest())
    now.data = {"steps": {}, "passed": {}}
    now.set_passed(3, "now")
    now.set_steps(4, ["a step"])
    assert stage.undone_by_this(tmp_path, tmp_path) == "" == stage.undone_by_this(tmp_path / "nothing yet", tmp_path)


def test_a_stage_2_begun_on_another_pc_before_the_pass_does_not_take_it_back(two):
    pi, pc, fetched = two
    after_stage_2(pi, pc, fetched, "2027-02-20 12:00:00")
    assert take(pi)[0]
    for when, stays in (("2027-02-19 20:00:00", True), ("2027-02-21 20:00:00", False)):
        other = pc.parent / f"another PC {stays}"
        handover.begun(on_pc(other, fetched), other / "stage2", when)
        (pi / "stage2" / handover.FILE).write_bytes((other / "stage2" / handover.FILE).read_bytes())
        assert take(pi)[0] is False and take(pi)[1].passed(2) is stays


def test_a_pass_that_the_pc_knew_of_ends_whatever_its_clock_says(two):
    pi, pc, fetched = two
    after_stage_2(pi, pc, fetched, "2027-02-20 12:00:00")
    assert take(pi)[0]
    here = on_pc(pc, fetched)
    handover.begun(here, pc / "stage2", "2027-02-20 11:30:00")
    here.withdraw(2)
    handover.begun(on_pc(pc, fetched), pc / "stage2", "2027-02-20 11:31:00")           # begun, broken off and begun again
    (pi / "stage2" / handover.FILE).write_bytes((pc / "stage2" / handover.FILE).read_bytes())
    assert take(pi)[0] is False and not take(pi)[1].passed(2)


def test_a_stage_2_older_than_the_ducks_own_is_not_taken(two):
    """Passed on this PC and never brought there, then taken on another one: the older zeros took the place of the newer."""
    pi, pc, fetched = two
    after_stage_2(pi, pc, fetched, "2026-12-25 09:00:00")
    assert take(pi)[0]
    after_stage_2(pi, pc, fetched, "2026-12-24 12:00:00")
    said, there = [], stage.Progress(pi, "a")
    assert not handover.to_pi(pi, pi / "duck_config.json", there, said.append)
    assert there.data["passed"]["2"]["at"] == "2026-12-25 09:00:00" and "is older than the one that the Duck has" in said[0]


def test_a_stage_2_that_follows_the_ducks_own_is_taken_whatever_the_clock_says(two):
    """The PC's clock went back between the two: the Duck kept the old zeros, and went on. A reviewer found it."""
    pi, pc, fetched = two
    after_stage_2(pi, pc, fetched, "2026-12-25 09:00:00")
    assert take(pi)[0]
    handover.begun(on_pc(pc, fetched), pc / "stage2", fetched=fetched)
    after_stage_2(pi, pc, fetched, "2026-12-24 20:00:00")
    taken, there = take(pi)
    assert taken and there.data["passed"]["2"]["at"] == "2026-12-24 20:00:00"


def test_a_stage_2_after_another_stage_1_is_not_taken_without_a_word(two):
    pi, pc, fetched = two
    after_stage_2(pi, pc, fetched)
    there = stage.Progress(pi, "a")
    there.set_passed(1, "2026-12-26 10:00:00")
    said = []
    assert not handover.to_pi(pi, pi / "duck_config.json", there, said.append) and "came after another stage 1" in said[0]


def test_a_servo_prepared_since_stage_2_is_asked_about_after_its_findings_are_taken_over(two):
    """The findings settle every question about the arm, and this one is about what came after them."""
    pi, pc, fetched = two
    after_stage_2(pi, pc, fetched)
    handover.servos_new(["shoulder_pitch:measured", "left_hip_pitch:measured", "left_knee"], pi, pi / "duck_config.json")
    assert not stage.Progress(pi, stage.program_digest()).asks()                     # stage 2 has measured the arm since
    handover.servos_new(["wrist_flex", "left_knee"], pi, pi / "duck_config.json")
    there = stage.Progress(pi, stage.program_digest())
    assert there.data["passed"]["2"]["at"] == "2026-12-24 12:00:00" and there.asks() == ["arm"]         # stage 3 has not measured the knee yet


@pytest.mark.parametrize("half, joint, asks", [(True, "wrist_flex", ["arm"]), (False, "wrist_flex", []), (True, "left_ankle", []), (False, "shoulder_yaw", ["body"]), (True, "right_hip_roll", ["arm", "body"]), (True, "wrist_flex:measured", [])])
def test_a_servo_prepared_in_the_middle_of_stage_2_is_asked_about_on_the_pc(two, half, joint, asks):
    pi, pc, fetched = two
    here = stage.Progress(pc, stage.program_digest())
    here.data["passed"]["1"] = FIRST
    here.set_steps(2, ["wiring"] if half else [])
    handover.servos_new([joint], pc, on_pc=True)
    assert sorted(stage.Progress(pc, stage.program_digest()).asks()) == asks
