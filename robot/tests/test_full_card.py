"""A memory card that is full, or that the system has made read-only, in the middle of a stage: the robot's own end is seen to all the
same, the hand is told, and nothing counts as passed that is not written down."""

import errno
import json
import types
from pathlib import Path

import pytest

from soduck import stage

import random_stages


def rig(folder):
    said, held = [], []
    walker = types.SimpleNamespace(powered=True, stand_still=lambda: held.append("stood"), close=lambda: held.append("closed"))
    r = stage.Rig(port="none", config=folder / "duck_config.json", record=folder / "record", say=said.append)
    r.held = walker
    return r, said, held


def steps(at):
    """Three steps; the card fills up as the one at `at` runs."""
    def step(k):
        def run(rig, sheet):
            if k == at:
                random_stages.card(rig, True)
            sheet.note(f"reading {k}", 1.0, "1.0")
        return stage.Step(f"s{k}", f"Step {k}", run)
    return tuple(step(k) for k in range(3))


@pytest.fixture(autouse=True)
def card_back():
    yield
    Path.write_text = random_stages.WRITE


@pytest.mark.parametrize("at", [0, 1, 2])
def test_a_full_card_is_a_stop_that_leaves_the_robot_standing(tmp_path, at):
    r, said, held = rig(tmp_path)
    assert stage.run(1, steps(at), r) == 1
    assert held == ["stood", "closed"]
    assert "STOP: stage 1, nothing can be written where the record is kept (No space left on device" in said[-1] and "off and on" in said[-1]
    assert not any("PASS" in t for t in said) and not any("Traceback" in t for t in said)
    random_stages.card(r, False)
    assert stage.Progress(r.record, stage.program_digest()).steps(1) == [f"s{k}" for k in range(at)]
    r.held = None
    assert stage.run(1, steps(None), r) == 0                 # once it can be written again it goes on from there


def test_the_card_fills_up_with_the_last_step_done(tmp_path):
    """Then all but the pass is written, and a pass that is not written down is none."""
    r, said, _ = rig(tmp_path)
    written = stage.Progress.set_passed

    def full(self, *args):
        raise OSError(errno.EROFS, "Read-only file system", str(self.path))
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(stage.Progress, "set_passed", full)
        assert stage.run(1, steps(None), r) == 1
    assert "Read-only file system" in said[-1] and stage.Progress.set_passed is written
    assert not stage.Progress(r.record, stage.program_digest()).passed(1)


def test_an_error_of_the_program_on_a_full_card_still_brings_the_robot_to_a_stand(tmp_path):
    r, said, held = rig(tmp_path)

    def wrong(rig, sheet):
        random_stages.card(rig, True)
        raise ZeroDivisionError("a slip of the program's")
    assert stage.run(1, (stage.Step("s", "A step", wrong),), r) == 1
    assert held == ["stood", "closed"] and "ZeroDivisionError" in said[-1]


def test_another_error_of_the_system_is_not_told_as_the_card(tmp_path):
    r, said, held = rig(tmp_path)

    def wrong(rig, sheet):
        raise OSError(errno.EIO, "Input/output error")
    assert stage.run(1, (stage.Step("s", "A step", wrong),), r) == 1
    assert "the stage's command failed (OSError" in said[-1] and "Input/output" in said[-1]
    records = [json.loads(p.read_text()) for p in (r.record / "stage1").glob("stage1_*.json")]
    assert [x["verdict"] for x in records] == ["STOP"]


def records(r):
    return [json.loads(p.read_text()) for p in (r.record / "stage1").glob("stage1_*.json")]


@pytest.mark.parametrize("write", ["set_passed", "hand_on"])
def test_the_record_and_the_command_say_the_same(tmp_path, write):
    """A PASS in the record of a stage that told STOP would be taken for evidence."""
    r, said, _ = rig(tmp_path)
    progress, draft = stage.Progress(r.record, stage.program_digest()), Path.replace

    def full(self, target):
        if self.name == "stages.json.new" and json.loads(self.read_text())["passed"]:
            raise OSError(errno.ENOSPC, "No space left on device", str(self))
        return draft(self, target)

    def handing(progress):
        assert progress.passed(1)                            # what it hands on names the pass
        raise OSError(errno.ENOSPC, "No space left on device", "for_the_duck.json")
    with pytest.MonkeyPatch.context() as patch:
        if write == "set_passed":
            patch.setattr(Path, "replace", full)
        assert stage.run(1, steps(None), r, hand_on=handing if write == "hand_on" else None) == 1
    assert "nothing can be written" in said[-1] and [x["verdict"] for x in records(r)] == ["STOP"]
    progress = stage.Progress(r.record, stage.program_digest())
    assert not progress.passed(1) and progress.steps(1) == ["s0", "s1", "s2"]        # nothing is to be done again but the end
    r.held = None
    assert stage.run(1, steps(None), r) == 0 and stage.Progress(r.record, stage.program_digest()).passed(1)


def test_a_step_that_was_taken_back_is_no_pass(tmp_path):
    r, said, _ = rig(tmp_path)

    def back(rig, sheet):
        rig.done.remove("a")
    assert stage.run(1, (stage.Step("a", "A", lambda rig, sheet: None), stage.Step("b", "B", back)), r) == 1
    assert "taken back" in said[-1] and records(r)[0]["verdict"] == "STOP"


@pytest.mark.parametrize("where", ["before", "after"])
def test_stage_2s_files_on_a_full_disk_of_the_pc(tmp_path, monkeypatch, where):
    """What stage 2 takes over from the Duck and hands on to it is written outside its steps."""
    from soduck import cli, handover
    said = []

    def full(*args, **more):
        raise OSError(errno.ENOSPC, "No space left on device", "for_the_duck.json")
    monkeypatch.setattr(handover, "begun" if where == "before" else "pack", full)
    monkeypatch.setattr(handover, "to_pc", lambda *a: a[2].set_passed(1, "before"))
    monkeypatch.setattr(cli, "stage_steps", lambda n: (stage.Step("s", "A step", lambda rig, sheet: None),))
    monkeypatch.setattr(cli, "_end_as_by_hand", lambda: None)
    args = types.SimpleNamespace(stage=2, port="none", config=str(tmp_path / "duck_config.json"), record=str(tmp_path / "record"), policy=None,
                                 scripts=str(tmp_path), seller=str(tmp_path), fetched=str(tmp_path), again=False)
    assert cli.cmd_stage(args, said.append) == 1
    assert "STOP: stage 2, nothing can be written" in said[-1] and "What to do: " in said[-1] and not any("PASS" in t for t in said)
    assert not stage.Progress(tmp_path / "record", stage.program_digest()).passed(2)
