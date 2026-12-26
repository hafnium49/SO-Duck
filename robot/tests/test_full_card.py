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
