"""random_stages.py: two of its stories, and each of its rules broken on purpose, or the stories would pass whatever the stages do."""
import pytest
import random_stages as stages
from soduck import stage, stage_robot

QUICK = [s for s in stage_robot.STAGES[5] if s.every]                # the steps that every start takes: what a story needs to be one


@pytest.fixture
def quick(monkeypatch):
    monkeypatch.setitem(stage_robot.STAGES, 5, QUICK)
    monkeypatch.setitem(stages.SPAN_S, 5, 0.5)


@pytest.mark.parametrize("what", ["a servo is silent", "Ctrl-C"])
def test_a_stage_that_breaks_goes_on_once_it_is_repaired(tmp_path, quick, what):
    assert stages.Story(3, tmp_path, 5, what).run().startswith("stopped, then passed")


def test_nothing_broken_is_no_story(tmp_path, quick, monkeypatch):
    monkeypatch.setitem(stages.SPAN_S, 5, 1e6)
    assert stages.Story(3, tmp_path, 5, "Ctrl-C").run() == "sound"


@pytest.mark.parametrize("rule, words", [("fails", "failed by itself"), ("dumb", "says nothing to do"), ("untold", "nobody is told"), ("passes", "passed over"), ("stuck", "repaired, and yet"), ("mute", "does not name what broke")])
def test_each_rule_can_be_broken(tmp_path, quick, monkeypatch, rule, words):
    story = stages.Story(3, tmp_path, 5, "the USB port fails" if rule == "stuck" else "a servo is silent")
    real, runs = stage.run, []

    def run(number, steps, rig):
        runs.append(number)
        code = real(number, steps, rig)
        last, record = rig.verdict(number)
        if rule == "fails":
            (rig.folder / "error.txt").write_text("a traceback")
        if rule == "dumb":
            path = sorted(rig.folder.glob(f"stage{number}_*.json"))[-1]
            path.write_text(stages.json.dumps(record | {"do": ""}))
        if rule == "mute":
            path = sorted(rig.folder.glob(f"stage{number}_*.json"))[-1]
            path.write_text(stages.json.dumps(record | {"do": "Look at it"}))
            rig.said[-1] = "STOP: stage 5, something"
        if rule == "untold":
            rig.sim.servos[11].set("Torque_Enable", 1)
            rig.said[:] = [t.replace("press", "touch") for t in rig.said]
        if rule == "passes":
            rig.now += 60
            return 0
        return code
    monkeypatch.setattr(stage, "run", run)
    if rule == "stuck":
        story.repair = lambda: None
    with pytest.raises(stages.Broken, match=words):
        story.run()
