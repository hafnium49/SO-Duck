"""A reach that tips this robot is left out for good, on the person's word (stage 4, stage_robot.leave_out)."""

import json

import pytest

from soduck import armprep, library, stage_robot

from test_stage_robot import duck, port_at_start, stopped, switch, tail, take

NAMES = ("47", "28", "46", "51", "07", "92")            # in the order in which they are taken: the best supported first


def tips_at(rig, names):
    """The robot leans over by itself as the arm goes to one of these."""
    plain = rig.body.imu

    def imu():
        m = rig.controller.machine
        rig.body.side = 5.0 if m.mode == "moving" and m.targets[m.selected] in names else 0.0
        return plain()
    rig.body.imu = imu


def again(rig, port):
    switch(port, False)
    port_at_start(rig)
    rig.body.feet, rig.on_floor, rig.held, rig._bus, rig.live = (True, True), None, None, None, False       # another process


@pytest.mark.parametrize("answer", ["y", "n"])
def test_a_reach_that_tips_the_robot_is_offered_to_be_left_out(tmp_path, answer):
    """Stage 4 stopped at it at every run, and only a session could end that."""
    rig, port = duck(tmp_path, 4, targets=NAMES)
    tips_at(rig, ("92",))
    assert take(rig, 4, "template", "set_down", "study") == 1
    stopped(rig, 4, "study 92: the trunk leaned", "answer y when the next run asks")
    again(rig, port)
    rig.hands.answers["leave this one out for good"] = lambda p: answer
    code = take(rig, 4, "template", "set_down", "study")
    asked = [t for t in rig.hands.asked if "leave this one out" in t]
    assert len(asked) == 1 and 'reach "92": study 92: the trunk leaned by' in asked[0] and "the 5 others stay" in asked[0]
    if answer == "y":
        assert code == 0 and json.loads(rig.config.read_text())["left_out"] == {"study": ["92"]} and not (rig.record / "tipped.json").exists(), tail(rig)
    else:                                               # tried once more, and offered again if it tips again
        assert code == 1 and "left_out" not in json.loads(rig.config.read_text()) and (rig.record / "tipped.json").exists(), tail(rig)
        stopped(rig, 4, "study 92: the trunk leaned")


def test_what_is_left_out_is_not_taken_again(tmp_path):
    rig, _ = duck(tmp_path, 4, targets=NAMES)
    armprep.merge_config(rig.config, left_out={"study": ["92"]})
    tips_at(rig, ("92",))
    assert take(rig, 4, "template", "set_down", "study") == 0, tail(rig)
    assert "92" not in rig.controller.machine.targets and "07" in rig.controller.machine.targets


@pytest.mark.parametrize("weak", ["47", "28", "51"])
def test_a_tip_among_the_first_reaches_is_no_weak_reach(tmp_path, weak):
    """A slipped horn or a turned IMU tips the best supported ones too: they would be left out one after the other, and the fault with them."""
    rig, _ = duck(tmp_path, 4, targets=NAMES)
    tips_at(rig, (weak,))
    assert take(rig, 4, "template", "set_down", "study") == 1
    stopped(rig, 4, f"study {weak}: ")
    assert not (rig.record / "tipped.json").exists()


@pytest.mark.parametrize("last", [{"stance": "walking", "reach": "92", "what": "x"}, {"stance": "study", "reach": "pickup", "what": "x"}, {"stance": "study"}, [], None])
def test_another_stances_reach_or_a_damaged_file_asks_nothing(tmp_path, last):
    rig, _ = duck(tmp_path, 4, targets=NAMES[:2])
    rig.record.mkdir(parents=True, exist_ok=True)
    (rig.record / "tipped.json").write_text("half" if last is None else json.dumps(last))
    assert take(rig, 4, "template", "set_down", "study") == 0, tail(rig)
    assert not any("leave this one out" in t for t in rig.hands.asked)


def test_no_more_than_eight_of_a_stance_go(tmp_path):
    rig, _ = duck(tmp_path, 4, targets=NAMES)
    armprep.merge_config(rig.config, left_out={"study": [f"no such {n}" for n in range(stage_robot.LEAVE_OUT)]})
    rig.record.mkdir(parents=True, exist_ok=True)
    (rig.record / "tipped.json").write_text(json.dumps({"stance": "study", "reach": "92", "what": "the trunk leaned by 5"}))
    assert take(rig, 4, "template", "set_down", "study") == 0, tail(rig)
    assert not any("leave this one out" in t for t in rig.hands.asked)


def test_an_arm_that_was_touched_is_no_weak_reach(tmp_path):
    from types import SimpleNamespace
    rig = SimpleNamespace(record=tmp_path)
    drive = SimpleNamespace(machine=SimpleNamespace(mode="arm"))
    stage_robot.tipped(rig, drive, "study", "92", "study 92: the arm off its target: 4.0 deg", 9)
    assert not (tmp_path / "tipped.json").exists()
    for what, mode in (("study 92: a sole off the floor for: 0.4 s", "arm"), ("fallen: the IMU reads 50 deg", "arm"), ("anything", "fallen")):
        drive.machine.mode = mode
        stage_robot.tipped(rig, drive, "study", "92", what, 4)
        assert json.loads((tmp_path / "tipped.json").read_text())["reach"] == "92"
        (tmp_path / "tipped.json").unlink()


def test_the_park_and_the_pickup_are_never_left_out():
    sets = library.load()[0]
    whole, less = sets["study"], sets["study"].without(["park", "pickup", "92", "nothing"])
    assert set(whole.targets) - set(less.targets) == {"92"} and set(whole.library) - set(less.library) == {"hub_to_92"}
    assert less.park_supported is whole.park_supported and "92" in whole.targets


@pytest.mark.parametrize("settings", [None, {}, {"left_out": None}, {"left_out": ["92"]}, {"left_out": {"study": "92"}}, {"left_out": {"walking": ["92"]}}])
def test_a_damaged_setting_leaves_nothing_out(settings):
    assert library.left_out(settings, "study") == []


@pytest.mark.parametrize("every_reach", [False, True])
def test_the_walking_program_leaves_it_out_too_and_stage_3_takes_it(every_reach):
    """On the stand nothing can tip, and stage 3 looks at every reach there."""
    import types
    from soduck import config, walk
    from soduck.bus import Bus
    from soduck.hwi import HWI
    from soduck.simbus import duck as servos
    kept = types.SimpleNamespace(json_config={"left_out": {"walking": ["84"], "study": ["92"]}})
    walker = types.SimpleNamespace(hwi=HWI(bus=Bus(servos(list(config.ALL_IDS.values())))), imu=None, feet_contacts=None, duck_config=kept)
    machine = walk.build_controller(walker, no_pad=True, terminal=types.SimpleNamespace(), every_reach=every_reach).machine
    assert ("84" in machine.sets["walking"].targets, "92" in machine.sets["study"].targets) == (every_reach, every_reach)
    assert "92" in machine.sets["walking"].targets
