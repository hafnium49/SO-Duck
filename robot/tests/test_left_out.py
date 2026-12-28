"""A reach that tips this robot is left out for good, on the person's word (stage 4, stage_robot.leave_out)."""

import json

import pytest

from soduck import armprep, handover, library, stage, stage_robot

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
    drive.machine.mode = "fallen"
    stage_robot.tipped(rig, drive, "study", "92", "servos not answering: [23]", 9)
    drive.machine.mode = "arm"
    stage_robot.tipped(rig, drive, "study", "92", "study 92: a sole off the floor for: 0.4 s", 9, leaned=1.0)       # a switch, the trunk where its legs have it
    assert not (tmp_path / "tipped.json").exists()
    for what, mode in (("study 92: a sole off the floor for: 0.4 s", "arm"), ("fallen: the IMU reads 50 deg", "arm"), ("servo 45: behind its target", "fallen")):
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


def test_a_fault_that_begins_half_way_is_not_waved_away_reach_by_reach(tmp_path):
    """A horn that slips at the fifth reach: with a y at every run stage 4 passed without one good reach since. A reviewer found it."""
    names = (*NAMES[:4], "07", "92", "01", "00")
    rig, port = duck(tmp_path, 4, targets=names)
    tips_at(rig, ("07", "92", "01", "00"))
    rig.hands.answers["leave this one out for good"] = lambda p: "y"
    for _ in range(6):                                                                       # the fourth run let the next one out once
        assert take(rig, 4, "template", "set_down", "study") == 1, tail(rig)
        again(rig, port)
    assert len([t for t in rig.hands.asked if "leave this one out" in t]) == 1 and json.loads(rig.config.read_text())["left_out"] == {"study": ["07"]}


def test_a_servo_changed_since_gives_every_reach_another_try(tmp_path):
    file = tmp_path / "duck_config.json"
    armprep.merge_config(file, left_out={"study": ["92"]}, x=1)
    for name in ("tipped.json", "last_out.json"):
        (tmp_path / name).write_text("{}")
    stage.nothing_left_out(file, tmp_path)
    assert json.loads(file.read_text()) == {"left_out": {}, "x": 1} and not list(tmp_path.glob("*t*ed.json")) + list(tmp_path.glob("last_out.json"))


def test_the_same_reach_count_after_a_new_mount_is_no_fault_that_has_begun(tmp_path):
    """Left out after four good ones in the first bring-up. After the next, another tipped after four again: the STOP promised a question that never came."""
    names = (*NAMES[:4], "07", "92")
    rig, port = duck(tmp_path, 4, targets=names)
    (rig.record / "last_out.json").write_text(json.dumps({"study": 4}))                    # as the bring-up before this one left it
    kept = stage.Progress(rig.record, stage.program_digest())
    (rig.record / "stage2").mkdir(exist_ok=True)
    (rig.record / "stage2" / handover.FILE).write_text(json.dumps({"after": kept.data["passed"]["1"], "passed": {"at": "the day after", "digest": stage.program_digest()}, "at": "the day after",
                                                                   "config": {k: json.loads(rig.config.read_text()).get(k, 1) for k in handover.FOUND}}))
    assert handover.to_pi(rig.record, tmp_path / "c.json", kept) and not (rig.record / "last_out.json").exists()       # stage 2 comes with every new mount
    kept.set_passed(3, "the day after")
    (rig.record / "stage4").mkdir(exist_ok=True)
    (rig.record / "stage4" / "board.json").write_text("-7.0")                              # and how its IMU's board sat, which was unplugged since
    tips_at(rig, ("07",))
    assert take(rig, 4, "template", "set_down", "study") == 1, tail(rig)
    assert (rig.record / "tipped.json").exists() and not (rig.record / "last_out.json").exists() and stage_robot.kept_board(rig) != -7.0
