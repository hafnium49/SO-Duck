"""Soles that read twisted or off level, from the stand to the last walk: what the stages, the program and the kept correction make of
them together. A stage breaker found each of these on the first merge of the walking work with the stages' (2026-12-25)."""
import json
import math
from types import SimpleNamespace

import numpy as np
import pytest

from soduck import armprep, config, settle, stage, stage_robot
from soduck import arm as armlib
from soduck import feetech as ft
from soduck import gamepad as gp
from soduck.hwi import HWI, validate_calibration
from stage_rig import robot_servos, switch
from test_policy_in_walk import STICK, leg_off, standing_robot, walking
from test_stage_robot import LOADED, cleared, duck, servo, silent_for_a_cycle, tail, take, when


def crooked(rig, **deg):
    """The legs' zeros are off by so much (deg), and may change later (the dict returned). Under the policy the soles lie flat, so the legs
    read hub + deg there; held legs read their goals, and it is the soles that stand off."""
    robot, off = rig.robot, dict(deg)
    err = lambda: np.radians([off.get(n, 0.0) for n in config.STUDY_LEGS])                          # noqa: E731

    def wrapped(drive):
        robot(drive)
        c, start = drive.controller, json.loads(rig.config.read_text())["joints_offsets"]
        rig.true_legs = lambda: np.array([ft.steps_to_rad(servo(rig, config.LEG_IDS[n]).true_position) for n in config.STUDY_LEGS]) - err()
        rig.body.up = lambda: settle.up_in_trunk(c.arm, rig.true_legs())

        def once():
            rig.press()
            step = c.cycle(now=rig.now)
            if step.policy:
                c.hwi.set_legs(c.hubs["walking"] + err() - np.array([c.hwi.joints_offsets[n] - start[n] for n in config.STUDY_LEGS]))
                c.recorder.note(policy=True)
            rig.pass_time(config.LOOP_S)
            return not step.halt
        drive.once = once
    rig.robot = wrapped
    return off


def apart(rig):
    a, b = armlib.sole_frames(armlib.load_arm(), rig.true_legs())
    return math.degrees(math.acos(min(1.0, float(a[:3, 2] @ b[:3, 2]))))


def kept(rig):
    return json.loads(rig.config.read_text()).get("soles_untwist_deg")


def seat(rig, off=None):
    """The legs' servos stand as the blocks hold them, off by so much."""
    for fresh in robot_servos(LOADED[0], legs_off=off):
        s = servo(rig, fresh.id)
        s.true_position = fresh.true_position
        s.set("Present_Position", int(fresh.true_position))


def next_run(rig, port, off=None):
    """The same command in a new process, the robot back on its blocks."""
    switch(port, False)
    seat(rig, off)
    rig.body.feet, rig.on_floor, rig.held, rig._bus, rig.live = (True, True), None, None, None, False


TWO = [{"say": s, "axis": "x", "sign": 1, "seconds": 2} for s in ("forward, slowly", "forward again")]


@pytest.mark.parametrize("walk, deg", [("forward, slowly", 3.5), ("forward again", 4.7)])
def test_a_horn_that_slips_in_the_walks_stops_stage_5(tmp_path, walk, deg):
    rig, _ = duck(tmp_path, 5)
    cleared(rig, commands=TWO)
    off = crooked(rig)
    rig.on_say[f"{walk}: walked"] = lambda r: off.update(left_ankle=deg)
    assert take(rig, 5) == 1, (rig.controller.untwisted, tail(rig))


@pytest.mark.parametrize("number, key, words", [(4, "study", "the trunk leaned by"), (6, "pickups", "corrected at the cube")])
def test_no_reach_on_held_legs_whose_soles_stand_apart(tmp_path, number, key, words):
    OFF = {"left_ankle": 3.5}
    for n in ("3", "x"):
        (tmp_path / n).mkdir()
    rig, _ = duck(tmp_path / "3", 3, legs_off=OFF)
    assert take(rig, 3, "zeros") == 0                    # stage 3 passes it
    kept = json.loads(rig.config.read_text())["soles_untwist_deg"]
    assert kept == pytest.approx(1.75, abs=0.05)
    rig, _ = duck(tmp_path / "x", number, legs_off=OFF)
    armprep.merge_config(rig.config, soles_untwist_deg=kept)                                # the same Duck, a day later
    crooked(rig, **OFF)
    seen = []
    rig.on_say[words] = lambda r: seen.append(apart(r))
    take(rig, number, key)
    assert not seen or max(seen) <= stage_robot.SOLES_DEG + 0.1, seen


def test_stage_5_taken_up_again_in_its_last_step_does_not_reach_on_twisted_soles(tmp_path):
    OFF = {"left_ankle": 3.5}
    rig, port = duck(tmp_path, 5, legs_off=OFF)
    cleared(rig)
    crooked(rig, **OFF)

    def by_hand(r):
        raise KeyboardInterrupt
    rig.on_say["Arm mode: legs held"] = by_hand
    assert take(rig, 5) == 1
    del rig.on_say["Arm mode: legs held"]
    next_run(rig, port, OFF)
    seen = []
    rig.on_say["the trunk leaned by"] = lambda r: seen.append(apart(r))
    take(rig, 5)
    assert not seen or max(seen) <= stage_robot.SOLES_DEG + 0.1, seen


def test_the_press_that_brings_the_link_back_does_not_start_the_way_to_arm():
    m, st = walking()
    st.standing_still, st.reading, st.feet_in_tolerance = True, True, True
    m.cycle([gp.Intent("mode", "arm")], st)              # Y within the second that the reading takes
    st.link_lost = True
    for _ in range(100):
        m.cycle([], st)
    st.link_lost = st.reading = False
    for _ in range(3):
        m.cycle([], st)
    assert m.mode == "walk"


def test_soles_read_too_far_off_are_told_also_to_a_stick_pushed_early(tmp_path):
    c, port, _ = standing_robot(tmp_path)
    leg_off(port, "left_ankle", 5.0)
    leg_off(port, "right_ankle", 5.0)
    said = []
    for k in range(500):
        c.inject.append(STICK)
        said += c.cycle(now=k * config.LOOP_S).messages
    assert c.raw is not None and any("deg off level" in t for t in said), said


def test_the_walks_say_why_the_program_does_not_walk(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    down = rig.hands.answers["Set it down on the floor"]
    rig.hands.answers["Set it down on the floor"] = lambda p: (down(p), setattr(rig.body, "tilt", 6.0))[0]
    assert take(rig, 5, "walks") == 1                    # the stand was passed before
    assert "hold the stick over" not in rig.said[-1], rig.said[-1]


def test_a_sound_leg_on_a_post_that_leans_under_a_level_plate(tmp_path):
    """The post 1.5 deg to one side, the plate packed level as the stage asks, the trunk set down 1 mm off: spikes/stand's legs_for."""
    off = dict(zip(config.STUDY_LEGS, [0.13, -1.49, 1.41, -2.11, 0.7, 0.11, -1.5, 1.38, 2.04, -0.67]))
    rig, _ = duck(tmp_path, 3, legs_off=off)
    assert take(rig, 3, "zeros") == 0 or "post" in rig.said[-1], rig.said[-1]


def test_no_step_names_the_front_bar(tmp_path):
    rig, _ = duck(tmp_path, 4)
    take(rig, 4, "down")
    assert not any("front bar" in t for t in rig.hands.asked)


@pytest.mark.parametrize("off, kept", [({}, 0.0), ({"left_ankle": 0.8}, 0.0), ({"right_ankle": 3.0}, -1.5)])
def test_stage_3_keeps_what_the_soles_are_twisted_by(tmp_path, off, kept):
    rig, _ = duck(tmp_path, 3, legs_off=off)
    armprep.merge_config(rig.config, soles_untwist_deg=1.0)                                 # of an earlier run
    before = json.loads(rig.config.read_text())["joints_offsets"]
    assert take(rig, 3, "zeros") == 0, tail(rig)
    data = json.loads(rig.config.read_text())
    assert data["soles_untwist_deg"] == pytest.approx(kept, abs=0.06) and data["joints_offsets"] == before


def test_stage_3_does_not_share_out_a_twist_that_is_a_bad_zero(tmp_path):
    """Each joint within 4 degrees of its twin, and the sole 6 off all the same."""
    rig, _ = duck(tmp_path, 3, legs_off={"left_ankle": 3.0, "left_knee": 3.0})
    assert take(rig, 3, "zeros") == 1
    assert "nose up or down against each other" in rig.said[-1], rig.said[-1]
    assert kept(rig) is None                             # and leaves no value behind


def test_the_program_starts_with_the_kept_correction_and_the_ducks_own_offsets_stay():
    config_file = SimpleNamespace(json_config={"joints_offsets": dict.fromkeys(config.STUDY_LEGS, 0.1), "soles_untwist_deg": 1.5})
    hwi = HWI(duck_config=config_file, bus=object())
    assert hwi.joints_offsets["left_ankle"] == pytest.approx(0.1 + math.radians(1.5)) and hwi.joints_offsets["right_ankle"] == pytest.approx(0.1 - math.radians(1.5))
    assert hwi.joints_offsets["left_knee"] == 0.1 and hwi.untwisted == 1.5


@pytest.mark.parametrize("value", [2.1, -3, math.nan, "1", None, True])
def test_a_correction_that_is_none_is_refused_at_the_start(value):
    good = {"arm_signs": dict.fromkeys(config.ARM_IDS, 1), "arm_offsets": dict.fromkeys(config.ARM_IDS, 0.0), "joints_offsets": dict.fromkeys(config.STUDY_LEGS, 0.0),
            "saturation": {"max_time_s": 1.0, "max_error_deg": dict.fromkeys(config.ARM, 5.0)}}
    validate_calibration(good | {"soles_untwist_deg": -2.0})
    with pytest.raises(ValueError, match="soles_untwist_deg"):
        validate_calibration(good | {"soles_untwist_deg": value})


def test_a_servo_that_missed_one_answer_does_not_keep_the_robot_stepping(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    when(rig, "Let the stick go", silent_for_a_cycle)
    since = []
    rig.on_say["Take hold of the robot by its body"] = lambda r: since.append(r.now)
    assert take(rig, 5) == 1
    assert since and rig.now - since[0] < 2.0, rig.now - since[0]            # three seconds of steps, and then the stop, for a servo that is dead


# ------------------------------------------------------------------ what a second attack found, on the first shape of the above
THREE = ("stop", "zeros", "soles")


def first_steps(rig):
    return stage.run(3, [x for x in stage_robot.STAGES[3] if x.key in THREE], rig)


@pytest.fixture
def soon(monkeypatch):
    real = stage_robot.seen_within
    monkeypatch.setattr(stage_robot, "seen_within", lambda d, f, t, **k: real(d, f, 2.0, **k))


def test_a_heel_that_stood_up_is_not_stored_as_a_twist(tmp_path, soon):
    """The heel 3 degrees up while the zeros are read, twice, and flat once both feet are pressed down: read anew, and nothing kept."""
    rig, port = duck(tmp_path, 3, legs_off={"left_ankle": 3.0})
    rig.on_say["Press down lightly on both feet"] = lambda r: (seat(r), setattr(r.body, "feet", (True, True)))
    assert first_steps(rig) == 1
    assert "both feet pressed down" in rig.said[-1], rig.said[-1]
    next_run(rig, port)
    assert first_steps(rig) == 0 and kept(rig) == 0.0, tail(rig)


def test_a_heel_that_is_pressed_down_at_the_second_asking(tmp_path):
    rig, _ = duck(tmp_path, 3, legs_off={"left_ankle": 3.0})
    rig.hands.answers["press each heel and each toe down"] = lambda p: seat(rig)
    assert take(rig, 3, "zeros") == 0 and kept(rig) == 0.0, tail(rig)


def test_a_twist_that_is_another_at_the_second_reading_is_none(tmp_path):
    rig, _ = duck(tmp_path, 3, legs_off={"left_ankle": 3.0})
    turns = iter([{"left_ankle": 1.5}, {"left_ankle": 3.5}])
    rig.hands.answers["press each heel and each toe down"] = lambda p: seat(rig, next(turns))
    assert take(rig, 3, "zeros") == 1
    assert "read twice, differs" in rig.said[-1] and kept(rig) is None, rig.said[-1]


def test_a_foot_whose_switch_stays_open_is_read_again(tmp_path, soon):
    rig, port = duck(tmp_path, 3, legs_off={"left_ankle": 3.0})
    rig.on_say["Press down lightly on both feet"] = lambda r: setattr(r.body, "feet", (False, True))
    assert first_steps(rig) == 1
    next_run(rig, port)
    rig.on_say["Press down lightly on both feet"] = lambda r: setattr(r.body, "feet", (True, True))
    assert first_steps(rig) == 0 and kept(rig) == 0.0, tail(rig)


def test_a_stopped_stage_3_leaves_the_kept_value(tmp_path):
    rig, _ = duck(tmp_path, 3, legs_off={"left_hip_pitch": 5.0, "left_knee": -1.5})
    armprep.merge_config(rig.config, soles_untwist_deg=0.25)
    assert take(rig, 3, "zeros") == 1 and kept(rig) == 0.25


def passes_anew(rig):
    """Whether stage 5 would start: stages 3 and 4 still count."""
    return stage.Progress(rig.record, stage.program_digest()).passed(4)


def test_a_hip_that_slipped_sideways_does_not_pass_at_the_second_try(tmp_path):
    """Held legs read their own goals: a new run of the command took the reach on soles 5 degrees apart."""
    rig, port = duck(tmp_path, 5)
    cleared(rig, commands=TWO[:1])
    off = crooked(rig)
    rig.on_say["forward, slowly: walked"] = lambda r: off.update(left_hip_roll=5.0)
    assert take(rig, 5) == 1 and "hip" in rig.said[-1], rig.said[-1]
    next_run(rig, port, off)
    assert take(rig, 5) == 1, tail(rig)


def test_a_slip_takes_the_pass_of_stage_3_back(tmp_path):
    rig, port = duck(tmp_path, 5)
    cleared(rig, commands=TWO[:1])
    off = crooked(rig)
    rig.on_say["forward, slowly: walked"] = lambda r: off.update(left_ankle=3.5)
    assert take(rig, 5) == 1 and not passes_anew(rig)
    del rig.on_say["forward, slowly: walked"]
    off.update(left_ankle=0.0)                           # the play has come back
    next_run(rig, port)
    assert take(rig, 5) == 1 and "stage 4 has not passed" in rig.said[-1], rig.said[-1]


def test_a_horn_that_slipped_since_stage_3_is_found_at_the_first_stand(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    crooked(rig, left_ankle=3.5)
    assert take(rig, 5) == 1 and not passes_anew(rig)
    assert "than the one that was kept" in rig.said[-1], rig.said[-1]


def test_a_horn_that_slips_in_the_reach_is_found_after_it(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig, commands=TWO[:1])
    off = crooked(rig)
    rig.on_say["the soles' twist has changed"] = lambda r: off.update(left_ankle=3.5)
    assert take(rig, 5) == 1 and "after the reach" in rig.said[-1], rig.said[-1]


def test_a_foot_on_the_cord_is_looked_at_once_more_and_not_kept(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig, commands=TWO)
    off = crooked(rig)
    rig.on_say["forward again: walked"] = lambda r: off.update(left_ankle=1.95)
    rig.hands.answers["nothing under either foot"] = lambda p: off.update(left_ankle=0.0)
    assert take(rig, 5) == 0, tail(rig)
    assert any("half a step on" in t for t in rig.hands.asked) and abs(kept(rig)) < 0.6, kept(rig)


@pytest.mark.parametrize("number", [4, 5, 6])
def test_no_stage_reaches_without_a_word_on_the_twist(tmp_path, number):
    rig, _ = duck(tmp_path, number)
    cleared(rig)
    data = json.loads(rig.config.read_text())
    del data["soles_untwist_deg"]
    rig.config.write_text(json.dumps(data))
    assert take(rig, number) == 1 and "Run stage 3 again" in rig.said[-1] and not passes_anew(rig), rig.said[-1]
