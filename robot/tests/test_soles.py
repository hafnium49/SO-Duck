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
from test_policy_in_walk import STICK, leg_off, on_a_slope, standing_robot, walking
from test_stage_robot import LOADED, cleared, duck, servo, silent_for_a_cycle, stopped, tail, take, when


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
            rig.look(drive, step)
            rig.tell(step)
            if step.policy:
                goals = c.hubs["walking"] + rig.stride(step.commands) + err() - np.array([c.hwi.joints_offsets[n] - start[n] for n in config.STUDY_LEGS])
                c.hwi.set_legs(goals)
                c.recorder.note(legs=[float(q) for q in goals], policy=True)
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


def as_stage_3_read(rig, deg, **off):
    """Stage 3 found the soles twisted by so much (deg), the left one more, and kept half of it. off: what other leg joints read."""
    (rig.record / "stage3" / "legs.json").write_text(json.dumps([({"left_ankle": deg} | off).get(n, 0.0) for n in config.STUDY_LEGS]))
    armprep.merge_config(rig.config, soles_untwist_deg=deg / 2)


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


@pytest.mark.parametrize("walk, deg", [("forward, slowly", 2.4), ("forward, slowly", 3.5), ("forward again", 4.7)])
def test_a_horn_that_slips_in_the_walks_stops_stage_5(tmp_path, walk, deg):
    rig, _ = duck(tmp_path, 5)
    cleared(rig, commands=TWO)
    off = crooked(rig)
    rig.on_say[f"{walk}: walked"] = lambda r: off.update(left_ankle=deg)
    assert take(rig, 5) == 1, (rig.controller.untwisted, tail(rig))


@pytest.mark.parametrize("ahead, left, level_elsewhere", [(0.0, 4.5, False), (-4.0, 0.0, False), (0.0, 4.5, True)])
def test_stage_5_does_not_walk_on_a_floor_that_slopes(tmp_path, ahead, left, level_elsewhere):
    rig, _ = duck(tmp_path, 5)
    cleared(rig, commands=TWO)
    crooked(rig)
    slope = [ahead, left]

    def tip(r):
        level = r.body.up
        r.body.up = lambda: on_a_slope(level(), *slope)
    rig.on_say["the policy runs in three seconds"] = tip
    if level_elsewhere:
        rig.hands.answers["The floor reads"] = lambda p: slope.__setitem__(slice(None), (0.0, 0.0))
    walked = []
    rig.on_say["forward, slowly: walked"] = lambda r: walked.append(1)
    assert take(rig, 5) == int(not level_elsewhere), tail(rig)
    assert bool(walked) == level_elsewhere
    if not level_elsewhere:
        stopped(rig, 5, "the floor slopes by", "it is not the floor: the IMU's board")


@pytest.mark.parametrize("known", [True, False])
def test_a_slope_that_an_askew_imu_hides_is_seen_by_what_stage_3_read(tmp_path, known):
    """The IMU's board 2.9 deg one way, which stage 3 passes, and a floor of 6.2 deg the other way read as 3.3 together. On 6 deg nearly every walk ends in a fall."""
    rig, _ = duck(tmp_path, 5)
    cleared(rig, commands=TWO[:1])
    crooked(rig)
    if known:
        data = json.loads(rig.config.read_text())
        rig.config.write_text(json.dumps(data | {"stage_3_up": list(on_a_slope((0.0, 0.0, 9.81), -2.9, 0.0))}))

    def tip(r):
        level = r.body.up
        r.body.up = lambda: on_a_slope(on_a_slope(level(), 6.2, 0.0), -2.9, 0.0)
    rig.on_say["the policy runs in three seconds"] = tip
    assert take(rig, 5) == int(known), tail(rig)
    if known:
        stopped(rig, 5, "the floor slopes by")


def test_a_slope_met_between_the_stand_and_the_walk_stops_the_walk(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig, commands=TWO[:1])
    crooked(rig)
    slope, walked = [0.0, 0.0], []

    def tip(r):
        level = r.body.up
        r.body.up = lambda: on_a_slope(level(), *slope)
    rig.on_say["the policy runs in three seconds"] = tip

    act = rig.hands.act

    def carried(prompt):                                 # to another place, so what the soles read is forgotten
        if "The robot is to walk" in prompt:
            slope[1], c = 4.5, rig.held.controller
            c.raw = c.floor = None
        return act(prompt) if act else None
    rig.hands.act = carried
    rig.on_say["forward, slowly: walked"] = lambda r: walked.append(1)
    assert take(rig, 5) == 1 and not walked
    stopped(rig, 5, "forward, slowly: before it: the floor slopes by", "it is not the floor: the IMU's board")         # as steep on the second place too


@pytest.mark.parametrize("hip, slip, code", [(2.0, 2.6, 1), (2.5, -1.3, 0)])
def test_a_hips_zero_neither_hides_an_ankle_that_slips_nor_makes_one_up(tmp_path, hip, slip, code):
    rig, _ = duck(tmp_path, 5)
    cleared(rig, commands=TWO[:1])
    off = crooked(rig, left_hip_roll=hip)
    (rig.record / "stage3" / "legs.json").write_text(json.dumps([hip if n == "left_hip_roll" else 0.0 for n in config.STUDY_LEGS]))
    rig.on_say["forward, slowly: walked"] = lambda r: off.update(left_ankle=slip)
    assert take(rig, 5) == code, tail(rig)


@pytest.mark.parametrize("lean, code", [(3.8, 1), (2.8, 0)])
def test_stage_3_passes_no_imu_that_would_make_a_slope_of_a_level_floor(tmp_path, lean, code):
    rig, _ = duck(tmp_path, 3)
    was = rig.on_say.get("Press down lightly on both feet")
    rig.on_say["Press down lightly on both feet"] = lambda r: (was(r) if was else setattr(r.body, "feet", (True, True)), setattr(r.body, "tilt", lean))
    assert stage.run(3, [s for s in stage_robot.STAGES[3] if s.key in ("stop", "zeros", "soles")], rig) == code, tail(rig)
    if code:
        stopped(rig, 3, "the trunk leans on the stand by")
    else:
        up = json.loads(rig.config.read_text())["stage_3_up"]
        assert math.degrees(math.atan2(math.hypot(*up[:2]), up[2])) == pytest.approx(lean, abs=0.3)


@pytest.mark.parametrize("number, key, words", [(4, "study", "the trunk leaned by"), (6, "pickups", "corrected at the cube")])
def test_no_reach_on_held_legs_whose_soles_stand_apart(tmp_path, number, key, words):
    OFF = {"left_ankle": 3.3}
    for n in ("3", "x"):
        (tmp_path / n).mkdir()
    rig, _ = duck(tmp_path / "3", 3, legs_off=OFF)
    assert take(rig, 3, "zeros") == 0                    # stage 3 passes it
    assert kept(rig) == pytest.approx(1.65, abs=0.12)
    rig, _ = duck(tmp_path / "x", number, legs_off=OFF)
    as_stage_3_read(rig, 3.3)                            # the same Duck, a day later
    crooked(rig, **OFF)
    seen = []
    rig.on_say[words] = lambda r: seen.append(apart(r))
    take(rig, number, key)
    assert not seen or max(seen) <= stage_robot.SOLES_DEG + 0.1, seen


def test_stage_5_taken_up_again_in_its_last_step_does_not_reach_on_twisted_soles(tmp_path):
    OFF = {"left_ankle": 3.5}
    rig, port = duck(tmp_path, 5, legs_off=OFF)
    as_stage_3_read(rig, 3.5)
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
    before = json.loads(rig.config.read_text())["joints_offsets"]
    rig.hands.answers |= {"the gauge read against the post's wide side": lambda p: "88.5", "on the plate, from side to side": lambda p: "0"}       # and no zeros are made of it
    assert take(rig, 3, "zeros") == 0 or "post" in rig.said[-1], rig.said[-1]
    assert json.loads(rig.config.read_text())["joints_offsets"] == before


def test_no_step_names_the_front_bar(tmp_path):
    rig, _ = duck(tmp_path, 4)
    take(rig, 4, "down")
    assert not any("front bar" in t for t in rig.hands.asked)


@pytest.mark.parametrize("off, kept", [({}, 0.0), ({"left_ankle": 0.8}, 0.4), ({"right_ankle": 3.0}, -1.5)])
def test_stage_3_keeps_what_the_soles_are_twisted_by(tmp_path, off, kept):
    rig, _ = duck(tmp_path, 3, legs_off=off)
    armprep.merge_config(rig.config, soles_untwist_deg=1.0)                                 # of an earlier run
    before = json.loads(rig.config.read_text())["joints_offsets"]
    assert take(rig, 3, "zeros") == 0, tail(rig)
    data = json.loads(rig.config.read_text())
    assert data["soles_untwist_deg"] == pytest.approx(kept, abs=0.12) and data["joints_offsets"] == before


@pytest.mark.parametrize("off", [{}, {"left_ankle": 3.0, "right_ankle": 3.0}, {"left_knee": -2.5, "right_knee": -2.5}, {"left_hip_pitch": 3.0, "right_hip_pitch": -3.0},
                                 {"left_hip_roll": 2.0, "right_hip_roll": 2.0}])
def test_stage_3_takes_out_what_both_soles_read_alike(tmp_path, off):
    """No comparison of the two legs shows it, and the policy falls over it. Afterwards the legs of the running program read flat soles, whichever joint it was."""
    rig, _ = duck(tmp_path, 3, legs_off=off)
    rig.body.horns = np.radians([off.get(n, 0.0) for n in config.STUDY_LEGS])              # the trunk lies on the stand as before
    armprep.merge_config(rig.config, soles_alike_deg=1.0, hips_alike_deg=-1.0)                                  # of an earlier run
    before = json.loads(rig.config.read_text())["joints_offsets"]
    assert take(rig, 3, "zeros", "soles") == 0, tail(rig)
    data = json.loads(rig.config.read_text())
    by, side = sum(d * (-1 if n == "right_hip_pitch" else 1) for n, d in off.items() if "roll" not in n) / 2, off.get("left_hip_roll", 0.0)
    assert data["soles_alike_deg"] == pytest.approx(by, abs=0.15) and data["hips_alike_deg"] == pytest.approx(side, abs=0.15) and data["joints_offsets"] == before
    hub = stage_robot.hub_legs()
    # now, still with the twist that two hips off alike made of toes that turn in, and at the next start, without it
    for hwi, near in ((rig.controller.hwi, 0.4), (HWI(duck_config=SimpleNamespace(json_config=data), bus=SimpleNamespace()), 0.2)):
        moved = np.array([hwi.joints_offsets[n] - before.get(n, 0.0) for n in config.STUDY_LEGS])
        soles = armlib.soles_off(armlib.load_arm(), hub + np.radians([off.get(n, 0.0) for n in config.STUDY_LEGS]) - moved, (0.0, 0.0, 1.0))
        assert soles == pytest.approx((0.0, 0.0), abs=near), (hwi, soles)
        assert moved[config.STUDY_LEGS.index("left_hip_roll")] == pytest.approx(math.radians(side), abs=0.003) and moved[1] == moved[6]


def test_both_heels_up_alike_are_read_once_more_and_not_stored(tmp_path):
    """Neither the twist nor a joint against its twin shows it, and what both soles read alike goes into the ankles' zeros."""
    rig, _ = duck(tmp_path, 3)
    turn = lambda deg: [setattr(servo(rig, config.LEG_IDS[n]), "true_position", servo(rig, config.LEG_IDS[n]).true_position + deg * ft.STEPS_PER_TURN / 360) for n in ("left_ankle", "right_ankle")]     # noqa: E731
    down = rig.on_say["Press down lightly on both feet"]
    rig.on_say["Press down lightly on both feet"] = lambda r: (down(r), turn(3.0))
    rig.hands.answers["Press each heel and each toe down onto its block, one after the other, then lay a hand"] = lambda p: turn(-3.0) and None
    assert take(rig, 3, "zeros", "soles") == 0, tail(rig)
    assert any("3.0 degrees otherwise than a moment ago" in t for t in rig.hands.asked)
    assert abs(json.loads(rig.config.read_text())["soles_alike_deg"]) < 0.15


def test_what_the_trunk_and_the_imu_say_of_soles_off_alike_counts_half_each(tmp_path):
    rig, _ = duck(tmp_path, 3, legs_off={"left_ankle": 2.0, "right_ankle": 2.0})
    rig.body.horns, rig.body.tilt = np.radians([2.0 if "ankle" in n else 0.0 for n in config.STUDY_LEGS]), 2.0
    assert take(rig, 3, "zeros", "soles") == 0, tail(rig)
    assert json.loads(rig.config.read_text())["soles_alike_deg"] in (pytest.approx(1.0, abs=0.15), pytest.approx(3.0, abs=0.15))


@pytest.mark.parametrize("far", [(5.0, 0.0), (0.0, -5.0), (math.nan, 0.0), (0.0, math.nan)])
def test_soles_too_far_off_alike_stop_stage_3_and_leave_nothing(tmp_path, monkeypatch, far):
    rig, _ = duck(tmp_path, 3)
    monkeypatch.setattr(stage_robot, "alike_of", lambda off, v: far)
    assert take(rig, 3, "zeros", "soles") == 1
    assert "alike by" in rig.said[-1], tail(rig)
    assert not {"soles_alike_deg", "hips_alike_deg"} & json.loads(rig.config.read_text()).keys()


def test_stage_3_does_not_share_out_a_twist_that_is_a_bad_zero(tmp_path):
    """Each joint within 4 degrees of its twin, and the sole 6 off all the same."""
    rig, _ = duck(tmp_path, 3, legs_off={"left_ankle": 3.0, "left_knee": 3.0})
    rig.hands.answers["otherwise than the stand makes them"] = lambda p: "n"
    assert take(rig, 3, "zeros") == 1
    assert "nose up or down against each other" in rig.said[-1], rig.said[-1]
    assert kept(rig) is None                             # and leaves no value behind


def test_the_program_starts_with_the_kept_correction_and_the_ducks_own_offsets_stay():
    config_file = SimpleNamespace(json_config={"joints_offsets": dict.fromkeys(config.STUDY_LEGS, 0.1), "soles_untwist_deg": 1.5})
    hwi = HWI(duck_config=config_file, bus=SimpleNamespace())
    assert hwi.joints_offsets["left_ankle"] == pytest.approx(0.1 + math.radians(1.5)) and hwi.joints_offsets["right_ankle"] == pytest.approx(0.1 - math.radians(1.5))
    assert hwi.joints_offsets["left_knee"] == 0.1 and hwi.untwisted == 1.5


@pytest.mark.parametrize("value", [2.1, -3, math.nan, "1", None, True])
def test_a_correction_that_is_none_is_refused_at_the_start(value):
    good = {"arm_signs": dict.fromkeys(config.ARM_IDS, 1), "arm_offsets": dict.fromkeys(config.ARM_IDS, 0.0), "joints_offsets": dict.fromkeys(config.STUDY_LEGS, 0.0),
            "saturation": {"max_time_s": 1.0, "max_error_deg": dict.fromkeys(config.ARM, 5.0)}}
    validate_calibration(good | {"soles_untwist_deg": -2.0})
    with pytest.raises(ValueError, match="soles_untwist_deg"):
        validate_calibration(good | {"soles_untwist_deg": value})
    validate_calibration(good | {"soles_alike_deg": -4.0})
    with pytest.raises(ValueError, match="soles_alike_deg"):
        validate_calibration(good | {"hips_alike_deg": 0.5, "soles_alike_deg": value if value != 2.1 else 4.1} | ({"soles_alike_deg": -4.5} if value == -3 else {}))


def test_a_hips_correction_that_is_none_is_refused_at_the_start():
    good = {"arm_signs": dict.fromkeys(config.ARM_IDS, 1), "arm_offsets": dict.fromkeys(config.ARM_IDS, 0.0), "joints_offsets": dict.fromkeys(config.STUDY_LEGS, 0.0),
            "saturation": {"max_time_s": 1.0, "max_error_deg": dict.fromkeys(config.ARM, 5.0)}}
    validate_calibration(good | {"hips_alike_deg": 4.0})
    for value in (4.1, math.nan, "1", None):
        with pytest.raises(ValueError, match="hips_alike_deg"):
            validate_calibration(good | {"hips_alike_deg": value})


def test_a_servo_that_missed_one_answer_does_not_keep_the_robot_stepping(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    when(rig, "Let the stick go", silent_for_a_cycle)
    since = []
    rig.on_say["Take hold of the robot by its body"] = lambda r: since.append(r.now)
    assert take(rig, 5) == 1
    assert since and rig.now - since[0] < 4.5, rig.now - since[0]            # with the second for which the program looks on after a stop. Where a servo is dead it steps on for three seconds more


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
    assert first_steps(rig) == 0 and kept(rig) == pytest.approx(0.0, abs=0.12), tail(rig)


@pytest.mark.parametrize("off, passes", [({"left_hip_yaw": 10.0}, False), ({"left_hip_yaw": 1.5, "left_knee": -1.0, "left_ankle": 1.0}, True)])
def test_a_hip_that_turns_while_the_feet_are_pressed_down_is_no_new_reference(tmp_path, soon, off, passes):
    """The soles' twist is the same with it. Its 10 degrees went into the file that stage 4 goes by, and stage 4 passed."""
    rig, _ = duck(tmp_path, 3)
    rig.on_say["Press down lightly on both feet"] = lambda r: (seat(r, off), setattr(r.body, "feet", (True, True)))
    assert (first_steps(rig) == 0) == passes, tail(rig)
    was = json.loads((rig.folder / "legs.json").read_text())
    assert passes or "(hip yaw)" in rig.said[-1] and max(abs(a) for a in was) < 1.0, rig.said[-1]


def test_a_heel_that_is_pressed_down_at_the_second_asking(tmp_path):
    rig, _ = duck(tmp_path, 3, legs_off={"left_ankle": 3.0})
    rig.hands.answers["press each heel and each toe down"] = lambda p: seat(rig)
    assert take(rig, 3, "zeros") == 0 and kept(rig) == pytest.approx(0.0, abs=0.12), tail(rig)


def test_a_twist_that_is_another_at_the_second_reading_is_none(tmp_path):
    rig, _ = duck(tmp_path, 3, legs_off={"left_ankle": 3.0})
    turns = iter([{"left_ankle": 1.5}, {"left_ankle": 3.2}])
    rig.hands.answers["press each heel and each toe down"] = lambda p: seat(rig, next(turns))
    assert take(rig, 3, "zeros") == 1
    assert "read twice, differs" in rig.said[-1] and kept(rig) is None, rig.said[-1]


def test_a_foot_whose_switch_stays_open_is_read_again(tmp_path, soon):
    rig, port = duck(tmp_path, 3, legs_off={"left_ankle": 3.0})
    rig.on_say["Press down lightly on both feet"] = lambda r: setattr(r.body, "feet", (False, True))
    assert first_steps(rig) == 1
    next_run(rig, port)
    rig.on_say["Press down lightly on both feet"] = lambda r: setattr(r.body, "feet", (True, True))
    assert first_steps(rig) == 0 and kept(rig) == pytest.approx(0.0, abs=0.12), tail(rig)


def test_a_stopped_stage_3_leaves_the_kept_value(tmp_path):
    rig, _ = duck(tmp_path, 3, legs_off={"left_hip_pitch": 5.0, "left_knee": -1.5})
    rig.hands.answers["otherwise than the stand makes them"] = lambda p: "n"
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
    assert take(rig, 5) == 1 and "stage 3 has not passed" in rig.said[-1], rig.said[-1]


def test_a_horn_that_slipped_since_stage_3_is_found_at_the_first_stand(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig)
    crooked(rig, left_ankle=3.5)
    assert take(rig, 5) == 1 and not passes_anew(rig)
    assert "has changed since stage 3" in rig.said[-1], rig.said[-1]


def test_a_horn_that_slips_in_the_reach_is_found_after_it(tmp_path):
    rig, _ = duck(tmp_path, 5)
    cleared(rig, commands=TWO[:1])
    off = crooked(rig)
    rig.on_say["forward, slowly: the soles' twist has changed"] = lambda r: off.update(left_ankle=3.5)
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


# ------------------------------------------------------------------ and a third, on the repair of that
def by_hand(p):
    raise KeyboardInterrupt


def patient(rig):
    rig.hands.answers["press A on the gamepad and let it go"] = lambda p: rig.body.presses.extend(
        [("A", {}, 0.1), (None, {}, 3.0), (None, {"left_y": -0.8}, 2.2), (None, {}, 60.0)])


def stage_5(tmp_path, commands=TWO[:1], **off):
    rig, port = duck(tmp_path, 5)
    cleared(rig, commands=commands)
    return rig, port, crooked(rig, **off)


@pytest.mark.parametrize("off", [{"left_ankle": 5.0}, {"left_hip_roll": 5.0}], ids=["ankle", "hip"])
def test_a_big_slip_takes_the_pass_of_stage_3_back_too(tmp_path, off):
    """Its limit off level stopped the stage first, and the play that came back passed at the second try."""
    rig, _, slip = stage_5(tmp_path)
    rig.on_say["forward, slowly: walked"] = lambda r: slip.update(off)
    assert take(rig, 5) == 1 and not passes_anew(rig), tail(rig)


def test_a_big_slip_is_found_at_the_first_stand(tmp_path):
    rig, _, _ = stage_5(tmp_path, left_ankle=5.0)
    assert take(rig, 5) == 1 and not passes_anew(rig), tail(rig)


@pytest.mark.parametrize("deg", [3.4, 5.0])
def test_a_foot_far_up_on_the_cord_is_looked_at_once_more_too(tmp_path, deg):
    rig, _, off = stage_5(tmp_path, TWO)
    rig.on_say["forward, slowly: walked"] = lambda r: off.update(left_ankle=deg)
    rig.hands.answers["nothing under either foot"] = lambda p: off.update(left_ankle=0.0)
    assert take(rig, 5) == 0 and passes_anew(rig), tail(rig)


def test_soles_too_far_off_before_a_walk_are_looked_at_on_another_spot(tmp_path):
    """The program walks nowhere on them, and says so. The walk is asked for once more."""
    rig, _, off = stage_5(tmp_path)
    patient(rig)
    rig.on_say["standing: the soles read apart by"] = lambda r: off.update(left_ankle=5.0)
    rig.hands.answers["nothing under either foot"] = lambda p: off.update(left_ankle=0.0)
    assert take(rig, 5) == 0, tail(rig)
    assert sum("walk it forward, slowly" in t for t in rig.hands.asked) == 2


def test_soles_that_were_nearly_too_far_apart_at_stage_3_do_not_walk_with_a_little_more(tmp_path):
    OFF = {"left_ankle": 3.2}
    rig, _ = duck(tmp_path, 5, legs_off=OFF)
    as_stage_3_read(rig, 3.2)
    cleared(rig)
    crooked(rig, left_ankle=4.4)
    assert take(rig, 5) == 1 and "the soles read apart by: 4.4" in rig.said[-1], rig.said[-1]


def test_the_first_stand_is_looked_at_once_more_too(tmp_path):
    rig, _, off = stage_5(tmp_path, left_ankle=1.8)
    rig.hands.answers["nothing under either foot"] = lambda p: off.update(left_ankle=0.0)
    assert take(rig, 5, "stand") == 0 and abs(kept(rig)) < 0.1, tail(rig)


def test_feet_that_stand_elsewhere_are_set_down_anew_before_a_hip_is_blamed(tmp_path):
    rig, _, off = stage_5(tmp_path)
    rig.on_say["forward, slowly: walked"] = lambda r: off.update(left_hip_roll=5.0)
    rig.hands.answers["nothing under either foot"] = lambda p: off.update(left_hip_roll=0.0)
    assert take(rig, 5) == 0 and passes_anew(rig), tail(rig)


@pytest.mark.parametrize("steps_help", [True, False])
def test_feet_that_stand_elsewhere_still_take_a_step_or_two(tmp_path, steps_help):
    """A foot 11 mm on at the policy's own stand cost all the walks (review of PR #115); the program's own advice there is to walk on a little."""
    rig, _, off = stage_5(tmp_path)
    rig.on_say["forward, slowly: walked"] = lambda r: off.update(left_hip_roll=5.0)
    walk = rig.hands.answers["press A on the gamepad and let it go"]

    def steps(p):
        if steps_help and any("stand elsewhere" in t for t in rig.hands.asked):
            off.update(left_hip_roll=0.0)
        return walk(p)
    rig.hands.answers["press A on the gamepad and let it go"] = steps
    assert take(rig, 5) == int(not steps_help) and passes_anew(rig) == steps_help, tail(rig)
    assert any("a step or two: stands still after" in t for t in rig.said)              # its stop is timed like a walk's


def test_the_step_or_two_is_judged_like_a_walk(tmp_path):
    rig, _, off = stage_5(tmp_path)
    rig.on_say["forward, slowly: walked"] = lambda r: off.update(left_hip_roll=5.0)
    rig.on_say["forward: walked"] = lambda r: setattr(r.body, "tilt", 24.0)
    assert take(rig, 5) == 1 and "a step or two: the trunk tilted" in rig.said[-1], rig.said[-1]


def test_a_horn_that_slips_in_the_step_or_two_is_seen_before_the_reach(tmp_path):
    rig, _, off = stage_5(tmp_path)
    rig.on_say["forward, slowly: walked"] = lambda r: off.update(left_hip_roll=5.0)
    rig.on_say["forward: walked"] = lambda r: off.update(left_hip_roll=0.0, left_ankle=4.0)
    assert take(rig, 5) == 1 and "before the reach: the soles' twist has changed since stage 3" in rig.said[-1] and not passes_anew(rig), rig.said[-1]


def test_stage_5_keeps_the_correction_it_has_come_to(tmp_path):
    """Stage 3 read 0.8, and on the floor the soles lie 2.0 apart: stage 6 is to start with half of that."""
    rig, _, _ = stage_5(tmp_path, left_ankle=2.0)
    as_stage_3_read(rig, 0.8)
    assert take(rig, 5, "stand") == 0 and kept(rig) == pytest.approx(1.0, abs=0.1), (kept(rig), tail(rig))


def test_a_slip_in_two_halves_is_one(tmp_path):
    rig, _, off = stage_5(tmp_path, left_ankle=1.7)
    rig.on_say["forward, slowly: walked"] = lambda r: off.update(left_ankle=3.4)
    assert take(rig, 5) == 1 and not passes_anew(rig), tail(rig)


@pytest.mark.parametrize("deg", [1.9, 3.5])
@pytest.mark.parametrize("number", [4, 5, 6])
def test_a_horn_that_slipped_since_stage_3_is_found_on_the_blocks(tmp_path, number, deg):
    rig, _ = duck(tmp_path, number, legs_off={"left_ankle": deg})
    cleared(rig)
    assert take(rig, number) == 1 and not passes_anew(rig)
    assert "on the blocks" in rig.said[-1] and any("press each heel and each toe down" in t for t in rig.hands.asked), rig.said[-1]


@pytest.mark.parametrize("number", [4, 5, 6])
def test_a_hip_that_slipped_sideways_since_stage_3_is_found_on_the_blocks(tmp_path, number):
    """It does not show in the soles' twist, and a stage stopped at its last step had only the way to the pad left."""
    rig, _ = duck(tmp_path, number, legs_off={"left_hip_roll": 5.0})
    cleared(rig)
    assert take(rig, number) == 1 and not passes_anew(rig)
    assert "twin" in rig.said[-1] and any("Lift the robot off" in t for t in rig.hands.asked), rig.said[-1]


@pytest.mark.parametrize("presses", [1, 2])
def test_a_foot_not_flat_on_its_block_is_pressed_down_and_no_slip(tmp_path, presses):
    rig, _ = duck(tmp_path, 4, legs_off={"left_ankle": 3.5})
    left = [None] * presses
    rig.hands.answers["press each heel and each toe down"] = lambda p: (left.pop(), left or seat(rig)) and None
    assert take(rig, 4, "stop") == 0, tail(rig)


@pytest.mark.parametrize("first, then", [({}, 3.3), ({"left_ankle": 3.0}, 0.0), ({}, 0.0)], ids=["slipped", "tightened", "as before"])
def test_stage_3_taken_up_again_reads_the_soles_again(tmp_path, first, then):
    rig, port = duck(tmp_path, 3, targets=("20",), legs_off=first)
    old = rig.hands.answers["Pull both blocks"]
    rig.hands.answers["Pull both blocks"] = by_hand
    assert take(rig, 3) == 1 and kept(rig) == pytest.approx(first.get("left_ankle", 0.0) / 2, abs=0.12)
    rig.hands.answers["Pull both blocks"] = old
    next_run(rig, port, {"left_ankle": then})
    rig.hands.answers["Pull both blocks"] = by_hand
    assert take(rig, 3) == 1 and kept(rig) == pytest.approx(then / 2, abs=0.12), tail(rig)
    assert any("their zeros, and all that came after them, are taken again" in t for t in rig.said) == (first != {} or then != 0.0)


def test_two_tolerances_do_not_add_up(tmp_path, soon):
    rig, _ = duck(tmp_path, 3, legs_off={"left_ankle": 0.85})
    rig.on_say["Press down lightly on both feet"] = lambda r: (seat(r, {"left_ankle": 1.7}), setattr(r.body, "feet", (True, True)))
    assert first_steps(rig) == 0 and kept(rig) == pytest.approx(0.85, abs=0.12)


@pytest.mark.parametrize("text", ["", "0.0", "[1, 2]", "[NaN, 0, 0, 0, 0, 0, 0, 0, 0, 0]"])
@pytest.mark.parametrize("number", [4, 5, 6])
def test_a_reading_of_stage_3_that_is_lost_is_read_again(tmp_path, number, text):
    rig, _ = duck(tmp_path, number)
    cleared(rig)
    (rig.record / "stage3" / "legs.json").write_text(text)
    assert take(rig, number) == 1 and "Run stage 3 again" in rig.said[-1] and not passes_anew(rig), rig.said[-1]


def test_an_a_pressed_at_the_last_look_does_no_harm(tmp_path):
    rig, _, _ = stage_5(tmp_path)
    rig.hands.answers["The last look at the soles"] = lambda p: rig.body.presses.__setitem__(slice(None), [("A", {}, 0.1), (None, {}, 60.0)])
    assert take(rig, 5) == 0, tail(rig)


# ------------------------------------------------------------------ and a fourth
@pytest.mark.parametrize("number", [4, 5, 6])
@pytest.mark.parametrize("joint, deg", [("left_hip_yaw", -3.8), ("left_hip_roll", -2.7)])
def test_a_slip_from_one_side_of_the_limit_to_the_other_is_one(tmp_path, number, joint, deg):
    rig, _ = duck(tmp_path, number, legs_off={joint: -deg})
    as_stage_3_read(rig, 0.0, **{joint: deg})
    cleared(rig)
    assert take(rig, number) == 1 and not passes_anew(rig)
    assert "against its twin has changed" in rig.said[-1], rig.said[-1]


@pytest.mark.parametrize("number", [4, 5, 6])
def test_a_trunk_set_down_a_little_otherwise_is_no_slip(tmp_path, number):
    rig, _ = duck(tmp_path, number, legs_off={"left_hip_roll": 4.6})
    as_stage_3_read(rig, 0.0, left_hip_roll=3.3)
    cleared(rig)
    assert take(rig, number, "stop") == 0, tail(rig)
    assert not any("otherwise" in t for t in rig.hands.asked)


@pytest.mark.parametrize("deg, code", [(3.4, 0), (3.7, 1)])
def test_stage_3_leaves_room_to_the_limit_of_the_walks(tmp_path, deg, code):
    """A twist that only just passed here read too far apart at stage 5, over and over."""
    rig, _ = duck(tmp_path, 3, legs_off={"left_ankle": deg})
    rig.hands.answers["otherwise than the stand makes them"] = lambda p: "n"
    assert take(rig, 3, "zeros") == code, tail(rig)


def test_the_cord_comes_off_before_the_robot_is_lifted_at_stage_3(tmp_path):
    rig, port = duck(tmp_path, 3, targets=("20",))
    rig.hands.answers["Pull both blocks"] = by_hand
    assert take(rig, 3) == 1
    next_run(rig, port, {"left_hip_roll": 5.0})
    rig.hands.answers["press each heel and each toe down"] = lambda p: seat(rig)
    take(rig, 3)
    lifts = [t for t in rig.hands.asked if "lift the robot off" in t.lower()]
    assert lifts and all("cord off" in t and "cord on again" in t for t in lifts), lifts


def test_a_stage_taken_from_the_start_and_broken_off_goes_on_in_the_new_run(tmp_path):
    rig, port = duck(tmp_path, 3, targets=("20",))
    rig.hands.answers["Pull both blocks"] = by_hand
    assert take(rig, 3) == 1 and "zeros" in rig.progress.steps(3)
    next_run(rig, port)
    rig.hands.answers["Release the stop"] = by_hand
    assert stage.run(3, stage_robot.STAGES[3], rig, again=True) == 1
    assert rig.progress.steps(3) == []


def test_no_prompt_says_nan(tmp_path):
    for n in "ab":
        (tmp_path / n).mkdir()
    rig, port = duck(tmp_path / "a", 3, targets=("20",))
    old, rig.hands.answers["Pull both blocks"] = rig.hands.answers["Pull both blocks"], by_hand
    assert take(rig, 3) == 1
    (rig.record / "stage3" / "legs.json").write_text("")
    next_run(rig, port)
    assert take(rig, 3) == 1 and kept(rig) == pytest.approx(0.0, abs=0.12)
    assert np.isfinite(stage_robot.stage_3s_twist(rig))                                     # read again
    asked = rig.hands.asked
    rig, _, _ = stage_5(tmp_path / "b")
    rig.hands.answers["Three seconds after Enter the policy runs, and the robot stands by itself for ten"] = lambda p: setattr(rig.body, "feet", (True, False))
    take(rig, 5, "stand")
    assert not any("nan" in t for t in asked + rig.hands.asked)


def test_a_foot_not_quite_down_under_the_hand_is_read_once_more(tmp_path, soon):
    """One time in ten in practice. All ten zeros were taken again for it."""
    rig, _ = duck(tmp_path, 3, legs_off={"left_ankle": 0.4})
    rig.on_say["Press down lightly on both feet"] = lambda r: (seat(r, {"left_ankle": 2.0}), setattr(r.body, "feet", (True, True)))
    rig.hands.answers["otherwise than a moment ago"] = lambda p: seat(rig, {"left_ankle": 0.4})
    assert first_steps(rig) == 0, rig.said[-1]
    assert sum("otherwise than a moment ago" in t for t in rig.hands.asked) == 1 and abs(stage_robot.stage_3s_twist(rig)) < 0.7


def test_a_twist_past_the_limit_with_both_feet_pressed_down(tmp_path, soon):
    """Just inside it at the two readings before, and within a degree of them: no correction is kept that the walks could not use."""
    rig, _ = duck(tmp_path, 3, legs_off={"left_ankle": 3.3})
    rig.on_say["Press down lightly on both feet"] = lambda r: (seat(r, {"left_ankle": 3.9}), setattr(r.body, "feet", (True, True)))
    assert first_steps(rig) == 1
    assert "both feet pressed down: 3." in rig.said[-1], rig.said[-1]


def test_a_servo_with_worn_gears_shows_as_the_robot_stands():
    """Its joint hunts over the play. One that settles in one go, a joint of the arm and the rows without the policy do not count."""
    t = np.arange(500) * config.LOOP_S
    q = np.zeros((500, 17))
    q[:, 3] = np.radians(1.3 * np.sin(2 * np.pi * 1.7 * t))
    q[:, 1] = np.radians(9 * np.exp(-t / 0.7))
    q[:, 12] = np.radians(8 * np.sin(5 * t))
    rows = [{"present": list(r), "policy": True} for r in q] + [{"present": [1.0] * 17}] * 50 + [{"policy": True}] * 3
    joint, by = stage_robot.hunting(rows)
    assert joint == "left knee" and 2.3 < by < 2.62 and by > stage_robot.WORN_DEG
    assert stage_robot.hunting(rows[:20])[0] == "not read"
