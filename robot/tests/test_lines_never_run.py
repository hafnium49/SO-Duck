"""Places in the program that no test had ever run, each reached as a person or a fault gets there. A reader found eight faults in them."""

import json
import math

import numpy as np
import pytest

from soduck import arm as armlib
from soduck import config, library, stage, stage_robot, upkeep
from soduck import controller as controller_module
from soduck import gamepad as gp
from soduck.bus import BusError
from soduck.modes import ModeMachine, Status
from soduck.motions import Motion
from test_arm import ZERO, free_machine
from test_control import HUB, PARK, run
from test_program import T1, half_way_setup
from test_settle import SAG, STUDY, Run
from test_stage_arm import bench, stopped
from test_stage_robot import duck, tail, take

SETS, RESTANCE, _ = library.load()
OFF = np.r_[np.zeros(10), 0.1, np.zeros(5)]              # rad: the shoulder pushed aside by a hand
JOG = gp.Intent("jog", {"move": (0.0, 0.0, 0.5), "turn": (0.0, 0.0, 0.0)})


def arm_at_the_hub(**more):
    m = ModeMachine({"hub_to_park": Motion([HUB, PARK]), "hub_to_1": Motion([HUB, T1])} | more, HUB, PARK)
    st = Status(present=HUB.copy(), jaw=0.0)
    run(m, st, [gp.Intent("start")])
    m.arm_mode = "stored"
    return m, st


def heard(m, st, *intents, cycles=1, follows=True):
    """What is said over the cycles, the first with the presses. follows: the joints and the jaw go where they are sent."""
    said = []
    for k in range(cycles):
        out = run(m, st, intents if k == 0 else ()) if follows else m.cycle(list(intents) if k == 0 else [], st)
        said += out.messages
    return said


# ------------------------------------------------------------------ the mode machine
def test_park_asked_on_the_pad_is_answered_and_moves_nothing():
    m, st = arm_at_the_hub()
    heard(m, st, gp.Intent("park"), cycles=400)
    assert m.mode == "park" and not m.parking
    assert any("that does nothing in Park" in t for t in heard(m, st, gp.Intent("park"), cycles=5))
    assert m.mode == "park" and not m.parking and np.allclose(st.present, PARK)


@pytest.mark.parametrize("comes_up", [True, False])
def test_an_arm_that_hangs_low_after_a_walk_gets_its_three_seconds_and_then_a_word(comes_up):
    m, st = arm_at_the_hub()
    m.mode, m.paused, m.held = "walk", True, True
    st.present = HUB - np.r_[np.zeros(10), np.full(6, 0.06)]
    heard(m, st, gp.Intent("park"), cycles=100, follows=False)
    assert m.parking and m.mode == "arm" and np.allclose(m.hold, HUB)
    if comes_up:
        st.present, st.jaw = HUB.copy(), 0.0
        heard(m, st, cycles=400)
        assert m.mode == "park"
    else:
        said = heard(m, st, cycles=100, follows=False)
        assert sum("held off its path" in t for t in said) == 1 and not m.parking and np.allclose(m.hold, HUB)
        st.present, st.jaw = HUB.copy(), 0.0                    # let go: Y again, and it parks
        heard(m, st, gp.Intent("park"), cycles=400)
        assert m.mode == "park"


@pytest.mark.parametrize("park_asked", [False, True])
def test_a_battery_that_turns_critical_on_the_way_to_the_cube_turns_the_arm_back(park_asked):
    pickup = Motion([HUB, (HUB + T1) / 2, T1, T1], through=True, jaw_path=[0.0, 1.0, 1.0, 0.06], back_jaw=0.06)
    m, st = arm_at_the_hub(hub_to_pickup=pickup)
    m.targets = ["pickup"]
    heard(m, st, gp.Intent("go"), cycles=15)
    if park_asked:
        heard(m, st, gp.Intent("park"), cycles=2)
    st.battery = "critical"
    out = run(m, st)
    assert "battery critical: the arm stops here, and then it parks" in out.messages
    assert out.jaw == pytest.approx(pickup.jaw_at(m.player.t))          # the jaw stays on the path it was checked on
    heard(m, st, cycles=1000)
    assert m.mode == "park" and st.jaw == pytest.approx(0.0)


@pytest.mark.parametrize("why", ["battery", "hot"])
def test_a_reach_paused_by_a_lost_link_waits_for_a_press_although_park_was_asked(why):
    m, st = arm_at_the_hub()
    heard(m, st, gp.Intent("go"), cycles=10)
    heard(m, st, gp.Intent("park"), cycles=3)
    paused_and_critical(m, st, why)


def paused_and_critical(m, st, why="battery"):
    st.link_lost = True
    heard(m, st, cycles=60)
    st.link_lost = False
    heard(m, st, cycles=50)
    assert m.mode == "moving" and m.player.paused
    there = st.present.copy()
    st.battery, st.hot = "critical" if why == "battery" else "ok", why == "hot"
    said = heard(m, st, cycles=300)
    assert np.allclose(st.present, there) and any("press A" in t for t in said), said


def test_a_park_paused_by_a_lost_link_says_that_the_battery_is_critical():
    m, st = arm_at_the_hub()
    heard(m, st, gp.Intent("park"), cycles=10)
    paused_and_critical(m, st)


def test_out_of_walk_with_a_servo_that_let_go_the_legs_hold_where_they_are():
    m, st = arm_at_the_hub()
    m.mode, m.paused, m.held = "walk", True, True
    st.present, st.let_go, st.tripped = HUB + 0.06, (12,), True
    said = heard(m, st, gp.Intent("mode", "arm"))
    assert any("no torque in servo 12" in t for t in said) and m.mode == "arm" and np.allclose(m.hold, HUB + 0.06)
    heard(m, st, gp.Intent("park"), cycles=50)
    assert m.mode == "arm" and not m.parking and np.allclose(m.hold, HUB + 0.06)


def stopped_at_the_other_hub(m, st, to, end):
    """B in the last two degrees of a move: at rest it counts as at the hub."""
    while np.abs(st.present - end).max() > math.radians(2.0):
        run(m, st)
        assert m.mode == "moving"
    heard(m, st, gp.Intent("stop"), cycles=100)
    st.stance = to
    run(m, st)


def test_a_change_of_stance_stopped_at_its_very_end_takes_the_other_stances_set():
    sets, restance, study_hub = half_way_setup()
    m = ModeMachine(sets=sets, restance=restance)
    st = Status(present=study_hub.copy(), jaw=0.0, stance="study", feet_off_ground=True)
    heard(m, st, gp.Intent("start"))
    heard(m, st, gp.Intent("stance", "walking"))
    stopped_at_the_other_hub(m, st, "walking", HUB)
    assert m.stance == "walking" and m.current is sets["walking"] and not m.half_way and m.mode == "arm"
    heard(m, st, gp.Intent("stance", "study"), cycles=400)
    assert m.stance == "study" and np.allclose(st.present, study_hub)


@pytest.mark.parametrize("what", ["stance", "reach"])
def test_x_opens_the_jaw_at_a_hub_that_a_stop_ended_at(what):
    m = ModeMachine(sets=dict(SETS), restance=dict(RESTANCE))
    begins = "study" if what == "stance" else "walking"
    st = Status(present=SETS[begins].hub.copy(), jaw=0.0, stance=begins, feet_off_ground=True, jaw_open=False)
    heard(m, st, gp.Intent("start"))
    m.arm_mode = "stored"
    if what == "stance":
        heard(m, st, gp.Intent("stance", "walking"))
    else:
        heard(m, st, gp.Intent("go"), cycles=round(m.library["hub_to_" + m.targets[0]].duration / config.LOOP_S) + 50)
        heard(m, st, gp.Intent("go"))
    stopped_at_the_other_hub(m, st, "walking", SETS["walking"].hub)
    assert np.abs(st.present - m.hub).max() < math.radians(2.0) and m.stance == "walking"
    heard(m, st, gp.Intent("jaw"), cycles=60)
    assert st.jaw > 0.8


def test_an_arm_that_a_hand_holds_aside_is_named_and_goes_on_once_it_is_let_go():
    m, st = arm_at_the_hub()
    heard(m, st, gp.Intent("go"), cycles=400)
    hold = m.hold.copy()
    st.present = hold + OFF
    assert any(t.startswith("held off its path: clear what holds the arm") for t in heard(m, st, gp.Intent("go"), cycles=3, follows=False))
    assert m.mode == "arm" and np.array_equal(m.hold, hold)
    st.present = hold.copy()
    heard(m, st, gp.Intent("go"), cycles=400)
    assert np.allclose(st.present, HUB)


def test_feet_off_their_place_at_the_hub_are_named_and_park_still_goes():
    m, st = arm_at_the_hub()
    st.present, st.feet_in_tolerance = HUB + np.r_[np.full(10, 0.08), np.zeros(6)], False
    assert any(t.startswith("the feet are off their place: hold Y to park") for t in heard(m, st, gp.Intent("go"), follows=False))
    heard(m, st, gp.Intent("park"), cycles=400)
    assert m.mode == "park"


def pushed_aside_while_it_waits():
    m, st = arm_at_the_hub(hub_to_1=Motion([HUB, T1], jaw=(0.0, 0.5), start_jaw=(0.0, 0.1)))
    st.jaw = 0.8
    m.cycle([gp.Intent("go")], st)
    assert m.pending is not None
    st.jaw, st.present = 0.05, HUB + OFF
    return m, st, m.cycle([], st)


def test_an_arm_pushed_aside_while_it_waits_for_the_jaw_does_not_set_off():
    m, st, out = pushed_aside_while_it_waits()
    assert "the arm is not at the start of the motion" in out.messages and m.mode == "arm" and m.pending is None
    st.present = HUB.copy()
    heard(m, st, gp.Intent("go"), cycles=400)
    assert np.allclose(st.present, T1)


def test_a_waiting_start_that_is_given_up_still_holds_the_pose():
    assert pushed_aside_while_it_waits()[2].pose is not None


@pytest.fixture(scope="module")
def arm():
    return armlib.load_arm()


def test_a_leg_that_is_back_on_its_goal_lets_the_jog_go_on(arm):
    m, st, cycle, *_ = free_machine(arm, None)
    assert any("a leg stands far off its goal" in t for t in cycle([JOG], leg_off=True).messages)
    assert not any(cycle([JOG]).messages for _ in range(20)) and not m.free.moving
    for _ in range(5):
        cycle([JOG], leg_off=False)
    assert m.free.moving and m._last_refusal is None
    for _ in range(60):
        cycle([gp.Intent("jog", ZERO)])
    assert any("a leg stands far off its goal" in t for t in cycle([JOG], leg_off=True).messages)     # the next time it is told again


def test_a_leg_that_slips_during_a_jog_is_told_once(arm):
    m, st, cycle, *_ = free_machine(arm, None)
    for _ in range(30):
        cycle([JOG])
    assert sum(len(cycle([JOG], leg_off=True).messages) for _ in range(40)) == 1


def test_a_jaw_move_that_the_guard_refuses_is_given_up_and_told_once(arm):
    m, st, cycle, *_ = free_machine(arm, None)
    cycle()
    real = m.free.arm.check
    m.free.arm.check = lambda q, jaw, *a, **k: (False, ["body or legs"]) if jaw > 0.3 else real(q, jaw, *a, **k)
    try:
        said = list(cycle([gp.Intent("jaw")]).messages)
        for _ in range(100):
            said += cycle().messages
    finally:
        del m.free.arm.check
    assert sum("body or legs" in t for t in said) == 1 and 0.2 < st.jaw <= 0.3 and m.jaw == pytest.approx(st.jaw)
    for k in range(60):
        cycle([gp.Intent("jaw")] if k == 0 else [])
    assert st.jaw != pytest.approx(0.3, abs=0.1)                  # X again is taken


# ------------------------------------------------------------------ the controller
def test_free_control_asked_on_the_gamepad_waits_for_the_correction_too():
    run_ = Run(True, leg_sag_deg=SAG)
    run_.go("start", seconds=2)
    run_.go("go pickup", seconds=90, until=lambda: run_.c.machine.mode == "arm" and run_.t > 20)
    assert run_.c.correction.active and np.allclose(run_.c.machine.hold, STUDY.library["hub_to_pickup"].postures[-1])
    real, asked = run_.c._gamepad, [gp.Intent("arm_mode", "free")]
    run_.c._gamepad = lambda t: ([asked.pop()] if asked else [], *real(t)[1:])
    run_.go(seconds=0.1)
    assert not asked and run_.c.machine.arm_mode == "stored" and not run_.c.machine.free_ready
    assert "the pickup's correction is in the arm: back to the hub before free control (A)" in run_.said
    run_.go("go pickup", seconds=60, until=lambda: run_.c.machine.mode == "arm" and np.allclose(run_.c.machine.hold, STUDY.hub))
    assert np.allclose(run_.c.machine.hold, STUDY.hub), run_.said[-3:]


@pytest.mark.parametrize("text", [None, "{"])
def test_saturation_figures_that_cannot_be_read_fail_the_start_check(tmp_path, text):
    if text is not None:
        (tmp_path / "s.json").write_text(text)
    ok, said = Run().c.load_saturation(tmp_path / "s.json")[1:]
    assert not ok and "not read" in said and "stage 2's rule applies" in said


def test_without_the_predicted_figures_no_sag_of_the_arm_is_forgiven(tmp_path, monkeypatch):
    c = Run().c
    monkeypatch.setattr(controller_module, "SATURATION", tmp_path / "none.json")
    c.hwi.saturation = {"max_time_s": 0.2, "max_error_deg": dict.fromkeys(config.ARM, 10.0)}
    assert c.load_saturation()[1] and np.all(c.machine.sag[10:] == 0.0) and np.all(c.machine.sag[:10] > 0.0)


@pytest.mark.parametrize("battery", [{"walks_from_v": 7.7, "coldest_c": "x"}, {"walks_from_v": 7.7, "coldest_c": 40}])
def test_a_battery_record_that_lacks_a_figure_leaves_stage_3s_volts(battery):
    run_ = Run()
    run_.c.battery_at_stage_3, run_.c.machine.walks_from_v = battery, 7.7
    for servo in run_.port.servos.values():
        servo.set("Present_Temperature", 5)
    run_.go("start", seconds=0.2)
    assert run_.c.machine.mode == "arm" and (run_.c.machine.walks_from_v, run_.c.machine.colder_by) == (7.7, 0.0) and run_.c.battery_at_stage_3 is None


def test_a_leg_off_its_goal_whose_torque_cannot_be_asked_is_still_told():
    run_ = Run()
    run_.go("start", seconds=2)
    i, bus = config.LEG_IDS["left_knee"], run_.c.hwi.bus
    real, asked = bus.read_register, []

    def lost(servo_id, name, *more):
        if servo_id == i and name == "Torque_Enable":
            asked.append(1)
            raise BusError("no answer")
        return real(servo_id, name, *more)
    bus.read_register = lost
    run_.port.servos[i].external_nm = lambda s: math.radians(15) * 0.661 * s.get("P_Coefficient")
    run_.go(seconds=3, until=lambda: any("left_knee stands" in t for t in run_.said))
    run_.go(seconds=0.1)
    assert asked and sum("left_knee stands" in t and "Take hold of the robot" in t for t in run_.said) == 1, run_.said
    assert run_.c.machine.mode == "arm" and i not in run_.c.let_go, run_.said


# ------------------------------------------------------------------ the guard
def test_a_wrist_that_stands_beyond_the_band_is_kept_there(arm):
    from soduck.guard import Jogger
    q = SETS["walking"].hub[10:].copy()
    q[5] = arm.band[0] - math.radians(2.0)
    jogger = Jogger(arm, q)
    for _ in range(60):
        jogger.step(np.zeros(3), np.array([math.radians(1.0), 0.0, 0.0]))
        assert jogger.q[5] <= arm.band[0] + 1e-9
    jogger = Jogger(arm, q)
    for _ in range(60):
        jogger.step(np.zeros(3), np.array([math.radians(-1.0), 0.0, 0.0]))
        assert jogger.q[5] <= arm.band[0] + 1e-9


# ------------------------------------------------------------------ the stages
def test_another_program_begins_a_half_taken_stage_anew(tmp_path):
    rig, _ = duck(tmp_path, 3)
    done = []

    def second(r, sheet):
        done.append("second")
        raise stage.Stop("it stopped", "mend it")
    steps = [stage.Step("first", "First", lambda r, sheet: done.append("first")), stage.Step("second", "Second", second)]
    assert stage.run(3, steps, rig, digest="one") == 1 and stage.run(3, steps, rig, digest="one") == 1
    assert done == ["first", "second", "second"] and not any("another one" in t for t in rig.said)
    assert stage.run(3, steps, rig, digest="two") == 1 and done[3:] == ["first", "second"]
    assert any("The program is another one than the one that began this stage" in t for t in rig.said)


@pytest.mark.parametrize("asked", [False, True])
def test_a_fall_that_was_not_looked_over_stops_every_stage_after_3(tmp_path, asked):
    rig, _ = duck(tmp_path, 4)
    progress = stage.Progress(rig.record, stage.program_digest())
    if asked:
        progress.ask("fell")
        rig.hands.answers["fell"] = "n"
    else:
        progress.data["look"] = True
    progress.save()
    done = []
    assert stage.run(4, [stage.Step("first", "First", lambda r, sheet: done.append(1))], rig) == 1 and not done
    record = stopped(rig, 4, "the look after it is not recorded" if not asked else "fell")
    assert "bash robot/stage.sh inspected" in record["do"], record["do"]


def test_a_stop_keeps_its_advice_where_the_readings_cannot_be_looked_at(tmp_path, monkeypatch):
    rig, _ = duck(tmp_path, 3)
    monkeypatch.setattr(stage, "by_evidence", lambda *a: {}["Torque_Enable"])

    def stops(r, sheet):
        raise stage.Stop("it stopped", "mend it")
    assert stage.run(3, [stage.Step("first", "First", stops)], rig) == 1
    assert stopped(rig, 3, "it stopped")["do"].startswith("mend it") and any("the readings before it were not looked at (KeyError" in t for t in rig.said)


def test_free_jogging_that_is_off_is_no_failure_of_stage_2(tmp_path):
    rig, _ = bench(tmp_path)
    kept = json.loads(rig.config.read_text())
    rig.config.write_text(json.dumps(kept | {"stage_1": {"free_control": False}}))
    from soduck import stage_arm
    steps = [s for s in stage_arm.STEPS if s.every or s.key in ("offsets", "refusals")]
    assert stage.run(2, steps, rig) == 0, tail(rig)
    assert any("off on this Pi (stage 1): nothing to test" in t for t in rig.said) and not any("is refused before any contact" in t for t in rig.said)


def test_an_arm_that_begins_at_its_hub_leaves_the_legs_alone(tmp_path):
    from soduck import feetech as ft
    rig, port = duck(tmp_path, 3)
    for name, angle in zip([*config.STUDY_LEGS, *config.ARM], SETS["study"].hub):
        servo = port.servos[(config.LEG_IDS | config.ARM_IDS)[name]]
        servo.true_position = ft.rad_to_steps(angle)
        servo.set("Present_Position", int(servo.true_position))
    assert take(rig, 3, "hold") == 0, tail(rig)
    assert any("started in Arm at the hub" in t for t in rig.said) and not any("the legs go to" in t for t in rig.said)


def foot_that_stays(tmp_path):
    rig, _ = duck(tmp_path, 3)
    rig.on_say["the legs go to"] = lambda r: setattr(r.body, "feet", (True, False))
    assert take(rig, 3, "hold") == 1
    assert "no foot switch sticks" in stopped(rig, 3, "the legs did not reach their stance")["do"]
    return [t for t in rig.hands.asked if "A foot touches something" in t]


def test_a_foot_that_goes_on_touching_ends_the_stage(tmp_path):
    assert len(foot_that_stays(tmp_path)) >= 2


def test_no_foot_is_cleared_for_a_try_that_does_not_come(tmp_path):
    assert len(foot_that_stays(tmp_path)) == 2


def at_the_cube(tmp_path, monkeypatch, back):
    rig, _ = duck(tmp_path, 6)
    monkeypatch.setattr(stage_robot, "PICKUP_S", 45.0 if back else 3.0)
    cube = rig.hands.answers["20 mm cube into its square"]
    rig.hands.answers["20 mm cube into its square"] = lambda p: (cube(p), setattr(rig, "pad_gone", True))[0]
    if back:
        rig.on_say["The gamepad's link is lost"] = lambda r: (setattr(r, "pad_gone", False), r.body.presses.append(("A", {}, 0.1)))
    return rig, take(rig, 6, "down", "pickups")


@pytest.mark.parametrize("back", [True, False])
def test_a_gamepad_that_sleeps_while_the_cube_is_set_is_named(tmp_path, monkeypatch, back):
    rig, code = at_the_cube(tmp_path, monkeypatch, back)
    assert code == 1 and any("The gamepad's link is lost" in t for t in rig.said), tail(rig)       # back: the pickup begins, and is cut off here before its end
    assert any("pickup corrected" in t for t in rig.said) if back else "fresh batteries" in stopped(rig, 6, "gamepad")["do"]


def test_a_line_typed_as_the_link_goes_is_typed_again(tmp_path):
    rig, _ = duck(tmp_path, 3)
    rig.on_say["The gamepad's link is lost"] = lambda r: (setattr(r, "pad_gone", False), r.body.presses.append(("A", {}, 0.1)))
    typed = []

    def step(r, sheet):
        drive = stage_robot.hub_at(r, sheet, "study")
        pending, drive_lost = drive.pending, []

        def lines():
            now = pending()
            typed.extend(now)
            if "jaw open" in now and not drive_lost:
                drive_lost.append(1)
                r.pad_gone = True
                r.pad.latest = None
                drive.controller.link.lost = True
                return []
            return now
        drive.pending = lines
        stage_robot.jaw_open(drive, 0.8)
        assert drive.controller.hwi.jaw() > 0.8 and drive.at_hub()
    steps = [s for s in stage_robot.STAGES[3] if s.every and s.key != "off"] + [stage.Step("jaw", "The jaw", step)]
    stage.run(3, steps, rig)
    assert typed.count("jaw open") == 2, tail(rig)
    assert not any(t.startswith("STOP") for t in rig.said), tail(rig)


# ------------------------------------------------------------------ the hours
def counts(tmp_path):
    duck_, pc = tmp_path / "duck.json", tmp_path / "pc.json"
    hours = upkeep.Hours(pc)
    hours.data["walked_s"] = hours.data["cards"][hours.data["card"]] = 7200.0
    assert hours.save()
    duck_.write_text("{ torn", encoding="utf-8")
    return duck_, pc


def test_a_count_that_cannot_be_read_is_put_aside_for_the_pcs_copy(tmp_path):
    duck_, pc = counts(tmp_path)
    assert "could not be read" in upkeep.Hours(duck_).take_kept(pc)
    assert (tmp_path / "duck.json.unreadable").read_text(encoding="utf-8") == "{ torn"
    kept = upkeep.Hours(duck_)
    assert kept.problem is None and kept.data["walked_s"] == pytest.approx(7200.0)


def full(*args):
    raise OSError(28, "No space left on device")


def test_a_full_card_does_not_turn_an_unreadable_count_into_a_new_one(tmp_path, monkeypatch):
    duck_, pc = counts(tmp_path)
    monkeypatch.setattr(upkeep, "stored", full)
    with pytest.raises(OSError):
        upkeep.Hours(duck_).take_kept(pc)
    assert upkeep.Hours(duck_).status()[0]


def test_an_inspection_or_a_new_part_that_cannot_be_written_is_refused(tmp_path, monkeypatch):
    path = tmp_path / "h.json"
    assert upkeep.Hours(path).save()
    monkeypatch.setattr(upkeep, "stored", full)
    for record in (lambda h: h.inspected(), lambda h: h.changed("mount")):
        with pytest.raises(ValueError, match="cannot be written"):
            record(upkeep.Hours(path))
    monkeypatch.undo()
    assert not upkeep.Hours(path).data["inspections"] and "parts" not in upkeep.Hours(path).data
