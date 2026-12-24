"""Stage 2's command on the simulated bus: a whole pass, and a STOP for each kind of failure."""

import json
import math

import pytest

from soduck import config, stage, stage_arm
from stage_rig import Person, Port, SimRig, arm_servos, passed, world
from test_armprep import TRUE_SIGNS, TRUE_ZERO_DEG, swinger


def bench(tmp_path, answers=None, volts=75, targets=("02", "20"), sweeps=("shoulder_yaw",), stood=None, **load):
    port = Port(arm_servos(volts, stood))
    port.world = world(**load)
    act, swing = swinger(port)
    rig = SimRig(tmp_path, port, Person(port, answers, swing, act))
    rig.targets, rig.sweeps, rig.hold_s = targets, sweeps, 2.0
    (tmp_path / "duck_config.json").write_text(json.dumps({"start_paused": True}))
    passed(rig, 2)
    return rig, port


def test_stage_2_passes(tmp_path):
    rig, port = bench(tmp_path, sweeps=config.ARM)
    assert stage.run(2, stage_arm.STEPS, rig) == 0, "\n".join(rig.said[-30:])
    last, record = rig.verdict(2)
    assert last.startswith("PASS: stage 2") and record["verdict"] == "PASS"
    data = json.loads(rig.config.read_text())
    assert data["arm_signs"] == TRUE_SIGNS and data["start_paused"] is True
    assert set(data["saturation"]["max_error_deg"]) == set(config.ARM)
    assert not any(s.get("Torque_Enable") for s in port.servos.values())
    assert stage.Progress(rig.record, stage.program_digest()).passed(2)


def test_the_friction_is_the_saturation_tools():
    import sys
    from conftest import ROBOT
    sys.path.insert(0, str(ROBOT / "tools"))
    import saturation
    for torque in (0.0, 0.3, 1.1):
        assert stage_arm.friction_nm(torque) == pytest.approx(saturation.friction(torque), rel=1e-6)
        low, high = stage_arm.duty_band(torque, 7.4)
        assert low <= saturation.duty(torque, 0.0, 7.4) <= high


def at(tmp_path, step, **kwargs):
    """Stage 2 begun: everything before `step` has passed, and the arm hangs on its own zeros, upright."""
    rig, port = bench(tmp_path, **kwargs)
    offsets = {j: math.radians(d) for j, d in TRUE_ZERO_DEG.items()}
    rig.config.write_text(json.dumps({"arm_signs": TRUE_SIGNS, "arm_offsets": offsets}))
    keys = [s.key for s in stage_arm.STEPS]
    stage.Progress(rig.record, stage.program_digest()).set_steps(2, keys[:keys.index(step)])
    return rig, port


def only(*keys):
    return [s for s in stage_arm.STEPS if s.key in keys]


def stopped(rig, number, *words):
    last, record = rig.verdict(number)
    assert last.startswith(f"STOP: stage {number}") and record["verdict"] == "STOP" and record["do"], last
    assert all(w in last for w in words), last
    assert not stage.Progress(rig.record, stage.program_digest()).passed(number)
    return record


@pytest.mark.parametrize("volts, words", [(50, "5.0 V"), (66, "6.6 V"), (121, "12.1 V")])
def test_a_wrong_supply(tmp_path, volts, words):
    rig, _ = bench(tmp_path, volts=volts)
    assert stage.run(2, stage_arm.STEPS, rig) == 1
    stopped(rig, 2, "supply", words, "7.5 V supply")


def test_a_servo_that_is_not_there_and_a_leg_that_is(tmp_path):
    rig, port = bench(tmp_path)
    port.servos[44].mute = True
    assert stage.run(2, stage_arm.STEPS, rig) == 1
    stopped(rig, 2, "seven arm servos answer", "6 of 7")
    port.servos[44].mute = False
    from soduck.simbus import SimServo
    port.servos[12] = SimServo(12)
    assert stage.run(2, stage_arm.STEPS, rig) == 1
    stopped(rig, 2, "no leg servo answers")


def test_a_setting_that_is_not_the_tables(tmp_path):
    rig, port = bench(tmp_path)
    port.servos[43].set("Max_Temperature_Limit", 85)
    assert stage.run(2, stage_arm.STEPS, rig) == 1
    stopped(rig, 2, "settings table", "forearm_roll Max_Temperature_Limit 85 (not 70)")


def test_a_horn_a_tooth_off(tmp_path):
    rig, port = bench(tmp_path)
    act, swing = swinger(port, zero=TRUE_ZERO_DEG | {"wrist_flex": 14.0})
    rig.hands.act, rig.hands.swing = act, swing
    assert stage.run(2, stage_arm.STEPS, rig) == 1
    stopped(rig, 2, "wrist_flex", "a tooth off")
    assert any("support it with one hand" in t for t in rig.said)            # the arm was holding itself


def test_something_loose(tmp_path):
    rig, _ = at(tmp_path, "loose", answers={"rock it gently": "n"})
    assert stage.run(2, only("set_up", "loose", "lower"), rig) == 1
    stopped(rig, 2, "tight on its horn", "tighten that horn")


def test_an_arm_stood_a_little_back_starts_all_the_same(tmp_path):
    """Nobody stands an arm upright to the degree. 4 degrees back at two joints leaves 11 mm of support, which a robot on its feet
    would be refused for (12 mm on an earlier version, 16 now). This one is on its stand."""
    rig, _ = at(tmp_path, "loose", stood={"shoulder_pitch": -4.0, "forearm_pitch": -4.0})
    assert stage.run(2, only("set_up", "loose", "lower"), rig) == 0, "\n".join(rig.said[-20:])


def test_a_joint_that_binds_fails_its_step(tmp_path):
    rig, port = at(tmp_path, "steps")

    def bind(p):                                          # once the arm is at its start: the wrist rubs
        p.servos[44].set("Torque_Limit", 1)
        return "y"

    rig.hands.answers["rock it gently"] = bind
    stage.Progress(rig.record, stage.program_digest()).set_steps(2, ["set_up", "settings", "offsets", "limits"])
    assert stage.run(2, only("set_up", "loose", "steps", "lower"), rig) == 1
    stopped(rig, 2, "wrist_flex")


@pytest.mark.parametrize("factor, code", [(1.0, 0), (2.4, 1), (0.2, 1)])
def test_the_motor_against_the_model(tmp_path, factor, code):
    from soduck.simbus import DUTY_LOAD
    rig, _ = at(tmp_path, "loads", load_scale=DUTY_LOAD * 7.4 / 7.5 * factor)
    assert stage.run(2, only("loads", "lower"), rig) == code, "\n".join(rig.said[-20:])
    if code:
        stopped(rig, 2, "shoulder's load")


@pytest.mark.parametrize("fault, words", [("hot", "too hot"), ("silent", "not answer"), ("lets go", "torque off by itself"),
                                          ("low supply", "supply below"), ("held", "")])
def test_a_fault_while_it_moves(tmp_path, fault, words):
    rig, port = at(tmp_path, "postures", targets=("02",))
    servo, count, broken, step = port.servos[42], [0], [], port.step

    def break_it(dt):
        if rig.held is not None and "posture" in rig.said[-1] or count[0]:
            count[0] += 1
        if rig.held is not None and rig.held.machine.mode == "moving" and len(rig.held.machine.sets["study"].library) > 1:
            count[0] += 1
        if count[0] >= 40 and not broken:
            broken.append(1)
            if fault == "hot":
                servo.set("Present_Temperature", 65)
            elif fault == "silent":
                servo.mute = True
            elif fault == "lets go":
                servo.let_go()
            elif fault == "low supply":
                for s in port.servos.values():
                    s.set("Present_Voltage", 62)
            else:                                         # a hand, or the stand, in its way
                at_steps = servo.true_position
                servo.step = lambda dt, s=servo, p=at_steps: s.set("Present_Position", int(p))
        step(dt)

    port.step = break_it
    assert stage.run(2, only("postures", "lower"), rig) == 1, "\n".join(rig.said[-20:])
    stopped(rig, 2, words)
    assert any("support it with one hand" in t for t in rig.said)


def test_a_limp_arm_is_held_until_it_holds_itself_and_only_then_let_go(tmp_path):
    """Begun again after a stop, the arm has no torque: nobody is told to let go before it has."""
    rig, port = at(tmp_path, "postures", targets=("02",))
    on, act = {}, rig.hands.act
    arm = [port.servos[i] for i in config.ARM_IDS.values()]

    def seen(text):
        on.setdefault(text, [bool(s.get("Torque_Enable")) for s in arm])
        act(text)
    rig.hands.act = seen
    assert stage.run(2, only("postures", "lower"), rig) == 0, "\n".join(rig.said[-20:])
    words = list(on)
    hold, let_go = next(t for t in words if "keep holding until" in t), next(t for t in words if "Let go: the arm holds itself" in t)
    assert words.index(hold) < words.index(let_go) and not any(on[hold]) and all(on[let_go])
    assert not any("ands off" in t for t in words[:words.index(let_go)])


def test_it_goes_on_from_where_it_stopped_but_checks_the_supply_again(tmp_path):
    rig, port = at(tmp_path, "timing")
    port.servos[41].mute = True
    assert stage.run(2, stage_arm.STEPS, rig) == 1
    stopped(rig, 2, "6 of 7")                             # the step marked `every` was taken, though it had passed
    port.servos[41].mute = False
    rig.said.clear()
    assert stage.run(2, only("set_up", "settings", "timing", "lower"), rig) == 0, "\n".join(rig.said[-20:])
    assert any("The servos' settings: passed before" in t for t in rig.said)


def test_stage_2_waits_for_stage_1(tmp_path):
    rig, _ = bench(tmp_path)
    (rig.record / "stages.json").unlink()
    assert stage.run(2, stage_arm.STEPS, rig) == 1
    stopped(rig, 2, "stage 1 has not passed")
    assert not rig.hands.asked


def test_a_reach_that_a_sagging_supply_refuses_names_the_supply(tmp_path):
    """Stage 2 has no battery: the Duck is off."""
    rig, port = at(tmp_path, "postures")
    say = rig.say

    def sags(text):
        say(text)
        if "The stored postures" in text:
            for s in port.servos.values():
                s.set("Present_Voltage", 69)
    rig.say = sags
    assert stage.run(2, only("set_up", "postures", "lower"), rig) == 1
    record = stopped(rig, 2, "battery low")
    assert "7.5 V supply" in record["do"], record["do"]


@pytest.mark.parametrize("unseen", ["arm against itself", "body or legs"])
def test_the_guard_has_to_see_the_robot_and_not_only_its_support(tmp_path, monkeypatch, unseen):
    """With what free control keeps on the feet, five of the six jogs ended at the support, so this passed with a guard that sees no body.
    With the guard's own support none of the six ended at the body, so it still passed with one that sees the arm and no body."""
    from soduck import guard
    real, words = guard.Arm.check, f"comes to {unseen!r} first: no"

    def blind(self, *args, **kwargs):
        found = real(self, *args, **kwargs)
        reasons = [r for r in found[1] if r != unseen]
        return (not reasons, reasons, *found[2:])
    monkeypatch.setattr(guard.Arm, "check", blind)
    rig, _ = at(tmp_path, "refusals")
    code = stage.run(2, only("set_up", "refusals"), rig)
    assert code != 0 and any(words in t for t in rig.said), "\n".join(rig.said[-30:])


def test_stage_2_keeps_the_guards_own_support_on_its_stand(tmp_path, monkeypatch):
    kept, real = [], stage_arm.jog_until_refused
    monkeypatch.setattr(stage_arm, "jog_until_refused", lambda drive, *args, **kwargs: (real(drive, *args, **kwargs), kept.append(drive.machine.free.keeps))[0])
    rig, _ = at(tmp_path, "refusals")
    assert stage.run(2, only("set_up", "refusals"), rig) == 0, "\n".join(rig.said[-30:])
    assert kept == [(0.005, 0.005)] * 7


def test_a_jog_that_nothing_refuses_stops_stage_2(tmp_path, monkeypatch):
    from functools import partial
    from soduck import guard
    real = guard.Arm.check
    monkeypatch.setattr(guard.Arm, "check", lambda self, *args, **kwargs: (True, [], *real(self, *args, **kwargs)[2:]))
    monkeypatch.setattr(stage_arm, "jog_until_refused", partial(stage_arm.jog_until_refused, timeout_s=2.0))     # 40 s would leave the way back too long
    rig, _ = at(tmp_path, "refusals")
    assert stage.run(2, only("set_up", "refusals"), rig) != 0
    assert any("jogging forward is refused before any contact: no (never refused)" in t for t in rig.said), "\n".join(rig.said[-30:])
