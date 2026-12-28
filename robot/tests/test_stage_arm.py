"""Stage 2's command on the simulated bus: a whole pass, and a STOP for each kind of failure."""

import gzip
import json
import math

import pytest

from soduck import config, stage, stage_arm
from soduck import feetech as ft
from stage_rig import Person, Port, SimRig, arm_servos, deaf_to, ignores_writes, loses_one, passed, rocks, steps_at, stops_short, switch, world
from test_armprep import TRUE_SIGNS, TRUE_ZERO_DEG, swinger


heard = stage_arm.heard


@pytest.fixture(autouse=True)
def the_stop_is_in_line(monkeypatch):
    """Its servos have power from the start here, for most of these tests are of a later step. The rehearsal and one test below begin with the stop pressed."""
    monkeypatch.setattr(stage_arm, "heard", lambda rig, ids: [])


def bench(tmp_path, answers=None, volts=75, targets=("02", "20"), sweeps=("shoulder_yaw",), stood=None, **load):
    port = Port(arm_servos(volts, stood))
    port.world = world(**load)
    act, swing = swinger(port)
    by_the_stop = {"press the stop and leave it pressed": lambda p: switch(p, False), "Release the stop": lambda p: switch(p, True) if all(s.mute for s in p.servos.values()) else None}
    rig = SimRig(tmp_path, port, Person(port, by_the_stop | (answers or {}), swing, act))
    rig.targets, rig.sweeps, rig.hold_s = targets, sweeps, 2.0
    rig.hands.answers.setdefault("rock it gently", rocks(rig))
    (tmp_path / "duck_config.json").write_text(json.dumps({"start_paused": True}))
    passed(rig, 2)
    return rig, port


@pytest.mark.parametrize("late", [True, False])
def test_an_arm_whose_supply_goes_past_the_stop_is_not_moved(tmp_path, monkeypatch, late):
    """Its plug fits the board without the adapter. The stage went through, and a press of the stop would have done nothing. late: it was only not pressed yet."""
    rig, port = bench(tmp_path)
    monkeypatch.setattr(stage_arm, "heard", heard)
    if not late:
        rig.hands.answers["press the stop and leave it pressed"] = ""
    code = stage.run(2, [s for s in stage_arm.STEPS if s.key == "set_up"], rig)
    asked = " ".join(rig.hands.asked)
    assert "The arm's servos have power already" in asked and ("Release the stop" in asked) == late, rig.said[-4:]
    if not late:
        last, record = rig.verdict(2)
        assert code == 1 and "the stop is pressed, and servo 40, 41, 42, 43, 44, 45, 46 still answers" in record["what"] and "mains plug" in record["do"]


@pytest.mark.parametrize("first, asked", [(1, 1), (3, 3), (9, 3)])
def test_a_y_that_no_joint_felt_is_asked_for_again(tmp_path, first, asked):
    """Late in the evening a y costs nothing, and a loose horn came off in the twenty minutes after it. first: at which question the hand is really there."""
    rig, port = at(tmp_path, "loose")
    times = []

    def hand(p):
        times.append(1)
        return rocks(rig)(p) if len(times) >= first else (rig.held.run(0.3), "y")[1]
    rig.hands.answers["rock it gently"] = hand
    assert stage.run(2, only("set_up", "loose", "steps") if first > 3 else only("set_up", "loose"), rig) == (first > 3), rig.said[-6:]
    assert len(times) == asked and any("felt no hand" in t for t in rig.hands.asked) == (first > 1)
    assert any("STOP: stage 2, a hand was felt as the arm was rocked: no" in t for t in rig.said) == (first > 3), rig.said[-6:]


def test_an_arm_that_holds_itself_is_supported_before_the_stop_is_asked_for(tmp_path, monkeypatch):
    """The command begun again after it was killed: the first thing it asked let a raised arm fall."""
    rig, port = bench(tmp_path)
    monkeypatch.setattr(stage_arm, "heard", heard)
    for s in port.servos.values():
        s.set("Torque_Enable", 1)
    stage.run(2, only("set_up"), rig)
    first = rig.hands.asked[0]
    assert first.index("support it with one hand") < first.index("press the stop and leave it pressed"), first


def test_stage_2_passes(tmp_path):
    rig, port = bench(tmp_path, sweeps=config.ARM)
    (rig.record / "stage2").mkdir(parents=True)
    old = [rig.record / "stage2" / n for n in ("sweep_gone.jsonl.gz", "posture_75.jsonl.gz")]          # an earlier run's, of motions that are no more
    for path in old:
        path.write_bytes(b"not a recording")
    assert stage.run(2, stage_arm.STEPS, rig) == 0, "\n".join(rig.said[-30:])
    assert not any(path.exists() for path in old)
    last, record = rig.verdict(2)
    assert last.startswith("PASS: stage 2") and record["verdict"] == "PASS"
    data = json.loads(rig.config.read_text())
    assert data["arm_signs"] == TRUE_SIGNS and data["start_paused"] is True
    assert set(data["saturation"]["max_error_deg"]) == set(config.ARM)
    assert not any(s.get("Torque_Enable") for s in port.servos.values())
    assert stage.Progress(rig.record, stage.program_digest()).passed(2)


def test_stage_2_once_more_is_not_held_to_the_figures_that_it_measures_anew(tmp_path):
    """A new mount or a new servo may lag more than the one before: the arm was stopped as held back before the step that measures it."""
    rig, port = bench(tmp_path)
    old = {"max_time_s": 0.2, "max_error_deg": dict.fromkeys(config.ARM, 0.3)}
    rig.config.write_text(json.dumps({"start_paused": True, "saturation": old}))
    assert stage.run(2, stage_arm.STEPS, rig) == 0, "\n".join(rig.said[-30:])
    assert min(json.loads(rig.config.read_text())["saturation"]["max_error_deg"].values()) >= 3.0


def test_the_friction_is_the_saturation_tools():
    import sys
    from conftest import ROBOT
    sys.path.insert(0, str(ROBOT / "tools"))
    import saturation
    for torque in (0.0, 0.3, 1.1):
        assert stage_arm.friction_nm(torque) == pytest.approx(saturation.friction(torque), rel=1e-6)
        lifted, held = saturation.duty(torque, 0.0, 7.4), (torque - saturation.friction(torque)) * stage_arm.duty_per_nm(7.4)
        low, high = stage_arm.carried(torque, 7.4)
        assert low <= (lifted + held) / 2 <= high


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
    stopped(rig, 2, "seven arm servos answer", "silent: [44]")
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


def stand_up(port):
    port.servos[config.ARM_IDS["shoulder_pitch"]].true_position = steps_at("shoulder_pitch", 0.0)
    port.servos[config.ARM_IDS["shoulder_pitch"]].set("Present_Position", round(steps_at("shoulder_pitch", 0.0)))


def test_an_arm_stood_where_no_checked_way_begins_is_stood_up_again_and_never_moves_from_there(tmp_path):
    """40 degrees back: on the straight way from there to its start the guard finds the arm over the edge."""
    for right_at in (2, 9):                              # the person has it right the second time, or never
        folder = tmp_path / str(right_at)
        folder.mkdir()
        rig, port = at(folder, "loose", stood={"shoulder_pitch": -40.0})
        asked, act, arm = [], rig.hands.act, [port.servos[i] for i in config.ARM_IDS.values()]

        def stands_it(text):
            act(text)
            if "Stand the arm upright by hand" in text:
                assert not any(s.get("Torque_Enable") for s in arm)
                asked.append(text)
                if len(asked) == right_at:
                    stand_up(port)
        rig.hands.act = stands_it
        code = stage.run(2, only("set_up", "loose", "lower"), rig)
        if right_at == 2:
            assert code == 0 and len(asked) == 2, "\n".join(rig.said[-20:])
        else:
            assert code == 1 and len(asked) == 4 and not any(s.get("Torque_Enable") for s in arm)
            stopped(rig, 2, "no checked way from where the arm stands to its start")


def test_a_servo_whose_plug_comes_off_while_the_arm_is_stood_up_is_named(tmp_path):
    rig, port = at(tmp_path, "loose")
    act = rig.hands.act
    rig.hands.act = lambda text: (act(text), setattr(port.servos[44], "mute", True) if "Stand the arm upright by hand" in text else None)[0]
    assert stage.run(2, only("set_up", "loose", "lower"), rig) == 1
    assert "power off" in stopped(rig, 2, "servos not answering: [44]")["do"] and not port.servos[42].get("Torque_Enable")


def test_an_arm_that_holds_itself_where_no_checked_way_begins_is_let_go_by_the_stop_in_a_hand(tmp_path):
    """After a stage that ended in mid-motion, say."""
    rig, port = at(tmp_path, "loose", stood={"shoulder_pitch": -40.0})
    arm = [port.servos[i] for i in config.ARM_IDS.values()]
    for s in arm:
        s.set("Goal_Position", s.get("Present_Position"))
        s.set("Torque_Enable", 1)

    def the_stop(p):
        for s in arm:
            s.power_cycle()
        stand_up(p)
    rig.hands.answers["Press the stop, then release the stop, its yellow lever in"] = the_stop
    assert stage.run(2, only("set_up", "loose", "lower"), rig) == 0, "\n".join(rig.said[-20:])
    asked = [t for t in rig.hands.asked if "Press the stop, then release the stop" in t or "Stand the arm upright by hand" in t]
    assert len(asked) == 2 and "Press the stop" in asked[0], asked


def test_one_who_leaves_while_the_arm_holds_itself_is_told_that_it_drops(tmp_path):
    """The program had not taken hold, so it said that no servo holds anything: a stage before it had left all seven holding."""
    rig, port = at(tmp_path, "loose", stood={"shoulder_pitch": -40.0})
    for i in config.ARM_IDS.values():
        port.servos[i].set("Goal_Position", port.servos[i].get("Present_Position"))
        port.servos[i].set("Torque_Enable", 1)

    def leaves(p):
        raise KeyboardInterrupt
    rig.hands.answers["Press the stop, then release the stop, its yellow lever in"] = leaves
    assert stage.run(2, only("set_up", "loose", "lower"), rig) == 1
    assert any(stage.AT_STOP[2] in t for t in rig.said), rig.said[-6:]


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


@pytest.mark.parametrize("share, scale, words", [(1.0, 1.05, None), (1.6, 1.05, None), (1.6, 0.9, None), (0.5, 1.0, None), (0.1, 1.05, "the joint's friction, where it shows"), (3.0, 1.05, "the friction in it"), (3.5, 1.05, "the friction in it")])
def test_the_load_is_read_through_the_gears_friction(tmp_path, share, scale, words):
    """Friction holds more of a load the heavier it is, on a real servo: up to half of it, one way after a lift and the other way after a
    descent. A sound arm with stiff new gears passes, and one whose joint rubs does not."""
    rig, _ = at(tmp_path, "loads", scale=scale, gears=lambda torque: share * stage_arm.friction_nm(torque))
    assert stage.run(2, only("loads", "lower"), rig) == (1 if words else 0), "\n".join(rig.said[-20:])
    if words:
        stopped(rig, 2, words)


@pytest.mark.parametrize("reads, words", [({"load_77_above": 0}, "the motor carries of it"),
                                          ({"load_77_above": -245, "load_77_below": -245, "load_85_above": -80, "load_85_below": -80}, "the joint's friction, where it shows"),
                                          ({"load_77_above": -180, "load_77_below": -290}, "pulls the way it should")])
def test_something_under_the_heaviest_posture_is_told(tmp_path, reads, words):
    """It carries the arm on the way down alone, or the arm presses down on it both times, as hard as it should hold itself up."""
    rig, port = at(tmp_path, "loads")
    servo, step = port.servos[config.ARM_IDS["shoulder_pitch"]], port.step

    def under_it(dt):
        step(dt)
        m = rig.held.machine if rig.held is not None else None
        name = m.targets[m.selected] if m is not None and len(m.targets) > 1 else None
        if name in reads and m.mode == "arm" and not rig.held.at_hub():
            up = math.copysign(1, servo.get("Present_Load")) if servo.get("Present_Load") else 1
            servo.set("Present_Load", int(up * reads[name]))
    port.step = under_it
    assert stage.run(2, only("loads", "lower"), rig) == 1
    stopped(rig, 2, words)


@pytest.mark.parametrize("share, scale", [(1.0, 1.1), (1.5, 1.0)])
def test_every_joint_makes_its_small_step_through_real_gears(tmp_path, share, scale):
    rig, _ = at(tmp_path, "steps", scale=scale, gears=lambda torque: share * stage_arm.friction_nm(torque))
    assert stage.run(2, only("steps", "lower"), rig) == 0, "\n".join(rig.said[-20:])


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
    stopped(rig, 2, "silent: [41]")                             # the step marked `every` was taken, though it had passed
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


# ------------------------------------------------------------------ each criterion against the fault it is there for
def test_a_servo_that_does_not_keep_its_own_limits(tmp_path):
    rig, port = at(tmp_path, "limits")
    write = port.servos[44].write_bytes
    port.servos[44].write_bytes = lambda address, data: 0 if address == 9 else write(address, data)       # Min_Position_Limit
    assert stage.run(2, only("set_up", "limits"), rig) == 1
    record = stopped(rig, 2, "own angle limits read back as written")
    assert any("wrist_flex: NOT as written" in t for t in rig.said)
    assert "offsets" not in stage.Progress(rig.record, stage.program_digest()).steps(2), record       # the zeros are set again first


class Swing:
    """One joint that follows its goal as a weight on a spring does (share of critical damping), or no faster than deg_s."""

    def __init__(self, servo, damping=None, deg_s=None):
        self.servo, self.damping, self.deg_s, self.speed = servo, damping, deg_s, 0.0

    def step(self, dt):
        s, goal = self.servo, self.servo.get("Goal_Position")
        for _ in range(20):
            if self.damping is not None:
                w = 40.0                                  # rad/s: up in 30 ms, at rest within half a second
                self.speed += dt / 20 * (w * w * (goal - s.true_position) - 2 * self.damping * w * self.speed)
            else:
                far = self.deg_s * 4096 / 360
                self.speed = max(-far, min(far, 20 * (goal - s.true_position) / dt))
            s.true_position += self.speed * dt / 20
        s.set("Present_Position", int(round(s.true_position)))


@pytest.mark.parametrize("fault, words", [
    ("swings on", "shoulder_yaw: overshoot"), ("slow", "shoulder_yaw: time to rise"), ("stops short", "shoulder_yaw: rests off its goal by")])
def test_one_small_step_shows_a_joint_that(tmp_path, monkeypatch, fault, words):
    rig, port = at(tmp_path, "steps")
    servo, real, seen = port.servos[config.ARM_IDS["shoulder_yaw"]], stage_arm.servotools.step_target, []

    def step_target(*args, **kwargs):                     # the fault begins as the first joint is about to take its step
        goal = real(*args, **kwargs)
        if not seen:
            if fault == "stops short":                    # after 8 of its 10 degrees: something lies in its way
                stops_short(servo, goal, 2.0)
            else:
                servo.step = (Swing(servo, damping=0.2) if fault == "swings on" else Swing(servo, deg_s=12.0)).step
        seen.append(goal)
        return goal
    monkeypatch.setattr(stage_arm.servotools, "step_target", step_target)
    assert stage.run(2, only("set_up", "steps"), rig) == 1
    stopped(rig, 2, words, "zeros are set anew")
    assert "offsets" not in rig.progress.steps(2)           # and so they are
    assert len(seen) == 1


@pytest.mark.parametrize("key, target, words", [("postures", "02", "posture 02: off its target"), ("sweeps", "sweep_shoulder_yaw_low", "shoulder yaw low: off its target")])
def test_a_joint_held_a_little_short_of_its_target(tmp_path, monkeypatch, key, target, words):
    """1.1 degrees: too little for the watch of what holds the arm back, which acts from 1.2, and the arm would call it arrived."""
    rig, port = at(tmp_path, key, targets=("02",))
    held, real = [], stage_arm.arm_drive

    def arm_drive(rig):
        drive = real(rig)
        if not held:
            end = math.degrees(drive.machine.library[f"hub_to_{target}"].postures[-1][10])
            held.append(stops_short(port.servos[config.ARM_IDS["shoulder_yaw"]], steps_at("shoulder_yaw", end), 1.1))
        return drive
    monkeypatch.setattr(stage_arm, "arm_drive", arm_drive)
    assert stage.run(2, only("set_up", key), rig) == 1
    stopped(rig, 2, words)


def test_a_stage_without_stored_postures_does_not_pass(tmp_path):
    rig, _ = at(tmp_path, "postures", targets=())
    assert stage.run(2, only("set_up", "postures"), rig) == 1
    stopped(rig, 2, "every stored posture of this stage was reached", "0")


def warms(rig, port, degrees):
    """The servo that holds the most, by the end of its minute."""
    run = []

    def step(dt, real=port.step):
        real(dt)
        if rig.held is not None and rig.held.machine.mode == "arm" and rig.held.machine.targets[rig.held.machine.selected] == "load_77_below":
            run.append(1)
            if len(run) > 60:
                port.servos[41].set("Present_Temperature", degrees)
    port.step = step


def test_a_servo_that_warms_too_fast_while_it_holds(tmp_path):
    rig, port = at(tmp_path, "holding")
    warms(rig, port, 50)                                  # 20 more than at the start, and 10 below where the watch acts
    assert stage.run(2, only("set_up", "holding"), rig) == 1
    stopped(rig, 2, "its rise: 20 C")


@pytest.mark.parametrize("deaf", [False, True])
def test_a_servo_that_gets_hot_while_it_holds(tmp_path, monkeypatch, deaf):
    """The program's watch acts at the same temperature, so it always stops the stage first. The criterion is there for a stage that does not hear it."""
    rig, port = at(tmp_path, "holding")
    warms(rig, port, 65)
    if deaf:
        deaf_to(monkeypatch, "too hot")
    assert stage.run(2, only("set_up", "holding"), rig) == 1
    stopped(rig, 2, "the warmest servo after a minute's hold: 65 C" if deaf else "servo 41 (shoulder_pitch): too hot")


def test_a_slow_usb_of_the_pc_is_told_and_stops_nothing(tmp_path, monkeypatch):
    """An adapter that keeps each answer back for a while, as one with a latency timer does."""
    from types import SimpleNamespace
    rig, port = at(tmp_path, "timing")
    write, kept = port.write, [0.0]

    def late(data):
        kept[0] += 0.016
        return write(data)
    port.write = late
    monkeypatch.setattr(stage_arm, "time", SimpleNamespace(perf_counter=lambda: port.wire_s + kept[0]))
    assert stage.run(2, only("set_up", "timing"), rig) == 0, "\n".join(rig.said[-10:])
    assert any("the same for seventeen" in t and "this PC's USB" in t for t in rig.said)


def test_an_arm_that_keeps_its_torque_at_the_end(tmp_path):
    rig, port = at(tmp_path, "lower")
    rig.hands.answers["The arm is done"] = lambda p: ignores_writes(p.servos[43])
    assert stage.run(2, only("set_up", "lower"), rig) == 1
    stopped(rig, 2, "the arm's torque is off")
    assert any("support it with one hand" in t for t in rig.said)


@pytest.mark.parametrize("register, value", [("Torque_Enable", 1), ("P_Coefficient", 16)])
def test_a_joint_that_missed_its_torque_gets_it_before_the_hand_lets_go(tmp_path, register, value):
    """The limits are written with one joint limp at a time, and what is written to all is never answered."""
    rig, port = at(tmp_path, "limits")

    rig.hands.answers["Release the stop"] = lambda p: [s.set("Torque_Enable", 1) for s in p.servos.values()][0]
    rig.hands.answers["Each joint goes free"] = lambda p: loses_one(p.servos[41], register, value)
    seen = []
    say = rig.say
    rig.say = lambda text: (say(text), seen.append(port.servos[41].get(register)) if "hands off" in text else None)[0]
    assert stage.run(2, only("set_up", "limits"), rig) == 0, "\n".join(rig.said[-10:])
    assert seen == [value]


def test_a_joint_that_never_takes_its_torque_stops_with_the_hand_still_there(tmp_path):
    rig, port = at(tmp_path, "limits")
    rig.hands.answers["Release the stop"] = lambda p: [s.set("Torque_Enable", 1) for s in p.servos.values()][0]

    def deaf(p):
        write, at_ = p.servos[41].write_bytes, ft.REGISTERS["Torque_Enable"][0]
        p.servos[41].write_bytes = lambda address, data: 0 if address == at_ and data[0] == 1 else write(address, data)
    rig.hands.answers["Each joint goes free"] = deaf
    assert stage.run(2, only("set_up", "limits"), rig) == 1
    stopped(rig, 2, "servo 41 does not take its Torque_Enable")
    assert not any("hands off" in t for t in rig.said) and any("support it with one hand" in t for t in rig.said)


def test_an_arm_left_limp_by_a_stop_is_stood_up_for_its_limits(tmp_path):
    rig, port = at(tmp_path, "limits")
    zero = {i: s.true_position for i, s in port.servos.items()}
    fallen = port.servos[42]

    def place(position):
        fallen.true_position = position
        fallen.set("Present_Position", int(position))
    place(zero[42] + 1300)
    rig.hands.answers["Stand it up in its zero pose"] = lambda p: place(zero[42])
    assert stage.run(2, only("set_up", "limits"), rig) == 0, "\n".join(rig.said[-10:])
    assert sum("Stand it up in its zero pose" in t for t in rig.hands.asked) == 1


def test_a_servo_that_goes_silent_as_the_arm_starts(tmp_path, monkeypatch):
    """The arm holds itself already: the stop says to support it."""
    rig, port = at(tmp_path, "loose")
    made, build = [], stage_arm.controller

    def controller(*args):
        made.append(build(*args))
        if len(made) == 2:
            port.servos[44].mute = True
        return made[-1]
    monkeypatch.setattr(stage_arm, "controller", controller)
    assert stage.run(2, only("set_up", "loose"), rig) == 1
    stopped(rig, 2, "44")
    assert any("support it with one hand" in t for t in rig.said)


def test_a_servo_that_lets_go_in_its_step_test_is_told_as_that(tmp_path):
    """Found by random_stages.py: its time to rise was no number, and the joint was said to bind."""
    rig, port = at(tmp_path, "steps")
    servo, begun, step = port.servos[45], [], port.step

    def break_it(dt):
        if "wrist_flex: rests off its goal" in rig.said[-1]:
            begun.append(1)
        if len(begun) == 40:
            servo.let_go()
        step(dt)
    port.step = break_it
    assert stage.run(2, only("set_up", "steps", "lower"), rig) == 1, "\n".join(rig.said[-20:])
    assert "clear what blocked that servo" in stopped(rig, 2, "wrist_roll", "torque off by itself")["do"]


@pytest.mark.parametrize("what, words, do", [("low", "6.2 V at the servos", "check its plugs"), ("silent", "45", "plugs")])
def test_a_supply_that_sags_or_a_servo_that_goes_silent_between_two_step_tests_is_a_stop(tmp_path, what, words, do):
    """Found by random_stages.py: the step test's own error had ended the command."""
    rig, port = at(tmp_path, "steps")
    step = port.step

    def break_it(dt):
        if "shoulder_pitch: rests off its goal" in rig.said[-1]:
            for i, servo in port.servos.items():
                if what == "low":
                    servo.set("Present_Voltage", 62)
                elif i == 45:
                    servo.mute = True
        step(dt)
    port.step = break_it
    assert stage.run(2, only("set_up", "steps", "lower"), rig) == 1, "\n".join(rig.said[-20:])
    assert not (rig.folder / "error.txt").exists() and do in stopped(rig, 2, words)["do"]


def test_a_horn_whose_range_does_not_fit_gets_a_new_zero_after_the_repair(tmp_path):
    """The limits are worked out from the zeros of the step before. With only its own step taken again, it would say the same for ever."""
    rig, _ = at(tmp_path, "limits")
    data = json.loads(rig.config.read_text())
    data["arm_offsets"]["forearm_roll"] = math.radians(60)
    rig.config.write_text(json.dumps(data))
    assert stage.run(2, stage_arm.STEPS, rig) == 1
    stopped(rig, 2, "forearm_roll calibration exceeds servo travel", "horn again", "sets the zeros anew")
    assert rig.progress.steps(2) == ["set_up", "settings"]


def test_a_recording_with_a_hole_is_made_again(tmp_path):
    rig, _ = at(tmp_path, "figures")
    (rig.record / "stage2").mkdir(parents=True, exist_ok=True)
    row = {"mode": "moving", "arm": [0.0] * 6, "present": [0.0] * 16, "missing": [41]}
    with gzip.open(rig.record / "stage2" / "posture_02.jsonl.gz", "wt") as file:
        file.write(5 * (json.dumps(row) + "\n"))
    assert stage.run(2, stage_arm.STEPS, rig) == 1
    stopped(rig, 2, "did not answer in this recording", "makes the sweeps and the postures again")
    done = rig.progress.steps(2)
    assert "loads" in done and not {"sweeps", "postures", "holding", "figures"} & set(done)
