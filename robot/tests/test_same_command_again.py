"""The same command again after a stop: with the fault put right it passes, and it looks anew at what the repair touched."""
import json
import signal
import time
from pathlib import Path

import pytest

from soduck import gamepad as gp
from soduck import stage, stage_arm, stage_pi, stage_robot
from test_soles import stage_5
from stage_rig import switch
from test_stage_arm import Swing, at, bench, config, stopped, stops_short
from test_stage_pi import pi
from test_stage_robot import STAGE_3, duck, take, when


@pytest.mark.parametrize("name, keys, change", [(c[0], c[1], c[2]) for c in STAGE_3 if {"study", "delays"} <= set(c[1])], ids=lambda v: v if isinstance(v, str) else "")
def test_after_any_stop_for_the_delays_the_postures_are_recorded_anew(tmp_path, name, keys, change):
    rig, _ = duck(tmp_path, 3)
    change(rig)
    assert take(rig, 3, *keys) == 1
    assert rig.verdict(3)[1]["stopped_at"] == "delays" and not {"study", "walking"} & set(rig.progress.steps(3)) and not rig.progress.parts(3)


def test_recordings_that_are_not_there_are_made(tmp_path):
    """Whatever took them away: without the postures again the same command says the same for ever."""
    rig, _ = duck(tmp_path, 3)
    stage.Progress(rig.record, stage.program_digest()).set_steps(3, ["stop", "legs", "zeros", "soles", "bus", "hold", "study", "voltage", "refusals", "walking", "modes"])
    (rig.record / "stage3").mkdir(parents=True, exist_ok=True)
    (rig.record / "stage3" / "legs.json").write_text("[0, 0, 0, 0, 0, 0, 0, 0, 0, 0]")
    assert take(rig, 3) == 1
    stopped(rig, 3, "each arm joint's delay is measured")
    assert "bus" in rig.progress.steps(3) and not {"study", "walking"} & set(rig.progress.steps(3))


@pytest.mark.parametrize("fault, words", [("swings on", "overshoot"), ("slow", "time to rise"), ("stops short", "rests off its goal by")])
def test_after_a_step_that_a_joint_fails_the_zeros_are_set_anew(tmp_path, monkeypatch, fault, words):
    """With only() the steps passed before are forgotten, so whether the zeros were taken back could not show."""
    rig, port = at(tmp_path, "steps")
    servo, real, seen = port.servos[config.ARM_IDS["shoulder_yaw"]], stage_arm.servotools.step_target, []

    def step_target(*args, **kwargs):
        goal = real(*args, **kwargs)
        if not seen:
            if fault == "stops short":
                stops_short(servo, goal, 2.0)
            else:
                servo.step = (Swing(servo, damping=0.2) if fault == "swings on" else Swing(servo, deg_s=12.0)).step
        seen.append(goal)
        return goal
    monkeypatch.setattr(stage_arm.servotools, "step_target", step_target)
    assert stage.run(2, stage_arm.STEPS, rig) == 1
    stopped(rig, 2, "shoulder_yaw: " + words)
    assert rig.progress.steps(2) == ["set_up", "settings"]


def test_a_joint_unlike_a_sound_servo_is_recorded_anew(tmp_path, monkeypatch):
    rig, _ = duck(tmp_path, 3)
    monkeypatch.syspath_prepend(str(Path(stage_robot.__file__).resolve().parents[1] / "tools"))
    import latency
    slow = "shoulder_pitch"
    monkeypatch.setattr(latency, "analyse", lambda rows: {"joints": {n: {"goal_range_deg": 60.0, "delay_ms": 500.0 if n == slow else 90.0} for n in config.ARM}})
    monkeypatch.setattr(latency, "later", lambda recordings: list(recordings) and {n: {"later_ms": 30.0, "rms_deg": 2.7 if n == slow else 0.3} for n in config.ARM})
    assert take(rig, 3, "study", "delays") == 1
    stopped(rig, 3, "shoulder_pitch, which goes unlike a sound servo")
    assert "study" not in rig.progress.steps(3)


def test_a_stage_that_goes_on_among_the_postures_keeps_what_it_recorded(tmp_path):
    rig, _ = duck(tmp_path, 3, targets=("20", "29"))
    when(rig, "study 29: the arm off", lambda r: (_ for _ in ()).throw(KeyboardInterrupt()))
    assert take(rig, 3, "study") == 1
    kept, first = (rig.record / "stages.json").read_text(), [p.name for p in rig.folder.glob("study_*.gz")]
    rig, _ = duck(tmp_path, 3, targets=("20", "29"))
    (rig.record / "stages.json").write_text(kept)
    assert take(rig, 3, "study") == 0
    assert first == ["study_20.jsonl.gz"] and {p.name for p in rig.folder.glob("study_*.gz")} == {"study_20.jsonl.gz", "study_29.jsonl.gz"}


def test_the_second_stop_at_the_same_reading_says_where_to_turn(tmp_path):
    for n, words in ((1, False), (2, True), (3, True)):
        rig, _ = duck(tmp_path, 4)
        rig.on_say["study 20: the legs"] = lambda r: setattr(r.body, "side", 3.5)
        assert take(rig, 4) == 1
        what = rig.verdict(4)[0]
        assert "both soles flat" in what and ("If you had done this then, keep the record. Start a session" in what) == words, (n, what)
    for change, words in (({"Is each sole inside": "n"}, False), ({"Is each sole inside": "n"}, True), ({}, None), ({"Hold a ruler": "n"}, False)):      # another reading, the same, a pass, and that one again
        rig, _ = duck(tmp_path, 4, answers=change)
        code, what = take(rig, 4), rig.verdict(4)[0]
        assert (code, "If you had done this then" in what) == ((0, False) if words is None else (1, words)), what


def other_pad(d, a="X", b="Y"):
    """Another gamepad: two of its buttons sit the other way round."""
    press, i, j = d.press, gp.DEFAULT_MAP["buttons"][a], gp.DEFAULT_MAP["buttons"][b]

    def pressed(name=None, **axes):
        press(name, **axes)
        d.buttons[i], d.buttons[j] = d.buttons[j], d.buttons[i]
    d.press = pressed


def test_another_gamepad_is_asked_for_its_buttons_too(tmp_path):
    rig = pi(tmp_path)
    rig.duck.jitter = 0.0                                   # its lost link shows after two seconds, and no sooner
    rig.duck.late_s = 30.0
    assert stage.run(1, stage_pi.STEPS, rig) == 1
    stopped(rig, 1, "notices the lost gamepad")
    rig = pi(tmp_path)
    other_pad(rig.duck)
    assert stage.run(1, stage_pi.STEPS, rig) == 0, "\n".join(rig.said[-20:])
    mapping = json.loads(rig.mapping.read_text()) if rig.mapping.exists() else gp.DEFAULT_MAP
    assert mapping["buttons"]["X"] == gp.DEFAULT_MAP["buttons"]["Y"], "stage 1 passed with the first gamepad's numbering"


def test_after_a_repair_inside_the_body_the_foot_switches_are_looked_at_again(tmp_path):
    rig = pi(tmp_path)
    rig.strain = lambda seconds: {"cores": 4, "ran": True, "reads": 900, "missed": 40, "status": (True, "IMU status: fine")}
    assert stage.run(1, stage_pi.STEPS, rig) == 1
    stopped(rig, 1, "the IMU answered all the while")
    rig = pi(tmp_path)                                      # the regulator is new, and the two foot plugs went back the wrong way round
    soles = rig.duck.soles
    rig.devices["feet"] = lambda: tuple(reversed(soles()))
    assert stage.run(1, stage_pi.STEPS, rig) == 1, "stage 1 passed with the foot switches crossed"


LOAD, SUPPLY = {"error": None, "ran": 3000, "free_mb": [150.0], "temperature": [66.0]}, {"cores": 4, "ran": True, "reads": 900, "missed": 0, "status": (True, "")}


@pytest.mark.parametrize("words, change", [
    ("the Pi at its warmest", lambda r: setattr(r, "busy", lambda: lambda: LOAD | {"temperature": [84.0]})),
    ("the Pi did not slow itself down", lambda r: r.answers.update({"vcgencmd": (0, "throttled=0xe0000\n")})),
    ("the IMU answered all the while", lambda r: setattr(r, "strain", lambda s: SUPPLY | {"missed": 3})),
    ("and works as before", lambda r: setattr(r, "strain", lambda s: SUPPLY | {"status": (False, "IMU status: system status 0")})),
    ("the Pi went down when every core was busy", lambda r: ((r.record / "stage1").mkdir(parents=True, exist_ok=True), (r.record / "stage1" / "supply_begun").write_text("")))], ids=lambda v: v if isinstance(v, str) else "")
def test_what_sends_a_hand_to_the_pi_takes_the_imu_and_the_switches_again(tmp_path, words, change):
    rig = pi(tmp_path)
    change(rig)
    assert stage.run(1, stage_pi.STEPS, rig) == 1
    stopped(rig, 1, words)
    assert rig.progress.steps(1) and not {"frame", "watch", "feet", "pad"} & set(rig.progress.steps(1))


def test_a_board_fitted_to_a_sole_that_stood_crooked_does_not_stay(tmp_path):
    """Stage 4: the first reach that leans tells how the IMU's board sits, and that is kept. Read while a sole stood crooked it is wrong,
    and with the soles flat the same command stops at the next far reach for ever: the reaches that told it count as done."""
    order = ("20", "29", "27")
    rig, _ = duck(tmp_path, 4, targets=order)
    when(rig, "study 20: the legs", lambda r: setattr(r.body, "side", 2.9))
    assert take(rig, 4, "template", "down", "study") == 1
    stopped(rig, 4, "study 27: the trunk leaned", "both soles flat")
    kept, board = (rig.record / "stages.json").read_text(), stage_robot.kept_board(rig)
    for _ in range(3):
        rig, _ = duck(tmp_path, 4, targets=order)            # the soles are flat now
        (rig.record / "stages.json").write_text(kept)        # and what has passed has passed
        code = take(rig, 4, "template", "down", "study")
        if code == 0:
            break
    assert code == 0, (board, stage_robot.kept_board(rig), rig.said[-1])


# ------------------------------------------------------------------ lines that no test had reached (every line of stage_robot.py broken once)
def test_a_start_check_that_fails_ends_the_stage_before_anything_takes_hold(tmp_path):
    rig, port = duck(tmp_path, 4)
    real = rig.robot

    def robot(drive):
        port.servos[44].mute = True                     # its plug, after the stop was tried and before the program reads the limits
        real(drive)
    rig.robot = robot
    assert take(rig, 4) == 1
    stopped(rig, 4, "a start check failed: ", "44")
    assert not any("the servos take hold now" in q for q in rig.hands.asked) and any("44" in t and "limits" in t for t in rig.said), rig.said[-8:]


@pytest.mark.parametrize("predicted, noted", [(0.0, False), (50.0, True)])
def test_the_loop_is_noted_beside_stage_2s_prediction(tmp_path, predicted, noted):
    rig, _ = duck(tmp_path, 3)
    rig.infer_ms = lambda infer: 0.0
    (rig.record / "stage2").mkdir(parents=True, exist_ok=True)
    (rig.record / "stage2" / "bus_arm.json").write_text(json.dumps({"seventeen_ms": predicted}))
    take(rig, 3, "bus")
    said = [t for t in rig.said if f"predicted {predicted:.1f} ms" in t]
    assert len(said) == 1 and ("further apart than 2 ms" in said[0]) == noted, rig.said[-12:]


@pytest.mark.parametrize("number, keys", [(3, ("refusals", "walking", "modes")), (4, ()), (5, ()), (6, ())])
def test_a_pi_too_slow_for_the_guard_passes_without_free_jogging(tmp_path, number, keys):
    """Stage 1 switches free control off on it. The stages after it neither jog nor ask for a jog."""
    rig = stage_5(tmp_path)[0] if number == 5 else duck(tmp_path, number)[0]
    real = rig.robot

    def robot(drive):
        real(drive)
        drive.controller.machine.free = None
    rig.robot = robot
    assert take(rig, number, *keys) == 0, "\n".join(rig.said[-12:])
    if number == 3:
        assert any("nothing to test" in t for t in rig.said)


@pytest.mark.parametrize("number, question", [(2, 1), (2, 8), (2, 28), (2, 1491), (2, 1526), (2, 1750), (2, 2039), (4, 20), (4, 125), (4, 140), (4, 150), (4, 156)])
def test_the_stop_pressed_at_an_unlucky_moment_is_told_as_the_stop(tmp_path, number, question):
    """Before any question to the servos. The one that happened to be asked was named, and its plug, where all were silent."""
    rig, port = bench(tmp_path) if number == 2 else duck(tmp_path, number)
    write, asked = port.write, []

    def pressed(data):
        asked.append(1)
        if len(asked) == question:
            switch(port, False)
        return write(data)
    port.write = pressed
    assert (stage.run(2, stage_arm.STEPS, rig) if number == 2 else take(rig, number)) == 1
    assert "If the stop is pressed" in stopped(rig, number, "no servo answers")["do"]


def test_a_leg_servo_that_starts_anew_as_the_feet_hang_is_told_as_one_without_torque(tmp_path):
    """The person was sent to look for something that holds the leg."""
    rig, port = duck(tmp_path, 4)
    when(rig, "both feet hang free: yes", lambda r: port.servos[config.LEG_IDS["right_hip_pitch"]].power_cycle())
    assert take(rig, 4) == 1
    do = stopped(rig, 4, "hanging, the legs hold their stance within")["do"]
    assert "no torque in servo 12 (right_hip_pitch)" in do and "let it cool" in do and "whether something holds" not in do


def test_an_answer_that_comes_late_is_a_missed_one_in_stage_3s_look_at_the_bus(tmp_path):
    """The loop does not wait for it. The look did, and passed a servo that answered late every two seconds."""
    rig, port = duck(tmp_path, 3)
    rig.probe_s, read, late, asked = 0.6, port.read, [], []

    def slow(size):
        if late:
            return late.pop()
        data = read(size)
        if len(data) > 200:                              # the question for all
            asked.append(1)
            if len(asked) % 5 == 0:
                late.append(data[-21:])
                return data[:-21]
        return data
    port.reset_input_buffer = late.clear                 # what came too late goes before the next question
    rig.on_say["two minutes, nothing to do"] = lambda r: setattr(port, "read", slow)
    assert take(rig, 3, "bus") == 1
    assert "too late for the loop" in stopped(rig, 3, "loops with a missed answer, from [46]")["do"]


def test_a_ctrl_c_while_all_are_asked_after_a_stop_leaves_nobody_untold(tmp_path, monkeypatch):
    """It ended the command there, the servos holding, with no word on the robot that will drop."""
    rig, port = duck(tmp_path, 4)
    real = stage.heard_from_none

    def again(*args):
        signal.raise_signal(signal.SIGINT)
        return real(*args)
    monkeypatch.setattr(stage, "heard_from_none", again)
    when(rig, "both feet hang free: yes", lambda r: setattr(port.servos[22], "mute", True))
    before = signal.signal(signal.SIGINT, signal.default_int_handler)            # a suite in the background ignores it
    try:
        assert take(rig, 4) == 1
    finally:
        signal.signal(signal.SIGINT, before)
    stopped(rig, 4, "22")
    assert rig.held is None and any("Hold the robot" in t or "hold the robot" in t for t in rig.said[-3:]), rig.said[-3:]


def test_a_stop_that_comes_in_while_the_servos_are_asked_is_told_as_one_that_does_not_cut(tmp_path):
    """The stop has to cut all at once: five still answered. That none did a moment later is no reason to ask whether it is pressed."""
    rig, port = duck(tmp_path, 3, answers={"Press the stop.": lambda p: ""})
    write, asked = port.write, []

    def pressed(data):
        if rig.hands.asked and "Press the stop." in rig.hands.asked[-1]:
            asked.append(1)
            if len(asked) == 6:
                switch(port, False)
        return write(data)
    port.write = pressed
    assert take(rig, 3, "stop") == 1
    assert "not in the servos' supply" in stopped(rig, 3, "the stop cuts all seventeen", "still answering")["do"]


@pytest.mark.parametrize("ms", [14, 18, 22, 28])
def test_a_bus_that_always_answers_late_does_not_pass_as_one_that_is_quick(tmp_path, ms):
    """From 20 ms on each question was served by the answer to the one before: all there, at once, and a turn old."""
    rig, port = duck(tmp_path, 3)
    write, read, on_its_way, here = port.write, port.read, [], [b""]
    rig.probe_s = 0.6

    def asked(data):
        write(data)
        answer = read(4096)
        if answer:
            on_its_way.append((time.perf_counter() + ms / 1000, answer))
        return len(data)

    def arrive():
        while on_its_way and on_its_way[0][0] <= time.perf_counter():
            here[0] += on_its_way.pop(0)[1]

    def reset():
        arrive()
        here[0] = b""

    def heard(size):
        end = time.perf_counter() + port.timeout
        arrive()
        while len(here[0]) < size and time.perf_counter() < end:
            time.sleep(0.0003)
            arrive()
        out, here[0] = here[0][:size], here[0][size:]
        return out
    rig.on_say["two minutes, nothing to do"] = lambda r: port.__dict__.update(write=asked, read=heard, reset_input_buffer=reset)
    assert take(rig, 3, "bus") == 1
    stopped(rig, 3, "the loop, 99th percentile" if ms == 14 else "loops with a missed answer" if ms < 28 else "no servo missed two answers running")
