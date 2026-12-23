"""Stages 3 to 6 on the simulated bus: a whole pass of each, and a STOP for each kind of failure."""

import json
import math
import sys
from types import SimpleNamespace

import pytest

from soduck import config, library, stage, stage_robot
from soduck.simbus import DUTY_LOAD
from stage_rig import Person, Port, RobotRig, passed, robot_servos, switch, world
from test_stage_arm import stopped
from test_walk import needs_upstream

LOADED = library.load()
PAD = {"hold Y until": ("Y", {}, 1.3), "Hold B until": ("B", {}, 1.3)}
SATURATION = {"max_time_s": 0.2, "max_error_deg": {j: v for j, v in zip(config.ARM, (12, 22, 15.5, 11, 9, 6))}}


def duck(tmp_path, number, targets=("20",), legs_off=None, answers=None, load=None, volts=78):
    """A robot and a person who does what each prompt asks."""
    sets, restance, data = LOADED
    port = Port(robot_servos(sets, volts, legs_off))
    ones, zeros = dict.fromkeys(config.ARM_IDS, 1), dict.fromkeys(config.ARM_IDS, 0.0)
    port.world = world(signs=ones, zeros=zeros, **{"load_scale": DUTY_LOAD * 7.4 / 7.8, **(load or {})})
    person = Person(port)
    rig = RobotRig(tmp_path, port, person, sets, restance, library.feet_tolerance(data))
    body = rig.body

    def feet(value):
        return lambda p: setattr(body, "feet", (value, value))

    def cube(p):
        jaw = p.servos[46]
        step, opened = jaw.step, []

        def blocked(dt):                                  # once the jaw has been open over it, the cube keeps it 3.3 degrees open
            step(dt)
            if jaw.true_position > 2048 + 300:
                opened.append(1)
            if opened:
                jaw.true_position = max(jaw.true_position, 2048 + 38)
                jaw.set("Present_Position", int(jaw.true_position))
        jaw.step = blocked
        rig.free_jaw = lambda: setattr(jaw, "step", step)

    person.answers = {
        "Release the stop": lambda p: switch(p, True), "Press the stop.": lambda p: switch(p, False), "Release it again": lambda p: switch(p, True),
        "Pull both blocks": feet(False), "Set the blocks back": feet(True), "back onto its stand": feet(True),
        "set it down on the floor template": feet(True), "both feet clear of the floor": feet(False), "Set it down where it is": feet(True),
        "voltage at the servo board": "7.9", "20 mm cube into its square": cube, "The jaw opens on Enter": lambda p: rig.free_jaw(),
        "press A on the gamepad and walk it": lambda p: body.presses.extend(
            [("A", {}, 0.1), (None, {}, 0.1), (None, {"left_y": -0.8}, 2.2), (None, {}, 60.0)]),
    }
    person.answers = dict(answers or {}) | person.answers | dict(answers or {})
    rig.on_say = {k: (lambda r, v=v: body.presses.append(v)) for k, v in PAD.items()}
    rig.on_say["Press down lightly on both feet"] = lambda r: setattr(body, "feet", (True, True))
    rig.targets, rig.pickups, rig.stand_s = targets, 1, 1.0
    rig.config.write_text(json.dumps({"arm_signs": ones, "arm_offsets": zeros, "joints_offsets": dict.fromkeys(config.STUDY_LEGS, 0.0),
                                      "saturation": SATURATION, "start_paused": True}))
    passed(rig, number)
    return rig, port


def take(rig, number, *keys):
    """Run a stage, or only the steps named besides those that every start takes."""
    steps = [s for s in stage_robot.STAGES[number] if not keys or s.every or s.key in keys]
    return stage.run(number, steps, rig)


def tail(rig):
    return "\n".join(rig.said[-30:])


# ------------------------------------------------------------------ stage 3
def test_stage_3_passes(tmp_path):
    rig, port = duck(tmp_path, 3, targets=("20", "29", "19"))
    assert take(rig, 3) == 0, tail(rig)
    assert rig.verdict(3)[0].startswith("PASS: stage 3")
    assert not any(s.get("Torque_Enable") for s in port.servos.values())
    assert all(port.servos[i].get("Return_Delay_Time") == 0 for i in config.LEG_IDS.values())
    assert set(json.loads((rig.folder / "delays.json").read_text())) >= set(config.ARM)


def test_new_leg_zeros_are_found_stored_and_checked_again(tmp_path):
    rig, _ = duck(tmp_path, 3, legs_off={"left_ankle": 5.0, "right_hip_roll": -3.0})
    first = rig.config.read_bytes()
    assert take(rig, 3, "zeros") == 0, tail(rig)
    table = json.loads(rig.config.read_text())["joints_offsets"]
    assert math.degrees(table["left_ankle"]) == pytest.approx(5.0, abs=0.1) and math.degrees(table["right_hip_roll"]) == pytest.approx(-3.0, abs=0.1)
    assert table["left_knee"] == pytest.approx(0.0, abs=0.002)
    assert (tmp_path / "duck_config.json.before_arm").read_bytes() == first
    assert sum("into its outline" in t or "in anew" in t for t in rig.hands.asked) >= 2


def servo(rig, i):
    return rig.sim.servos[i]


def when(rig, words, act):
    """Do `act` when the stage first says these words."""
    done = []

    def once(r):
        if not done:
            done.append(1)
            act(r)
    rig.on_say[words] = once


def sag(rig):
    for i in config.ARM_IDS.values():
        servo(rig, i).set("Present_Voltage", 72)



STAGE_3 = [
    ("stop does not cut", ("stop",), lambda r: r.hands.answers.update({"Press the stop.": lambda p: None}), ("stop cuts all",)),
    ("a silent servo", ("stop",), lambda r: r.hands.answers.update({"Release the stop": lambda p: (switch(p, True), setattr(p.servos[13], "mute", True))}), ("all seventeen", "13")),
    ("an old head servo", ("stop",), lambda r: r.sim.servos.update({31: __import__("soduck.simbus").simbus.SimServo(31)}), ("old head",)),
    ("a leg far out of place", ("zeros",), lambda r: setattr(servo(r, 24), "true_position", servo(r, 24).true_position + 230) or servo(r, 24).step(0.02), ("left_ankle",)),
    ("a foot switch open", ("soles",), lambda r: r.on_say.pop("Press down lightly on both feet"), ("foot switch",)),
    ("the trunk not on its stand", ("soles",), lambda r: setattr(r.body, "tilt", 8.0), ("leans",)),
    ("missed answers", ("bus",), lambda r: r.on_say.update({"two minutes": lambda q: setattr(servo(q, 45), "mute", True)}), ("no missed answer", "45")),
    ("a slow loop", ("bus",), lambda r: setattr(r, "infer", lambda: lambda: __import__("time").sleep(0.016)), ("the loop",)),
    ("a block left under a foot", ("study",), lambda r: setattr(r.body, "feet", (True, True)) or r.hands.answers.update({"Pull both blocks": lambda p: None}), ("feet touched nothing",)),
    ("a sagging lead", ("voltage",), lambda r: when(r, "Let the weight hang", sag) or r.hands.answers.update({"Let the weight hang": lambda p: sag(r)}), ("drop along the arm",)),
    ("the squeeze counts", ("voltage",), lambda r: r.hands.answers.update({"Let the weight hang": lambda p: [servo(r, i).set("Present_Voltage", 75) for i in config.ARM_IDS.values()] and None}),
     ("squeezing",)),
    ("a flat battery", ("study",), lambda r: when(r, "study 20", lambda q: [s.set("Present_Voltage", 63) for s in q.sim.servos.values()]), ("battery critical",)),
    ("the IMU freezes", ("study",), lambda r: when(r, "study 20", lambda q: setattr(q.body, "imu", lambda: [0.0, 0.0, 0.0, 0.0, 0.0, 9.8])), ("IMU",)),
    ("the shutdown leaves a servo on", ("off",), lambda r: when(r, "until everything lets go", lambda q: setattr(servo(q, 43), "write_bytes", lambda a, d: 0)), ("torque off all",)),
    ("no gamepad", ("off",), lambda r: setattr(r, "pad_there", False), ("gamepad is connected",)),
    ("Y never held", ("off",), lambda r: r.on_say.pop("hold Y until"), ("did not park",)),
]


@pytest.mark.parametrize("keys, change, words", [pytest.param(*c[1:], id=c[0]) for c in STAGE_3])
def test_stage_3_stops(tmp_path, keys, change, words):
    rig, _ = duck(tmp_path, 3)
    change(rig)
    assert take(rig, 3, *keys) == 1
    stopped(rig, 3, *words)


# ------------------------------------------------------------------ stage 4
def test_stage_4_passes(tmp_path):
    rig, port = duck(tmp_path, 4)
    assert take(rig, 4) == 0, tail(rig)
    assert rig.verdict(4)[0].startswith("PASS: stage 4")
    assert not any(s.get("Torque_Enable") for s in port.servos.values())


@pytest.mark.parametrize("change, words", [
    pytest.param(lambda r: r.hands.answers.update({"Hold a ruler": "n"}), ("100.5 mm", "Print the A3 sheet again"), id="the sheet's scale"),
    pytest.param(lambda r: r.hands.answers.update({"set it down on the floor template": lambda p: None}), ("foot switches are closed",), id="a foot in the air"),
    pytest.param(lambda r: r.hands.answers.update({"Is each sole inside": "n"}), ("inside its outline",), id="a sole outside"),
    pytest.param(lambda r: when(r, "study 20: the legs", lambda q: setattr(q.body, "feet", (True, False))), ("sole off the floor",), id="a foot lifts"),
    pytest.param(lambda r: when(r, "study 20: the legs", lambda q: setattr(q.body, "tilt", 6.0)), ("trunk leaned",), id="it leans"),
    pytest.param(lambda r: when(r, "study 20: the legs", lambda q: setattr(q.body, "tilt", 50.0)), ("fallen", "after any fall"), id="it falls")])
def test_stage_4_stops(tmp_path, change, words):
    rig, _ = duck(tmp_path, 4)
    change(rig)
    assert take(rig, 4) == 1
    stopped(rig, 4, *words)
    assert any("Hold the robot by its body, then press the stop" in t for t in rig.said) or "100.5 mm" in words[0]    # there nothing had torque yet


def test_reaching_starts_with_the_best_supported_posture(tmp_path):
    rig, _ = duck(tmp_path, 4, targets=("19", "20", "29"))
    assert take(rig, 4, "study") == 0, tail(rig)
    order = [t.split()[1].rstrip(":") for t in rig.said if t.startswith("   study") and "arm off" in t]
    arm = rig.controller.arm
    margins = []
    for name in order:
        q = LOADED[0]["study"].library[f"hub_to_{name}"].postures[-1]
        arm.set_stance(q[:10])
        margins.append(float(arm.balance(*arm.fk(q[10:], 0.0))[0]))
    assert len(order) == 3 and margins == sorted(margins, reverse=True)


# ------------------------------------------------------------------ stage 5
def cleared(rig, **change):
    """The walking repository's answer, made up."""
    import hashlib
    rig.policy = rig.config.with_name("policy.onnx")
    rig.policy.write_bytes(b"a policy")
    data = {"policy_sha256": hashlib.sha256(b"a policy").hexdigest(), "contract": "upstream", "tilt_deg_max": 12, "seconds_at_limit_max": 0.6,
            "arm_error_deg_max": dict.fromkeys(config.ARM, 12.0), "delay_ms_max": 90, "stop_s_max": 2.0,
            "commands": [{"say": "forward, slowly", "axis": "x", "sign": 1, "seconds": 2}], "source": "a test"} | change
    rig.gate_file = rig.config.with_name("walk_gate.json")
    rig.gate_file.write_text(json.dumps(data))
    (rig.record / "stage3").mkdir(parents=True, exist_ok=True)
    (rig.record / "stage3" / "delays.json").write_text(json.dumps({"left_knee": {"delay_ms": 60.0}}))


def test_stage_5_passes_with_a_cleared_policy(tmp_path):
    rig, port = duck(tmp_path, 5)
    cleared(rig)
    assert take(rig, 5) == 0, tail(rig)
    assert rig.verdict(5)[0].startswith("PASS: stage 5")


def test_stage_5_waits_for_the_walking_simulation(tmp_path):
    rig, port = duck(tmp_path, 5)
    rig.gate_file = tmp_path / "none.json"
    assert take(rig, 5) == 1
    stopped(rig, 5, "no walking policy is cleared", "Nothing by hand")
    assert not rig.hands.asked and not port.log


@pytest.mark.parametrize("change, words", [
    pytest.param(lambda r: cleared(r, policy_sha256="0" * 64), ("policy on the Pi",), id="another policy"),
    pytest.param(lambda r: cleared(r, tilt_deg_max=float("nan")), ("not complete", "tilt_deg_max"), id="a limit that is no number"),
    pytest.param(lambda r: cleared(r, commands=[]), ("not complete", "commands"), id="no command"),
    pytest.param(lambda r: cleared(r, delay_ms_max=40), ("longest delay",), id="slower servos than simulated"),
    pytest.param(lambda r: (cleared(r), (r.record / "stage3" / "delays.json").unlink()), ("longest delay", "nan"), id="no measured delay"),
    pytest.param(lambda r: (cleared(r), when(r, "forward, slowly for", lambda q: None), r.hands.answers.update(
        {"press A on the gamepad and walk it": lambda p: None})), ("walked",), id="never walked"),
    pytest.param(lambda r: (cleared(r), r.hands.answers.update({"On Enter the policy runs": lambda p: setattr(r.body, "tilt", 15.0)})), ("trunk tilted",), id="it tilts"),
    pytest.param(lambda r: cleared(r, arm_error_deg_max=dict.fromkeys(config.ARM, 0.5)), ("behind by",), id="the arm lags")])
def test_stage_5_stops(tmp_path, change, words):
    rig, _ = duck(tmp_path, 5)
    change(rig)
    assert take(rig, 5) == 1
    stopped(rig, 5, *words)


# ------------------------------------------------------------------ stage 6
def test_stage_6_passes(tmp_path):
    rig, port = duck(tmp_path, 6)
    goals = []
    rig.on_say["still held at the hub"] = lambda r: goals.append(servo(r, 46).get("Goal_Position") - 2048)
    assert take(rig, 6) == 0, tail(rig)
    assert rig.verdict(6)[0].startswith("PASS: stage 6")
    assert any("pickup 1: corrected at the cube: yes" in t for t in rig.said)
    assert goals == [pytest.approx((3.33 - 2.5) * 4096 / 360, abs=1.5)]          # the jaw's goal lies beyond the cube: it squeezes
    assert abs(port.servos[46].get("Goal_Position") - 2048) <= 1                  # and no longer once it has let go


@pytest.mark.parametrize("change, words", [
    pytest.param(lambda r: r.hands.answers.update({"20 mm cube into its square": lambda p: None}), ("jaw stands open on the cube",), id="no cube"),
    pytest.param(lambda r: r.hands.answers.update({"Is the cube in the gripper": "n"}), ("cube in the gripper",), id="it touched something")])
def test_stage_6_stops(tmp_path, change, words):
    rig, _ = duck(tmp_path, 6)
    change(rig)
    assert take(rig, 6) == 1
    stopped(rig, 6, *words)


@pytest.mark.parametrize("number", [2, 3, 4, 5, 6])
def test_each_stage_waits_for_the_one_before(tmp_path, number):
    rig, port = duck(tmp_path, number)
    (rig.record / "stages.json").unlink()
    from soduck.cli import stage_steps
    assert stage.run(number, stage_steps(number), rig) == 1
    stopped(rig, number, f"stage {number - 1} has not passed")
    assert not rig.hands.asked and not port.log


# ------------------------------------------------------------------ the walking script's own loop under a stage
@needs_upstream
def test_a_stage_drives_the_walking_script_itself(tmp_path, monkeypatch):
    """Rig.robot as on the Pi: upstream's script through soduck.walk, its policy running, on the simulated bus."""
    import numpy as np
    from soduck import bus as buslib
    from soduck import gamepad, walk
    from test_walk import OBS_SIZE, checkout, stand_ins
    rig, port = duck(tmp_path, 5)
    body = rig.body

    class Soles:
        def get(self):
            return np.array(body.feet)

    class Quiet:                                          # no gamepad: the stage types
        def __init__(self, *a, **k):
            self.latest = None

        def start(self):
            pass

        def rumble(self):
            pass

    upstream = checkout(tmp_path, "upstream")
    stand_ins(monkeypatch, upstream, Soles)
    (upstream / "scripts" / "imu_calib_data.pkl").write_bytes(b"")
    cleared(rig)
    rig.policy = tmp_path / "policy.onnx"
    rig.policy.write_bytes(b"stands still at the hub")
    from soduck.hwi import HWI
    first, hub = HWI(bus=object()).init_pos, dict(zip(config.STUDY_LEGS, LOADED[0]["walking"].hub[:10]))
    action = np.array([(hub.get(n, first[n]) - first[n]) / 0.25 for n in config.POLICY_JOINTS])
    seen = []
    monkeypatch.setitem(sys.modules, "mini_bdx_runtime.onnx_infer",
                        SimpleNamespace(OnnxInfer=lambda path, **kw: SimpleNamespace(infer=lambda obs: seen.append(len(obs)) or action.copy())))
    rig.gate = json.loads(rig.gate_file.read_text())
    monkeypatch.setattr(buslib, "open_serial", lambda *a, **k: port)
    monkeypatch.setattr(gamepad, "Device", Quiet)
    monkeypatch.setattr(walk, "I2C_DEVICE", str(rig.config))
    monkeypatch.setattr(walk, "time", SimpleNamespace(time=lambda: rig.now, monotonic=lambda: rig.now, perf_counter=lambda: rig.now,
                                                      sleep=lambda s: rig.pass_time(config.LOOP_S)))
    rig.scripts, rig.port = upstream / "scripts", str(rig.config)
    rig.robot = lambda drive: stage.Rig.robot(rig, drive)
    body.feet = (True, True)
    steps = [s for s in stage_robot.STAGES[5] if s.key in ("stop", "stand", "off")]
    assert stage.run(5, steps, rig) == 0, tail(rig)
    walked = [json.loads(line) for line in (rig.folder / "stand.jsonl").read_text().splitlines()]
    assert sum(r["policy"] for r in walked) >= 45 and set(seen) == {OBS_SIZE}
    assert any("walked 0.0 h since the last inspection" in t for t in rig.said)
