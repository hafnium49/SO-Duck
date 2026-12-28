"""Stage 1's command with a made-up Pi: a whole pass, and a STOP for each kind of failure."""

import json
import math
from pathlib import Path

import numpy as np
import pytest

from soduck import config, stage, stage_pi
from soduck import gamepad as gp
from soduck.simbus import SimServo
from stage_rig import Person, Port, SimRig
from test_stage_arm import stopped


class Duck:
    """The Pi's devices and the person who uses them: each prompt that needs no Enter sets what the devices read next."""

    def __init__(self):
        self.now = lambda: 0.0
        self.g = self.now_g = np.array([0.0, 0.0, 9.8])
        self.seen_at, self.gyro = 0.0, np.array([1.0, 1.0])               # what of a true turn, forward and to the side, the gyro tells
        self.turn, self.feet, self.dead_imu, self.status = 0.0, (False, False), False, (True, "IMU status: system status 5, system error 0")
        self.axes, self.buttons, self.hat, self.there = [0.0] * 4 + [-1.0, -1.0], [False] * 8, (0, 0), True
        self.jitter, self.circles, self.off_at, self.late_s = 0.02, False, None, 2.0
        self.act = dict(self.ACTS)
        self.n, self.press_at, self.trigger_rest = 0, None, -1.0          # trigger_rest: how far the left trigger comes back

    def tip(self, x, y):
        self.g = np.array([x, y, math.sqrt(9.8 ** 2 - x * x - y * y)])

    def press(self, name=None, **axes):
        self.buttons, self.axes, self.hat = [False] * 8, [0.0] * 4 + [-1.0, -1.0], (0, 0)
        if name:
            self.buttons[gp.DEFAULT_MAP["buttons"][name]] = True
        for k, v in axes.items():
            self.axes[gp.DEFAULT_MAP["axes"][k]] = v

    ACTS = {
        "tip it nose down": lambda d: d.tip(-3.4, 0.2), "tip it onto its left side": lambda d: d.tip(0.1, -3.4),
        "Back to level": lambda d: d.tip(0, 0), "turn it to its left": lambda d: setattr(d, "turn", 1.5),
        "Press the left foot's": lambda d: setattr(d, "feet", (True, False)), "Press the right foot's": lambda d: setattr(d, "feet", (False, True)),
        ">>> Press A.": lambda d: d.press("A"), "Press B": lambda d: d.press("B"), "Press X": lambda d: d.press("X"), "Press Y": lambda d: d.press("Y"),
        "LB": lambda d: d.press("LB"), "RB": lambda d: d.press("RB"),
        "left stick forward, all": lambda d: d.press(left_y=-1.0), "left stick to the left": lambda d: d.press(left_x=-1.0),
        "right stick forward": lambda d: d.press(right_y=-1.0), "right stick to the left": lambda d: d.press(right_x=-1.0),
        "left trigger": lambda d: d.press(left_trigger=1.0), "right trigger": lambda d: d.press(right_trigger=1.0),
        "d-pad up": lambda d: (d.press(), setattr(d, "hat", (0, 1))),
        "about half way forward": lambda d: d.press(left_y=-0.5),
        "round in circles": lambda d: (setattr(d, "circles", True), setattr(d, "off_at", d.now() + 1.0)),
        "Put the batteries back": lambda d: (setattr(d, "circles", False), setattr(d, "off_at", None), d.press("A", left_y=-1.0)),
        "Let go of the stick": lambda d: (d.press(), setattr(d, "press_at", d.now() + 0.5)),
    }

    def heard(self, text):
        for part, act in self.act.items():
            if part in text:
                act(self)

    # the devices
    def imu(self):
        self.n += 1
        if self.dead_imu:
            return np.zeros(6)
        noise = 0.02 * math.sin(self.n * 1.7)
        dt, self.seen_at = self.now() - self.seen_at, self.now()
        axis = np.cross(self.g, self.now_g)                               # it is tipped at 20 deg/s, and the gyro reads that
        left = math.atan2(np.linalg.norm(axis), self.g @ self.now_g)
        rate = np.zeros(3)
        if left > 1e-6 and dt > 0:
            rate = axis / np.linalg.norm(axis) * min(math.radians(20), left / dt)
            step = self.now_g - dt * np.cross(rate, self.now_g)
            self.now_g = 9.8 * step / np.linalg.norm(step)
        return np.r_[rate[:2] * self.gyro + (noise, 0.0), self.turn + noise, self.now_g + noise]

    def soles(self):
        now, self.feet = self.feet, (False, False)
        return now

    def pad(self):
        self.n += 1
        t = self.now()
        if self.press_at is not None and t >= self.press_at:
            self.press_at = None
            self.press("A")
        if self.off_at is not None and t > self.off_at + self.late_s:
            return None
        axes = list(self.axes)
        axes[5] = max(axes[5], self.trigger_rest)
        if self.circles:
            at = min(t, self.off_at)
            axes[0], axes[1] = 0.8 * math.sin(3 * at), 0.8 * math.cos(3 * at)
        elif 0.1 < abs(axes[1]) < 0.9:
            axes[1] += self.jitter * math.sin(self.n)
        state = axes, list(self.buttons), [self.hat]
        if any(self.buttons) or self.hat != (0, 0):              # let go again a moment later
            self.held = getattr(self, "held", 0) + 1
            if self.held > 3:
                self.held = 0
                self.buttons, self.hat = [False] * 8, (0, 0)
        elif max(abs(v) for v in axes[:4]) > 0.95 or max(axes[4:]) > 0.5:
            self.held = getattr(self, "held", 0) + 1
            if self.held > 3:
                self.held = 0
                self.axes = [0.0] * 4 + [-1.0, -1.0]
        return state


def pi(tmp_path, **pc):
    duck, port = Duck(), Port([])
    person = Person(port)
    scripts = tmp_path / "fork" / "scripts"
    scripts.mkdir(parents=True, exist_ok=True)              # a second start finds what the first one left
    for name in ("polynomial_coefficients.pkl", "imu_calib_data.pkl", "policy.onnx"):
        (scripts / name).write_bytes(b"x")
    rig = SimRig(tmp_path, port, person, policy=scripts / "policy.onnx", scripts=scripts, seller=tmp_path / "seller", mapping=tmp_path / "pad.json")
    rig.duck, duck.now = duck, lambda: rig.now
    rig.port = rig.i2c = str(tmp_path)
    rig.say = lambda text: (rig.said.append(text), duck.heard(text))
    ask = person.ask
    person.ask = lambda text: (duck.heard(text), ask(text))[1]
    person.watch = None
    rig.devices = {"imu": duck.imu, "status": lambda: duck.status, "feet": duck.soles,
                   "pad": type("P", (), {"read": staticmethod(duck.pad), "rumble": staticmethod(lambda: True)})}
    rig.guard_ms = lambda: [4.0] * 99 + [8.0]
    rig.turn_ms = lambda: [7.0] * 99 + [9.0]
    rig.infer = lambda: None
    rig.infer_ms = lambda infer: 2.0
    rig.busy = lambda: lambda: {"error": None, "ran": 3000, "free_mb": [150.0, 140.0], "temperature": [61.0, 66.0]}
    rig.strain = lambda seconds: {"cores": 4, "ran": True, "reads": 900, "missed": 0, "status": (True, "IMU status: fine")}
    rig.answers = {"compare_legs.py": (0, "seller: 200 writes\nfork: the same within 0.001534 rad\n"), "vcgencmd": (0, "throttled=0x0\n")}
    rig.shell = lambda *command, **kw: next(v for k, v in rig.answers.items() if any(k in str(c) for c in command))
    if not rig.config.exists():
        rig.config.write_text(json.dumps({"joints_offsets": {}, "imu_upside_down": False}))
    folder = rig.record / "stage1"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "pc.json").write_text(json.dumps({"copy": "ok", "copied": "sd_card.img.gz", "boot": "ok", "network": "stored"} | pc))
    return rig


@pytest.mark.parametrize("text", [None, "", "{\"copy\": \"ok\""], ids=["no file", "empty", "cut off"])
def test_stage_1_started_without_the_pcs_half_says_how_it_is_started(tmp_path, text):
    rig = pi(tmp_path)
    path = rig.record / "stage1" / "pc.json"
    path.unlink() if text is None else path.write_text(text)
    assert stage.run(1, stage_pi.STEPS, rig) == 1
    last, record = rig.verdict(1)
    assert "nothing recorded from the PC" in last and record["do"].startswith("Start the stage with bash robot/stage.sh 1"), last


def test_stage_1_passes(tmp_path):
    rig = pi(tmp_path)
    rig.mapping.write_text(json.dumps(gp.DEFAULT_MAP | {"hat": 7}))                # another gamepad's, from an earlier day
    assert stage.run(1, stage_pi.STEPS, rig) == 0, "\n".join(rig.said[-30:])
    last, record = rig.verdict(1)
    assert last.startswith("PASS: stage 1") and record["verdict"] == "PASS"
    found = json.loads(rig.config.read_text())
    assert found["stage_1"] == {"frozen_s": 0.6, "walk_share": 1.0, "rim_share": pytest.approx(0.15, abs=0.02), "free_control": True}
    assert any("almost to its end and not against it" in t for t in rig.said)                       # 15 % of the speed is a command that the policy stands still on
    assert found["joints_offsets"] == {} and not rig.mapping.exists()              # the usual numbering: no file of its own
    assert not any("servo" in str(k) for k in rig.sim.log)
    assert sum(t.count("press Enter") for t in rig.hands.asked) <= 6               # the rest goes on by itself


def test_a_steady_thumb_and_a_late_radio_do_not_slow_the_walk_and_a_later_one_stops(tmp_path):
    rig = pi(tmp_path)
    rig.duck.jitter, rig.duck.late_s = 0.0, 0.5
    assert stage.run(1, stage_pi.STEPS, rig) == 0
    found = json.loads(rig.config.read_text())["stage_1"]
    assert found["frozen_s"] is None and found["walk_share"] == 1.0     # at a lower speed the policy may stand still
    slow = pi(tmp_path / "slow")
    slow.duck.jitter, slow.duck.late_s = 0.0, 3.0
    assert stage.run(1, stage_pi.STEPS, slow) == 1
    stopped(slow, 1, "notices the lost gamepad")


@pytest.mark.parametrize("still_s, frozen_s", [(0.1, 0.6), (0.4, 0.8), (0.7, None)])
def test_a_thumb_that_holds_still_for_a_moment_is_no_lost_link(tmp_path, still_s, frozen_s):
    """Gamepads send only what changes, so a stick held over keeps one value now and then: in a walk that must not read as a gamepad that is gone."""
    rig = pi(tmp_path)
    rig.duck.late_s = 1.0
    longest = lambda *a: still_s                         # noqa: E731
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(stage_pi, "changes", longest)
        assert stage.run(1, stage_pi.STEPS, rig) == 0, "\n".join(rig.said[-20:])
    assert json.loads(rig.config.read_text())["stage_1"]["frozen_s"] == frozen_s


@pytest.mark.parametrize("status, waits", [((3, 3, 3, 3), 0), ((1, 3, 3, 0), 60), ((0, 3, 1, 3), math.inf), ((3, 0, 3, 3), math.inf)])
def test_the_imus_calibration_waits_a_minute_for_its_compass_and_for_the_rest_until_they_are_content(monkeypatch, status, waits):
    import sys
    import types
    now, seen = [0.0], []

    class BNO055:
        calibration_status = status

    class Imu:                                           # as upstream's: it asks until the sensor says so
        def __init__(self, rate, calibrate, upside_down):
            sensor = BNO055()
            while not sensor.calibrated and now[0] < 300:
                now[0] += 0.1
            seen.append((sensor.calibrated, upside_down))
    monkeypatch.setitem(sys.modules, "adafruit_bno055", types.SimpleNamespace(BNO055=BNO055))
    monkeypatch.setitem(sys.modules, "mini_bdx_runtime", types.ModuleType("mini_bdx_runtime"))
    monkeypatch.setitem(sys.modules, "mini_bdx_runtime.raw_imu", types.SimpleNamespace(Imu=Imu))
    monkeypatch.setattr("time.monotonic", lambda: now[0])
    exec(stage_pi.CALIBRATE, {})
    assert seen == [(waits < 300, False)] and (waits > 300 or now[0] == pytest.approx(waits, abs=0.2))


def test_a_gamepad_with_other_numbers_gets_its_own_mapping(tmp_path):
    rig = pi(tmp_path)
    swap = {"X": "Y", "Y": "X"}
    rig.duck.act["Press X"] = lambda d: d.press(swap["X"])
    rig.duck.act["Press Y"] = lambda d: d.press(swap["Y"])
    assert stage.run(1, stage_pi.STEPS, rig) == 0
    stored = gp.Device.load_map(rig.mapping)
    assert stored["buttons"]["X"] == gp.DEFAULT_MAP["buttons"]["Y"] and stored["axes"] == gp.DEFAULT_MAP["axes"]


def fails(name, change, *words, **pc):
    return pytest.param(change, words, pc, id=name)


def back(duck):
    """The batteries are in again, and nothing is pressed."""
    duck.circles, duck.off_at = False, None
    duck.press()


def silence(rig):
    rig.sim.servos[12] = SimServo(12)


@pytest.mark.parametrize("change, words, pc", [
    fails("no card copy", lambda r: None, "card is copied", copy="failed"),
    fails("starts at boot", lambda r: None, "nothing starts by itself", boot="still starts"),
    fails("servos powered", silence, "no servo has power", "[12]"),
    fails("no gait file", lambda r: (Path(r.scripts) / "polynomial_coefficients.pkl").unlink(), "gait file"),
    fails("no I2C", lambda r: setattr(r, "i2c", "/nonexistent"), "I2C"),
    fails("IMU error", lambda r: setattr(r.duck, "status", (False, "IMU status: system status 1, system error 3")), "IMU works", "expansion board"),
    fails("IMU dead", lambda r: setattr(r.duck, "dead_imu", True), "gravity"),
    fails("IMU turned round", lambda r: r.duck.act.update({"tip it nose down": lambda d: d.tip(3.4, 0)}), "nose down"),
    fails("a gyro that stands still sideways", lambda r: setattr(r.duck, "gyro", np.array([0.0, 1.0])), "left side down: the gyro"),
    fails("a gyro turned round in pitch", lambda r: setattr(r.duck, "gyro", np.array([1.0, -1.0])), "nose down: the gyro"),
    fails("a gyro that turns at rest", lambda r: r.devices.update(imu=lambda: r.duck.imu() + np.r_[0.3, 0.3, 0.4, 0, 0, 0]), "at rest, the gyro's largest axis"),
    fails("IMU not tipped", lambda r: r.duck.act.update({"tip it nose down": lambda d: None}), "no tilt"),
    fails("turn the other way", lambda r: r.duck.act.update({"turn it to its left": lambda d: setattr(d, "turn", -1.5)}), "turn to the left"),
    fails("feet swapped", lambda r: r.duck.act.update({"Press the left foot's": lambda d: setattr(d, "feet", (False, True))}), "left foot switch"),
    fails("a foot switch open", lambda r: r.duck.act.update({"Press the right foot's": lambda d: None}), "right foot switch", "no switch closed"),
    fails("a control that is not there", lambda r: r.duck.act.update({"RB": lambda d: None}), "right bumper", "nothing read"),
    fails("a stick the wrong way", lambda r: r.duck.act.update({"right stick forward": lambda d: d.press(right_y=1.0)}), "right stick forward"),
    fails("the pad never gone", lambda r: setattr(r.duck, "late_s", 1e9), "still taken for connected"),
    fails("other leg goals", lambda r: r.answers.update({"compare_legs.py": (1, "fork: DIFFERENT within 0.001534 rad\n")}), "seller's goals", "DIFFERENT"),
    fails("no answer from the comparison", lambda r: r.answers.update({"compare_legs.py": (0, "")}), "seller's goals"),
    fails("the supply sags", lambda r: setattr(r, "strain", lambda s: {"cores": 4, "ran": True, "reads": 900, "missed": 3, "status": (True, "")}), "IMU answered", "regulator"),
    fails("the IMU was reset", lambda r: setattr(r, "strain", lambda s: {"cores": 4, "ran": True, "reads": 900, "missed": 0, "status": (False, "IMU status: system status 0")}), "works as before", "regulator"),
    fails("not strained", lambda r: setattr(r, "strain", lambda s: {"cores": 4, "ran": False, "reads": 900, "missed": 0, "status": (True, "IMU status: fine")}), "every core"),
    fails("nothing read under strain", lambda r: setattr(r, "strain", lambda s: {"cores": 4, "ran": True, "reads": 0, "missed": 0, "status": (True, "")}), "IMU answered"),
    fails("a slow computer", lambda r: setattr(r, "turn_ms", lambda: [7.0] * 98 + [17.0] * 2), "the program's own turn", "19.00 ms"),
    fails("no turn timed", lambda r: setattr(r, "turn_ms", lambda: []), "the program's own turn", "nan"),
    fails("no memory", lambda r: setattr(r, "busy", lambda: lambda: {"error": None, "ran": 9, "free_mb": [20.0], "temperature": [60.0]}), "free memory"),
    fails("too hot", lambda r: setattr(r, "busy", lambda: lambda: {"error": None, "ran": 9, "free_mb": [90.0], "temperature": [84.0]}), "warmest"),
    fails("nothing measured", lambda r: setattr(r, "busy", lambda: lambda: {"error": None, "ran": 9, "free_mb": [], "temperature": []}), "free memory", "nan"),
    fails("policy does not run", lambda r: setattr(r, "busy", lambda: lambda: {"error": "NoModel", "ran": 0, "free_mb": [], "temperature": []}), "policy ran"),
    fails("slowed down", lambda r: r.answers.update({"vcgencmd": (0, "throttled=0xe0000\n")}), "slow itself down"),
    fails("a foot switch stuck closed", lambda r: setattr(r.duck, "soles", lambda: (True, False)) or r.devices.update(feet=r.duck.soles), "both foot switches read open", "(True, False)"),
    fails("no gamepad", lambda r: setattr(r.duck, "off_at", -10.0), "the gamepad is connected"),
    fails("the stick never held over", lambda r: r.duck.act.update({"about half way forward": lambda d: None}), "the stick is held over"),
    fails("no A with the stick over", lambda r: r.duck.act.update({"Put the batteries back": lambda d: back(d)}), "A was pressed with a stick over"),
    fails("no A once the stick is let go", lambda r: r.duck.act.update({"Let go of the stick": lambda d: d.press()}), "with the sticks centred, A brings it back"),
    fails("a trigger that stays half pulled", lambda r: r.duck.act.update({"Put the batteries back": lambda d: (back(d), setattr(d, "trigger_rest", -0.4), d.press("A", left_y=-1.0))}), "the triggers rest at zero"),
    fails("no vcgencmd", lambda r: r.answers.update({"vcgencmd": (127, "not found")}), "slow itself down"),
])
def test_stage_1_stops(tmp_path, change, words, pc):
    rig = pi(tmp_path, **pc)
    change(rig)
    assert stage.run(1, stage_pi.STEPS, rig) == 1
    stopped(rig, 1, *words)
    rig = pi(tmp_path)                                      # put right, and the same command again
    assert stage.run(1, stage_pi.STEPS, rig) == 0, "\n".join(rig.said[-30:])


def test_what_the_reader_took_before_the_enter_is_not_taken_for_level(tmp_path):
    """Upstream's reader keeps one reading waiting until it is asked: the first after a pause is that old. Here the robot was still tipped then, and turned."""
    rig = pi(tmp_path)
    kept = {"t": -1.0, "v": None}

    def imu():
        fresh, old = rig.duck.imu(), kept["v"]
        stale = old is not None and rig.now - kept["t"] > 0.1
        kept.update(t=rig.now, v=fresh)
        return old + np.r_[0.4, 0.4, 0, -2.5, 0, 0] if stale else fresh
    rig.devices["imu"] = imu
    assert stage.run(1, stage_pi.STEPS, rig) == 0, "\n".join(rig.said[-12:])


@pytest.mark.parametrize("guard, turn", [(12.0, 7.0), (9.0, 9.5)])      # too slow by itself, and on top of the program's own turn
def test_a_slow_guard_only_switches_free_control_off(tmp_path, guard, turn):
    rig = pi(tmp_path)
    rig.guard_ms, rig.turn_ms = lambda: [guard] * 100, lambda: [turn] * 100
    assert stage.run(1, stage_pi.STEPS, rig) == 0
    assert json.loads(rig.config.read_text())["stage_1"]["free_control"] is False


def test_the_program_heeds_what_stage_1_found(tmp_path):
    import types
    from soduck import walk
    from soduck.bus import Bus
    from soduck.hwi import HWI
    from soduck.simbus import duck
    found = {"stage_1": {"frozen_s": 0.3, "walk_share": 0.6, "rim_share": 0.2, "free_control": False}}
    walker = types.SimpleNamespace(hwi=HWI(bus=Bus(duck(list(config.ALL_IDS.values())))), imu=None, feet_contacts=None,
                                   duck_config=types.SimpleNamespace(json_config=found))
    controller = walk.build_controller(walker, no_pad=True, terminal=types.SimpleNamespace())
    assert controller.machine.free is None and controller.link.frozen_s == 0.3 and controller.walk_share == 0.6 and controller.rim_share == 0.2


def test_a_stick_that_freezes_half_way_is_a_lost_link_only_where_a_thumb_never_does_that():
    held = {"left_x": 0.0, "left_y": -0.5, "right_x": 0.0, "right_y": 0.0}
    frozen = gp.Sample(10.0, held, {}, (0, 0), changed_t=9.6)
    assert gp.LinkWatch().fresh(frozen, 10.0) and not gp.LinkWatch(0.3).fresh(frozen, 10.0)
    assert gp.LinkWatch(0.3).fresh(gp.Sample(10.0, held, {}, (0, 0), changed_t=9.8), 10.0)
    assert gp.LinkWatch(0.3).fresh(gp.Sample(10.0, dict(held, left_y=-1.0), {}, (0, 0), changed_t=5.0), 10.0)     # against its rim
    assert gp.LinkWatch(0.3).fresh(gp.Sample(10.0, dict(held, left_y=0.01), {}, (0, 0), changed_t=5.0), 10.0)     # let go


def test_the_strain_keeps_every_core_busy_and_counts_what_the_imu_misses(tmp_path):
    import os
    import subprocess
    import time
    rig = pi(tmp_path)
    rig.clock, rig.wait = time.monotonic, time.sleep
    calls = []

    def imu():
        calls.append(1)
        if len(calls) == 3:
            raise OSError("no answer on the bus")
        return np.ones(6) * len(calls) * (len(calls) != 5)
    rig.devices["imu"] = imu
    seen = stage_pi.strain(rig, 0.5)
    assert seen["cores"] == os.cpu_count() and seen["ran"] is True and seen["missed"] == 2 and seen["reads"] == len(calls) > 5
    assert not subprocess.run(["pgrep", "-f", "while True: pass"], capture_output=True, text=True).stdout.split()


def test_the_guard_runs_beside_the_policy_for_the_whole_minute(tmp_path, monkeypatch):
    import sys
    import time
    from types import SimpleNamespace
    from soduck.arm import FreeControl
    session = SimpleNamespace(get_inputs=lambda: [SimpleNamespace(name="obs")], run=lambda *a: None)
    monkeypatch.setitem(sys.modules, "onnxruntime", SimpleNamespace(InferenceSession=lambda *a, **k: session, SessionOptions=SimpleNamespace))
    steps, step = [], FreeControl.step
    monkeypatch.setattr(FreeControl, "step", lambda self, *a: (steps.append(1), step(self, *a))[1])
    rig = pi(tmp_path)
    rig.free_mb, rig.temperature = lambda: 100.0, lambda: 50.0
    end, until = stage_pi.busy(rig), time.monotonic() + 60
    while len(steps) <= 20 and time.monotonic() < until:                 # however slow this PC is just now
        time.sleep(0.1)
    seen = end()
    assert seen["error"] is None and len(steps) >= seen["ran"] >= 20, (seen["error"], seen["ran"], len(steps))
    assert seen["telemetry"].nbytes == stage_pi.TELEMETRY_MB * 10 ** 6 and seen["telemetry"].all()      # written, so that the Pi has to find it


@pytest.mark.parametrize("at", range(7))
def test_one_wild_reading_does_not_decide_which_way_is_down(tmp_path, at):
    """Upstream's Imu gives its last reading again until there is a new one, 20 ms later: ten calls in a row are one reading."""
    rig = pi(tmp_path)

    def imu():
        v = rig.duck.imu()
        if round(rig.now / config.LOOP_S) % 7 == at:                             # a knock on the body, one cycle long
            v[3:] = 0.0, 9.0, 9.8
        return v
    rig.devices["imu"] = imu
    assert stage.run(1, only("frame"), rig) == 0, rig.verdict(1)


def test_a_lift_that_wobbles_the_other_way_is_not_the_turn(tmp_path):
    rig = pi(tmp_path)
    since = []

    def imu():
        v = rig.duck.imu()
        if rig.duck.turn:
            since.append(rig.now)
            v[2] = -1.2 if rig.now < since[0] + 0.25 else v[2]                    # 17 degrees to the right as it leaves its stand
        return v
    rig.devices["imu"] = imu
    assert stage.run(1, only("frame"), rig) == 0, rig.verdict(1)


def test_an_imu_that_only_repeats_its_last_reading_is_missed(tmp_path):
    """Upstream's reader hides an error on the bus and gives the last reading again, for ever."""
    import time
    rig = pi(tmp_path)
    rig.clock, rig.wait = time.monotonic, time.sleep
    rig.devices["imu"] = lambda: np.array([0.1, 0.0, 0.0, 0.0, 0.0, 9.8])
    assert stage_pi.strain(rig, 0.9)["missed"] > 0


def test_a_pi_that_went_down_under_the_load_is_told_so_at_the_next_start_and_once(tmp_path):
    rig = pi(tmp_path)

    class Down(BaseException):
        pass

    def down(seconds):
        assert "regulator" in rig.said[-1]                  # said before the load, for nothing can be said after it
        raise Down
    works, rig.strain = rig.strain, down
    sheet = stage.Sheet(rig.say)
    with pytest.raises(Down):
        stage_pi.supply(rig, sheet)
    rig.strain = works
    with pytest.raises(stage.Stop) as stop:
        stage_pi.supply(rig, sheet)
    assert "regulator" in stop.value.do
    stage_pi.supply(rig, sheet)                              # the next regulator fitted


def test_a_load_ended_by_hand_says_nothing_of_the_regulator(tmp_path):
    rig = pi(tmp_path)
    works = rig.strain

    def ended(seconds):
        raise KeyboardInterrupt
    rig.strain = ended
    sheet = stage.Sheet(rig.say)
    with pytest.raises(KeyboardInterrupt):
        stage_pi.supply(rig, sheet)
    rig.strain = works
    stage_pi.supply(rig, sheet)


@pytest.mark.parametrize("on", [True, False])
def test_the_load_is_the_robots_own(tmp_path, monkeypatch, on):
    """Without free control the program never runs its guard, so the minute does not either."""
    import sys
    import time
    from types import SimpleNamespace
    session = SimpleNamespace(get_inputs=lambda: [SimpleNamespace(name="obs")], run=lambda *a: None)
    monkeypatch.setitem(sys.modules, "onnxruntime", SimpleNamespace(InferenceSession=lambda *a, **k: session, SessionOptions=SimpleNamespace))
    steps = []
    monkeypatch.setattr(stage_pi, "guard_steps", lambda: iter(lambda: steps.append(1), 0))
    rig = pi(tmp_path)
    rig.free_mb, rig.temperature = lambda: 100.0, lambda: 50.0
    stage_pi.stage_1(rig, free_control=on)
    end, until = stage_pi.busy(rig), time.monotonic() + 30
    time.sleep(0.3)
    while time.monotonic() < until and not steps and on:
        time.sleep(0.05)
    seen = end()
    assert seen["error"] is None and seen["ran"] > 0 and bool(steps) is on


@pytest.mark.parametrize("ran, code", [(1600, 0), (900, 1), (1, 1)])
def test_a_minute_that_hardly_ran_does_not_pass(tmp_path, ran, code):
    rig = pi(tmp_path)
    rig.busy = lambda: lambda: {"error": None, "ran": ran, "free_mb": [150.0], "temperature": [61.0]}
    sheet = stage.Sheet(rig.say)
    if code:
        with pytest.raises(stage.Stop):
            stage_pi.load(rig, sheet)
    else:
        stage_pi.load(rig, sheet)


# ------------------------------------------------------------------ each criterion against the fault it is there for
@pytest.mark.parametrize("works", [True, False])
def test_an_imu_without_a_calibration_makes_its_own_or_stops(tmp_path, works):
    rig = pi(tmp_path)
    made = Path(rig.scripts) / "imu_calib_data.pkl"
    made.unlink()
    shell = rig.shell

    def calibrates(*command, **kw):
        if stage_pi.CALIBRATE not in command:
            return shell(*command, **kw)
        if works:
            made.write_bytes(b"x")
        return 0, "Calibrating\nCalibration status: 3 3 3" if works else "Calibration status: 3 0 1"        # it says 0 either way
    rig.shell = calibrates
    assert stage.run(1, stage_pi.STEPS, rig) == (0 if works else 1), "\n".join(rig.said[-20:])
    if not works:
        stopped(rig, 1, "the IMU calibrated itself", "3 0 1", "figure of eight")


@pytest.mark.parametrize("answer", ["y", "n"])
def test_another_imu_does_not_keep_the_calibration_of_the_old_one(tmp_path, answer):
    """The file of the old board was written into the new one's chip, and "its calibration is wrong" had no way out."""
    rig = pi(tmp_path)
    assert stage.run(1, stage_pi.STEPS, rig) == 0 and not any("board still the one" in t for t in rig.hands.asked)
    made, works = Path(rig.scripts) / "imu_calib_data.pkl", []

    def again():
        """The program is put on the Duck anew each time, with the seller's file."""
        rig = pi(tmp_path)
        shell = rig.shell

        def calibrates(*command, **kw):
            if stage_pi.CALIBRATE not in command:
                return shell(*command, **kw)
            if works:
                made.write_bytes(b"new")
            return 0, "Calibration status: 3 0 1"
        rig.shell, rig.hands.answers["board still the one"] = calibrates, answer
        return stage.run(1, stage_pi.STEPS, rig), sum("board still the one" in t for t in rig.hands.asked), rig
    code, asked, rig = again()
    assert (code, asked) == ((0, 1) if answer == "y" else (1, 1)), rig.said[-3:]
    if answer == "n":
        works.append(1)
        code, asked, rig = again()
        assert (code, asked) == (0, 0) and made.read_bytes() == b"new", rig.said[-3:]
    assert not (rig.folder / "another_imu").exists()


def test_after_a_new_card_the_imu_is_asked_for_too(tmp_path):
    """The card's copy is from before the first stage 1, with the seller's calibration of the first board."""
    (tmp_path / "so_duck_sitting").mkdir()
    (tmp_path / "so_duck_sitting" / "stages_from_pc.json").write_text(json.dumps({"passed": {"1": {"at": "x"}}}))
    rig = pi(tmp_path)
    rig.record = tmp_path / "so_duck_record"
    assert stage.run(1, only("imu"), rig) == 0 and sum("still the one that this Duck came with, never replaced since" in t for t in rig.hands.asked) == 1


HEADSET, ONE_PAD = (":".join(["AA"] * 5 + [last]) for last in ("01", "02"))          # written so, for no hardware address stands in this repository


def another_pad(rig):
    from soduck import cli
    said = rig.say
    return cli.cmd_gamepad(cli.parser().parse_args(["gamepad"]), said, rig)


def bluetooth(rig, finds=True, pairs=True):
    """A made-up bluetoothctl: a headset that is known, and a gamepad that is not."""
    asked, shell = [], rig.shell

    def answers(*command, **kw):
        if command[0] != "bluetoothctl":
            return shell(*command, **kw)
        asked.append(command[1:])
        there = ONE_PAD if finds else None
        if command[1] == "devices":
            return 0, f"Device {HEADSET} Headset" + (f"\nDevice {there} Controller" if there else "")
        joined = pairs and ("connect", there) in asked
        return 0, "Icon: audio-headset\nPaired: no" if command[-1].endswith("01") else f"Icon: input-gaming\nPaired: {'yes' if joined else 'no'}\nConnected: {'yes' if joined else 'no'}"
    rig.shell = answers
    return asked


def test_another_gamepad_is_learned_and_no_stage_comes_again(tmp_path):
    """It cost stage 1 with the arm off, and every stage after it."""
    rig = pi(tmp_path)
    record, own = rig.record, rig.config
    rig.hands.answers["Has the new one worked"] = "n"
    asked = bluetooth(rig)
    assert another_pad(rig) == 0 and "bash robot/stage.sh 1" in rig.said[-1] and ("pair", ONE_PAD) in asked       # only made known: stage 1 learns it
    assert stage.learned_pad(record) is None and not (record / "stages.json").exists()
    rig = pi(tmp_path)
    assert stage.run(1, stage_pi.STEPS, rig) == 0
    kept = stage.Progress(record, stage.program_digest())
    for n in range(2, 7):
        kept.set_passed(n, "a day")
    free = json.loads(own.read_text())["stage_1"]["free_control"]
    before, mapping = (record / "stages.json").read_bytes(), rig.mapping

    rig = pi(tmp_path)                                           # broken off: the one of before counts
    rig.duck.act["Press X"] = lambda d: d.press("Y")
    rig.duck.act["Press Y"] = lambda d: d.press("X")
    rig.duck.act["Put the batteries back"] = lambda d: None
    assert another_pad(rig) == 1 and not mapping.exists() and "the gamepad of before counts" in rig.said[-1]

    rig = pi(tmp_path)
    rig.duck.act["Press X"] = lambda d: d.press("Y")
    rig.duck.act["Press Y"] = lambda d: d.press("X")
    rig.devices["pad"].name = "Another Pad"
    rig.hands.answers["Has the new one worked"] = "n"
    asked = bluetooth(rig)
    assert another_pad(rig) == 0, rig.said[-5:]
    assert stage.learned_pad(record) == "Another Pad" and gp.Device.load_map(mapping)["buttons"]["X"] == gp.DEFAULT_MAP["buttons"]["Y"]
    assert (record / "stages.json").read_bytes() == before and json.loads(own.read_text())["stage_1"]["free_control"] == free
    assert [a[0] for a in asked if a[-1].endswith("02") and a[0] != "info"] == ["pair", "trust", "connect"]


def test_a_new_gamepads_controls_half_written_leave_no_gamepad_and_say_so(tmp_path, monkeypatch):
    from soduck import armprep
    rig = pi(tmp_path)
    assert stage.run(1, stage_pi.STEPS, rig) == 0
    record, real = rig.record, armprep.merge_config

    def full(path, **keys):
        if Path(path).parent.name != "gamepad":
            raise OSError(28, "No space left on device")
        return real(path, **keys)
    monkeypatch.setattr(armprep, "merge_config", full)
    rig = pi(tmp_path)
    assert another_pad(rig) == 1 and "listens to no gamepad" in rig.said[-1] and "none" in stage.learned_pad(record)
    monkeypatch.undo()
    rig = pi(tmp_path)
    assert another_pad(rig) == 0 and stage.learned_pad(record) != "none: another one was being learned"


@pytest.mark.parametrize("case", ["connects late", "its key is gone", "the old one lies there"])
def test_a_gamepad_that_was_paired_before_joins_too(tmp_path, case):
    """Paired and not joined, it was passed over at every later try."""
    rig = pi(tmp_path)
    pad, state, asked = ONE_PAD, {"paired": case != "connects late", "joined": False, "tries": 0}, []

    def shell(*command, **kw):
        what = command[1]
        asked.append(what)
        if what == "--timeout":
            return 0, "Discovery started" + ("" if case == "the old one lies there" else f"\n[CHG] Device {pad} RSSI: -50")
        if what == "devices":
            return 0, f"Device {pad} Controller"
        if what == "info":
            return 0, f"Icon: input-gaming\nPaired: {'yes' if state['paired'] else 'no'}\nConnected: {'yes' if state['joined'] else 'no'}"
        if what == "pair":
            state["paired"], state["fresh"] = True, True
        if what == "remove":
            state["paired"] = False
        if what == "connect":
            state["tries"] += 1
            state["joined"] = state["tries"] >= 3 if case == "connects late" else state.get("fresh", False)
        return 0, ""
    rig.shell, rig.hands.answers["Has the new one worked"] = shell, "n"
    if case == "the old one lies there":
        with pytest.raises(stage.Stop, match="no new gamepad was heard"):
            stage_pi.pad_known(rig, stage.Sheet(rig.say))
        assert not {"pair", "remove", "connect"} & set(asked)
    else:
        stage_pi.pad_known(rig, stage.Sheet(rig.say))
        assert state["joined"] and ("remove" in asked) == (case == "its key is gone")


@pytest.mark.parametrize("paired, joined, words", [("yes", "yes", "a gamepad that the Duck knows is on"), ("no", "yes", "did not join")])
def test_neither_the_gamepad_of_before_nor_a_link_alone_counts_as_joined(tmp_path, paired, joined, words):
    """The old one left on passed for the new one; and a link is there for a moment too where the pairing was refused."""
    rig = pi(tmp_path)
    asked = []
    rig.shell = lambda *command, **kw: (asked.append(command[1]), (0, f"Device {ONE_PAD} Controller" if command[1] == "devices" else f"Icon: input-gaming\nPaired: {paired}\nConnected: {joined}"))[1]
    rig.hands.answers["Has the new one worked"] = "n"
    with pytest.raises(stage.Stop, match=words):
        stage_pi.pad_known(rig, stage.Sheet(rig.say))
    assert ("pair" in asked) == (paired == "no")


@pytest.mark.parametrize("finds, pairs, words", [(False, True, "no new gamepad was heard"), (True, False, "did not join")])
def test_a_gamepad_that_does_not_join_is_a_stop_that_names_the_other_ways(tmp_path, finds, pairs, words):
    rig = pi(tmp_path)
    assert stage.run(1, stage_pi.STEPS, rig) == 0
    rig = pi(tmp_path)
    rig.hands.answers["Has the new one worked"] = "n"
    bluetooth(rig, finds, pairs)
    assert another_pad(rig) == 1 and any(words in t and "a cable or its own USB receiver" in t for t in rig.said), rig.said[-3:]


def only(*keys):
    return [s for s in stage_pi.STEPS if s.key in keys]


@pytest.mark.parametrize("dead_s, frozen_s, words", [(math.inf, 0.5, "reads all zero is noticed after: nan"), (0.0, 1.4, "reads frozen is noticed after: 1.4"),
                                                     (0.0, math.inf, "reads frozen is noticed after: nan")])
def test_a_program_that_notices_a_dead_imu_late_or_never(tmp_path, monkeypatch, dead_s, frozen_s, words):
    from soduck import watches

    class Watch(watches.ImuWatch):
        def __init__(self):
            super().__init__(frozen_s)

        def update(self, dt, reading, frozen_s=None):
            seen = super().update(dt, reading, frozen_s)
            return None if seen == "all zero" and dead_s else seen
    monkeypatch.setattr(watches, "ImuWatch", Watch)
    rig = pi(tmp_path)
    assert stage.run(1, only("watch"), rig) == 1
    stopped(rig, 1, words)


def test_an_imu_that_hangs_for_a_moment(tmp_path):
    rig = pi(tmp_path)
    calls, last = [], [None]

    def imu():
        calls.append(1)
        if not 100 < len(calls) <= 130:                   # 0.6 s of the 5 s
            last[0] = rig.duck.imu()
        return last[0]
    rig.devices["imu"] = imu
    assert stage.run(1, only("watch"), rig) == 1
    stopped(rig, 1, "the real one is not taken for a dead one", "expansion board")


def test_a_link_that_comes_back_with_a_stick_over(tmp_path, monkeypatch):
    """The robot would walk off as the batteries go in."""
    monkeypatch.setattr(gp.LinkWatch, "try_restore", lambda self, controls: "A" in controls.presses)
    rig = pi(tmp_path)
    assert stage.run(1, only("back"), rig) == 1
    stopped(rig, 1, "the link stays lost with a stick over")


def test_the_real_program_takes_the_level_that_stage_3_kept():
    """Only the stages' stand-in was given it."""
    import types
    from soduck import walk
    from soduck.bus import Bus
    from soduck.hwi import HWI
    from soduck.simbus import duck
    walker = types.SimpleNamespace(hwi=HWI(bus=Bus(duck(list(config.ALL_IDS.values())))), imu=None, feet_contacts=None,
                                   duck_config=types.SimpleNamespace(json_config={"stage_3_up": [0.05, 0.0, 0.999]}))
    assert walk.build_controller(walker, no_pad=True, terminal=types.SimpleNamespace()).level == [0.05, 0.0, 0.999]


@pytest.mark.parametrize("every, told", [(4, True), (0, False)])
def test_an_imu_that_the_pi_misreads_is_noted_and_stops_nothing(tmp_path, every, told):
    """One builder's was misread a quarter of the time, and medians hide it. The Duck walks as it is, so it is a line for a session."""
    rig = pi(tmp_path)
    n, real = [0], rig.duck.imu

    def imu():
        v = real()
        n[0] += 1
        if every and n[0] % every == 0:
            v[3] += 1.28
        return v
    rig.devices["imu"] = imu
    assert stage.run(1, only("frame"), rig) == 0, rig.verdict(1)
    line = next(t for t in rig.said if "readings that jump" in t)
    assert ("dtoverlay=i2c-gpio" in line) == told and (told or "0 % of 250" in line)


def test_stage_1_once_more_after_stage_3_compares_the_legs_without_the_soles_corrections(tmp_path):
    """After a new mount stage 1 comes again, and stage 3 had turned both ankles by 0.16 deg: the seller's program does not know that, and stage 1 stopped for good."""
    rig = pi(tmp_path)
    own = json.loads(rig.config.read_text()) | {"joints_offsets": {"left_knee": 0.05}, "soles_untwist_deg": 0.4, "soles_alike_deg": -0.16, "hips_alike_deg": 0.3}
    rig.config.write_text(json.dumps(own))
    asked = []

    def shell(*command, **kw):
        if "compare_legs.py" in str(command):
            asked.append(json.loads(Path(command[command.index("--duck-config") + 1]).read_text()))
        return next(v for k, v in rig.answers.items() if any(k in str(c) for c in command))
    rig.shell = shell
    stage_pi.legs(rig, stage.Sheet(rig.say))
    assert asked == [{k: v for k, v in own.items() if "alike" not in k and "untwist" not in k}]
    assert json.loads(rig.config.read_text()) == own and not list(rig.folder.glob("duck_config_plain*"))
