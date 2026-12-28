"""Lines of the stage program that no other test reached, found by breaking each line once. Each test here fails without its line."""
import json
import math
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from soduck import arm as armlib
from soduck import config, stage, stage_robot, watches
from test_soles import patient, stage_5
from test_stage_robot import LOADED, duck, servo, tail, take

ROOT = Path(__file__).resolve().parents[2]
GATE = json.loads(stage_robot.GATE.read_text(encoding="utf-8"))


def gate_of(tmp_path, **change):
    data = {k: v for k, v in (GATE | change).items() if v is not None}
    (tmp_path / "walk_gate.json").write_text(json.dumps(data))
    return stage_robot.gate(SimpleNamespace(gate_file=tmp_path / "walk_gate.json"))


def test_the_walks_limits_as_they_come_are_complete(tmp_path):
    assert gate_of(tmp_path) == GATE


@pytest.mark.parametrize("key, value", [
    *((k, v) for k in ("tilt_deg_max", "seconds_at_limit_max", "delay_ms_max", "stop_s_max") for v in (None, "9", 0, float("nan"), True)),
    ("arm_error_deg_max", None), ("arm_error_deg_max", {"wrist_flex": 1.0}), ("arm_error_deg_max", dict.fromkeys(config.ARM, 1.0) | {config.ARM[0]: float("inf")}),
    ("policy_sha256", "12ab"), ("model_sha256", None), ("contract_sha256", 7),
    ("commands", None), ("commands", []), ("commands", [GATE["commands"][0] | {"axis": "z"}]), ("commands", [GATE["commands"][0] | {"sign": 0}]), ("commands", [GATE["commands"][0] | {"speed": 1.2}])])
def test_a_limit_of_the_walks_that_is_missing_or_no_number_stops_stage_5(tmp_path, key, value):
    with pytest.raises(stage.Stop, match=f"walk_gate.json is not complete: {key}"):
        gate_of(tmp_path, **{key: value})


def a_walk(imu):
    present, load = [0.0] * 17, dict.fromkeys(config.ALL_IDS.values(), 0)
    return [{"t": 0.02 * n, "policy": True, "imu": imu, "legs": [0.0] * 10, "arm": [0.0] * 7, "present": present, "load": load, "temperature": {24: 30}} for n in range(60)]


def judge(rows, limp=(), sheet=None):
    limits = dict.fromkeys(config.ALL_IDS.values(), 500)
    rig = SimpleNamespace(gate=GATE, held=SimpleNamespace(machine=SimpleNamespace(hub=LOADED[0]["walking"].hub), controller=SimpleNamespace(
        arm=armlib.load_arm(), _gives_way=dict, saturation=SimpleNamespace(torque_limits=limits),
        hwi=SimpleNamespace(bus=SimpleNamespace(read_each=lambda ids, name: {i: int(i not in limp) for i in ids})))))
    rig.idle = dict.fromkeys(config.ALL_IDS.values(), 7.9)
    stage_robot.judge_walk(rig, sheet or stage.Sheet(lambda text: None), rows, "forward")


def test_a_loose_joint_in_the_legs_own_feed_is_seen_in_a_walk():
    """The legs hang at stage 3 and draw nothing, and the arm's lead leaves the supply before the board's tails: half an ohm there passed every stage."""
    def fed(legs, arm):
        volts = dict.fromkeys(config.LEG_IDS.values(), legs) | dict.fromkeys(config.ARM_IDS.values(), arm)
        return [r | {"voltage_by_id": volts} for r in a_walk([0.0, 0.0, 0.0, 0.0, 0.0, 9.81])]
    judge(fed(7.1, 7.4))
    judge(fed(6.6, 6.7))                                 # a battery that sags is another matter
    with pytest.raises(stage.Stop, match="the legs' servos read lower than the arm's by") as stop:
        judge(fed(6.1, 7.4))
    assert "10 A fuse" in stop.value.do


def test_a_joint_that_trails_as_worn_gears_do_is_said():
    most = GATE["arm_error_deg_max"]["shoulder_yaw"]
    for deg, said in ((most + 0.5, False), (most + stage_robot.ON_TARGET_DEG + 0.5, True)):
        rows = a_walk([0.0, 0.0, 0.0, 0.0, 0.0, 9.81])
        sheet = stage.Sheet(lambda text: None)
        for r in rows:
            r["present"] = [0.0] * 10 + [np.radians(deg)] + [0.0] * 6
        judge(rows, sheet=sheet)
        assert any("shoulder_yaw, more than" in r["name"] for r in sheet.rows) == said, deg


def test_a_walk_without_one_imu_reading_is_no_level_walk():
    judge(a_walk([0.0, 0.0, 0.0, 0.0, 0.0, 9.81]))
    with pytest.raises(stage.Stop, match="forward: no IMU reading"):
        judge(a_walk(None))
    with pytest.raises(stage.Stop, match="forward: the policy did not run"):
        judge([r | {"policy": False} for r in a_walk(None)])


def test_a_walk_is_no_walk_with_a_limp_leg_or_without_its_legs_goals():
    with pytest.raises(stage.Stop, match="every leg servo has its torque still.*24"):
        judge(a_walk([0.0, 0.0, 0.0, 0.0, 0.0, 9.81]), limp=(24,))
    with pytest.raises(stage.Stop, match="every leg joint moves with its goal"):
        judge([r | {"legs": None} for r in a_walk([0.0, 0.0, 0.0, 0.0, 0.0, 9.81])])


def test_a_leg_joint_is_held_against_its_goal_second_by_second():
    """Seized halfway it had swung before, and over the whole walk that counted. One that comes a third of a second late follows."""
    t = np.arange(250) * config.LOOP_S
    goal = np.zeros((250, 10))
    goal[:, 0] = 4.0 * np.sin(2 * math.pi * t / 0.54)
    late, seized, slack = np.roll(goal, 15, axis=0), goal.copy(), 0.05 * goal
    seized[100:] = seized[100]
    shares = [stage_robot.swing_shares(goal, seen) for seen in (goal, late, seized, slack)]
    assert all(np.isinf(s[1:]).all() for s in shares)
    assert min(shares[0][0], shares[1][0]) > 0.9 and shares[2][0] == 0.0 and shares[3][0] < stage_robot.LEG_MOVES_SHARE
    spike = np.zeros((250, 10))
    spike[120, 0] = 12.0                                 # for one cycle: no servo gets there
    assert stage_robot.swing_shares(spike, np.zeros((250, 10)))[0] == math.inf
    for end in (0.0, 1.0, 2.0, 3.0):                     # the left knee as the policy has it: its goal swings beyond its own end
        beyond = 84.0 + np.maximum(0.0, 4.0 + 5.0 * np.sin(2 * math.pi * t / 0.54))[:, None] * np.eye(10)[3]
        assert stage_robot.swing_shares(beyond, np.minimum(beyond, 84.0 + end))[3] > stage_robot.LEG_MOVES_SHARE, end
    bends = 86.0 + 8.0 * np.sin(2 * math.pi * t / 0.54)[:, None] * np.eye(10)[3]       # a knee that swings, near its end, and seizes where it is least bent
    stuck = bends.copy()
    stuck[100:, 3] = 78.5
    assert stage_robot.swing_shares(bends, stuck)[3] == 0.0 and stage_robot.swing_shares(bends, bends)[3] > 0.9
    assert stage_robot.swing_shares(goal + 80.0 * np.eye(10)[0], seized * 0.0 + 80.0 * np.eye(10)[0])[0] == 0.0       # stuck near its end, with the goal to both sides
    model = {j.get("name"): np.degrees([float(v) for v in j.get("range").split()]) for j in ET.parse(ROOT / "legs/duck.xml").iter("joint") if j.get("range")}
    assert np.allclose(stage_robot.LEG_ENDS_DEG.T, [model[n] for n in config.STUDY_LEGS], atol=0.1)
    step = np.zeros((250, 10))
    step[180:, 3] = 20.0                                 # the last second's one move, seen later
    assert stage_robot.swing_shares(step, np.roll(step, 15, axis=0) * (np.arange(250)[:, None] > 14))[3] > 0.9


def test_a_silent_leg_is_named_where_the_zeros_are_read(tmp_path):
    rig, _ = duck(tmp_path, 3)
    servo(rig, 12).mute = True
    with pytest.raises(stage.Stop, match=r"leg servos not answering: \[12\]") as stopped:
        stage_robot.off_zero(rig, np.zeros(10))
    assert "plug" in stopped.value.do


def test_a_silent_servo_is_named_where_a_moved_foot_is_tried(monkeypatch):
    hwi = SimpleNamespace(posture16=lambda: None, missing=[43])
    monkeypatch.setattr(stage_robot, "onto_floor", lambda *a: SimpleNamespace(controller=SimpleNamespace(hwi=hwi)))
    with pytest.raises(stage.Stop, match=r"servos not answering: \[43\]"):
        stage_robot.feet_moved(None, None)


def test_soles_too_far_off_on_the_second_spot_too_end_the_stage_there(tmp_path):
    rig, _, off = stage_5(tmp_path)
    patient(rig)
    rig.on_say["standing: the soles read apart by"] = lambda r: off.update(left_ankle=5.0)
    paused = []
    rig.hands.answers["nothing under either foot"] = lambda p: (paused.append(rig.controller.machine.paused), off.update(left_ankle=0.0))[1]
    walks, press = [], rig.hands.answers["press A on the gamepad and let it go"]

    def asked(person):
        walks.append(1)
        if len(walks) == 2:
            off.update(left_ankle=5.0)
        return press(person)
    rig.hands.answers["press A on the gamepad and let it go"] = asked
    assert take(rig, 5) == 1 and len(walks) == 2, tail(rig)
    assert "forward, slowly: before it" in rig.said[-1] and "Error" not in rig.said[-1], rig.said[-1]
    assert paused == [True]                                                 # nobody lifts a robot whose policy runs


def test_stage_5_reaches_to_the_first_three_places_that_the_program_offers(tmp_path):
    """The tests name one place, to be quick. A real robot is given none."""
    rig, _, _ = stage_5(tmp_path)
    rig.targets = None
    assert take(rig, 5) == 0, tail(rig)
    offered = [str(t) for t in rig.controller.machine.targets[:3]]
    assert len(offered) == 3 and all(any(f"walking {n}: " in t for t in rig.said) for n in offered), (offered, tail(rig))


def test_after_each_pickup_the_hand_is_told_that_the_jaw_closes_and_the_readings_are_kept(tmp_path):
    rig, _ = duck(tmp_path, 6)
    rig.pickups = 2
    assert take(rig, 6) == 0, tail(rig)
    asked = [q for q in rig.hands.asked if "Take hold of the cube" in q or "your hand out of the jaw: the jaw closes" in q]
    assert len(asked) == 2 * rig.pickups and all("the jaw closes" in q for q in asked[1::2]), asked
    assert all(next(rig.folder.glob(f"pickup_{n}.jsonl*")).stat().st_size for n in (1, 2))


def test_the_gamepad_is_kept_awake_no_oftener_than_it_needs(tmp_path, monkeypatch):
    monkeypatch.setattr(stage_robot, "PAD_AWAKE_S", 45.0)
    rig, _ = duck(tmp_path, 3, targets=tuple(list(LOADED[0]["study"].targets)[:7]))
    asked = []
    rig.hands.answers["Press LB on the gamepad"] = lambda p: asked.append(rig.clock())
    take(rig, 3, "study")
    assert len(asked) >= 2 and np.diff(asked).min() > 45.0, asked


# ------------------------------------------------------------------ stage 2: a step of one joint, read as figures
@pytest.mark.parametrize("positions, why", [
    ([100.0] * 5, "five readings of the way out are no shape"),
    ([0.0] * 3 + [3.0] * 30, "a joint that hardly moved has no time to rise, and none is not a short one"),
    ([0.0] * 40, "nor has one that did not move"),
])
def test_a_step_without_a_shape_gives_no_figures(positions, why):
    """No figure is no pass: a limit is failed by what is not a number."""
    from soduck.stage_arm import shape
    samples = [{"goal": 100, "position": p, "t": 0.02 * k} for k, p in enumerate(positions)]
    assert all(math.isnan(figure) for figure in shape({"start": 0, "goal": 100, "samples": samples})), why


def test_a_step_with_a_shape_gives_its_three_figures():
    from soduck.stage_arm import shape
    positions = [0.0, 20.0, 50.0, 80.0, 95.0, 104.5] + [95.0] * 30
    samples = [{"goal": 100, "position": p, "t": 0.02 * k} for k, p in enumerate(positions)]
    rise, over, rest = shape({"start": 0, "goal": 100, "samples": samples + [{"goal": 0, "position": 0.0, "t": 9.0}]})
    assert (rise, over, rest) == (pytest.approx(0.06), pytest.approx(10.0), pytest.approx(5 * 360 / 4096))


# ------------------------------------------------------------------ the gamepad in stage 1, and a stop that itself goes wrong
def a_clock():
    now = [0.0]
    return {"clock": lambda: now[0], "wait": lambda s: now.__setitem__(0, now[0] + s)}


@pytest.mark.parametrize("held, pad", [("let go", ([0.0], [], [])), ("gone", None)])
def test_a_stick_let_go_ends_the_look_at_how_often_the_gamepad_reports(held, pad):
    from soduck import stage_pi
    samples = [([0.5 + 0.01 * k], [], []) for k in range(20)] + [pad] * 50
    rig = SimpleNamespace(**a_clock())
    with pytest.raises(stage.Stop, match="the stick was let go"):
        stage_pi.changes(rig, SimpleNamespace(read=lambda: samples.pop(0)), 1.0, lambda now: now[0][0] > 0.4)


def test_a_gamepad_that_goes_while_its_controls_are_learnt_is_named(tmp_path):
    from soduck import stage_pi
    rest = ([0.0] * 6, [False] * 12, [(0, 0)])
    samples = [rest] * 5
    rig = SimpleNamespace(**a_clock(), say=lambda text: None, record=tmp_path, devices={"pad": SimpleNamespace(read=lambda: samples.pop(0) if samples else None)})
    with pytest.raises(stage.Stop, match="the gamepad went away") as stopped:
        stage_pi.pad_map(rig, stage.Sheet(rig.say))
    assert "Switch the gamepad on" in stopped.value.do


def test_a_stop_whose_last_acts_fail_still_says_what_to_do(tmp_path):
    """The stand and the recording each break while the stage ends. The arm is held, so the hand is told, and the stop keeps its own words."""
    def breaks(*args):
        raise RuntimeError("the port is gone")

    def step(rig, sheet):
        rig.held = SimpleNamespace(powered=True, stand_still=breaks, close=breaks, controller=None, rows=[])
        raise stage.Stop("the shoulder slipped", "Tighten its horn's screw")
    said = []
    rig = stage.Rig(port="none", config=tmp_path / "duck_config.json", record=tmp_path / "record", say=said.append, **a_clock())
    assert stage.run(1, (stage.Step("one", "One", step),), rig) == 1
    last = "\n".join(said)
    assert "the walk was not brought to a stand (RuntimeError: the port is gone)" in last and "the recording was not saved (the port is gone)" in last
    assert "STOP: stage 1, the shoulder slipped\nWhat to do: Tighten its horn's screw." in last


# ------------------------------------------------------------------ the loop rests while a file is written
@pytest.mark.parametrize("off_place", [False, True])
def test_the_reach_after_the_walks_does_not_ask_before_the_robot_was_seen_to_stand(tmp_path, monkeypatch, off_place):
    """Half a second of readings says that it stands. A recording takes the Pi a second or more to save, the loop at rest, and Enter can
    come at once. The arm was refused then, three times, and the stage ended with a hip blamed and stage 3 taken back (found by the real clock)."""
    rig, _, off = stage_5(tmp_path)

    def slow(name, seconds):
        act = getattr(stage_robot, name)
        monkeypatch.setattr(stage_robot, name, lambda r, *a: (rig.pass_time(seconds), act(r, *a))[1])
    slow("save_rows", 2.0)
    slow("keep_untwist", 0.6)
    if off_place:                                        # so that it is set down anew, and then takes a step or two
        rig.on_say["forward, slowly: walked"] = lambda r: off.update(left_hip_roll=5.0)
        rig.on_say["forward: walked"] = lambda r: off.update(left_hip_roll=0.0)
    else:
        rig.hands.answers["Now the arm reaches to three places"] = lambda p: rig.pass_time(1.0)
    assert take(rig, 5) == 0, tail(rig)


@pytest.mark.parametrize("times", [1, 2])
def test_a_robot_that_does_not_come_to_a_stand_before_the_reach_is_set_down_once_and_no_hip_is_blamed(tmp_path, monkeypatch, times):
    rig, _, _ = stage_5(tmp_path)
    looks, anew = stage_robot.seen_to_stand, stage_robot.stand_anew

    def restless(rig, sheet, drive, **more):
        with monkeypatch.context() as patch:
            patch.setattr(drive.controller.still, "_stands", lambda *a: False)

            def set_down(*a):
                if times == 1:
                    patch.undo()
                return anew(*a)
            patch.setattr(stage_robot, "stand_anew", set_down)
            return looks(rig, sheet, drive, **more)
    monkeypatch.setattr(stage_robot, "seen_to_stand", restless)
    assert take(rig, 5) == (times > 1), tail(rig)
    assert rig.progress.passed(3) and sum("does not stand still. Set it down" in p for p in rig.hands.asked) == 1
    assert ("does not stand still, so the arm may not set off" in tail(rig)) == (times > 1), tail(rig)


def test_a_foot_switch_that_stays_open_after_the_robot_was_set_down_is_named(tmp_path, monkeypatch):
    rig, _, _ = stage_5(tmp_path)
    looks, anew = stage_robot.seen_to_stand, stage_robot.stand_anew

    def restless(rig, sheet, drive, **more):
        with monkeypatch.context() as patch:
            patch.setattr(drive.controller.still, "_stands", lambda *a: False)

            def set_down(*a):
                patch.undo()
                rig.body.feet = (True, False)
                drive.controller.feet = lambda: (True, False)
                return anew(*a)
            patch.setattr(stage_robot, "stand_anew", set_down)
            return looks(rig, sheet, drive, **more)
    monkeypatch.setattr(stage_robot, "seen_to_stand", restless)
    assert take(rig, 5) == 1
    assert "does not stand still, so the arm" not in tail(rig) and "foot switch" in tail(rig), tail(rig)


def test_who_set_the_robot_down_again_is_told_to_stay_clear_before_the_arm_sets_off(tmp_path):
    rig, _, off = stage_5(tmp_path)
    rig.on_say["forward, slowly: walked"] = lambda r: off.update(left_hip_roll=5.0)
    rig.on_say["forward: walked"] = lambda r: off.update(left_hip_roll=0.0)
    assert take(rig, 5) == 0, tail(rig)
    asked = [t for t in rig.hands.asked if "set it down half a step on" in t or "Now the arm reaches" in t]
    assert len(asked) >= 3 and all("Stay clear" in b for a, b in zip(asked, asked[1:]) if "half a step" in a), asked


# ------------------------------------------------------------------ the servo board, as the stage itself opens it
@pytest.mark.parametrize("fault, why, do", [("none plugged in", "no servo board", "Check the servo board's USB plug"),
                                            ("taken", "the servo board does not open at /dev/x (busy)", "no other program uses it")])
def test_a_servo_board_that_does_not_open_is_a_stop_that_says_so(tmp_path, monkeypatch, fault, why, do):
    from soduck import bus, stage

    def broken(error):
        def run(*_):
            raise error
        return run
    rig = stage.Rig(record=tmp_path)
    monkeypatch.setattr(bus, "find_port", broken(ValueError("no servo board")) if fault == "none plugged in" else lambda: "/dev/x")
    monkeypatch.setattr(bus, "open_serial", broken(OSError("busy")))
    with pytest.raises(stage.Stop) as told:
        rig.bus()
    assert why in str(told.value) and do in told.value.do and rig._bus is None


def test_the_policys_time_is_that_of_the_policy(tmp_path):
    """Stage 1 holds the Pi's turn against its limit with this: an empty clock let every Pi through."""
    ran = []
    ms = stage.Rig(record=tmp_path).infer_ms(lambda: (ran.append(1), time.sleep(0.002)), times=9)
    assert len(ran) == 9 and ms >= 2.0


def test_a_path_that_the_guard_refuses_is_not_one_of_the_arms_stage():
    """The arm folded into its own foot halfway, both ends fine."""
    from soduck import stage_arm
    arm, hub = armlib.load_arm(), LOADED[0]["study"].hub
    away = hub[10:].copy()
    away[config.ARM.index("shoulder_pitch")], away[config.ARM.index("forearm_pitch")] = np.radians(100.0), np.radians(100.0)
    assert stage_arm.checked(arm, [hub[10:]] * 3, hub[:10])
    assert not stage_arm.checked(arm, [hub[10:], away, hub[10:]], hub[:10])


@pytest.mark.parametrize("number", [3, 4])
def test_the_walking_script_opens_the_servo_board_after_the_stage_let_go_of_it(tmp_path, monkeypatch, number):
    """Two programs' answers on one line: each would read the other's. And on its stand, in stage 3, the robot goes through the reaches as well that stage 4 has left out."""
    from soduck import policy, walk
    order = []

    class Walk:
        def __init__(self, *_, soduck, **__):
            order.append("opened")
            assert soduck["every_reach"] is (number == 3)
            self.hwi, self.controller = SimpleNamespace(bus="the script's"), None

        def __getattr__(self, name):
            return lambda *_: None
    monkeypatch.setattr(walk, "upstream_rlwalk", lambda scripts: Walk)
    monkeypatch.setattr(policy, "load", lambda path: None)
    monkeypatch.setattr(policy, "load_cleared", lambda path, contract: None)
    monkeypatch.chdir(tmp_path)
    rig = stage.Rig(record=tmp_path)
    rig.stage = number
    rig.scripts, rig.policy, rig.config, rig.port = tmp_path, tmp_path, tmp_path, "a port"
    rig._bus = SimpleNamespace(port=SimpleNamespace(close=lambda: order.append("closed")))
    stage_robot.live(rig, SimpleNamespace(say=None))
    assert order == ["closed", "opened"] and rig._bus == "the script's"


def test_one_servo_of_the_legs_with_a_weak_supply_is_seen_in_a_walk():
    """A volt less at one servo moves the legs' mean by a tenth."""
    def fed(servo, less):
        volts = dict.fromkeys(config.ALL_IDS.values(), 7.4) | {servo: 7.4 - less}
        return [r | {"voltage_by_id": volts} for r in a_walk([0.0, 0.0, 0.0, 0.0, 0.0, 9.81])]
    judge(fed(24, 0.75))
    for servo in (24, 13):
        with pytest.raises(stage.Stop, match=f"servo {servo}, or one behind it, reads lower than its twin in the other leg by") as stop:
            judge(fed(servo, 0.85))
        assert "the one before it" in stop.value.do
    rows = fed(20, 0.0)                                  # a weak plug before the second servo of the leg: all behind it lose as much, and the last reads the lowest by a step
    rows = [r | {"voltage_by_id": r["voltage_by_id"] | {21: 6.5, 22: 6.4, 23: 6.5, 24: 6.3}} for r in rows]
    with pytest.raises(stage.Stop, match="servo 21, or one behind it"):
        judge(rows)


def test_a_leg_servo_warmer_than_its_twin_is_said():
    for warm, said in ((41, False), (42, True)):
        rows = [r | {"temperature": dict.fromkeys(config.ALL_IDS.values(), 30) | {13: warm}} for r in a_walk([0.0, 0.0, 0.0, 0.0, 0.0, 9.81])]
        sheet = stage.Sheet(lambda text: None)
        stage_robot.asked_twice(sheet, rows, "forward")
        assert any("servo 13 is warmer than its twin" in r["name"] for r in sheet.rows) == said


def test_answers_lost_from_every_servo_send_to_the_board_and_not_to_a_plug():
    ids = list(config.ALL_IDS.values())
    for asked, do in (([(ids[k % 17],) for k in range(100)], stage.NOISE), ([(23,)] * 100, stage.PLUGS), ([(ids[k * 5 % 17],) for k in range(6)], stage.NOISE),
                      ([(20 + k % 5,) for k in range(100)], stage.PLUGS), ([(23,) if k % 5 < 2 else (ids[k % 17],) for k in range(170)], stage.PLUGS)):
        rows = [{"asked_again": a, "temperature": dict.fromkeys(ids, 30)} for a in asked]
        with pytest.raises(stage.Stop, match="had to be asked for twice") as stop:
            stage_robot.asked_twice(stage.Sheet(lambda text: None), rows, "forward")
        assert stop.value.do == do


def standing(feet):
    drive_arm = armlib.load_arm()
    hub = list(LOADED[0]["study"].hub)
    up = stage_robot.settling.up_in_trunk(drive_arm, np.asarray(hub[:10], float))
    return drive_arm, [{"feet": f, "imu": [0.0, 0.0, 0.0, *(9.81 * up)], "present": hub} for f in feet]


@pytest.mark.parametrize("foot", ["left", "right"])
def test_a_dead_foot_switch_is_told_from_a_foot_in_the_air(foot):
    k = ("left", "right").index(foot)
    shut, gone = (True, True), tuple(n != k for n in (0, 1))
    arm, rows = standing([shut] * 20 + [gone] * 300)
    with pytest.raises(stage.Stop, match=f"the {foot} foot's switch open for: 6.00 s") as stop:
        stage_robot.floor_check(stage.Sheet(lambda text: None), rows, True, None, "study 20", arm)
    assert stop.value.do == stage_robot.SWITCH_OPEN and "body" in stage.sent_to(stop.value)
    for n, what in ((149, None), (151, "switch open for: 3.02")):
        arm, some = standing([shut] * 20 + [gone] * n)
        with pytest.raises(stage.Stop, match=what or "a sole off the floor for") as stop:
            stage_robot.floor_check(stage.Sheet(lambda text: None), some, True, None, "study 20", arm)
    # the trunk went over with it: a foot in the air. Both open: no switch. Closed again after nine seconds: a sole that pressed lightly
    for rad in (0.3, math.radians(2.5)):
        over = [r | {"imu": [0.0, 0.0, 0.0, *(watches.turned([0, 0, 1], [0, math.sin(rad), math.cos(rad)], r["imu"][3:6]) if n > 150 else r["imu"][3:6])]} for n, r in enumerate(rows)]
        with pytest.raises(stage.Stop, match="a sole off the floor for") as stop:
            stage_robot.floor_check(stage.Sheet(lambda text: None), over, True, None, "study 20", arm)
        assert stop.value.do == stage_robot.SOLES_FLAT
    arm, both = standing([shut] * 20 + [(False, False)] * 300)
    with pytest.raises(stage.Stop, match="a sole off the floor for"):
        stage_robot.floor_check(stage.Sheet(lambda text: None), both, True, None, "study 20", arm)
    arm, light = standing([shut] * 20 + [gone] * 450 + [shut] * 20)
    stage_robot.floor_check(stage.Sheet(lambda text: None), light, True, None, "study 20", arm)


def test_a_foot_switch_that_flickers_is_said_and_stops_nothing():
    for times, said in ((19, False), (20, True)):
        arm, rows = standing([(k % 10 != 5 or k // 10 >= times, True) for k in range(400)])
        for foot, some in (("left", rows), ("right", [r | {"feet": r["feet"][::-1]} for r in rows])):
            sheet = stage.Sheet(lambda text: None)
            stage_robot.floor_check(sheet, some, True, None, "study 20", arm)
            assert any(f"the {foot} foot's switch opened for one cycle" in r["name"] for r in sheet.rows) == said
