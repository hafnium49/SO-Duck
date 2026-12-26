"""Lines of the stage program that no other test reached, found by breaking each line once. Each test here fails without its line."""
import json
from types import SimpleNamespace

import numpy as np
import pytest

from soduck import config, stage, stage_robot
from test_stage_robot import duck, servo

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
    return [{"t": 0.02 * n, "policy": True, "imu": imu, "arm": [0.0] * 7, "present": present, "load": load} for n in range(60)]


def judge(rows):
    limits = dict.fromkeys(config.ALL_IDS.values(), 500)
    rig = SimpleNamespace(gate=GATE, held=SimpleNamespace(controller=SimpleNamespace(saturation=SimpleNamespace(torque_limits=limits))))
    stage_robot.judge_walk(rig, stage.Sheet(lambda text: None), rows, "forward")


def test_a_walk_without_one_imu_reading_is_no_level_walk():
    judge(a_walk([0.0, 0.0, 0.0, 0.0, 0.0, 9.81]))
    with pytest.raises(stage.Stop, match="forward: no IMU reading"):
        judge(a_walk(None))
    with pytest.raises(stage.Stop, match="forward: the policy did not run"):
        judge([r | {"policy": False} for r in a_walk(None)])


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
