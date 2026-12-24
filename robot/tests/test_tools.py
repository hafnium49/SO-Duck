"""The tools: the leg comparison on small runtimes in upstream's layout, and the static torques."""

import pickle
import subprocess
import sys

import numpy as np
import pytest

from conftest import ROBOT

NAMES = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle", "neck_pitch", "head_pitch",
         "head_yaw", "head_roll", "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
IDS = [20, 21, 22, 23, 24, 30, 31, 32, 33, 10, 11, 12, 13, 14]

DUCK_CONFIG = '''
import json
class DuckConfig:
    def __init__(self, config_json_path=None, ignore_default=False):
        self.json_config = json.load(open(config_json_path)) if config_json_path else {}
        self.start_paused = self.json_config.get("start_paused", False)
        self.joints_offset = self.json_config.get("joints_offsets", {})
'''
ONNX = '''
import numpy as np
class OnnxInfer:
    def __init__(self, path, input_name="obs", awd=False):
        self.w = np.load(path)
    def infer(self, obs):
        return np.tanh(self.w @ np.asarray(obs))
'''
HWI_SOURCE = '''
import numpy as np
import rustypot
class HWI:
    def __init__(self, duck_config, usb_port="/dev/ttyACM0"):
        self.joints = dict(zip({names!r}, {ids!r}))
        self.init_pos = {init!r}
        self.offsets = {{n: duck_config.joints_offset.get(n, 0.0) for n in self.joints}}
        self.io = rustypot.feetech(usb_port, 1000000)
    def turn_on(self):
        self.set_position_all(self.init_pos)
    def set_position_all(self, positions):
        self.io.write_goal_position([self.joints[j] for j in positions], [p + self.offsets[j] for j, p in positions.items()])
    def get_present_positions(self, ignore=[]):
        return np.zeros(14)
    def get_present_velocities(self, ignore=[]):
        return np.zeros(14)
'''
SCRIPT = '''
import pickle
import time
import numpy as np
from {hwi_module} import HWI
from mini_bdx_runtime.onnx_infer import OnnxInfer
from mini_bdx_runtime.raw_imu import Imu
from mini_bdx_runtime.duck_config import DuckConfig

class RLWalk:
    def __init__(self, onnx_model_path, duck_config_path="", action_scale=0.25, control_freq=50, commands=False,
                 replay_obs=None, cutoff_frequency=None):
        self.duck_config = DuckConfig(config_json_path=duck_config_path)
        self.policy = OnnxInfer(onnx_model_path, awd=True)
        self.replay_obs = pickle.load(open(replay_obs, "rb"))
        self.hwi = HWI(self.duck_config, "/dev/ttyACM0")
        self.hwi.turn_on()
        time.sleep(2)
        self.imu = Imu()
        self.action_scale = action_scale
        self.init_pos = np.array(list(self.hwi.init_pos.values()))
        self.paused = self.duck_config.start_paused

    def run(self):
        i = 0
        while True:
            if self.paused:
                time.sleep(0.1)
                continue
            self.imu.get_data()
            if i >= len(self.replay_obs):
                print("BREAKING ")
                break
            targets = self.init_pos + self.policy.infer(self.replay_obs[i]) * self.action_scale
            self.hwi.set_position_all(dict(zip({names!r}, targets)))
            i += 1
        print("TURNING OFF")
'''


def runtime(root, init, hwi_module="mini_bdx_runtime.rustypot_position_hwi"):
    package = root / "mini_bdx_runtime" / "mini_bdx_runtime"
    package.mkdir(parents=True)
    (package / "__init__.py").write_text("")
    (package / "duck_config.py").write_text(DUCK_CONFIG)
    (package / "onnx_infer.py").write_text(ONNX)
    (package / "rustypot_position_hwi.py").write_text(HWI_SOURCE.format(names=NAMES, ids=IDS, init=init))
    (root / "scripts").mkdir()
    (root / "scripts" / "v2_rl_walk_mujoco.py").write_text(SCRIPT.format(hwi_module=hwi_module, names=NAMES))
    return root


def test_compare_legs_finds_the_same_goals_and_a_changed_initial_posture(tmp_path):
    rng = np.random.default_rng(5)
    np.save(tmp_path / "policy.npy", rng.normal(0, 0.3, (14, 20)))
    with open(tmp_path / "obs.pkl", "wb") as stream:
        pickle.dump([rng.normal(0, 1, 20) for _ in range(30)], stream)
    (tmp_path / "duck_config.json").write_text('{"joints_offsets": {"left_knee": 0.05}, "start_paused": true}')
    init = {n: v for n, v in zip(NAMES, [0.002, 0.053, -0.63, 1.368, -0.784, 0, 0, 0, 0,
                                         -0.003, -0.065, 0.635, 1.379, -0.796])}
    seller = runtime(tmp_path / "seller", init)
    upstream = runtime(tmp_path / "upstream", init)
    changed = runtime(tmp_path / "changed", init | {"left_knee": init["left_knee"] + 0.01})
    fork = runtime(tmp_path / "fork", init, hwi_module="soduck.hwi")
    common = [sys.executable, str(ROBOT / "tools" / "compare_legs.py"), "--obs", str(tmp_path / "obs.pkl"),
              "--policy", str(tmp_path / "policy.npy"), "--duck-config", str(tmp_path / "duck_config.json")]
    same = subprocess.run(common + ["--program", f"seller={seller}", "--program", f"upstream={upstream}",
                                    "--program", f"fork={fork}"], capture_output=True, text=True)
    assert same.returncode == 0, same.stdout + same.stderr
    assert "31 writes" in same.stdout and same.stdout.count("the same") == 2
    other = subprocess.run(common + ["--program", f"seller={seller}", "--program", f"changed={changed}"],
                           capture_output=True, text=True)
    assert other.returncode == 1 and "changed: DIFFERENT" in other.stdout
    assert "servo 23: largest difference 0.010000" in other.stdout


def test_static_torque_of_the_shoulder_pitch_is_the_guards():
    sys.path.insert(0, str(ROBOT / "tools"))
    import torque_limits
    from soduck import arm as armlib
    arm = armlib.load_arm()
    for name, q in torque_limits.postures(arm)[:20]:
        arm.set_stance(q[:10])
        _, empty, loaded = arm.balance(*arm.fk(q[10:], 0.0))
        assert abs(torque_limits.static_torques(arm, q, 0.0)[1]) == pytest.approx(empty, abs=1e-9)
        assert abs(torque_limits.static_torques(arm, q, arm.payload)[1]) == pytest.approx(loaded, abs=1e-9)


def stored_result(quick=False):
    """A small search result in the form spikes/stored_motions/search.py writes."""
    from soduck import config
    line = lambda a, b, n=5: np.linspace(a, b, n).tolist()  # noqa: E731
    sets, hubs = {}, {}
    for k, stance in enumerate(("study", "walking")):
        hub = np.r_[np.full(10, 0.1 * k), 0.1, 0.2, -0.3, 0.0, 0.1, 0.2]
        park, target = hub.copy(), hub.copy()
        park[10], target[11] = -0.5, 0.6
        hubs[stance] = hub
        sets[stance] = {
            "legs": hub[:10].tolist(), "hub": hub.tolist(), "hub_jaw": [0.0, 1.71], "park": park.tolist(),
            "park_motion": {"postures": line(hub, park), "via": "direct", "end_jaw": [0.0, 0.2], "margin_mm": 5.0},
            "as_stored": 85 if stance == "study" else 0,
            "motions": {"03": {"postures": line(hub, target), "via": "direct", "end_jaw": [0.0, 0.35], "margin_mm": 9.0}},
            "without_path": {"64": "no posture passes"}, "covered": [3],
            "tolerance": [{"mm": 1.0, "deg": 0.5, "failing": []}, {"mm": 2.0, "deg": 1.0, "failing": []},
                          {"mm": 3.0, "deg": 2.0, "failing": ["03"]}, {"mm": 5.0, "deg": 3.0, "failing": []}],
        }
    sets["study"]["motions"]["pickup"] = {"postures": line(hubs["study"], hubs["study"] + 0.2, 4),
                                          "jaw_path": [0.0, 1.0, 1.0, 0.06], "back_jaw": 0.06, "via": "direct",
                                          "margin_mm": 20.0}
    return {"columns": [n + "_rad" for n in config.JOINTS_16], "sets": sets, "quick": quick,
            "restance": {"study>walking": line(hubs["study"], hubs["walking"])},
            "sources": {"hollow/targets.csv": "0" * 64}, "carry": "fold_waypoint", "walking_legs_from": "init_pos"}


def test_the_export_writes_what_the_program_loads(tmp_path):
    sys.path.insert(0, str(ROBOT / "tools"))
    import json
    import export_motions
    from soduck import library
    path = tmp_path / "motions.json"
    path.write_text(json.dumps(export_motions.export(stored_result())), encoding="utf-8")
    sets, restance, data = library.load(path)
    assert sets["walking"].targets == ["03"] and sets["study"].targets == ["03", "pickup"]
    reach = sets["walking"].library["hub_to_03"]
    assert reach.jaw == (0.0, 0.0) and reach.start_jaw == (0.0, 0.0) and reach.end_jaw == (0.0, 0.35)
    assert sets["study"].library["hub_to_park"].end_jaw == (0.0, 0.0)      # closed on the pad
    pickup = sets["study"].library["hub_to_pickup"]
    assert pickup.start_jaw == (0.0, 0.0) and pickup.end_jaw == (0.06, 0.06)
    assert np.allclose(pickup.way_back().jaw_path, 0.06)        # the way back holds the jaw as the search checked it
    assert library.feet_tolerance(data) == {"study": (2.0, 1.0), "walking": (2.0, 1.0)}   # the last level before a failure
    assert ("walking", "study") in restance and data["sets"]["study"]["without_path"] == {"64": "no posture passes"}
    assert data["restance"]["study>walking"]["jaw"] == [0.0, 0.0]          # the hubs are joined with the jaw closed
    assert data["sets"]["study"]["as_stored"] == 85 and data["sets"]["walking"]["as_stored"] is None   # the study's count is its stance's
    with pytest.raises(SystemExit):
        export_motions.export(stored_result(quick=True))
    wrong = stored_result()
    wrong["columns"] = wrong["columns"][::-1]
    with pytest.raises(SystemExit):
        export_motions.export(wrong)


def test_the_export_refuses_a_stance_without_a_feet_tolerance_and_keeps_the_arm_inside_its_limits():
    sys.path.insert(0, str(ROBOT / "tools"))
    import export_motions
    from soduck import config
    none = stored_result()
    none["sets"]["walking"]["tolerance"][0]["failing"] = ["park"]         # the first level fails already
    with pytest.raises(SystemExit, match="walking: no feet tolerance"):
        export_motions.export(none)
    skipped = stored_result()
    skipped["sets"]["study"]["tolerance"] = []                             # search.py --no-tolerance
    with pytest.raises(SystemExit, match="study: no feet tolerance"):
        export_motions.export(skipped)
    low, high = config.arm_limits_rad()["forearm_pitch"]
    edge = stored_result()
    for row in edge["sets"]["study"]["motions"]["03"]["postures"]:
        row[12] = low                              # on the limit: five decimals would round it to outside
    edge["sets"]["study"]["motions"]["03"]["postures"][-1][12] = high
    rows = np.array(export_motions.export(edge)["sets"]["study"]["motions"]["hub_to_03"]["postures"])
    assert (rows[:, 12] >= low).all() and (rows[:, 12] <= high).all()
    assert abs(rows[0, 12] - low) <= 1e-5 and abs(rows[-1, 12] - high) <= 1e-5
    edge["sets"]["study"]["motions"]["03"]["postures"][0][12] = low - 0.001     # further out than rounding explains
    with pytest.raises(SystemExit, match="outside the program's limits"):
        export_motions.export(edge)


def test_the_saturation_figures_follow_the_servo_model_and_the_stored_postures():
    sys.path.insert(0, str(ROBOT / "tools"))
    import json
    import math
    import saturation
    # The motor model: holding 1 N m needs (1 + friction) * R / (kt V) of duty, and moving adds the back-EMF.
    assert saturation.duty(1.0, 0.0, 7.4) == pytest.approx((1 + saturation.friction(1.0)) * 2.7534 / (1.2753 * 7.4), rel=1e-3)
    assert saturation.duty(0.0, 1.0, 7.4) - saturation.duty(0.0, 0.0, 7.4) > 1.2753 / 7.4
    assert saturation.sim_share(saturation.STALL_NM) == pytest.approx(1.0)
    # The file is what the tool writes now, and no stored motion reaches the watch's share at the 6.6 V stop.
    data = json.loads(saturation.OUT.read_text(encoding="utf-8"))
    from soduck import arm as armlib
    arm = armlib.load_arm()
    rows = saturation.postures(arm)
    assert data["postures"] == len(rows)
    assert saturation.predict(arm, rows) == data["joints"]
    for joint, j in data["joints"].items():
        assert not j["postures_at_watch_share"] and j["headroom_moving_6v6"] > 0
        assert j["max_error_deg"] >= max(saturation.FLOOR_DEG, j["error_moving_deg"])
    assert data["joints"]["shoulder_pitch"]["error_held_deg"] > 5          # above stage 2's own 5 degrees: why the figures exist


def test_no_stored_motion_reaches_a_torque_limit_or_an_error_stop():
    sys.path.insert(0, str(ROBOT / "tools"))
    import json
    import saturation
    from soduck import arm as armlib
    arm = armlib.load_arm()
    rows = saturation.stored_motions(every=40)
    assert len({name.rpartition(", row")[0] for name, _ in rows}) > 100      # both stances' motions, and the way between
    found, over = saturation.check(arm, rows)
    assert over == [] and set(found) == set(saturation.config.ARM)
    # The check can fail: against a stop just under the prediction.
    figures = json.loads(saturation.OUT.read_text(encoding="utf-8"))["joints"]
    tight = {k: dict(v, max_error_deg=found[k]["error_moving_deg"]) for k, v in figures.items()}
    assert len(saturation.check(arm, rows, tight)[1]) == 6


def test_support_fit_reproduces_the_shipped_paths_only_for_its_search(tmp_path, monkeypatch):
    import json
    from soduck import library
    monkeypatch.syspath_prepend(str(ROBOT / "tools"))
    import export_motions

    with pytest.raises(SystemExit, match="another search"):    # else the reaches that tip the robot over would be back
        export_motions.refine(stored_result(), "0" * 64)
    stored = tmp_path / "stored.json"
    stored.write_text(json.dumps(stored_result()))
    command = [sys.executable, str(ROBOT / "tools/export_motions.py"), "--stored", str(stored), "--out", str(tmp_path / "new.json")]
    refused = subprocess.run(command, capture_output=True, text=True)
    assert refused.returncode != 0 and "another search" in refused.stderr and not (tmp_path / "new.json").exists()
    subprocess.run([*command, "--without-fit"], check=True)     # the first export of a new search, which fit_support.py starts from
    assert "support_fit.json" not in json.loads((tmp_path / "new.json").read_text())["source"]
    before = library.MOTIONS.read_bytes()
    onto_the_robot = subprocess.run([*command[:-2], "--without-fit"], capture_output=True, text=True)
    assert onto_the_robot.returncode != 0 and "say where it goes" in onto_the_robot.stderr and library.MOTIONS.read_bytes() == before
    output = tmp_path / "motions.json"
    subprocess.run([sys.executable, str(ROBOT / "tools/export_motions.py"), "--out", str(output)], check=True)
    assert output.read_text() == library.MOTIONS.read_text()


def test_stance_screen_is_named_and_fails_closed():
    from soduck import config, library
    from tools.check_stance import compare

    sets, _, data = library.load()
    pose = dict(zip(config.STUDY_LEGS, sets["walking"].hub[:10].tolist(), strict=True))
    result = compare(dict(reversed(pose.items())), sets, data)
    assert result["nominal"]["mm"] < 1e-6
    assert result["nominal"]["stance"] == result["zero_offset_grid"]["stance"] == "walking"
    for bad in ({}, pose | {"left_knee": float("nan")}, pose | {"head_roll": 0}, pose | {"left_knee": 42}):
        with pytest.raises(ValueError):
            compare(bad, sets, data)
