"""The walking script (soduck.walk), the fork it needs (tools/make_fork.py) and the latency tool.

Two tests run upstream's own walking script at c1876c5. They need a clone of upstream's runtime,
named by SODUCK_UPSTREAM_RUNTIME (CI clones it); without one they are skipped. Upstream's hardware
libraries are replaced by stand-ins, and its policy by a small linear one (no onnxruntime needed).
"""

import io
import json
import math
import os
import pickle
import subprocess
import sys
import types

import numpy as np
import pytest

from conftest import ROBOT

sys.path.insert(0, str(ROBOT / "tools"))
import latency  # noqa: E402
import make_fork  # noqa: E402

UPSTREAM = os.environ.get("SODUCK_UPSTREAM_RUNTIME")
needs_upstream = pytest.mark.skipif(not UPSTREAM, reason="SODUCK_UPSTREAM_RUNTIME names no clone of upstream's runtime")
POLICY_JOINTS = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle", "neck_pitch", "head_pitch",
                 "head_yaw", "head_roll", "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
OBS_SIZE = 101                    # upstream's observation at c1876c5 (DESIGN 7.5)


def git(*args, cwd=None):
    return subprocess.run(["git", *args], cwd=cwd, check=True, capture_output=True, text=True).stdout


def checkout(tmp_path, name, fork=False):
    """A clone of upstream's runtime at c1876c5, or the fork made from it by make_fork."""
    path = tmp_path / name
    git("clone", "--quiet", UPSTREAM, str(path))
    git("config", "user.name", "test", cwd=path)
    git("config", "user.email", "test@example.invalid", cwd=path)
    if fork:
        make_fork.make_fork(path)
    else:
        git("switch", "--quiet", "--detach", make_fork.BASE, cwd=path)
    return path


def duck_config(path, offsets=True, **extra):
    offsets = {n: 0.0 for n in POLICY_JOINTS} | ({"left_knee": 0.05, "right_ankle": -0.02} if offsets else {})
    path.write_text(json.dumps({"joints_offsets": offsets, "start_paused": True, "expression_features": {}} | extra))
    return path


# ------------------------------------------------------------------ the latency tool
def recording(delay_cycles, n=600, seed=3):
    """Rows as the controller records them: goals sent each cycle, angles read that lag them by delay_cycles."""
    rng = np.random.default_rng(seed)
    sent = np.cumsum(rng.normal(0, 0.01, (n, 16)), axis=0)
    rows = []
    for k in range(n):
        source = k - 1 - delay_cycles                    # the goal in force at read k is the one sent at k - 1
        present = sent[max(source, 0)]
        rows.append({"t": k * 0.02, "present": present.tolist(), "legs": sent[k, :10].tolist(), "arm": sent[k, 10:].tolist(),
                     "policy": True, "bus_s": 0.0026, "cycle_s": 0.004 + (0.03 if k == 100 else 0.0)})
    return rows


@pytest.mark.parametrize("delay_cycles", [0, 3])
def test_latency_finds_the_delay_of_every_joint(delay_cycles):
    result = latency.analyse(recording(delay_cycles))
    assert len(result["joints"]) == 16
    for name, j in result["joints"].items():
        assert j["delay_ms"] == pytest.approx(20 * delay_cycles, abs=2), name
        assert j["rms_deg"] < 1e-6 and not j["at_max_lag"]
    assert result["timing"]["cycle_ms"]["over_period"] == 1 and result["timing"]["bus_ms"]["median"] == pytest.approx(2.6)


def test_latency_reads_a_recording_of_the_program_on_the_simulated_bus(tmp_path):
    from soduck import cli
    from test_program import motions_file
    args = cli.parser().parse_args(["run", "--sim", "--no-pad", "--motions", str(motions_file(tmp_path)),
                                    "--record", str(tmp_path / "rec.jsonl")])
    assert cli.cmd_run(args, lambda s: None, io.StringIO("start\nunpark\n"), max_cycles=300) == 0
    rows = latency.load(tmp_path / "rec.jsonl")
    assert rows[-1]["load"] and rows[-1]["temperature"] and rows[-1]["voltage"] > 6
    result = latency.analyse(rows)
    arm = [n for n in result["joints"] if n in latency.JOINTS[10:]]
    assert arm, result
    for name in arm:                                     # the simulated servo follows at its speed: a short lag
        assert 0 <= result["joints"][name]["delay_cycles"] < 10


# ------------------------------------------------------------------ the fork
def test_the_live_run_takes_the_files_feet_tolerance_and_refuses_a_file_without_one(tmp_path):
    from soduck import walk
    from soduck.bus import Bus
    from soduck.hwi import HWI
    from soduck import config
    from soduck.simbus import duck
    from test_program import motions_file
    walker = types.SimpleNamespace(hwi=HWI(bus=Bus(duck(list(config.ALL_IDS.values())))), imu=None, feet_contacts=None)
    controller = walk.build_controller(walker, motions=motions_file(tmp_path), no_pad=True, terminal=types.SimpleNamespace())
    assert controller.feet_tolerance == {"walking": (3.0, 2.0)}          # the file's, not controller.FEET_TOLERANCE
    unchecked = motions_file(tmp_path)
    data = json.loads(unchecked.read_text(encoding="utf-8"))
    del data["sets"]["walking"]["feet_tolerance"]
    unchecked.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(SystemExit, match="no feet tolerance for walking"):
        walk.build_controller(walker, motions=unchecked, no_pad=True, terminal=types.SimpleNamespace())


def test_make_fork_adds_one_file_and_changes_nothing_of_upstreams(tmp_path):
    clone = tmp_path / "runtime"
    (clone / "scripts").mkdir(parents=True)
    (clone / "scripts" / "v2_rl_walk_mujoco.py").write_text("# upstream's\n")
    git("init", "--quiet", str(clone))
    git("config", "user.name", "test", cwd=clone)
    git("config", "user.email", "test@example.invalid", cwd=clone)
    git("add", ".", cwd=clone)
    git("commit", "--quiet", "-m", "upstream", cwd=clone)
    base = git("rev-parse", "--short", "HEAD", cwd=clone).strip()
    make_fork.make_fork(clone, base=base)
    assert git("diff", "--name-status", base, "soduck", cwd=clone).split() == ["A", "scripts/soduck_walk.py"]
    assert (clone / "scripts" / "soduck_walk.py").read_bytes() == (ROBOT / "fork" / "soduck_walk.py").read_bytes()
    with pytest.raises(SystemExit, match="exists already"):
        make_fork.make_fork(clone, base=base)
    (clone / "scripts" / "other.py").write_text("x\n")
    with pytest.raises(SystemExit, match="changes of its own"):
        make_fork.make_fork(clone, branch="again", base=base)
    with pytest.raises(SystemExit, match="does not have commit"):
        make_fork.make_fork(clone, branch="again2", base="c1876c5")


def test_the_launcher_refuses_a_walking_script_that_is_not_upstreams(tmp_path):
    from soduck import walk
    scripts = tmp_path / "scripts"
    scripts.mkdir()
    (scripts / walk.UPSTREAM_SCRIPT).write_text("print('not upstream')\n")
    with pytest.raises(RuntimeError, match="is not upstream's walking script"):
        walk.load_upstream(scripts)
    with pytest.raises(FileNotFoundError):
        walk.load_upstream(tmp_path)


@needs_upstream
def test_the_fork_gives_upstreams_leg_goals_and_the_training_contract_does_not(tmp_path):
    upstream, fork = checkout(tmp_path, "upstream"), checkout(tmp_path, "fork", fork=True)
    from soduck import walk
    assert walk.script_digest(upstream / "scripts" / walk.UPSTREAM_SCRIPT) == walk.UPSTREAM_SHA256
    rng = np.random.default_rng(11)
    np.save(tmp_path / "policy.npy", rng.normal(0, 0.4, (14, OBS_SIZE)))
    with open(tmp_path / "obs.pkl", "wb") as stream:
        pickle.dump([rng.normal(0, 0.5, OBS_SIZE) for _ in range(80)], stream)
    common = [sys.executable, str(ROBOT / "tools" / "compare_legs.py"), "--obs", str(tmp_path / "obs.pkl"),
              "--policy", str(tmp_path / "policy.npy"), "--duck-config", str(duck_config(tmp_path / "duck_config.json")),
              "--program", f"upstream={upstream}", "--program", f"fork={fork}", "--script-for", "fork=soduck_walk.py"]
    for extra in ([], ["--cutoff-frequency", "20"]):
        same = subprocess.run(common + extra, capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=300)
        assert same.returncode == 0 and "81 writes" in same.stdout and "fork: the same" in same.stdout, same.stdout + same.stderr
    other = subprocess.run(common + ["--contract-for", "fork=training"], capture_output=True, text=True,
                           stdin=subprocess.DEVNULL, timeout=300)
    assert other.returncode == 1 and "fork: DIFFERENT" in other.stdout, other.stdout + other.stderr


# ------------------------------------------------------------------ a live run of the walking script
class FakeImu:
    """Upstream's Imu: a changing reading, and the BNO055 registers of a healthy fusion."""

    def __init__(self, *args, **kwargs):
        self.n = 0
        self.imu = types.SimpleNamespace(_read_register=lambda register: {0x39: 5, 0x3A: 0}[register])

    def get_data(self):
        self.n += 1
        return {"gyro": np.array([0.01 * math.sin(self.n), 0.0, 0.0]), "accelero": np.array([0.0, 0.0, 9.81])}


class Hardware:
    def __init__(self, *args, **kwargs):
        pass

    def get(self):
        return np.array([True, True])

    def __getattr__(self, name):
        return lambda *args, **kwargs: None


class Clock:
    """The walking script's time: each sleep ends a cycle, moves the simulated servos and stops the run after `cycles`."""

    def __init__(self, port, cycles):
        self.now, self.port, self.cycles, self.count = 0.0, port, cycles, 0

    def time(self):
        return self.now

    monotonic = perf_counter = time

    def sleep(self, seconds):
        from soduck import config
        self.now += config.LOOP_S
        self.port.step(config.LOOP_S)
        self.count += 1
        if self.count >= self.cycles:
            raise KeyboardInterrupt


class Script:
    """Lines typed at given cycles."""

    def __init__(self, lines):
        self.lines, self.cycle = dict(lines), 0

    def pending(self):
        out = [self.lines[self.cycle]] if self.cycle in self.lines else []
        self.cycle += 1
        return out


def stand_ins(monkeypatch, upstream, feet=Hardware):
    """Upstream's runtime at `upstream` without its hardware: the IMU, the soles, the policy's runtime and the expression features."""
    stub = lambda name, **attributes: monkeypatch.setitem(sys.modules, name, types.SimpleNamespace(**attributes))  # noqa: E731
    stub("rustypot", feetech=Hardware)
    stub("mini_bdx_runtime.raw_imu", Imu=FakeImu)
    stub("mini_bdx_runtime.feet_contacts", FeetContacts=feet)
    stub("mini_bdx_runtime.onnx_infer", OnnxInfer=lambda path, **kw: types.SimpleNamespace(
        infer=lambda obs, w=np.load(path): np.tanh(w @ np.asarray(obs, float))))
    for name, cls in (("xbox_controller", "XBoxController"), ("eyes", "Eyes"), ("sounds", "Sounds"),
                      ("antennas", "Antennas"), ("projector", "Projector")):
        stub(f"mini_bdx_runtime.{name}", **{cls: Hardware})
    for name in [n for n in sys.modules if n == "mini_bdx_runtime" or n.startswith("mini_bdx_runtime.")]:
        if name.split(".")[-1] in ("duck_config", "rl_utils", "poly_reference_motion", "rustypot_position_hwi") or name == "mini_bdx_runtime":
            monkeypatch.delitem(sys.modules, name)
    monkeypatch.syspath_prepend(str(upstream / "mini_bdx_runtime"))
    monkeypatch.chdir(upstream / "scripts")


@needs_upstream
@pytest.mark.parametrize("writable", [True, False])
def test_a_live_run_starts_idle_walks_only_when_told_and_records_command_against_actual(tmp_path, monkeypatch,
                                                                                       writable):
    from test_bringup import calibration
    from soduck import bus as buslib
    from soduck import cli, config, library, walk
    from soduck import feetech as ft
    from test_program import motions_file
    upstream = checkout(tmp_path, "upstream")
    np.save(tmp_path / "policy.npy", np.random.default_rng(2).normal(0, 0.2, (14, OBS_SIZE)))
    stand_ins(monkeypatch, upstream)
    (upstream / "scripts" / "imu_calib_data.pkl").write_bytes(b"")     # the start checks look for the file only
    motions = motions_file(tmp_path)
    sets, _, _ = library.load(motions)
    port, _ = cli.sim_bus(sets, load=True)              # the program takes the arm's sag out, so the arm must have its weight
    monkeypatch.setattr(buslib, "open_serial", lambda *args, **kwargs: port)
    clock = Clock(port, cycles=260)
    monkeypatch.setattr(walk, "time", clock)
    monkeypatch.setattr(walk, "I2C_DEVICE", str(motions))               # any file that exists, for /dev/i2c-1
    typed = Script({2: "start", 5: "unpark", 120: "jaw open", 170: "walk", 175: "pause"})
    said = []
    rlwalk = walk.upstream_rlwalk(upstream / "scripts")
    saved = calibration()
    saved.update(arm_signs=config.ARM_SIGNS, arm_offsets=dict.fromkeys(config.ARM_IDS, 0.))
    del saved["joints_offsets"]
    walker = rlwalk(str(tmp_path / "policy.npy"),       # offsets: the comparison above; here the legs start at the hub
                    duck_config_path=str(duck_config(tmp_path / "duck_config.json", offsets=False, **saved)),
                    serial_port=str(motions),
                    soduck={"motions": motions, "no_pad": True, "terminal": typed, "say": said.append,
                            "clock": clock.monotonic, "record": str(tmp_path / "rec.jsonl"),
                            "hours": str(tmp_path / ("hours.json" if writable else "gone/hours.json"))})
    if not writable:                                                   # a count that cannot be written stops nothing
        from soduck import upkeep
        monkeypatch.setattr(upkeep, "SAVE_EVERY_S", 0.1)               # so the walk loop itself writes, and fails
    assert not port.servos[20].get("Torque_Enable")                    # nothing powered by starting the script
    walker.run()
    assert "IMU status: system status 5, system error 0" in said
    assert any(line.startswith("runtime: ") and "not the one" not in line for line in said)
    assert walker.controller.machine.mode == "walk"
    rows = latency.load(tmp_path / "rec.jsonl")
    walking = [r for r in rows if r["policy"]]
    assert walking and all(r["mode"] == "walk" for r in walking)
    assert all(len(r["current_raw"]) == len(r["voltage_by_id"]) == 17 for r in walking)
    assert not any(r["policy"] for r in rows[:170])                    # no leg goal from the policy before Walk
    last = walking[-1]["legs"]
    for k, name in enumerate(config.STUDY_LEGS):                       # the policy's goals reached the servos
        assert port.servos[config.LEG_IDS[name]].get("Goal_Position") == ft.rad_to_steps(last[k])
    assert rows[-1]["feet"] == [True, True] and len(rows[-1]["imu"]) == 6
    assert any(line.startswith("walked 0.0 h since the last inspection (no inspection recorded yet)") for line in said)
    if not writable:                                                   # said once, and the run went on to the end
        told = [line for line in said if "cannot be written" in line]
        assert len(told) == 1 and told[0].startswith("INSPECTION DUE: the count of hours walked")
        assert len(walking) > 3 and not (tmp_path / "gone").exists()   # the policy ran on after the first write
        return
    counted = json.loads((tmp_path / "hours.json").read_text())       # only the cycles the policy ran count
    times = [r["t"] for r in walking]
    assert counted["walked_s"] == pytest.approx(times[-1] - times[0], abs=0.03) and counted["walked_s"] > 0
    assert counted["fall"] is False and counted["inspections"] == []
