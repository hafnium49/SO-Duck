"""The walking script (soduck.walk), the fork it needs (tools/make_fork.py) and the latency tool.

Two tests run upstream's own walking script at c1876c5. They need a clone of upstream's runtime,
named by SODUCK_UPSTREAM_RUNTIME (CI clones it); without one they are skipped. Upstream's hardware
libraries are replaced by stand-ins, and its policy by a small linear one (no onnxruntime needed).
"""

import hashlib
import io
import json
import math
import os
import pathlib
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


def policy_files(path, contract=None, cleared=None):
    """The two files a live run wants beside a policy file: its contract and its clearance."""
    sha = hashlib.sha256(path.read_bytes()).hexdigest()
    contract = {"policy_sha256": sha, "source": "a test", "inputs": [["x", 2.0, -0.1], ["y", 3.0, 0.0], ["z", 4.0, -0.5], ["zero", 0.0, 0.0]],
                "frame": "trunk", "units": "m", "bodies": "mount and arm", "phase": "before the observation",
                "past_actions": "newest first", "target_speed_rad_s": 5.24} | (contract or {})
    cleared = {"policy_sha256": sha, "source": "a test", "x": [-0.15, 0.15], "y": [-0.2, 0.2], "yaw": [-1.0, 1.0],
               "fast_gait": True, "carry": "fold_waypoint", "trials": 1, "falls": 0} | (cleared or {})
    out = path.with_name(path.stem + ".contract.json"), path.with_name(path.stem + ".cleared.json")
    out[0].write_text(json.dumps(contract), encoding="utf-8")
    cleared = {"contract_sha256": hashlib.sha256(out[0].read_bytes()).hexdigest()} | cleared
    out[1].write_text(json.dumps(cleared), encoding="utf-8")
    return out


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
def test_the_fork_gives_upstreams_leg_goals_and_another_policys_contract_does_not(tmp_path):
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
    contract = policy_files(tmp_path / "policy.npy")[0]
    other = subprocess.run(common + ["--contract-for", f"fork={contract}"], capture_output=True, text=True,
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
        return {"gyro": 0.01 * np.sin(self.n + np.arange(3)), "accelero": np.array([0.0, 0.0, 9.81])}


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
        if self.count == self.cycles:                    # once, as a person does: the script then brings the robot to a stand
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


def live_upstream(tmp_path, monkeypatch, contract=None, cleared=None):
    """A checkout of upstream's runtime ready for a live run, with a small policy and its files in tmp_path."""
    upstream = checkout(tmp_path, "upstream")
    np.save(tmp_path / "policy.npy", np.random.default_rng(2).normal(0, 0.2, (14, OBS_SIZE)))
    policy_files(tmp_path / "policy.npy", contract, cleared)
    stand_ins(monkeypatch, upstream)
    (upstream / "scripts" / "imu_calib_data.pkl").write_bytes(b"")     # the start checks look for the file only
    return upstream


@needs_upstream
@pytest.mark.parametrize("writable", [True, False])
def test_a_live_run_starts_idle_walks_only_when_told_and_records_command_against_actual(tmp_path, monkeypatch,
                                                                                       writable):
    from test_bringup import calibration
    from soduck import bus as buslib
    from soduck import cli, config, library, walk
    from soduck import feetech as ft
    from test_program import motions_file
    upstream = live_upstream(tmp_path, monkeypatch)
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
    from soduck import upkeep
    monkeypatch.setattr(upkeep, "LOOK_EVERY_S", 0.5)
    monkeypatch.setattr(upkeep, "LOOK_FIRST_S", 0.5)
    if not writable:                                                   # a count that cannot be written stops nothing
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
    from mini_bdx_runtime.rl_utils import LowPassActionFilter
    walker.action_filter = walker.first_filter = LowPassActionFilter(50, cutoff_frequency=20)
    walker.restart_policy()                                            # with --cutoff_frequency: from the held goals, not from zero
    assert np.allclose(walker.action_filter.last_action, walker.motor_targets) and np.abs(walker.motor_targets).max() > 0.5
    last = walking[-1]["legs"]
    for k, name in enumerate(config.STUDY_LEGS):                       # the policy's goals reached the servos
        assert port.servos[config.LEG_IDS[name]].get("Goal_Position") == ft.rad_to_steps(last[k])
    assert rows[-1]["feet"] == [True, True] and len(rows[-1]["imu"]) == 6
    assert any(line.startswith("walked 0.0 h since the last inspection (no inspection recorded yet)") for line in said)
    looks = [line for line in said if "since the last look: let it stand" in line and "press the stop, and look at the mount" in line]
    assert len(looks) == int(sum(r["policy"] for r in rows) * 0.02 / 0.5) >= 1          # each time that long was walked
    assert sum(line.startswith("It has walked.") for line in said) == 1               # and at the run's end
    assert "Then the forearm link, at the paint lines" in next(line for line in said if line.startswith("It has walked."))
    if not writable:                                                   # said once, and the run went on to the end
        told = [line for line in said if "cannot be written" in line]
        assert len(told) == 1 and told[0].startswith("INSPECTION DUE: the count of hours walked")
        assert len(walking) > 3 and not (tmp_path / "gone").exists()   # the policy ran on after the first write
        return
    counted = json.loads((tmp_path / "hours.json").read_text())       # only the cycles the policy ran count
    times = [r["t"] for r in walking]
    assert counted["walked_s"] == pytest.approx(times[-1] - times[0], abs=0.03) and counted["walked_s"] > 0
    assert counted["fall"] is False and counted["inspections"] == []


def live_walker(tmp_path, monkeypatch, cycles, typed, imu=FakeImu, clock_class=Clock, **files):
    """A live run of upstream's script on the simulated bus, whose policy keeps what it is given and what it answers."""
    from test_bringup import calibration
    from soduck import bus as buslib
    from soduck import cli, config, library, walk
    from test_program import motions_file
    upstream = live_upstream(tmp_path, monkeypatch, **files)
    monkeypatch.setitem(sys.modules, "mini_bdx_runtime.raw_imu", types.SimpleNamespace(Imu=imu))
    (upstream / "scripts" / "imu_calib_data.pkl").write_bytes(b"")
    motions = motions_file(tmp_path)
    sets, _, _ = library.load(motions)
    port, _ = cli.sim_bus(sets, load=True)
    monkeypatch.setattr(buslib, "open_serial", lambda *args, **kwargs: port)
    clock = clock_class(port, cycles)
    monkeypatch.setattr(walk, "time", clock)
    monkeypatch.setattr(walk, "I2C_DEVICE", str(motions))
    rlwalk = walk.upstream_rlwalk(upstream / "scripts")
    saved = calibration()
    saved.update(arm_signs=config.ARM_SIGNS, arm_offsets=dict.fromkeys(config.ARM_IDS, 0.))
    del saved["joints_offsets"]
    said = []
    walker = rlwalk(str(tmp_path / "policy.npy"), duck_config_path=str(duck_config(tmp_path / "duck_config.json", offsets=False, **saved)),
                    serial_port=str(motions), soduck={"motions": motions, "no_pad": True, "terminal": Script(typed), "say": said.append,
                                                      "clock": clock.monotonic, "hours": str(tmp_path / "hours.json")})
    walker.seen = []
    infer = walker.policy.infer
    walker.policy = types.SimpleNamespace(infer=lambda obs: walker.seen.append((clock.count, np.array(obs), infer(obs))) or walker.seen[-1][2])
    return walker, said


START = {2: "start", 5: "unpark", 120: "jaw open", 170: "walk", 175: "pause"}


@needs_upstream
def test_the_head_inputs_reach_the_policy_and_no_goal(tmp_path, monkeypatch):
    walker, _ = live_walker(tmp_path, monkeypatch, 200, START)
    walker.run()
    from soduck.com import arm_centre
    row = [r for r in walker.controller.recorder.rows if r["policy"]][-1]      # the arm as it reads, sagging
    centre, _ = arm_centre(walker.controller.arm, row["present"][10:], row["jaw_read"], "mount and arm")
    init = np.array(walker.init_pos)
    told = np.array([obs[9:13] for _, obs, _ in walker.seen])
    assert np.allclose(told[-1], [2 * centre[0] - 0.1, 3 * centre[1], 4 * centre[2] - 0.5, 0], atol=2e-3)   # the contract's
    limit = 5.24 / 50
    for (_, before, action), (_, after, _) in zip(walker.seen, walker.seen[1:]):
        targets = after[83:97]                                       # upstream's motor_targets, as the policy is told them
        own = np.clip(init + 0.25 * action, before[83:97] - limit, before[83:97] + limit)
        assert np.allclose(targets, own, atol=1e-9)                  # its own goals, not the inputs added
        assert np.allclose(after[13 + 5:13 + 9], targets[5:9] - init[5:9], atol=1e-3)          # and the missing head is there
    steps = np.diff(np.array([obs[83:97] for _, obs, _ in walker.seen]), axis=0)
    assert np.abs(steps).max() <= limit + 1e-9
    assert np.allclose(walker.seen[0][1][99:101], [np.cos(2 * np.pi / 27), np.sin(2 * np.pi / 27)], atol=0.02)   # the phase first


@needs_upstream
def test_the_policy_looks_ahead_on_held_legs_and_nothing_is_sent(tmp_path, monkeypatch):
    """What it is given is what it would be given, and the first real cycle is as if it had never looked."""
    from soduck import config
    for n in "ab":
        (tmp_path / n).mkdir()
    plain, _ = live_walker(tmp_path / "a", monkeypatch, 280, START | {175: "stance?", 250: "pause"})
    plain.run()
    walker, _ = live_walker(tmp_path / "b", monkeypatch, 280, START | {175: "stance?", 250: "pause"})
    cycle, sent = walker.controller.cycle, []

    def looked(*args, **kwargs):
        step = cycle(*args, **kwargs)
        if walker.ahead:
            sent.append({n: walker.hwi.goals[n] for n in config.STUDY_LEGS})
        if len(walker.controller.recorder.rows) == 200:
            walker.ahead = []
        if len(walker.controller.recorder.rows) == 240:
            looked.goals, walker.ahead = walker.ahead, None
        return step
    walker.controller.cycle = looked
    walker.run()
    assert len(looked.goals) == 40 and all(len(g) == len(config.STUDY_LEGS) for g in looked.goals)
    assert len(sent) == 40 and all(s == pytest.approx(sent[0], abs=1e-9) for s in sent)     # not one goal of the look
    first, again = plain.seen[0][1], walker.seen[len(looked.goals)][1]
    assert np.allclose(first[3:], again[3:], atol=1e-6)         # the first three are the made-up gyro's noise
    held = [r["pose"] for r in walker.controller.recorder.rows if r.get("pose") is not None][-1]
    assert np.isfinite(looked.goals).all() and np.abs(np.array(looked.goals) - held[:10]).max() > 0.01


@needs_upstream
def test_a_run_that_never_walked_asks_for_no_look_at_its_end(tmp_path, monkeypatch):
    walker, said = live_walker(tmp_path, monkeypatch, 60, {2: "start", 5: "unpark"})
    walker.run()
    assert not walker.seen and any("look at the mount" in line for line in said) and not any(line.startswith("It has walked") for line in said)


@needs_upstream
def test_the_policy_starts_afresh_after_the_legs_were_held(tmp_path, monkeypatch):
    walker, _ = live_walker(tmp_path, monkeypatch, 330, START | {200: "pause", 280: "pause"})
    watch = walker.controller.still.update
    walker.controller.still.update = lambda *args: watch(*args) or True          # this random policy never stands
    walker.run()
    cycles = [c for c, _, _ in walker.seen]
    gap = next(k for k, (a, b) in enumerate(zip(cycles, cycles[1:]), 1) if b - a > 1)
    first, again = walker.seen[0][1], walker.seen[gap][1]
    assert not first[41:83].any() and not again[41:83].any()         # no past actions
    assert np.allclose(first[97:101], again[97:101]) and np.abs(walker.seen[gap - 1][1][41:83]).max() > 0.01
    assert np.allclose(again[13 + 5:13 + 9], first[13 + 5:13 + 9])   # the missing head is where it was at the start
    # The goals go on from those the legs were held at: at most the contract's 5.24 rad/s from them.
    legs = np.r_[:5, 9:14]
    held, told = walker.seen[gap - 1][1][83:97][legs], again[83:97][legs]
    assert np.abs(told - held).max() <= 5.24 / 50 + 1e-6 and np.abs(told - first[83:97][legs]).max() > 0.01


@needs_upstream
def test_the_gait_stays_between_the_two_that_were_tried(tmp_path, monkeypatch):
    from soduck import policy
    walker, _ = live_walker(tmp_path, monkeypatch, 10, START)
    for fast, normal, most in ((True, 1.0, 1.3), (False, 1.0, 1.0), (False, 1.2, 1.2), (True, 1.2, 1.3)):
        walker.cleared = policy.Cleared("0" * 64, (-0.1, 0.1), (-0.1, 0.1), (-1, 1), fast, gait=normal)
        for sign, want in ((1, most), (-1, normal)):
            for _ in range(20):
                walker.events(types.SimpleNamespace(events=[("gait_trim", sign)]))
            for lb in (1.0, 1.3):
                walker.phase_frequency_factor, walker.imitation_i = lb, 0
                walker.advance_phase()
                assert walker.imitation_i == pytest.approx(min(max(want, lb), most))


@needs_upstream
def test_a_fall_in_a_walk_is_written_down_for_the_mount_and_the_end_says_what_to_hold(tmp_path, monkeypatch, capsys):
    from soduck import stage

    class Falling(FakeImu):
        def get_data(self):
            data = super().get_data()
            tip = min(max(self.n - 260, 0) * 0.05, 1.5)                  # 2.5 rad/s, to a robot that lies on its face
            return {"gyro": data["gyro"] + [0.0, 2.5 if 0 < tip < 1.5 else 0.0, 0.0], "accelero": 9.81 * np.array([-np.sin(tip), 0.0, np.cos(tip)])}

    for imu, fell, last in ((Falling, True, "not every servo holds. Hold the robot by its body"), (FakeImu, False, "every servo still holds the robot where it is")):
        folder = tmp_path / str(fell)
        folder.mkdir()
        walker, said = live_walker(folder, monkeypatch, 420, START, imu=imu)
        walker.brought_up = stage.Progress(folder, "a digest")               # as the walking program itself has it: stage 2 comes again
        walker.run()
        assert stage.Progress(folder, "a digest").fell() == (stage.WALK if fell else None)
        assert (walker.controller.machine.mode == "fallen") == fell, said[-15:]
        assert json.loads((folder / "hours.json").read_text())["fall"] is fell
        assert last in capsys.readouterr().out.splitlines()[-1]


@needs_upstream
@pytest.mark.parametrize("ends", ["power", "typed", "power, stage 5"])
def test_a_walk_that_the_power_ends_leaves_the_question_whether_it_fell(tmp_path, monkeypatch, ends):
    """The battery or its plug goes in mid-stride: nothing was written, and the next walk asked nothing about a fall."""
    from soduck import stage

    class PowerCut(BaseException):
        pass

    class Hand(Clock):
        def sleep(self, seconds):
            super().sleep(seconds)
            if self.count == 400:
                kept.append(stage.Progress(tmp_path, "a digest").floor())
                if "power" in ends:
                    raise PowerCut
    kept = []
    walker, said = live_walker(tmp_path, monkeypatch, 420, START, clock_class=Hand)
    walker.brought_up, walker.alone = stage.Progress(tmp_path, "a digest"), ends != "power, stage 5"     # a stage writes its own
    monkeypatch.setattr(walker, "finish", lambda: None) if "power" in ends else None                    # there is no end of the program then
    if "power" in ends:
        with pytest.raises(PowerCut):
            walker.run()
    else:
        walker.run()
    assert len(walker.seen) > 50 and kept == [stage.WALK if walker.alone else None]                      # it walked, and had been written before
    assert stage.Progress(tmp_path, "a digest").floor() == (stage.WALK if ends == "power" else None)


@needs_upstream
def test_the_mark_that_it_walks_outlives_an_imu_that_comes_back(tmp_path, monkeypatch):
    """Blind for a while before the walk began: once it read again, the mark of the walk went with the mark of the blind time."""
    from soduck import stage

    class Gone(FakeImu):
        def get_data(self):
            data = super().get_data()
            return {"gyro": np.zeros(3), "accelero": np.zeros(3)} if 176 < self.n < 240 else data
    seen = []

    class Hand(Clock):
        def sleep(self, seconds):
            super().sleep(seconds)
            seen.append((stage.Progress(tmp_path, "a digest").floor(), walker.controller.machine.mode if walker.controller else None))
    walker, said = live_walker(tmp_path, monkeypatch, 420, START, imu=Gone, clock_class=Hand)
    walker.brought_up, walker.alone = stage.Progress(tmp_path, "a digest"), True
    walker.run()
    marked = [floor for floor, mode in seen if mode == "walk"]
    assert len(marked) > 100 and set(marked[marked.index(stage.WALK):]) == {stage.WALK}, said[-8:]
    assert stage.Progress(tmp_path, "a digest").floor() is None


@needs_upstream
def test_a_walk_that_ends_with_a_dead_imu_keeps_the_mark(tmp_path, monkeypatch):
    """Nothing saw whether it fell."""
    from soduck import stage

    class Dies(FakeImu):
        def get_data(self):
            data = super().get_data()
            return {"gyro": np.zeros(3), "accelero": np.zeros(3)} if self.n > 300 else data
    walker, said = live_walker(tmp_path, monkeypatch, 420, START, imu=Dies)
    walker.brought_up, walker.alone = stage.Progress(tmp_path, "a digest"), True
    walker.run()
    assert walker.faults.get("floor") and stage.Progress(tmp_path, "a digest").floor() == stage.WALK


@needs_upstream
@pytest.mark.parametrize("before", [None, 5])
def test_a_run_that_never_came_to_walk_writes_and_clears_no_mark(tmp_path, monkeypatch, before):
    """On its feet with the arm at its hub, or a pickup: a stage's open question is not its own to answer."""
    from soduck import stage

    class Hand(Clock):
        def sleep(self, seconds):
            super().sleep(seconds)
            seen.append(stage.Progress(tmp_path, "a digest").floor())
    seen = []
    if before:
        stage.Progress(tmp_path, "a digest").set_floor(before)
    walker, said = live_walker(tmp_path, monkeypatch, 160, START, clock_class=Hand)
    walker.brought_up, walker.alone = stage.Progress(tmp_path, "a digest"), True
    walker.run()
    assert walker.controller.machine.mode not in ("walk", "off") and set(seen) == {before} == {stage.Progress(tmp_path, "a digest").floor()}


@needs_upstream
def test_a_walk_that_an_error_ends_in_the_middle_of_a_step_keeps_the_mark(tmp_path, monkeypatch):
    from soduck import stage
    walker, said = live_walker(tmp_path, monkeypatch, 420, START)
    walker.brought_up, walker.alone, real = stage.Progress(tmp_path, "a digest"), True, walker.once

    def once(*args, **kwargs):
        if len(walker.seen) > 60:
            raise ValueError("no such number")
        return real(*args, **kwargs)
    monkeypatch.setattr(walker, "once", once)
    try:
        walker.run()
    except ValueError:
        pass
    m = walker.controller.machine
    assert m.mode == "walk" and not m.held and stage.Progress(tmp_path, "a digest").floor() == stage.WALK


def cut_run(tmp_path, monkeypatch, happens, goal=("on",), alone=True, cycles=900):
    """A walk in which happens[n](servos, walker) is done after cycle n. Returns the walker, what it said and where the servos stood at the last of them."""
    from soduck import simbus
    monkeypatch.setattr(simbus, "GOAL", goal)
    stood = {}

    class Hand(Clock):
        def sleep(self, seconds):
            super().sleep(seconds)
            if self.count in happens:
                happens[self.count](self.port.servos)
                stood.update((i, s.true_position) for i, s in self.port.servos.items())
    walker, said = live_walker(tmp_path, monkeypatch, cycles, START, clock_class=Hand)
    walker.alone = alone
    walker.run()
    return walker, said, stood


def mute(*ids):
    return lambda servos: [setattr(s, "mute", True) for i, s in servos.items() if not ids or i in ids]


def back(*ids, off=True, parted=20.0):
    """Released again: each servo starts anew, and both hips hang elsewhere by then."""
    def release(servos):
        from soduck import feetech as ft
        for i, s in servos.items():
            if ids and i not in ids:
                continue
            if off:
                s.power_cycle()
                s.true_position += parted * ft.STEPS_PER_TURN / 360 * (i in (12, 22))
            s.mute = False
    return release


def held(walker):
    return sum(bool(s.get("Torque_Enable")) for s in walker.hwi.bus.port.servos.values())


@needs_upstream
@pytest.mark.parametrize("goal", [(), ("on",)])
@pytest.mark.parametrize("alone, happens", [
    (True, {400: mute(), 430: back()}), (False, {400: mute(), 430: back()}), (False, {400: mute(), 415: back()}),
    (True, {400: mute(), 409: back(parted=5.0)}),                                        # a tap
    (True, {400: mute(12), 401: mute(), 430: back(10), 431: back(11), 440: back()}),       # neither gone nor back in one cycle
], ids=["program", "stage", "stage, short", "tap", "one by one"])
def test_a_released_stop_moves_no_leg(tmp_path, monkeypatch, goal, alone, happens):
    """The look in the middle of a walk: the stop pressed, the legs hang elsewhere, the stop released while a program still runs. On a servo whose goal switches
    its torque on, both hips swung back by 20 degrees, with a hand at them."""
    walker, said, stood = cut_run(tmp_path, monkeypatch, happens, goal, alone)
    assert sum("nothing is sent to them any more" in line for line in said) == 1, said[-8:]
    assert {i: (s.get("Torque_Enable"), round(s.true_position - stood[i])) for i, s in walker.hwi.bus.port.servos.items()} == dict.fromkeys(stood, (0, 0))
    assert not walker.faults.get("horn") and not walker.faults.get("arm")                                # the next walk is not refused for a stop that was pressed


@needs_upstream
def test_the_stop_ends_the_walking_program_and_a_moment_of_silence_does_not(tmp_path, monkeypatch, capsys):
    for n, (happens, last, torque, ended) in enumerate((
            ({400: mute()}, "ended, for no servo answers", 17, True),
            ({400: mute(), 401: back(off=False)}, "every servo still holds", 17, False), ({400: mute(), 450: back(off=False)}, "every servo still holds", 17, False),
            ({395: lambda servos: servos[21].set("Torque_Enable", 0), 400: mute(), 430: back(off=False)}, "not every servo holds", 16, False),
            ({300: lambda servos: [servos[i].let_go() for i in (44, 45, 46)], 400: mute(), 401: back(off=False)}, "not every servo holds", 14, False))):          # those that are asked first
        folder = tmp_path / str(n)
        folder.mkdir()
        walker, said, _ = cut_run(folder, monkeypatch, happens, goal=())
        told = capsys.readouterr().out.splitlines()[-1]
        assert last in told and held(walker) == torque and walker.dark is ended and not walker.controller.cut, (n, told, held(walker), said[-5:])
        assert not ended or "they may still hold: hold the robot by its body" in told and "After any fall" in told
        assert not ended or not walker.faults.get("arm")


@needs_upstream
def test_a_supply_that_fails_with_the_port_is_seen_when_the_port_is_back(tmp_path, monkeypatch):
    def port(fails):
        def change(servos):
            bus = here["walker"].hwi.bus
            if fails:
                def gone(*_, **__):
                    raise OSError("the USB port is gone")
                bus.port.write = bus.port.read = gone
                [s.power_cycle() for s in servos.values()]
            else:
                del bus.port.write, bus.port.read
        return change
    here = {}
    run = live_walker

    def keep(*args, **kwargs):
        here["walker"], said = run(*args, **kwargs)
        return here["walker"], said
    monkeypatch.setitem(globals(), "live_walker", keep)
    walker, said, stood = cut_run(tmp_path, monkeypatch, {400: port(True), 450: port(False)})
    assert walker.controller.cut and held(walker) == 0, said[-6:]


@needs_upstream
def test_a_dead_imu_never_reaches_the_policy(tmp_path, monkeypatch):
    class Dying(FakeImu):
        def get_data(self):
            data = super().get_data()
            if self.n < 190:
                return data
            alive.append(len(walker.seen)) if not alive else None
            return {"gyro": np.zeros(3), "accelero": np.zeros(3)}

    alive = []                               # how often the policy had been asked when the IMU died
    walker, said = live_walker(tmp_path, monkeypatch, 330, START, imu=Dying)
    walker.controller.still.update = lambda t, speeds, zero, stood=walker.controller.still.update: stood(t, speeds, zero) and not walker.seen
    walker.run()
    readings = np.array([obs[:6] for _, obs, _ in walker.seen])
    assert np.allclose(readings[:, 5], 9.81) and any("IMU" in line for line in said)
    from soduck.arm import LegGyro
    from soduck.modes import HOLD_AFTER_S
    dead = readings[alive[0]:]
    assert len(dead) == pytest.approx(HOLD_AFTER_S * 50, abs=3)      # it stops, then the legs are held
    turning = np.abs(dead[:, :3]).max(0)
    assert np.isfinite(dead).all() and 0 < turning.max() <= LegGyro.LIMIT + 1e-6       # what the legs say of the turning, never the dead IMU's


@needs_upstream
def test_a_live_run_is_refused_without_the_policys_two_files(tmp_path, monkeypatch):
    from soduck import policy
    for missing in ("policy.contract.json", "policy.cleared.json"):
        for used in ("upstream",):
            subprocess.run(["rm", "-rf", str(tmp_path / used)], check=True)
        original = pathlib.Path.exists
        with monkeypatch.context() as patch:
            patch.setattr(pathlib.Path, "exists", lambda self, missing=missing: self.name != missing and original(self))
            with pytest.raises(policy.Refused):
                live_walker(tmp_path, patch, 10, START)


@pytest.mark.parametrize("flags, says", [("throttled=0x0", False), ("throttled=0x10000", False), ("throttled=0x80000", True), ("throttled=0x4", True), ("", False)])
def test_a_pi_that_slowed_itself_down_for_its_warmth_says_so_at_the_walks_end(monkeypatch, flags, says):
    from soduck import stage_pi, walk
    monkeypatch.setattr(stage_pi, "temperature", lambda: 81.6)
    said = walk.heat(lambda: flags)
    assert (said is not None) == says and (not says or "82 C now" in said and "heatsink" in said)
    monkeypatch.setattr(stage_pi, "temperature", lambda: (_ for _ in ()).throw(OSError("no such file")))
    assert walk.heat(lambda: flags) is None


@needs_upstream
def test_the_kept_recording_leaves_out_the_time_parked_but_not_what_goes_wrong_there(tmp_path, monkeypatch):
    """Two minutes are kept, and making a robot safe after something odd takes longer: it was gone by then."""
    from tools import latency, read_record

    class Slips(Clock):
        def sleep(self, seconds):
            super().sleep(seconds)
            if self.count == 1500:
                self.port.servos[43].let_go()
    seen = {}
    for alone in (False, True):
        folder = tmp_path / str(alone)
        folder.mkdir()
        walker, _ = live_walker(folder, monkeypatch, 1800, {2: "start", 5: "unpark", 300: "park"}, clock_class=Slips)
        walker.alone = alone
        walker.run()
        seen[alone] = list(walker.controller.recorder.rows)
    whole, kept = seen[False], seen[True]
    assert {r["mode"] for r in whole} >= {"park", "moving", "arm"} and len(kept) < len(whole) - 200
    assert [r["t"] for r in kept if r["mode"] != "park"] == [r["t"] for r in whole if r["mode"] != "park"] and kept[-1]["t"] == whole[-1]["t"]
    gaps = [r["gap"] for r in kept if r.get("gap")]
    assert sum(gaps) == pytest.approx((len(whole) - len(kept)) * 0.02 + 0.02 * len(gaps)) and 1 <= len(gaps) <= 2
    assert latency.analyse(kept)["timing"]["period_ms"]["max"] < 25
    path = tmp_path / "walk.jsonl"
    walker.controller.recorder.save(path)
    told = "\n".join(read_record.motion(path))
    assert "s are left out before" in told and "the longest 20 ms" in told, told


@needs_upstream
@pytest.mark.parametrize("walked_h, told", [(0.5, False), (0.9, True)])
def test_a_walk_starts_with_the_word_for_the_next_plate(tmp_path, monkeypatch, walked_h, told):
    """It takes a day to print, and the inspection's sum, which said it alone, comes hours apart."""
    from soduck.upkeep import Hours
    hours = Hours(tmp_path / "hours.json")
    hours.data["walked_s"] = hours.data["cards"][hours.data["card"]] = walked_h * 3600
    assert hours.save()
    walker, said = live_walker(tmp_path, monkeypatch, 5, {2: "start"})
    walker.run()
    assert any("print the second plate again now" in line for line in said) == told, said
