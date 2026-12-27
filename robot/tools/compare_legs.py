"""The ten leg goals of walking programs on the same recorded observations (DESIGN 7.5 and 7.11).

DESIGN 7.5: on the same recorded observations, the new walking program must give the ten leg
targets that the seller's program on the robot gives, since that is the program known to walk
this Duck; upstream's program is compared as well, to show where the seller's differs.

Each program is a checkout of the runtime in upstream's layout (mini_bdx_runtime/ and scripts/).
Its own walking script runs in its own Python process, in replay mode (upstream's --replay_obs),
with the policy file given. Only the layer below the program's own HWI is replaced: upstream's
`rustypot` and the fork's serial port. So each program's own HWI runs, with its own initial
posture and the joint offsets of the duck_config given, and what it would send the servos is
recorded: every goal of the ten leg servos, in radians. The IMU, the foot switches and the
expression features are stubbed; in replay the policy sees the recorded observations only.

    python robot/tools/compare_legs.py --obs robot_saved_obs.pkl --policy policy.onnx \\
        --duck-config ~/duck_config.json --program seller=PATH --program upstream=PATH --program fork=PATH \\
        --script-for fork=soduck_walk.py

The first program is the reference. Each other one passes when every goal of every write is
within --tolerance of the reference's (default: one servo step, 2 pi / 4096 rad).
--script-for NAME=FILE runs another script of that program's scripts folder: the fork's is
soduck_walk.py (robot/fork). --contract-for NAME=FILE gives that program's RLWalk
(soduck.walk) the policy's contract file, to see what its two timing changes do to the legs.
Needs numpy and onnxruntime, and the runtime's own requirements other than hardware libraries.
A policy ending in .npy is a test policy instead: tanh of that matrix times the observation, and
onnxruntime is not needed.
"""

import argparse
import importlib.util
import json
import math
import os
import subprocess
import sys
import tempfile
import types
from pathlib import Path

import numpy as np

ROBOT = Path(__file__).resolve().parents[1]
LEG_IDS = (20, 21, 22, 23, 24, 10, 11, 12, 13, 14)   # left five then right five, upstream's IDs (soduck.config)
STEP_RAD = 2 * math.pi / 4096


# ------------------------------------------------------------------ the worker: one program, its own process
class _Recorder:
    writes = []                                   # one {id: goal rad} per write to the servos

    @classmethod
    def add(cls, goals):
        cls.writes.append({int(i): float(v) for i, v in goals.items()})


class _Rustypot:
    """Upstream's rustypot.feetech: goals in radians."""

    def __init__(self, *args, **kwargs):
        pass

    def write_goal_position(self, ids, positions):
        _Recorder.add(dict(zip(ids, positions)))

    def read_present_position(self, ids):
        return [0.0] * len(ids)

    def read_present_velocity(self, ids):
        return [0.0] * len(ids)

    def __getattr__(self, name):                  # gains, torque: nothing to record
        return lambda *args, **kwargs: None


class _Serial:
    """The fork's serial port: a simulated bus whose sync writes of goal positions are recorded."""

    def __init__(self, *args, **kwargs):
        from soduck import config
        from soduck.simbus import SimPort, SimServo
        self._port = SimPort([SimServo(i, Return_Delay_Time=0) for i in config.ALL_IDS.values()])
        self.timeout = 0.01

    def reset_input_buffer(self):
        self._port.reset_input_buffer()

    def read(self, n):
        return self._port.read(n)

    def write(self, data):
        from soduck import feetech as ft
        parsed = ft.parse_instruction(data)
        if parsed is not None and parsed[1] == ft.SYNC_WRITE and parsed[2][0] == ft.REGISTERS["Goal_Position"][0]:
            params, size = parsed[2], parsed[2][1]
            goals = {}
            for k in range(2, len(params), size + 1):
                steps = ft.decode("Goal_Position", bytes(params[k + 1:k + 1 + size]))
                goals[params[k]] = ft.steps_to_rad(steps)
            _Recorder.add(goals)
        return self._port.write(data)


class _Hardware:
    """IMU, foot switches, gamepad and expression features: present, silent."""

    def __init__(self, *args, **kwargs):
        pass

    def get_data(self):
        return {"gyro": np.zeros(3), "accelero": np.zeros(3)}

    def get(self):
        return np.zeros(2)

    def __getattr__(self, name):
        return lambda *args, **kwargs: None


class _Time:
    """The script's clock: half a control period at each read of time.time() or monotonic() (upstream's loop reads the one, the fork's the other, twice,
    three times with the low-pass filter), no sleeping. perf_counter(), which a hardware layer may call to time
    its own reads, does not move the clock, so it cannot shift when upstream's filter takes over."""

    def __init__(self, control_freq):
        self.now, self.half = 0.0, 0.5 / control_freq

    def time(self):
        self.now += self.half
        return self.now

    def sleep(self, seconds):
        pass

    def perf_counter(self):
        return self.now

    monotonic = time


class _LinearPolicy:
    """A test policy (--policy x.npy): tanh(W obs), in place of upstream's OnnxInfer."""

    def __init__(self, path, input_name="obs", awd=False):
        self.w = np.load(path)

    def infer(self, obs):
        return np.tanh(self.w @ np.asarray(obs, float))


def _stub(name, **attributes):
    module = types.ModuleType(name)
    module.__dict__.update(attributes)
    sys.modules[name] = module


def worker(program, script, obs, policy, duck_config, cutoff, action_scale, control_freq, contract=None):
    program = Path(program).resolve()
    scripts = program / "scripts"
    sys.path[:0] = [str(scripts), str(program / "mini_bdx_runtime"), str(ROBOT)]
    _stub("rustypot", feetech=_Rustypot)
    _stub("serial", Serial=_Serial)
    for name, cls in (("raw_imu", "Imu"), ("imu", "Imu"), ("feet_contacts", "FeetContacts"),
                      ("xbox_controller", "XBoxController"), ("eyes", "Eyes"), ("sounds", "Sounds"),
                      ("antennas", "Antennas"), ("projector", "Projector")):
        _stub(f"mini_bdx_runtime.{name}", **{cls: _Hardware})
    if str(policy).endswith(".npy"):
        _stub("mini_bdx_runtime.onnx_infer", OnnxInfer=_LinearPolicy)
    os.chdir(scripts)                             # the gait file is read from the script's folder
    spec = importlib.util.spec_from_file_location("walk", scripts / script)
    walk = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(walk)
    clock = _Time(control_freq)
    # The script's and its HWI's sleeps and clock. The script itself is not in sys.modules, so it is named here.
    for module in [walk] + [m for name, m in list(sys.modules.items()) if name.startswith(("mini_bdx_runtime", "soduck"))]:
        if getattr(module, "time", None) is __import__("time"):
            module.time = clock
    options = {} if contract is None else {"contract": contract}
    walker = walk.RLWalk(policy, duck_config_path=duck_config, replay_obs=obs, cutoff_frequency=cutoff,
                         action_scale=action_scale, control_freq=control_freq, commands=False, **options)
    walker.run()
    legs = [[w[i] for i in LEG_IDS] for w in _Recorder.writes if all(i in w for i in LEG_IDS)]
    return legs


# ------------------------------------------------------------------ the comparison
def capture(program, args, config_path, script=None, contract=None):
    cmd = [sys.executable, str(Path(__file__).resolve()), "--worker", str(program), "--script", script or args.script,
           "--obs", str(Path(args.obs).resolve()), "--policy", str(Path(args.policy).resolve()),
           "--duck-config", str(config_path), "--action-scale", str(args.action_scale),
           "--control-freq", str(args.control_freq)]
    if args.cutoff_frequency is not None:
        cmd += ["--cutoff-frequency", str(args.cutoff_frequency)]
    if contract is not None:
        cmd += ["--contract", str(Path(contract).resolve())]
    done = subprocess.run(cmd, capture_output=True, text=True)
    if done.returncode != 0:
        raise RuntimeError(f"{program}: the walking script failed:\n{done.stderr[-2000:]}")
    return np.array(json.loads(done.stdout.strip().splitlines()[-1]))


def compare(reference, other, tolerance):
    """(passes, report lines) for two arrays of leg goals (writes x 10)."""
    if reference.shape != other.shape:
        return False, [f"different number of writes: {len(reference)} against {len(other)}"]
    if len(reference) < 2:
        return False, ["nothing was walked: only the first pose, or not even that, was written"]
    diff = np.abs(reference - other)
    worst = diff.max(axis=0) if len(diff) else np.zeros(len(LEG_IDS))
    lines = [f"  servo {i}: largest difference {d:.6f} rad ({d / STEP_RAD:.2f} steps)" for i, d in zip(LEG_IDS, worst)]
    return bool((worst <= tolerance).all()), lines


def config_for_replay(path):
    """The robot's duck_config with the walk not paused and the expression features off, in a temporary file."""
    data = json.loads(Path(path).read_text(encoding="utf-8")) if path else {}
    data["start_paused"] = False
    data["expression_features"] = {}
    handle = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False, encoding="utf-8")
    json.dump(data, handle)
    handle.close()
    return handle.name


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--obs", required=True, help="recorded observations, as upstream's --save_obs writes them")
    p.add_argument("--policy", required=True)
    p.add_argument("--duck-config", help="the robot's duck_config.json (joint offsets)")
    p.add_argument("--program", action="append", help="name=path of a runtime checkout; the first is the reference")
    p.add_argument("--script", default="v2_rl_walk_mujoco.py")
    p.add_argument("--script-for", action="append", default=[], help="NAME=FILE: that program's walking script")
    p.add_argument("--contract-for", action="append", default=[], help="NAME=FILE: the policy's contract file, for soduck.walk's RLWalk")
    p.add_argument("--contract", help=argparse.SUPPRESS)
    p.add_argument("--cutoff-frequency", type=float)
    p.add_argument("--action-scale", type=float, default=0.25)
    p.add_argument("--control-freq", type=int, default=50)
    p.add_argument("--tolerance", type=float, default=STEP_RAD)
    p.add_argument("--worker", help=argparse.SUPPRESS)
    args = p.parse_args(argv)
    if args.worker:
        legs = worker(args.worker, args.script, args.obs, args.policy, args.duck_config, args.cutoff_frequency,
                      args.action_scale, args.control_freq, args.contract)
        print(json.dumps(legs))
        return 0
    if not args.program or len(args.program) < 2:
        p.error("give at least two --program name=path")
    config_path = config_for_replay(args.duck_config)
    try:
        programs = [entry.split("=", 1) for entry in args.program]
        scripts = dict(entry.split("=", 1) for entry in args.script_for)
        contracts = dict(entry.split("=", 1) for entry in args.contract_for)
        unknown = (set(scripts) | set(contracts)) - {name for name, _ in programs}
        if unknown:
            p.error(f"--script-for or --contract-for names no --program: {sorted(unknown)}")
        results = {name: capture(path, args, config_path, scripts.get(name), contracts.get(name)) for name, path in programs}
    finally:
        os.unlink(config_path)
    (ref_name, _), *others = programs
    ok = True
    print(f"reference: {ref_name}, {len(results[ref_name])} writes of the ten leg goals")
    for name, _ in others:
        passes, lines = compare(results[ref_name], results[name], args.tolerance)
        ok &= passes
        print(f"{name}: {'the same' if passes else 'DIFFERENT'} within {args.tolerance:.6f} rad")
        print("\n".join(lines))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
