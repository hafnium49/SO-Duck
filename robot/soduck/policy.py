"""What the program must know of a walking policy file before it runs it: its contract and its clearance.

Two policies with the same 101 inputs and 14 outputs can mean different things by them. The contract
file says which, and names the policy file it belongs to by checksum. It is JSON:

    {"policy_sha256": "<of the .onnx file>",
     "source": "<where this is defined>",
     "inputs": [["zero", 0.0, 0.0], ["zero", 0.0, 0.0], ["zero", 0.0, 0.0], ["zero", 0.0, 0.0]],
     "frame": "trunk", "units": "m", "bodies": "mount and arm",
     "phase": "after the observation",
     "past_actions": "newest first",
     "target_speed_rad_s": null}

- inputs, frame, units, bodies: the four head-command inputs (soduck/com.py).
- phase: whether the gait phase is advanced "before the observation" is made or "after the
  observation", as upstream's program does.
- past_actions: the order of the three past actions in the input. "newest first" is upstream's and
  the only one this program has; a policy scored with another order is refused.
- target_speed_rad_s: how fast a joint's goal may move, or null for no limit, as upstream.

load() looks for the contract at the path given, then beside the policy file (walk.onnx ->
walk.contract.json), then among those shipped in data/contracts (the official policy's). A policy
with no contract, or with another file's, is refused: nothing about it is assumed.

The clearance says what the policy was seen to do in the walking simulation with the SO-Duck's body on
it (spikes/walking), and so what the program may ask of it:

    {"policy_sha256": "<of the .onnx file>", "source": "<which trials>",
     "x": [-0.15, 0.15], "y": [-0.2, 0.2], "yaw": [-1.0, 1.0],   the largest commands, m/s and rad/s
     "fast_gait": true,                                          LB's faster gait
     "gait": 1.2,                                                how fast the steps come, times upstream's, without LB: 1.0 if it is not named
     "carry": "fold_waypoint",                                   the arm posture it was cleared with
     "contract_sha256": "<of the contract file it was scored with>",
     "trials": 1640, "falls": 0,
     "model_sha256": "<of hollow/robot.xml as it was tried>",    may be missing
     "stand": {"legs": [...10...]}}                              where it stops, rad; may be missing

load_cleared() looks in data/cleared, then beside the policy file (walk.cleared.json). If both are there and
do not say the same it stops, since one is out of date and it cannot know which. Without one the policy is refused, and so is one with
another contract file than the one it was scored with.
spikes/walking/report.py writes the clearance from a trials file, for a policy with no falls.
"""

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path

from . import gamepad
from .com import HeadInputs

SHIPPED = Path(__file__).resolve().parent / "data" / "contracts"
CLEARED = Path(__file__).resolve().parent / "data" / "cleared"
CARRY = "fold_waypoint"              # the arm posture the program walks in: every hub's
PHASES = {"before the observation": True, "after the observation": False}
PAST_ACTIONS = "newest first"
_LEG = ((-0.5236, 0.5236), (-0.4364, 0.4364), (-1.2218, 0.5236), (-1.5708, 1.5708), (-1.5708, 1.5708))      # rad: yaw, roll, pitch, knee, ankle
LEG_RANGES = _LEG + _LEG[:2] + ((-0.5236, 1.2218),) + _LEG[3:]       # hollow/robot.xml's, left then right
AT_THE_END = 0.01                    # rad: a joint pressed against its end reads a little past it
KEYS = ("policy_sha256", "inputs", "frame", "units", "bodies", "phase", "past_actions", "target_speed_rad_s")


class Refused(ValueError):
    """The policy is not started, and why."""


def session(path):
    """The policy file, opened to run on one of the Pi's cores, as the walks in simulation ran it. By itself the library takes all four and has them spin
    between two runs: on the owner's Duck two cores were busy all the time, and the Pi reached 82 °C and slowed itself down."""
    import onnxruntime
    options = onnxruntime.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    return onnxruntime.InferenceSession(str(path), options, providers=["CPUExecutionProvider"])


@dataclass(frozen=True)
class Contract:
    policy_sha256: str
    head: dict               # what com.HeadInputs reads
    phase_first: bool
    target_speed: float      # rad/s, or None
    source: str = ""
    file_sha256: str = ""    # of the contract file


FAST_GAIT = 1.3              # upstream's factor for LB, and the fastest gait in the walking trials
UPSTREAM = Contract("", None, False, None, "upstream's program, for a replay of its own observations")


@dataclass(frozen=True)
class Cleared:
    policy_sha256: str
    x: tuple                 # m/s, (backward, forward)
    y: tuple                 # m/s, (right, left)
    yaw: tuple               # rad/s, (right, left)
    fast_gait: bool
    source: str = ""
    gait: float = 1.0        # how fast the steps come without LB, times upstream's
    contract_sha256: str = ""
    stand: tuple = None      # the ten leg angles after a stop, or None
    model_sha256: str = ""   # of the body it was tried on

    def clip(self, walk):
        """A walking command (x, y, yaw, fast) inside the limits."""
        moved = [min(max(float(v), low), high) for v, (low, high) in zip(walk, (self.x, self.y, self.yaw))]
        return (*moved, bool(walk[3]) and self.fast_gait)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def parse(data, where="the contract", file_sha256=""):
    if not isinstance(data, dict):
        raise Refused(f"{where} is not a JSON object")
    missing = [k for k in KEYS if k not in data]
    if missing:
        raise Refused(f"{where} does not say {', '.join(missing)}")
    if data["phase"] not in PHASES:
        raise Refused(f"{where}: phase {data['phase']!r}; known: {', '.join(PHASES)}")
    if data["past_actions"] != PAST_ACTIONS:
        raise Refused(f"{where}: past_actions {data['past_actions']!r}; this program gives them {PAST_ACTIONS}")
    speed = data["target_speed_rad_s"]
    if speed is not None and not (type(speed) in (int, float) and math.isfinite(speed) and speed > 0):
        raise Refused(f"{where}: target_speed_rad_s {speed!r} is not a speed")
    sha = data["policy_sha256"]
    if not (isinstance(sha, str) and len(sha) == 64 and set(sha) <= set("0123456789abcdef")):
        raise Refused(f"{where}: policy_sha256 is not a SHA-256")
    head = {k: data[k] for k in ("inputs", "frame", "units", "bodies")}
    try:
        HeadInputs(head)
    except ValueError as exc:
        raise Refused(f"{where}: {exc}") from exc
    return Contract(sha, head, PHASES[data["phase"]], speed, str(data.get("source", "")), file_sha256)


def read(path):
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise Refused(f"contract {path}: not read ({exc})") from exc
    return parse(data, f"contract {path}", digest(path))


def shipped():
    """checksum -> contract, for the policies the program knows by itself."""
    contracts = [read(p) for p in sorted(SHIPPED.glob("*.json"))]
    return {c.policy_sha256: c for c in contracts}


def load(policy, contract=None):
    """The contract of this policy file. Raises Refused, with the reason, when there is none that fits."""
    policy = Path(policy)
    try:
        sha = digest(policy)
    except OSError as exc:
        raise Refused(f"policy file {policy}: not read ({exc})") from exc
    beside = policy.with_name(policy.stem + ".contract.json")
    if contract is None and beside.exists():
        contract = beside
    if contract is None:
        known = shipped().get(sha)
        if known is None:
            raise Refused(f"no contract for the policy file {policy} (SHA-256 {sha[:8]}...): none beside it ({beside.name}), "
                          "and it is not one the program knows. It is not started.")
        return known
    found = read(contract)
    if found.policy_sha256 != sha:
        raise Refused(f"contract {contract} is of another policy file (SHA-256 {found.policy_sha256[:8]}..., not {sha[:8]}...)")
    return found


def parse_cleared(data, where="the clearance"):
    if not isinstance(data, dict):
        raise Refused(f"{where} is not a JSON object")
    ranges = {}
    for name, (low, high) in (("x", gamepad.X_RANGE), ("y", gamepad.Y_RANGE), ("yaw", gamepad.YAW_RANGE)):
        value = data.get(name)
        if not (isinstance(value, list) and len(value) == 2 and all(type(v) in (int, float) for v in value)
                and low <= value[0] <= 0 <= value[1] <= high):
            raise Refused(f"{where}: {name} {value!r} is not a range around zero inside the gamepad's {low} to {high}")
        ranges[name] = (float(value[0]), float(value[1]))
    if type(data.get("fast_gait")) is not bool:
        raise Refused(f"{where} does not say whether the faster gait is cleared")
    gait = data.get("gait", 1.0)
    if type(gait) not in (int, float) or not (1.0 <= gait <= FAST_GAIT):
        raise Refused(f"{where}: gait {gait!r} is not between upstream's 1.0 and LB's {FAST_GAIT}")
    if data.get("carry") != CARRY:
        raise Refused(f"{where}: cleared with the arm at {data.get('carry')!r}; the program walks at {CARRY}")
    trials, falls = data.get("trials"), data.get("falls")
    if type(trials) is not int or type(falls) is not int or trials < 1 or falls != 0:
        raise Refused(f"{where}: {falls!r} falls in {trials!r} trials; a clearance needs trials without a fall")
    if not isinstance(data.get("contract_sha256"), str):
        raise Refused(f"{where} does not say which contract file the policy was scored with")
    stand = data.get("stand")
    if stand is not None:
        legs = stand.get("legs") if isinstance(stand, dict) else None
        if not (isinstance(legs, list) and len(legs) == 10 and all(
                type(v) in (int, float) and low - AT_THE_END <= v <= high + AT_THE_END for v, (low, high) in zip(legs, LEG_RANGES))):
            raise Refused(f"{where}: stand does not give ten leg angles inside the legs' ranges")
        stand = tuple(float(v) for v in legs)
    return Cleared(str(data.get("policy_sha256")), **ranges, fast_gait=data["fast_gait"], gait=float(gait), source=str(data.get("source", "")),
                   contract_sha256=data["contract_sha256"], stand=stand, model_sha256=str(data.get("model_sha256", "")))


def _json(path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise Refused(f"clearance {path}: not read ({exc})") from exc


def load_cleared(policy, contract):
    """What this policy file, run by this contract, was cleared for in the walking simulation. Raises Refused when
    nothing says so."""
    policy = Path(policy)
    try:
        sha = digest(policy)
    except OSError as exc:
        raise Refused(f"policy file {policy}: not read ({exc})") from exc
    beside = policy.with_name(policy.stem + ".cleared.json")
    shipped_one = CLEARED / f"{sha}.json"
    if shipped_one.exists() and beside.exists() and _json(beside) != _json(shipped_one):
        raise Refused(f"{beside.name} beside the policy is not the clearance that ships with the program, and the program does not choose: "
                      f"move it away, or if it is newer, put it in the shipped one's place ({shipped_one.name})")
    path = shipped_one if shipped_one.exists() else beside
    if not path.exists():
        raise Refused(f"the policy file {policy} (SHA-256 {sha[:8]}...) has not been cleared in the walking simulation: "
                      f"no {beside.name} beside it, and it is not one the program knows. It is not started.")
    found = parse_cleared(_json(path), f"clearance {path}")
    if found.policy_sha256 != sha:
        raise Refused(f"clearance {path} is of another policy file (SHA-256 {found.policy_sha256[:8]}..., not {sha[:8]}...)")
    if found.contract_sha256 != contract.file_sha256:
        raise Refused(f"clearance {path}: the policy was scored with another contract file "
                      f"(SHA-256 {found.contract_sha256[:8]}..., not {contract.file_sha256[:8]}...)")
    return found
