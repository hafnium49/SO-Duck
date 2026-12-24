"""The arm's centre of mass, for the walking policy's inputs (BUILD_PLAN section 5, decision 1).

The trained policy of decision 1 needs the arm's centre of mass at every step, in the
head-command inputs; with zeros it fails. It is computed here from the six arm angles, the jaw
and the guard's mass table (data/guard_data.json: the masses and centres of hollow/robot.xml,
the model the walking repository is handed), in the trunk's frame.

How the four head-command inputs carry it (which input, frame, units, any scaling) is the policy's
own definition. It is read from the policy's contract file (soduck/policy.py), so the program follows
it without a code change:

    {"inputs": [["x", 1.0, 0.0], ["y", 1.0, 0.0], ["z", 1.0, 0.0], ["zero", 0.0, 0.0]],
     "frame": "trunk", "units": "m", "bodies": "mount and arm"}

Each entry is (quantity, scale, offset) for one of the four inputs, in upstream's order
(neck_pitch, head_pitch, head_yaw, head_roll); a quantity is x, y or z of the centre of mass,
"mass" (kg, the jaw's payload left out), or "zero". "bodies" says what counts as the arm: "arm" is
the seven bodies that move, "mount and arm" adds the printed mount with the yaw servo in it, which
moves the centre by centimetres. With no contract the inputs are zero, which is the official
policy's contract (DESIGN 7.5).
"""

import json
from pathlib import Path

import numpy as np

QUANTITIES = ("x", "y", "z", "mass", "zero")
BODIES = ("arm", "mount and arm")
MOUNT = Path(__file__).resolve().parent / "data" / "mount.json"      # robot/tools/export_mount.py


def load_mount():
    data = json.loads(MOUNT.read_text(encoding="utf-8"))
    return float(data["mass_kg"]), np.array(data["centre_m"], float)


def arm_centre(arm, q, jaw=0.0, bodies="arm", mount=None):
    """(centre of mass of the arm in the trunk's frame, m; its mass, kg)."""
    Rs, ps = arm.fk(np.asarray(q, float), jaw)
    centres = np.einsum("nij,nj->ni", Rs[:7], arm.c) + ps[:7]
    moment, mass = arm.m @ centres, float(arm.m.sum())
    if bodies == "mount and arm":
        kg, centre = mount if mount is not None else load_mount()
        moment, mass = moment + kg * centre, mass + kg
    return moment / mass, mass


class HeadInputs:
    def __init__(self, contract=None):
        self.contract = contract
        self.bodies, self.mount = "arm", None
        if contract is not None:
            inputs = contract.get("inputs")
            if not isinstance(inputs, list) or len(inputs) != 4:
                raise ValueError("the contract needs four inputs, in upstream's head order")
            for entry in inputs:
                if not isinstance(entry, (list, tuple)) or len(entry) != 3 or not all(
                        type(v) in (int, float) and np.isfinite(v) for v in entry[1:]):
                    raise ValueError(f"an input is [quantity, scale, offset], not {entry!r}")
                if entry[0] not in QUANTITIES:
                    raise ValueError(f"unknown quantity {entry[0]!r}; known: {', '.join(QUANTITIES)}")
            if contract.get("frame", "trunk") != "trunk" or contract.get("units", "m") != "m":
                raise ValueError("this program gives the centre of mass in the trunk's frame, in metres")
            self.bodies = contract.get("bodies", "arm")
            if self.bodies not in BODIES:
                raise ValueError(f"unknown bodies {self.bodies!r}; known: {', '.join(BODIES)}")
            if self.bodies == "mount and arm":
                self.mount = load_mount()

    @classmethod
    def load(cls, path):
        if path is None:
            return cls(None)
        with open(path, encoding="utf-8") as stream:
            return cls(json.load(stream))

    @property
    def defined(self):
        return self.contract is not None

    def values(self, arm, q, jaw=0.0):
        """The four head-command inputs for this arm posture."""
        if self.contract is None:
            return np.zeros(4)
        centre, mass = arm_centre(arm, q, jaw, self.bodies, self.mount)
        source = {"x": centre[0], "y": centre[1], "z": centre[2], "mass": mass, "zero": 0.0}
        return np.array([source[name] * scale + offset for name, scale, offset in self.contract["inputs"]])
