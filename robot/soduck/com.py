"""The arm's centre of mass, for the walking policy's inputs (BUILD_PLAN section 5, decision 1).

The trained policy of decision 1 needs the arm's centre of mass at every step, in the
head-command inputs; with zeros it fails. It is computed here from the six arm angles, the jaw
and the guard's mass table (data/guard_data.json: the masses and centres of hollow/robot.xml,
the model the walking repository is handed), in the trunk's frame.

How the four head-command inputs carry it (which input, frame, units, any scaling) is the
walking repository's definition and is not settled here (section 10). It is read from a
contract file, so the program follows that repository's answer without a code change:

    {"inputs": [["x", 1.0, 0.0], ["y", 1.0, 0.0], ["z", 1.0, 0.0], ["zero", 0.0, 0.0]],
     "frame": "trunk", "units": "m", "source": "<where the walking repository defines it>"}

Each entry is (quantity, scale, offset) for one of the four inputs, in upstream's order
(neck_pitch, head_pitch, head_yaw, head_roll); a quantity is x, y or z of the arm's centre of
mass, "mass" (kg, the jaw's payload left out), or "zero". With no contract the inputs are zero,
which is the official policy's contract (DESIGN 7.5) and the only one this program uses
until the walking repository writes the file. A policy that needs the centre of mass is not
started without it (BUILD_PLAN section 8, stage 5: the value on the robot is compared with the
simulation's first).
"""

import json

import numpy as np

QUANTITIES = ("x", "y", "z", "mass", "zero")


def arm_centre(arm, q, jaw=0.0):
    """(centre of mass of the seven arm bodies in the trunk's frame, m; their mass, kg)."""
    Rs, ps = arm.fk(np.asarray(q, float), jaw)
    centres = np.einsum("nij,nj->ni", Rs[:7], arm.c) + ps[:7]
    mass = float(arm.m.sum())
    return arm.m @ centres / mass, mass


class HeadInputs:
    def __init__(self, contract=None):
        self.contract = contract
        if contract is not None:
            inputs = contract.get("inputs")
            if not isinstance(inputs, list) or len(inputs) != 4:
                raise ValueError("the contract needs four inputs, in upstream's head order")
            for entry in inputs:
                if entry[0] not in QUANTITIES:
                    raise ValueError(f"unknown quantity {entry[0]!r}; known: {', '.join(QUANTITIES)}")
            if contract.get("frame", "trunk") != "trunk" or contract.get("units", "m") != "m":
                raise ValueError("this program gives the centre of mass in the trunk's frame, in metres")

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
        centre, mass = arm_centre(arm, q, jaw)
        source = {"x": centre[0], "y": centre[1], "z": centre[2], "mass": mass, "zero": 0.0}
        return np.array([source[name] * scale + offset for name, scale, offset in self.contract["inputs"]])
