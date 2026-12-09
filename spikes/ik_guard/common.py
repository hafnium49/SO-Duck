"""Offline helpers shared by the spike's scripts (PC only: MuJoCo, trimesh, python-fcl).

Run every script from the repository root. The model is a copy of hollow/robot.xml in
spikes/ik_guard/assets/, with its mesh paths pointed at the stock meshes that
make_assets.py writes there (hollow/parts/stock/ is not committed and is not touched).

collision/bvh.so builds only on Linux, so screen.collision_api() is replaced by a stub.
Nothing here calls the repository's triangle test (robot.hits); exact checks use
python-fcl on the same triangles instead.
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SPIKE = Path(__file__).resolve().parent
ASSETS = SPIKE / "assets"
XML = ASSETS / "robot.xml"
for sub in ("hollow/cad", "hollow", "coverage", "crosswise", "study", "collision", "legs", "search"):
    path = str(ROOT / sub)
    if path not in sys.path:
        sys.path.append(path)


class FakeLib:
    """Stands in for collision/bvh.so: loading meshes works, the triangle test does not."""

    def load(self, pointer, count):
        return None

    def collisions(self, *args):
        raise RuntimeError("the Linux-only triangle test is not available here; use fcl")


import screen  # noqa: E402

if not (ROOT / "collision" / "bvh.so").exists():  # the real library where it builds (Linux)
    screen.collision_api = lambda: FakeLib()

import model as hollow_model  # noqa: E402

hollow_model.HERE = ASSETS  # HollowRobot reads HERE / "robot.xml": point it at the copy

ARM_JOINTS = ("shoulder_yaw", "shoulder_pitch", "forearm_pitch", "forearm_roll", "wrist_flex", "wrist_roll")
ARM_BODIES = (
    "shoulder_yaw_linkage",
    "shoulder_pitch_linkage",
    "forearm_pitch_linkage",
    "forearm_roll_linkage",
    "wrist_flex_linkage",
    "gripper",
    "moving_jaw_so101_v1",
)
LEG_BODIES = (
    "hip_roll_assembly", "left_roll_to_pitch_assembly", "knee_and_ankle_assembly", "knee_and_ankle_assembly_2", "foot_assembly",
    "hip_roll_assembly_2", "right_roll_to_pitch_assembly", "knee_and_ankle_assembly_3", "knee_and_ankle_assembly_4", "foot_assembly_2",
)


def robot():
    """The repository's HollowRobot on the model copy (meshes per body, seat copies, placements)."""
    return hollow_model.HollowRobot()


def mj_model():
    import mujoco

    return mujoco.MjModel.from_xml_path(str(XML))


def limits_deg():
    """The guard's joint limits in degrees: RANGES_DEG kept 2 degrees inside each end,
    intersected with hollow/BUILD.md's shoulder yaw -105..104.5 and shoulder pitch < 98.75."""
    import params

    low = np.array([params.RANGES_DEG[j][0] for j in ARM_JOINTS]) + 2.0
    high = np.array([params.RANGES_DEG[j][1] for j in ARM_JOINTS]) - 2.0
    low[0], high[0] = max(low[0], -105.0), min(high[0], 104.5)
    high[1] = min(high[1], 98.75)
    return low, high
