"""Shared set-up for the accuracy spike: paths, a copy of the model, and a stand-in for bvh.so.

The repository's model, hollow/robot.xml, needs hollow/parts/stock/, which build_parts.py
writes and git does not keep. This spike writes those meshes into spikes/accuracy/model/stock/
and uses a copy of robot.xml there whose mesh paths point back into the repository, so no
file outside spikes/accuracy/ is written.

collision/bvh.so builds only on Linux. FclLib below takes its place with python-fcl's
triangle-mesh test. It is not the study's helper: touching faces may count differently.
Every result that depends on it says so.
"""

import ctypes as ct
import re
import sys
from pathlib import Path

import numpy as np

SPIKE = Path(__file__).resolve().parent
ROOT = SPIKE.parents[1]
MODEL_DIR = SPIKE / "model"
sys.path[:0] = [str(ROOT / "hollow"), str(ROOT / "hollow" / "cad"), str(ROOT / "coverage"),
                str(ROOT / "crosswise"), str(ROOT / "collision"), str(ROOT / "study"),
                str(ROOT / "legs"), str(ROOT / "search")]

import screen  # noqa: E402  (collision/screen.py)


class FclLib:
    """The two calls of collision/bvh.so, done with python-fcl."""

    def __init__(self):
        self.meshes = []

    def load(self, address, count):
        tris = np.ctypeslib.as_array((ct.c_double * (9 * count)).from_address(address)).reshape(count, 3, 3).copy()
        self.meshes.append(tris)  # the BVH is built on first use
        return len(self.meshes) - 1

    def _shape(self, k):
        import fcl

        if isinstance(self.meshes[k], np.ndarray):
            points = np.ascontiguousarray(self.meshes[k].reshape(-1, 3))
            shape = fcl.BVHModel()
            shape.beginModel(len(points), len(points) // 3)
            shape.addSubModel(points, np.arange(len(points)).reshape(-1, 3))
            shape.endModel()
            self.meshes[k] = shape
        return self.meshes[k]

    def collisions(self, a, b, matrices, out, count):
        import fcl

        rel = np.ctypeslib.as_array((ct.c_double * (16 * count)).from_address(matrices)).reshape(count, 4, 4)
        hit = np.ctypeslib.as_array((ct.c_uint8 * count).from_address(out))
        first = fcl.CollisionObject(self._shape(a), fcl.Transform())
        second = fcl.CollisionObject(self._shape(b), fcl.Transform())
        for i in range(count):  # a is placed in b's frame, millimetres, as bvh.cpp does
            first.setTransform(fcl.Transform(np.ascontiguousarray(rel[i, :3, :3]), np.ascontiguousarray(rel[i, :3, 3])))
            hit[i] = fcl.collide(first, second, fcl.CollisionRequest(), fcl.CollisionResult()) > 0
        return 0


if not (ROOT / "collision" / "bvh.so").exists():  # the real library where it builds (Linux)
    screen.collision_api = lambda: FclLib()


def prepare_model():
    """Write spikes/accuracy/model/robot.xml and its stock meshes, once."""
    xml = MODEL_DIR / "robot.xml"
    if xml.exists() and (MODEL_DIR / "stock").is_dir():
        return xml
    import build_parts

    MODEL_DIR.mkdir(exist_ok=True)
    build_parts.write_stock(MODEL_DIR)  # writes MODEL_DIR/stock/*.stl
    text = (ROOT / "hollow" / "robot.xml").read_text()

    def repoint(match):
        path = match.group(1)
        if path.startswith("parts/stock/"):
            return f'file="stock/{path[len("parts/stock/"):]}"'
        return f'file="../../../hollow/{path}"'

    xml.write_text(re.sub(r'file="([^"]+)"', repoint, text))
    return xml


def robot():
    """The hollow model (model.HollowRobot) loaded from the copy, with FclLib for mesh tests."""
    prepare_model()
    import model

    model.HERE = MODEL_DIR  # HollowRobot reads HERE / "robot.xml"
    try:
        return model.robot_model()
    finally:
        model.HERE = ROOT / "hollow"
