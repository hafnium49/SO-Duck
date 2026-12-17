"""Point-to-mesh distances for provisional mass centres. No package or wiring model.

Run from the repository root after hollow/cad/build_parts.py --stock, with the
hollow study dependencies. Distances to surfaces alone cannot establish fit.
"""
import json
from pathlib import Path

import fcl
import mujoco as mj
import numpy as np

from as_built import FRONT_MM


def mesh_objects(model):
    for g in range(model.ngeom):
        if model.geom_type[g] != mj.mjtGeom.mjGEOM_MESH:
            continue
        mid = model.geom_dataid[g]
        a, n = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
        f, count = model.mesh_faceadr[mid], model.mesh_facenum[mid]
        vertices = model.mesh_vert[a:a+n].astype(float) * 1000
        mesh = fcl.BVHModel()
        mesh.beginModel(count, n)
        mesh.addSubModel(vertices, model.mesh_face[f:f+count])
        mesh.endModel()
        yield g, fcl.CollisionObject(mesh), model.mesh(mid).name


def check(centres):
    model = mj.MjModel.from_xml_path("hollow/robot.xml")
    state = mj.MjData(model)
    trunk = model.body("trunk_assembly").id
    meshes = list(mesh_objects(model))
    ids = np.array([g for g, _, _ in meshes])
    radii = model.geom_rbound[ids] * 1000
    eps = .001  # mm, FCL takes a sphere rather than a point
    points = [fcl.CollisionObject(fcl.Sphere(eps), fcl.Transform(pt)) for pt in centres]
    best = np.full(len(points), np.inf)
    closest = [None] * len(points)
    data = json.loads(Path("robot/soduck/data/motions.json").read_text())
    cols = [model.joint(j).qposadr[0] for j in data["joints"]]
    total = 0
    for stance, stored in data["sets"].items():
        for name, motion in stored["motions"].items():
            for i, row in enumerate(motion["postures"]):
                total += 1
                state.qpos[cols] = row
                state.joint("gripper").qpos[0] = motion["jaw_path"][i] if "jaw_path" in motion else motion["jaw"][0]
                mj.mj_fwdPosition(model, state)
                rotation = state.xmat[trunk].reshape(3, 3)
                origins = (state.geom_xpos[ids] - state.xpos[trunk]) @ rotation * 1000
                # Only skip a mesh if even its enclosing sphere is farther away.
                lower = np.linalg.norm(origins[:, None] - centres, axis=2) - radii[:, None]
                for k, j in zip(*np.where(lower < best)):
                    g, obj, part = meshes[k]
                    obj.setTransform(fcl.Transform(rotation.T @ state.geom_xmat[g].reshape(3, 3), origins[k]))
                    distance = fcl.distance(obj, points[j], fcl.DistanceRequest(), fcl.DistanceResult())
                    if distance <= eps or not np.isfinite(distance):
                        raise ValueError(f"point on mesh or invalid distance for {part}")
                    if distance + eps < best[j]:
                        best[j] = distance + eps
                        closest[j] = (part, stance, name, i)
    print(f"{total} outbound samples")
    for pt, gap, where in zip(centres, best, closest):
        print(f"{pt.tolist()} mm, nearest surface {gap:.6f} mm at {where}")


if __name__ == "__main__":
    check(np.array(list(FRONT_MM.values())))
