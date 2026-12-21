"""Static installation clearances in mm using the fitted mount and bare trunk meshes."""

import fcl
import numpy as np

import common
import drivers
import params


def check(meshes, centre=(-78., 1., -11.)):
    # Solid envelope, so even a small part wholly inside it counts as interference.
    board = fcl.CollisionObject(fcl.Box(32., 67., 12.), fcl.Transform(np.array(centre, float)))
    clearance, name = min((drivers.gap(board, mesh), common.short(k)) for k, mesh in meshes.items())
    print(f"Board envelope at {centre} mm, nearest {name}, gap {clearance:.3f} mm")
    if not clearance > 0:
        raise SystemExit("Board envelope interferes with a modelled part")

    # The screw head seats against the wall. Measure tool clearance beyond that face.
    frame = [k for k in common.group(meshes, "frame") if "hip yaw servo" not in common.short(k)]
    rear = [p for p in params.NECK_SCREWS_MM if p[0] < 0]
    if len(rear) != 2 or not frame:
        raise SystemExit("Expected two rear screws and the trunk frame")
    for x, y, z in rear:
        face = np.array([x, np.sign(y) * drivers.WALL_FACE, z])
        axis = np.array([0., np.sign(y), 0.])
        for tool, radius, start, end in drivers.tool_parts(0)[1:]:
            obj = drivers.cylinder(face, axis, start, end - start, radius)
            gap, part = min((drivers.gap(obj, meshes[k]), common.short(k)) for k in frame)
            print(f"Rear y {y:+.2f}, {tool}, nearest {part}, gap {gap:.3f} mm")
            if not gap > 0:
                raise SystemExit("Rear tool interferes with the frame")


if __name__ == "__main__":
    check(common.meshes())
