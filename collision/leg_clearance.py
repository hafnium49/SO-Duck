"""Measure full-resolution leg-to-trunk distances in metres."""

import numpy as np

# Required gap between each leg link and the trunk, metres. The stock leg alone brings
# the hip link within 0.02 mm of the trunk at 23 degrees of hip roll, so the hip link
# gets a smaller gap than the links below it.
LEG_LINKS = ("hip link", "thigh", "shin", "foot")
LEG_GAP = np.array([0.0003, 0.001, 0.001, 0.001])


def placed(robot, name, pose):
    """The mesh group as an fcl object at the given pose."""
    import fcl

    if not hasattr(robot, "solids"):
        robot.solids = {}
    if name not in robot.solids:
        points = np.ascontiguousarray(robot.mesh[name].reshape(-1, 3))
        faces = np.arange(len(points)).reshape(-1, 3)
        shape = fcl.BVHModel()
        shape.beginModel(len(points), len(faces))
        shape.addSubModel(points, faces)
        shape.endModel()
        robot.solids[name] = fcl.CollisionObject(shape, fcl.Transform())
    robot.solids[name].setTransform(
        fcl.Transform(np.ascontiguousarray(pose[:3, :3]), np.ascontiguousarray(pose[:3, 3]))
    )
    return robot.solids[name]


def leg_distances(robot, frames, trunk_name, links):
    """Distance in metres from each hip link, thigh, shin and foot to the trunk.

    Returns one row per posture, shaped (postures, 2 legs, 4 links). An intersecting
    link reports a distance of zero or less.
    """
    import fcl

    gap = np.empty((len(frames[trunk_name]), 2, 4))
    for i in range(len(gap)):
        trunk = placed(robot, trunk_name, frames[trunk_name][i])
        for s, leg in enumerate(links):
            for k, name in enumerate(leg):
                gap[i, s, k] = fcl.distance(
                    placed(robot, name, frames[name][i]),
                    trunk,
                    fcl.DistanceRequest(),
                    fcl.DistanceResult(),
                )
    return gap
