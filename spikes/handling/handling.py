"""Where the converted robot is held: lifted by hand, hung for stage 3, tethered for stages 4 and 5.

    python spikes/handling/handling.py > spikes/handling/handling.txt

BRINGUP.md's rules say the robot is lifted by the body with both hands, never by the arm, and leave where
the hands go to stage 1, "from the body as converted". BUILD_PLAN section 8 has the robot hanging, feet
off the floor, in stage 3, and on a tether in stages 4 and 5. Whatever holds it must stay clear of the arm
and the legs in every stored posture, because stage 3 runs all of them and stages 4 and 5 run them on the
floor.

From hollow/robot.xml, in the trunk's frame (x forward, y left, z up, mm; the neck socket, where the arm
is mounted, at the origin), this works out:

- the centre of mass of the robot as converted, with the arm parked, in the walking stance;
- the envelope of the arm over every stored posture (the 91 passing targets and the pickup, park,
  overhead and fold clips) and of the legs over every stored stance (the targets' and the pickup's own
  legs, and upstream's initial posture), every vertex of every mesh;
- for each candidate place to hold the robot, the nearest any of those comes to it:
  - hand zones: the trunk's two side faces over the centre of mass;
  - lines from a point on the trunk, straight or at an angle: a sling's lines, a tether's line.

Distances are to mesh vertices, so they can overstate the clearance by up to the meshes' facet size (a
few mm). The legs while walking, under the policy, are not in the stored stances: a line clear of them by
a few mm here may not be clear of a walking leg.
"""

import csv
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(REPO / "spikes" / "falls"))
import falls  # noqa: E402

SIDE_Y = 55.0                     # the trunk's side faces, from its meshes
HAND_X = (-60.0, -20.0)           # a hand's width either side of the centre of mass
HAND_Z = (0.0, 86.0)              # from the trunk's lower edge to the top of its side faces there


def stored():
    arms, legs = [], []
    for r in csv.DictReader(open(REPO / "hollow" / "targets.csv", encoding="utf-8")):
        if r["pass"] == "1":
            arms.append({j: float(r[j + "_rad"]) for j in falls.ARM})
            legs.append({j: float(r[j + "_rad"]) for j in falls.LEGS})
    for clip in ("park", "pickup", "overhead", "fold_waypoint"):
        for r in csv.DictReader(open(REPO / "hollow" / f"{clip}.csv", encoding="utf-8")):
            arms.append({j: float(r[j + "_rad"]) for j in falls.ARM})
            if all(j + "_rad" in r for j in falls.LEGS):
                legs.append({j: float(r[j + "_rad"]) for j in falls.LEGS})
    legs.append(dict(falls.UPSTREAM_INIT))
    return arms, legs


class Body:
    def __init__(self):
        self.m = falls.load()
        self.d = mujoco.MjData(self.m)
        self.servos = falls.Servos(self.m, falls.torque_limits())
        self.trunk = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "trunk_assembly")
        self.arm = {mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, b) for b in falls.ARM_BODIES}
        self.legs = self.below("hip_roll_assembly") | self.below("hip_roll_assembly_2")

    def below(self, name):
        root = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, name)
        out = set()
        for b in range(self.m.nbody):
            x = b
            while x > 0 and x != root:
                x = self.m.body_parentid[x]
            if x == root:
                out.add(b)
        return out

    def pose(self, joints):
        for n, q in joints.items():
            self.d.qpos[self.servos.qadr[n]] = q
        self.d.qpos[3:7] = (1, 0, 0, 0)
        mujoco.mj_forward(self.m, self.d)

    def points(self, bodies):
        """Mesh vertices of the bodies, mm in the trunk's frame."""
        m, d = self.m, self.d
        R, p = d.xmat[self.trunk].reshape(3, 3), d.xpos[self.trunk]
        out = []
        for g in range(m.ngeom):
            if m.geom_bodyid[g] in bodies and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                mid = m.geom_dataid[g]
                v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
                out.append(((v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]) - p) @ R)
        return np.vstack(out) * 1000

    def com(self):
        R, p = self.d.xmat[self.trunk].reshape(3, 3), self.d.xpos[self.trunk]
        return (self.d.subtree_com[1] - p) @ R * 1000


def candidates(com):
    x0 = com[0]
    out = {}
    for side, y in (("left", SIDE_Y), ("right", -SIDE_Y)):
        for (x_lo, x_hi), where in ((HAND_X, "over the centre of mass"), ((-110.0, -70.0), "behind the hips"),
                                    ((-150.0, -110.0), "at the tail")):
            for z_lo, z_hi in ((0.0, 40.0), (40.0, HAND_Z[1])):
                out[f"hand zone, {side} side, {where}, z {z_lo:.0f} to {z_hi:.0f}"] = ("zone", ((x_lo, x_hi), y, (z_lo, z_hi)))
    for a in (45, 60):
        t = math.radians(a)
        out[f"tail top, line {a} deg back from vertical"] = ("line", (np.array([-150.0, 0, 100.0]),
                                                                      np.array([-math.sin(t), 0, math.cos(t)])))
        for side, y in (("left", SIDE_Y), ("right", -SIDE_Y)):
            out[f"{side} side's top edge over the centre of mass, line {a} deg out"] = (
                "line", (np.array([x0, y, HAND_Z[1]]), np.array([0, math.copysign(math.sin(t), y), math.cos(t)])))
    out["front top, line 45 deg forward"] = ("line", (np.array([40.0, 0, 100.0]), np.array([math.sin(math.radians(45)), 0,
                                                                                            math.cos(math.radians(45))])))
    out["straight up over the centre of mass"] = ("line", (np.array([x0, com[1], 108.0]), np.array([0.0, 0.0, 1.0])))
    for x in (x0, -80.0, -100.0, -120.0):
        out[f"post straight down under the belly at x {x:.0f}, y 0"] = ("line", (np.array([x, 0.0, -35.0]),
                                                                                np.array([0.0, 0.0, -1.0])))
    return out


def nearest(kind, shape, P):
    if kind == "zone":
        (x_lo, x_hi), y, (z_lo, z_hi) = shape
        q = np.clip(P, (x_lo, y, z_lo), (x_hi, y, z_hi))
        return float(np.linalg.norm(P - q, axis=1).min())
    o, u = shape
    rel = P - o
    t = np.clip(rel @ u, 5.0, 800.0)          # from 5 mm off the body, to 0.8 m
    return float(np.linalg.norm(rel - t[:, None] * u, axis=1).min())


def main():
    body = Body()
    arms, legs = stored()
    park = {j: float(next(csv.DictReader(open(REPO / "hollow" / "park.csv", encoding="utf-8")))[j + "_rad"]) for j in falls.ARM}
    body.pose(dict(falls.UPSTREAM_INIT) | park)
    com = body.com()
    print(f"Robot as converted, {body.m.body_subtreemass[1]:.3f} kg, walking stance, arm parked.")
    print(f"Centre of mass in the trunk's frame: x {com[0]:.1f}, y {com[1]:.1f}, z {com[2]:.1f} mm "
          "(x forward, y left, z up; the neck socket at the origin)")
    parked = body.points(body.arm)
    print(f"The parked arm: y {parked[:, 1].min():.0f} to {parked[:, 1].max():.0f} mm, z {parked[:, 2].min():.0f} to "
          f"{parked[:, 2].max():.0f} mm (the trunk's side faces are at y +-{SIDE_Y:.0f}, its top at z 108)")
    cands = candidates(com)
    near_arm = {k: math.inf for k in cands}
    near_park = {k: math.inf for k in cands}
    near_leg = {k: math.inf for k in cands}
    for k, (kind, shape) in cands.items():
        near_park[k] = nearest(kind, shape, parked)
    for a in arms:
        body.pose(a)
        P = body.points(body.arm)
        for k, (kind, shape) in cands.items():
            near_arm[k] = min(near_arm[k], nearest(kind, shape, P))
    for leg in legs:
        body.pose(leg)
        P = body.points(body.legs)
        for k, (kind, shape) in cands.items():
            near_leg[k] = min(near_leg[k], nearest(kind, shape, P))
    print(f"\n{len(arms)} stored arm postures, {len(legs)} stored stances. Nearest approach, mm:")
    print(f"{'place':66s} {'arm, any':>8s} {'parked':>7s} {'legs':>6s}")
    for k in cands:
        print(f"{k:66s} {near_arm[k]:8.1f} {near_park[k]:7.1f} {near_leg[k]:6.1f}")


if __name__ == "__main__":
    main()
