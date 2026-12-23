"""Spike (throwaway), question 3 part 2: one cable route from the yaw servo's plug into the trunk, checked.

    python spikes/mount_access/route.py            # prints the route and its clearances, writes route.csv
    python spikes/mount_access/route.py --quick    # fixed parts and the standing posture only

The route goes down from the plug, forward under the turning stage along the sloped top of the
mount's upright, over its front edge, down its front face, through the roof opening in front of
the upright, past the open front of the neck socket and into the body in front of trunk_bottom.
It is drawn as straight runs joined by arcs of radius BEND. The cable is a round tube of radius
CABLE_R, which encloses a flat three-wire servo cable of about 3.6 x 1.2 mm (assumed). It is
checked with fcl against every fixed part, and against the arm and the legs in every stored
posture of the study (targets, pickup, fold, overhead, park, the viewer's assembly pose) and
over a grid of hip joint angles. Lengths in mm in the trunk frame.
"""
import csv
import sys
import numpy as np
import trimesh
import common
import plugs

CABLE_R = 1.8      # half the width of a flat 3-wire cable of 3.6 mm (assumed)
BEND = 5.0         # bend radius at every corner (assumed minimum for such a cable)
PLUG_Y = (-4.4, 4.6)  # centres of the two plugs; the route below starts from the right one


def slope_z(x):
    """Top surface of the mount's upright in front of the yaw servo: (15.5, 105) to (-36, 127.5).

    That is the mount before 2026-12-23. Its front is lower since then (parts.UPRIGHT_PROFILE_MM), so the route kept here stays further from it.
    """
    return 105.0 + (15.5 - x) * 22.5 / 51.5


EDGE = (15.5, 105.0)  # the upright's front top edge, (x, z)
OFF = 5.0             # the cable's centre stays this far from the sloped top and goes round the edge at this radius
DOWN_X = EDGE[0] + OFF


def corners(y):
    lift = OFF / np.cos(np.arctan(22.5 / 51.5))  # vertical offset of a line 5 mm from the slope
    return np.array([
        [-13.0, y, 128.9],                         # the plug's lower end
        [-13.0, y, slope_z(-13.0) + lift],         # straight down
        [DOWN_X, y, slope_z(DOWN_X) + lift],       # forward along the sloped top, under the turning stage; the arc here is centred on the edge
        [DOWN_X, y, 38.0],                         # down the front face, the roof opening, past trunk_top's front, into the body
    ])


def fillet(P, R=BEND, step=0.5):
    """The polyline through P with each inner corner replaced by an arc of radius R; sampled every step mm. Also the bend angles."""
    pts = [P[0]]
    bends = []
    for a, b, c in zip(P[:-2], P[1:-1], P[2:]):
        u, v = (b - a) / np.linalg.norm(b - a), (c - b) / np.linalg.norm(c - b)
        theta = np.arccos(np.clip(u @ v, -1, 1))
        bends.append(np.degrees(theta))
        t = R * np.tan(theta / 2)
        p0, p1 = b - u * t, b + v * t
        pts.append(p0)
        n = (v - u) / np.linalg.norm(v - u)
        centre = b + n * R / np.cos(theta / 2)
        for s in np.linspace(0, 1, 12)[1:-1]:
            w = (1 - s) * (p0 - centre) + s * (p1 - centre)
            pts.append(centre + R * w / np.linalg.norm(w))
        pts.append(p1)
    pts.append(P[-1])
    out = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / step)))
        out += [a + (b - a) * k / n for k in range(1, n + 1)]
    return np.array(out), bends


def tube(path, r=CABLE_R):
    """A triangle mesh of capsules along the path (one per segment), for fcl."""
    parts = []
    for a, b in zip(path[:-1], path[1:]):
        L = np.linalg.norm(b - a)
        if L < 1e-6:
            continue
        c = trimesh.creation.capsule(height=L, radius=r, count=[6, 6])
        z = (b - a) / L
        T = trimesh.geometry.align_vectors([0, 0, 1], z)
        T[:3, 3] = (a + b) / 2
        c.apply_transform(T)
        parts.append(c)
    return trimesh.util.concatenate(parts)


def stored_postures():
    """Every stored posture of the study, rows of 17 angles in radians (10 leg joints, 6 arm joints, jaw)."""
    common.robot_model  # noqa
    common.stub_collision(); common.ensure_stock()
    import model
    model.HERE = common.ROOT / 'hollow'
    import postures
    return postures.clip_rows(), postures.LEGS, postures.JOINTS


class Moving:
    """The arm's and the legs' meshes as fcl objects in their geom frames, posed by setting transforms (one model load)."""

    def __init__(self, legs, joints):
        import fcl
        import mujoco
        self.m, self.d = common.posed()
        self.names = list(legs) + list(joints) + ['gripper']
        self.trunk = self.m.body('trunk_assembly').id
        self.objects = {}
        for g in range(self.m.ngeom):
            if self.m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            body = self.m.body(self.m.geom_bodyid[g]).name
            if body not in common.ARM_BODIES + common.LEG_BODIES:
                continue
            mid = self.m.geom_dataid[g]
            v = 1000 * self.m.mesh_vert[self.m.mesh_vertadr[mid]:self.m.mesh_vertadr[mid] + self.m.mesh_vertnum[mid]]
            f = self.m.mesh_face[self.m.mesh_faceadr[mid]:self.m.mesh_faceadr[mid] + self.m.mesh_facenum[mid]]
            shape = fcl.BVHModel()
            shape.beginModel(len(v), len(f))
            shape.addSubModel(np.ascontiguousarray(v, float), np.ascontiguousarray(f, np.int64))
            shape.endModel()
            self.objects[g] = (f"{body}/{self.m.mesh(mid).name}#{g}", body, fcl.CollisionObject(shape, fcl.Transform()), v.min(0), v.max(0))

    def pose(self, row):
        import mujoco
        for n, q in zip(self.names, row):
            self.d.qpos[self.m.joint(n).qposadr[0]] = q
        mujoco.mj_kinematics(self.m, self.d)
        R0, p0 = self.d.xmat[self.trunk].reshape(3, 3), self.d.xpos[self.trunk]
        self.frames = {}
        for g in self.objects:
            R = R0.T @ self.d.geom_xmat[g].reshape(3, 3)
            t = 1000 * R0.T @ (self.d.geom_xpos[g] - p0)
            self.frames[g] = (R, t)

    def nearest(self, tube_obj, tube_box, kind, margin=25.0):
        import fcl
        best = (np.inf, None)
        bodies = common.ARM_BODIES if kind == 'arm' else common.LEG_BODIES
        for g, (key, body, obj, vlo, vhi) in self.objects.items():
            if body not in bodies:
                continue
            R, t = self.frames[g]
            corners = np.array([[a, b, c] for a in (vlo[0], vhi[0]) for b in (vlo[1], vhi[1]) for c in (vlo[2], vhi[2])]) @ R.T + t
            if np.any(corners.max(0) < tube_box[0] - margin) or np.any(corners.min(0) > tube_box[1] + margin):
                continue
            obj.setTransform(fcl.Transform(np.ascontiguousarray(R), np.ascontiguousarray(t)))
            if fcl.collide(obj, tube_obj, fcl.CollisionRequest(), fcl.CollisionResult()):
                c = 0.0
            else:
                c = float(fcl.distance(obj, tube_obj, fcl.DistanceRequest(), fcl.DistanceResult()))
            if c < best[0]:
                best = (c, key)
        return best


def main(quick=False):
    P = corners(PLUG_Y[0])
    path, bends = fillet(P)
    length = np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))
    print("corners (mm):")
    for p in P:
        print(f"    ({p[0]:6.1f}, {p[1]:5.1f}, {p[2]:6.1f})")
    print(f"bends {', '.join(f'{b:.0f}' for b in bends)} deg, all at radius {BEND} mm; length from the plug's end to z = {P[-1][2]:.0f}: {length:.0f} mm")
    T = tube(path[2:])  # from 1 mm below the plug's end
    M = common.meshes()
    fixed = common.group(M, 'frame') + common.group(M, 'shell_top') + common.group(M, 'shell_rest') + common.group(M, 'mount') + common.group(M, 'servo')
    rows = []
    for k in fixed:
        c = common.clearance(T, M[k])
        rows.append((c, common.short(k)))
    rows.sort()
    print("fixed parts, nearest first:")
    for c, k in rows[:6]:
        print(f"    {k:40s} {c:6.2f} mm")
    # where the route passes the roof and the socket
    roof = path[(path[:, 2] > 104.9) & (path[:, 2] < 107.9)]
    print(f"at the roof (z 104.9-107.9) the cable's centre is at x {roof[:, 0].min():.1f}..{roof[:, 0].max():.1f}: its surface is {26.0 - roof[:, 0].max() - CABLE_R:.1f} mm "
          f"from the opening's front edge")
    import plugs as pl
    worst = (np.inf, None)
    for yaw in range(-108, 109, 2):
        for k in common.group(M, 'stage'):
            S = M[k].copy(); S.apply_transform(pl.turn(yaw))
            c = common.clearance(T, S)
            if c < worst[0]:
                worst = (c, yaw, common.short(k))
    print(f"turning stage over yaw -108..108: nearest {worst[0]:.2f} mm ({worst[2]} at {worst[1]} deg)")
    out = [{"what": "fixed", "posture": "", "clearance_mm": f"{rows[0][0]:.2f}", "nearest": rows[0][1]}]
    if not quick:
        clips, legs, joints = stored_postures()
        mover = Moving(legs, joints)
        tube_obj = common.fcl_object(T)
        import fcl
        tube_obj.setTransform(fcl.Transform())
        worst = {}
        for name, q in clips.items():
            for i, row in enumerate(q):
                mover.pose(row)
                for kind in ('arm', 'legs'):
                    c, k = mover.nearest(tube_obj, T.bounds, kind)
                    if c < worst.get((name, kind), (np.inf,))[0] or (name, kind) not in worst:
                        worst[(name, kind)] = (c, k, i)
        for (name, kind), (c, k, i) in sorted(worst.items()):
            print(f"    {name:9s} {kind:5s} nearest {c:7.2f} mm ({'none within 25 mm' if k is None else common.short(k)}, frame {i}, {len(clips[name])} frames)")
            out.append({"what": kind, "posture": name, "clearance_mm": f"{c:.2f}" if np.isfinite(c) else "> 25", "nearest": "" if k is None else common.short(k)})
        import pose_test
        best = (np.inf, None)
        for yaw in np.deg2rad([-30, -15, 0, 15, 30]):
            for roll in np.deg2rad([-25, -12, 0, 12, 25]):
                for pitch in np.deg2rad([-70, -35, 0, 30]):
                    row = np.r_[pose_test.REF.ravel(), np.zeros(7)]
                    row[[0, 5]], row[[1, 6]], row[[2, 7]] = yaw, roll, pitch
                    mover.pose(row)
                    c, k = mover.nearest(tube_obj, T.bounds, 'legs')
                    if c < best[0]:
                        best = (c, k)
        print(f"    hip joints over yaw +-30, roll +-25, pitch -70..30 deg (100 combinations): nearest leg part {best[0]:.2f} mm ({'none within 25 mm' if best[1] is None else common.short(best[1])})")
        out.append({"what": "legs", "posture": "hip joint grid", "clearance_mm": f"{best[0]:.2f}" if np.isfinite(best[0]) else "> 25", "nearest": "" if best[1] is None else common.short(best[1])})
    with open(common.SPIKE / 'route.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, list(out[0]), lineterminator='\n')
        w.writeheader(); w.writerows(out)
    np.save(common.BUILD / 'route_path.npy', path)


if __name__ == '__main__':
    main('--quick' in sys.argv)
