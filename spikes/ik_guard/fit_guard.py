"""Fit the guard's shapes to the model's meshes and write guard_data.json (offline, on a PC).

    python spikes/ik_guard/fit_guard.py             # write guard_data.json and fit.txt
    python spikes/ik_guard/fit_guard.py --explore   # compare capsule counts and polytope frames

Every arm body (shoulder yaw link to moving jaw) gets one or more capsules. Each triangle
of the body's meshes is given to one capsule, and the capsule's radius is the largest
distance of that triangle's vertices from its axis. A capsule is convex, so a triangle
whose three vertices are inside it is inside it. Bodies that do not move with the arm
(trunk, mount, yaw servo, parking pad, and each leg link) get a polytope with 26 faces:
a box with every edge and corner bevelled, each face pushed out to the outermost vertex.
It contains the convex hull of the mesh, and so the mesh.

The enclosure is then checked from scratch, and the looseness (overshoot) measured: the
largest distance from a point on the shape's surface to the mesh, sampled.
"""

import argparse
import json
import sys
from itertools import product
from pathlib import Path

import numpy as np
from scipy.cluster.vq import kmeans2
from scipy.optimize import minimize
from scipy.spatial import ConvexHull, HalfspaceIntersection
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402

OUT = common.SPIKE / "guard_data.json"
REPORT = common.SPIKE / "fit.txt"
# Most capsules per arm body. best_capsules splits greedily and keeps the count, up to this,
# whose union is smallest. More capsules fit tighter and cost a little time.
CAPSULES = {name: 4 for name in common.ARM_BODIES}
# Capsules whose axes are given and not searched, (a, b) in mm in the body's frame. The smallest
# union is not the best guard: for the forearm link of 2026-12-23 it bulges where the folded
# gripper meets the forearm, and the guard then refused 60 of the study's 91 postures and three
# more of stage 2's motions. These are the axes found for the link before it, which refuse 55.
# The radii are fitted to the present triangles all the same, so everything stays enclosed.
AXES_MM = {
    "forearm_pitch_linkage": (
        ((93.578, -53.178, 5.063), (97.931, -50.440, 10.612), 22.5),
        ((22.724, -4.862, 0.631), (74.307, -39.978, 11.555), 36.2),
        ((21.561, -0.398, 37.521), (60.450, -26.228, 24.044), 33.6),
        ((80.212, -61.033, 18.379), (86.840, -44.254, 26.620), 29.8),
    ),
}
# Polytopes per body that does not move with the arm (1 each unless listed).
POLYTOPES = {}
SUBDIVIDE = 0.004  # metres: longest triangle edge when fitting
DIRECTIONS = np.array([v for v in product((-1, 0, 1), repeat=3) if any(v)], float)
DIRECTIONS /= np.linalg.norm(DIRECTIONS, axis=1)[:, None]
NEIGHBOURS = {(0, 1), (1, 2), (2, 3), (3, 4), (4, 5), (5, 6)}
RESERVE_DEG = 2.0
JAW_RANGE_DEG = (-10.0, 100.0)  # the model's range of the jaw joint
WRIST_BAND_DEG = (-117.5, -115.0)  # hollow/README.md: the stock gripper and wrist link cross here


def frame(model, body):
    """4x4 transform of a body in its parent at joint angle zero."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(np.roll(model.body_quat[body], -1)).as_matrix()
    T[:3, 3] = model.body_pos[body]
    return T


def site_frame(model, site):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(np.roll(model.site_quat[site], -1)).as_matrix()
    T[:3, 3] = model.site_pos[site]
    return T


# ---------------------------------------------------------------- capsules
def point_segment(points, a, b):
    d = b - a
    t = np.clip((points - a) @ d / max(d @ d, 1e-18), 0.0, 1.0)
    return np.linalg.norm(points - (a + t[:, None] * d), axis=1)


def subdivide(triangles, edge):
    """Split every triangle at the middle of its longest edge until no edge is longer than edge.

    The pieces lie inside the triangle they come from, so a shape that holds every piece
    holds the triangle. CAD meshes have long thin triangles across flat faces; without
    this, one such triangle forces whichever capsule takes it to span the whole face.
    """
    t = triangles
    while True:
        e = np.stack([np.linalg.norm(t[:, 1] - t[:, 0], axis=1), np.linalg.norm(t[:, 2] - t[:, 1], axis=1), np.linalg.norm(t[:, 0] - t[:, 2], axis=1)], 1)
        big = e.max(axis=1) > edge
        if not big.any():
            return t
        k = e[big].argmax(axis=1)
        s = t[big]
        i = np.arange(len(s))
        a, b, c = s[i, k], s[i, (k + 1) % 3], s[i, (k + 2) % 3]
        m = (a + b) / 2
        t = np.concatenate([t[~big], np.stack([a, m, c], 1), np.stack([m, b, c], 1)])


def fit_capsule(points, iterations=3000):
    """Segment a-b and radius of a small capsule around the points (volume minimised by Nelder-Mead)."""
    hull = points[ConvexHull(points).vertices] if len(points) > 4 else points
    centre = hull.mean(0)
    axis = np.linalg.svd(hull - centre)[2][0]
    t = (hull - centre) @ axis
    radius0 = np.linalg.norm((hull - centre) - np.outer(t, axis), axis=1).max()
    start = np.r_[centre + axis * (t.min() + radius0 * 0.5), centre + axis * (t.max() - radius0 * 0.5)]

    def volume(x):
        a, b = x[:3], x[3:]
        r = point_segment(hull, a, b).max()
        return np.pi * r * r * np.linalg.norm(b - a) + 4.0 / 3.0 * np.pi * r ** 3

    best = start
    for _ in range(2):
        found = minimize(volume, best, method="Nelder-Mead", options=dict(xatol=1e-6, fatol=1e-12, maxiter=iterations))
        best = found.x
    a, b = best[:3], best[3:]
    if np.linalg.norm(b - a) < 1e-4:  # keep a proper segment
        b = a + axis * 1e-4
    return a, b, point_segment(hull, a, b).max()


def fit_capsules(triangles, count, seed=0, rounds=6):
    """count capsules over the (subdivided) triangles. Each triangle belongs to one capsule, which holds its three vertices.

    Triangles are first grouped by k-means on their centres; then, in turn, a capsule is
    fitted to each group and each triangle moves to the capsule whose axis is nearest to
    its farthest vertex.
    """
    centres = triangles.mean(axis=1)
    if count == 1:
        label = np.zeros(len(triangles), int)
    else:
        _, label = kmeans2(centres, count, seed=seed, minit="++")
    caps = None
    flat = triangles.reshape(-1, 3)
    for _ in range(rounds):
        caps = []
        for k in range(count):
            mine = triangles[label == k].reshape(-1, 3)
            if len(mine) < 12:
                mine = flat
            caps.append(fit_capsule(np.unique(mine, axis=0)))
        far = np.stack([point_segment(flat, a, b).reshape(-1, 3).max(axis=1) for a, b, _ in caps], axis=1)
        new = far.argmin(axis=1)
        if np.array_equal(new, label):
            break
        label = new
    # Final radii: exactly what the assigned triangles need.
    out = []
    for k, (a, b, _) in enumerate(caps):
        mine = triangles[label == k].reshape(-1, 3)
        r = point_segment(mine, a, b).max() if len(mine) else 1e-4
        out.append((a, b, r * (1 + 1e-9) + 1e-7))
    return out, label


def union_volume(caps, probe, box_volume):
    """Volume of a union of capsules, by counting probe points (uniform in a box of box_volume) inside any."""
    inside = np.zeros(len(probe), bool)
    for a, b, r in caps:
        inside |= point_segment(probe, a, b) <= r
    return box_volume * inside.mean()


def capsules_on(axes, triangles, probes=300000):
    """Capsules on the given axes, (a, b, rough radius) in mm: what best_capsules returns.

    Each triangle goes to the capsule that it stands out of least; then each radius is what its triangles need.
    """
    flat = triangles.reshape(-1, 3)
    lines = [(np.array(a) / 1000, np.array(b) / 1000, r / 1000) for a, b, r in axes]
    far = np.stack([point_segment(flat, a, b).reshape(-1, 3).max(axis=1) for a, b, _ in lines], axis=1)
    label = (far - [r for _, _, r in lines]).argmin(axis=1)
    if len(np.unique(label)) < len(lines):
        raise ValueError("an axis holds no triangle")
    caps = [(a, b, far[label == k, k].max() * (1 + 1e-9) + 1e-7) for k, (a, b, _) in enumerate(lines)]
    reach = max(r for _, _, r in caps)
    low, high = flat.min(0) - 2 * reach, flat.max(0) + 2 * reach
    probe = np.random.default_rng(0).uniform(low, high, size=(probes, 3))
    return caps, label, union_volume(caps, probe, float(np.prod(high - low)))


def fitted_capsules(name, triangles):
    """A body's capsules: on its given axes, or by greedy splitting."""
    return capsules_on(AXES_MM[name], triangles) if name in AXES_MM else best_capsules(triangles, CAPSULES[name])


def best_capsules(triangles, count, probes=300000):
    """count capsules by greedy splitting, judged by the volume of their union.

    At each round, every capsule is tried: its triangles are divided by the 1/3, 1/2 and 2/3
    quantiles of their centres along each of the three principal axes of those centres, and
    both parts get a new capsule. The split that leaves the smallest union is kept, even if
    the union grows, and the round with the smallest union over all rounds is returned. The
    union's volume is counted on the same random points throughout. Returns the capsules,
    each triangle's capsule, and the union volume (m3).
    """
    flat = triangles.reshape(-1, 3)
    groups = [np.arange(len(triangles))]
    caps = [fit_capsule(np.unique(flat, axis=0))]
    rng = np.random.default_rng(0)
    low, high = flat.min(0) - caps[0][2], flat.max(0) + caps[0][2]  # no capsule here reaches further
    probe = rng.uniform(low, high, size=(probes, 3))
    box = float(np.prod(high - low))
    rounds = [(union_volume(caps, probe, box), list(groups), list(caps))]
    while len(groups) < count:
        best = None
        for k, idx in enumerate(groups):
            centres = triangles[idx].mean(axis=1)
            for axis in np.linalg.svd(centres - centres.mean(0), full_matrices=False)[2]:
                t = centres @ axis
                for fraction in (1 / 3, 1 / 2, 2 / 3):
                    low_side = t <= np.quantile(t, fraction)
                    if low_side.sum() < 4 or (~low_side).sum() < 4:
                        continue
                    parts = [idx[low_side], idx[~low_side]]
                    fitted = [fit_capsule(np.unique(triangles[part].reshape(-1, 3), axis=0)) for part in parts]
                    trial = caps[:k] + fitted + caps[k + 1:]
                    v = union_volume(trial, probe, box)
                    if best is None or v < best[0]:
                        best = (v, k, parts, fitted)
        if best is None:
            break
        v, k, parts, fitted = best
        groups[k:k + 1] = parts
        caps[k:k + 1] = fitted
        rounds.append((v, list(groups), list(caps)))
    volume, groups, caps = min(rounds, key=lambda round_: round_[0])
    label = np.empty(len(triangles), int)
    for k, idx in enumerate(groups):
        label[idx] = k
    out = []
    for k, (a, b, _) in enumerate(caps):
        mine = triangles[label == k].reshape(-1, 3)
        out.append((a, b, point_segment(mine, a, b).max() * (1 + 1e-9) + 1e-7))
    return out, label, volume

def capsule_volume(caps):
    return sum(np.pi * r * r * np.linalg.norm(b - a) + 4 / 3 * np.pi * r ** 3 for a, b, r in caps)


def capsule_surface_samples(a, b, r, count):
    rng = np.random.default_rng(0)
    d = b - a
    length = np.linalg.norm(d)
    u = d / length
    v = np.linalg.svd(u[None])[2][1:]
    side = 2 * np.pi * r * length
    caps = 4 * np.pi * r * r
    n_side = int(count * side / (side + caps))
    t = rng.random(n_side)
    phi = rng.random(n_side) * 2 * np.pi
    pts = [a + np.outer(t * length, u) + r * (np.outer(np.cos(phi), v[0]) + np.outer(np.sin(phi), v[1]))]
    sphere = rng.normal(size=(count - n_side, 3))
    sphere /= np.linalg.norm(sphere, axis=1)[:, None]
    ends = np.where((sphere @ u)[:, None] > 0, b, a)  # the half facing +u sits on b, the other on a
    pts.append(ends + r * sphere)
    return np.concatenate(pts)


# ---------------------------------------------------------------- polytopes
def kdop(points, rotation):
    """26 planes n.x <= d around the points; the directions are fixed in the given frame."""
    normals = DIRECTIONS @ rotation.T
    d = (points @ normals.T).max(axis=0)
    return normals, d * 1.0 + 1e-7


def kdop_vertices(normals, d, inside):
    hs = HalfspaceIntersection(np.c_[normals, -d], inside)
    return hs.intersections[ConvexHull(hs.intersections).vertices]


def polytope_volume(normals, d, inside):
    return ConvexHull(kdop_vertices(normals, d, inside)).volume


def best_kdop(points):
    """The 26-DOP in the body's own axes or in the principal axes of the points, whichever is smaller."""
    hull = points[ConvexHull(points).vertices]
    centre = hull.mean(0)
    pca = np.linalg.svd(hull - centre)[2].T
    if np.linalg.det(pca) < 0:
        pca[:, 2] *= -1
    options = [("body axes", np.eye(3)), ("principal axes", pca)]
    scored = []
    for name, rotation in options:
        n, d = kdop(hull, rotation)
        scored.append((polytope_volume(n, d, centre), name, n, d))
    scored.sort(key=lambda s: s[0])
    return scored[0][1:], centre, hull


def polytope_surface_samples(normals, d, inside, count):
    import trimesh

    v = kdop_vertices(normals, d, inside)
    mesh = trimesh.Trimesh(v, ConvexHull(v).simplices)
    return trimesh.sample.sample_surface(mesh, count, seed=0)[0]


def split_kdops(triangles, count, seed=0):
    """count 26-DOPs over the triangles, grouped by k-means on their centres: (normals, offsets, inside point, own triangles)."""
    label = np.zeros(len(triangles), int) if count == 1 else kmeans2(triangles.mean(axis=1), count, seed=seed, minit="++")[1]
    out = []
    for k in range(count):
        own = triangles[label == k]
        points = np.unique(own.reshape(-1, 3), axis=0)
        (axes, n, d), centre, _ = best_kdop(points)
        out.append((n, d, centre, own))
    return out


def union_samples(caps, count):
    """Points on the surface of a union of capsules (each capsule's surface outside the others)."""
    samples = []
    for k, (a, b, r) in enumerate(caps):
        pts = capsule_surface_samples(a, b, r, count)
        others = [point_segment(pts, a2, b2) - r2 for j, (a2, b2, r2) in enumerate(caps) if j != k]
        if others:
            pts = pts[np.min(others, axis=0) > 0]
        samples.append(pts)
    return np.concatenate(samples)


def union_samples_kdop(pieces, count):
    samples = []
    for k, (n, d, c, _) in enumerate(pieces):
        pts = polytope_surface_samples(n, d, c, count)
        others = [(pts @ n2.T - d2).max(axis=1) for j, (n2, d2, _, _) in enumerate(pieces) if j != k]
        if others:
            pts = pts[np.min(others, axis=0) > 1e-9]
        samples.append(pts)
    return np.concatenate(samples)


# ---------------------------------------------------------------- distances to a mesh
class MeshDistance:
    def __init__(self, triangles):
        import fcl

        points = np.ascontiguousarray(triangles.reshape(-1, 3))
        shape = fcl.BVHModel()
        shape.beginModel(len(points), len(points) // 3)
        shape.addSubModel(points, np.arange(len(points)).reshape(-1, 3))
        shape.endModel()
        self.mesh = fcl.CollisionObject(shape, fcl.Transform())
        self.ball = fcl.CollisionObject(fcl.Sphere(1e-9), fcl.Transform())

    def __call__(self, points):
        import fcl

        out = np.empty(len(points))
        for i, p in enumerate(points):
            self.ball.setTransform(fcl.Transform(np.asarray(p, float)))
            out[i] = fcl.distance(self.ball, self.mesh, fcl.DistanceRequest(), fcl.DistanceResult())
        return out


# ---------------------------------------------------------------- the model
def body_triangles(robot, model):
    """Triangles of each body, in the body's frame. The seat copies of HollowRobot are left out."""
    out = {}
    for group, tris in robot.mesh.items():
        if group.endswith("@seat"):
            continue
        name = model.body(robot.body[group]).name
        out.setdefault(name, []).append(tris)
    return {k: np.concatenate(v) for k, v in out.items()}


def build(explore=False):
    import mujoco
    import legs
    import loads
    import params
    import pose_test

    robot = common.robot()
    model = robot.model
    data = mujoco.MjData(model)
    tris = body_triangles(robot, model)
    # Mount and yaw servo are one body in the model; give each its own polytope.
    upper = {g: robot.mesh[g] for g in ("shoulder_mount", "shoulder_yaw_case")}
    assert np.allclose(frame(model, model.body("upper_mount").id), np.eye(4))  # its frame is the trunk's

    # Kinematics of the arm.
    joint_bodies = [model.jnt_bodyid[model.joint(j).id] for j in common.ARM_JOINTS]
    Rs, ps = [], []
    for k, body in enumerate(joint_bodies):
        T = frame(model, body)
        if k == 0:  # the yaw link's parent is the upper mount, fixed on the trunk
            T = frame(model, model.body("upper_mount").id) @ T
        Rs.append(T[:3, :3].tolist())
        ps.append(T[:3, 3].tolist())
    tool = site_frame(model, model.site("gripperframe").id)
    jaw = frame(model, model.body("moving_jaw_so101_v1").id)
    low, high = common.limits_deg()
    arm = dict(R=Rs, p=ps, tool_R=tool[:3, :3].tolist(), tool_p=tool[:3, 3].tolist(), jaw_R=jaw[:3, :3].tolist(), jaw_p=jaw[:3, 3].tolist(),
               low_deg=low.tolist(), high_deg=high.tolist(), jaw_low_deg=JAW_RANGE_DEG[0] + RESERVE_DEG, jaw_high_deg=JAW_RANGE_DEG[1] - RESERVE_DEG,
               wrist_roll_band_deg=[WRIST_BAND_DEG[0] - RESERVE_DEG, WRIST_BAND_DEG[1] + RESERVE_DEG])

    # Masses. Bodies fixed to the trunk are lumped; legs and arm keep their own.
    trunk = model.body("trunk_assembly").id
    fixed = [b for b in range(model.nbody) if model.body_mass[b] > 1e-6 and model.body(b).name in ("trunk_assembly", "upper_mount", "park_pad", "trunk")]
    mujoco.mj_kinematics(model, data)
    R0, p0 = data.xmat[trunk].reshape(3, 3), data.xpos[trunk]
    moment = np.zeros(3)
    for b in fixed:
        centre = (data.xipos[b] - p0) @ R0
        moment += model.body_mass[b] * centre
    fixed_m = float(model.body_mass[fixed].sum())
    arm_ids = [model.body(n).id for n in common.ARM_BODIES]
    leg_ids = [model.body(n).id for n in common.LEG_BODIES]
    unaccounted = set(range(model.nbody)) - set(fixed) - set(arm_ids) - set(leg_ids)
    left_over = sum(model.body_mass[b] for b in unaccounted)
    assert left_over < 1e-8, left_over  # only the massless base and the 1e-9 kg marker bodies remain
    empty, loaded = loads.stock_baseline()
    mass = dict(arm_m=model.body_mass[arm_ids].tolist(), arm_c=model.body_ipos[arm_ids].tolist(), fixed_m=fixed_m, fixed_c=(moment / fixed_m).tolist(),
                payload_kg=params.PAYLOAD_KG, baseline_Nm=[empty, loaded], margin_min=0.005)

    # Legs.
    leg_R, leg_p = [], []
    for k, body in enumerate(leg_ids):
        T = frame(model, body)
        leg_R.append(T[:3, :3].tolist())
        leg_p.append(T[:3, 3].tolist())
    sole = {}
    site = {}
    for side in legs.SIDES:
        steps, _, _, geom, s = legs.specs(side)
        sole[side] = (legs.SOLE @ geom[:3, :3].T + geom[:3, 3]).tolist()
        site[side] = s.tolist()
    leg_data = dict(R=leg_R, p=leg_p, m=model.body_mass[leg_ids].tolist(), c=model.body_ipos[leg_ids].tolist(),
                    site_left=site["left"], site_right=site["right"], sole_left=sole["left"], sole_right=sole["right"],
                    anchor_left=pose_test.ANCHOR[0].tolist())

    lines = []
    say = lambda text: (print(text, flush=True), lines.append(text))

    # Capsules, fitted to the triangles split down to SUBDIVIDE edges.
    fine = {name: subdivide(tris[name], SUBDIVIDE) for name in common.ARM_BODIES}
    if explore:
        for name in common.ARM_BODIES:
            for count in (1, 2, 3, 4):
                caps, _, union = best_capsules(fine[name], count)
                say(f"{name:24s} {len(caps)} capsules: union volume {1e6 * union:7.1f} cm3, radii " + ", ".join(f"{1000 * r:.1f}" for _, _, r in caps) + " mm")
    cap_body, cap_a, cap_b, cap_r = [], [], [], []
    say(f"Capsules (radius, length, mm), fitted to triangles split to edges of at most {1000 * SUBDIVIDE:.0f} mm; enclosure and overshoot:")
    for index, name in enumerate(common.ARM_BODIES):
        triangles = fine[name]
        caps, label, union = fitted_capsules(name, triangles)
        # Enclosure, from scratch: every piece of every triangle has its three vertices in its capsule.
        worst = -np.inf
        for k, (a, b, r) in enumerate(caps):
            mine = triangles[label == k].reshape(-1, 3)
            if len(mine):
                worst = max(worst, (point_segment(mine, a, b) - r).max())
        assert worst <= 0, (name, worst)
        # And every vertex of the original mesh is in some capsule.
        original = tris[name].reshape(-1, 3)
        inside_any = np.min([point_segment(original, a, b) - r for a, b, r in caps], axis=0)
        assert inside_any.max() <= 0
        # Overshoot: distance from the union's surface to the mesh, sampled.
        gap = MeshDistance(tris[name])(union_samples(caps, 1000))
        hull_volume = ConvexHull(np.unique(original, axis=0)).volume
        say(f"  {name:24s} " + "; ".join(f"r {1000 * r:.1f} L {1000 * np.linalg.norm(b - a):.1f}" for a, b, r in caps)
            + f" | every triangle inside (worst vertex {1000 * worst:+.4f} mm) | overshoot max {1000 * gap.max():.1f} mm, mean {1000 * gap.mean():.1f} mm"
            + f" | union volume {1e6 * union:.0f} cm3 vs convex hull {1e6 * hull_volume:.0f} cm3")
        for a, b, r in caps:
            cap_body.append(index)
            cap_a.append(a.tolist())
            cap_b.append(b.tolist())
            cap_r.append(float(r))

    # Polytopes.
    pad = model.body("park_pad").id
    T = frame(model, pad)
    bodies = [("trunk", "trunk", tris["trunk_assembly"]), ("shoulder_mount", "trunk", upper["shoulder_mount"]),
              ("shoulder_yaw_case", "trunk", upper["shoulder_yaw_case"]), ("park_pad", "trunk", tris["park_pad"] @ T[:3, :3].T + T[:3, 3])]
    bodies += [(name, k, tris[name]) for k, name in enumerate(common.LEG_BODIES)]
    if explore:
        for name, where, triangles in bodies:
            for count in (1, 2, 3):
                pieces = split_kdops(subdivide(triangles, SUBDIVIDE), count)
                say(f"{name:28s} {count} polytopes: volume {1e6 * sum(polytope_volume(n, d, c) for n, d, c, _ in pieces):7.1f} cm3")
    polys = []
    say("Polytopes (26 faces), enclosure and overshoot:")
    for name, where, triangles in bodies:
        count = POLYTOPES.get(name, 1)
        pieces = split_kdops(subdivide(triangles, SUBDIVIDE) if count > 1 else triangles, count)
        points = np.unique(triangles.reshape(-1, 3), axis=0)
        worst = np.min([(points @ n.T - d).max(axis=1) for n, d, _, _ in pieces], axis=0).max()  # every vertex in some piece
        assert worst <= 0, (name, worst)
        for n, d, _, own in pieces:  # and every (sub)triangle wholly in its own piece
            assert (own.reshape(-1, 3) @ n.T - d).max() <= 0
        gap = MeshDistance(triangles)(union_samples_kdop(pieces, 1500))
        hull = ConvexHull(points).volume
        say(f"  {name:28s} {count} piece(s) | every vertex inside (worst {1000 * worst:+.4f} mm) | overshoot max {1000 * gap.max():.1f} mm, mean {1000 * gap.mean():.1f} mm"
            + f" | volume {1e6 * sum(polytope_volume(n, d, c) for n, d, c, _ in pieces):.0f} cm3 vs convex hull {1e6 * hull:.0f} cm3")
        for k, (n, d, _, _) in enumerate(pieces):
            polys.append(dict(name=name if count == 1 else f"{name}#{k}", frame=where, n=n.tolist(), d=d.tolist()))

    pairs = [(i, j) for i in range(len(cap_body)) for j in range(i + 1, len(cap_body))
             if cap_body[i] != cap_body[j] and (min(cap_body[i], cap_body[j]), max(cap_body[i], cap_body[j])) not in NEIGHBOURS]
    # The yaw link turns on the yaw servo, which sits in the mount: neighbours, left to the joint limits.
    skip = [[0, p["name"]] for p in polys if p["name"].split("#")[0] in ("shoulder_mount", "shoulder_yaw_case")]
    out = dict(arm=arm, mass=mass, legs=leg_data, caps=dict(body=cap_body, a=cap_a, b=cap_b, r=cap_r), polys=polys,
               pairs_arm=pairs, skip_poly=skip, reference_legs=pose_test.REF.ravel().tolist())
    say(f"{len(cap_r)} capsules, {len(polys)} polytopes of {len(DIRECTIONS)} faces, {len(pairs)} capsule pairs between arm links that are not neighbours")
    if not explore:
        OUT.write_text(json.dumps(out))
        REPORT.write_text("\n".join(lines) + "\n")
        print("Wrote", OUT, "and", REPORT)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--explore", action="store_true")
    build(parser.parse_args().explore)
