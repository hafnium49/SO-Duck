"""Exact distance tables for arm bodies two joints apart; adds them to guard_data.json (offline, on a PC).

    python spikes/ik_guard/near_pairs.py [--step 1.0] [--workers 8] [--recompute]

Run after fit_guard.py. The tables do not depend on the fit; they are kept in
near_tables.json and reused unless --recompute is given, the step differs or a printed link
is no longer the one that they were measured on. Bodies one joint apart are left to the joint limits. Bodies two
joints apart sit close together all the time (the jaw is never more than about 12 mm from
the wrist flex link), so capsules around them overlap even when the meshes are well apart.
But how far apart they are depends on only the two joints between them. So their exact
mesh distance (python-fcl, the model's triangles) is computed here once on a grid of those
two joints over the guard's limits, every `step` degrees.

At run time the guard looks up the grid node nearest the posture and subtracts how far the
second body can have moved relative to the first between the node and the posture
(including the step that led there): with L_a and L_c bounds on the distance of its points
from the two joint axes, at most L_a |q_a - node_a| + L_c |q_c - node_c| plus the same
for the step. This bound holds for any shape, so the result is a lower bound on the true
distance, as for the capsules. Distances are stored in 0.01 mm, rounded down, capped at CAP.

The pairs covered here are taken out of the guard's capsule pairs. A pair whose smallest
distance anywhere within the limits (the grid's smallest, less half a step's motion) is at
least DROP is left out of the run-time check altogether: it cannot come closer than that.
"""

import argparse
import base64
import hashlib
import json
import sys
import time
import zlib
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402
import armguard  # noqa: E402

DATA = common.SPIKE / "guard_data.json"
REPORT = common.SPIKE / "near.txt"
CACHE = common.SPIKE / "near_tables.json"
CAP = 0.1  # metres: larger distances are stored as this
DROP = 0.005  # metres: the guard's clearance; pairs never closer than this need no run-time check
PAIRS = [(b, b + 2) for b in range(5)]  # (0,2) ... (4,6): joints b+1 and b+2 between them; 6 is the jaw

PARTS = ("elbow_to_forearm_roll", "forearm_roll_to_wrist")  # the arm's printed links, the only bodies here whose shape changes

_W = {}


def parts_now():
    return {name: hashlib.sha256((common.ROOT / "hollow" / "parts" / f"{name}.stl").read_bytes()).hexdigest() for name in PARTS}


def problems():
    """Why guard_data.json cannot be used as it lies: refusing nearly everything, it still never accepts a collision."""
    data, cache = json.loads(DATA.read_text()), json.loads(CACHE.read_text())
    out = []
    if data.get("near") != [t for t in cache["near"] if t["floor"] < DROP]:
        out.append("guard_data.json lacks the exact tables of near_tables.json: run near_pairs.py after every fit")
    if cache.get("parts") != parts_now():
        out.append("near_tables.json was measured on other links: run near_pairs.py")
    return out


def _start(triangles, data):
    import fcl

    arm = armguard.Arm(data)
    objects = {}
    for b, tris in triangles.items():
        points = np.ascontiguousarray(tris.reshape(-1, 3))
        shape = fcl.BVHModel()
        shape.beginModel(len(points), len(points) // 3)
        shape.addSubModel(points, np.arange(len(points)).reshape(-1, 3))
        shape.endModel()
        objects[b] = fcl.CollisionObject(shape, fcl.Transform())
    _W.update(arm=arm, objects=objects, fcl=fcl)


def _relative(arm, b, c, qa, qc):
    """Pose of body c in body b's frame with joints b+1 and c at qa, qc (others at zero; they do not matter)."""
    q = np.zeros(7)
    q[b + 1], q[c] = qa, qc
    Rs, ps = arm.fk(q[:6], q[6])
    R = Rs[b].T @ Rs[c]
    p = Rs[b].T @ (ps[c] - ps[b])
    return R, p


def _chunk(job):
    b, c, nodes = job
    arm, objects, fcl = _W["arm"], _W["objects"], _W["fcl"]
    first = objects[b]
    first.setTransform(fcl.Transform())
    second = objects[c]
    out = np.empty(len(nodes))
    for k, (qa, qc) in enumerate(nodes):
        R, p = _relative(arm, b, c, qa, qc)
        second.setTransform(fcl.Transform(np.ascontiguousarray(R), np.ascontiguousarray(p)))
        if fcl.collide(first, second, fcl.CollisionRequest(), fcl.CollisionResult()):
            out[k] = 0.0
        else:
            out[k] = fcl.distance(first, second, fcl.DistanceRequest(), fcl.DistanceResult())
    return out


def joint_range(arm, j):
    return (arm.jaw_low, arm.jaw_high) if j == 6 else (arm.low[j], arm.high[j])


def main():
    import multiprocessing

    parser = argparse.ArgumentParser()
    parser.add_argument("--step", type=float, default=1.0, help="grid step, degrees")
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--recompute", action="store_true")
    args = parser.parse_args()
    data = json.loads(DATA.read_text())
    data.pop("near", None)
    arm = armguard.Arm(data)
    if CACHE.exists() and not args.recompute:
        cache = json.loads(CACHE.read_text())
        if cache["step_deg"] == args.step and cache.get("parts") == parts_now():
            merge(data, cache["near"], cache["lines"])
            return
    robot = common.robot()
    model = robot.model
    triangles = {}
    for b, name in enumerate(common.ARM_BODIES):
        triangles[b] = np.concatenate([t for g, t in robot.mesh.items() if not g.endswith("@seat") and model.body(robot.body[g]).name == name])

    # The meshes are in their bodies' frames, and armguard's frames are HollowRobot's.
    import pose_test

    rng = np.random.default_rng(0)
    q = rng.uniform(arm.low, arm.high, size=(5, 6))
    jaw = rng.uniform(arm.jaw_low, arm.jaw_high, size=5)
    frames, _ = robot.placements(np.c_[np.degrees(q), np.degrees(jaw)], np.tile(pose_test.REF.ravel(), (5, 1)))
    worst = 0.0
    for i in range(5):
        Rs, ps = arm.fk(q[i], jaw[i])
        for b, name in enumerate(common.ARM_BODIES):
            group = next(g for g in robot.mesh if not g.endswith("@seat") and model.body(robot.body[g]).name == name)
            T = np.linalg.inv(frames["trunk_assembly"][i]) @ frames[group][i]
            worst = max(worst, np.abs(T[:3, :3] - Rs[b]).max(), np.abs(T[:3, 3] - ps[b]).max())
    assert worst < 1e-9, worst

    step = np.radians(args.step)
    lines = []
    say = lambda text: (print(text, flush=True), lines.append(text))
    say(f"Exact distance tables, python-fcl on the model's triangles, grid step {args.step:g} deg over the guard's limits; stored in 0.01 mm, rounded down, capped at {1000 * CAP:.0f} mm.")
    near = []
    start = time.time()
    with multiprocessing.Pool(args.workers, initializer=_start, initargs=(triangles, data)) as pool:
        for b, c in PAIRS:
            a = b + 1
            ranges = [joint_range(arm, a), joint_range(arm, c)]
            axes = [lo + step * np.arange(int(np.ceil((hi - lo) / step - 1e-9)) + 1) for lo, hi in ranges]
            grid = np.array([(x, y) for x in axes[0] for y in axes[1]])
            jobs = [(b, c, grid[i:i + 200]) for i in range(0, len(grid), 200)]
            dist = np.concatenate(pool.map(_chunk, jobs)).reshape(len(axes[0]), len(axes[1]))
            # Levers: every point of body c is within L_c of its own joint origin, and within L_a of joint a's.
            vertices = triangles[c].reshape(-1, 3)
            L_c = float(np.linalg.norm(vertices, axis=1).max())
            offset = arm.jaw_p if c == 6 else arm.pf[c]
            L_a = float(np.linalg.norm(offset) + L_c)
            floor = float(dist.min() - (L_a + L_c) * step / 2)  # nowhere within the limits closer than this
            stored = np.minimum(np.floor(np.minimum(dist, CAP) * 1e5), 65535).astype("<u2")
            near.append(dict(bodies=[b, c], joints=[a, c], low=[float(axes[0][0]), float(axes[1][0])], step=float(step),
                             shape=[len(axes[0]), len(axes[1])], lever=[L_a, L_c], floor=floor,
                             data=base64.b64encode(zlib.compress(stored.tobytes(), 9)).decode()))
            touching = dist <= 0
            names = (common.ARM_BODIES[b], common.ARM_BODIES[c])
            joints = [common.ARM_JOINTS[j] if j < 6 else "gripper (jaw)" for j in (a, c)]
            say(f"  {names[0]} / {names[1]} over {joints[0]} x {joints[1]}: {dist.size} nodes; meshes touch at {int(touching.sum())} ({100 * touching.mean():.1f} %); "
                f"smallest distance {1000 * dist.min():.2f} mm, median {1000 * np.median(dist):.1f} mm; levers {1000 * L_a:.0f} and {1000 * L_c:.0f} mm, "
                f"so half a step moves the body by at most {1000 * (L_a + L_c) * step / 2:.2f} mm: nowhere within the limits closer than {1000 * floor:.2f} mm; {time.time() - start:.0f} s")
    CACHE.write_text(json.dumps(dict(step_deg=args.step, parts=parts_now(), near=near, lines=lines)))
    merge(data, near, lines)


def merge(data, near, lines):
    lines = list(lines)
    say = lambda text: (print(text, flush=True), lines.append(text))
    data["near"] = [t for t in near if t["floor"] < DROP]
    for t in near:
        if t["floor"] >= DROP:
            names = [common.ARM_BODIES[b] for b in t["bodies"]]
            say(f"  {names[0]} / {names[1]}: never closer than {1000 * t['floor']:.2f} mm within the limits, so not checked at run time")
    covered = {tuple(p) for p in PAIRS}
    caps = np.array(data["caps"]["body"])
    before = len(data["pairs_arm"])
    data["pairs_arm"] = [[i, j] for i, j in data["pairs_arm"] if tuple(sorted((int(caps[i]), int(caps[j])))) not in covered]
    say(f"Capsule pairs left in the guard: {len(data['pairs_arm'])} of {before} (pairs of bodies two joints apart now use the tables).")
    DATA.write_text(json.dumps(data))
    REPORT.write_text("\n".join(lines) + "\n")
    print("Updated", DATA, "and wrote", REPORT)


if __name__ == "__main__":
    main()
