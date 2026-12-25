"""Compare the guard's verdict with an exact mesh check on random postures.

    python spikes/ik_guard/check_guard.py [--count 5000] [--boundary 1000]
    python spikes/ik_guard/check_guard.py --parts 8 --part K     (K = 0..7, one at a time)
    python spikes/ik_guard/check_guard.py --parts 8 --report
    python spikes/ik_guard/check_guard.py --check      (CI: .github/workflows/hollow.yml)

Postures: the six arm joints uniform inside the guard's limits, the jaw uniform over
-8 to 98 degrees, the legs at the study's reference stance. The exact check uses
python-fcl on the triangles of the model (the same meshes as hollow/robot.xml, through
the repository's HollowRobot): whether two meshes intersect, and if not, their distance.
The repository's own triangle test (collision/bvh.so) builds only on Linux.

Scope of the exact check, as the guard's:
- each arm body (yaw link to jaw) against the trunk, the mount, the yaw servo, the pad and
  every leg link, except the yaw link against the mount and yaw servo it turns on;
- each pair of arm bodies that are not neighbours (the guard uses capsules for bodies three
  or more joints apart, and exact distance tables from near_pairs.py for bodies two apart);
- the floor (lowest point of each arm mesh, from its convex hull, as robot.lowest does).
Pairs of neighbouring bodies (across one joint) are left to the joint limits in the guard.
They are checked here too, with the repository's own list of tested pairs and its seat
copies, and reported apart.

A pair whose guard lower bound is above PRUNE cannot be closer than that (the guard's
shapes contain the meshes), so its exact distance is only needed below PRUNE. PRUNE is
just above the largest clearance reported, so every verdict below is exact; a distance
reported for such a pair is the guard's lower bound, not the exact distance.

The postures can be shared among worker processes (--workers); this changes nothing in the
results. Each worker loads the model, about 3 GB, so on a small machine run one worker in
parts (--parts, --part), each saved to its own file, and then --report to combine them.

A second set probes the guard's boundary: postures found by bisection between an accepted
and a refused posture, just on the accepting side. That is where a false accept would be.

--check is the CI's form (BUILD_PLAN section 5, "the guard against the full checks"). It draws the
same postures, writes nothing, and fails if the guard accepts any posture, random or on its
boundary, whose meshes come closer than the clearance it was asked for, at any of CLEARANCES_MM.
"""

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402
import armguard  # noqa: E402
import near_pairs  # noqa: E402

OUT = common.SPIKE / "guard_check.txt"
CLEARANCES_MM = (0.0, 2.0, 5.0, 10.0)
PRUNE = 0.0101  # metres: just above the largest clearance in CLEARANCES_MM
NEIGHBOURS = {(0, 1), (1, 2), (2, 3), (3, 4), (4, 5), (5, 6)}


def bvh(triangles):
    import fcl

    points = np.ascontiguousarray(triangles.reshape(-1, 3))
    shape = fcl.BVHModel()
    shape.beginModel(len(points), len(points) // 3)
    shape.addSubModel(points, np.arange(len(points)).reshape(-1, 3))
    shape.endModel()
    return fcl.CollisionObject(shape, fcl.Transform())


class Exact:
    def __init__(self, robot, arm):
        import fcl

        self.fcl = fcl
        self.robot = robot
        model = robot.model
        self.arm_groups = {b: [g for g in robot.mesh if not g.endswith("@seat") and model.body(robot.body[g]).name == name]
                           for b, name in enumerate(common.ARM_BODIES)}
        self.arm_objects = {b: bvh(np.concatenate([robot.mesh[g] for g in groups])) for b, groups in self.arm_groups.items()}
        base = [name.split("#")[0] for name in arm.poly_names]  # a body split into several polytopes is one exact piece
        piece_group = {name: ("trunk_assembly" if b == "trunk" else b) for name, b in zip(arm.poly_names, base)}
        self.pieces = sorted(set(piece_group.values()), key=list(piece_group.values()).index)
        self.piece_objects = {p: bvh(robot.mesh[p]) for p in self.pieces}
        # Guard polytope index -> exact piece.
        self.poly_piece = [self.pieces.index(piece_group[n]) for n in arm.poly_names]
        skip = {(0, "shoulder_mount"), (0, "shoulder_yaw_case")}
        self.static_pairs = [(b, p) for b in range(7) for p in range(len(self.pieces)) if (b, self.pieces[p]) not in skip]
        self.arm_pairs = [(i, j) for i in range(7) for j in range(i + 1, 7) if (i, j) not in NEIGHBOURS]
        # Neighbour pairs: the repository's tested pairs between bodies one joint apart.
        chain = ["upper_mount", *common.ARM_BODIES]
        tested = common.hollow_model.tested_pairs(robot)

        def link(group):
            name = model.body(robot.body[robot.seat_of.get(group, group)]).name  # a seat copy belongs to its original's body
            return chain.index(name) if name in chain else None

        self.neighbour_pairs = []
        for pair in tested:
            a, b = pair[0], pair[1]
            la, lb = link(a), link(b)
            if la is not None and lb is not None and abs(la - lb) == 1:
                self.neighbour_pairs.append((a, b))

    def place(self, obj, pose):
        obj.setTransform(self.fcl.Transform(np.ascontiguousarray(pose[:3, :3]), np.ascontiguousarray(pose[:3, 3])))
        return obj

    def distance(self, a, b):
        fcl = self.fcl
        if fcl.collide(a, b, fcl.CollisionRequest(), fcl.CollisionResult()):
            return 0.0
        return fcl.distance(a, b, fcl.DistanceRequest(), fcl.DistanceResult())

    def posture(self, frames, i, lower_bound_static, lower_bound_arm):
        """Smallest exact distance to body and legs, between arm bodies, and to the floor, for posture i (0 = touching)."""
        arm_pose = {b: frames[groups[0]][i] for b, groups in self.arm_groups.items()}
        piece_pose = {p: frames[p][i] for p in self.pieces}
        static = np.inf
        for b, p in self.static_pairs:
            bound = lower_bound_static[b, p]
            if bound >= PRUNE:
                static = min(static, bound)
                continue
            static = min(static, self.distance(self.place(self.arm_objects[b], arm_pose[b]), self.place(self.piece_objects[self.pieces[p]], piece_pose[self.pieces[p]])))
        between = np.inf
        for b1, b2 in self.arm_pairs:
            bound = lower_bound_arm[b1, b2]
            if bound >= PRUNE:
                between = min(between, bound)
                continue
            between = min(between, self.distance(self.place(self.arm_objects[b1], arm_pose[b1]), self.place(self.arm_objects[b2], arm_pose[b2])))
        floor = min(self.robot.lowest(g, {g: frames[g][i:i + 1]})[0] for groups in self.arm_groups.values() for g in groups)
        return static, between, floor

    def neighbours_hit(self, frames, i):
        from leg_clearance import placed

        fcl = self.fcl
        hits = []
        for a, b in self.neighbour_pairs:
            if fcl.collide(placed(self.robot, a, frames[a][i]), placed(self.robot, b, frames[b][i]), fcl.CollisionRequest(), fcl.CollisionResult()):
                hits.append(f"{a}/{b}")
        return hits


def guard_bounds(arm, exact, q, jaw):
    """The guard's verdict and its lower bounds, per arm body and exact piece."""
    Rs, ps = arm.fk(q, jaw)
    ok, reasons, info = arm.check(q, jaw, Rs, ps, clearance=0.0, details=True)
    lower = info["lower"]  # (capsules, polytopes)
    static = np.full((7, len(exact.pieces)), np.inf)
    for c in range(arm.ncap):
        for k in range(lower.shape[1]):
            b, p = arm.cap_body[c], exact.poly_piece[k]
            static[b, p] = min(static[b, p], lower[c, k])
    between = np.full((7, 7), np.inf)
    for (b1, b2), d in zip(arm.between_bodies, info["between"]):  # capsule pairs, then distance tables
        b1, b2 = sorted((int(b1), int(b2)))
        between[b1, b2] = min(between[b1, b2], d)
    return static, between, info


_WORKER = {}


def _start_worker(legs):
    arm = armguard.load(common.SPIKE / "guard_data.json")
    arm.set_stance(legs)
    robot = common.robot()
    _WORKER.update(arm=arm, robot=robot, exact=Exact(robot, arm), legs=legs)


def _evaluate_chunk(chunk):
    """Exact and guard figures for each posture: (exact static, exact between, exact floor, guard static, guard between, guard floor, margin, torque, loaded), and neighbour hits."""
    q, jaw = chunk
    arm, robot, exact, legs = _WORKER["arm"], _WORKER["robot"], _WORKER["exact"], _WORKER["legs"]
    frames, _ = robot.placements(np.c_[np.degrees(q), np.degrees(jaw)], np.tile(legs, (len(q), 1)))
    out, hits = [], []
    for i in range(len(q)):
        static_b, between_b, info = guard_bounds(arm, exact, q[i], jaw[i])
        es, eb, ef = exact.posture(frames, i, static_b, between_b)
        out.append((es, eb, ef, info["obstacle"], info["self"], info["floor"], info["margin"], info["torque"], info["loaded"]))
        hits.append(exact.neighbours_hit(frames, i))
    return np.array(out), hits


def evaluate(q, jaw, legs, workers, loaded=None):
    """loaded: (arm, robot, exact) already built in this process; with one worker they are used here,
    so the model (about 3 GB) is not loaded a second time in a worker process."""
    chunks = [(q[i:i + 25], jaw[i:i + 25]) for i in range(0, len(q), 25)]
    if workers <= 1:
        if loaded is None:
            _start_worker(legs)
        else:
            _WORKER.update(arm=loaded[0], robot=loaded[1], exact=loaded[2], legs=legs)
        parts = [_evaluate_chunk(chunk) for chunk in chunks]
    else:
        import multiprocessing

        with multiprocessing.Pool(workers, initializer=_start_worker, initargs=(legs,)) as pool:
            parts = pool.map(_evaluate_chunk, chunks)
    if not parts:
        return np.zeros((0, 9)), []
    return np.concatenate([p[0] for p in parts]), [h for p in parts for h in p[1]]


def part_path(name, part, parts):
    return common.SPIKE / f"guard_check_{name}_{part}of{parts}.npz"


def boundary_postures(arm, rng, count, clearance, low, high):
    """Postures on the accepting side of the guard's geometric boundary at the given clearance."""
    def geometric(q, jaw):
        Rs, ps = arm.fk(q, jaw)
        _, _, info = arm.check(q, jaw, Rs, ps, clearance, details=True)
        return min(info["obstacle"], info["self"], info["floor"])

    found_q, found_jaw = [], []
    while len(found_q) < count:
        a, b = rng.uniform(low, high), rng.uniform(low, high)
        ja, jb = rng.uniform(*np.radians([-8, 98]), size=2)
        da, db = geometric(a, ja), geometric(b, jb)
        if (da >= clearance) == (db >= clearance):
            continue
        if da < clearance:
            a, b, ja, jb, da, db = b, a, jb, ja, db, da
        for _ in range(40):  # a stays accepted, b refused
            m, jm = (a + b) / 2, (ja + jb) / 2
            if geometric(m, jm) >= clearance:
                a, ja = m, jm
            else:
                b, jb = m, jm
        found_q.append(a)
        found_jaw.append(ja)
    return np.array(found_q), np.array(found_jaw)


def summarise(name, results, say):
    es, eb, ef, gs, gb, gf = results[:, :6].T
    exact = np.minimum(np.minimum(es, eb), ef)
    guard = np.minimum(np.minimum(gs, gb), gf)
    touching = exact <= 0.0
    say(f"{name}: {len(results)} postures; meshes touch or intersect in {int(touching.sum())} ({100 * touching.mean():.1f} %): "
        f"body and legs {int((es <= 0).sum())}, arm against itself {int((eb <= 0).sum())}, floor {int((ef <= 0).sum())}")
    for c_mm in CLEARANCES_MM:
        c = c_mm / 1000
        accept = guard >= c
        false_accept = accept & touching
        too_close = accept & (exact < c)
        refuse_clear = ~accept & ~touching
        refuse_far = ~accept & (exact >= c)
        clear_c = exact >= c
        say(f"  clearance {c_mm:4.1f} mm: guard accepts {int(accept.sum())}; false accepts {int(false_accept.sum())} "
            f"(accepted but closer than the clearance: {int(too_close.sum())}); "
            f"false refusals {int(refuse_clear.sum())} of {int((~touching).sum())} clear postures ({100 * refuse_clear.sum() / max(1, (~touching).sum()):.1f} %), "
            f"{int(refuse_far.sum())} of {int(clear_c.sum())} with the clearance ({100 * refuse_far.sum() / max(1, clear_c.sum()):.1f} %)")
        if accept.any():
            say(f"      smallest exact distance among accepted postures {1000 * exact[accept].min():.2f} mm")
    return exact, guard


def postures(arm, args):
    """The random postures and the boundary postures; the same for every part, given the seed."""
    low, high = np.radians(common.limits_deg())
    rng = np.random.default_rng(args.seed)
    q = rng.uniform(low, high, size=(args.count, 6))
    jaw = rng.uniform(*np.radians([-8, 98]), size=args.count)
    bq, bjaw = boundary_postures(arm, rng, args.boundary, 0.005, low, high) if args.boundary else (np.zeros((0, 6)), np.zeros(0))
    return q, jaw, bq, bjaw


def share(n, part, parts):
    edges = np.linspace(0, n, parts + 1).astype(int)
    return slice(edges[part], edges[part + 1])


def report(arm, args, q, jaw, results, neighbour_hits, seconds, bresults, bseconds, header):
    lines = []
    say = lambda text: (print(text, flush=True), lines.append(text))
    say(header)
    say(f"Random postures inside the guard's joint limits (wrist roll band included), legs at the reference stance; {seconds:.0f} s")
    exact_d, guard_d = summarise("Random", results, say)
    band = (q[:, 5] > arm.band[0]) & (q[:, 5] < arm.band[1])
    say(f"  {int(band.sum())} of them lie in the wrist-roll band the guard refuses ({np.degrees(arm.band[0]):.1f} to {np.degrees(arm.band[1]):.1f} deg)")
    # Neighbour pairs, which the guard leaves to the joint limits.
    hits = {}
    for i in range(len(q)):
        for h in neighbour_hits[i]:
            hits.setdefault(h, []).append(i)
    if hits:
        for h, idx in hits.items():
            inband = int(band[idx].sum())
            say(f"  neighbour pair {h} intersects in {len(idx)} postures ({inband} of them in the wrist-roll band)")
    else:
        say("  no neighbour pair intersects in any of them")
    # Other limits on the same postures.
    margin, torque, loaded = results[:, 6], results[:, 7], results[:, 8]
    say(f"  support margin below 5 mm in {int((margin < 0.005).sum())}; over the shoulder load limit in {int(((torque > arm.limit_empty) | (loaded > arm.limit_loaded)).sum())}")
    geometric_ok = guard_d >= 0.005
    allowed = geometric_ok & (margin >= 0.005) & (torque <= arm.limit_empty) & (loaded <= arm.limit_loaded) & ~band
    say(f"  at 5 mm clearance, the whole guard (geometry, band, margin, load) accepts {int(allowed.sum())} of {len(q)} ({100 * allowed.mean():.1f} %)")
    # Where the false refusals at 5 mm come from.
    es, eb, ef, gs, gb, gf = results[:, :6].T
    refuse = (guard_d < 0.005) & (exact_d >= 0.005)
    say(f"  of the {int(refuse.sum())} refused with exact distance at least 5 mm, the guard's smallest bound was against body or legs in {int((refuse & (gs < 0.005)).sum())}, "
        f"between arm links in {int((refuse & (gb < 0.005)).sum())}, to the floor in {int((refuse & (gf < 0.005)).sum())}")
    np.savez_compressed(common.SPIKE / "guard_check.npz", q=q, jaw=jaw, results=results, boundary=bresults)
    if len(bresults):
        say(f"Boundary postures: {len(bresults)} found by bisection just inside the guard's 5 mm boundary; {bseconds:.0f} s")
        summarise("Boundary", bresults, say)
    OUT.write_text("\n".join(lines) + "\n")
    print("Wrote", OUT)


def false_accepts(name, results):
    """Lines for each clearance at which the guard accepts a posture whose meshes come closer; empty if none."""
    es, eb, ef, gs, gb, gf = results[:, :6].T
    exact = np.minimum(np.minimum(es, eb), ef)
    guard = np.minimum(np.minimum(gs, gb), gf)
    out = []
    for c_mm in CLEARANCES_MM:
        bad = (guard >= c_mm / 1000) & ((exact < c_mm / 1000) | (exact <= 0.0))   # 0: the meshes touch or intersect
        if bad.any():
            out.append(f"{name}: at {c_mm:.1f} mm the guard accepts {int(bad.sum())} postures closer than that, "
                       f"nearest {1000 * exact[bad].min():.2f} mm")
    return out


def ci_check(arm, robot, exact, legs, args, q, jaw, bq, bjaw):
    start = time.time()
    results, _ = evaluate(q, jaw, legs, args.workers, (arm, robot, exact))
    bresults, _ = evaluate(bq, bjaw, legs, args.workers, (arm, robot, exact))
    seconds = time.time() - start
    failures = near_pairs.problems() + false_accepts("random", results) + false_accepts("boundary", bresults)
    accepted = np.minimum(np.minimum(bresults[:, 3], bresults[:, 4]), bresults[:, 5]) >= 0.005
    if len(bq) and not accepted.all():
        failures.append(f"boundary: {int((~accepted).sum())} of the bisected postures are not accepted at 5 mm")
    nearest = np.minimum(np.minimum(bresults[:, 0], bresults[:, 1]), bresults[:, 2]).min() if len(bq) else np.nan
    print(f"guard against the exact meshes: {len(q)} random and {len(bq)} boundary postures (seed {args.seed}) in "
          f"{seconds:.0f} s; nearest accepted boundary posture {1000 * nearest:.2f} mm")
    for line in failures:
        print("FAIL", line)
    print("GUARD CHECK " + ("FAILED" if failures else "PASSED"))
    return 1 if failures else 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--count", type=int, default=5000)
    parser.add_argument("--boundary", type=int, default=1000)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--parts", type=int, default=1, help="split the postures into this many parts")
    parser.add_argument("--part", type=int, help="evaluate only this part (0-based) and save it")
    parser.add_argument("--report", action="store_true", help="combine the saved parts and write the report")
    parser.add_argument("--check", action="store_true",
                        help="CI: fail if the guard accepts a posture closer than its clearance, or lacks the exact tables of these links; writes nothing")
    args = parser.parse_args()
    import pose_test

    arm = armguard.load(common.SPIKE / "guard_data.json")
    legs = pose_test.REF.ravel()
    arm.set_stance(legs)
    q, jaw, bq, bjaw = postures(arm, args)
    if args.report:
        saved = [np.load(part_path("all", k, args.parts), allow_pickle=False) for k in range(args.parts)]
        results = np.concatenate([s["results"] for s in saved])
        bresults = np.concatenate([s["bresults"] for s in saved])
        hits = [h for s in saved for h in json.loads(str(s["hits"]))]
        assert len(results) == len(q) and len(bresults) == len(bq), "a part is missing or was made with other settings"
        report(arm, args, q, jaw, results, hits, sum(float(s["seconds"]) for s in saved), bresults,
               sum(float(s["bseconds"]) for s in saved), str(saved[0]["header"]))
        return
    robot = common.robot()
    exact = Exact(robot, arm)
    if args.check:
        sys.exit(ci_check(arm, robot, exact, legs, args, q, jaw, bq, bjaw))
    header = (f"Exact check: python-fcl on the model's triangles; "
              f"{len(exact.static_pairs)} arm-to-body/leg pairs, {len(exact.arm_pairs)} arm-to-arm pairs, floor; {len(exact.neighbour_pairs)} neighbour pairs reported apart")
    parts = range(args.parts) if args.part is None else [args.part]
    for k in parts:
        r, b = share(len(q), k, args.parts), share(len(bq), k, args.parts)
        start = time.time()
        results, hits = evaluate(q[r], jaw[r], legs, args.workers, (arm, robot, exact))
        seconds = time.time() - start
        start = time.time()
        bresults, _ = evaluate(bq[b], bjaw[b], legs, args.workers, (arm, robot, exact))
        bseconds = time.time() - start
        np.savez_compressed(part_path("all", k, args.parts), results=results, bresults=bresults, hits=json.dumps(hits),
                            seconds=seconds, bseconds=bseconds, header=header)
        print(f"part {k} of {args.parts}: {len(results)} random and {len(bresults)} boundary postures in {seconds + bseconds:.0f} s", flush=True)
    if args.part is None:
        main_report = [np.load(part_path("all", k, args.parts)) for k in range(args.parts)]
        report(arm, args, q, jaw, np.concatenate([s["results"] for s in main_report]),
               [h for s in main_report for h in json.loads(str(s["hits"]))], sum(float(s["seconds"]) for s in main_report),
               np.concatenate([s["bresults"] for s in main_report]), sum(float(s["bseconds"]) for s in main_report), header)


if __name__ == "__main__":
    main()
