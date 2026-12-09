"""Refit the capsules of some arm bodies and keep every other shape in guard_data.json (offline, on a PC).

    python spikes/ik_guard/refit_caps.py --cache       # once: the arm's triangles to assets/arm_triangles.npz
    python spikes/ik_guard/refit_caps.py forearm_pitch_linkage gripper moving_jaw_so101_v1
    python spikes/ik_guard/near_pairs.py --step 1.0    # then merge the exact tables again, as after fit_guard.py

fit_guard.py fits every shape in one run and holds the whole model, about two million
triangles and 1.8 GB, for all of it. This script loads the model only for --cache, which
takes about half a minute, and then refits the named bodies from the cache with fit_guard's
own functions, counts (fit_guard.CAPSULES) and checks. It rewrites the capsules and the
capsule pairs in guard_data.json and the named bodies' lines in fit.txt. The exact tables
are dropped, as fit_guard.py drops them, and near_pairs.py merges them from its cache.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402
import fit_guard as fg  # noqa: E402

CACHE = common.ASSETS / "arm_triangles.npz"


def cache():
    robot = common.robot()
    tris = fg.body_triangles(robot, robot.model)
    np.savez_compressed(CACHE, **{name: tris[name] for name in common.ARM_BODIES})
    print("Wrote", CACHE, ", ".join(f"{name} {len(tris[name])}" for name in common.ARM_BODIES))


def refit(names):
    tris = np.load(CACHE)
    data = json.loads(fg.OUT.read_text())
    old = data["caps"]
    lines = {}
    body, a_all, b_all, r_all = [], [], [], []
    for index, name in enumerate(common.ARM_BODIES):
        if name not in names:
            keep = [k for k, b in enumerate(old["body"]) if b == index]
            body += [index] * len(keep)
            a_all += [old["a"][k] for k in keep]
            b_all += [old["b"][k] for k in keep]
            r_all += [old["r"][k] for k in keep]
            continue
        triangles = fg.subdivide(tris[name], fg.SUBDIVIDE)
        caps, label, union = fg.best_capsules(triangles, fg.CAPSULES[name])
        worst = -np.inf
        for k, (a, b, r) in enumerate(caps):
            mine = triangles[label == k].reshape(-1, 3)
            if len(mine):
                worst = max(worst, (fg.point_segment(mine, a, b) - r).max())
        assert worst <= 0, (name, worst)
        original = tris[name].reshape(-1, 3)
        inside_any = np.min([fg.point_segment(original, a, b) - r for a, b, r in caps], axis=0)
        assert inside_any.max() <= 0, name
        gap = fg.MeshDistance(tris[name])(fg.union_samples(caps, 1000))
        hull_volume = ConvexHull(np.unique(original, axis=0)).volume
        lines[name] = (f"  {name:24s} " + "; ".join(f"r {1000 * r:.1f} L {1000 * np.linalg.norm(b - a):.1f}" for a, b, r in caps)
                       + f" | every triangle inside (worst vertex {1000 * worst:+.4f} mm) | overshoot max {1000 * gap.max():.1f} mm, mean {1000 * gap.mean():.1f} mm"
                       + f" | union volume {1e6 * union:.0f} cm3 vs convex hull {1e6 * hull_volume:.0f} cm3")
        print(lines[name], flush=True)
        for a, b, r in caps:
            body.append(index)
            a_all.append(a.tolist())
            b_all.append(b.tolist())
            r_all.append(float(r))
    data["caps"] = dict(body=body, a=a_all, b=b_all, r=r_all)
    data["pairs_arm"] = [(i, j) for i in range(len(body)) for j in range(i + 1, len(body))
                         if body[i] != body[j] and (min(body[i], body[j]), max(body[i], body[j])) not in fg.NEIGHBOURS]
    data.pop("near", None)
    fg.OUT.write_text(json.dumps(data))
    report = []
    for line in fg.REPORT.read_text().splitlines():
        name = line.strip().split(" ")[0] if line.startswith("  ") else None
        if name in lines:
            line = lines[name]
        elif line.endswith("capsule pairs between arm links that are not neighbours"):
            rest = line.split(" capsules, ", 1)[1].split(", ")[0]
            line = f"{len(r_all)} capsules, {rest}, {len(data['pairs_arm'])} capsule pairs between arm links that are not neighbours"
        report.append(line)
    fg.REPORT.write_text("\n".join(report) + "\n")
    print(f"{len(r_all)} capsules, {len(data['pairs_arm'])} capsule pairs. Wrote {fg.OUT} and {fg.REPORT}; now run near_pairs.py.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--cache", action="store_true")
    parser.add_argument("bodies", nargs="*")
    args = parser.parse_args()
    if args.cache:
        cache()
    else:
        unknown = set(args.bodies) - set(common.ARM_BODIES)
        assert args.bodies and not unknown, f"name arm bodies from {common.ARM_BODIES}"
        refit(set(args.bodies))
