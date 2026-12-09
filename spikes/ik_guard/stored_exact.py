"""Exact distances between the arm's own links at the stored postures, against the guard's bounds.

    python spikes/ik_guard/stored_exact.py      # after refit_caps.py --cache (assets/arm_triangles.npz)

For every row of hollow/targets.csv that passes the study's checks, jaw closed: the exact mesh
distance (python-fcl) between every two arm bodies that are not neighbours, and the guard's
lower bound for the same two bodies. The study checks the arm against itself for intersection
only; the guard asks for 5 mm. Writes stored_exact.txt.
"""

import csv
import json
import sys
from pathlib import Path

import numpy as np

SPIKE = Path(__file__).resolve().parent
sys.path.insert(0, str(SPIKE))
import common  # noqa: E402
import armguard  # noqa: E402

LEGS = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
        "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
ARM = ["shoulder_yaw", "shoulder_pitch", "forearm_pitch", "forearm_roll", "wrist_flex", "wrist_roll"]
NAMES = ("yaw link", "upper arm", "forearm", "forearm roll", "wrist flex", "gripper", "jaw")


def main():
    import fcl

    tris = np.load(common.ASSETS / "arm_triangles.npz")
    shapes = []
    for name in common.ARM_BODIES:
        points = np.ascontiguousarray(tris[name].reshape(-1, 3))
        model = fcl.BVHModel()
        model.beginModel(len(points), len(points) // 3)
        model.addSubModel(points, np.arange(len(points)).reshape(-1, 3))
        model.endModel()
        shapes.append(fcl.CollisionObject(model, fcl.Transform()))
    arm = armguard.Arm(json.loads((SPIKE / "guard_data.json").read_text()))
    pairs = [(a, b) for a in range(7) for b in range(a + 2, 7) if not (a == 5 and b == 6)]
    rows = [r for r in csv.DictReader((common.ROOT / "hollow" / "targets.csv").open()) if r["pass"] == "1"]
    under = {p: [] for p in pairs}
    lowest = (np.inf, None)  # smallest exact minus bound over every pair the guard checks, at every posture
    lines = [f"{len(rows)} passing rows, jaw closed. Exact distance between arm bodies that are not neighbours (mm), and the guard's bound."]
    for r in rows:
        arm.set_stance(np.array([float(r[j + "_rad"]) for j in LEGS]))
        q = np.array([float(r[j + "_rad"]) for j in ARM])
        Rs, ps = arm.fk(q, 0.0)
        for k, shape in enumerate(shapes):
            shape.setTransform(fcl.Transform(Rs[k], ps[k]))
        _, _, d = arm.check(q, 0.0, Rs, ps, details=True)
        bound = {}
        for k, (a, b) in enumerate(arm.between_bodies):
            key = (min(a, b), max(a, b))
            bound[key] = min(bound.get(key, np.inf), d["between"][k])
        for a, b in pairs:
            exact = fcl.distance(shapes[a], shapes[b], fcl.DistanceRequest(), fcl.DistanceResult())
            if (a, b) in bound and exact - bound[(a, b)] < lowest[0]:
                lowest = (exact - bound[(a, b)], f"target {r['target']}, {NAMES[a]} / {NAMES[b]}")
            if exact < 0.005 or bound.get((a, b), np.inf) < 0.005:
                under[(a, b)].append((int(r["target"]), exact, bound.get((a, b), np.inf)))
    for (a, b), hits in under.items():
        if not hits:
            continue
        exact_under = [h for h in hits if h[1] < 0.005]
        lines.append(f"{NAMES[a]} / {NAMES[b]}: {len(hits)} postures where the exact distance or the bound is under 5 mm; "
                     f"{len(exact_under)} of them are under 5 mm exactly")
        gaps = np.array([h[1] - h[2] for h in hits if np.isfinite(h[2])])
        if len(gaps):
            lines.append(f"    the bound's shortfall (exact minus bound): median {1000 * np.median(gaps):.1f} mm, largest {1000 * gaps.max():.1f} mm")
        lines.append("    " + ", ".join(f"{t}: {1000 * e:.1f}/{1000 * g:.1f}" for t, e, g in sorted(hits, key=lambda h: h[1])[:24]))
    lines.append(f"Over every pair the guard checks at every posture, the exact distance exceeds the guard's bound by at least {1000 * lowest[0]:.2f} mm ({lowest[1]}); "
                 "a negative figure would be a bound above the truth.")
    text = "\n".join(lines) + "\n"
    print(text, end="")
    (SPIKE / "stored_exact.txt").write_text(text)


if __name__ == "__main__":
    main()
