"""The jaw opened at park and at the carry candidates: exact mesh distances.

Run from the repository root (Linux, with python-fcl, as spikes/ik_guard/check_guard.py):
    python spikes/handoff/jaw_open.py

The study checks every stored posture and path with the jaw closed; only the pickup carries its own
jaw angle. Decision 3 keeps the jaw open in Walk, where the arm holds the hub's carry posture, and
the first walk is made with the arm parked. So this measures, at the reference stance, each
posture with the jaw from closed to fully open:
- the wrist flex link, the gripper and the jaw against every part of the body and legs. At park the
  gripper rests on the pad, so the pad is reported apart;
- the gripper and the jaw against the arm links that are not their neighbours.
0.00 means touching or overlapping. The guard's bounds alone cannot settle these: its body shapes
overshoot the meshes by up to 29 mm.
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path.cwd()
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "spikes" / "ik_guard"))
import armguard  # noqa: E402
import common  # noqa: E402
import pose_test  # noqa: E402
from check_guard import Exact  # noqa: E402

NAMES = ("yaw link", "upper arm", "forearm", "forearm roll link", "wrist flex link", "gripper", "jaw")
NEAR_BODY = (4, 5, 6)   # the bodies that come near the body at park
OPENING = (0, 5, 10, 15, 20, 30, 45, 52, 60, 75, 90, 98)  # 52: the program's jaw_open, 0.9 rad


def main():
    arm = armguard.load(common.SPIKE / "guard_data.json")
    arm.set_stance(pose_test.REF.ravel())
    robot = common.robot()
    exact = Exact(robot, arm)
    lines = []
    say = lambda text: (print(text, flush=True), lines.append(text))
    say(__doc__.split("\n\n", 2)[2].strip())
    say("Distances in mm, at the reference stance.")
    for name in ("park", "fold_waypoint", "overhead"):
        q = np.atleast_2d(np.loadtxt(ROOT / "hollow" / f"{name}.csv", delimiter=",", skiprows=1))[0]
        say(f"{name}:")
        touching = []
        for deg in OPENING:
            frames, _ = robot.placements(np.c_[np.degrees(q)[None], [[float(deg)]]], pose_test.REF.ravel()[None])
            pose = {b: frames[groups[0]][0] for b, groups in exact.arm_groups.items()}
            placed = {b: exact.place(exact.arm_objects[b], pose[b]) for b in pose}
            best = {"other": (np.inf, "", ""), "pad": (np.inf, "", ""), "arm": (np.inf, "", "")}
            for b, p in exact.static_pairs:
                if b not in NEAR_BODY:
                    continue
                piece = exact.pieces[p]
                d = exact.distance(placed[b], exact.place(exact.piece_objects[piece], frames[piece][0]))
                key = "pad" if "pad" in piece else "other"
                if d < best[key][0]:
                    best[key] = (d, NAMES[b], piece)
            for b1, b2 in exact.arm_pairs:
                if 5 not in (b1, b2) and 6 not in (b1, b2):
                    continue
                d = exact.distance(placed[b1], placed[b2])
                if d < best["arm"][0]:
                    best["arm"] = (d, NAMES[b1], NAMES[b2])
            o, p, a = best["other"], best["pad"], best["arm"]
            if o[0] <= 0.0 or a[0] <= 0.0:
                touching.append(deg)
            say(f"  jaw {deg:3d} deg: body and legs, not the pad {1000 * o[0]:6.2f} ({o[1]} to {o[2]}); pad {1000 * p[0]:6.2f} ({p[1]}); "
                f"arm against itself {1000 * a[0]:6.2f} ({a[1]} to {a[2]})")
        say(f"  touching at jaw openings (deg): {touching if touching else 'none'}")
    (HERE / "jaw_open.txt").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
