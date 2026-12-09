"""Does the guard accept the stored postures? And if not, which shapes refuse them.

    python spikes/ik_guard/stored_check.py [--data spikes/ik_guard/guard_data.json]

Every row of hollow/targets.csv that passes the study's checks, at its own legs, with the jaw
closed and at 30 deg. NumPy only, like the guard. Writes spikes/ik_guard/stored.txt.
"""
import argparse
import csv
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

SPIKE = Path(__file__).resolve().parent
ROOT = Path.cwd()  # run from the repository root, as the spike's other scripts
sys.path.insert(0, str(SPIKE))
import armguard  # noqa: E402

LEGS = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
        "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
ARM = ["shoulder_yaw", "shoulder_pitch", "forearm_pitch", "forearm_roll", "wrist_flex", "wrist_roll"]
BODIES = ("yaw link", "upper arm", "forearm", "forearm roll", "wrist flex", "gripper", "jaw")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", default=str(SPIKE / "guard_data.json"))
    args = parser.parse_args()
    arm = armguard.Arm(json.loads(Path(args.data).read_text()))
    rows = [r for r in csv.DictReader((ROOT / "hollow" / "targets.csv").open()) if r["pass"] == "1"]
    lines = [f"Guard: {len(arm.cap_body)} capsules, {len(arm.pair_i)} capsule pairs, {arm.n_near} exact tables. "
             f"{len(rows)} rows of hollow/targets.csv that pass the study's checks, each at its own legs."]
    for jaw_deg in (0.0, 30.0):
        reasons, refused = Counter(), []
        pairs, worst = Counter(), defaultdict(lambda: math.inf)
        for r in rows:
            arm.set_stance(np.array([float(r[j + "_rad"]) for j in LEGS]))
            q = np.array([float(r[j + "_rad"]) for j in ARM])
            jaw = math.radians(jaw_deg)
            Rs, ps = arm.fk(q, jaw)
            ok, why, d = arm.check(q, jaw, Rs, ps, details=True)
            if ok:
                continue
            refused.append(int(r["target"]))
            reasons.update(why)
            for k in np.flatnonzero(d["between"] < 0.005):
                a, b = arm.between_bodies[k]
                key = f"{BODIES[a]} / {BODIES[b]}"
                pairs[key] += 1
                worst[key] = min(worst[key], d["between"][k])
            for ci, pi in zip(*np.nonzero(d["lower"] < 0.005)):
                key = f"{BODIES[arm.cap_body[ci]]} / {arm.poly_names[pi]}"
                pairs[key] += 1
                worst[key] = min(worst[key], d["lower"][ci, pi])
        lines.append(f"Jaw {jaw_deg:.0f} deg: accepted {len(rows) - len(refused)} of {len(rows)}. "
                     f"Refused: {sorted(refused)}")
        lines.append("  reasons (a posture can have several): " + ", ".join(f"{k} {v}" for k, v in reasons.most_common()))
        if pairs:
            lines.append("  shapes under the 5 mm clearance (pair: shape pairs over the refused postures, smallest bound mm):")
            lines += [f"    {k:34s} {n:4d}  {1000 * worst[k]:6.1f}" for k, n in pairs.most_common()]
    text = "\n".join(lines) + "\n"
    print(text, end="")
    (SPIKE / "stored.txt").write_text(text)


if __name__ == "__main__":
    main()
