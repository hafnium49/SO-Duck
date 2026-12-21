"""Where the Pi and the parts that were in the head can go in the body, as far as balance goes.

    python spikes/electrical/pi_place.py

Run from the repository root. NumPy only. The model has no Pi: it went with the head, whose
0.582 kg the arm and mount replace. This puts a point mass, for the Pi, its expansion board,
the regulator and any kept expression part, at candidate places in the body and rechecks the
support margin of every stored posture at its own legs with the guard's balance function
(spikes/ik_guard/armguard.py), which matches the study's to 1e-7 mm. The places are the
centres of the free space that spikes/ready-to-build/pi_space.py found in the modelled shell
(trunk frame, mm); the Duck's own boards and cells are not in that model. Writes pi_place.txt.
"""

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path.cwd()
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "spikes" / "ik_guard"))
import armguard  # noqa: E402

LEGS = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
        "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
ARM = ["shoulder_yaw", "shoulder_pitch", "forearm_pitch", "forearm_roll", "wrist_flex", "wrist_roll"]
# Centres of pi_space.txt's free slabs along x, and its 32 x 67 x 12 mm pocket (trunk frame, mm).
PLACES = {"pocket that fits a 65 x 30 mm board (x -90 to -66)": (-78.0, 1.0, -11.0)}
PLACES.update({f"slab x {x - 15:.0f} to {x + 15:.0f}": (float(x), 0.0, 0.0) for x in (-135, -105, -75, -45, -15, 15, 45)})
GRAMS = (30.0, 60.0, 61.0, 90.0)


def rows():
    out = []
    for r in csv.DictReader((ROOT / "hollow" / "targets.csv").open()):
        if r["pass"] == "1":
            out.append((f"target {r['target']}", np.array([float(r[j + "_rad"]) for j in LEGS]), np.array([float(r[j + "_rad"]) for j in ARM])))
    pickup = np.loadtxt(ROOT / "hollow" / "pickup.csv", delimiter=",", skiprows=1)[:, 1:]
    out += [(f"pickup frame {i}", row[:10], row[10:16]) for i, row in enumerate(pickup)]
    return out


def margins(arm, postures):
    out = []
    for _, legs, q in postures:
        arm.set_stance(legs)
        Rs, ps = arm.fk(q)
        out.append(arm.balance(Rs, ps)[0])
    return np.array(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path, nargs="?", default=ROOT / "spikes/ik_guard/guard_data.json")
    parser.add_argument("--check", action="store_true", help="compare the saved sensitivity report without writing")
    args = parser.parse_args()
    path = args.path
    data = json.loads(path.read_text())
    postures = rows()
    base = armguard.Arm(data)
    m0 = margins(base, postures)
    passing = m0 >= base.margin_min
    lines = [f"{len(postures)} stored postures ({passing.sum()} with a support margin of at least {1000 * base.margin_min:.0f} mm without the added mass). "
             "Added mass at each place: smallest change of margin (mm), and postures that drop below the margin."]
    fixed_m, fixed_c = data["mass"]["fixed_m"], np.array(data["mass"]["fixed_c"])
    for place, xyz in PLACES.items():
        for grams in GRAMS:
            m = grams / 1000.0
            p = np.array(xyz) / 1000.0
            heavy = dict(data, mass=dict(data["mass"], fixed_m=fixed_m + m, fixed_c=((fixed_m * fixed_c + m * p) / (fixed_m + m)).tolist()))
            m1 = margins(armguard.Arm(heavy), postures)
            lost = [postures[i][0] for i in np.flatnonzero(passing & (m1 < base.margin_min))]
            lines.append(f"  {place:52s} {grams:3.0f} g: change {1000 * (m1 - m0).min():+.2f} to {1000 * (m1 - m0).max():+.2f} mm; "
                         f"minimum {1000 * m1.min():.3f} mm at {postures[m1.argmin()][0]}, lost {len(lost)}" + (f" ({', '.join(lost)})" if lost else ""))
    text = "\n".join(lines) + "\n"
    print(text, end="")
    report = HERE / "pi_place.txt"
    if args.check:
        if text != report.read_text():
            raise SystemExit("Pi placement report is stale")
    else:
        report.write_text(text)


if __name__ == "__main__":
    main()
