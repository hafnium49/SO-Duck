"""What the stop's and the arm lead's connectors may weigh, and where: static support with one more mass on the trunk.

    python spikes/electrical/extra_mass.py

Run from the repository root; NumPy only. The equipment of spikes/handoff is in all of its cases already. The connectors
themselves are now among it, at both ends of their place, so here they are first taken out, to be tried at other places. For every
stored motion, each eighth posture and its last, the support margin is worked out again with the mass added at a point of the
trunk's frame (mm: x forward, y left, z up, the neck socket at the origin). The guard asks for 5 mm. The masses are estimates:
six lever connectors, one XT60 half and about 0.4 m of wire inside the body, 45 g; the part of the stop's 12 AWG lead that
the robot carries at the roof's right rear edge, 12 or 24 g. Writes extra_mass.txt.
"""

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "robot"))
from soduck import library, support  # noqa: E402

INSIDE_G, INSIDE_Z = 45.0, -20.0
CASES = [("without the connectors", ())] + [(f"{INSIDE_G:.0f} g in the body at x {x}, y {y}", ((INSIDE_G, x, y, INSIDE_Z),))
                                 for x, y in ((-78, 0), (-40, 0), (-13, 0), (10, 0), (10, 30), (10, -30), (40, 0))] \
    + [(f"{g} g hanging at the roof's right rear", ((g, -110, -40, 100),)) for g in (12, 24)] \
    + [("24 g hanging at the mount's foot", ((24, -13, 0, 100),))]


def poses():
    """(name, margins of every case to each support edge (mm), the same distance as a linear function of a trunk point)."""
    check = support.Support()
    arm, out = check.arm, []
    for stance, stored in library.load()[0].items():
        for name, motion in stored.library.items():
            for i in sorted(set(range(0, len(motion.postures), 8)) | {len(motion.postures) - 1}):
                q = motion.postures[i]
                arm.set_stance(q[:10])
                jaw = 0.0 if motion.jaw_path is None else motion.jaw_path[i]
                edge = [1000 * -(arm.support_n @ (np.array(p, float) / 1000 @ arm.basis.T) + arm.support_d)
                        for p in ((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1))]
                out.append((f"{stance} {name}", 1000 * check.distances(check.moment(q[10:], jaw)),
                            np.stack([edge[0]] + [e - edge[0] for e in edge[1:]])))
    return 1000 * check.total[:, None], out


def worst(total, stored, masses):
    """The smallest margin, and the motions with one below 5 mm: distances add up weighted by mass."""
    low = {}
    for name, d, line in stored:
        top, mass = total * d, total.copy()
        for g, *p in masses:
            top, mass = top + g * (np.r_[1.0, p] @ line), mass + g
        low[name] = min(low.get(name, np.inf), float((top / mass).min()))
    return min(low.values()), sorted(n for n, v in low.items() if v < 5)


def main():
    total, stored = poses()
    out = -float(sum(a["grams"] for a in json.loads((HERE.parent / "handoff/handoff.json").read_text())["additions"] if "connectors" in a["what"]))
    keep = [k for k, name in enumerate(support.Support().names) if name.endswith("connectors back")]
    total, stored = total[keep], [(name, d[keep], line) for name, d, line in stored]
    lines = [f"{len(stored)} postures of the stored motions, {len(keep)} places of the electronics. Static support, simulation only.",
             f"{'one more mass on the trunk':44s} {'smallest margin':>16s}   motions below 5 mm"]
    for label, masses in CASES:
        margin, below = worst(total, stored, ((out, -40, 0, INSIDE_Z),) + masses)
        lines.append(f"{label:44s} {margin:13.2f} mm   {', '.join(below) or 'none'}")
    text = "\n".join(lines) + "\n"
    print(text, end="")
    (HERE / "extra_mass.txt").write_text(text, encoding="utf-8")


if __name__ == "__main__":
    main()
