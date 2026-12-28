"""One grip for every lift: how near the legs and the arm come to two hands high on the trunk's sides over the centre of mass.

    python spikes/handling/high_grip.py      # half a minute; writes high_grip.txt

The robot as the stages lift it: the two stored stances, the arm on its pad or at its hub. A hand is a box 25 mm thick on the
side (z 60 to 95), a thumb one on the roof's edge. Distances to mesh vertices, mm, in the trunk's frame.
"""
import sys
from pathlib import Path
import numpy as np
import handling as h
import falls

sys.path.insert(0, str(h.REPO / "robot"))
HANDS = {"hand": ((55.0, 80.0), (60.0, 95.0)), "thumb": ((30.0, 55.0), (95.0, 125.0))}
AT = (-60.0, -20.0)               # x: 20 to 60 mm behind the arm's mount


def near(P, y, z):
    boxes = [((AT[0], y[0], z[0]), (AT[1], y[1], z[1])), ((AT[0], -y[1], z[0]), (AT[1], -y[0], z[1]))]
    return min(float(np.linalg.norm(P - np.clip(P, lo, hi), axis=1).min()) for lo, hi in boxes)


def main():
    from soduck import library
    sets, _, _ = library.load()
    body, rng, lines = h.Body(), np.random.default_rng(0), [__doc__.split("\n")[0], ""]
    names = list(falls.LEGS) + list(falls.ARM)
    for stance, s in sets.items():
        for where, q in (("arm on its pad", s.park), ("arm at its hub", s.hub)):
            q = np.asarray(q, float).reshape(-1, 16)[-1]
            body.pose(dict(zip(names, q)))
            legs, arm = body.points(body.legs), body.points(body.arm)
            com = body.com()
            lines.append(f"{stance}, {where}: centre of mass x {com[0]:.0f} y {com[1]:.0f}; " + "; ".join(
                f"{n} to the legs {near(legs, y, z):.0f}, to the arm {near(arm, y, z):.0f}" for n, (y, z) in HANDS.items()))
        worst = np.inf
        for _ in range(25):
            off = q.copy()
            off[:10] += np.radians(rng.uniform(-10, 10, 10))
            body.pose(dict(zip(names, off)))
            worst = min(worst, near(body.points(body.legs), *HANDS["hand"]))
        lines.append(f"{stance}, every leg joint up to 10 deg off, 25 tries: a hand to the legs {worst:.0f}")
    text = "\n".join(lines) + "\n"
    print(text)
    (h.HERE / "high_grip.txt").write_text(text, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
