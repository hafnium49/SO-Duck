"""Replay the program's file through the search's own checks: every posture of every stored motion.

    OPENBLAS_NUM_THREADS=1 python spikes/stored_motions/replay.py

The search checks its paths before they are rounded and exported. This reads
robot/soduck/data/motions.json, the file the robot's program plays, and gives each of its postures
the full check of a stored posture (search.Checker.check) at the stance of its set's hub:

- every motion from the hub as the program plays it: the jaw closed, or on the pickup's own path;
- the way back from the pickup, the jaw held where it ended (back_jaw);
- the park, whose last posture may rest on the pad;
- the move between the hubs, with the robot lifted.

It also says how far each motion's first posture is from its hub and the widest step of any joint.
Exit 0 if every posture passes. About 35 minutes and 2.8 GB. Simulation only.
"""

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))

import search  # noqa: E402
from search import pose_test, postures, say, use_stance  # noqa: E402


def stages(c, rows, pad=(), lifted=False):
    """For rows that fail: which checks, the smallest support margin (m) and self clearance (m)."""
    rows = np.array(np.atleast_2d(rows), float)
    robot, q = c.robot, rows[:, :16]
    failed = set()
    if not (np.all(q >= c.low - 1e-7, axis=1) & np.all(q <= c.high + 1e-7, axis=1)).all():
        failed.add("limits")
    frames, com = postures.place(robot, rows)
    margin = pose_test.GROUND.margin(com)
    if not lifted:
        if (margin < postures.MARGIN).any():
            failed.add("margin")
        floor = np.min([robot.lowest(n, frames) for n in robot.mesh if not n.startswith("foot_assembly")], axis=0)
        if (floor < -0.0001).any():
            failed.add("floor")
    if not (postures.leg_clearance(robot, frames) >= postures.LEG_GAP).all():
        failed.add("leg gap")
    if not postures.within_limit(robot, q).all():
        failed.add("shoulder load")
    for pair in c.pairs:
        hit = postures.pair_hits(robot, pair, frames)
        if set(pair[:2]) == {"gripper", "park_pad"}:
            hit[list(pad)] = False
        if hit.any():
            failed.add("meshes meet")
    clearance = c.self_clearance(frames)
    if (clearance < search.SELF_CLEARANCE).any():
        failed.add("5 mm between the arm's bodies")
    return sorted(failed), float(margin.min()), float(clearance.min())


def replay(c, data, before=None, names=None):
    """(postures checked, postures failing). before: a file whose motions passed already; those that are the same in it are left out.
    names: only these motions, written stance:motion."""
    checked = failing = 0

    def check(tag, rows, pad=(), lifted=False):
        nonlocal checked, failing
        ok = c.check(rows, pad=pad, lifted=lifted)
        checked += len(rows)
        bad = np.flatnonzero(~ok)
        if len(bad):
            failing += len(bad)
            where = {int(p): k for k, p in enumerate(bad)}
            why, margin, clearance = stages(c, rows[bad], pad=[where[p] for p in pad if p in where], lifted=lifted)
            say(f"  FAILS {tag}: {len(bad)} of {len(rows)} postures, from {bad[0]} to {bad[-1]}: {', '.join(why)}; "
                f"margin down to {1000 * margin:.2f} mm, clearance down to {1000 * clearance:.2f} mm")

    for stance, s in data["sets"].items():
        hub = np.array(s["hub"], float)
        use_stance(hub[:10])
        say(f"== {stance}: {len(s['motions'])} motions")
        check(f"{stance} hub", hub[None])
        step = gap = 0.0
        for name, m in s["motions"].items():
            if names is not None and f"{stance}:{name}" not in names:
                continue
            if before is not None and s["hub"] == before["sets"][stance]["hub"] and m == before["sets"][stance]["motions"].get(name):
                continue
            rows = np.array(m["postures"], float)
            step = max(step, float(np.abs(np.diff(rows, axis=0)).max()))
            gap = max(gap, float(np.abs(rows[0] - hub).max()))
            if "jaw_path" in m:
                jaw = np.array(m["jaw_path"], float)
                check(f"{stance} {name}, the jaw on its path", np.c_[rows, jaw])
                if m.get("back_jaw") is not None:
                    check(f"{stance} {name}, the way back with the jaw held", np.c_[rows, np.full(len(rows), m["back_jaw"])])
                step = max(step, float(np.abs(np.diff(jaw)).max()))
                continue
            pad = [len(rows) - 1] if name == "hub_to_park" else []
            for jaw in sorted(set(m["jaw"])):                      # the range the program keeps the jaw in on the way
                check(f"{stance} {name}, jaw {np.rad2deg(jaw):.0f} deg", np.c_[rows, np.full(len(rows), jaw)], pad=pad)
        say(f"  widest step {np.rad2deg(step):.3f} deg; first postures at most {np.rad2deg(gap):.4f} deg from the hub")
    for key, m in data["restance"].items():
        if names is not None or before is not None and m == before["restance"].get(key):
            continue
        rows = np.array(m["postures"], float)
        a, b = key.split(">")
        ends = max(np.abs(rows[0] - np.array(data["sets"][a]["hub"])).max(), np.abs(rows[-1] - np.array(data["sets"][b]["hub"])).max())
        say(f"== {key}, robot lifted: {len(rows)} postures; its ends at most {np.rad2deg(ends):.4f} deg from the hubs")
        check(key, rows, lifted=True)
    return checked, failing


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--motions", default=str(ROOT / "robot" / "soduck" / "data" / "motions.json"))
    parser.add_argument("--only", help="motions to check, as walking:hub_to_17,study:hub_to_park")
    parser.add_argument("--since", help="a motions file replayed before: only what has changed since is checked")
    args = parser.parse_args()
    data = json.loads(Path(args.motions).read_text(encoding="utf-8"))
    t0 = time.time()
    checked, failing = replay(search.Checker(), data, args.since and json.loads(Path(args.since).read_text(encoding="utf-8")), args.only and args.only.split(","))
    say(f"replay: {checked} postures checked, {failing} failing; {time.time() - t0:.0f} s")
    return 1 if failing else 0


if __name__ == "__main__":
    sys.exit(main())
