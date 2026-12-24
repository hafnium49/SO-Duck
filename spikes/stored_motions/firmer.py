"""Give the reaches that tip the robot over in the walking simulation a posture and a path with more support.

    python spikes/stored_motions/firmer.py REACH.json [--jobs N]      # rewrites them in stored.json; same setup as search.py

The search takes the first posture with 5 mm between the centre of mass and the edge of the soles, on rigid legs. The real leg
servos give way, and spikes/walking/reach.py plays every stored motion on legs that do. For each reach that tips over in its
results, this looks for the posture with the most of AIMS that keeps the tool where it is, in every planned layout of the
equipment; gives it the search's own exact checks; and searches its path from the hub again. What finds none stays as it was.
Then fit_support.py, the export, replay.py and reach.py again. Simulation only.
"""

import argparse
import json
import multiprocessing
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fit_support  # noqa: E402
import search  # noqa: E402

AIMS = (24.0, 21.0, 18.0, 15.0, 12.0, 9.0)     # mm of support
VIAS = 5                                       # arm postures tried as a waypoint, where no direct path is clear
tools = {}


def named(job):
    return job[:2], firmer(job)


def ready():
    tools.update(exact=search.Checker(), layouts=fit_support.check_paths.Replay())


def firmer(job):
    """(aim, posture's path, how, the jaw's range, the path's smallest margin, what the posture leaves), or None."""
    stance, name, hub, end = job
    c, hub = tools["exact"], np.array(hub, float)
    search.use_stance(hub[:10])
    ends = []
    for aim in AIMS:
        q, error = fit_support.fit(tools["layouts"], end, (0.0, 0.0), aim)
        if tools["layouts"].margins(q, 0.0, 0.0).min() < aim - 0.2 or any(e > most for e, most in zip(error, fit_support.MOVED)):
            continue
        q = c.close_chain(q)[0]
        if c.beyond_stop(q) is not None or not c.check(q).all():
            continue
        rows = c.path_rows(hub, q)
        if c.path_ok(rows):
            return result(c, aim, rows, "direct", error)
        ends.append((aim, q, error))
    samples = search.postures.arm_starts(c.robot, 400, VIAS)
    for aim, q, error in ends[:1] + ends[-1:] if len(ends) > 1 else ends:
        rows, how = path(c, hub, q, samples)
        if rows is not None:
            return result(c, aim, rows, how, error)
    return None


def result(c, aim, rows, how, error):
    return aim, rows, how, c.jaw_range(rows[-1]), float(1000 * c.margin(rows).min()), error


def path(c, hub, q, samples):
    """search.find_path without its last resort, which takes minutes for one reach."""
    whole, c.graph_path = c.graph_path, lambda *a, **k: None
    try:
        return c.find_path(hub, q, samples)
    finally:
        c.graph_path = whole


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("reach", type=Path)
    parser.add_argument("--jobs", type=int, default=3)
    args = parser.parse_args()
    stored, t0 = json.loads(fit_support.STORED.read_text(encoding="utf-8")), time.time()
    names = fit_support.tipped(json.loads(args.reach.read_text(encoding="utf-8")))
    todo = [(stance, name, stored["sets"][stance]["hub"], stored["sets"][stance]["motions"][name]["postures"][-1])
            for stance, some in names.items() for name in some if name.isdigit() and "firmer_mm" not in stored["sets"][stance]["motions"][name]]
    better = 0
    with multiprocessing.get_context("spawn").Pool(args.jobs, initializer=ready) as pool:
        for (stance, name), got in pool.imap_unordered(named, todo):
            if got is None:
                search.say(f"  {stance} {name}: nothing with more support passes")
                continue
            aim, rows, how, jaw, margin, error = got
            better += 1
            stored["sets"][stance]["motions"][name].update(postures=search.as_list(rows), via=how, end_jaw=search.as_list(jaw), margin_mm=round(margin, 3),
                                                           firmer_mm=aim)
            fit_support.STORED.write_text(json.dumps(stored, separators=(",", ":")) + "\n", encoding="utf-8")   # a run broken off goes on from here
            search.say(f"  {stance} {name}: {aim:g} mm of support; {how}, {len(rows)} samples; tool {error[0]:.2f} mm {error[1]:.2f} deg")
    search.say(f"{better} of {len(todo)} reaches have more support; {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
