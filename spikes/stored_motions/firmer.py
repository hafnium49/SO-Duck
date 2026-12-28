"""Give the reaches that tip the robot over in the walking simulation a posture and a path with more support.

    python spikes/stored_motions/firmer.py REACH.json [--jobs N]      # rewrites them in stored.json; same setup as search.py
    python spikes/stored_motions/firmer.py --overloaded [--jobs N]    # another way for the reaches that load the shoulder too much

The search takes the first posture with 5 mm between the centre of mass and the edge of the soles, on rigid legs. The real leg
servos give way, and spikes/walking/reach.py plays every stored motion on legs that do. For each reach that tips over in its
results, this looks for the posture with the most of AIMS that keeps the tool where it is, in every planned layout of the
equipment; gives it the search's own exact checks; and searches its path from the hub again. What finds none stays as it was.

--overloaded: a printed part got heavier, and the way of a reach now loads the shoulder servo beyond the limit. The posture at its
end stays, and only the way there is searched again. An end beyond the limit has none and is named.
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
NUDGES_DEG, NUDGED = (2, 4, 8), 60              # how far the corners of a way that loads the shoulder too much are moved at first, and how often
tools = {}


def named(job):
    return job[:2], firmer(job)


def another(job):
    return job[:2], lighter(job)


def nudged(c, rows):
    """The stored way with its corners moved by a few degrees, so little that the legs carry it as before, or None: rows from the hub to where the way ends."""
    turns = np.diff(rows[:, 10:], axis=0)
    turns /= np.maximum(np.linalg.norm(turns, axis=1), 1e-9)[:, None]
    corners = [k + 1 for k in range(len(turns) - 1) if turns[k] @ turns[k + 1] < 0.9995]
    rng = np.random.default_rng(27)
    for most in NUDGES_DEG if len(corners) <= 5 else ():      # a way of more corners is no way of the search's
        for _ in range(NUDGED):
            nodes = rows[[0, *corners, len(rows) - 1]].copy()
            nodes[1:-1, 10:] += np.radians(rng.uniform(-most, most, (len(corners), 6)))
            if not all(c.light(np.linspace(a, b, 60)).all() for a, b in zip(nodes[:-1], nodes[1:])):
                continue
            parts = [c.path_rows(a, b) for a, b in zip(nodes[:-1], nodes[1:])]
            way = np.vstack([part[:-1] for part in parts[:-1]] + [parts[-1]])
            if c.path_ok(way):
                return way, most
    return None


def lighter(job):
    """As firmer's result, the end posture kept: a way from the hub that passes every check, the shoulder's load too. Or None."""
    stance, name, hub, end, stored = job
    c, hub, end = tools["exact"], np.array(hub, float), np.array(end, float)
    search.use_stance(hub[:10])
    samples = search.postures.arm_starts(c.robot, 400, 4 * VIAS)
    rows = np.array(stored["postures"], float)
    if name == "pickup":                         # its clip stays, from where the jaw opens above the cube
        jaw = np.array(stored["jaw_path"], float)
        above = int(np.argmax(np.abs(rows - rows[np.argmax(jaw > 0) - 1]).max(axis=1) < 1e-6))
        got = nudged(c, rows[:above + 1]) if above else None
        if got is not None:
            whole, path_jaw = np.vstack([got[0], rows[above + 1:]]), np.r_[np.zeros(len(got[0])), jaw[above + 1:]]
            held = np.c_[whole, np.full(len(whole), jaw[-1])]
            found = whole, path_jaw, f"{stored['via']}, its corners moved by up to {got[1]} deg", float(jaw[-1]) if c.check(held).all() else None
            found = found if c.check(np.c_[whole, path_jaw]).all() else None
        if got is None or found is None:         # or it is searched as search.py does
            found, _ = search.pickup_motion(c, hub, samples)
        return found and (None, found[0], found[2], dict(jaw_path=search.as_list(found[1]), back_jaw=None if found[3] is None else round(found[3], 6)),
                          float(1000 * c.margin(np.c_[found[0], found[1]]).min()), (0.0, 0.0))
    limited = np.clip(end, c.low, c.high)        # stored.json rounds an end on a limit to just beyond it
    end = limited if np.abs(limited - end).max() < 1e-4 else end
    if not c.check(end).all():
        return None
    got = nudged(c, np.vstack([rows[:-1], end]))
    if got is not None:
        return result(c, None, got[0], f"{stored['via']}, its corners moved by up to {got[1]} deg", (0.0, 0.0))
    rows, how = c.find_path(hub, end, samples)   # with its last resort: these are few
    return None if rows is None else result(c, None, rows, how, (0.0, 0.0))


def overloaded(stored):
    """{stance: reaches offered whose stored way, or its end, loads the shoulder beyond the limit}."""
    robot, out = search.Checker().robot, json.loads(fit_support.FIT.read_text(encoding="utf-8"))["tips_over"]
    return {stance: [name for name, motion in s["motions"].items() if (name.isdigit() or name == "pickup") and name not in out[stance]
                     and not search.postures.within_limit(robot, np.array(motion["postures"], float)[:, :16]).all()]
            for stance, s in stored["sets"].items()}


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
    parser.add_argument("reach", type=Path, nargs="?")
    parser.add_argument("--overloaded", action="store_true")
    parser.add_argument("--jobs", type=int, default=3)
    args = parser.parse_args()
    if (args.reach is None) != args.overloaded:
        parser.error("either reach.py's results or --overloaded")
    stored, t0 = json.loads(fit_support.STORED.read_text(encoding="utf-8")), time.time()
    names = overloaded(stored) if args.overloaded else fit_support.tipped(json.loads(args.reach.read_text(encoding="utf-8")))
    todo = [(stance, name, stored["sets"][stance]["hub"], stored["sets"][stance]["motions"][name]["postures"][-1],
             *([stored["sets"][stance]["motions"][name]] if args.overloaded else []))
            for stance, some in names.items() for name in some if args.overloaded or (name.isdigit() and "firmer_mm" not in stored["sets"][stance]["motions"][name])]
    better = 0
    with multiprocessing.get_context("spawn").Pool(args.jobs, initializer=ready) as pool:
        for (stance, name), got in pool.imap_unordered(another if args.overloaded else named, todo):
            if got is None:
                search.say(f"  {stance} {name}: {'no other way passes' if args.overloaded else 'nothing with more support passes'}")
                continue
            aim, rows, how, jaw, margin, error = got
            better += 1
            stored["sets"][stance]["motions"][name].update(postures=search.as_list(rows), via=how, margin_mm=round(margin, 3),
                                                           **(jaw if isinstance(jaw, dict) else {"end_jaw": search.as_list(jaw)}),
                                                           **({} if aim is None else {"firmer_mm": aim}))
            fit_support.STORED.write_text(json.dumps(stored, separators=(",", ":")) + "\n", encoding="utf-8")   # a run broken off goes on from here
            search.say(f"  {stance} {name}: {'the end as it was' if aim is None else f'{aim:g} mm of support'}; {how}, {len(rows)} samples; tool {error[0]:.2f} mm {error[1]:.2f} deg")
    search.say(f"{better} of {len(todo)} reaches {'have another way' if args.overloaded else 'have more support'}; {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
