"""Turn the stored-motion search into the program's file (DESIGN 7.6).

    python robot/tools/export_motions.py        # spikes/stored_motions/stored.json -> robot/soduck/data/motions.json

What it takes from the search, and how:
- the joints: the study's sixteen columns are the program's JOINTS_16, in the same order and
  units (rad), so the postures are copied as they are;
- each motion from a hub: its postures; the jaw's range on the path and at its start, closed,
  as the path was checked; at its end, the end posture's range; or the pickup's jaw path;
- each set's hub, park, the jaw's range at the hub, and the targets without a path, with why;
- each set's feet tolerance: the largest level of the search's table at which every stored
  posture, and the park's path, still pass;
- the move between the two hubs, with the robot lifted.

It refuses the file of a quick run, and one whose joints are not the program's.
"""

import argparse
import hashlib
import json
import sys
from pathlib import Path

ROBOT = Path(__file__).resolve().parents[1]
ROOT = ROBOT.parent
sys.path.insert(0, str(ROBOT))

from soduck import config, library  # noqa: E402

STORED = ROOT / "spikes" / "stored_motions" / "stored.json"
DIGITS = 5            # 1e-5 rad, a hundredth of a servo step


def rounded(rows):
    return [[round(float(v), DIGITS) for v in row] for row in rows]


def pair(value):
    return None if value is None else [round(float(value[0]), DIGITS), round(float(value[1]), DIGITS)]


def tolerance(table):
    """The largest (mm, deg) level at which nothing fails, or None."""
    best = None
    for level in table:
        if level["failing"]:
            break
        best = {"mm": level["mm"], "deg": level["deg"]}
    return best


def motion(entry, closed):
    out = {"postures": rounded(entry["postures"])}
    if entry.get("jaw_path") is not None:
        out["jaw_path"] = [round(float(v), DIGITS) for v in entry["jaw_path"]]
        return out
    shut = [closed, closed]
    out.update(jaw=shut, start_jaw=shut, end_jaw=pair(entry.get("end_jaw")) or shut)
    return out


def export(stored):
    if stored.get("quick"):
        raise SystemExit("this is a quick run's file: run the search in full")
    joints = tuple(c[:-len("_rad")] for c in stored["columns"])
    if joints != config.JOINTS_16:
        raise SystemExit(f"the search's joints {joints} are not the program's {config.JOINTS_16}")
    closed = 0.0
    sets = {}
    for stance, entry in stored["sets"].items():
        motions = {"hub_to_park": motion(entry["park_motion"], closed)}
        motions["hub_to_park"]["end_jaw"] = [closed, closed]   # closed on the pad (spikes/handoff)
        for name, m in entry["motions"].items():
            motions[f"hub_to_{name}"] = motion(m, closed)
        sets[stance] = {
            "hub": [round(float(v), DIGITS) for v in entry["hub"]],
            "park": [round(float(v), DIGITS) for v in entry["park"]],
            "hub_jaw": pair(entry["hub_jaw"]),
            "motions": motions,
            "without_path": entry["without_path"],
            "feet_tolerance": tolerance(entry["tolerance"]),
            "covered": entry["covered"],
        }
    restance = {}
    for key, rows in stored["restance"].items():
        if rows is not None:
            restance[key] = {"postures": rounded(rows), "jaw": [closed, closed]}
    return {
        "format": library.FORMAT,
        "joints": list(config.JOINTS_16),
        "jaw": {"closed": closed, "open": 0.9},
        "sets": sets,
        "restance": restance,
        "source": {"search": "spikes/stored_motions/search.py", "stored.json": None, "inputs": stored["sources"],
                   "carry": stored["carry"], "walking_legs_from": stored["walking_legs_from"],
                   "simulation_only": True},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--stored", default=str(STORED))
    parser.add_argument("--out", default=str(library.MOTIONS))
    args = parser.parse_args()
    raw = Path(args.stored).read_bytes()
    data = export(json.loads(raw))
    data["source"]["stored.json"] = hashlib.sha256(raw.replace(b"\r\n", b"\n")).hexdigest()
    Path(args.out).write_text(json.dumps(data, separators=(",", ":")) + "\n", encoding="utf-8")
    sets, restance, _ = library.load(args.out)       # the program reads what was written
    for stance, s in sets.items():
        targets = [t for t in s.targets]
        tol = data["sets"][stance]["feet_tolerance"]
        print(f"{stance}: {len(targets)} motions from the hub ({', '.join(targets[-3:])} ...), park; "
              f"feet tolerance {tol}")
    print(f"restance: {sorted(f'{a}>{b}' for a, b in restance)}; wrote {args.out}")


if __name__ == "__main__":
    main()
