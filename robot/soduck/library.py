"""The stored motions as the program loads them: data/motions.json, written by robot/tools/export_motions.py.

The file holds, for each stance ("study", "walking"), the hub, the park posture, the jaw's range
at the hub, and every checked motion from the hub: its postures (sixteen joints, finely
sampled, so each is played through rather than stopped at) and the jaw's range the study
checked it over (for the path, and at its two ends), or the jaw's angle at every posture
("jaw_path", the pickup) with the angle it is held at on the way back ("back_jaw": checked over
the whole path; without it the motion has no way back). Each set also states its feet tolerance:
how far from the hub's the feet may read, as the program reads them from the leg angles, with
standing there, the legs' move to the hub and the park from there passing the search's tests.
A set may also say where the walking policy stops ("stand": the ten leg angles there and a tolerance
of their own), when that is not at the hub: the program reads the stance there too, and settles to the hub.
The program requires an explicit feet tolerance for each set. A park with substituted
leg angles must also pass the equipment support check.
Motions between the two hubs, with the robot lifted, are kept apart ("restance"). Targets with
no checked path are listed with the reason, not dropped (DESIGN 7.6).

    {"format": 1, "joints": [...16 names...], "jaw": {"closed": 0.0, "open": 0.9},
     "sets": {"study": {"hub": [...], "park": [...], "hub_jaw": [lo, hi],
                        "motions": {"hub_to_park": {"postures": [[...]], "jaw": [lo, hi],
                                                    "start_jaw": [lo, hi], "end_jaw": [lo, hi]}, ...},
                        "without_path": {"64": "no posture passes"},
                        "feet_tolerance": {"mm": 3.0, "deg": 2.0},
                        "stand": {"legs": [...10...], "mm": 5.0, "deg": 3.0}}, ...},
     "restance": {"study>walking": {...motion...}}, "source": {...}}
"""

import json
import math
from pathlib import Path

from . import config, support
from .modes import StoredSet
from .motions import MAX_SPEED, Motion

MOTIONS = Path(__file__).resolve().parent / "data" / "motions.json"
FORMAT = 1


def _pair(value):
    return None if value is None else (float(value[0]), float(value[1]))


def motion(name, entry):
    speed = MAX_SPEED if entry.get("speed_deg_s") is None else math.radians(entry["speed_deg_s"])
    if not 0 < speed <= MAX_SPEED:                       # slower than the program's own limit, never faster
        raise ValueError(f"{name}: speed_deg_s {entry['speed_deg_s']}")
    return Motion(entry["postures"], speed=speed, name=name, through=True, jaw=_pair(entry.get("jaw")),
                  start_jaw=_pair(entry.get("start_jaw")), end_jaw=_pair(entry.get("end_jaw")),
                  jaw_path=entry.get("jaw_path"), back_jaw=entry.get("back_jaw"))


def feet_tolerance(data):
    """Each stance's feet tolerance (mm, deg) from the file's contents; None where it states none.

    None means the search found no level at which the stance's checks pass, or was not asked.
    The caller must not put a number in its place: cli run refuses such a file."""
    out = {}
    for stance, entry in data["sets"].items():
        value = entry.get("feet_tolerance")
        out[stance] = None if value is None else (float(value["mm"]), float(value["deg"]))
    return out


def stands(data):
    """stance -> (ten leg angles, (mm, deg)): where the walking policy stops, when that is not at the hub, and
    how far from there the feet may read. The search checked standing there and the settle to the hub."""
    out = {}
    for stance, entry in data["sets"].items():
        value = entry.get("stand")
        if value is not None:
            out[stance] = (tuple(float(v) for v in value["legs"]), (float(value["mm"]), float(value["deg"])))
    return out


def missing_feet_tolerance(path, tolerance):
    """The refusal for a file in which a stance states no feet tolerance (feet_tolerance's None), or None.
    Both ways of running the program, cli run and the walking script, refuse such a file."""
    without = sorted(stance for stance, value in tolerance.items() if value is None)
    if not without:
        return None
    return (f"{path} states no feet tolerance for {', '.join(without)}: the search found none, and none is assumed. "
            "Run spikes/stored_motions/search.py and robot/tools/export_motions.py again")


def left_out(settings, stance):
    """The reaches of a stance that stage 4 left out for good, from duck_config.json's `left_out`."""
    kept = settings.get("left_out") if isinstance(settings, dict) else None
    names = kept.get(stance) if isinstance(kept, dict) else None
    return [t for t in names if isinstance(t, str)] if isinstance(names, list) else []


def load(path=MOTIONS):
    """(sets: stance -> StoredSet, restance: (from, to) -> Motion, the file's contents)."""
    with open(path, encoding="utf-8") as stream:
        data = json.load(stream)
    if data.get("format") != FORMAT:
        raise ValueError(f"{path}: format {data.get('format')}, this program reads {FORMAT}")
    if tuple(data["joints"]) != config.JOINTS_16:
        raise ValueError(f"{path}: the joints are not in the program's order")
    closed = data["jaw"]["closed"]
    balance = support.Support()
    sets = {}
    for stance, entry in data["sets"].items():
        library = {name: motion(f"{stance}: {name}", m) for name, m in entry["motions"].items()}
        sets[stance] = StoredSet(library, entry["hub"], entry["park"], _pair(entry.get("hub_jaw")), closed)
        park = library.get("hub_to_park")
        if park is not None:
            sets[stance].park_supported = balance.park_check(park.postures, closed)
    restance = {}
    for key, entry in data.get("restance", {}).items():
        a, b = key.split(">")
        restance[(a, b)] = motion(f"{a} hub to {b} hub", entry)
        restance[(b, a)] = restance[(a, b)].reversed()
    return sets, restance, data
