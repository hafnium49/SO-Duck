"""Turn the stored-motion search into the program's file (DESIGN 7.6).

    python robot/tools/export_motions.py        # spikes/stored_motions/stored.json -> robot/soduck/data/motions.json

What it takes from the search, and how:
- the joints: the study's sixteen columns are the program's JOINTS_16, in the same order and
  units (rad). The matching search also gets the support refinements recorded in
  spikes/stored_motions/support_fit.json;
- each motion from a hub: its postures; the jaw's range on the path and at its start, closed,
  as the path was checked; at its end, the end posture's range; or the pickup's jaw path, with
  the jaw it is held at on the way back where the search checked that;
- the reaches' and the park's speed, below the program's own limit (REACH_DEG_S);
- each set's hub, park, the jaw's range at the hub, and the targets without a path, with why;
- each set's feet tolerance: the largest level of the search's table up to which standing with
  the feet that far off, the legs' move to the hub and the park from there all pass;
- where the walking policy stops, when its feet read outside that tolerance, with a tolerance of its own;
- the move between the two hubs, with the robot lifted.

Angles are written to five decimals. A joint the search left on one of the program's limits
must not round to the far side of it, so it is written as the nearest value inside.

It refuses the file of a quick run, one whose joints are not the program's, one with a
posture further outside the program's arm limits than rounding explains, and one in which a
stance has no feet tolerance: the program is not left to assume one.
"""

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np

ROBOT = Path(__file__).resolve().parents[1]
ROOT = ROBOT.parent
sys.path.insert(0, str(ROBOT))

from soduck import arm as armlib  # noqa: E402
from soduck import config, library  # noqa: E402

STORED = ROOT / "spikes" / "stored_motions" / "stored.json"
REACH_DEG_S = 12.0                    # of the 30 that soduck/motions.py allows a joint: the trim of the legs that give way under the arm keeps up
DIGITS = 5            # 1e-5 rad, a hundredth of a servo step


STEP = 10.0 ** -DIGITS
ARM_LIMITS = {10 + k: config.arm_limits_rad()[name] for k, name in enumerate(config.ARM)}   # column: (low, high)


def rounded(rows):
    """Rows of sixteen angles at DIGITS decimals, the arm's inside the program's limits (see the top)."""
    out = []
    for row in rows:
        row = [round(float(v), DIGITS) for v in row]
        for k, (low, high) in ARM_LIMITS.items():
            if row[k] < low - STEP or row[k] > high + STEP:
                raise SystemExit(f"{config.JOINTS_16[k]} at {row[k]} rad is outside the program's limits {low:.5f} to {high:.5f}")
            if row[k] < low:
                row[k] = round(math.ceil(low / STEP) * STEP, DIGITS)
            elif row[k] > high:
                row[k] = round(math.floor(high / STEP) * STEP, DIGITS)
        out.append(row)
    return out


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


def stand(policy, feet):
    """{"stand": ...} when the policy stops outside the hub's own tolerance and the search passed standing there:
    the program then reads the walking stance at that place too, and settles from it to the hub."""
    if policy is None or (policy["reads_mm"] <= feet["mm"] and policy["reads_deg"] <= feet["deg"]):
        return {}
    around = tolerance(policy.get("tolerance") or [])
    if policy["failing"] or around is None:
        return {}
    return {"stand": {"legs": [round(float(v), DIGITS) for v in policy["legs"]], **around}}


def motion(entry, closed):
    out = {"postures": rounded(entry["postures"])}
    if entry.get("jaw_path") is not None:
        out["jaw_path"] = [round(float(v), DIGITS) for v in entry["jaw_path"]]
        if entry.get("back_jaw") is not None:
            out["back_jaw"] = round(float(entry["back_jaw"]), DIGITS)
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
        for name, m in motions.items():
            if name != "hub_to_pickup":
                m["speed_deg_s"] = REACH_DEG_S
        feet = tolerance(entry["tolerance"])
        if feet is None:
            first = entry["tolerance"][0] if entry["tolerance"] else None
            raise SystemExit(f"{stance}: no feet tolerance: " + (
                "the search was run without it" if first is None else
                f"at {first['mm']} mm, {first['deg']} deg already {', '.join(first['failing'])} fail") +
                ". Nothing is assumed in its place")
        sets[stance] = {
            "hub": rounded([entry["hub"]])[0],
            "park": rounded([entry["park"]])[0],
            "hub_jaw": pair(entry["hub_jaw"]),
            "motions": motions,
            "without_path": entry["without_path"],
            "feet_tolerance": feet,
            "covered": entry["covered"],
            "as_stored": entry.get("as_stored") if stance == "study" else None,   # the study's count means its own stance
            "policy_stand": entry.get("policy_stand"),
            **stand(entry.get("policy_stand"), feet),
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


def lean(rows, end):
    """Bring the legs of a path, which stand at a hub, to `end` with zero slope at both ends and both soles where they are."""
    hub, end = np.array(rows[0][:10]), np.array(end)
    arm = armlib.load_arm()

    def soles(legs):
        left, right = armlib.sole_frames(arm, legs)
        return np.linalg.inv(left) @ right
    planted = soles(hub)

    def off(legs):
        now = soles(legs)
        R = now[:3, :3] @ planted[:3, :3].T
        return np.r_[(now - planted)[:3, 3] / 0.1, (R - R.T)[[2, 0, 1], [1, 2, 0]] / 2]
    for i, row in enumerate(rows):
        u = i / (len(rows) - 1)
        legs = hub + (3 * u * u - 2 * u ** 3) * (end - hub)
        for _ in range(4):
            r = off(legs)
            J = np.array([(off(legs + d) - r) / 1e-6 for d in 1e-6 * np.eye(10)]).T
            legs = legs - np.linalg.pinv(J) @ r
        row[:10] = [float(v) for v in legs]


def refine(data, digest, fit=None):
    """Apply only the support corrections, and leave out only the reaches, found for this exact search output (spikes/stored_motions/fit_support.py)."""
    if fit is None:
        raw = (STORED.parent / "support_fit.json").read_bytes().replace(b"\r\n", b"\n")
        fit = json.loads(raw)
        if digest != fit["stored.json"]:
            raise SystemExit("support_fit.json is of another search: without it the file would offer reaches that tip the robot over. "
                             "Run spikes/stored_motions/fit_support.py for this one, or give --without-fit for a file that is not for the robot")
        data["source"]["support_fit.json"] = hashlib.sha256(raw).hexdigest()
    park = data["sets"]["study"]["motions"]["hub_to_park"]
    rows = park["postures"]
    for i, row in enumerate(rows[1:-1], 1):
        row[10] += math.radians(fit["park_yaw_deg"]) * math.sin(math.pi * i / (len(rows) - 1))
    if fit.get("park_legs_rad"):
        lean(rows, fit["park_legs_rad"])
        data["sets"]["study"]["park"] = rounded(rows[-1:])[0]
    park["postures"] = rounded(rows)

    # Blend each new endpoint into the last part of the approach with zero slope
    # at both ends. Keep the search's sampling density when a joint travels further.
    count = fit["blend_steps"]
    for stance, targets in fit["ends_rad"].items():
        for name, end in targets.items():
            path = data["sets"][stance]["motions"]["hub_to_" + name]
            rows = path["postures"]
            start = len(rows) - 1 - count
            if not 0 < count < len(rows) or len(end) != len(rows[-1]):
                raise ValueError(f"invalid support fit for {stance} {name}")
            delta = [e - v for e, v in zip(end, rows[-1])]
            steps = count
            while True:
                tail = [rows[start]]
                for i in range(1, steps):
                    t = i / steps
                    index, fraction = divmod(i * count, steps)
                    j, u = start + index, fraction / steps
                    tail.append([a + (b - a) * u + d * t * t * (3 - 2 * t)
                                 for a, b, d in zip(rows[j], rows[j + 1], delta)])
                tail = rounded(tail + [end])
                if all(abs(x - y) <= math.radians(.5) for a, b in zip(tail, tail[1:]) for x, y in zip(a, b)):
                    break
                steps += 1
                if steps > 2 * count:
                    raise ValueError(f"cannot resample {stance} {name} within half a degree")
            path["postures"] = rows[:start] + tail

    # Reaches on which the robot tips over in the walking simulation (spikes/walking/reach.py) are not offered.
    for stance, names in fit.get("tips_over", {}).items():
        for name in names:
            if data["sets"][stance]["motions"].pop("hub_to_" + name, None) is None:
                raise ValueError(f"no motion {stance} {name} to leave out")
            data["sets"][stance]["without_path"][name] = "tips over in the walking simulation"


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--stored", default=str(STORED))
    parser.add_argument("--out", help="the robot's own file if not given")
    parser.add_argument("--without-fit", action="store_true", help="the search's own postures, tips and all: to try a new search, never for the robot")
    args = parser.parse_args()
    if args.without_fit and args.out is None:
        parser.error("--without-fit is not for the robot's own file: say where it goes with --out")
    args.out = args.out or str(library.MOTIONS)
    raw = Path(args.stored).read_bytes()
    data = export(json.loads(raw))
    data["source"]["stored.json"] = hashlib.sha256(raw.replace(b"\r\n", b"\n")).hexdigest()
    if not args.without_fit:
        refine(data, data["source"]["stored.json"])
    Path(args.out).write_text(json.dumps(data, separators=(",", ":")) + "\n", encoding="utf-8")
    sets, restance, _ = library.load(args.out)       # the program reads what was written
    for stance, s in sets.items():
        targets = [t for t in s.targets]
        tol = data["sets"][stance]["feet_tolerance"]
        print(f"{stance}: {len(targets)} motions from the hub ({', '.join(targets[-3:])} ...), of them "
              f"{sum(t.isdigit() for t in targets)} targets; park; feet tolerance {tol}")
    print(f"restance: {sorted(f'{a}>{b}' for a, b in restance)}; wrote {args.out}")


if __name__ == "__main__":
    main()
