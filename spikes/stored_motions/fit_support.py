"""Bring the reaches of stored.json that lose the 5 mm of static support under the equipment back over it.

    python spikes/stored_motions/fit_support.py            # writes support_fit.json for this stored.json

The search asks for 5 mm with the bare model. The robot also carries cables and electronics, in eight
planned layouts (spikes/handoff), and the jaw may open at the end of a reach. For each reach that falls
below 5 mm in any of them, this moves its end posture as little as it can: the tool stays within a
fraction of a millimetre and the soles stay planted. robot/tools/export_motions.py blends the new end into
the last 80 steps of the path. The study's park is helped by a turn of the shoulder yaw on its way down, and by
the legs, which lean the trunk forward under the parked arm.

It uses the guard's model, not the exact meshes: replay.py has to pass on the export afterwards.
Simulation only.
"""

import argparse
import hashlib
import json
import math
import sys
import tempfile
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(ROOT / "robot"), str(ROOT / "robot/tools"), str(ROOT / "spikes/handoff")]
import as_built  # noqa: E402
import check_paths  # noqa: E402
import export_motions  # noqa: E402
from soduck import arm as armlib  # noqa: E402
from soduck import config, library  # noqa: E402

STORED, FIT = HERE / "stored.json", HERE / "support_fit.json"
AIM_MM = 5.15                        # 5 mm and the servo grid's rounding
BLEND = 80                           # samples of the path the correction is spread over
LEG_RESERVE_DEG = 2.001              # inside each leg joint's range, as the search has it, and the rounding
MOVED = (0.5, 0.5, 0.2, 0.2)         # what a refit may leave: the tool's mm and deg, the soles' mm and deg
STOP_RAD = 0.003                     # two servo steps, kept from a build limit: there the servo's own limit stands too, and must cut no goal
BUILD = {10 + config.ARM.index(name): (-math.inf if low is None else math.radians(low), math.inf if high is None else math.radians(high))
         for name, (low, high) in config.BUILD_LIMITS_DEG.items()}
PARK_AIM_MM = 16.0                   # the study's park, on the floor: with 5 mm the robot tipped over on legs that give way
PARK_YAW_DEG = -5                    # the study's park: found on 2026-12-17, tried again on every new search


def log(R):
    """The rotation vector of a small rotation, rad."""
    return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2


def frames(arm, q):
    """The tool and the right sole, both seen from the left sole."""
    left, right = armlib.sole_frames(arm, q[:10])
    Rs, ps = arm.fk(q[10:], 0.0)
    tool = np.eye(4)
    tool[:3, :3], tool[:3, 3] = Rs[7], ps[7]
    back = np.linalg.inv(left)
    return back @ tool, back @ right


def off(a, b):
    """(mm, deg) of frame a against b, three each."""
    return 1000 * (a[:3, 3] - b[:3, 3]), np.degrees(log(a[:3, :3] @ b[:3, :3].T))


def fit(check, q0, jaw, aim=AIM_MM):
    """The posture nearest to q0 with `aim` mm in every layout. (posture, tool's mm and deg, soles' mm and deg)."""
    arm, q0 = check.arm, np.asarray(q0, float)
    tool0, sole0 = frames(arm, q0)

    def residuals(q):
        tool, sole = frames(arm, q)
        short = np.maximum(aim - check.margins(q, *jaw), 0.0)
        return np.r_[0.02 * np.degrees(q - q0), np.concatenate(off(tool, tool0)) / 0.2, np.concatenate(off(sole, sole0)) / 0.05, 100 * short,
                     20 * np.maximum(shoulder(arm, q) - 0.98, 0.0)]
    low, high = np.full(16, -math.pi), np.full(16, math.pi)
    low[:10], high[:10] = as_built.leg_ranges().T + np.radians([[LEG_RESERVE_DEG], [-LEG_RESERVE_DEG]])
    for k, (a, b) in export_motions.ARM_LIMITS.items():
        c, d = BUILD.get(k, (-math.inf, math.inf))
        low[k], high[k] = max(a + 1e-4, c + 1.1 * STOP_RAD), min(b - 1e-4, d - 1.1 * STOP_RAD)
    q = least_squares(residuals, np.clip(q0, low + 1e-6, high - 1e-6), bounds=(low, high), diff_step=1e-6, x_scale=0.01, max_nfev=200).x
    tool, sole = frames(arm, q)
    return q, [float(np.linalg.norm(v)) for v in (*off(tool, tool0), *off(sole, sole0))]


def park_legs(check, park, jaw):
    """The leg angles nearest to the hub's that give the parked arm PARK_AIM_MM of support in every layout, the soles where they are."""
    arm, park = check.arm, np.asarray(park, float)
    sole0 = frames(arm, park)[1]
    low, high = as_built.leg_ranges().T + np.radians([[LEG_RESERVE_DEG], [-LEG_RESERVE_DEG]])

    def residuals(legs):
        q = np.r_[legs, park[10:]]
        return np.r_[0.02 * np.degrees(legs - park[:10]), np.concatenate(off(frames(arm, q)[1], sole0)) / 0.05,
                     100 * np.maximum(PARK_AIM_MM - check.margins(q, *jaw), 0.0)]
    legs = least_squares(residuals, np.clip(park[:10], low + 1e-6, high - 1e-6), bounds=(low, high), diff_step=1e-6, x_scale=0.01, max_nfev=300).x
    return [round(float(v), 5) for v in legs]


def shoulder(arm, q):
    """The gravity torque on the shoulder pitch, empty and with the payload, as shares of their limits."""
    arm.set_stance(q[:10])
    _, empty, loaded = arm.balance(*arm.fk(q[10:], 0.0))
    return np.array([empty / arm.limit_empty, loaded / arm.limit_loaded])


def failing(data, only=None):
    """{(stance, motion): mm} below 5 mm somewhere, as stored or as played. only: those that changed, and the parks."""
    if only is not None:
        data = dict(data, sets={stance: dict(group, motions={n: m for n, m in group["motions"].items() if n == "hub_to_park" or (stance, n) in only})
                                for stance, group in data["sets"].items()})
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "motions.json"
        path.write_text(json.dumps(data), encoding="utf-8")
        sets, _, _ = library.load(path)
    out = {}
    for playback in (False, True):
        for results in check_paths.replay(sets, playback).values():
            for margin, stance, name, direction, index, count, below in results:
                if below:
                    out[stance, name] = min(margin, out.get((stance, name), math.inf))
    return out


def at_a_limit(data):
    """The reaches that come within STOP_RAD of a build limit."""
    return {(stance, name) for stance, group in data["sets"].items() for name, m in group["motions"].items()
            for k, (a, b) in BUILD.items() if min(r[k] for r in m["postures"]) < a + STOP_RAD or max(r[k] for r in m["postures"]) > b - STOP_RAD}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", type=Path, default=FIT)
    parser.add_argument("--tips", type=Path, help="spikes/walking/reach.py's results, after firmer.py: the reaches that still tip over are not offered")
    parser.add_argument("--keep", action="store_true", help="after firmer.py on some reaches of the same search: keep the fit, the park and what is left out, and look at every motion offered again")
    args = parser.parse_args()
    if args.tips and args.keep:
        parser.error("--tips and --keep: one after the other")
    raw = STORED.read_bytes()
    stored = json.loads(raw)
    digest = hashlib.sha256(raw.replace(b"\r\n", b"\n")).hexdigest()
    found = dict({"stored.json": digest}, park_yaw_deg=0, blend_steps=BLEND, ends_rad={}, tips_over={})
    check, short, close = check_paths.Replay(), None, set()
    if args.tips:
        found = json.loads(args.out.read_text(encoding="utf-8"))
        if found["stored.json"] != digest:
            raise SystemExit("the fit is of another search")
        leave_out(found, json.loads(args.tips.read_text(encoding="utf-8")))
    if args.keep:
        found = dict(json.loads(args.out.read_text(encoding="utf-8")), **{"stored.json": digest})
    closed = stored["sets"]["study"]["hub_jaw"][0]
    if not (args.tips or args.keep):            # leaving reaches out does not move the park: another processor's solver ends up to 0.5 degrees elsewhere
        found["park_legs_rad"] = park_legs(check, stored["sets"]["study"]["park"], (closed, closed))
    for attempt in range(8):
        data = export_motions.export(stored)
        export_motions.refine(data, digest, found)
        short = failing(data, None if short is None else {*short, *close})
        print(f"{len(short)} motions below 5 mm" + "".join(f"\n  {s} {n}: {m:.3f} mm" for (s, n), m in sorted(short.items())), flush=True)
        close = at_a_limit(data)
        print(f"{len(close)} at a build limit: {', '.join(f'{s} {n}' for s, n in sorted(close)) or 'none'}", flush=True)
        if not short and not close:
            break
        for stance, name in sorted({*short, *close}):
            if (stance, name) in short and name == "hub_to_park" and stance == "study" and not found["park_yaw_deg"]:
                found["park_yaw_deg"] = PARK_YAW_DEG
                continue
            target = name.removeprefix("hub_to_")
            if not target.isdigit():
                raise SystemExit(f"{stance} {name} is not a reach: it needs another way down")
            motion = data["sets"][stance]["motions"][name]
            before = stored_end(stored, stance, target)
            q, error = fit(check, before, motion["end_jaw"], AIM_MM + 0.3 * attempt)
            found["ends_rad"].setdefault(stance, {})[target] = [round(float(v), 5) for v in q]
            print(f"  {stance} {target}: tool {error[0]:.3f} mm {error[1]:.3f} deg, soles {error[2]:.3f} mm {error[3]:.3f} deg, "
                  f"largest joint change {np.degrees(np.abs(q - before)).max():.1f} deg", flush=True)
    else:
        raise SystemExit("still below 5 mm, or at a build limit")
    args.out.write_text(json.dumps(found, indent=2) + "\n", encoding="utf-8")
    print(f"written: {args.out}")


def leave_out(found, results):
    """What tips the robot over in the walking simulation is left out of the export."""
    for stance, names in tipped(results).items():
        if other := [n for n in names if not n.isdigit()]:
            raise SystemExit(f"{stance} {other} tips over and is not a reach: it needs another posture")
        found["tips_over"][stance] = sorted({*found["tips_over"].get(stance, []), *names})
        for name in names:
            found["ends_rad"].get(stance, {}).pop(name, None)
        print(f"  {stance}: {len(names)} left out: {', '.join(names) or 'none'}")


def tipped(results):
    """{stance: names of the reaches that tip over on any of the robots} in reach.py's results."""
    return {stance: sorted({name for reaches in by_robot.values() for name, r in reaches.items() if r["tipped"]}) for stance, by_robot in results.items()}


def stored_end(stored, stance, target):
    return np.array(stored["sets"][stance]["motions"][target]["postures"][-1], float)


if __name__ == "__main__":
    main()
