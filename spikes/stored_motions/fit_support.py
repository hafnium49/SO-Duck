"""Bring the reaches of stored.json that lose the 5 mm of static support under the equipment back over it.

    python spikes/stored_motions/fit_support.py            # writes support_fit.json for this stored.json

The search asks for 5 mm with the bare model. The robot also carries cables and electronics, in seven
planned layouts (spikes/handoff), and the jaw may open at the end of a reach. For each reach that falls
below 5 mm in any of them, this moves its end posture as little as it can: the tool stays within a
fraction of a millimetre and the soles stay planted. robot/tools/export_motions.py blends the new end into
the last 80 steps of the path. The study's park is helped by a turn of the shoulder yaw on its way down.

It uses the guard's model, not the exact meshes: replay.py has to pass on the export afterwards.
Simulation only.
"""

import argparse
import hashlib
import json
import math
import sys
import tempfile
from multiprocessing import Pool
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
from soduck import library  # noqa: E402

STORED, FIT = HERE / "stored.json", HERE / "support_fit.json"
AIM_MM = 5.15                        # 5 mm and the servo grid's rounding
AIMS = (24.0, 20.0, 16.0, 12.0, 9.0)   # mm of support tried for a reach that tipped over in the walking simulation
BLEND = 80                           # samples of the path the correction is spread over
LEG_RESERVE_DEG = 2.001              # inside each leg joint's range, as the search has it, and the rounding
MOVED = (0.5, 0.5, 0.2, 0.2)         # what a refit may leave: the tool's mm and deg, the soles' mm and deg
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
        low[k], high[k] = a + 1e-4, b - 1e-4
    q = least_squares(residuals, np.clip(q0, low + 1e-6, high - 1e-6), bounds=(low, high), diff_step=1e-6, x_scale=0.01, max_nfev=200).x
    tool, sole = frames(arm, q)
    return q, [float(np.linalg.norm(v)) for v in (*off(tool, tool0), *off(sole, sole0))]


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


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", type=Path, default=FIT)
    parser.add_argument("--tips", type=Path, help="spikes/walking/reach.py's results: the reaches that tip over there get as much support as they can hold")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--drop", action="store_true", help="with --tips: those reaches are not offered instead")
    args = parser.parse_args()
    raw = STORED.read_bytes()
    stored = json.loads(raw)
    digest = hashlib.sha256(raw.replace(b"\r\n", b"\n")).hexdigest()
    found = dict({"stored.json": digest}, park_yaw_deg=0, blend_steps=BLEND, ends_rad={}, tips_over={})
    check, short = check_paths.Replay(), None
    if args.tips:
        found = json.loads(args.out.read_text(encoding="utf-8"))
        if found["stored.json"] != digest:
            raise SystemExit("the fit is of another search")
        steady(stored, check, found, json.loads(args.tips.read_text(encoding="utf-8")), args.drop, args.jobs)
    for attempt in range(8):
        data = export_motions.export(stored)
        export_motions.refine(data, digest, found)
        short = failing(data, short)
        print(f"{len(short)} motions below 5 mm" + "".join(f"\n  {s} {n}: {m:.3f} mm" for (s, n), m in sorted(short.items())), flush=True)
        if not short:
            break
        for stance, name in short:
            if name == "hub_to_park" and stance == "study" and not found["park_yaw_deg"]:
                found["park_yaw_deg"] = PARK_YAW_DEG
                continue
            target = name.removeprefix("hub_to_")
            if not target.isdigit():
                raise SystemExit(f"{stance} {name} is not a reach: it needs another way down")
            whole = found.get("whole_path", {}).get(stance, [])
            if target in whole:                          # bending the whole path cost support on the way: as it was before
                whole.remove(target)
                del found["ends_rad"][stance][target]
                print(f"  {stance} {target}: its path stays as it was", flush=True)
                continue
            motion = data["sets"][stance]["motions"][name]
            before = stored_end(stored, stance, target)
            q, error = fit(check, before, motion["end_jaw"], AIM_MM + 0.3 * attempt)
            found["ends_rad"].setdefault(stance, {})[target] = [round(float(v), 5) for v in q]
            print(f"  {stance} {target}: tool {error[0]:.3f} mm {error[1]:.3f} deg, soles {error[2]:.3f} mm {error[3]:.3f} deg, "
                  f"largest joint change {np.degrees(np.abs(q - before)).max():.1f} deg", flush=True)
    else:
        raise SystemExit("still below 5 mm")
    args.out.write_text(json.dumps(found, indent=2) + "\n", encoding="utf-8")
    print(f"written: {args.out}")


def firmer(job):
    """The posture with the most of AIMS that one reach holds with the tool and the soles in place, and what it leaves; or None.
    The whole path bends towards it, and every posture of it passes the guard."""
    stance, name, stored, digest, park, q0, jaw = job
    check = check_paths.Replay()
    for aim in AIMS:
        q, error = fit(check, q0, jaw, aim)
        end = [round(float(v), 5) for v in q]
        if float(check.margins(q, *jaw).min()) < aim - 0.2 or any(e > most for e, most in zip(error, MOVED)):
            continue
        data = export_motions.export(stored)
        try:
            export_motions.refine(data, digest, dict({"stored.json": digest}, park_yaw_deg=park, blend_steps=BLEND, ends_rad={stance: {name: end}},
                                                     whole_path={stance: [name]}))
        except ValueError:
            continue
        if all(passes(check.arm, np.array(row), jaw[0]) for row in data["sets"][stance]["motions"]["hub_to_" + name]["postures"]):
            return aim, end, error, float(np.degrees(np.abs(q - q0)).max())
    return None


def passes(arm, row, jaw):
    arm.set_stance(row[:10])
    return arm.check(row[10:], jaw, *arm.fk(row[10:], jaw))[0]


def steady(stored, check, found, results, drop, jobs):
    """More support for the reaches that tipped over in the walking simulation, or, with drop, their names for the export to leave out."""
    todo = []
    for stance, by_robot in results.items():
        tipped = sorted({name for robot, reaches in by_robot.items() for name, r in reaches.items() if r["tipped"]})
        for name in tipped:
            if drop or not name.isdigit():
                found["tips_over"].setdefault(stance, []).append(name)
                found["ends_rad"].get(stance, {}).pop(name, None)
                print(f"  {stance} {name}: left out")
                continue
            motion = stored["sets"][stance]["motions"][name]
            before = stored_end(stored, stance, name)
            jaw = motion.get("end_jaw") or [0.0, 0.0]
            todo.append((stance, name, slim(stored, stance, name), found["stored.json"], found["park_yaw_deg"], before, jaw))
    with Pool(jobs) as pool:
        for (stance, name, *_), got in zip(todo, pool.imap(firmer, todo)):
            if got is None:
                print(f"  {stance} {name}: less than {AIMS[-1]:g} mm of support without moving the tool or meeting something", flush=True)
                continue
            aim, end, error, change = got
            print(f"  {stance} {name}: {aim:g} mm of support; tool {error[0]:.2f} mm {error[1]:.2f} deg, soles {error[2]:.2f} mm {error[3]:.2f} deg, "
                  f"largest joint change {change:.1f} deg", flush=True)
            found["ends_rad"].setdefault(stance, {})[name] = end
            whole = found.setdefault("whole_path", {}).setdefault(stance, [])
            whole[:] = sorted({*whole, name})


def slim(stored, stance, name):
    """stored with this one motion, and the parks, which the export asks for."""
    return dict(stored, sets={s: dict(group, motions={n: m for n, m in group["motions"].items() if n == "park" or (s, n) == (stance, name)})
                              for s, group in stored["sets"].items()})


def stored_end(stored, stance, target):
    return np.array(stored["sets"][stance]["motions"][target]["postures"][-1], float)


if __name__ == "__main__":
    main()
