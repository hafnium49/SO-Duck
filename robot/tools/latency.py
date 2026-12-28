"""Command against actual, from a recording: each joint's delay, and the loop's timing (BUILD_PLAN sections 5 and 10).

    python robot/tools/latency.py run.jsonl [--max-lag-ms 300] [--json out.json]

The recording is the controller's telemetry (`--record` of `python -m soduck run` or of the walking
script). Each joint's goal is what was last sent to it: the leg goals of the policy or of a stored
motion with the sag taken out, the arm's likewise. Its actual angle is what the next reads give. For each joint whose goal
moved, the delay is the shift of the goal that best matches the angles read (least squares over every
cycle, refined between cycles by a parabola). It is the joint's whole lag: the write, the servo's own
response under its gains and load, and the read. One cycle of it is the program's order, since each
cycle reads before it writes. The walking repository asks for the action delay of a built robot
(BUILD_PLAN section 10): this is the measured figure to give it, joint by joint, with the conditions of
the recording stated beside it.

That whole lag is no measure of the loop's delay: a sound servo follows late by its own damping over its stiffness,
57 ms in the arm, and its friction keeps it behind by an angle, which at a slow motion's 10 degrees a second is
100 ms more. later() takes both out for the arm's joints. It lets a servo with that lag, a friction to be found and
a slowly varying sag follow the goals sent, each time some cycles later, and gives the delay with which it does
what the joint did. That is what the walking simulation's trials added to their servos.

The loop's timing comes from the same rows: the bus read and the whole cycle, against the 20 ms period.
Delays are given in cycles too: a recording whose cycles were not 20 ms apart (a simulated run that does
not sleep) is read in cycles.
"""

import argparse
import gzip
import json
import math
import sys
import zlib
from pathlib import Path

import numpy as np

JOINTS = ("left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
          "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
          "shoulder_yaw", "shoulder_pitch", "forearm_pitch", "forearm_roll", "wrist_flex", "wrist_roll")
PERIOD_S = 0.02
OWN_LAG_S = 0.057                 # an arm servo's own: 0.60 N m s/rad of damping (collision/inputs/so101.xml) over P 16 at 0.661 N m/rad each (soduck/simbus.py)
FOLLOWS = 1 - math.exp(-PERIOD_S / OWN_LAG_S)
SAG_S = 1.0                       # how fast the sag may vary
FRICTION_DEG = (0.0, .1, .2, .3, .45, .6, .8, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0)
LATER_CYCLES = 10
FOLLOW_DEG, FOLLOWED = 10.0, 2    # a joint is followed where its goal moved by so much, in the recordings where each moved the most
ARM = slice(10, 16)
MIN_RANGE_DEG = 1.0               # a joint whose goal moved less than this has no delay to find


HERE_USED = ("t", "present", "leg_goal", "legs", "arm_goal", "arm", "bus_s", "cycle_s", "policy")          # of a row, by this file


def load(path, keys=None, broken=None):
    """The rows of a recording, with these keys alone if any are named: on the Pi a whole one takes up to 10 MB."""
    with (gzip.open if str(path).endswith(".gz") else open)(path, "rt", encoding="utf-8") as stream:
        rows = _rows(stream, broken)
        return list(rows) if keys is None else [{k: row[k] for k in keys if k in row} for row in rows]


def _rows(stream, broken):
    """broken: a list that takes the reason if the file ends in the middle, as after a cut of the power; what was read before stays. None: it raises."""
    try:
        for line in stream:
            if line.strip():
                yield json.loads(line)
    except (ValueError, OSError, EOFError, zlib.error) as why:
        if broken is None:
            raise
        broken.append(str(why))


def series(rows):
    """(t, goal, present): times (n,), the goal in force at each cycle's read (n, 16) and the angles read (n, 16), rad.
    A goal is in force from the cycle after it was sent; NaN before the first."""
    n = len(rows)
    t = np.array([float(r["t"]) for r in rows])
    goal = np.full((n, 16), np.nan)
    present = np.full((n, 16), np.nan)
    current = np.full(16, np.nan)
    for k, row in enumerate(rows):
        if row.get("gap"):                             # the walking program leaves out the time parked: what was sent before it is long past
            current = np.full(16, np.nan)
        goal[k] = current                              # what was sent before this cycle's read
        if row.get("present") is not None:
            present[k] = np.asarray(row["present"], float)
        legs = row.get("leg_goal") if row.get("leg_goal") is not None else row.get("legs")      # what was sent, not the posture asked for
        if legs is not None:
            current[:10] = np.asarray(legs, float)
        sent = row.get("arm_goal") if row.get("arm_goal") is not None else row.get("arm")    # the servos' goals, not the targets
        if sent is not None:
            current[10:] = np.asarray(sent, float)
    return t, goal, present


def delay(goal, present, max_lag):
    """(lag in cycles, rms error rad, samples) of the shift of goal that best matches present; None if too few samples."""
    errors = []
    for lag in range(max_lag + 1):
        g = goal[: len(goal) - lag] if lag else goal
        p = present[lag:]
        ok = np.isfinite(g) & np.isfinite(p)
        if ok.sum() < 10:
            errors.append(np.inf)
            continue
        errors.append(float(np.sqrt(np.mean((p[ok] - g[ok]) ** 2))))
    errors = np.array(errors)
    if not np.isfinite(errors).any():
        return None
    best = int(np.argmin(errors))
    lag = float(best)
    if 0 < best < max_lag and np.isfinite(errors[best - 1]) and np.isfinite(errors[best + 1]):
        a, b, c = errors[best - 1], errors[best], errors[best + 1]
        bend = a - 2 * b + c
        if bend > 0:
            lag = best + 0.5 * (a - c) / bend
    samples = int((np.isfinite(goal[: len(goal) - best]) & np.isfinite(present[best:])).sum())
    return lag, float(errors[best]), samples


def later(recordings):
    """{arm joint: {"later_ms", "friction_deg", "rms_deg"}}: by how much more than a sound servo of its own each joint follows late,
    over these recordings (lists of rows, which may come one by one). A joint that never moved by FOLLOW_DEG is left out."""
    moved = []
    for rows in recordings:
        _, goal, present = series(rows)
        goal, present = goal[:, ARM], present[:, ARM]
        whole = np.isfinite(goal).all(1) & np.isfinite(present).all(1)
        if whole.sum() >= 50:
            goal, present = goal[whole], present[whole]          # a cycle without an answer is left out: one in thousands
            moved.append((np.degrees(np.ptp(goal, axis=0)), goal, present))
    used = {k for j in range(6) for k in sorted(range(len(moved)), key=lambda k: -moved[k][0][j])[:FOLLOWED]}
    lags, behind = np.arange(LATER_CYCLES + 1), np.radians(FRICTION_DEG)[None, None, :]
    square, count = np.zeros((6, len(lags), len(FRICTION_DEG))), np.zeros(6)
    for k in sorted(used):
        span, goal, present = moved[k]
        x = np.tile(present[0][:, None, None], (1, len(lags), len(FRICTION_DEG)))
        sag, error = np.zeros_like(x), np.zeros_like(x)
        for i in range(1, len(goal)):
            off = goal[np.maximum(i - lags, 0)].T[:, :, None] + sag - x
            x += FOLLOWS * np.sign(off) * np.maximum(np.abs(off) - behind, 0.0)
            e = present[i][:, None, None] - x
            error += e * e
            sag += e * PERIOD_S / SAG_S
            x += e * PERIOD_S / SAG_S
        far = span >= FOLLOW_DEG
        square[far] += error[far]
        count[far] += len(goal)
    out = {}
    for j in np.flatnonzero(count):
        a, b = np.unravel_index(np.argmin(square[j]), square[j].shape)
        rms, lag = np.sqrt(square[j].min(axis=1) / count[j]), float(a)
        if 0 < a < LATER_CYCLES:
            bend = rms[a - 1] - 2 * rms[a] + rms[a + 1]
            lag = a + 0.5 * (rms[a - 1] - rms[a + 1]) / bend if bend > 0 else lag
        out[JOINTS[10 + j]] = {"later_ms": lag * PERIOD_S * 1000, "friction_deg": float(FRICTION_DEG[b]), "rms_deg": math.degrees(float(rms[a]))}
    return out


def timing(rows):
    out = {}
    for key in ("bus_s", "cycle_s"):
        values = np.array([r[key] for r in rows if r.get(key) is not None], float) * 1000
        if len(values):
            out[key.replace("_s", "_ms")] = {"median": float(np.median(values)), "p99": float(np.percentile(values, 99)),
                                             "max": float(values.max()), "over_period": int((values > PERIOD_S * 1000).sum())}
    t = np.array([r["t"] for r in rows], float)
    if len(t) > 1:
        gaps = np.diff(t)[[not r.get("gap") for r in rows[1:]]] * 1000
        out["period_ms"] = {"median": float(np.median(gaps)), "p99": float(np.percentile(gaps, 99)), "max": float(gaps.max())}
    return out


def analyse(rows, max_lag_ms=300.0):
    t, goal, present = series(rows)
    step = float(np.median(np.diff(t))) if len(t) > 1 else PERIOD_S
    max_lag = max(1, min(int(round(max_lag_ms / 1000 / step)), len(rows) // 2))
    joints = {}
    for k, name in enumerate(JOINTS):
        g = goal[:, k]
        finite = g[np.isfinite(g)]
        if len(finite) == 0 or math.degrees(finite.max() - finite.min()) < MIN_RANGE_DEG:
            continue
        found = delay(g, present[:, k], max_lag)
        if found is None:
            continue
        lag, rms, samples = found
        joints[name] = {"delay_ms": lag * step * 1000, "delay_cycles": lag, "rms_deg": math.degrees(rms), "samples": samples,
                        "goal_range_deg": math.degrees(finite.max() - finite.min()),
                        "at_max_lag": bool(lag >= max_lag)}
    return {"cycles": len(rows), "cycle_s": step, "joints": joints, "timing": timing(rows),
            "policy_cycles": sum(1 for r in rows if r.get("policy"))}


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("recording")
    p.add_argument("--max-lag-ms", type=float, default=300.0)
    p.add_argument("--json")
    args = p.parse_args(argv)
    result = analyse(load(args.recording), args.max_lag_ms)
    print(f"{result['cycles']} cycles of {result['cycle_s'] * 1000:.1f} ms, {result['policy_cycles']} with the policy")
    for name, j in result["joints"].items():
        flag = "  (at the longest lag searched: look again)" if j["at_max_lag"] else ""
        print(f"  {name:16s} delay {j['delay_ms']:6.1f} ms ({j['delay_cycles']:.2f} cycles), rms {j['rms_deg']:5.2f} deg over {j['samples']} cycles, "
              f"goal moved {j['goal_range_deg']:.1f} deg{flag}")
    for key, v in result["timing"].items():
        extra = f", {v['over_period']} over 20 ms" if "over_period" in v else ""
        print(f"  {key}: median {v['median']:.2f}, 99th percentile {v['p99']:.2f}, largest {v['max']:.2f}{extra}")
    if args.json:
        Path(args.json).write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
