"""The summary of a trials file, and the clearance the robot program wants. Simulation only.

    python spikes/walking/report.py <trials.json> [...]                  the tables of REPORT.md
    python spikes/walking/report.py <trials.json> [...] --write          and results.json beside this file
    python spikes/walking/report.py <trials.json> --clear FILE.json      a clearance (robot/soduck/policy.py)

A policy is cleared for the commands its trials used when it did not fall once in
- standing, walking and stopping with the arm at the carry posture, on every floor (score, carry, stop);
- every direction at full stick, both gaits, on the fourteen robots (command);
- every pause, the way the program does it now (pause, react).
The faster gait is cleared on its own trials. What the other families show is reported, not required.
The file goes beside the policy as <policy>.cleared.json, or into robot/soduck/data/cleared as <SHA-256>.json.
"""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / "robot")]
import trials  # noqa: E402
from soduck import arm as armlib  # noqa: E402
from soduck.controller import SILENT_S  # noqa: E402
from soduck.modes import soles_level  # noqa: E402

FAST = "gait 1.3"
REQUIRED = ("score", "carry", "stop", "command", "pause", "react")
ALONG = 0.8         # the full stick ahead and back, of what the trials walked: at all of it 5 of 256 walks back of the worst robots fell, and 20 in 480 where the servos rub hardest; at 0.8 none, and 2 (REPORT.md)
NOT_COVERED = "an IMU or a servo that dies while walking, a push, ankles set 3 deg off or more, a loaded gripper: REPORT.md"


def wanted(family, name):
    """Whether a clearance needs this trial to stay up."""
    if family == "score":
        return name.startswith("fold_waypoint")
    if family == "carry":
        return not name.startswith("move ")          # no arm move while walking is offered (decision 3)
    if family == "pause":
        return name.startswith("stop;")
    if family == "react":
        return name.startswith("pause;")
    return family in ("stop", "command")


def grouped(family, name):
    """The row of the table a trial belongs to."""
    if family == "score":
        return name.split(",")[0] + ", " + name.split(", ")[2].split(" ")[0]
    if family == "carry":
        return "arm moves" if name.startswith("move ") else "standing, walking, stopping on fourteen robots"
    if family == "command":
        return "all faults together" if "all together" in name else "slightly different robots"
    if family == "sensor":
        return name.split(", floor")[0].rsplit(", ", 1)[0] if ", floor" not in name else name.split(", floor")[0]
    if family == "body":
        return " ".join(name.split(" ")[:3]) + " " + name.split(", ")[-1] if name.startswith("push") else \
            "arm parked" if name.startswith("arm parked") else name.rsplit(", ", 1)[0]
    if family == "arm_off":
        return "one arm joint 5 deg off"
    if family == "load":
        return name.split(",")[0]
    if family in ("servo", "servo_end"):                            # "left_knee, stop; nominal, forward, 4.045 s": the reaction, and one robot or the worst
        what, on = name.split("; ")
        return what.split(", ")[1] + (", nominal" if on.startswith("nominal") else ", all faults together")
    if family in ("imu", "pause", "react", "zeros"):
        return name.split(";")[0]
    return "stops"


def stand(data):
    """Where the policy stops: the mean of the ten leg angles after every stop, and how far any stop's feet read from it."""
    legs = np.array([v["legs"] for v in data["stop"].values() if not v["fell"]])
    if not len(legs):
        return None
    arm, mean = armlib.load_arm(), legs.mean(axis=0)
    off = np.array([armlib.feet_offset(arm, row, mean) for row in legs])
    worst = []                                       # as those robots read themselves, their zeros being off
    for name, v in data.get("carry", {}).items():
        robot, _, what = name.partition(", ")
        if robot in trials.WORST and what.startswith("stop") and not v["fell"]:
            zeros = dict(trials.WORST[robot].leg_offset_deg)
            read = np.array(v["legs"]) - np.radians([zeros.get(trials.sim.JOINTS[k], 0.0) for k in trials.sim.LEG])
            worst.append(armlib.feet_offset(arm, read, mean))
    worst = np.array(worst or [(math.nan, math.nan)]).max(axis=0)
    return dict(legs=[round(float(v), 5) for v in mean], spread_deg=round(math.degrees(np.abs(legs - mean).max()), 2),
                feet_mm=round(float(off[:, 0].max()), 1), feet_deg=round(float(off[:, 1].max()), 1),
                worst_robots_feet_mm=round(float(worst[0]), 1), worst_robots_feet_deg=round(float(worst[1]), 1),
                lean_deg=round(float(np.mean([v["end_tilt_deg"] for v in data["stop"].values() if not v["fell"]])), 1))


def summary(data):
    out = {k: data[k] for k in ("policy_sha256", "contract_sha256", "model_sha256", "additions_sha256", "mass_kg", "posture", "limits")} | {"gait": data.get("gait", 1.0)}
    out["falls"] = {}
    for family in REQUIRED[:4] + ("sensor", "body", "arm_off", "load", "imu", "pause", "react", "servo", "servo_end", "zeros"):
        rows = {}
        for name, v in data.get(family, {}).items():
            row = rows.setdefault(grouped(family, name), [0, 0])
            row[0] += v["fell"]
            row[1] += 1
        if rows:
            out["falls"][family] = rows
    if "score" in data:
        out["20 s forward, floor 0.6"] = {name.split(",")[0]: "fell" if v["fell"] else {"moved_m": v["moved_m"], "turned_deg": v["turned_deg"]}
                                          for name, v in data["score"].items() if name.endswith("floor 0.6, walk 20 s")}
    if "zeros" in data:                              # the same trials by what the program would have done: it walks on soles that read level
        rows = {"walks": [0, 0], "refuses": [0, 0], "of those, fell before the first step": 0}
        for v in data["zeros"].values():
            row = rows["walks" if soles_level(v.get("soles_deg")) else "refuses"]
            row[0] += v["fell"]
            row[1] += 1
            rows["of those, fell before the first step"] += "soles_deg" not in v
        out["falls on wrong ankles, by what the program does"] = rows
    if "servo" in data:
        out["falls within 3 s of a silent leg servo"] = {
            row: sum(v["fell"] and v["t_s"] <= trials.STAND_S + float(name.split(", ")[-1].split()[0]) + SILENT_S + 3.0
                     for name, v in data["servo"].items() if grouped("servo", name) == row)
            for row in sorted({grouped("servo", name) for name in data["servo"]})}
    held = [v["held_after_s"] for f in ("pause", "react") for n, v in data.get(f, {}).items() if wanted(f, n) and v.get("held_after_s") is not None]
    if held:
        out["legs held after a pause, s"] = [min(held), max(held)]
    if "command" in data:
        out["per command, nominal robot"] = {
            name.rsplit(", ", 1)[0]: "fell" if v["fell"] else {"moved_m": v["moved_m"], "turned_deg": v["turned_deg"]}
            for name, v in data["command"].items() if name.endswith(", nominal")}
    if "carry" in data:
        moves = {}
        for name, v in data["carry"].items():
            if name.startswith("move "):
                key = name.split(", floor")[0]
                row = moves.setdefault(key, dict(falls=0, move_s=0.0, at_limit_s=0.0, arm_error_deg=0.0))
                row["falls"] += v["fell"]
                for k in ("move_s", "at_limit_s", "arm_error_deg"):
                    row[k] = max(row[k], v.get(k, 0.0))
        out["arm moves"] = moves
        out["least clearance of the arm at the carry posture, mm"] = min(
            (v["clearance_mm"] for v in data["carry"].values() if "clearance_mm" in v), default=None)
    if "stop" in data:
        out["stand"] = stand(data)
    return out


def clearance(data, source, offer_fast=True):
    """(the clearance or None, what stands against it). offer_fast=False leaves the faster gait out whatever its trials say."""
    against = []
    trials.set_gait(data["gait"])
    for f in REQUIRED:                               # every trial of the family, not some
        missing = {name for name, _ in trials.FAMILIES[f]()} - set(data.get(f, {}))
        if missing:
            against.append(f"{len(missing)} {f} trials missing, {min(missing)} for one")
    fast = offer_fast
    for family in REQUIRED:
        for name, v in data.get(family, {}).items():
            if v["fell"] and wanted(family, name):
                if FAST in name:
                    fast = False
                else:
                    against.append(f"fell in {family}: {name}")
    if against:
        return None, against
    x, y, yaw = data["limits"]
    count = sum(wanted(f, n) and (fast or FAST not in n) for f in REQUIRED for n in data[f])
    return {"policy_sha256": data["policy_sha256"], "contract_sha256": data["contract_sha256"], "source": source, "simulation_only": True,
            "x": [-round(ALONG * x, 3), round(ALONG * x, 3)], "y": [-y, y], "yaw": [-yaw, yaw], "fast_gait": fast, "gait": data["gait"], "carry": data["posture"],
            "trials": count, "falls": 0, "not_covered": NOT_COVERED, "mass_kg": data["mass_kg"], "model_sha256": data["model_sha256"],
            "additions_sha256": data["additions_sha256"], "stand": stand(data)}, []


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("trials", type=Path, nargs="+")
    p.add_argument("--write", action="store_true")
    p.add_argument("--clear", type=Path)
    p.add_argument("--normal-gait", action="store_true", help="clear the normal gait alone, though no trial of the faster one fell")
    args = p.parse_args()
    files = [json.loads(path.read_text(encoding="utf-8")) for path in args.trials]
    results = [summary(d) for d in files]
    for r in results:
        print(f"policy {r['policy_sha256'][:8]}, {r['mass_kg']} kg")
        for family, rows in r["falls"].items():
            for name, (falls, trials) in rows.items():
                print(f"  {family:8} {name:60} {falls:4} falls in {trials}")
        print("  stand", r.get("stand"))
    if args.write:
        (HERE / "results.json").write_text(json.dumps(results, indent=1) + "\n", encoding="utf-8")
    if args.clear:
        if len(files) != 1:
            p.error("--clear takes one trials file")
        found, against = clearance(files[0], "spikes/walking", offer_fast=not args.normal_gait)
        if found is None:
            print("not cleared:", *against, sep="\n  ")
            return 1
        args.clear.write_text(json.dumps(found, indent=1) + "\n", encoding="utf-8")
        print(f"cleared in {found['trials']} trials: {args.clear}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
