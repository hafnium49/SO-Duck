"""Replay unloaded static support from the actual program export, with installed point masses.

From the repository root run python spikes/handoff/check_paths.py. Lifted transfers have no
ground support polygon. The pickup has a separately specified jaw on its return.
"""
from pathlib import Path
import hashlib
import json
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "robot"))
from soduck import config, guard, library  # noqa: E402
from as_built import additions, with_masses  # noqa: E402


def replay(data, moves, masses):
    arm = guard.Arm(with_masses(data, masses))
    if arm.margin_min != .005 or tuple(moves["joints"]) != config.JOINTS_16:
        raise ValueError("expected the 5 mm guard and the program's joint order")
    rows = []
    for stance in ("study", "walking"):
        paths = moves["sets"][stance]["motions"]
        if not paths or "hub_to_park" not in paths:
            raise ValueError(f"missing paths for {stance}")
        for name, entry in paths.items():
            poses = np.asarray(entry["postures"], float)
            if "jaw_path" in entry:
                jaws = {"out": entry["jaw_path"]}
            else:
                low, high = entry["jaw"]
                if low != high:
                    raise ValueError(f"{name} needs a jaw sweep")
                jaws = {"out": [low] * len(poses)}
            if entry.get("back_jaw") is not None:
                jaws["return"] = [entry["back_jaw"]] * len(poses)
            for direction, jaw in jaws.items():
                margins = []
                for pose, angle in zip(poses, jaw, strict=True):
                    arm.set_stance(pose[:10])
                    m, _, _ = arm.balance(*arm.fk(pose[10:], angle))
                    if not np.isfinite(m):
                        raise ValueError(f"invalid support for {name}")
                    margins.append(m * 1000)
                rows.append((min(margins), stance, name, direction, int(np.argmin(margins)),
                             len(margins), sum(m < 5 for m in margins)))
    return sorted(rows)


def main():
    assets = ROOT / "robot/soduck/data"
    record = json.loads(Path(__file__).with_name("handoff.json").read_text())
    for path, key in [(ROOT / "hollow/robot.xml", "model_sha256"),
                      (assets / "guard_data.json", "guard_sha256"), (library.MOTIONS, "motions_sha256")]:
        if hashlib.sha256(path.read_bytes()).hexdigest() != record.get(key):
            raise SystemExit(f"stale handoff for {path.name}")
    if record["additions"] != additions():
        raise SystemExit("stale equipment list")
    rows = replay(json.loads((assets / "guard_data.json").read_text()),
                  json.loads(library.MOTIONS.read_text()), record["additions"])
    print(f"{len(rows)} paths including pickup return, {sum(r[5] for r in rows)} samples")
    for i, (margin, stance, name, direction, index, count, below) in enumerate(rows):
        if i < 5 or below:
            print(f"{stance} {name} {direction} minimum {margin:.6f} mm at {index}, {below}/{count} below 5 mm")
    if rows[0][0] < 5:
        raise SystemExit("installed equipment fails static support")


if __name__ == "__main__":
    main()
