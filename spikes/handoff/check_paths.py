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
from soduck import config, feetech, library, support  # noqa: E402
from as_built import additions, support_models  # noqa: E402


class Replay(support.Support):
    def margins(self, pose, low, high=None):
        if not np.isfinite(pose).all() or not np.isfinite(low):
            raise ValueError("invalid posture or jaw")
        self.arm.set_stance(pose[:10])

        def distances(angle):
            return 1000 * self.distances(self.moment(pose[10:], angle))

        edges = distances(low)
        if high is not None and high != low:
            # Only the jaw rotates. Each edge distance is a + b cos(angle) + c sin(angle).
            # Include its stationary minimum if it lies in the permitted interval.
            if not 0 <= low < high <= 2 * np.pi:
                raise ValueError("invalid jaw interval")
            zero = distances(0.)
            a = (zero + distances(np.pi)) / 2
            b = zero - a
            c = distances(np.pi / 2) - a
            angle = np.arctan2(-c, -b) % (2 * np.pi)
            edges = np.minimum(edges, distances(high))
            edges = np.where((low <= angle) & (angle <= high), a - np.hypot(b, c), edges)
        if not np.isfinite(edges).all():
            raise ValueError("invalid support")
        return edges.min(axis=1)


def replay(sets, playback):
    check = Replay()
    if check.arm.margin_min != .005:
        raise ValueError("expected the 5 mm guard")
    rows = {name: [] for name in check.names}

    def record(stance, name, direction, values):
        for layout, margins in zip(check.names, np.asarray(values).T, strict=True):
            rows[layout].append((min(margins), stance, name, direction, int(np.argmin(margins)),
                                 len(margins), int(sum(margins < 5))))

    # A second pass follows the program clock and rounds to the servo grid.
    # This assumes zero offsets. Actual calibration and tracking errors are unknown.
    step = 2 * np.pi / feetech.STEPS_PER_TURN

    def grid(angle):
        return np.round(np.asarray(angle) / step) * step if playback else angle

    for stance in ("study", "walking"):
        group = sets[stance]
        if "hub_to_park" not in group.library:
            raise ValueError(f"missing paths for {stance}")
        record(stance, "hub", "jaw", [check.margins(grid(group.hub), *grid(group.hub_jaw))])
        for name, motion in group.library.items():
            directions = [("out", motion)]
            if motion.back_jaw is not None:
                directions.append(("return", motion.way_back()))
            for direction, path in directions:
                poses = grid(path.samples()) if playback else path.postures
                if path.jaw_path is not None:
                    jaws = path.jaw_path
                    if playback:
                        jaws = grid([path.jaw_at(i * config.LOOP_S) for i in range(len(poses))])
                    values = [check.margins(q, j) for q, j in zip(poses, jaws, strict=True)]
                else:
                    jaw = grid(path.jaw)
                    values = [check.margins(q, *jaw) for q in poses]
                    record(stance, name, "end jaw", [check.margins(poses[-1], *grid(path.end_jaw))])
                record(stance, name, direction, values)
    return rows


def main():
    assets = ROOT / "robot/soduck/data"
    record = json.loads(Path(__file__).with_name("handoff.json").read_text())
    for path, key in [(ROOT / "hollow/robot.xml", "model_sha256"),
                      (assets / "guard_data.json", "guard_sha256"), (library.MOTIONS, "motions_sha256")]:
        if hashlib.sha256(path.read_bytes()).hexdigest() != record.get(key):
            raise SystemExit(f"stale handoff for {path.name}")
    if record["additions"] != additions():
        raise SystemExit("stale equipment list")
    sets, _, _ = library.load()
    guard = json.loads((assets / "guard_data.json").read_text())
    if json.loads(support.MODELS.read_text()) != support_models(guard, record["additions"]):
        raise SystemExit("stale park masses")
    report_both(sets)


def report_both(sets):
    failed = False
    for playback in (False, True):
        print("Playback on the servo grid" if playback else "Stored rows")
        failed |= report(replay(sets, playback))
    if failed:
        raise SystemExit("static support below 5 mm")


def report(rows):
    samples = next(iter(rows.values()))
    print(sum(r[5] for r in samples if r[3] in ("out", "return")), "path samples plus hub and end jaw ranges")
    failed = False
    for layout, results in rows.items():
        for i, (margin, stance, name, direction, index, count, below) in enumerate(sorted(results)):
            if i == 0 or below:
                print(f"{layout} {stance} {name} {direction} minimum {margin:.6f} mm at {index}, "
                      f"{below}/{count} below 5 mm")
            failed |= bool(below)
    return failed


if __name__ == "__main__":
    main()
