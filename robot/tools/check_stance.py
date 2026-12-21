"""Compare a simulated stop with the shipped walking hub. Never opens a device."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from soduck import arm, config, feetech, library  # noqa: E402
from soduck.bus import Bus  # noqa: E402
from soduck.hwi import HWI  # noqa: E402
from soduck.simbus import duck  # noqa: E402


def compare(positions, sets, data):
    """Use joint names, independent of JSON key order. Check before and after rounding."""
    if not isinstance(positions, dict) or set(positions) != set(config.STUDY_LEGS):
        raise ValueError("expected exactly the ten named leg angles in radians")
    values = [positions[name] for name in config.STUDY_LEGS]
    if not all(type(x) in (int, float) and -np.pi <= x <= np.pi for x in values):
        raise ValueError("angles must be finite numbers within one turn")
    steps = [feetech.rad_to_steps(x) for x in values]
    if not all(0 <= x < feetech.STEPS_PER_TURN for x in steps):
        raise ValueError("angle outside the zero-offset servo range")
    model = arm.load_arm()
    hubs = {name: group.hub[:10] for name, group in sets.items()}
    tolerance = library.feet_tolerance(data)
    if any(tolerance.get(name) is None for name in hubs):
        raise ValueError("missing feet tolerance")
    result = {}
    for key, legs in (("nominal", values), ("zero_offset_grid", [feetech.steps_to_rad(x) for x in steps])):
        mm, deg = arm.feet_offset(model, legs, hubs["walking"])
        stance = arm.stance_of(model, legs, hubs, tolerance)
        result[key] = dict(mm=mm, deg=deg, stance=stance)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pose", type=Path, nargs="?", help="JSON object with ten leg angles in radians (default HWI init_pos)")
    args = parser.parse_args()
    sets, _, data = library.load()
    if args.pose:
        positions = json.loads(args.pose.read_text(encoding="utf-8"))
    else:
        initial = HWI(bus=Bus(duck(config.ALL_IDS.values()))).init_pos
        positions = {name: initial[name] for name in config.STUDY_LEGS}
    try:
        results = compare(positions, sets, data)
    except ValueError as exc:
        parser.error(str(exc))
    print("Walking tolerance (mm, deg)", library.feet_tolerance(data)["walking"])
    print(json.dumps(results, indent=2))
    if any(row["stance"] != "walking" for row in results.values()):
        raise SystemExit("Not a walking stance on both checks")


if __name__ == "__main__":
    main()
