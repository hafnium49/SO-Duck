"""Compare a neck mount print profile with the current design in a scratch copy.

From the repository root after restore_assets.py, collision/build_bvh.py and
hollow/cad/build_parts.py --stock, e.g. python hollow/mount_profiles.py 4 15 --strength.
The arguments are the number of 0.45 mm walls and the infill percentage.
The optional 0.75 mm strength run includes a new set of falls. No production assets change.
"""
import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "hollow/cad"))

import params  # noqa: E402


def reweight(node, mass, baseline_kg, delta_kg, centre_m):
    """Change only plastic. The yaw servo stays in upper_mount, fixed in the trunk frame."""
    kg = float(node.get("mass"))
    if not np.isclose(kg - params.SERVO_KG, baseline_kg, rtol=0, atol=1e-6):
        raise ValueError("baseline mount mass differs from CAD")
    moment = delta_kg * centre_m
    at = (kg * np.fromstring(node.get("pos"), sep=" ") + moment) / (kg + delta_kg)
    node.set("mass", f"{kg + delta_kg:.9g}")
    node.set("pos", " ".join(f"{x:.10g}" for x in at))
    fixed = mass["fixed_m"]
    mass["fixed_m"] = fixed + delta_kg
    mass["fixed_c"] = ((fixed * np.array(mass["fixed_c"]) + moment) / mass["fixed_m"]).tolist()


def check_fixed(xml, mass):
    """Reconstruct the fixed mass and centre from the loaded MuJoCo model, as in fit_guard."""
    import mujoco

    m = mujoco.MjModel.from_xml_path(str(xml))
    d = mujoco.MjData(m)
    mujoco.mj_kinematics(m, d)
    trunk = m.body("trunk_assembly").id
    fixed = [b for b in range(m.nbody) if m.body(b).name in ("trunk_assembly", "upper_mount", "park_pad", "trunk")
             and m.body_mass[b] > 1e-6]
    centres = (d.xipos[fixed] - d.xpos[trunk]) @ d.xmat[trunk].reshape(3, 3)
    kg = m.body_mass[fixed]
    actual = np.r_[kg.sum(), np.average(centres, axis=0, weights=kg)]
    expected = np.r_[mass["fixed_m"], mass["fixed_c"]]
    if not np.allclose(actual, expected, rtol=0, atol=1e-8):
        raise ValueError("fixed mass or centre differs between simulation and support replay")


def copy_inputs(work):
    """Create a scratch study and reject stale exports before changing any mass."""
    # Preserve the existing paths used by MuJoCo, the posture checks and the robot program.
    for folder in ("hollow", "collision", "crosswise", "coverage", "legs", "study", "search",
                   "cad", "stock", "spikes", "robot"):
        shutil.copytree(ROOT / folder, work / folder,
                        ignore=shutil.ignore_patterns("__pycache__", ".pytest_cache", ".venv"))

    xml = work / "hollow/robot.xml"
    data = work / "robot/soduck/data"
    guard = data / "guard_data.json"
    record = json.loads((work / "spikes/handoff/handoff.json").read_text())
    for path, key in [(xml, "model_sha256"), (guard, "guard_sha256"), (data / "motions.json", "motions_sha256")]:
        if hashlib.sha256(path.read_bytes()).hexdigest() != record[key]:
            raise ValueError(f"stale baseline for {path.name}")

    return xml, guard


def prepare(work, wall, infill, modifier=None):
    import parts

    xml, guard = copy_inputs(work)
    solid = parts.neck_mount()
    centre = params.part_centre_mm("neck_socket_mount", solid) / 1000
    baseline = params.part_grams("neck_socket_mount", solid)
    grams = params.printed_grams(solid.Volume(), solid.Area(), wall, infill)
    print(f"Mount {grams:.6f} g, centre in trunk mm {centre * 1000}, "
          f"wall {wall:g} mm, infill {100 * infill:g}%", flush=True)
    tree = ET.parse(xml)
    node = tree.find(".//body[@name='upper_mount']/inertial")
    model = json.loads(guard.read_text())
    reweight(node, model["mass"], baseline / 1000, (grams - baseline) / 1000, centre)
    if modifier:
        import strength

        extra, at = strength.added_mass(solid, .75, wall, infill, modifier)
        reweight(node, model["mass"], grams / 1000, extra / 1000, at / 1000)
        print(f"Solid {modifier}, added {extra:.6f} g at {at} mm, total {grams + extra:.6f} g, "
              f"centre {(grams * 1000 * centre + extra * at) / (grams + extra)} mm", flush=True)
    tree.write(xml)
    check_fixed(xml, model["mass"])
    guard.write_text(json.dumps(model))
    shutil.copyfile(guard, work / "spikes/ik_guard/guard_data.json")


def main():
    import strength

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("walls", type=int)
    parser.add_argument("infill_percent", type=float)
    parser.add_argument("--modifier", choices=strength.MODIFIERS)
    parser.add_argument("--strength", action="store_true")
    args = parser.parse_args()
    if args.walls < 1 or not 0 < args.infill_percent <= 100:
        parser.error("expected positive wall count and infill in (0, 100]")
    if args.modifier == "print":
        parser.error("the printed mount's mass is the slicer's: use print_replay.py --settings print")
    wall, infill = .45 * args.walls, args.infill_percent / 100
    if not __debug__:
        parser.error("posture checks require Python assertions")
    with tempfile.TemporaryDirectory() as directory:
        work = Path(directory)
        prepare(work, wall, infill, args.modifier)

        failures = []

        def run(*command, diagnostic=False):
            try:
                subprocess.run([sys.executable, *command], cwd=work, check=True)
            except subprocess.CalledProcessError as exc:
                if not diagnostic:
                    raise
                failures.append(f"{command[0]} failed with exit code {exc.returncode}")

        run("hollow/postures.py", diagnostic=True)
        run("spikes/handoff/as_built.py")
        run("spikes/handoff/check_paths.py", diagnostic=True)
        if args.strength:
            options = ["--modifier", args.modifier] if args.modifier else []
            run("hollow/strength.py", "--element", "0.75", "--wall", str(wall),
                "--infill", str(infill), "--out", "strength.txt", *options)
        if failures:
            raise SystemExit("\n".join(failures))


if __name__ == "__main__":
    main()
