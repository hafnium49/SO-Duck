"""Estimate installed support from temporary slicer paths. No printer connection."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

import mount_profiles as profiles
import seat_slices
import strength

sys.path.insert(0, str(profiles.ROOT / "spikes/handoff"))
import as_built  # noqa: E402

PARTS = ("neck_socket_mount", "elbow_to_forearm_roll", "forearm_roll_to_wrist")
BODIES = ("upper_mount", "forearm_pitch_linkage", "forearm_roll_linkage")
SETTINGS = {"light": (3, .42), "standard": (4, .45)}


def modifiers(mount, zone):
    """Use the trunk frame before transforming the entire assembly to +y up."""
    low, high = mount.bounds[:, 1]
    return [trimesh.creation.box(bounds=[[x0, low, z0], [x1, high, z1]])
            for x0, x1, z0, z1 in strength.MODIFIERS[zone]] if zone else []


def estimates(slicer, settings, fill, zone):
    prints = {}
    for name in PARTS:
        mesh = trimesh.load(profiles.ROOT / "hollow/parts" / (name + ".stl"))
        mount = name == PARTS[0]
        profile = ("standard" if mount else "light") if settings == "mixed" else settings
        caps, width = SETTINGS[profile]
        boxes = modifiers(mesh, zone) if mount else []
        grams, centre = seat_slices.slice_part(slicer, mesh, name != PARTS[2], 3 if mount else 2,
                                               fill if mount else 15, caps, width, boxes)
        if boxes:
            plain, _ = seat_slices.slice_part(slicer, mesh, True, 3, fill, caps, width)
            if sum(grams[:3]) <= sum(plain[:3]) + .1:
                raise ValueError("no material gain from the modifier")
        prints[name] = (sum(grams[:3]), centre.tolist())
        print(f"{name} {sum(grams[:3]):.4f} g at {centre.round(4)} mm, support discarded {grams[3]:.3f} g")
    return prints


def replace_plastic(node, old_centre_mm, grams, centre_mm):
    """The case stays in place. Replace the plastic mass and first moment independently."""
    old = float(node.get("mass"))
    old_x = np.fromstring(node.get("pos"), sep=" ")
    centre = np.asarray(centre_mm, float)
    if not (np.isfinite(grams) and grams > 0 and centre.shape == (3,) and np.isfinite(centre).all()):
        raise ValueError("invalid sliced mass or centre")
    before = old - profiles.params.SERVO_KG
    delta = grams / 1000 - before
    moment = (grams / 1000 * centre - before * np.asarray(old_centre_mm)) / 1000
    at = (old * old_x + moment) / (old + delta)
    node.set("mass", f"{old + delta:.12g}")
    node.set("pos", " ".join(f"{x:.12g}" for x in at))
    return delta, moment


def prepare(work, prints):
    import cadquery as cq

    xml, guard = profiles.copy_inputs(work)
    tree = ET.parse(xml)
    data = json.loads(guard.read_text())
    mass = data["mass"]
    for name, body, index in zip(PARTS, BODIES, (None, 2, 3), strict=True):
        node = tree.find(f".//body[@name='{body}']/inertial")
        step = cq.importers.importStep(str(work / "hollow/parts" / (name + ".step"))).val()
        before = cq.Shape.centerOfMass(step).toTuple()
        if index is not None:
            if not np.allclose(mass["arm_c"][index], np.fromstring(node.get("pos"), sep=" "), atol=1e-9, rtol=0) \
                    or abs(mass["arm_m"][index] - float(node.get("mass"))) > 1e-9:
                raise ValueError("guard and link disagree")
        delta, moment = replace_plastic(node, before, *prints[name])
        if index is None:
            fixed = mass["fixed_m"]
            mass["fixed_m"] += delta
            mass["fixed_c"] = ((fixed * np.array(mass["fixed_c"]) + moment) / mass["fixed_m"]).tolist()
        else:
            mass["arm_m"][index] = float(node.get("mass"))
            mass["arm_c"][index] = np.fromstring(node.get("pos"), sep=" ").tolist()
    tree.write(xml)
    profiles.check_fixed(xml, mass)
    for path in (guard, work / "spikes/ik_guard/guard_data.json"):
        path.write_text(json.dumps(data))
    return data


def installed_targets(data):
    """Test the absolute shoulder limits, even when the bare slice already fails."""
    import postures

    targets = [(i, row) for i, row in enumerate(postures.read_targets()[0])
               if i not in postures.UNREACHED + postures.OVER_LIMIT]
    if len(targets) != 85:
        raise ValueError("review the target set")
    passed = True
    for name, additions in as_built.layouts(as_built.additions()):
        heavy = as_built.armguard.Arm(as_built.with_masses(data, additions))
        lost = []
        for i, row in targets:
            heavy.set_stance(row[:10])
            margin, empty, loaded = heavy.balance(*heavy.fk(row[10:]))
            if not (margin >= heavy.margin_min and empty <= heavy.limit_empty and loaded <= heavy.limit_loaded):
                lost.append(i)
                print(f"Target {i} margin {1000*margin:.4f} mm, shoulder {empty:.5f} / {loaded:.5f} N m")
        print(f"{name} retained {len(targets) - len(lost)}/{len(targets)}", flush=True)
        passed &= not lost
    return passed


def replay(prints):
    with tempfile.TemporaryDirectory() as directory:
        work = Path(directory)
        data = prepare(work, prints)
        passed = installed_targets(data)
        subprocess.run([sys.executable, "spikes/handoff/as_built.py"], cwd=work, check=True)
        result = subprocess.run([sys.executable, "spikes/handoff/check_paths.py"], cwd=work)
        if result.returncode or not passed:
            raise SystemExit("print profile failed the target or support check")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--slicer", default="prusa-slicer")
    parser.add_argument("--settings", choices=[*SETTINGS, "mixed"], required=True)
    parser.add_argument("--fill", type=int, choices=range(1, 100), metavar="PERCENT", default=19)
    parser.add_argument("--modifier", choices=strength.MODIFIERS)
    args = parser.parse_args()
    replay(estimates(args.slicer, args.settings, args.fill, args.modifier))
