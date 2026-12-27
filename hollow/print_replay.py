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


# Each mixed setting keeps a three-wall mount and two walls per link.
# Forearm then wrist, as (solid layers per face, extrusion width in mm, gyroid percent).
LINKS = {
    "mixed": ((3, .42, 15), (3, .42, 15)),
    "links41": ((3, .41, 15), (3, .41, 15)),
    "wrist12": ((3, .45, 12), (3, .40, 12)),
    "wrist15": ((3, .45, 12), (3, .40, 15)),
    "caps2": ((2, .45, 15), (3, .40, 15)),
    # What the print project holds (params.PRINT_PROFILE). The mount's infill and solid zones come with it.
    "print": tuple((p["caps"], profiles.params.LINE_MM, round(100 * p["infill"], 1)) for p in (profiles.params.PRINT_PROFILE[name] for name in PARTS[1:])),
}


def slice_settings(settings, name, fill):
    if settings in LINKS:
        if name != PARTS[0]:
            return LINKS[settings][PARTS[1:].index(name)]
        settings = "standard"
    return (*SETTINGS[settings], fill if name == PARTS[0] else 15)


def modifiers(mount, zone):
    """Use the trunk frame before transforming the entire assembly to +y up."""
    low, high = mount.bounds[:, 1]
    return [trimesh.creation.box(bounds=[[x0, y0, z0], [x1, y1, z1]])
            for x0, x1, y0, y1, z0, z1 in strength.modifier_boxes(zone, low, high)] if zone else []


def link_modifiers(name, settings):
    """The solid zones that the print project gives a link; the studies' settings have none."""
    if settings != "print":
        return []
    return [trimesh.creation.box(bounds=[[x0, y0, z0], [x1, y1, z1]]) for x0, x1, y0, y1, z0, z1 in profiles.params.link_zones(name)]


def estimates(slicer, settings, fill, zone):
    prints = {}
    for name in PARTS:
        mesh = trimesh.load(profiles.ROOT / "hollow/parts" / (name + ".stl"))
        mount = name == PARTS[0]
        caps, width, density = slice_settings(settings, name, fill)
        boxes = modifiers(mesh, zone) if mount else link_modifiers(name, settings)
        setting = slicer, mesh, name != PARTS[2], 3 if mount else 2, density, caps, width
        grams, centre = seat_slices.slice_part(*setting, [trimesh.util.concatenate(boxes)] if len(boxes) > 30 else boxes)
        if boxes:
            plain, _ = seat_slices.slice_part(*setting)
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
        before = profiles.params.part_centre_mm(name, step)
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


def installed_targets(data, over=()):
    """Test the absolute shoulder limits, even when the bare slice already fails.
    over: targets that may load the shoulder beyond them; they have to keep their support."""
    import postures

    targets = [(i, row) for i, row in enumerate(postures.read_targets()[0])
               if i not in postures.UNREACHED + postures.OVER_LIMIT]
    if len(targets) != 85:
        raise ValueError("review the target set")
    passed = True
    for name, additions in as_built.layouts(as_built.additions()):
        heavy = as_built.armguard.Arm(as_built.with_masses(data, additions))
        lost, margins = [], []
        for i, row in targets:
            heavy.set_stance(row[:10])
            margin, empty, loaded = heavy.balance(*heavy.fk(row[10:]))
            margins.append((1000 * margin, i))
            if not (margin >= heavy.margin_min and empty <= heavy.limit_empty and loaded <= heavy.limit_loaded):
                lost.append(i)
                passed &= i in over and margin >= heavy.margin_min
                print(f"Target {i} margin {1000*margin:.4f} mm, shoulder {empty:.5f} / {loaded:.5f} N m")
        minimum, target = min(margins)
        print(f"{name} retained {len(targets) - len(lost)}/{len(targets)}, "
              f"least target margin {minimum:.5f} mm at {target}", flush=True)
    return passed


def run_strength(work, prints, settings, fill, zone):
    _, width, _ = slice_settings(settings, PARTS[0], fill)
    (work / "sliced.json").write_text(json.dumps(prints))
    command = [sys.executable, "hollow/strength.py", "--element", "0.75", "--sliced", "sliced.json",
               "--wall", str(width * 3), "--infill", str(fill / 100), "--carry", "--out", "fe.txt"]
    if zone:
        command.extend(["--modifier", zone])
    subprocess.run(command, cwd=work, check=True)


def mount_sensitivity(data, centre_mm):
    """Repeat the target check alone at fixed centroid. These trials do not change the nominal verdict."""
    for grams in (-1, 1):
        print(f"Target sensitivity, mount {grams:+} g, unchanged centroid", flush=True)
        trial = {"body": "upper_mount", "grams": grams, "pos_mm": centre_mm}
        installed_targets(as_built.with_masses(data, [trial]))


def link_passes(name, grams, worst, tool, stock_worst):
    """Use the same comparison limits as test_stiffness on unrounded results."""
    if not all(np.isfinite(x) and x > 0 for x in (grams, worst, tool, stock_worst)):
        return False
    if worst >= 2 * stock_worst:
        return False
    if name == PARTS[1]:
        return grams <= 57. and tool <= .71 and (.451 * 48) / (worst * grams) >= 1.08
    return name == PARTS[2]


def layer_skin(inside, pitch, wall, axis, caps):
    """Solid side perimeters in each print plane plus 0.2 mm layers at both ends."""
    from scipy.ndimage import minimum_filter1d
    from stiffness import Voxels

    radius = int(caps * .2 / pitch + .5)
    skin = inside & ~minimum_filter1d(inside, 2 * radius + 1, axis=axis, mode="constant")
    for plane, out in zip(np.moveaxis(inside, axis, 0), np.moveaxis(skin, axis, 0), strict=True):
        if plane.any():
            out |= Voxels.wall_cells(plane, pitch, wall)
    return skin


def layer_grid(axis, caps):
    from stiffness import Voxels

    class LayerGrid(Voxels):
        def wall_cells(self, inside, pitch, wall):
            return layer_skin(inside, pitch, wall, axis, caps)

    return LayerGrid


def check_links(work, prints, settings, *, layered=False):
    """Screen the link seats using the reweighted model's zero-pose carried loads."""
    from types import SimpleNamespace
    import mujoco
    import stiffness

    model = mujoco.MjModel.from_xml_path(str(work / "hollow/robot.xml"))
    robot = SimpleNamespace(model=model, data=mujoco.MjData(model))
    stock = [float(row["deg_per_Nm_worst"]) for row in stiffness.read() if row["kind"] == "stock"]
    if len(stock) != 3:
        raise ValueError("review the stock comparison")
    passed = []
    for name, _, solid, clamp, seat, load in stiffness.cases(robot):
        if name not in PARTS[1:]:
            continue
        grams = prints[name][0]
        caps, width, fill = slice_settings(settings, name, None)
        axis = 1 if name == PARTS[1] else 0
        # The studies round the end layers to the grid (layer_grid); the kept profile is judged as stiffness.py judges it.
        how = {"layers": (axis, caps * 0.2)} if settings == "print" else {"grid": layer_grid(axis, caps)}
        _, worst, tool = stiffness.measure(solid, clamp, seat, load, 2 * width, fill / 100, **(how if layered else {}))
        ok = link_passes(name, grams, worst, tool, max(stock))
        print(f"{name}: {grams:.6f} g, worst {worst:.7f} deg/Nm, tool {tool:.7f} mm, "
              f"{'PASS' if ok else 'FAIL'}", flush=True)
        passed.append(ok)
    if len(passed) != 2:
        raise ValueError("review the link cases")
    return all(passed)


def verify_motion(work):
    """Rebuild collision assets from the modified model before checking the guard."""
    if not __debug__:
        raise RuntimeError("posture verification requires Python assertions")
    for command in (["hollow/postures.py"], ["spikes/ik_guard/make_assets.py"],
                    ["spikes/ik_guard/check_guard.py", "--check"]):
        subprocess.run([sys.executable, *command], cwd=work, check=True)


def replay(prints, strength_settings=None, *, socket=False, verify=False, link_settings=None, layered=False, over=()):
    with tempfile.TemporaryDirectory() as directory:
        work = Path(directory)
        data = prepare(work, prints)
        passed = installed_targets(data, over)
        subprocess.run([sys.executable, "spikes/handoff/as_built.py"], cwd=work, check=True)
        result = subprocess.run([sys.executable, "spikes/handoff/check_paths.py"], cwd=work,
                                stderr=subprocess.PIPE, text=True)
        if result.stderr:
            print(result.stderr, end="", file=sys.stderr)
        if result.returncode and not result.stderr.rstrip().endswith("static support below 5 mm"):
            result.check_returncode()
        if verify:
            verify_motion(work)
            mount_sensitivity(data, prints[PARTS[0]][1])
        links_ok = link_settings is None or check_links(work, prints, link_settings, layered=layered)
        if socket:
            subprocess.run([sys.executable, "hollow/socket_loads.py"], cwd=work, check=True)
        if strength_settings is not None:
            run_strength(work, prints, *strength_settings)
        if not links_ok:
            raise SystemExit("link stiffness screen failed")
        if result.returncode or not passed:
            raise SystemExit("print profile failed the target or support check")


if __name__ == "__main__":
    import postures

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--slicer", default="prusa-slicer")
    parser.add_argument("--settings", choices=[*SETTINGS, *LINKS], required=True)
    parser.add_argument("--fill", type=int, choices=range(1, 100), metavar="PERCENT", help="infill of the mount (default 19)")
    parser.add_argument("--modifier", choices=strength.MODIFIERS)
    parser.add_argument("--strength", action="store_true", help="also calculate loads, including rejected controls")
    parser.add_argument("--socket", action="store_true", help="check shear with frictionless bearing")
    parser.add_argument("--verify", action="store_true", help="check postures, guard and target sensitivity to mount mass")
    links = parser.add_mutually_exclusive_group()
    links.add_argument("--check-links", action="store_true", help="screen link stiffness with uniform walls")
    links.add_argument("--check-layers", action="store_true", help="screen link stiffness with separate end layers")
    args = parser.parse_args()
    if args.settings == "print":
        mount = profiles.params.PRINT_PROFILE[PARTS[0]]
        chosen = (round(100 * mount["infill"]), "print")
        if args.fill not in (None, chosen[0]) or args.modifier not in (None, "print"):
            parser.error("--settings print brings the mount's infill and solid zones with it")
        if (mount["walls"], mount["caps"], profiles.params.LINE_MM) != (3, *SETTINGS["standard"]):
            parser.error("estimates() slices the mount with other walls or end layers than the profile")
        args.fill, args.modifier = chosen
    settings = (args.settings, args.fill or 19, args.modifier)
    replay(estimates(args.slicer, *settings), settings if args.strength else None, socket=args.socket, verify=args.verify,
           link_settings=args.settings if args.check_links or args.check_layers else None, layered=args.check_layers,
           over=postures.OVER_WITH_EQUIPMENT if args.settings == "print" else ())  # with the kept profile these are known to go over the shoulder's limit (README.md)
