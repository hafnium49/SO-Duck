"""Slice the seat study in a temporary directory with the PrusaSlicer 2.9.2 CLI.

    python hollow/seat_slices.py --slicer prusa-slicer

The output is a filament estimate in grams. No printer is connected or controlled.
"""

import argparse
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import subprocess
import tempfile

import numpy as np
import trimesh

from seat_review import STRAIGHT_WRIST, s, stock, straight_wrist, trial_wrist

SPIKES = s.HERE.parent / "spikes"
sys.path.insert(0, str(SPIKES / "ik_guard"))
import armguard  # noqa: E402


def weights(gcode):
    """Split absolute-E PrusaSlicer paths into perimeters, solid/bridge fill, sparse fill and supports."""
    x = y = z = extrusion = 0.0
    moment = np.zeros(3)
    lengths = [0.0] * 4
    feature = total = None
    with gcode.open(encoding="utf-8") as stream:
        for line in stream:
            if line.startswith(";TYPE:"):
                feature = line[6:].strip().lower()
            elif line.startswith("; filament used [g]"):
                total = float(line.split("=")[1])
            elif line.startswith(("G91", "M83")):
                raise ValueError("expected absolute coordinates and extrusion")
            elif line.startswith("G92 E"):
                extrusion = float(line.split()[1][1:])
            elif line.startswith("G1 "):
                fields = {v[0]: float(v[1:]) for v in line.split(";")[0].split()[1:] if v[0] in "XYZE"}
                z = fields.get("Z", z)
                xx, yy, ee = fields.get("X", x), fields.get("Y", y), fields.get("E", extrusion)
                if (xx, yy) != (x, y) and ee > extrusion:
                    if feature is None:
                        raise ValueError("unlabelled extrusion")
                    if feature.startswith("support"):
                        index = 3
                    elif feature == "internal infill":
                        index = 2
                    elif "perimeter" in feature:
                        index = 0
                    elif "solid infill" in feature or feature == "bridge infill":
                        index = 1
                    else:
                        raise ValueError(f"unexpected extrusion type {feature}")
                    lengths[index] += ee - extrusion
                    if index != 3:
                        moment[0] += (ee - extrusion) * (x + xx) / 2
                        moment[1] += (ee - extrusion) * (y + yy) / 2
                        moment[2] += (ee - extrusion) * (z - 0.1)  # mid-layer at 0.2 mm
                x, y, extrusion = xx, yy, ee
    grams = [length * math.pi * (1.75 / 2)**2 * 1.24e-3 for length in lengths]
    if total is None or abs(sum(grams) - total) > 0.08:
        raise ValueError("extrusion totals disagree with slicer")
    return grams, moment / sum(lengths[:3])


def write_amf(path, part, modifiers):
    """One PrusaSlicer object. The extra volumes change only the core fill."""
    root = ET.Element("amf", unit="millimeter")
    mesh = ET.SubElement(ET.SubElement(root, "object", id="1"), "mesh")
    vertices = ET.SubElement(mesh, "vertices")
    for i, body in enumerate([part, *modifiers]):
        base = len(vertices)
        for point in body.vertices:
            coords = ET.SubElement(ET.SubElement(vertices, "vertex"), "coordinates")
            for key, value in zip("xyz", point, strict=True):
                ET.SubElement(coords, key).text = str(float(value))
        volume = ET.SubElement(mesh, "volume")
        if i:
            settings = {"modifier": "1", "fill_density": "100%", "fill_pattern": "rectilinear"}
            for key, value in settings.items():
                ET.SubElement(volume, "metadata", type="slic3r." + key).text = value
        for face in body.faces:
            triangle = ET.SubElement(volume, "triangle")
            for j, index in enumerate(face, 1):
                ET.SubElement(triangle, f"v{j}").text = str(base + index)
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def command(slicer, model, gcode, walls, fill, caps, width):
    """PrusaSlicer's command line for one part with these walls, percent of gyroid, solid layers and line width."""
    return [
        slicer, "--export-gcode", "--output", gcode,
        "--center", "100,100", "--skirts", "0", "--brim-width", "0", "--support-material", "--support-material-auto",
        "--support-material-contact-distance", "0.2", "--nozzle-diameter", "0.4", "--layer-height", "0.2",
        "--first-layer-height", "0.2", "--filament-density", "1.24", "--filament-diameter", "1.75",
        "--perimeters", str(walls), "--top-solid-layers", str(caps), "--bottom-solid-layers", str(caps),
        "--top-solid-min-thickness", "0", "--bottom-solid-min-thickness", "0", "--fill-density", f"{fill}%",
        "--fill-pattern", "gyroid", "--extrusion-width", str(width), "--perimeter-extrusion-width", str(width),
        "--external-perimeter-extrusion-width", str(width), "--first-layer-extrusion-width", str(width),
        "--threads", "2", model,
    ]


def slice_part(slicer, mesh, y_up, walls=2, fill=15, caps=4, width=0.45, modifiers=()):
    with tempfile.TemporaryDirectory() as tmp:
        model, paths = Path(tmp) / "part.stl", Path(tmp) / "part.gcode"
        oriented = mesh.copy()
        angle, axis = (math.pi / 2, [1, 0, 0]) if y_up else (-math.pi / 2, [0, 1, 0])
        rotation = trimesh.transformations.rotation_matrix(angle, axis)
        oriented.apply_transform(rotation)
        shift = -oriented.bounds[0] + [32, 32, 0]
        oriented.apply_translation(shift)
        if modifiers:
            model = model.with_suffix(".amf")
            boxes = [box.copy().apply_transform(rotation).apply_translation(shift) for box in modifiers]
            write_amf(model, oriented, boxes)
        else:
            oriented.export(model)
        subprocess.run(command(slicer, model, paths, walls, fill, caps, width), check=True, stdout=subprocess.DEVNULL)
        grams, centre = weights(paths)
        offset = centre - [100, 100, oriented.extents[2] / 2]
        return grams, mesh.bounds.mean(axis=0) + rotation[:3, :3].T @ offset


def balance(prints, cables):
    """Change only the three plastic masses and moments, plus optional cable masses at the plugs."""
    import postures

    names = ("upper_mount", "shoulder_yaw_linkage", "shoulder_pitch_linkage", "forearm_pitch_linkage",
             "forearm_roll_linkage", "wrist_flex_linkage", "gripper")
    data = json.loads((SPIKES / "ik_guard/guard_data.json").read_text())
    arm = armguard.Arm(data)
    mass = np.r_[arm.fixed_m, arm.m]
    moment = mass[:, None] * np.vstack((arm.fixed_c, arm.c))
    xml = ET.parse(s.HERE / "robot.xml")
    files = ("neck_socket_mount", "elbow_to_forearm_roll", "forearm_roll_to_wrist")
    for index, file, (grams, centre) in zip((0, 3, 4), files, prints, strict=True):
        inertial = xml.find(f'.//body[@name="{names[index]}"]/inertial')
        old = float(inertial.get("mass")) - s.params.SERVO_KG
        old_centre = trimesh.load(s.HERE / "parts" / (file + ".stl")).center_mass + s.params.PRINT_SHIFT_MM[file]
        mass[index] += grams / 1000 - old
        moment[index] += (grams / 1000 * centre - old * old_centre) / 1000
    if cables:
        for hop in json.loads((SPIKES / "cables/cables.json").read_text())["hops"]:
            for side in ("a", "b"):
                i = names.index(hop["body_" + side])
                mass[i] += hop["grams"] / 2000
                moment[i] += hop["grams"] / 2000 * np.array(hop[f"plug_{side}_mm"]) / 1000
    centres = moment / mass[:, None]
    arm.fixed_m, arm.m, arm.fixed_c, arm.c = mass[0], mass[1:], centres[0], centres[1:]
    margins, losses = [], {}
    for i, row in enumerate(postures.read_targets()[0]):
        if i in postures.UNREACHED + postures.OVER_LIMIT:
            continue
        arm.set_stance(row[:10])
        margin, empty, loaded = arm.balance(*arm.fk(row[10:]))
        margins.append(margin)
        failures = [label for label, fail in (("margin", margin < arm.margin_min),
                    ("empty", empty > arm.limit_empty), ("loaded", loaded > arm.limit_loaded)) if fail]
        if failures:
            losses[i] = failures
    return len(margins) - len(losses), min(margins) * 1000, losses


def run(slicer):
    directory = s.HERE / "parts"
    wrist = straight_wrist()
    profiles = {}
    print("part walls fill caps width | part_g perimeter_g solid_g sparse_g support_g")
    for name, file in (("neck", "neck_socket_mount"), ("straight", None),
                       ("sides", None), ("back", None), ("combined", "forearm_roll_to_wrist"), ("forearm", "elbow_to_forearm_roll")):
        if file:
            mesh = trimesh.load(directory / (file + ".stl"))
        elif name == "straight":
            mesh = trimesh.load(STRAIGHT_WRIST.with_suffix(".stl"))
        else:
            mesh = stock.tessellate(trial_wrist(wrist, sides=name != "back", back=name != "sides"), 0.05, 0.2)
        settings = [(2, 15, 4, 0.45)]
        if name in ("neck", "straight"):
            settings.extend([(2, 30, 4, 0.45), (3, 15, 4, 0.45)])
        if name == "neck":
            settings.extend([(3, 10.6, 4, 0.45), (2, 11, 6, 0.45)])
        if name not in ("sides", "back"):
            settings.append((2, 15, 3, 0.42))
        for config in settings:
            grams, centre = slice_part(slicer, mesh, name in ("neck", "forearm"), *config)
            profiles[name, config] = (sum(grams[:3]), centre)
            print(name, *config, "|", *(f"{n:.3f}" for n in [sum(grams[:3]), *grams]), flush=True)
    reference, light, dense = (2, 15, 4, 0.45), (2, 15, 3, 0.42), (2, 30, 4, 0.45)
    for mount, config in ((reference, reference), (light, light), (dense, light)):
        for link in ("straight", "combined"):
            prints = [profiles["neck", mount], profiles["forearm", config], profiles[link, config]]
            for cables in (False, True):
                kept, margin, losses = balance(prints, cables)
                print(link, *config, f"neck_infill={mount[1]}% cables={cables} retained={kept} minimum={margin:.3f} mm", losses)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--slicer", default="prusa-slicer")
    run(parser.parse_args().slicer)
