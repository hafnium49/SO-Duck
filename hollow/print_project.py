"""Two print projects, one plate each: the parts to build with, and the part and the spares that go with them, each with its own settings.

    python hollow/print_project.py                 # write hollow/parts/print_project.3mf and print_second.3mf
    python hollow/print_project.py --check         # exit 1 unless the committed projects are what this writes
    python hollow/print_project.py --slice         # also slice them: each part's mass against the model's, the plate's against the guide's, and the speeds

print_project.3mf holds the three custom parts, the trunk's two brackets and the parking pad. print_second.3mf holds the shoulder
part, a stock SO-101 part printed solid in places, with a second neck mount, its brackets and a second forearm link: walking and
falls use these up.

The files open in PrusaSlicer 2.7 or later. They hold no printer and no filament: the slicer's
own printer and PLA profile are used, and what shapes the parts (walls, end layers, infill and
how it is anchored, layer height, line width, speeds, supports, brim, and the solid zones) is
stored with each object, from params.PRINT_PROFILE and BRACKET_PROFILE, params.MOUNT_ZONES_MM, params.LINK_ZONES_MM, FIXED and SUPPORTS. The first
layer's height and width cannot be stored so: they come from the printer's profile, and --slice
shows what they change. Each layout fits a 180 mm bed.

--slice needs prusa-slicer on the path. The other modes need NumPy and trimesh. Run from the
repository root.
"""

import argparse
import io
import math
import re
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path
from xml.sax.saxutils import quoteattr

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "cad"))

import params  # noqa: E402

FIRST, SECOND = "print_project", "print_second"
PAD = "park_pad"
# Turn about the vertical, degrees, and shift on the bed, mm, after the part is turned to its print
# orientation. The gaps between parts are at least 6 mm, 12 mm round the mount with its 5 mm brim, so that
# their supports and brims stay apart: the slicer reports paths that cross. For that the supports' first layer
# spreads by 0.5 mm and not by the slicer's usual 3 mm (FIXED).
LAYOUT = {
    FIRST: {
        "neck_socket_mount": (270.1, (194.0, 107.9)),
        "elbow_to_forearm_roll": (183.1, (111.7, 29.8)),
        "forearm_roll_to_wrist": (68.9, (167.1, 95.6)),
        PAD: (34.6, (8.1, 84.2)),
        "trunk_bracket_left": (107.2, (144.3, 105.6)),
        "trunk_bracket_right": (188.0, (3.9, 7.3)),
    },
    SECOND: {
        "neck_socket_mount": (358.6, (75.6, 211.8)),
        "elbow_to_forearm_roll": (84.2, (113.0, 68.5)),
        "Rotation_Pitch_SO101": (269.3, (131.1, 51.1)),
        "trunk_bracket_left": (194.5, (44.1, 92.4)),
        "trunk_bracket_right": (157.4, (-55.6, 165.4)),
    },
}
BED_MM = params.BED_MM
PROFILES = {**params.PRINT_PROFILE, **params.BRACKET_PROFILE}
UP = {
    "+x": np.array([[0, 0, -1.0], [0, 1, 0], [1, 0, 0]]),
    "+y": np.array([[1.0, 0, 0], [0, 0, -1], [0, 1, 0]]),
    "+z": np.eye(3),
}
TOLERANCE_G = 0.5  # between the slicer's plastic and the mass the model gives a part. The infill's lines lie fixed on the bed, so the same part
#                     comes out up to 0.4 g apart from place to place. Every stored posture holds with each part 1 g off (PRINT_REPLAY.md)
TOLERANCE_MM = 0.3  # and between their centres


# Long screw passages that lie on their side in the print, in each part's own frame: x, y, from z, to z, radius, mm.
# Support inside would have to be picked out; their round roofs print without it.
OPEN_BORES = {
    "neck_socket_mount": tuple((-31.8, y, 85.8, 142.3, 2.25) for y in (-10.16, 10.38)) + tuple((-28.08, y, 174.3, 181.75, 2.25) for y in (-10.15, 10.35)),
    "elbow_to_forearm_roll": tuple((x, y, z0, z1, 3.0) for x in (-4.95, 4.95) for y in (-4.95, 4.95) for z0, z1 in ((-12.0 if x < 0 else -15.3, 0.0), (36.4, 41.9 if x < 0 else 47.1))),
    "forearm_roll_to_wrist": tuple((x, y, 0.0, 70.2, 3.1) for x in (-4.95, 4.95) for y in (-4.95, 4.95)),
}
# The outer walls carry most of a bend across the layers, and how well a layer holds on to the last one falls with speed. A fast printer's
# profile has 100 to 200 mm/s there. No weight would show it, so it is set here: 60 at the most, and slow round the screw holes. The inner walls and the solid zones hold the layers together too.
WALL_MM_S, SMALL_MM_S, INNER_MM_S = 45, 25, 60
# The masses are of prints with these. A printer's own profile sets several of them otherwise, and
# without them the forearm link comes out 4 g lighter, so they go with each object as well.
FIXED = {
    "solid_infill_below_area": 70, "solid_infill_every_layers": 0, "infill_every_layers": 1, "infill_overlap": "25%",
    "infill_anchor": "600%", "infill_anchor_max": 50, "fill_angle": 45, "top_fill_pattern": "monotonic", "bottom_fill_pattern": "monotonic",
    "ensure_vertical_shell_thickness": "enabled", "extra_perimeters": 1, "extra_perimeters_on_overhangs": 0, "external_perimeters_first": 0,
    "overhangs": 1, "thin_walls": 1, "gap_fill_enabled": 1, "perimeter_generator": "arachne", "wall_transition_length": "100%",
    "wall_transition_filter_deviation": "25%", "wall_transition_angle": 10, "wall_distribution_count": 1, "min_feature_size": "25%",
    "min_bead_width": "85%", "bridge_flow_ratio": 1, "thick_bridges": 1, "elefant_foot_compensation": 0, "xy_size_compensation": 0,
    "slice_closing_radius": 0.049, "slicing_mode": "regular", "raft_first_layer_expansion": 0.5, "interface_shells": 0, "infill_first": 0, "fuzzy_skin": "none",
    "external_perimeter_speed": WALL_MM_S, "small_perimeter_speed": SMALL_MM_S, "perimeter_speed": INNER_MM_S,
    "solid_infill_speed": INNER_MM_S, "infill_speed": INNER_MM_S, "top_solid_infill_speed": INNER_MM_S,        # a zone of 100 % infill goes by infill_speed
}
# The supports as well: the plate's weight is the check that the solid zones are there, and it holds the supports. With the ones of a
# printer's own profile the right file weighed 25 to 42 g less, as much as without the zones. No wall round them and a contact that is
# not closed, as in Prusa's own profiles, so that they come out of the mount's holder.
SUPPORTS = {
    "support_material_auto": 1, "support_material_contact_distance": 0.2, "support_material_bottom_contact_distance": 0, "support_material_style": "grid",
    "support_material_threshold": 0, "support_material_spacing": 2.5, "support_material_xy_spacing": "60%", "support_material_pattern": "rectilinear",
    "support_material_angle": 0, "support_material_with_sheath": 0, "support_material_buildplate_only": 0, "support_material_enforce_layers": 0,
    "support_material_interface_layers": 2, "support_material_bottom_interface_layers": -1, "support_material_interface_spacing": 0.2,
    "support_material_interface_pattern": "rectilinear", "support_material_interface_contact_loops": 0, "support_material_closing_radius": 2,
    "support_material_synchronize_layers": 0, "support_material_extrusion_width": f"{params.LINE_MM:g}", "dont_support_bridges": 1,
}


# What the slicer shows for each plate, supports and brim included: the figure that the guide has the printed plate held to.
# WITHOUT_ZONES_G: the same without the solid zones.
PLATE_G, WITHOUT_ZONES_G, PLATE_TOLERANCE_G = {FIRST: 251, SECOND: 264}, {FIRST: 222, SECOND: 228}, 4

# What common printer profiles (0.20 mm Quality for a 180 mm Prusa, and 0.20 mm Speed for its MK4 for the speeds and supports, PrusaSlicer 2.7.2) set otherwise.
# --slice also slices with these beneath the file, to show that the file's own settings win.
OTHER_PROFILE = {
    "solid_infill_below_area": 0, "infill_overlap": "10%", "infill_anchor": 2.5, "infill_anchor_max": 12, "thin_walls": 0, "extra_perimeters": 0,
    "elefant_foot_compensation": 0.2, "top_fill_pattern": "monotoniclines", "thick_bridges": 0, "top_solid_min_thickness": 0.7,
    "bottom_solid_min_thickness": 0.5, "first_layer_extrusion_width": 0.42, "external_perimeter_speed": 170, "small_perimeter_speed": 170, "perimeters": 2, "fill_density": "15%", "fill_pattern": "grid",
    "perimeter_speed": 170, "solid_infill_speed": 200, "infill_speed": 200, "top_solid_infill_speed": 100, "support_material_style": "snug", "support_material_threshold": 40, "support_material_spacing": 2,
    "support_material_xy_spacing": "80%", "support_material_with_sheath": 1, "support_material_interface_layers": 5, "support_material_bottom_interface_layers": 0,
    "support_material_interface_spacing": 0, "support_material_interface_pattern": "auto", "support_material_extrusion_width": 0.36, "dont_support_bridges": 0,
}


def settings(name):
    """PrusaSlicer's own names for what is set on one object."""
    profile = PROFILES.get(name, {"walls": 2, "caps": 4, "infill": 0.15})
    line = f"{params.LINE_MM:g}"
    out = {
        "layer_height": f"{params.LAYER_MM:g}",
        "perimeters": profile["walls"],
        "top_solid_layers": profile["caps"],
        "bottom_solid_layers": profile["caps"],
        "top_solid_min_thickness": 0,
        "bottom_solid_min_thickness": 0,
        "fill_density": f"{100 * profile['infill']:g}%",
        "fill_pattern": "gyroid" if profile["infill"] < 1 else "rectilinear",
        **{f"{kind}extrusion_width": line for kind in ("", "perimeter_", "external_perimeter_", "infill_", "solid_infill_", "top_infill_")},
        **FIXED,
        "support_material": int(name != PAD),
        **SUPPORTS,
    }
    if name == "neck_socket_mount":
        out.update(brim_type="outer_only", brim_width=5)
    return out


def zones(name):
    """A part's solid zones as closed boxes in its own frame: the mount's one by one and on both sides of y = 0, another part's as one mesh."""
    if name != "neck_socket_mount":
        boxes = [trimesh.creation.box(bounds=np.reshape(zone, (3, 2)).T) for zone in params.link_zones(name)]
        return [trimesh.util.concatenate(boxes)] if boxes else []
    return [trimesh.creation.box(bounds=[[x0, low, z0], [x1, high, z1]]) for x0, x1, y0, y1, z0, z1 in params.MOUNT_ZONES_MM for low, high in ((y0, y1), (-y1, -y0))]


def bores(name):
    """OPEN_BORES of one part as closed prisms, a little wider than the bore."""
    for x, y, low, high, radius in OPEN_BORES.get(name, ()):
        yield trimesh.creation.cylinder(radius + 0.4, high - low, 24).apply_translation((x, y, (low + high) / 2))


ZONE = {"volume_type": "ParameterModifier", "modifier": 1, "fill_density": "100%", "fill_pattern": "rectilinear"}


def file(plate):
    return HERE / "parts" / f"{plate}.3mf"


def bodies(plate=FIRST):
    """Name, print orientation and the meshes of each object on a plate, each with what the slicer is told of it: the part first."""
    for name in LAYOUT[plate]:
        if name == PAD:
            yield PAD, UP["+z"], [({"name": PAD, "volume_type": "ModelPart"}, trimesh.load(HERE.parent / "crosswise" / "park_pad.stl"))]
            continue
        part = trimesh.load(HERE / "parts" / f"{name}.stl")
        extra = [({"name": f"solid zone {k}", **ZONE}, box) for k, box in enumerate(zones(name), 1)]
        extra += [({"name": f"no support {k}", "volume_type": "SupportBlocker"}, bore) for k, bore in enumerate(bores(name), 1)]
        yield name, UP[PROFILES[name]["up"]], [({"name": name, "volume_type": "ModelPart"}, part), *extra]


def placed(plate=FIRST):
    """Each object's meshes where they lie on the bed, z = 0 at the bed, as (what the slicer is told, mesh)."""
    for name, up, meshes in bodies(plate):
        angle, shift = LAYOUT[plate][name]
        turn = np.radians(angle)
        spin = np.array([[math.cos(turn), -math.sin(turn), 0], [math.sin(turn), math.cos(turn), 0], [0, 0, 1]])
        matrix = np.eye(4)
        matrix[:3, :3] = spin @ up
        part = meshes[0][1].copy().apply_transform(matrix)
        matrix[:3, 3] = [*shift, -part.bounds[0, 2]]
        yield name, [(about, mesh.copy().apply_transform(matrix)) for about, mesh in meshes], matrix


def project(plate=FIRST):
    """The bytes of a plate's 3MF file. The same parts always give the same bytes."""
    objects, items, configs = [], [], []
    for number, (name, meshes, _) in enumerate(placed(plate), 1):
        centre = [*meshes[0][1].bounds.mean(axis=0)[:2], 0.0]
        points, faces, volumes = [], [], []
        for about, mesh in meshes:
            first = sum(map(len, faces))
            faces.append(mesh.faces + sum(map(len, points)))
            points.append(mesh.vertices - centre)
            rows = "".join(f'   <metadata type="volume" key="{key}" value={quoteattr(str(value))}/>\n' for key, value in about.items())
            volumes.append(f'  <volume firstid="{first}" lastid="{first + len(mesh.faces) - 1}">\n{rows}  </volume>\n')
        vertices = "".join(f'<vertex x="{x:.5f}" y="{y:.5f}" z="{z:.5f}"/>\n' for x, y, z in np.vstack(points) + 0.0)
        triangles = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>\n' for a, b, c in np.vstack(faces))
        objects.append(f'<object id="{number}" type="model"><mesh>\n<vertices>\n{vertices}</vertices>\n<triangles>\n{triangles}</triangles>\n</mesh></object>\n')
        items.append(f'<item objectid="{number}" transform="1 0 0 0 1 0 0 0 1 {centre[0]:.5f} {centre[1]:.5f} 0" printable="1"/>\n')
        rows = "".join(f'  <metadata type="object" key="{key}" value={quoteattr(str(value))}/>\n' for key, value in {"name": name, **settings(name)}.items())
        configs.append(f' <object id="{number}" instances_count="1">\n{rows}{"".join(volumes)} </object>\n')
    head = '<?xml version="1.0" encoding="UTF-8"?>\n'
    files = {
        "[Content_Types].xml": head + '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" '
        'ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" '
        'ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>\n',
        "_rels/.rels": head + '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship '
        'Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>\n',
        "3D/3dmodel.model": head + '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
        'xmlns:slic3rpe="http://schemas.slic3r.org/3mf/2017/06">\n<metadata name="slic3rpe:Version3mf">1</metadata>\n'
        # Bambu Studio and OrcaSlicer read the zones as zones only in a file that names PrusaSlicer here; otherwise each part and its boxes are one lump
        '<metadata name="Application">PrusaSlicer-2.7.2</metadata>\n'
        f'<metadata name="Title">SO-Duck printed parts</metadata>\n'
        '<metadata name="LicenseTerms">Parts of the SO-101 arm by TheRobotStudio (SO-ARM100, Apache-2.0) are in these; see docs/PROVENANCE.md of the SO-Duck repository</metadata>\n'
        f'<resources>\n{"".join(objects)}</resources>\n<build>\n{"".join(items)}</build>\n</model>\n',
        "Metadata/Slic3r_PE_model.config": f'{head}<config>\n{"".join(configs)}</config>\n',
    }
    out = io.BytesIO()
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as archive:
        for path, text in files.items():
            archive.writestr(zipfile.ZipInfo(path, (1980, 1, 1, 0, 0, 0)), text, zipfile.ZIP_DEFLATED, 9)
    return out.getvalue()


def contents(data):
    """The files inside, so that a comparison does not depend on the compression library."""
    with zipfile.ZipFile(io.BytesIO(data)) as archive:
        return {name: archive.read(name) for name in archive.namelist()}


def sliced(path, slicer="prusa-slicer", profile=None):
    """What paths() reads in the plate, sliced: each object's grams without supports and its centre on the bed, mm, the grams of the supports, and the fastest line, mm/s. profile: settings that apply where the file has none."""
    with tempfile.TemporaryDirectory() as directory:
        gcode, base = Path(directory) / "project.gcode", Path(directory) / "profile.ini"
        base.write_text("".join(f"{key} = {value}\n" for key, value in (profile or {}).items()))
        subprocess.run(
            [slicer, "--load", base, "--export-gcode", "--dont-arrange", "--gcode-label-objects", "octoprint", "--nozzle-diameter", "0.4", "--filament-diameter", "1.75",
             "--filament-density", "1.24", "--first-layer-height", "0.2", "--skirts", "0", "--bed-shape", f"0x0,{BED_MM:g}x0,{BED_MM:g}x{BED_MM:g},0x{BED_MM:g}",
             "--output", gcode, path], check=True, stdout=subprocess.DEVNULL)
        return paths(gcode.read_text(encoding="utf-8").splitlines())


def paths(lines):
    """From labelled G-code with relative or absolute extrusion: the plastic by object, what is not of a part, and the fastest line in a part, mm/s,
    bridges aside."""
    area = math.pi * (1.75 / 2) ** 2 * 1.24e-3
    at, last, layer, relative = np.zeros(3), 0.0, params.LAYER_MM, False
    name, kind, sums, support, feed, fastest = None, "", {}, 0.0, 0.0, 0.0
    for text in lines:
        if text.startswith(";"):
            found = re.match(r"; printing object (\S+)", text)
            if found:
                name = found[1].removesuffix(".stl")
            elif text.startswith("; stop printing object"):
                name = None
            elif text.startswith(";TYPE:"):
                kind = text[6:].strip()
            elif text.startswith(";HEIGHT:"):
                layer = float(text[8:])
            continue
        word = text.split(" ", 1)[0]
        if word in ("M82", "M83"):
            relative = word == "M83"
            continue
        fields = {f[0]: float(f[1:]) for f in text.split(";")[0].split()[1:] if f[0] in "XYZEF" and len(f) > 1}
        feed = fields.get("F", feed)
        if word == "G92":
            last = fields.get("E", last)
            continue
        if word in ("G2", "G3"):
            raise ValueError("the G-code has arcs, which are not summed here; slice without arc fitting")
        if word not in ("G0", "G1"):
            continue
        to = np.array([fields.get(axis, at[k]) for k, axis in enumerate("XYZ")])
        push = fields.get("E", 0.0 if relative else last) - (0.0 if relative else last)
        if "E" in fields and not relative:
            last = fields["E"]
        if push > 0 and name and (to[:2] != at[:2]).any():
            if "upport" in kind or "Brim" in kind:
                support += area * push
            else:
                fastest = max(fastest, feed / 60 if "ridge" not in kind else 0)
                total = sums.setdefault(name, np.zeros(4))
                total += area * push * np.r_[1.0, (at[:2] + to[:2]) / 2, to[2] - layer / 2]
        at = to
    return {name: (total[0], total[1:] / total[0]) for name, total in sums.items()}, support, fastest


def compare(plate=FIRST, slicer="prusa-slicer", profile=None):
    """Whether the sliced parts have the mass and centre the model gives them, in each part's own frame, the plate the weight that the guide names, and no line in a part faster than set."""
    import cadquery as cq

    found, support, fastest = sliced(file(plate), slicer, profile)
    good = set(found) == set(LAYOUT[plate])
    for name, _, matrix in placed(plate):
        if name not in found:
            print(f"{name}: not in the sliced file")
            continue
        grams, centre = found[name]
        own = matrix[:3, :3].T @ (centre - matrix[:3, 3])
        text = f"{name}: {grams:.2f} g at {np.round(own, 2).tolist()} mm"
        if name != PAD:
            solid = cq.importers.importStep(str(HERE / "parts" / f"{name}.step")).val()
            bracket = name in params.BRACKET_PROFILE
            model = params.bracket_grams(solid) if bracket else params.part_grams(name, solid)
            at = np.array(solid.Center().toTuple()) if bracket else params.part_centre_mm(name, solid)
            good &= abs(grams - model) <= TOLERANCE_G and np.abs(own - at).max() <= TOLERANCE_MM
            text += f", the model gives {model:.2f} g at {np.round(at, 2).tolist()} mm"
        print(text)
    plate_g = support + sum(grams for grams, _ in found.values())
    good &= abs(plate_g - PLATE_G[plate]) <= PLATE_TOLERANCE_G
    good &= fastest <= INNER_MM_S + 0.1
    print(f"the fastest line in a part, no bridge: {fastest:.0f} mm/s")
    print(f"supports and brim: {support:.1f} g, the plate {plate_g:.1f} g, the guide says {PLATE_G[plate]} g")
    return bool(good)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--slice", action="store_true")
    parser.add_argument("--slicer", default="prusa-slicer")
    args = parser.parse_args()
    for plate in LAYOUT:
        data, out = project(plate), file(plate)
        if args.check:
            if contents(out.read_bytes()) != contents(data):
                raise SystemExit(f"{out.name} is not what the parts and the settings give; run hollow/print_project.py")
            print(f"{out.name} agrees with the parts and the settings")
        elif not (out.exists() and contents(out.read_bytes()) == contents(data)):
            out.write_bytes(data)
            print(f"Wrote {out.relative_to(HERE.parent)}")
        if args.slice:
            for title, profile in (("over the slicer's defaults", None), ("over a common printer profile", OTHER_PROFILE)):
                print(f"{out.name}, sliced {title}:")
                if not compare(plate, args.slicer, profile):
                    raise SystemExit("a sliced part does not have the mass and centre that the model gives it, a plate not the weight in the guide, or a line is too fast")


if __name__ == "__main__":
    main()
