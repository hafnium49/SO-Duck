"""The print project has to hold the committed parts, with the settings that the model and BUILD.md use."""
import re
import shutil
import xml.etree.ElementTree as ET
import zipfile

import numpy as np
import pytest

import params
import print_project as project


PLATES = pytest.mark.parametrize("plate", project.LAYOUT)


def config(plate):
    with zipfile.ZipFile(project.file(plate)) as archive:
        root = ET.fromstring(archive.read("Metadata/Slic3r_PE_model.config"))
    read = lambda node, kind: {m.get("key"): m.get("value") for m in node.findall("metadata") if m.get("type") == kind}
    return {read(o, "object")["name"]: (read(o, "object"), [read(v, "volume") for v in o.findall("volume")]) for o in root.findall("object")}


def test_the_two_plates_hold_what_the_build_needs():
    first, second = project.LAYOUT[project.FIRST], project.LAYOUT[project.SECOND]
    brackets = set(params.BRACKET_PROFILE)
    assert set(first) == {"neck_socket_mount", "elbow_to_forearm_roll", "forearm_roll_to_wrist", project.PAD, *brackets}
    assert set(second) == {"neck_socket_mount", "elbow_to_forearm_roll", "Rotation_Pitch_SO101", *brackets}  # the third to build with, the others as spares
    assert set(project.PROFILES) == {*first, *second} - {project.PAD}


@PLATES
def test_committed_project_is_what_the_parts_and_settings_give(plate):
    assert project.contents(project.file(plate).read_bytes()) == project.contents(project.project(plate))


@PLATES
def test_every_part_carries_its_own_settings(plate):
    objects = config(plate)
    assert set(objects) == set(project.LAYOUT[plate])
    for name in set(objects) - {project.PAD}:
        profile, (stored, volumes) = project.PROFILES[name], objects[name]
        assert int(stored["perimeters"]) == profile["walls"]
        assert int(stored["top_solid_layers"]) == int(stored["bottom_solid_layers"]) == profile["caps"]
        assert stored["fill_density"] == f"{100 * profile['infill']:g}%" and stored["fill_pattern"] == ("gyroid" if name in params.PRINT_PROFILE else "rectilinear")  # gyroid cannot fill to 100 %
        assert float(stored["extrusion_width"]) == params.LINE_MM and float(stored["layer_height"]) == params.LAYER_MM
        if name in params.PRINT_PROFILE:
            assert params.part_wall_mm(name) == pytest.approx(profile["walls"] * params.LINE_MM)
        solid = [v for v in volumes if v["volume_type"] == "ParameterModifier"]
        assert len(solid) == len(list(project.zones(name))) and bool(solid) == (name not in {"forearm_roll_to_wrist", *params.BRACKET_PROFILE})
        assert all(v["fill_density"] == "100%" for v in solid)


SOLID = {"neck_socket_mount", "elbow_to_forearm_roll", "Rotation_Pitch_SO101"}  # what walking cracks when it is printed without its solid zones


def solid_volumes(data, plate):
    """{part: its solid zones as the file holds them, one mesh in the part's own frame}, read from the file's bytes alone but for where the part lies."""
    import trimesh

    files = project.contents(data)
    model, config = ET.fromstring(files["3D/3dmodel.model"]), ET.fromstring(files["Metadata/Slic3r_PE_model.config"])
    space = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
    shift = {i.get("objectid"): np.array(i.get("transform").split()[9:], float) for i in model.findall(".//m:item", space)}
    back = {name: np.linalg.inv(matrix) for name, _, matrix in project.placed(plate)}
    out = {}
    for meshed, told in zip(model.findall(".//m:object", space), config.findall("object"), strict=True):
        points = np.array([[v.get(axis) for axis in "xyz"] for v in meshed.iterfind(".//m:vertex", space)], float) + shift[meshed.get("id")]
        faces = np.array([[t.get(corner) for corner in ("v1", "v2", "v3")] for t in meshed.iterfind(".//m:triangle", space)], int)
        name = next(m.get("value") for m in told.findall("metadata") if m.get("key") == "name")
        kept = [faces[int(v.get("firstid")) : int(v.get("lastid")) + 1] for v in told.findall("volume")
                if {m.get("key"): m.get("value") for m in v.findall("metadata")}.items() >= {"volume_type": "ParameterModifier", "modifier": "1", "fill_density": "100%"}.items()]
        if kept:
            out[name] = trimesh.Trimesh(points, np.vstack(kept), process=False).apply_transform(back[name])
    return out


def check_solid_zones(data, plate):
    found = solid_volumes(data, plate)
    assert set(found) == SOLID & set(project.LAYOUT[plate])
    for name, mesh in found.items():
        boxes = np.array(params.link_zones(name) if name != "neck_socket_mount" else [z for x0, x1, y0, y1, z0, z1 in params.MOUNT_ZONES_MM for z in ((x0, x1, y0, y1, z0, z1), (x0, x1, -y1, -y0, z0, z1))])
        corners = mesh.triangles[np.arange(0, len(mesh.faces)).reshape(len(boxes), 12)].reshape(len(boxes), 36, 3)  # a box is twelve triangles
        np.testing.assert_allclose(corners.min(axis=1), boxes[:, ::2], atol=1e-4, err_msg=name)
        np.testing.assert_allclose(corners.max(axis=1), boxes[:, 1::2], atol=1e-4, err_msg=name)


@PLATES
def test_the_committed_file_holds_every_solid_zone_at_its_place(plate):
    check_solid_zones(project.file(plate).read_bytes(), plate)


@pytest.mark.parametrize("part", ["elbow_to_forearm_roll", "Rotation_Pitch_SO101"])
@pytest.mark.parametrize("fault", ["none", "one fewer", "shifted"])
def test_a_file_without_a_parts_solid_zones_is_caught(part, fault, monkeypatch):
    whole = params.link_zones(part)
    broken = {"none": [], "one fewer": whole[:-1], "shifted": [(x0 + 1, x1 + 1, *rest) for x0, x1, *rest in whole]}[fault]
    with monkeypatch.context() as patch:
        patch.setitem(params.LINK_ZONES_MM, part, broken)
        data = project.project(project.SECOND)
    with pytest.raises((AssertionError, ValueError)):
        check_solid_zones(data, project.SECOND)


@PLATES
def test_no_support_is_printed_in_the_long_screw_passages(plate):
    for name, _, meshes in project.bodies(plate):
        part, blockers = meshes[0][1], [mesh for about, mesh in meshes if about["volume_type"] == "SupportBlocker"]
        assert len(blockers) == len(project.OPEN_BORES.get(name, ()))
        for (x, y, low, high, radius), blocker in zip(project.OPEN_BORES.get(name, ()), blockers, strict=True):
            np.testing.assert_allclose(blocker.bounds[:, 2], [low, high], atol=1e-6)
            along = np.linspace(low + 0.5, high - 0.5, 40)
            assert not part.contains(np.column_stack([np.full(40, x), np.full(40, y), along])).any(), name  # the passage is open
            assert part.contains(np.column_stack([np.full(40, x), np.full(40, y + radius + 1.2), along])).any(), name  # and has a wall


@PLATES
def test_layout_fits_the_bed_and_keeps_the_parts_apart(plate):
    from shapely.geometry import Polygon
    from shapely.ops import unary_union

    shadows = {}
    for name, meshes, matrix in project.placed(plate):
        part = meshes[0][1]
        assert part.bounds[0, 2] == pytest.approx(0, abs=1e-9)
        up = project.PROFILES.get(name, {"up": "+z"})["up"]
        assert np.allclose(matrix[:3, :3] @ np.eye(3)["xyz".index(up[1])], [0, 0, 1])
        flat = [Polygon(t) for t in part.triangles[:, :, :2]]
        shadows[name] = unary_union([t for t in flat if t.area > 1e-6])
        x0, y0, x1, y1 = shadows[name].bounds
        edge = 5 if name == "neck_socket_mount" else 2  # the mount has a 5 mm brim
        assert min(x0, y0) >= edge and max(x1, y1) <= project.BED_MM - edge, (name, shadows[name].bounds)
    names = list(shadows)
    for i, a in enumerate(names):
        for b in names[i + 1 :]:
            assert shadows[a].distance(shadows[b]) >= 6, (a, b)


def test_sliced_paths_are_summed_by_object():
    area = np.pi * (1.75 / 2) ** 2 * 1.24e-3
    lines = """M83
; printing object a id:0 copy 0
;TYPE:Perimeter
G1 X0 Y0 Z.2
G1 X10 Y0 E1 F3600
G1 E-.5
;TYPE:Support material
G1 X20 Y0 E2 F9000
; stop printing object a id:0 copy 0
G1 X30 Y0 E3""".splitlines()
    found, support, fastest = project.paths(lines)
    assert found["a"][0] == pytest.approx(area) and support == pytest.approx(2 * area) and fastest == pytest.approx(60)
    np.testing.assert_allclose(found["a"][1], [5, 0, 0.1])


@pytest.mark.skipif(shutil.which("prusa-slicer") is None, reason="needs PrusaSlicer")
@pytest.mark.parametrize("profile", [None, project.OTHER_PROFILE])
@PLATES
def test_the_slicer_gives_the_masses_of_the_model(plate, profile):
    assert project.compare(plate, profile=profile)


@PLATES
@pytest.mark.parametrize(("off", "fastest", "good"), [(0, 60, True), (-5, 60, False), (25, 60, False), (0, 200, False)])
def test_a_plate_of_another_weight_or_with_faster_lines_is_refused(plate, off, fastest, good, monkeypatch):
    """The guide says not to print a plate that weighs 25 g less. The right file did, when the supports came from the printer's profile, and that profile's
    speed went into the mount's solid zones."""
    import cadquery as cq

    found = {}
    for name, _, matrix in project.placed(plate):
        if name == project.PAD:
            found[name] = (4.0, np.zeros(3))
            continue
        solid = cq.importers.importStep(str(project.HERE / "parts" / f"{name}.step")).val()
        bracket = name in params.BRACKET_PROFILE
        grams = params.bracket_grams(solid) if bracket else params.part_grams(name, solid)
        centre = np.array(solid.Center().toTuple()) if bracket else params.part_centre_mm(name, solid)
        found[name] = (grams, matrix[:3, :3] @ centre + matrix[:3, 3])
    support = project.PLATE_G[plate] - sum(grams for grams, _ in found.values()) + off
    monkeypatch.setattr(project, "sliced", lambda *_: (found, support, fastest))
    assert project.compare(plate) is good


@PLATES
def test_every_object_carries_the_settings_that_a_printer_profile_would_change(plate):
    config = project.contents(project.file(plate).read_bytes())["Metadata/Slic3r_PE_model.config"].decode()
    objects = re.findall(r"<object .*?</object>", config, re.S)
    assert len(objects) == len(project.LAYOUT[plate])
    for text in objects:
        own = dict(re.findall(r'<metadata type="object" key="(\w+)" value="([^"]*)"', text))
        missing = {key for key, value in project.OTHER_PROFILE.items() if own.get(key) in (None, str(value))}
        assert missing - {"perimeters", "fill_density"} == {"first_layer_extrusion_width"}, own["name"]


def test_build_guide_names_the_settings(root):
    build = (root / "hollow/BUILD.md").read_text(encoding="utf-8")
    assert f"{project.WALL_MM_S} mm/s, and {project.SMALL_MM_S} round the screw holes, {project.INNER_MM_S} inside" in build and project.SMALL_MM_S < project.WALL_MM_S <= 60
    assert "parts/print_project.3mf" in build and "parts/print_second.3mf" in build
    first, second = (project.PLATE_G[plate] for plate in (project.FIRST, project.SECOND))
    for page in (build, *((root / name).read_text(encoding="utf-8") for name in ("OWNER_TASKS.md", "WIRING.md"))):
        assert f"{first} g and {second} g" in page or f"{first} g for the first and {second} g for the second" in page
        low = [project.WITHOUT_ZONES_G[plate] for plate in (project.FIRST, project.SECOND)]
        assert re.search(rf"bout {low[0]} g (or|and) {low[1]} g", page) and low[0] < first - 4 * project.PLATE_TOLERANCE_G and low[1] < second - 4 * project.PLATE_TOLERANCE_G
    assert f"| {first} g |" in build and f"| {second} g |" in build
    for name, profile in params.PRINT_PROFILE.items():
        row = next(line for line in build.splitlines() if re.match(rf"\| `{name}` \| {profile['walls']} \|", line))
        assert f"| {profile['caps']} | {100 * profile['infill']:g} % |" in row and f"| {profile['up']} |" in row
    rows = [line.strip("|").split("|")[1:] for line in build.splitlines() if line.startswith("| Zone ")]
    assert [tuple(float(value) for cell in row for value in re.findall(r"-?[\d.]+", cell.replace("−", "-"))) for row in rows] == [
        tuple(map(float, zone)) for zone in params.MOUNT_ZONES_MM]
