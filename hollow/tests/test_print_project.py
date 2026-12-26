"""The print project has to hold the committed parts, with the settings that the model and BUILD.md use."""
import re
import shutil
import xml.etree.ElementTree as ET
import zipfile

import numpy as np
import pytest

import params
import print_project as project


def config():
    with zipfile.ZipFile(project.OUT) as archive:
        root = ET.fromstring(archive.read("Metadata/Slic3r_PE_model.config"))
    read = lambda node, kind: {m.get("key"): m.get("value") for m in node.findall("metadata") if m.get("type") == kind}
    return {read(o, "object")["name"]: (read(o, "object"), [read(v, "volume") for v in o.findall("volume")]) for o in root.findall("object")}


def test_committed_project_is_what_the_parts_and_settings_give():
    assert project.contents(project.OUT.read_bytes()) == project.contents(project.project())


def test_every_part_carries_its_own_settings():
    objects = config()
    assert set(objects) == {*project.PROFILES, "park_pad"}
    for name, profile in project.PROFILES.items():
        stored, volumes = objects[name]
        assert int(stored["perimeters"]) == profile["walls"]
        assert int(stored["top_solid_layers"]) == int(stored["bottom_solid_layers"]) == profile["caps"]
        assert stored["fill_density"] == f"{100 * profile['infill']:g}%" and stored["fill_pattern"] == ("gyroid" if name in params.PRINT_PROFILE else "rectilinear")  # gyroid cannot fill to 100 %
        assert float(stored["extrusion_width"]) == params.LINE_MM and float(stored["layer_height"]) == params.LAYER_MM
        if name in params.PRINT_PROFILE:
            assert params.part_wall_mm(name) == pytest.approx(profile["walls"] * params.LINE_MM)
        solid = [v for v in volumes if v["volume_type"] == "ParameterModifier"]
        assert len(solid) == (2 * len(params.MOUNT_ZONES_MM) if name == "neck_socket_mount" else 0)
        assert all(v["fill_density"] == "100%" for v in solid)


def test_no_support_is_printed_in_the_long_screw_passages():
    for name, _, meshes in project.bodies():
        part, blockers = meshes[0][1], [mesh for about, mesh in meshes if about["volume_type"] == "SupportBlocker"]
        assert len(blockers) == len(project.OPEN_BORES.get(name, ()))
        for (x, y, low, high, radius), blocker in zip(project.OPEN_BORES.get(name, ()), blockers, strict=True):
            np.testing.assert_allclose(blocker.bounds[:, 2], [low, high], atol=1e-6)
            along = np.linspace(low + 0.5, high - 0.5, 40)
            assert not part.contains(np.column_stack([np.full(40, x), np.full(40, y), along])).any(), name  # the passage is open
            assert part.contains(np.column_stack([np.full(40, x), np.full(40, y + radius + 1.2), along])).any(), name  # and has a wall


def test_layout_fits_the_bed_and_keeps_the_parts_apart():
    from shapely.geometry import Polygon
    from shapely.ops import unary_union

    shadows = {}
    for name, meshes, matrix in project.placed():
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
G1 X10 Y0 E1
G1 E-.5
;TYPE:Support material
G1 X20 Y0 E2
; stop printing object a id:0 copy 0
G1 X30 Y0 E3""".splitlines()
    found, support = project.paths(lines)
    assert found["a"][0] == pytest.approx(area) and support == pytest.approx(2 * area)
    np.testing.assert_allclose(found["a"][1], [5, 0, 0.1])


@pytest.mark.skipif(shutil.which("prusa-slicer") is None, reason="needs PrusaSlicer")
@pytest.mark.parametrize("profile", [None, project.OTHER_PROFILE])
def test_the_slicer_gives_the_masses_of_the_model(profile):
    assert project.compare(profile=profile)


def test_every_object_carries_the_settings_that_a_printer_profile_would_change():
    config = project.contents(project.OUT.read_bytes())["Metadata/Slic3r_PE_model.config"].decode()
    objects = re.findall(r"<object .*?</object>", config, re.S)
    assert len(objects) == len(project.LAYOUT)
    for text in objects:
        own = dict(re.findall(r'<metadata type="object" key="(\w+)" value="([^"]*)"', text))
        missing = {key for key, value in project.OTHER_PROFILE.items() if own.get(key) in (None, str(value))}
        assert missing - {"perimeters", "fill_density"} == {"first_layer_extrusion_width"}, own["name"]


def test_build_guide_names_the_settings(root):
    build = (root / "hollow/BUILD.md").read_text(encoding="utf-8")
    assert "parts/print_project.3mf" in build
    for name, profile in params.PRINT_PROFILE.items():
        row = next(line for line in build.splitlines() if re.match(rf"\| `{name}` \| {profile['walls']} \|", line))
        assert f"| {profile['caps']} | {100 * profile['infill']:g} % |" in row and f"| {profile['up']} |" in row
    rows = [line.strip("|").split("|")[1:] for line in build.splitlines() if line.startswith("| Zone ")]
    assert [tuple(float(value) for cell in row for value in re.findall(r"-?[\d.]+", cell.replace("−", "-"))) for row in rows] == [
        tuple(map(float, zone)) for zone in params.MOUNT_ZONES_MM]
