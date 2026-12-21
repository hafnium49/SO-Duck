"""Slice study controls. No slicer or printer is required in the test environment."""
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import trimesh

import seat_slices


def test_modifier_is_an_infill_region_not_an_extra_part(tmp_path):
    mesh = trimesh.creation.box([20, 30, 40])
    path = tmp_path / "box.amf"
    seat_slices.write_amf(path, mesh, [trimesh.creation.box([5, 7, 9])])
    part, zone = ET.parse(path).findall("./object/mesh/volume")
    assert not part.findall("metadata")
    settings = {m.attrib["type"]: m.text for m in zone.findall("metadata")}
    assert settings["slic3r.modifier"] == "1"
    assert settings["slic3r.fill_density"] == "100%"
    assert len(part.findall("triangle")) == len(zone.findall("triangle")) == 12
    assert min(int(v.text) for triangle in zone.findall("triangle") for v in triangle) == 8


def test_separate_replacement_of_mass_and_moment():
    from print_replay import replace_plastic

    node = ET.fromstring('<inertial mass="0.13" pos="0 0 0"/>')
    # A shift of 10 mm with the same weight must still change the whole body's centre.
    delta, moment = replace_plastic(node, [0, 0, 0], 75., [0, 0, 10])
    assert delta == pytest.approx(0.)
    np.testing.assert_allclose(moment, [0., 0., .00075])
    np.testing.assert_allclose(np.fromstring(node.get("pos"), sep=" "), [0., 0., .00075 / .13])


@pytest.mark.parametrize("grams", [0., -1., np.nan])
def test_no_invalid_print(grams):
    from print_replay import replace_plastic

    node = ET.fromstring('<inertial mass="0.13" pos="0 0 0"/>')
    with pytest.raises(ValueError):
        replace_plastic(node, [0, 0, 0], grams, [0, 0, 0])


def test_reject_ignored_modifier(monkeypatch):
    import print_replay

    def unchanged(*args):
        return np.array([18., 7., 30., 20.]), np.zeros(3)

    monkeypatch.setattr(seat_slices, "slice_part", unchanged)
    with pytest.raises(ValueError, match="no material gain"):
        print_replay.estimates("unused", "light", 19, "shelf")
