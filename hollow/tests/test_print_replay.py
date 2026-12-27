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


def test_guard_verification_uses_reweighted_copy(tmp_path, monkeypatch):
    import print_replay as replay

    calls = []

    def run(command, *, cwd, check):
        assert cwd == tmp_path and check
        calls.append(command[1:])

    monkeypatch.setattr(replay.subprocess, "run", run)
    replay.verify_motion(tmp_path)
    assert calls == [["hollow/postures.py"], ["spikes/ik_guard/make_assets.py"],
                     ["spikes/ik_guard/check_guard.py", "--check"]]


def test_mount_mass_perturbation_is_diagnostic(monkeypatch):
    import print_replay as replay

    mass = {"fixed_m": 1., "fixed_c": [0., 0., 0.], "arm_m": [], "arm_c": []}
    trials = []
    monkeypatch.setattr(replay, "installed_targets", lambda data: trials.append(data["mass"]) or False)
    replay.mount_sensitivity({"mass": mass}, [100., 0., 0.])
    assert [case["fixed_m"] for case in trials] == pytest.approx([.999, 1.001])
    assert [case["fixed_m"] * case["fixed_c"][0] for case in trials] == pytest.approx([-.0001, .0001])
    assert mass["fixed_m"] == 1. and mass["fixed_c"] == [0., 0., 0.]


def test_the_kept_profile_slices_the_links_solid_zones(monkeypatch):
    import print_replay as replay

    seen = {}

    def note(slicer, mesh, up, walls, fill, caps, width, modifiers=()):
        seen.setdefault((walls, fill), []).append(sum(m.volume for m in modifiers))
        return np.array([18., 7., 30. + len(modifiers), 20.]), np.zeros(3)

    monkeypatch.setattr(seat_slices, "slice_part", note)
    replay.estimates("unused", "print", 12, "print")
    forearm = np.array(replay.profiles.params.link_zones("elbow_to_forearm_roll"))
    assert seen[2, 6.5] == [pytest.approx(np.prod(forearm[:, 1::2] - forearm[:, ::2], axis=1).sum()), 0]


@pytest.mark.parametrize("over, margin, loads, passes", [((), 0.02, (0.9, 1.0), False), ((65,), 0.02, (0.9, 1.0), True), ((65,), 0.0049, (0.9, 1.0), False), ((66,), 0.02, (0.9, 1.0), False), ((), 0.02, (0.8, 1.0), True)])
def test_a_target_may_only_go_over_the_shoulders_limit_if_it_is_named(monkeypatch, over, margin, loads, passes):
    import postures
    import print_replay as replay

    class Arm:
        margin_min, limit_empty, limit_loaded = 0.005, 0.864, 1.267

        def __init__(self, data): pass
        def set_stance(self, legs): self.at = legs[0]
        def fk(self, arm): return ()
        def balance(self): return (margin, *loads) if self.at == 65 else (0.02, 0.5, 0.7)

    monkeypatch.setattr(postures, "read_targets", lambda: (np.arange(96.)[:, None] * np.ones(16), None))
    monkeypatch.setattr(replay.as_built.armguard, "Arm", Arm)
    monkeypatch.setattr(replay.as_built, "layouts", lambda parts: [("all", [])])
    monkeypatch.setattr(replay.as_built, "additions", lambda: None)
    monkeypatch.setattr(replay.as_built, "with_masses", lambda data, more: data)
    assert replay.installed_targets({}, over) == passes
