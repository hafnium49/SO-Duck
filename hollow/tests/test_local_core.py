import numpy as np
import pytest

import strength


def test_only_unfilled_plastic_in_the_box_counts():
    positions = np.array([[-41, -4, 142], [-35, 6, 151], [-35, 0, 160], [0, 0, 145]], float)
    # With 20% original infill, fill just the remaining 80% of the core.
    grams = strength.extra_material(positions, np.array([1., .25, .5, 1.]), 1., .20, "tail")
    np.testing.assert_allclose(grams, .00124 * np.array([.8, .2, 0, 0]))


def test_empty_modifier_fails():
    with pytest.raises(ValueError, match="empty"):
        strength.extra_material(np.zeros((1, 3)), np.ones(1), 1., .15, "tail")


def test_replay_reports_both_failures(root, monkeypatch):
    import runpy
    monkeypatch.syspath_prepend(str(root / "spikes/handoff"))

    # The real replay has its own path setup. Exercise only the reporting sequence here.
    report = runpy.run_path(str(root / "spikes/handoff/check_paths.py"))["report_both"]
    calls = []

    def failed(sets, playback):
        calls.append(playback)
        return {"rear": [(4.9, "study", "hub_to_65", "out", 1, 2, 1)]}

    monkeypatch.setitem(report.__globals__, "replay", failed)
    with pytest.raises(SystemExit, match="support"):
        report(None)
    assert calls == [False, True]


def test_modifier_mass_matches_the_stiffened_elements(monkeypatch):
    import parts
    import stock

    solid = parts.neck_mount()
    monkeypatch.setattr(strength.StressVoxels, "assemble", lambda *args: None)
    mesh = stock.tessellate(solid, .05, .2)
    plain = strength.StressVoxels(mesh, .75, 1.35, .19)
    filled = strength.StressVoxels(mesh, .75, 1.35, .19, "shelf")
    np.testing.assert_array_equal(filled.centres, plain.centres)
    added_core = plain.core - filled.core
    np.testing.assert_allclose(filled.skin - plain.skin, added_core, atol=1e-14)
    np.testing.assert_allclose(filled.extra, .00124 * .75**3 * .81 * added_core)
    grams, centre = strength.added_mass(solid, .75, 1.35, .19, "shelf")
    assert grams == pytest.approx(filled.extra.sum())
    np.testing.assert_allclose(grams * centre, filled.extra @ filled.centres, atol=1e-9)
    assert 1.6 < grams < 1.9                 # the hollow upright of 2026-12-25 leaves this shelf less core to fill than the block before it, 3.6 g


def test_paired_modifier_includes_the_upright():
    pts = np.array([[-37., 0., 147.], [-26., 0., 124.], [-26., 0., 131.]])
    grams = strength.extra_material(pts, np.ones(3), 1., .17, "paired")
    np.testing.assert_allclose(grams, .00124 * np.array([.83, .83, 0.]))


@pytest.mark.parametrize("gap", [6, 9, 11])
def test_shelf_bands_keep_the_web_sparse(gap):
    import trimesh
    import print_replay

    name = f"band{gap}"
    mesh = trimesh.creation.box(bounds=[[-65., -24., 55.], [15.5, 24., 172.]])
    boxes = print_replay.modifiers(mesh, name)
    assert len(boxes) == 2
    np.testing.assert_allclose(boxes[0].bounds, [[-42, -24, 141], [-25, -gap, 153]])
    np.testing.assert_allclose(boxes[1].bounds, [[-42, gap, 141], [-25, 24, 153]])
    centres = np.array([[-35., y, 147.] for y in (-13.6, -gap + .1, 0, gap - .1, 13.4)] +
                       [[-23., 14., 147.], [-35., -14., 155.]])
    extra = strength.extra_material(centres, np.ones(len(centres)), 1., .19, name)
    np.testing.assert_allclose(extra, .00124 * .81 * np.array([1., 0., 0., 0., 1., 0., 0.]))
