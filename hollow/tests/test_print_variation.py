"""Independent mass changes must include the mixed signs and leave nominal data alone."""
import json

import numpy as np
import pytest

import print_replay as prints
import print_variation as variation


def test_corners_move_each_plastic_first_moment(root):
    data = json.loads((root / "robot/soduck/data/guard_data.json").read_text())
    before = json.dumps(data)
    parts = {name: (40., [10., 20., 30.]) for name in prints.PARTS}
    cases = dict(variation.corners(data, parts, 1.))
    assert set(cases) == {"---", "--+", "-+-", "-++", "+--", "+-+", "++-", "+++"}
    assert json.dumps(data) == before
    mass = cases["-+-"]["mass"]
    old = data["mass"]
    for index, sign in [(None, -1), (2, 1), (3, -1)]:
        def body(m):
            if index is None:
                return m["fixed_m"], np.array(m["fixed_c"])
            return m["arm_m"][index], np.array(m["arm_c"][index])
        m0, c0 = body(old)
        m1, c1 = body(mass)
        assert m1 - m0 == pytest.approx(sign * .001)
        np.testing.assert_allclose(m1 * c1 - m0 * c0, sign * np.array([1, 2, 3]) * 1e-5)


@pytest.mark.parametrize("amount", [-1., 0., 40., np.nan, np.inf])
def test_invalid_perturbation(amount):
    parts = {name: (40., [10., 20., 30.]) for name in prints.PARTS}
    with pytest.raises(ValueError):
        list(variation.corners({}, parts, amount))


def test_check_uses_unrounded_margin_and_shoulder_limits():
    assert variation.accept((5., 0., 0.))
    for invalid in [(4.9999999, 1., 1.), (6., -.3, 1.), (6., 1., -1.), (np.nan, 2., 2.)]:
        assert not variation.accept(invalid)


def test_trial_mass_models_are_isolated(tmp_path, monkeypatch):
    playback = variation.check_paths
    original = playback.support.MODELS
    saved = original.read_bytes()
    models = json.loads(saved)
    models["bare"]["fixed_m"] += .001
    calls = []

    def check(sets, grid):
        assert playback.support.MODELS.parent == tmp_path
        assert json.loads(playback.support.MODELS.read_text()) == models
        calls.append(grid)
        if grid:
            raise ValueError("deliberate playback fault")

    monkeypatch.setattr(playback, "replay", check)
    with pytest.raises(ValueError, match="deliberate playback fault"):
        variation.paths(tmp_path, models)
    assert calls == [False, True]
    assert playback.support.MODELS == original
    assert original.read_bytes() == saved


def test_close_variations_have_separate_results(root, tmp_path, monkeypatch, capsys):
    data = json.loads((root / "robot/soduck/data/guard_data.json").read_text())
    parts = {name: (40., [10., 20., 30.]) for name in prints.PARTS}
    monkeypatch.setattr(prints, "prepare", lambda work, parts: data)
    monkeypatch.setattr(variation, "target_checks", lambda model, targets: [(6., 0)] * 3)

    def replay(work, models):
        assert len(models) == 11 + 2 * 8 * 11
        # A failing first radius must still fail after the second is tested.
        return [{key: [(4. if key.startswith("0.5000001 ") else 6., "study", "test", "out", 0, n, 0)]
                 for key in models} for n in (29888, 89252)]

    monkeypatch.setattr(variation, "paths", replay)
    assert not variation.study(tmp_path, parts, [.5000001, .5000002])
    report = capsys.readouterr().out
    assert "0.5000001 g" in report and "0.5000002 g" in report
    assert report.count("  FAIL") == 1
