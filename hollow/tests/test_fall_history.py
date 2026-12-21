"""The fall envelope must preserve the worst stress, even for a small moment."""
import numpy as np
import pytest

import strength


def test_force_peak_survives_moment_screen():
    rng = np.random.default_rng(225)
    loads = rng.normal(size=(60, 6))
    loads[0] = [100., 0., 0., 0., 0., 0.]
    assert 0 not in np.argsort(-np.linalg.norm(loads[:, 3:], axis=1))[:40]
    assert 0 in strength.fall_vertices(loads)


def test_envelope_matches_brute_force():
    rng = np.random.default_rng(10)
    outer = np.vstack([np.eye(6), -np.eye(6)])
    weights = rng.dirichlet(np.ones(12), size=200)
    loads = np.vstack((outer, weights @ outer))
    indices = strength.fall_vertices(loads)
    np.testing.assert_array_equal(indices, np.arange(12))
    stress = rng.normal(size=(9, 11, 6))
    coefficients = np.column_stack((loads, np.zeros((len(loads), 3))))
    full = strength.judge(coefficients, stress)
    reduced = strength.judge(coefficients[indices], stress)
    np.testing.assert_allclose(reduced[:, [0, 2, 3]].max(0), full[:, [0, 2, 3]].max(0))


def test_flat_history_keeps_all_samples():
    loads = np.zeros((10, 6))
    loads[:, 5] = np.arange(10)
    np.testing.assert_array_equal(strength.fall_vertices(loads), np.arange(10))
    loads[1, 1] = np.nan
    with pytest.raises(ValueError):
        strength.fall_vertices(loads)


def test_seat_force_and_moment_keep_their_frame_and_units():
    trace = np.array([[1.251, 40., -60., 20., 1200., -2500., 3300.]])
    groups = strength.impact_cases({
        ("default", "walking", "left", "limp"): trace,
        ("default", "reaching", "right", "limp"): trace,
        ("default", "carry", "right", "hold_low"): trace,
    })
    loads, tags = groups["default"]
    assert loads.shape == (2, 9)
    np.testing.assert_allclose(loads[0], [40., -60., 20., 1.2, -2.5, 3.3, 0., 0., 0.])
    assert tags == ["walking left limp, t 1.251 s", "reaching right limp, t 1.251 s"]
    assert groups["carry default"][1] == ["carry right hold_low, t 1.251 s"]
