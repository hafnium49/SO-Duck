"""Equilibrium and contact direction controls for the neck."""
import numpy as np
import pytest
import socket_loads as socket


def test_floor_and_back_only_push():
    for row in ([0., 100., 0.], [100., 0., 0.]):
        expected = 25 / socket.strength.NECK_SHEAR_N
        assert socket.utilization(row, False) == pytest.approx(expected)
        assert socket.utilization(row, True) == pytest.approx(0., abs=1e-9)
        assert socket.utilization(-np.array(row), True) == pytest.approx(expected)


def test_moment_of_normal_at_edge():
    x = socket.parts.PLUG_X_MM[0] - socket.CENTRE[0]
    assert socket.utilization([0., 100., -100 * x], True) == pytest.approx(0., abs=1e-9)
    assert socket.utilization([0., 100., -200 * x], True) > 0


def test_hull_keeps_peak_even_on_small_force_sample():
    samples = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 5000], [0, 0, 10.]])
    value, index = socket.worst(samples, True)
    assert index == 3
    assert value == pytest.approx(max(socket.utilization(sample, True) for sample in samples))


def test_analytic_pitch_bound_with_contacts():
    # An adverse pitch viewed from the bottom front cannot be supplied by either face.
    for my in (15000., -15000.):
        load = np.array([55., -40., my])
        bound = socket.corner_bound(load)
        assert bound > 0
        estimate = socket.utilization(load, True)
        assert estimate / np.cos(np.pi / socket.SIDES) >= bound - 1.e-9
        assert estimate <= socket.utilization(load, False) + 1.e-9
