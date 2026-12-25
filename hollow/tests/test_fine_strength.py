"""The fine cubes' solver against the study's own, and the averaged factor on stresses whose answer is known."""
import shutil

import numpy as np
import pytest

import fine_strength as fine
import strength

s = fine.s
pytestmark = pytest.mark.skipif(shutil.which("gcc") is None, reason="fine_solver.c needs gcc")


@pytest.fixture(scope="module")
def bracket():
    """An L of cubes with soft and stiff ones, held at one end."""
    cells = np.array([(i, j, k) for i in range(12) for j in range(5) for k in range(12) if i < 4 or k < 5])
    modulus = np.where(np.random.default_rng(1).random(len(cells)) < 0.5, 3000.0, 43.0)
    return cells, modulus


def test_the_solver_agrees_with_the_studys(bracket):
    cells, modulus = bracket
    h = 0.7
    body = fine.Cubes(h, np.zeros(3), cells, modulus, lambda nodes: nodes[:, 0] < 1e-6, coarsest=150)
    end = np.flatnonzero(body.nodes[:, 0] > 12 * h - 1e-6)
    loads = [(end, np.tile(force, (len(end), 1))) for force in np.eye(3)]
    moves = body.solve(loads, tol=1e-9)
    body.free()

    class Plain(s.Voxels):
        def __init__(self):
            self.h, self.nodes = h, body.nodes
            self.freedoms = (3 * body.corners[:, :, None] + np.arange(3)).reshape(-1, 24)
            self.assemble(self.freedoms, modulus, h)

    plain = Plain()
    plain.clamp(body.fixed)
    for k, (where, force) in enumerate(loads):
        whole = np.zeros((len(body.nodes), 3))
        whole[where] = force
        assert np.allclose(moves[:, :, k], plain.solve(whole, tol=1e-10), rtol=0, atol=2e-5 * abs(moves[:, :, k]).max())


def test_an_even_pull_reads_the_same_in_a_cube_and_in_the_average():
    centres = np.array(list(np.ndindex(12, 12, 12))) * 0.5
    stress = np.zeros((len(centres), 6, 1))
    stress[:, 1, 0] = strength.YIELD_Z_MPA / 2  # across the layers
    (cube, _), (average, _, across) = fine.weakest(stress, [[1.0]], centres, np.ones(len(centres)))
    assert cube == pytest.approx(2) and average == pytest.approx(2) and across


def test_the_average_takes_the_plastic_within_its_radius_and_no_more():
    """One cube at ten times the stress of the rest: the average is worked out by hand here."""
    centres = np.array(list(np.ndindex(12, 12, 12))) * 0.5
    stress = np.full((len(centres), 1), 1.0) * np.eye(6)[1][None]
    middle = np.flatnonzero(np.all(centres == 3.0, axis=1))[0]
    stress[middle] *= 10
    near = np.linalg.norm(centres - centres[middle], axis=1) <= fine.AVERAGE_MM  # itself and the six beside it
    assert near.sum() == 7
    (cube, where), (average, _, _) = fine.weakest(stress[:, :, None], [[1.0]], centres, np.ones(len(centres)))
    assert cube == pytest.approx(strength.YIELD_Z_MPA / 10) and np.array_equal(where, centres[middle])
    assert average == pytest.approx(strength.YIELD_Z_MPA / (16 / 7))


def test_a_squeeze_across_the_layers_parts_them_only_in_the_upper_part():
    squeezed = np.array([0, -strength.YIELD_Z_MPA, 0, 0, 0, 0.0])
    assert fine.indices(squeezed)[1] == pytest.approx(1) and fine.indices(squeezed, squeeze_parts=False)[1] == 0
    pulled = -squeezed
    assert fine.indices(pulled)[1] == fine.indices(pulled, squeeze_parts=False)[1] == pytest.approx(1)


def test_the_length_is_the_one_the_sources_give():
    """Half of (K / strength)^2 / pi between the layers, with the lowest reported energy of 0.74 kJ/m2."""
    toughness = np.sqrt(740 * s.E_PLASTIC_MPA * 1e6 / (1 - s.POISSON**2)) / 1e6  # MPa m^0.5, plane strain
    length = 1000 * (toughness / strength.YIELD_Z_MPA) ** 2 / np.pi
    assert fine.AVERAGE_MM == pytest.approx(length / 2, abs=0.01)


def test_a_rigid_box_clamped_to_the_part_passes_on_what_acts_on_it(bracket):
    """Its nodes move as one, its forces add up to 1 N and 1 N m, and the same forces on the part without the box give the same moves."""
    cells, modulus = bracket
    h, end = 0.7, lambda nodes: nodes[:, 0] < 1e-6
    box = lambda nodes: (nodes[:, 0] > 9 * h - 1e-6) & (np.abs(nodes[:, 1] - 2.5 * h) > 2 * h)
    body = fine.Cubes(h, np.zeros(3), cells, modulus, lambda nodes: end(nodes) | box(nodes), coarsest=150)
    tied, centre = np.flatnonzero(box(body.nodes)), np.array([8.0, 2.0, 1.0])
    moves, forces = fine.clamped_units(body, tied, centre)
    body.free()
    arm = body.nodes[tied] - centre
    assert np.allclose(forces.sum(axis=0), np.eye(3, 6), atol=1e-6)
    assert np.allclose(np.cross(arm[:, :, None], forces, axis=1).sum(axis=0), 1000 * np.eye(3, 6, 3), atol=1e-3)
    first = np.c_[np.tile(np.eye(3), (len(tied), 1)), -np.array([np.cross(a, np.eye(3)).T for a in arm]).reshape(-1, 3)]
    left = np.linalg.lstsq(first, moves[tied].reshape(-1, 6), rcond=None)[1]
    assert np.all(left < 1e-8 * (moves[tied] ** 2).sum(axis=(0, 1)))
    free = fine.Cubes(h, np.zeros(3), cells, modulus, end, coarsest=150)
    again = free.solve([(tied, forces[:, :, k]) for k in range(6)], tol=1e-8)
    free.free()
    assert np.allclose(again, moves, rtol=0, atol=1e-3 * abs(moves).max(axis=(0, 1)))


def test_the_mounts_loads_add_up_to_what_was_asked():
    nodes = np.random.default_rng(2).random((200, 3)) * 30

    class Body:
        pass

    body = Body()
    body.nodes, body.weight = nodes, np.random.default_rng(3).random(200) * (nodes[:, 0] > 10)
    force, moment, centre = np.array([1.0, -2.0, 3.0]), np.array([40.0, 5.0, -60.0]), np.array([3.0, 4.0, 5.0])
    rows, each = fine.spread(body, force, moment, centre)
    assert np.allclose(each.sum(axis=0), force) and np.allclose(np.cross(nodes[rows] - centre, each).sum(axis=0), moment)


def test_the_slabs_give_the_same_cubes_as_the_studys_grid(monkeypatch):
    """A tube on its side, cut into slabs of eight layers, in both models of the print."""
    import trimesh

    monkeypatch.setattr(fine, "CELLS_AT_ONCE", 1)
    tube = trimesh.creation.annulus(6.0, 11.0, 18.0, sections=64, transform=trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    for layers in (None, fine.params.part_layers(fine.NAME)):
        low, cells, skin, core = fine.grid(tube, 1.0, 1.35, layers)
        first, _, theirs, their_skin, their_core = strength.grid(tube, 1.0, 1.35, layers)
        assert np.array_equal(low, first) and np.array_equal(cells, theirs) and len(cells) > 1000
        assert np.allclose(skin, their_skin, atol=1e-6) and np.allclose(core, their_core, atol=1e-6)
