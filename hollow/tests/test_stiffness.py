import numpy as np
import pytest
import trimesh

import assemble
import build_parts
import params
import stiffness


@pytest.fixture(scope="module")
def rows():
    return {row["part"]: row for row in stiffness.read()}


def test_a_solid_bar_bends_as_beam_theory_says():
    """A clamped bar of solid plastic under an end load, against the deflection of a beam with shear."""
    length, side, force = 60.0, 8.0, 10.0
    bar = trimesh.creation.box(extents=(length, side, side))
    bar.apply_translation((length / 2, 0, 0))
    body = stiffness.Voxels(bar, wall=side, infill=1.0)
    fixed = body.nodes[:, 0] < 0.5
    tip = body.nodes[:, 0] > length - 0.5
    body.clamp(fixed)
    moved = body.solve(body.spread(tip, force * np.array([0.0, 0.0, 1.0])))
    modulus, shear = stiffness.E_PLASTIC_MPA, stiffness.E_PLASTIC_MPA / (2 * (1 + stiffness.POISSON))
    beam = force * length**3 / (3 * modulus * side**4 / 12) + force * length / (shear * side**2 * 5 / 6)
    assert abs(moved[tip, 2].mean() / beam - 1) < 0.05


def test_infill_is_softer_than_plastic():
    bar = trimesh.creation.box(extents=(30.0, 8.0, 8.0))
    sag = []
    for wall, infill in ((8.0, 1.0), (params.PRINT_WALL_MM, params.PRINT_INFILL)):
        body = stiffness.Voxels(bar, wall=wall, infill=infill)
        tip = body.nodes[:, 0] > 14.5
        body.clamp(body.nodes[:, 0] < -14.5)
        sag.append(body.solve(body.spread(tip, np.array([0.0, 0.0, 1.0])))[tip, 2].mean())
    assert 1.2 * sag[0] < sag[1] < 4 * sag[0]


def test_layered_skin_counts_perimeters_and_end_layers_apart():
    """A block of 9 x 10 x 12 cells: the solid share is that of perimeters in the layer planes and end layers across them."""
    pitch, wall, ends = 0.5, 0.9, 0.6  # both cut a cell
    for axis in (0, 1):
        inside = np.zeros((11, 12, 14), bool)
        inside[1:-1, 1:-1, 1:-1] = True
        skin = stiffness.layered_skin(inside, pitch, wall, axis, ends)
        size = np.array([9, 10, 12])
        assert not skin[~inside].any()
        line = np.moveaxis(skin, axis, 0)[1:-1]  # from end to end, in the middle of the layers and away from the walls
        middle = line[:, line.shape[1] // 2, line.shape[2] // 2]
        assert middle.sum() * pitch == pytest.approx(2 * ends, abs=1e-5) and middle[0] == middle[-1] == 1
        plane = line[size[axis] // 2]  # one layer, half way up
        across = plane[1:-1, plane.shape[1] // 2]
        assert across.sum() * pitch == pytest.approx(2 * wall, abs=1e-5) and across[0] == across[-1] == 1
    # a plate thinner than both end skins together is solid nearly throughout, and never more than solid
    plate = np.zeros((20, 20, 5), bool)
    plate[1:-1, 1:-1, 1:4] = True
    skin = stiffness.layered_skin(plate, 1 / 3, 0.9, 2, 0.6)
    assert skin.max() <= 1 and 2.7 < skin[10, 10].sum() <= 3


def test_table_is_of_the_committed_parts(rows):
    import cadquery as cq

    assert set(stiffness.PRINTED) == set(assemble.CUSTOM.values())
    for name in stiffness.PRINTED:
        solid = cq.importers.importStep(str(build_parts.OUT / f"{name}.step")).val()
        assert rows[name]["grams"] == f"{params.part_grams(name, solid):.1f}", name
        assert rows[name]["kind"] == "printed" and float(rows[name]["tool_mm"]) > 0


def test_printed_seats_are_within_twice_the_stock_links(rows):
    stock_worst = max(float(row["deg_per_Nm_worst"]) for row in rows.values() if row["kind"] == "stock")
    assert sum(row["kind"] == "stock" for row in rows.values()) == 3
    for name in stiffness.PRINTED:
        assert float(rows[name]["deg_per_Nm_worst"]) < 2.0 * stock_worst, name


def test_forearm_stiffness_per_gram(rows):
    """The roll seat must stay at least 8% stiffer per gram than the short slabs."""
    row = rows["elbow_to_forearm_roll"]
    # With the same moment, stiffness per gram is 1 / (rotation * printed mass).
    before = 0.451 * 48.0  # stiffness.csv at a0ac58c
    cost = float(row["deg_per_Nm_worst"]) * float(row["grams"])
    assert float(row["grams"]) <= 57.0  # 48 g until the walk had to be borne too (LINK_STRENGTH.md); more loads the shoulder beyond its limit at more targets
    assert float(row["tool_mm"]) <= 0.71
    assert before / cost >= 1.08
