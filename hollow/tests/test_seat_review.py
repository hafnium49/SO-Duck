"""Checks for the optional stiffness study. Do not replace the released wrist geometry."""

import cadquery as cq
import numpy as np
import pytest
import trimesh

import checks
import parts
import seat_review as review
import stiffness


def test_element_energy_is_the_work_of_stretching_a_solid_cube():
    cube = trimesh.creation.box(extents=[4, 4, 4])
    grid = review.StudyGrid(cube, 1.0, 1.0, None)
    strain = 0.001
    stretch = strain * grid.nodes * [1, -stiffness.POISSON, -stiffness.POISSON]
    energy = grid.energy(stretch)
    assert len(energy) == 64
    assert np.allclose(energy, 0.5 * stiffness.E_PLASTIC_MPA * strain**2)
    grid.modulus *= 2
    with pytest.raises(ValueError, match="strain energy"):
        grid.energy(stretch)


def test_extra_perimeter_and_caps_act_on_different_faces():
    cube = trimesh.creation.box(extents=[8, 8, 8])
    grids = [review.StudyGrid(cube, 1.0, 0.15, extra) for extra in (None, "caps", "perimeter")]
    expected = stiffness.Voxels(cube)
    assert (grids[0].stiffness != expected.stiffness).nnz == 0
    for grid, direction in zip(grids[1:], ("caps", "perimeter")):
        x, y, z = grid.nodes[grid.dofs[:, 0] // 3].T + 0.5
        added = grid.modulus > grids[0].modulus
        assert np.any(added)
        depth_axis = np.abs(y) if direction == "caps" else np.maximum(np.abs(x), np.abs(z))
        assert np.all(depth_axis[added] == 2.5)


def test_trial_wrist_keeps_the_four_driver_paths():
    link = review.straight_wrist()
    released = cq.importers.importStep(str(stiffness.HERE / "parts" / "forearm_roll_to_wrist.step")).val()
    trial = review.trial_wrist(link)
    assert 1400 < trial.Volume() - link.Volume() < 1420
    assert trial.Volume() - released.Volume() == pytest.approx(51, abs=2)  # the seat, opened by up to 0.40 mm since
    for sides, back in ((True, False), (False, True)):
        partial = review.trial_wrist(link, sides=sides, back=back)
        assert link.Volume() < partial.Volume() < trial.Volume()
        assert partial.isInside((0, 17, 33)) == sides
        assert partial.isInside((-16, 0, 33)) == back
    z, length = parts.ROLL_DRIVER_PATH_MM
    for x, y in parts.HORN_HOLES_MM:
        assert checks.hole_is_open(trial, (x, y, z), (0, 0, 1), radius=3.0, depth=length)


def test_slicer_counts_separate_support_and_ignore_retraction(tmp_path):
    import seat_slices

    gcode = tmp_path / "test.gcode"
    # Four moves of 100 mm of filament, resetting E and retracting between moves.
    moves = """M82
G92 E0
;TYPE:External perimeter
G1 X10 Z0.2 E100
G1 E99
G1 X20
G1 E100
;TYPE:Solid infill
G1 Y20 E200
G92 E0
;TYPE:Internal infill
G1 X0 E100
;TYPE:Support material interface
G1 X10 E200
"""
    gcode.write_text(moves + "; filament used [g] = 1.19\n")
    grams, centre = seat_slices.weights(gcode)
    assert np.allclose(grams, [0.29825] * 4, atol=0.0001)
    assert np.allclose(centre, [35 / 3, 10, 0.1])
    gcode.write_text(moves + "; filament used [g] = 0.89\n")
    with pytest.raises(ValueError, match="totals"):
        seat_slices.weights(gcode)
