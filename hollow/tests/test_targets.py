import numpy as np

import loads
import params
import postures
import resolve

import model

GATE = 85  # targets that must be reached within the load limit


def checked(robot):
    q, source = postures.read_targets()
    positions, rotations, _ = postures.target_frames()
    ok, _ = resolve.passes(robot, model.tested_pairs(robot), q, np.arange(96), positions, rotations)
    return q, source, ok


def test_coverage_gate(robot):
    q, source, ok = checked(robot)
    assert sorted(np.flatnonzero(~ok)) == sorted(postures.UNREACHED)
    assert not set(postures.UNREACHED) & set(postures.OVER_LIMIT)
    assert ok.sum() - len(postures.OVER_LIMIT) >= GATE
    assert set(source) == {"re-solved"}


def test_stored_postures_meet_the_load_limit(robot, passing_q):
    empty, loaded = loads.stock_baseline()
    assert len(passing_q) == 96 - len(postures.UNREACHED) - len(postures.OVER_LIMIT)
    assert np.abs(loads.arm_torques(robot, passing_q)[:, loads.SHOULDER]).max() <= empty
    assert np.abs(loads.arm_torques(robot, passing_q, params.PAYLOAD_KG)[:, loads.SHOULDER]).max() <= loaded


def test_the_two_targets_lost_with_the_equipment_aboard_are_near_the_limit(robot):
    q, _ = postures.read_targets()
    empty, _ = loads.stock_baseline()
    asked = np.array([postures.shoulder_torque(robot, q[target])[0] for target in postures.OVER_WITH_EQUIPMENT]) / empty
    assert np.all((asked > 0.98) & (asked <= 1.0)) and not set(postures.OVER_WITH_EQUIPMENT) & set(postures.UNREACHED + postures.OVER_LIMIT)


def test_over_limit_targets_are_over_the_limit(robot):
    q, _ = postures.read_targets()
    for target in postures.OVER_LIMIT:
        assert not postures.within_limit(robot, q[target])[0], target


def covered_when_weighed(robot, wall, infill):
    q, _ = postures.read_targets()
    positions, rotations, _ = postures.target_frames()
    with postures.weighed(robot, wall, infill) as grams:
        ok, _ = resolve.passes(robot, model.tested_pairs(robot), q, np.arange(96), positions, rotations)
        return grams, int((ok & postures.within_limit(robot, q)).sum())


def test_gate_holds_under_every_rule_that_fits_the_stock_masses(robot):
    for wall, infill in params.FITTING_RULES:
        assert covered_when_weighed(robot, wall, infill)[1] >= GATE - len(postures.OVER_WITH_EQUIPMENT), (wall, infill)


def test_gate_tolerates_a_heavier_print(robot):
    before = robot.model.body_mass.copy()
    grams, covered = covered_when_weighed(robot, *postures.TOLERATED_PRINT)
    assert grams > 3.0 and covered >= GATE  # the slicer settles the three parts' 178 g to within 1 g
    assert np.array_equal(robot.model.body_mass, before)  # the weighing is undone
    heavier, fewer = covered_when_weighed(robot, 0.95, 0.15)
    assert heavier > grams and fewer < GATE  # and the tolerance has an end


def test_estimated_tolerance_agrees_with_the_replay(robot, passing_q):
    estimate = postures.tolerated_grams(robot, passing_q).min()
    grams, _ = covered_when_weighed(robot, *postures.TOLERATED_PRINT)
    assert grams <= estimate < grams + 8.0
