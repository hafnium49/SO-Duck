"""Seven lines of the falls while walking (#116) that no test needed. Each test here fails when its line is taken out."""
import math

import numpy as np
import pytest

from soduck import config
from soduck import gamepad as gp
from soduck.arm import LegGyro, load_arm, sole_frames

from test_policy_in_walk import HUB, STICK, controller, gravity

ARM = load_arm()
LEGS = np.array(HUB[:10], float)
PITCH = [n in (4, 9) for n in range(10)]                         # the two ankles
STEP = 0.004                                                     # rad in a cycle: 0.2 rad/s


def turned(left, right=0.0):
    return LEGS + np.where(np.arange(10) == 4, left, 0) + np.where(np.arange(10) == 9, right, 0)


def rate(legs, feet, first=LEGS):
    g = LegGyro(ARM)
    g.rate(first, feet, config.LOOP_S)
    return g.rate(legs, feet, config.LOOP_S)


def test_both_feet_on_the_floor_count_alike():
    left, right, both = rate(turned(STEP), (True, False)), rate(turned(0, STEP), (False, True)), rate(turned(STEP), (True, True))
    assert np.linalg.norm(left) == pytest.approx(LegGyro.SHARE * STEP / config.LOOP_S, rel=0.01) and np.linalg.norm(right) > 0
    assert np.allclose(both, left / 2) and np.allclose(rate(turned(0, STEP), (True, True)), right / 2)


def test_a_jump_of_the_legs_is_not_a_turn():
    assert np.abs(rate(turned(0.5), (True, False))).max() == pytest.approx(LegGyro.SHARE * LegGyro.LIMIT)


def test_with_no_switch_closed_the_lower_foot_counts():
    lifted = LEGS.copy()
    lifted[8] += 0.5                                             # the right knee bent: that foot is up
    lifted[7] -= 0.25
    feet = [S[:3, 3] @ S[:3, 2] for S in sole_frames(ARM, lifted)]
    assert feet[1] > feet[0] + 0.005
    on, up = lifted.copy(), lifted.copy()
    on[4] += STEP
    up[9] += STEP
    for feet in (None, (False, False)):
        assert np.linalg.norm(rate(on, feet, lifted)) > 0.05 and not rate(up, feet, lifted).any()


def standing(tmp_path, size=1.0):
    """A controller under the policy, on both feet; imu["g"]: what the accelerometer reads, in g."""
    n, imu = [0], {"g": size, "dead": False}

    def read():
        n[0] += 1
        return np.zeros(6) if imu["dead"] else np.r_[0.01 * math.sin(n[0]), 0, 0, imu["g"] * up]
    c, port, _ = controller(tmp_path, read)
    up = gravity(c.arm, HUB[:10])
    c.feet, clock = (lambda: (True, True)), [0.0]

    def run(cycles):
        for _ in range(cycles):
            step = c.cycle(now=clock[0])
            clock[0] += config.LOOP_S
        return step
    return c, port, imu, run


def test_the_soles_are_read_anew_in_every_walk(tmp_path):
    c, _, _, run = standing(tmp_path)
    run(120)
    assert c.raw is not None
    c.machine.mode = "arm"
    run(2)
    c.machine.mode, c.machine.paused, c.machine.held = "walk", False, False
    c.inject.append(STICK)
    assert run(1).commands[:3] == [0.0, 0.0, 0.0] and c.raw is None


def test_a_stand_that_was_broken_off_is_no_second_of_standing(tmp_path):
    c, _, _, run = standing(tmp_path)
    run(45)                                                      # the legs are still from the 25th cycle on
    assert c.stood_s > 0.2 and c.raw is None
    c.feet = lambda: (True, False)
    run(3)
    c.feet = lambda: (True, True)
    run(45)
    assert c.raw is None
    run(10)
    assert c.raw is not None


@pytest.mark.parametrize("size", [0.5, 1.5])
def test_an_accelerometer_that_does_not_read_gravity_reads_no_soles(tmp_path, size):
    c, _, _, run = standing(tmp_path, size)
    run(200)
    c.inject.append(STICK)
    assert c.raw is None and run(1).commands[:3] == [0.0, 0.0, 0.0]


def test_a_second_death_of_the_imu_does_not_read_the_legs_of_the_first(tmp_path):
    c, _, imu, run = standing(tmp_path)
    run(120)
    c.still.update = lambda *a: False
    seen, real = [], c.leg_gyro.rate
    c.leg_gyro.rate = lambda *a: (seen.append(c.leg_gyro.trunks is None), real(*a))[1]
    for dead in (True, False, True):
        imu["dead"] = dead
        if dead:
            c.machine.paused, c.machine.held, c.machine._policy_stop_s = False, False, 0.0
            seen.clear()
        run(5)
    assert seen[0] and not any(seen[1:]) and len(seen) > 1


def test_held_legs_of_a_new_walk_are_not_read_though_the_last_walk_stood(tmp_path):
    c, _, _, run = standing(tmp_path)
    run(120)
    c.machine.mode = "arm"
    run(2)
    c.machine.mode, c.machine.paused, c.machine.held = "walk", True, True
    run(120)
    assert c.raw is None
