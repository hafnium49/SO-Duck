"""The arm's sag taken out and the pickup's correction (soduck/settle.py), on the simulated bus with gravity."""

import math

import numpy as np
import pytest

from soduck import arm as armlib
from soduck import cli, config, controller, guard, library, settle
from soduck import feetech as ft
from soduck.hwi import HWI
from soduck.simbus import World

SETS, RESTANCE, DATA = library.load()
STUDY = SETS["study"]
ARM = armlib.load_arm()
PREDICTED = cli.saturation_data()


class Run:
    """The controller on the simulated bus, at the study hub, its feet planted, with gravity on the arm."""

    def __init__(self, settled=True, scale=1.15, friction_nm=0.03, leg_sag_deg=None, feet=None):
        self.port, bus = cli.sim_bus({"study": STUDY}, load=False)
        for name, angle in zip(config.ARM, STUDY.hub[10:]):
            self.put(config.ARM_IDS[name], angle)
        for name, angle in zip(config.STUDY_LEGS, STUDY.hub[:10]):
            self.put(config.LEG_IDS[name], angle)
        # As torque_limits.json, which the arm's preparation writes.
        from soduck import armprep
        for joint, i in config.ARM_IDS.items():
            servo, limit = self.port.servos[i], armprep.plan(joint, armprep.torque_limits())[1]["Torque_Limit"]
            servo.set("Torque_Limit", limit)
            servo.set("P_Coefficient", 16)
        self.world = self.port.world = World(armlib.load_arm(), scale, friction_nm)
        for name, degrees in (leg_sag_deg or {}).items():
            servo = self.port.servos[config.LEG_IDS[name]]
            servo.external_nm = lambda s, d=math.radians(degrees): d * 0.661 * max(s.get("P_Coefficient"), 1)
        self.said, self.t = [], 0.0
        arm = armlib.load_arm()
        keeper = settle.Settle.predicted(arm, PREDICTED) if settled else None
        self.c = controller.Controller(HWI(bus=bus), {"study": STUDY}, {}, arm=arm, free=armlib.FreeControl(arm), settle=keeper,
                                       say=self.said.append, feet_tolerance=library.feet_tolerance(DATA))
        self.c.start_checks()

    def put(self, servo_id, angle):
        servo = self.port.servos[servo_id]
        servo.true_position = ft.rad_to_steps(angle)
        servo.set("Present_Position", int(servo.true_position))

    def go(self, *lines, seconds=2.0, until=None):
        self.c.lines.extend(lines)
        for _ in range(round(seconds / config.LOOP_S)):
            self.c.cycle(now=self.t)
            self.port.step(config.LOOP_S)
            self.t += config.LOOP_S
            if until is not None and until():
                return True
        return until is None

    def joints(self):
        return np.array([ft.steps_to_rad(self.port.servos[i].true_position) for i in
                         [config.LEG_IDS[n] for n in config.STUDY_LEGS] + [config.ARM_IDS[n] for n in config.ARM]])

    def miss(self, pose, joints=None):
        """How far the gripper is from where the stored pose has it, seen from each sole (m), the mean of the two."""
        now, out = self.joints() if joints is None else joints, []
        for side in range(2):
            where = []
            for q in (now, pose):
                sole = armlib.sole_frames(ARM, q[:10])[side]
                where.append((np.linalg.inv(sole) @ np.r_[ARM.fk(q[10:])[1][7], 1.0])[:3])
            out.append(float(np.linalg.norm(where[0] - where[1])))
        return np.mean(out)


def test_a_crouch_that_was_asked_for_is_no_fall_and_one_that_was_not_is():
    """Target 27 is reached with the trunk 55 degrees over. The fall watch asks how far the trunk is from where the legs were told to hold it."""
    name = max(STUDY.library, key=lambda n: -settle.up_in_trunk(ARM, STUDY.library[n].postures[-1][:10])[2])
    lean = math.degrees(math.acos(settle.up_in_trunk(ARM, STUDY.library[name].postures[-1][:10])[2]))
    assert lean > controller.FALL_TILT_DEG
    for tips in (False, True):
        run = Run()
        last, read = [settle.up_in_trunk(ARM, run.joints()[:10])], []

        def imu():
            up = settle.up_in_trunk(ARM, run.joints()[:10])
            if tips and run.c.machine.mode == "moving":                  # the whole robot goes over, its legs where they are
                a = math.radians(min(60.0, 20.0 * (run.t - run.began)))
                up = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]]) @ up
            read.append(run.c.fall.tilt_deg() or 0.0)
            gyro, last[0] = np.cross(up, last[0]) / config.LOOP_S, up
            return np.r_[gyro, 9.81 * up] + 1e-6 * np.random.default_rng(round(1000 * run.t)).normal(size=6)
        run.c.imu = imu
        run.go("start", seconds=4.0)
        run.began = run.t
        run.go(f"go {name.removeprefix('hub_to_')}", seconds=25.0)
        assert run.c.machine.mode == ("fallen" if tips else "arm"), run.said
        assert tips or max(read) < 10.0


def test_an_imu_that_comes_back_on_the_way_back_from_a_crouch_is_no_fall():
    run = Run()
    live, last = [True], [settle.up_in_trunk(ARM, run.joints()[:10])]

    def imu():
        up = settle.up_in_trunk(ARM, run.joints()[:10])
        gyro, last[0] = np.cross(up, last[0]) / config.LOOP_S, up
        return np.r_[gyro, 9.81 * up] + 1e-6 * np.random.default_rng(round(1000 * run.t)).normal(size=6) if live[0] else np.zeros(6)
    run.c.imu = imu
    run.go("start", seconds=4.0)
    run.go("go 27", seconds=18.0)
    assert run.c.machine.mode == "arm" and np.allclose(run.c.machine.hold, STUDY.library["hub_to_27"].postures[-1])
    live[0] = False
    run.go(seconds=1.0)
    run.go("park", seconds=9.0)
    live[0] = True
    run.go(seconds=2.0)
    assert run.c.machine.mode in ("moving", "arm", "park"), run.said[-5:]


SAG = {"left_knee": 1.0, "right_knee": 1.0, "left_ankle": -0.6, "right_ankle": -0.6, "left_hip_pitch": 0.8, "right_hip_pitch": -0.8}


def test_gravity_agrees_with_the_torque_tool_and_the_guards_own():
    from tools.torque_limits import static_torques
    for motion in list(STUDY.library.values())[::9]:
        q = motion.postures[-1]
        ARM.set_stance(q[:10])
        here = settle.gravity(ARM, q[10:])
        assert here == pytest.approx(static_torques(ARM, q, 0.0))
        assert abs(here[1]) == pytest.approx(ARM.balance(*ARM.fk(q[10:]))[1])


def test_without_it_the_arm_sags_and_goes_back_from_its_goals_and_with_it_it_does_not_sag():
    arm = armlib.load_arm()
    arm.set_stance(STUDY.hub[:10])
    heavy = max((k for k in STUDY.targets if STUDY.library["hub_to_" + k].jaw_path is None),
                key=lambda k: abs(settle.gravity(arm, STUDY.library["hub_to_" + k].postures[-1][10:])[1]))
    off = {}
    for settled in (False, True):
        run = Run(settled)
        run.go("start", seconds=2)
        run.go(f"go {heavy}", seconds=25, until=lambda: run.c.machine.mode == "arm")
        run.go(seconds=3)
        off[settled] = np.degrees(np.abs(run.joints() - STUDY.library["hub_to_" + heavy].postures[-1]))[10:].max()
        run.go("go " + heavy, seconds=25, until=lambda: run.c.machine.mode == "arm" and run.t > 30)
        run.go(seconds=2)
        back = np.degrees(np.abs(run.joints() - STUDY.hub))[10:].max()
        assert run.c.machine.mode == "arm" and back < (0.5 if settled else 4), run.said
    assert off[True] < 0.4 and off[False] > 4                             # twice the 2 degrees a motion may start from


def test_the_arm_keeps_near_its_checked_path_while_it_moves():
    motion = STUDY.library["hub_to_34"]
    ARM.set_stance(STUDY.hub[:10])
    alone = max(np.degrees(np.abs(1.15 * settle.gravity(ARM, q[10:]) / settle.stiffness(7.4))).max() for q in motion.postures[::20])
    run, off = Run(True), 0.0
    run.go("start", seconds=2)
    run.c.lines.append("go 34")
    for _ in range(1200):
        run.go(seconds=config.LOOP_S)
        off = max(off, math.degrees(np.abs(run.joints()[10:] - run.c.arm_targets).max()))
    assert np.allclose(run.c.machine.hold, motion.postures[-1])
    assert off < 1.5 < 3.0 < alone                                     # gravity alone would take it this far off


@pytest.mark.parametrize("scale, friction", [(1.15, 0.03), (0.85, 0.06)])
def test_the_pickup_is_corrected_for_the_arms_and_the_legs_sag(scale, friction):
    motion = STUDY.library["hub_to_pickup"]
    grasp = settle.rests(motion)[-1]                                   # the last rest before the jaw closes
    run = Run(True, scale, friction, SAG)
    run.go("start", seconds=2)
    run.c.lines.append("go pickup")
    player = run.c.machine.player
    assert run.go(seconds=80, until=lambda: player.motion is motion and player.t > grasp + config.LOOP_S), run.said[-5:]
    held = run.miss(motion.at(grasp))
    # What the arm would miss by without it: the legs' sag and gravity's on the arm, at the same place.
    ARM.set_stance(run.joints()[:10])
    q = motion.at(grasp)[10:]
    sagged = np.r_[run.joints()[:10], q + scale * settle.gravity(ARM, q, motion.jaw_at(grasp)) / settle.stiffness(7.4)]
    alone = run.miss(motion.at(grasp), sagged)
    assert held < 0.0035 and alone > 3 * held and alone > 0.012, (held, alone)
    assert sum(s.startswith("pickup corrected by") for s in run.said) == len(settle.rests(motion))
    check, q = armlib.load_arm(), run.joints()[10:]                    # where it truly stands passes the guard
    check.set_stance(run.joints()[:10])
    check.low, check.high = run.c.correction.arm.low, run.c.correction.arm.high
    assert check.check(q, motion.jaw_at(grasp), *check.fk(q, motion.jaw_at(grasp)), clearance=0.004)[0]
    assert run.go(seconds=60, until=lambda: run.c.machine.mode == "arm")
    run.go(seconds=1)
    assert run.miss(motion.postures[-1]) < 0.004
    run.go("go pickup", seconds=1)
    assert run.go(seconds=80, until=lambda: run.c.machine.mode == "arm" and np.abs(run.c.machine.hold - STUDY.hub).max() < 1e-6), run.said[-6:]
    run.go(seconds=2)
    assert not run.c.correction.active and not run.c.shift.any()
    assert np.degrees(np.abs(run.joints() - STUDY.hub))[10:].max() < 0.6
    assert not any(s.startswith("servo") for s in run.said), run.said


def test_legs_further_off_than_any_sag_stop_the_pickup():
    run = Run(True)
    run.go("start", seconds=2)
    run.go("go pickup", seconds=2)
    for i in (21, 11):                                                 # both hip rolls slip while the arm is on its way
        run.port.servos[i].external_nm = lambda s: math.radians(7.0) * 0.661 * s.get("P_Coefficient")
    assert run.go(seconds=70, until=lambda: any(s.startswith("pickup stopped, not corrected") for s in run.said)), run.said
    run.go(seconds=1)
    assert run.c.machine.mode == "arm" and not run.c.correction.active
    jaw = run.port.servos[46].true_position
    run.go(seconds=1)
    assert run.port.servos[46].true_position == jaw


def test_a_correction_the_guard_refuses_is_not_taken():
    run = Run(True, leg_sag_deg=SAG)
    run.go("start", seconds=2)
    run.c.lines.append("go pickup")
    run.c.correction.arm.check = lambda *a, **k: (False, ["floor"])
    assert run.go(seconds=70, until=lambda: "pickup stopped, not corrected: the guard refuses it: floor" in run.said), run.said
    run.go(seconds=0.5)
    assert run.c.machine.mode == "arm" and not run.c.correction.active


def test_free_control_waits_until_the_correction_is_out():
    motion = STUDY.library["hub_to_pickup"]
    run = Run(True, leg_sag_deg=SAG)
    run.go("start", seconds=2)
    run.c.lines.append("go pickup")
    assert run.go(seconds=90, until=lambda: run.c.machine.mode == "arm" and run.t > 20), run.said
    assert np.allclose(run.c.machine.hold, motion.postures[-1]) and run.c.correction.active
    run.go("free", seconds=0.1)
    assert run.c.machine.arm_mode == "stored"
    assert "the pickup's correction is in the arm: back to the hub before free control (A)" in run.said


def test_an_arm_that_is_held_back_is_stopped_not_pushed():
    run = Run(True)
    run.go("start", seconds=2)
    elbow = run.port.servos[42]
    run.go("go 34", seconds=25, until=lambda: run.c.machine.mode == "arm")
    run.go(seconds=1)
    here = elbow.true_position
    step = elbow.step

    def stuck(dt):                                                     # a hand holds the forearm 3 degrees off
        step(dt)
        elbow.true_position = here + 34
        elbow.set("Present_Position", round(elbow.true_position))

    elbow.step = stuck
    assert run.go(seconds=5, until=lambda: "servo 42: held back from its target" in run.said), run.said
    assert np.abs(run.c.settle.trim).max() == 0


def test_nothing_is_added_in_walk():
    keeper = settle.Settle.predicted(ARM, PREDICTED)
    q = STUDY.library["hub_to_34"].postures[-1][10:]
    for _ in range(100):
        goals = keeper.goals(q, q - 0.05)
    assert np.abs(goals - q).max() > math.radians(2)
    for _ in range(100):
        goals = keeper.goals(q, q - 0.05, on=False)
    assert np.allclose(goals, q)


def test_the_bias_grows_smoothly_and_stays_bounded():
    keeper = settle.Settle.predicted(ARM, PREDICTED)
    q = STUDY.library["hub_to_34"].postures[-1][10:]
    last = keeper.goals(q, q)                                          # the weight is taken up at once
    assert last == pytest.approx(q - settle.gravity(keeper.arm, q) / settle.stiffness(7.4))
    for _ in range(500):
        goals = keeper.goals(q, q + 0.3)
        assert np.abs(goals - last).max() <= settle.SLEW * config.LOOP_S + 1e-12
        last = goals
    assert (np.abs(keeper.trim) <= keeper.bounds + 1e-12).all() and keeper.held_back(q, q + 0.3)
    assert not keeper.held_back(q, q + 0.01)


def test_solve_puts_the_gripper_back_seen_from_the_soles():
    fix = settle.Correction(ARM)
    pose = STUDY.library["hub_to_pickup"].postures[-1]
    legs = pose[:10].copy()
    legs[[3, 8]] += math.radians(1.5)
    legs[[2, 7]] += np.radians([1.0, -1.0])
    q, moved = fix.solve(pose[10:], pose[:10], legs)
    assert moved > 0.004
    for side in range(2):
        a, b = armlib.sole_frames(ARM, pose[:10])[side], armlib.sole_frames(ARM, legs)[side]
        want = np.linalg.inv(a) @ np.r_[ARM.fk(pose[10:])[1][7], 1.0]
        got = np.linalg.inv(b) @ np.r_[ARM.fk(q)[1][7], 1.0]
        assert np.linalg.norm(want - got) < 0.001
    same, zero = fix.solve(pose[10:], pose[:10], pose[:10])
    assert zero < 1e-9 and np.allclose(same, pose[10:])


def test_the_pickups_rests_are_with_the_legs_in_place_and_the_jaw_open():
    motion = STUDY.library["hub_to_pickup"]
    times = settle.rests(motion)
    assert len(times) == 4 and all(np.allclose(motion.at(t)[:10], motion.postures[-1, :10], atol=1e-3) for t in times)
    assert all(motion.jaw_at(t) > math.radians(50) for t in times[1:])
    assert settle.rests(motion.way_back()) == [] and settle.rests(STUDY.library["hub_to_34"]) == []
    assert guard.G > 0


# ------------------------------------------------------------------ the held legs
def held(error, seconds=6.0, legs=None, target=None):
    """Ten legs on springs: each reads its goal and `error(goal - reading's own part)`. Returns the trim and the last reading."""
    target = STUDY.hub[:10] if target is None else target
    legs = legs or settle.Legs(armlib.load_arm())
    now = target + error
    for _ in range(round(seconds / config.LOOP_S)):
        now = legs.goals(target, now) + error
    return legs, now


def test_the_worlds_up_is_the_guards_own():
    arm, moved = armlib.load_arm(), armlib.load_arm()
    for q in (STUDY.hub, SETS["walking"].hub, STUDY.library["hub_to_66"].postures[-1]):
        arm.set_stance(q[:10])
        assert np.allclose(settle.up_in_trunk(moved, q[:10]), arm.up)


def test_a_leg_sag_that_planted_soles_allow_is_taken_out():
    legs = settle.Legs(armlib.load_arm())
    free = legs.planted(STUDY.hub[:10])
    assert np.linalg.matrix_rank(free, 1e-6) == 4 and np.allclose(free @ free, free)
    sag = free @ np.radians(np.array([0, 0, 3, 3, -3, 0, 0, -3, 3, -3.0]))
    assert np.degrees(np.abs(sag)).max() > 1
    _, now = held(sag)
    assert np.degrees(np.abs(now - STUDY.hub[:10])).max() < 0.05


def test_one_leg_against_the_other_stays_soft():
    """Zeros a degree off in opposite directions: brought to nought they would lift a sole's edge (every reach tipped over)."""
    legs = settle.Legs(armlib.load_arm())
    against = (np.eye(10) - legs.planted(STUDY.hub[:10])) @ np.radians([0, 0, 0, 0, 1.0, 0, 0, 0, 0, -1.0])
    legs, now = held(against, seconds=20.0)
    assert np.allclose(now - STUDY.hub[:10], against / (1 + settle.STIFFER), atol=1e-4)
    assert np.allclose(legs.trim, -against * settle.STIFFER / (1 + settle.STIFFER), atol=1e-4)


def test_the_leg_trim_has_a_bound_and_nothing_jumps_when_the_legs_are_taken_over():
    legs, _ = held(np.full(10, math.radians(40)))
    assert np.abs(legs.trim).max() <= settle.LEG_BOUND + 1e-12
    legs = settle.Legs(armlib.load_arm())
    present = STUDY.hub[:10]
    goals = present + legs.planted(present) @ np.full(10, math.radians(2.0))
    legs.take_over(goals, present)
    assert np.allclose(legs.goals(present, present), goals, atol=1e-9)
    legs.take_over(None, present)
    assert not legs.trim.any()


def test_the_program_takes_the_legs_sag_out_once_they_are_stiff_and_not_after_a_fall():
    run = Run(leg_sag_deg=SAG)
    run.go("start", seconds=0.5)
    assert not run.c.legs.trim.any()                                    # still soft: P 2
    run.go(seconds=5)
    off = run.c.legs.planted(STUDY.hub[:10]) @ (run.joints()[:10] - STUDY.hub[:10])
    assert np.degrees(np.abs(off)).max() < 0.15 and np.degrees(np.abs(run.c.legs.trim)).max() > 0.5
    run.c.machine.mode = "fallen"
    run.go(seconds=0.1)
    sent = np.array([run.c.hwi.goals[n] for n in config.STUDY_LEGS])
    assert np.allclose(sent, run.c.machine.hold[:10])
