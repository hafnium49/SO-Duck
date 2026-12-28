"""The arm's sag taken out and the pickup's correction (soduck/settle.py), on the simulated bus with gravity."""

import math

import numpy as np
import pytest

from soduck import arm as armlib
from soduck import cli, config, controller, guard, library, modes, policy, settle
from soduck import feetech as ft
from soduck import gamepad as gp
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


def test_a_stop_typed_while_the_imu_is_silent_gives_its_time_too():
    """The controller stops everything itself then; the person's stop still counts as one."""
    run, silent = Run(), [False]
    still, noise = np.r_[np.zeros(3), settle.up_in_trunk(ARM, STUDY.hub[:10]) * 9.81], np.random.default_rng(1)
    run.c.imu = lambda: None if silent[0] else still + noise.normal(0, 0.003, 6)      # readings that never change count as a fault
    run.go("start", seconds=0.2)
    run.go("stored", "go 13", seconds=4)
    run.go("stop", seconds=14)                                       # at rest part way, and the time that this stop gave is over
    assert run.c.machine.mode == "arm"
    for servo in run.port.servos.values():
        servo.set("Present_Voltage", 64)
    silent[0] = True
    run.go(seconds=1.2)
    run.go("stop", seconds=0.8)
    silent[0] = False
    run.go(seconds=8.5)
    assert run.c.battery.level == "critical" and run.c.machine.mode == "arm"
    run.go(seconds=2)
    assert run.c.machine.mode == "moving"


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
        run.go(f"go {heavy}", seconds=40, until=lambda: run.c.machine.mode == "arm")
        run.go(seconds=3)
        off[settled] = np.degrees(np.abs(run.joints() - STUDY.library["hub_to_" + heavy].postures[-1]))[10:].max()
        run.go("go " + heavy, seconds=40, until=lambda: run.c.machine.mode == "arm" and run.t > 40)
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


@pytest.mark.parametrize("scale, friction, gears", [(1.15, 0.03, 0.0), (0.85, 0.06, 0.0), (1.15, 0.0, 1.0), (0.85, 0.0, 1.5)])
def test_the_pickup_is_corrected_for_the_arms_and_the_legs_sag(scale, friction, gears):
    """gears: times a real servo's friction, which grows with its load."""
    from soduck.simbus import DUTY_LOAD
    from soduck.stage_arm import friction_nm
    motion = STUDY.library["hub_to_pickup"]
    grasp = settle.rests(motion)[-1]                                   # the last rest before the jaw closes
    run = Run(True, scale, friction, SAG)
    if gears:
        run.world.gears, run.world.load_scale = lambda load: gears * friction_nm(load), DUTY_LOAD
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
    def slip(servo, step):
        def stepped(dt):
            step(dt)
            servo.true_position = servo.get("Goal_Position") + ft.rad_to_steps(math.radians(9.0)) - ft.rad_to_steps(0.0)
            servo.set("Present_Position", round(servo.true_position))
        return stepped
    for i in (21, 11):                                                 # both hip rolls slip while the arm is on its way: less than what stops a reach
        run.port.servos[i].step = slip(run.port.servos[i], run.port.servos[i].step)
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


@pytest.mark.parametrize("line", ["free", "move 0 0 30 25"])
def test_a_typed_line_starts_free_control_only_where_the_gamepad_may(line):
    run = Run(True)
    run.c.machine.free = armlib.FreeControl(ARM)
    run.go("start", seconds=2)
    run.go("go 13", seconds=30, until=lambda: run.c.machine.mode == "arm" and run.t > 5)
    there = STUDY.library["hub_to_13"].postures[-1]
    assert run.c.machine.arm_mode == "stored" and np.allclose(run.c.machine.hold, there), run.said
    run.go(line, seconds=1)
    said = "the trunk leans too far for free control: back to the hub first (A)"
    assert run.said.count(said) == 1 and run.c.machine.arm_mode == "stored" and np.allclose(run.c.machine.hold, there), run.said
    run.go("stored", seconds=0.1)
    run.go("go 13", seconds=30, until=lambda: run.c.machine.mode == "arm" and np.allclose(run.c.machine.hold, STUDY.hub))
    run.go(line, seconds=1)                                            # at the hub it does what it says
    assert run.c.machine.arm_mode == "free" and run.said.count(said) == 1, run.said
    assert (line == "free") == np.allclose(run.c.machine.hold, STUDY.hub)


def test_a_typed_line_starts_no_free_control_while_the_arm_moves():
    """The pickup's correction, say, comes in only on the way: free control would jog on with it, unknown to its guard."""
    run = Run(True)
    run.go("start", seconds=2)
    run.go("go pickup", seconds=3)
    assert run.c.machine.mode == "moving"
    for line in ("free", "move 0 0 30 25"):
        run.go(line, seconds=0.1)
        assert run.said[-1] == "free control waits until the arm is at rest: press B, or wait, then again"
    assert run.c.machine.mode == "moving" and run.c.machine.arm_mode == "stored" and not run.c.repeat


def test_a_typed_jog_does_not_wait_for_a_motion_and_then_start_by_itself():
    """Free control is the mode after every start, so a jog typed while the arm comes off its pad was kept, and ran on its arrival."""
    run = Run(True)
    run.go("start", seconds=2)
    run.go("park", seconds=20)
    assert run.c.machine.mode == "park" and run.c.machine.arm_mode == "free"
    run.go("unpark", seconds=1)
    assert run.c.machine.mode == "moving"
    run.go("move 0 0 -30 500", seconds=0.1)
    assert "free control waits until the arm is at rest: press B, or wait, then again" in run.said and not run.c.repeat
    run.go(seconds=20)
    assert run.c.machine.mode == "arm" and np.allclose(run.c.machine.hold, run.c.machine.hub)


@pytest.mark.parametrize("ends", ["stop", "a watch", "the link", "stored", "park"])
def test_a_typed_jog_ends_with_whatever_ends_the_jog(ends):
    """It went on after B, a trip and a park for as long as it was typed for: an arm that something held was pushed again every second."""
    run = Run()
    m = run.c.machine
    run.go("start", seconds=3.0)
    began = m.hold.copy()
    run.go("move 0 30 0 1500", seconds=1.0)
    assert m.arm_mode == "free" and np.abs(m.hold - began).max() > math.radians(3)
    if ends == "a watch":
        run.c.inject.append(gp.Intent("stop", why="watch"))
    elif ends == "the link":
        real = run.c._gamepad
        run.c._gamepad = lambda t: (*real(t)[:2], True)
        run.go(seconds=0.5)
        run.c._gamepad = real
    elif ends == "stored":
        run.c.inject.append(gp.Intent("arm_mode", "stored"))
    else:
        run.go(ends, seconds=0.1)
    if ends == "park":
        assert run.go(seconds=25.0, until=lambda: m.mode == "park"), run.said
        run.go("unpark", seconds=20.0, until=lambda: m.mode == "arm")
    run.go(seconds=1.0)
    stands = m.hold.copy()
    if ends == "stored":
        run.go("free", seconds=0.1)
    run.go(seconds=3.0)
    assert m.mode == "arm" and np.allclose(m.hold, stands), run.said[-5:]


@pytest.mark.parametrize("line", ["stored", "go 13"])
def test_a_line_typed_in_the_middle_of_a_jog_lets_the_arm_brake(line):
    """It stopped the goal within one cycle, where RB on the gamepad brakes."""
    run = Run()
    m = run.c.machine
    run.go("start", seconds=3.0)
    run.go("move 0 30 0 1500", seconds=1.0)
    assert m.free.moving
    goals = []
    for k in range(100):
        if k == 5:
            run.c.lines.append(line)
        run.go(seconds=0.02)
        goals.append(m._goal.copy())
    faster = np.abs(np.diff(goals, n=2, axis=0)).max() / 0.02 ** 2
    assert faster <= math.radians(60.0) * 1.01, math.degrees(faster)
    assert m.mode == "arm" and m.arm_mode == "stored" and not run.c.repeat, run.said[-5:]
    assert ("the arm still moves: press B, or wait, then again" in run.said) == (line == "go 13")


def test_a_typed_jog_that_a_low_battery_refuses_does_not_start_later():
    """It ran by itself, 40 degrees, as soon as the pack read a tenth of a volt more."""
    run = Run()
    m = run.c.machine
    run.go("start", seconds=3.0)

    def pack(count):
        for s in run.port.servos.values():
            s.set("Present_Voltage", count)
    pack(69)
    run.go(seconds=5.0)
    stands = m.hold.copy()
    run.go("move 0 30 0 800", seconds=1.0)
    assert "battery low: no new reach" in run.said, run.said[-5:]
    pack(74)
    run.go(seconds=7.0)
    assert np.allclose(m.hold, stands) and not run.c.repeat


def test_a_typed_jog_does_not_go_on_when_stage_2s_supply_comes_back():
    """After "the arm holds and nothing starts" it did, by itself, 24 degrees."""
    run = Run()
    m = run.c.machine
    run.go("start", seconds=3.0)
    real = run.c._status

    def status(*args):
        made = real(*args)
        made.fixture = "study"
        return made
    run.c._status = status

    def supply(count):
        for s in run.port.servos.values():
            s.set("Present_Voltage", count)
    supply(75)
    run.go("move 0 30 0 1500", seconds=1.0)
    assert m.jogging
    supply(65)
    run.go(seconds=5.0)
    assert any(t.startswith("supply below") for t in run.said), run.said[-5:]
    supply(75)
    stands = m.hold.copy()
    run.go(seconds=4.0)
    assert np.allclose(m.hold, stands) and not run.c.repeat


def test_a_typed_jog_does_not_wait_for_a_stick_to_come_back():
    """After B a stick off its centre holds every jog back. A typed one ran when the stick was let go."""
    run = Run()
    m = run.c.machine
    run.go("start", seconds=3.0)
    real, centred = run.c._status, [False]

    def status(*args):
        made = real(*args)
        made.sticks_centred = made.hands_off = centred[0]
        return made
    run.c._status = status
    run.c.inject.append(gp.Intent("stop"))
    run.go(seconds=0.1)
    stands = m.hold.copy()
    run.go("move 0 30 0 800", seconds=1.0)
    centred[0] = True
    run.go(seconds=3.0)
    assert np.allclose(m.hold, stands) and "a stick is off its centre: the jog is dropped" in run.said, run.said[-5:]


def test_a_jog_typed_where_none_goes_is_not_kept_for_later():
    run = Run()
    m = run.c.machine
    run.go("start", seconds=3.0)
    assert run.go("park", seconds=25.0, until=lambda: m.mode == "park"), run.said
    run.go("move 0 30 0 5000", seconds=0.5)
    assert any("a jog goes only in Arm" in t for t in run.said[-2:]), run.said[-3:]
    assert run.go("unpark", seconds=25.0, until=lambda: m.mode == "arm")
    stands = m.hold.copy()
    run.go(seconds=2.0)
    assert np.allclose(m.hold, stands)


def test_a_typed_line_starts_no_free_control_while_a_motion_waits_for_the_jaw():
    run = Run(True)
    run.go("start", seconds=2)
    run.go("jaw open", seconds=3)
    run.go("go 13", seconds=0.06)
    assert run.c.machine.mode == "arm" and run.c.machine.pending is not None
    run.go("free", seconds=0.04)
    assert "free control waits until the arm is at rest: press B, or wait, then again" in run.said
    assert run.c.machine.arm_mode == "stored" and run.c.machine.pending is not None


def test_a_typed_jog_does_not_wait_behind_a_park_that_waits_for_the_jaw():
    run = Run(True)
    m = run.c.machine
    run.go("start", seconds=2)
    run.go("jaw open", seconds=3)
    run.go("park", seconds=0.06)
    assert m.mode == "arm" and m.parking and m.pending is None
    run.go("move 0 30 0 500", seconds=0.04)
    assert "free control waits until the arm is at rest: press B, or wait, then again" in run.said and not run.c.repeat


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


@pytest.mark.parametrize("stiff", [1.0, 1.5])
def test_the_arm_comes_down_to_its_pad_through_the_gears_friction_and_leaves_it_again(stiff):
    """Up to half of a load rests on a real servo's gears. Without a trim there the elbow stayed up to three degrees above the pad, and from
    more than two no motion starts: the arm could not be fetched back."""
    from soduck.simbus import DUTY_LOAD
    from soduck.stage_arm import friction_nm
    run = Run(scale=1.05)
    run.world.gears, run.world.load_scale = lambda load: stiff * friction_nm(load), DUTY_LOAD
    run.go("start", seconds=2.0)
    for _ in range(2):
        assert run.go("park", seconds=30.0, until=lambda: run.c.machine.mode == "park"), run.said
        run.go(seconds=3.0)
        off = np.degrees(np.abs(run.joints() - run.c.machine.park)[10:])
        assert off.max() < 1.3, off
        assert run.go("unpark", seconds=30.0, until=lambda: run.c.machine.mode == "arm"), run.said


def parked_on(run, off_deg):
    """The run parked, with something under the arm that keeps these joints so far off. Returns how to take it away."""
    run.go("start", seconds=2.0)
    assert run.go("park", seconds=30.0, until=lambda: run.c.machine.mode == "park"), run.said
    freed = []
    for joint, degrees in off_deg.items():
        servo = run.port.servos[config.ARM_IDS[joint]]
        step = servo.step
        at = ft.rad_to_steps(run.c.machine.park[10 + config.ARM.index(joint)] + math.radians(degrees))

        def held(dt, servo=servo, step=step, at=at):
            step(dt)
            servo.true_position = at
            servo.set("Present_Position", int(at))
        servo.step = held
        freed.append((servo, step))
    return lambda: [setattr(servo, "step", step) for servo, step in freed]


def test_what_lies_under_the_parked_arm_is_not_pressed():
    run = Run(scale=1.0)
    parked_on(run, {"shoulder_pitch": 1.8, "wrist_flex": -1.6})
    landed = run.c.settle.trim.copy()
    pushed = []
    for _ in range(10):
        run.go(seconds=1.0)
        pushed.append(np.abs(run.c.settle.trim - landed).max())
    assert 0 < max(pushed) <= settle.PAD_PUSH + 1e-9 and max(pushed[4:]) == 0 and run.c.machine.mode == "park", np.degrees(pushed)


def test_the_arm_leaves_its_pad_with_the_trim_it_came_with():
    """What the pad's trim had wound up for a thing under the arm took it 55 mm below its checked path as it left, in place of 24."""
    lowest = []
    for off in ({}, {"shoulder_pitch": 1.5, "forearm_pitch": 1.5}):
        run = Run(scale=1.05)
        free = parked_on(run, off)
        run.go(seconds=2.5)                                          # while it still pushes
        free()
        run.c.lines.append("unpark")
        low = 0.0
        while run.c.machine.mode != "arm" and run.t < 60:
            run.go(seconds=config.LOOP_S)
            if run.c.arm_targets is not None and run.c.machine.mode == "moving":
                low = min(low, ARM.fk(run.joints()[10:])[1][7][2] - ARM.fk(run.c.arm_targets)[1][7][2])
        assert run.c.machine.mode == "arm", run.said
        lowest.append(low)
    assert lowest[1] > lowest[0] - 0.005, lowest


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
    keeper.still_s = 0.5 * settle.STILL_S
    assert not keeper.held_back(q, q + 0.3)                  # an arm that has just come has had no time to settle


def test_the_pickups_correction_ends_half_a_degree_before_each_joints_own_end():
    fix = settle.Correction(ARM)
    ends = {j: list(config.ARM_RANGES_DEG[j]) for j in config.ARM}
    ends["shoulder_yaw"], ends["shoulder_pitch"][1] = [-105.0, 104.5], 98.75        # hollow/BUILD.md's, tighter than the servo's
    assert np.degrees(fix.arm.low) == pytest.approx([ends[j][0] + 0.5 for j in config.ARM])
    assert np.degrees(fix.arm.high) == pytest.approx([ends[j][1] - 0.5 for j in config.ARM])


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


def test_solve_says_so_where_no_posture_puts_the_gripper_back(monkeypatch):
    """Joints at their ends bring it near at best. An answer is held against where the gripper then is, 1.5 mm and 4 degrees off at most."""
    fix, rng, seen = settle.Correction(ARM), np.random.default_rng(4), []
    pose = STUDY.library["hub_to_pickup"].postures[-1]
    for degrees in (2.0, 6.0, 12.0, 20.0) * 6:
        legs = pose[:10] + np.radians(rng.uniform(-degrees, degrees, 10))
        q, moved = fix.solve(pose[10:], pose[:10], legs)
        seen.append(q is None)
        if q is None:
            assert moved is None
            continue
        places = [now @ np.linalg.inv(stored) @ np.r_[ARM.fk(pose[10:])[1][7], 1.0]
                  for stored, now in zip(armlib.sole_frames(ARM, pose[:10]), armlib.sole_frames(ARM, legs))]
        assert np.linalg.norm(ARM.fk(q)[1][7] - np.mean(places, axis=0)[:3]) <= settle.POINT_LEFT + 1e-9
    assert any(seen) and not all(seen)
    turned = pose[:10] + np.radians(np.random.default_rng(1).uniform(-10.0, 10.0, 10))       # there, but turned too far
    assert fix.solve(pose[10:], pose[:10], turned) == (None, None)
    monkeypatch.setattr(settle, "TURN_LEFT", math.inf)
    assert fix.solve(pose[10:], pose[:10], turned)[0] is not None


def test_a_correction_that_swings_a_joint_far_is_refused_though_the_gripper_hardly_moves(monkeypatch):
    fix, motion = settle.Correction(ARM), STUDY.library["hub_to_pickup"]
    t = settle.rests(motion)[-1]
    there = np.r_[motion.at(t), 1.0]
    far = motion.at(t)[10:] + np.r_[np.zeros(5), settle.SHIFT_MAX + 1e-3]
    monkeypatch.setattr(fix, "solve", lambda *a: (far, 0.0))
    told = [fix.at_rest(motion, t, there, settled=True) for _ in range(15)]
    assert told[-1][0] == "stop" and "more than sag explains" in told[-1][1] and fix.wanted is None and not fix.applied.any()


def test_a_correction_that_never_repeats_itself_is_taken_after_three_rounds(monkeypatch):
    fix, motion, asked = settle.Correction(ARM), STUDY.library["hub_to_pickup"], []
    t = settle.rests(motion)[-1]
    there = np.r_[motion.at(t), 1.0]

    def solve(*_):
        asked.append(1)
        return motion.at(t)[10:] + np.r_[np.zeros(5), math.radians(0.6) * (-1) ** len(asked)], 0.001
    monkeypatch.setattr(fix, "solve", solve)
    monkeypatch.setattr(fix, "_path", lambda *a: [])                          # the guard's part has its own test
    told = "wait"
    for _ in range(round(settle.TIMEOUT_S / config.LOOP_S)):
        told, detail = fix.at_rest(motion, t, there, settled=True)
        if told != "wait":
            break
    assert (told, len(asked)) == ("go", 4), detail


def test_legs_a_degree_off_leave_the_correction_room():
    """The stored pickup comes within 0.2 % of the shoulder's load limit and 0.3 degrees of a joint's end. With legs held by their gears
    0.3 degrees off, a third of all corrections were refused for the one or the other, and the pickup stopped."""
    fix, motion = settle.Correction(ARM), STUDY.library["hub_to_pickup"]
    pose, rng = motion.at(settle.rests(motion)[-1]), np.random.default_rng(1)

    def feet(legs):
        a, b = armlib.sole_frames(ARM, legs)
        between = np.linalg.inv(a) @ b
        return np.r_[between[:3, 3] / 0.1, guard.matrix_to_rotvec(between[:3, :3])]
    turn = np.array([(feet(pose[:10] + 1e-5 * e) - feet(pose[:10])) / 1e-5 for e in np.eye(10)]).T
    standing = np.eye(10) - np.linalg.pinv(turn) @ turn          # what the legs can give way while both feet stand
    for degrees in (0.3, 0.3, 0.3, 0.6, 0.6, 0.6, 1.0, 1.0, 1.0, 1.0):
        off = np.radians(standing @ rng.uniform(-degrees, degrees, 10) + rng.uniform(-0.2, 0.2, 10))
        q, _ = fix.solve(pose[10:], pose[:10], pose[:10] + off)
        assert q is not None and np.abs(q - pose[10:]).max() <= settle.SHIFT_MAX + 1e-9, degrees
        fix.crouch, refused = pose[:10].copy(), set()
        for legs, arm, jaw in fix._path(motion, q - pose[10:], off)[::4]:
            fix.arm.set_stance(legs)
            refused |= set(fix.arm.check(arm, jaw, *fix.arm.fk(arm, jaw), clearance=settle.CLEARANCE)[1])
        assert not refused, (degrees, refused)
        fix.applied = q - pose[10:]                              # and what is sent is what was looked at
        for row in motion.postures[::40]:
            sent = row[10:] + fix.weight(row[None, :10])[0] * (q - pose[10:])
            assert np.allclose(row[10:] + fix.shift(row), np.clip(sent, np.minimum(fix.arm.low, row[10:]), np.maximum(fix.arm.high, row[10:])))
            fix.crouch, fix.applied = pose[:10].copy(), q - pose[10:]


def test_legs_that_do_not_keep_still_end_the_pickup():
    """After three rounds it said "go", with the gripper up to 8 mm from where the last answer had it."""
    fix, motion, looks = settle.Correction(ARM), STUDY.library["hub_to_pickup"], []
    t = settle.rests(motion)[-1]
    fix._path = lambda *a: []
    sway = np.zeros(10)
    sway[[3, 8]] = math.radians(0.7)
    for _ in range(round(settle.TIMEOUT_S / config.LOOP_S)):
        rounds = fix.rounds
        told, detail = fix.at_rest(motion, t, np.r_[motion.at(t)[:10] + sway * (-1) ** rounds, motion.at(t)[10:], 1.0], settled=True)
        looks.append(rounds)
        if told != "wait":
            break
    assert told == "stop" and "do not keep still" in detail and max(looks) == 3, (told, detail)


def test_a_pickup_stopped_in_the_guards_look_begins_anew():
    """What was still to be looked at, and the correction it was for, waited for the next pickup."""
    fix, motion = settle.Correction(ARM), STUDY.library["hub_to_pickup"]
    t = settle.rests(motion)[-1]
    legs = motion.at(t)[:10].copy()
    legs[[3, 8]] += math.radians(1.0)
    while not fix.queue:
        assert fix.at_rest(motion, t, np.r_[legs, motion.at(t)[10:], 1.0], settled=True)[0] == "wait"
    assert fix.wanted is not None and not fix.active
    fix.shift(motion.postures[0])                                             # back at the hub
    assert fix.queue is None and fix.wanted is None and fix.waited_s == 0.0


def test_the_guards_look_at_the_way_does_not_use_up_the_corrections_time(monkeypatch):
    """270 postures, one a cycle, each round. With readings that tremble a second round comes as a rule, and a sound robot's first pickup
    ended in "the arm did not settle on it"."""
    fix, motion, asked = settle.Correction(ARM), STUDY.library["hub_to_pickup"], []
    t = settle.rests(motion)[-1]
    there = np.r_[motion.at(t), 1.0]

    def solve(*_):
        asked.append(1)
        return motion.at(t)[10:] + np.r_[np.zeros(5), math.radians(0.6) * (-1) ** len(asked)], 0.001
    monkeypatch.setattr(fix, "solve", solve)
    monkeypatch.setattr(fix, "_path", lambda *a: [(motion.at(t)[:10], motion.at(t)[10:], 0.0)] * 270)
    monkeypatch.setattr(fix.arm, "check", lambda *a, **k: (True, []))
    told, cycles = "wait", 0
    while told == "wait":
        told, detail = fix.at_rest(motion, t, there, settled=True)
        cycles += 1
    assert (told, len(asked)) == ("go", 4) and cycles * config.LOOP_S > settle.TIMEOUT_S, detail


def test_the_pickups_correction_waits_for_an_arm_that_has_settled():
    fix, motion = settle.Correction(ARM), STUDY.library["hub_to_pickup"]
    t = settle.rests(motion)[-1]
    there = np.r_[motion.at(t), 1.0]
    for _ in range(40):
        assert fix.at_rest(motion, t, there, settled=False) == ("wait", None) and fix.legs == []
    for _ in range(14):
        assert fix.at_rest(motion, t, there, settled=True) == ("wait", None)
    assert fix.at_rest(motion, t, None, settled=True) == ("wait", None) and fix.legs == []      # a reading that is missing begins it anew
    told = [fix.at_rest(motion, t, there, settled=True)[0] for _ in range(15)]
    assert told == ["wait"] * 14 + ["go"]


@pytest.mark.parametrize("fault, why", [("no posture", "the arm cannot reach it"), ("no rest", "the arm did not settle"), ("no rest on it", "the arm did not settle on it")])
def test_a_correction_that_does_not_come_about_says_why_and_begins_anew(monkeypatch, fault, why):
    fix, motion = settle.Correction(ARM), STUDY.library["hub_to_pickup"]
    t = settle.rests(motion)[-1]
    there, told = np.r_[motion.at(t), 1.0], "wait"
    shift = np.r_[np.zeros(5), math.radians(1.0)]
    monkeypatch.setattr(fix, "solve", lambda *a: (None, None) if fault == "no posture" else (motion.at(t)[10:] + shift, 0.001))
    monkeypatch.setattr(fix, "_path", lambda *a: [])
    if fault == "no rest on it":
        monkeypatch.setattr(settle, "MAX_SPEED", 1e-3)                        # it is still on its way there when the time is over
    for n in range(round(settle.TIMEOUT_S / config.LOOP_S) + 2):
        told, detail = fix.at_rest(motion, t, there, settled=fault != "no rest")
        if told != "wait":
            break
    assert (told, detail) == ("stop", why) and fix.wanted is None and fix.waited_s == 0.0, (n, told, detail)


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


def test_a_knee_that_stays_at_its_end_is_not_run_ahead_of_as_it_straightens_up():
    """The policy stands with a knee pressed against its end, and there it reads the same for a while as its goal goes on. Two of 50 simulated robots fell."""
    def ahead(straightens):
        legs, start = settle.Legs(armlib.load_arm()), STUDY.hub[:10] + 0.0
        for k in range(50):                                             # a second at the settle's speed
            target = start - np.eye(10)[3] * modes.SETTLE_SPEED * k * config.LOOP_S
            goals = legs.goals(target, start, straightens=straightens)
        return math.degrees(np.abs(goals - target).max())
    assert ahead(False) > 1.0 and ahead(True) < ahead(False) / 2


@pytest.mark.parametrize("name, gently", (("settle at the hub", True), ("hub_to_27", False)))
def test_the_legs_are_trimmed_gently_only_on_the_way_up_from_a_walk(name, gently, monkeypatch):
    run, seen = Run(), []
    run.go("start", seconds=3)
    monkeypatch.setattr(run.c.legs, "goals", lambda target, now, trim=True, straightens=False: seen.append(straightens) or np.asarray(target))
    motion = type(STUDY.library["hub_to_27"])([STUDY.hub, STUDY.library["hub_to_27"].postures[1]], name=name)
    run.c.machine.player.start(motion, STUDY.hub)
    run.c.machine.mode = "moving"
    run.go(seconds=0.1)
    assert seen and set(seen) == {gently}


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


# ------------------------------------------------------------------ the trunk, where only the IMU sees that it leans
def ahead(up, degrees):
    """The world's up in a trunk that leans so much further ahead."""
    a = math.radians(degrees)
    return np.array([[math.cos(a), 0, -math.sin(a)], [0, 1, 0], [math.sin(a), 0, math.cos(a)]]) @ up


def leaning(stance, hidden, seconds=20.0, reach=None):
    """Upright on a robot whose trunk leans `hidden` deg beyond what its legs say, from the hub on. Returns it, and how far the trunk is from the posture at the end (deg)."""
    legs, upright = settle.Legs(ARM), settle.Upright(ARM)
    hub, target = stance.hub[:10], (stance.hub if reach is None else reach)[:10]
    upright.stands(settle.up_in_trunk(ARM, hub), hub)
    for _ in range(round(seconds / config.LOOP_S)):
        seen = ahead(settle.up_in_trunk(ARM, target + upright.off), hidden)
        upright.update(legs, target, seen)
    seen = ahead(settle.up_in_trunk(ARM, target + upright.off), hidden)
    return legs, upright, math.degrees(math.acos(min(1.0, seen @ settle.up_in_trunk(ARM, target))))


@pytest.mark.parametrize("stance", SETS)
@pytest.mark.parametrize("hidden", (-2.0, 1.0))
def test_a_lean_that_only_the_imu_sees_is_taken_out_with_both_soles_planted(stance, hidden):
    stance = SETS[stance]
    _, upright, left = leaning(stance, hidden)
    assert left < 0.1 and 0.5 < np.degrees(np.abs(upright.off)).max() < 4.0
    apart = [np.linalg.inv(a) @ b for a, b in (armlib.sole_frames(ARM, stance.hub[:10] + off) for off in (0.0, upright.off))]
    assert np.abs(apart[0] - apart[1])[:3, 3].max() < 0.001 and np.degrees(np.abs(apart[0] - apart[1])[:3, :3].max()) < 0.3


def test_the_legs_lean_against_it_by_three_degrees_and_no_more():
    _, upright, left = leaning(STUDY, -8.0, seconds=60.0)
    assert np.degrees(np.abs(upright.lean)).max() == pytest.approx(3.0) and left == pytest.approx(5.0, abs=0.2)


def rocking(seconds=20.0):
    """The trunk rocks by 2 deg ahead and back, once in 2.2 s and hardly damped, as over the play in the gears: how far it still does at the end (deg)."""
    legs, upright, hub = settle.Legs(ARM), settle.Upright(ARM), STUDY.hub[:10]
    told = settle.up_in_trunk(ARM, hub)
    upright.stands(told, hub)
    tilt, speed, seen = 2.0, 0.0, []
    for _ in range(round(seconds / config.LOOP_S)):
        up = settle.up_in_trunk(ARM, hub + upright.update(legs, hub, ahead(told, tilt)))
        led = math.degrees(math.atan2(told[0], told[2]) - math.atan2(up[0], up[2]))             # where the legs would have it
        speed += config.LOOP_S * (-0.3 * speed - (2 * math.pi / 2.2) ** 2 * (tilt - led))
        tilt += config.LOOP_S * speed
        seen.append(tilt)
    return max(abs(v) for v in seen[-round(3.0 / config.LOOP_S):])


def test_a_slow_swing_of_the_trunk_is_taken_out_and_not_fed(monkeypatch):
    assert rocking() < 0.05
    monkeypatch.setattr(settle, "SWING_GAIN", 0.0)
    assert rocking() > 2.0


def test_a_swing_leaves_nothing_behind_and_lets_go_as_gently():
    legs, upright, _ = leaning(STUDY, -2.0)
    assert not np.degrees(np.abs(upright.swing)).max() > 0.01                       # a steady tilt is not its business
    was = upright.off.copy()
    for _ in range(3):
        upright.update(legs, STUDY.hub[:10], ahead(settle.up_in_trunk(ARM, STUDY.hub[:10]), -1.0))
    assert np.degrees(np.abs(upright.off - was)).max() > 0.3
    was = upright.off.copy()
    upright.forget()
    assert np.degrees(np.abs(upright.update(legs, STUDY.hub[:10], None) - was)).max() < 0.2


def test_with_no_reading_it_stays_and_off_the_floor_it_goes():
    legs, upright, _ = leaning(STUDY, -2.0)
    was = upright.off.copy()
    assert np.array_equal(upright.update(legs, STUDY.hub[:10], None), was)
    upright.stands(settle.up_in_trunk(ARM, STUDY.hub[:10]), STUDY.hub[:10])
    assert np.array_equal(upright.update(legs, STUDY.hub[:10], None), was)          # back at the hub that is no new upright while it is still leant against
    upright.forget()
    steps = [was]
    for _ in range(round(2.0 / config.LOOP_S)):
        steps.append(upright.update(legs, STUDY.hub[:10], ahead(settle.up_in_trunk(ARM, STUDY.hub[:10]), -9.0)))
    assert not steps[-1].any() and np.degrees(np.abs(np.diff(steps, axis=0))).max() < 0.2


def imu_of(run, board=0.0, tips=lambda: 0.0):
    """An IMU on the simulated robot: its board stands `board` deg off, and the trunk leans tips() deg further ahead than the legs say."""
    rng, last = np.random.default_rng(3), [None]

    def read():
        up = ahead(settle.up_in_trunk(ARM, run.joints()[:10]), board + tips())
        gyro, last[0] = np.zeros(3) if last[0] is None else np.cross(up, last[0]) / config.LOOP_S, up
        return np.r_[gyro, 9.81 * up] + rng.normal(0, 0.003, 6)
    run.c.imu = read


def test_the_program_leans_against_it_on_a_reach_and_stands_as_before_at_the_hub():
    run, tips = Run(), [0.0]
    imu_of(run, tips=lambda: tips[0])
    run.go("start", seconds=5.0)
    assert np.degrees(np.abs(run.c.upright.off)).max() < 0.01
    run.go("go 13", seconds=1.0)
    tips[0] = -2.0
    run.go(seconds=20.0)
    end = STUDY.library["hub_to_13"].postures[-1][:10]
    assert run.c.machine.mode == "arm" and np.allclose(run.c.machine.hold[:10], end), run.said
    seen = ahead(settle.up_in_trunk(ARM, run.joints()[:10]), -2.0)
    assert math.degrees(math.acos(min(1.0, seen @ settle.up_in_trunk(ARM, end)))) < 0.4
    tips[0] = 0.0
    run.c.inject.append(gp.Intent("go"))
    run.go(seconds=30.0)
    assert np.allclose(run.c.machine.hold, STUDY.hub) and np.degrees(np.abs(run.c.upright.off)).max() < 0.01, run.said


def test_a_trunk_that_rocks_round_at_the_hub_gets_its_upright():
    """One axis was at its peak as the other passed zero: with the swing damped at the hub too it was never at rest, and upright was never taken. A reader found it."""
    run, last = Run(), [None]

    def read():
        w = 2 * math.pi * run.t / 2.2
        s = math.radians(0.8 * math.cos(w))
        up = np.array([[1, 0, 0], [0, math.cos(s), math.sin(s)], [0, -math.sin(s), math.cos(s)]]) @ ahead(settle.up_in_trunk(ARM, run.joints()[:10]), 1.5 * math.sin(w))
        gyro, last[0] = np.zeros(3) if last[0] is None else np.cross(up, last[0]) / config.LOOP_S, up
        return np.r_[gyro, 9.81 * up]
    run.c.imu = read
    run.go("start", seconds=9.0)
    assert run.c.upright.reference is not None, run.said


@pytest.mark.parametrize("known", [False, True])
def test_a_swing_that_is_no_longer_seen_is_not_leant_against_for_long(known):
    """One bad reading of the gyro stopped the reading of the swing for up to two seconds, and what the legs leant just then stayed. A reader found it."""
    hub = STUDY.hub[:10]
    told, legs, upright = settle.up_in_trunk(ARM, hub), settle.Legs(ARM), settle.Upright(ARM)
    if known:
        upright.stands(told, hub)
    cycle = config.LOOP_S
    for k in range(round(3.1 / cycle)):                   # it swings by 3 degrees once a second
        upright.update(legs, hub, ahead(told, 3.0 * math.sin(2 * math.pi * k * cycle)))
    leant, stays = np.degrees(np.abs(upright.swing).max()), upright.lean.copy()
    assert leant > 0.5
    for _ in range(round(leant / 3.0 / cycle) + 2):
        upright.update(legs, hub, ahead(told, 9.0))      # such a jump is no trunk's
    assert upright.jumped is not None and not upright.swing.any() and (not known or np.allclose(upright.lean, stays))
    for _ in range(settle.GAP + 1):                       # nor does it go on after a time without readings, as with the feet off the floor
        upright.update(legs, hub, None)
    assert upright.jumped is None


def test_a_swing_is_damped_before_upright_is_known_and_no_lean_is_leant_against():
    """A reach asked for at once after a walk: upright takes seconds to settle, and with 1 degree of play the robot rocked until it fell."""
    run, t = Run(), [0.0]
    imu_of(run, tips=lambda: 2.0 + 1.5 * math.sin(2 * math.pi * 0.8 * t[0]))        # 2 degrees of it stay: that may be the floor
    run.go("start", seconds=0.5)
    run.go("go 13", seconds=1.0)
    swing, leans = [], []
    for _ in range(round(5.0 / config.LOOP_S)):
        run.go(seconds=config.LOOP_S)
        t[0] += config.LOOP_S
        swing.append(math.sin(2 * math.pi * 0.8 * t[0]))
        leans.append(np.degrees(run.c.upright.lean + run.c.upright.swing)[0])
    assert run.c.upright.reference is None and run.c.machine.mode == "moving", run.said
    swing, leans = np.array(swing[100:]), np.array(leans[100:])
    assert np.corrcoef(swing, leans)[0, 1] > 0.8 and np.ptp(leans) > 0.8           # the legs lean it back as it swings ahead
    assert abs(leans.mean()) < 0.1


def test_an_imu_whose_board_stands_crooked_moves_no_leg():
    """Target 27 has the trunk 55 degrees over. What the board is off by at the hub it is off by there."""
    run = Run()
    imu_of(run, board=4.0)
    run.go("start", seconds=5.0)
    run.go("go 27", seconds=20.0)
    assert np.allclose(run.c.machine.hold, STUDY.library["hub_to_27"].postures[-1]) and np.degrees(np.abs(run.c.upright.lean)).max() < 0.3, run.said


def test_nothing_is_leant_against_while_an_imu_is_dead_or_the_robot_is_carried():
    run, feet = Run(), [True, True]
    imu_of(run, tips=lambda: -2.0 if run.t > 6.0 else 0.0)
    run.c.feet = lambda: tuple(feet)
    run.go("start", seconds=5.0)
    run.go("go 13", seconds=15.0)
    was = run.c.upright.off.copy()
    assert np.degrees(np.abs(was)).max() > 0.5
    feet[:] = False, False
    run.go(seconds=3.0)
    assert not run.c.upright.off.any() and run.c.upright.reference is None


def true_lean(run):
    """How far the legs lean the trunk from the posture they are given (deg)."""
    up = [settle.up_in_trunk(ARM, legs[:10]) for legs in (run.joints(), run.c.machine.hold)]
    return math.degrees(math.acos(min(1.0, up[0] @ up[1])))


def test_a_trunk_that_a_hand_moves_is_not_taken_for_upright():
    """The hand tips it by 2 degrees as "go 13" is typed, and lets go within a second: the whole reach leaned 1.9 degrees the other way, the gripper 12 mm low."""
    run, tips = Run(), [0.0]
    imu_of(run, tips=lambda: tips[0])
    run.go("start", seconds=4.0)
    for i in range(50):
        tips[0] = 2.0 * (i + 1) / 50
        run.go(seconds=0.02)
    run.go("go 13", seconds=0.5)
    for i in range(50):
        tips[0] = 2.0 - 2.0 * (i + 1) / 50
        run.go(seconds=0.02)
    run.go(seconds=20.0)
    assert run.c.machine.mode == "arm" and np.allclose(run.c.machine.hold, STUDY.library["hub_to_13"].postures[-1]), run.said
    assert true_lean(run) < 0.2


def test_a_hand_that_holds_it_as_it_starts_and_at_the_hub_moves_no_leg():
    """The first mend took upright only from a still trunk and leaned against anything else: 2 degrees the wrong way once the hand was gone, there and on the reach."""
    run, tips = Run(), [2.0]
    imu_of(run, tips=lambda: tips[0])
    run.go("start", seconds=6.0)
    assert run.c.upright.reference is not None
    for tip in (2.0, 0.0), (0.0, 3.0), (3.0, 0.0):
        for i in range(50):
            tips[0] = tip[0] + (tip[1] - tip[0]) * (i + 1) / 50
            run.go(seconds=0.02)
            assert true_lean(run) < 0.2
        run.go(seconds=0.7)
        assert true_lean(run) < 0.2
    run.go("go 13", seconds=22.0)
    assert run.c.machine.mode == "arm" and true_lean(run) < 0.2, run.said


def test_just_after_a_hand_has_let_go_nothing_is_known_and_nothing_leant():
    run, tips = Run(), [2.0]
    imu_of(run, tips=lambda: tips[0])
    run.go("start", seconds=6.0)
    for i in range(25):
        tips[0] = 2.0 - 2.0 * (i + 1) / 25
        run.go(seconds=0.02)
    run.go(seconds=0.5)
    assert run.c.upright.reference is None
    run.go("go 13", seconds=22.0)
    assert run.c.machine.mode == "arm" and true_lean(run) < 0.2, run.said


@pytest.mark.parametrize("after", (1.5, 5.0))
def test_a_bad_reading_as_it_starts_does_not_become_its_upright(after):
    run, bad = Run(), [0.0]
    imu_of(run)
    plain = run.c.imu

    def read():
        out, bad[0] = plain() + np.r_[0.0, bad[0], np.zeros(4)], 0.0
        return out
    run.c.imu = read
    run.go("start", seconds=1.0)
    bad[0] = 11.5
    run.go(seconds=after)
    run.go("go 13", seconds=22.0)
    assert run.c.machine.mode == "arm" and true_lean(run) < 0.4, run.said


def test_what_is_leant_against_stays_at_the_hub_and_does_not_add_up():
    """The trunk settles by 1.2 degrees more on each reach. Given back at the hub and taken as upright there, it was 5.2 degrees after the fourth."""
    run, tips = Run(), [0.0]
    imu_of(run, tips=lambda: tips[0])
    run.go("start", seconds=5.0)
    for k in range(2):
        run.go("go 13", seconds=10.0)
        tips[0] -= 1.2
        run.go(seconds=14.0)
        run.c.inject.append(gp.Intent("go"))
        run.go(seconds=30.0)
        assert np.allclose(run.c.machine.hold, STUDY.hub), run.said
    up = ahead(settle.up_in_trunk(ARM, run.joints()[:10]), tips[0])
    assert math.degrees(math.acos(min(1.0, up @ settle.up_in_trunk(ARM, STUDY.hub[:10])))) < 0.3


@pytest.mark.parametrize("size", (0.6, 1.5))
@pytest.mark.parametrize("period", (1.6, 1.8, 2.0, 2.2, 2.4, 2.7))
def test_a_trunk_that_never_stands_still_has_the_middle_of_its_swing_as_upright(size, period):
    """With means over 2.2 s that had to agree within 0.06 degrees, only a swing of 2.2 s ever got one."""
    run = Run()
    imu_of(run, tips=lambda: size * math.sin(2 * math.pi * run.t / period))        # nothing damps this one: it is not the legs that make it
    run.go("start", seconds=9.0)
    assert run.c.upright.reference is not None
    read, _ = run.c.upright.reference
    assert math.degrees(math.acos(min(1.0, read @ settle.up_in_trunk(ARM, STUDY.hub[:10])))) < 0.3 * size


@pytest.mark.parametrize("held, wait", ((2.0, 0.0), (2.0, 0.4), (0.9, 0.2), (0.9, 0.6)))
def test_a_reach_typed_as_a_hand_lets_go_leans_against_nothing_wrong(held, wait):
    run, tips = Run(), [held]
    imu_of(run, tips=lambda: tips[0])
    run.go("start", seconds=4.0)
    for i in range(10):
        tips[0] = held * (1 - (i + 1) / 10)
        run.go(seconds=0.02)
    run.go(seconds=wait)
    run.go("go 13", seconds=22.0)
    assert run.c.machine.mode == "arm" and true_lean(run) < 0.2, run.said


def test_a_bad_reading_after_a_missing_one_is_bad_too():
    run, wrong = Run(), []
    imu_of(run)
    plain = run.c.imu

    def read():
        out = plain()
        return wrong.pop(0)(out) if wrong else out
    run.c.imu = read
    run.go("start", seconds=5.0)
    run.go("go 13", seconds=22.0)
    was, worst = run.c.upright.off.copy(), 0.0
    wrong[:] = [lambda out: None, lambda out: out + np.r_[np.zeros(3), 3.0, 0.0, 0.0]]
    for _ in range(round(3.0 / config.LOOP_S)):
        run.go(seconds=config.LOOP_S)
        worst = max(worst, np.degrees(np.abs(run.c.upright.off - was)).max())
    assert worst < 0.8, (worst, run.said)


@pytest.mark.parametrize("target", ("13", "27"))
def test_one_bad_reading_of_the_gyro_moves_no_leg(target):
    """11.5 rad/s in one cycle are 13 degrees in what is seen as up: the legs' goals went by 3.5 degrees in one cycle, and the trunk by 3.8 within 0.06 s."""
    run, bad = Run(), [0.0]
    imu_of(run)
    plain = run.c.imu

    def read():
        out, bad[0] = plain() + np.r_[0.0, bad[0], np.zeros(4)], 0.0
        return out
    run.c.imu = read
    run.go("start", seconds=5.0)
    run.go("go " + target, seconds=22.0)
    was, worst = run.c.upright.off.copy(), 0.0
    bad[0] = 11.5
    for _ in range(round(5.0 / config.LOOP_S)):
        run.go(seconds=config.LOOP_S)
        worst = max(worst, np.degrees(np.abs(run.c.upright.off - was)).max())
    assert not run.c.fall.fallen and worst < 0.8, (worst, run.said)


def test_after_a_jump_that_stays_it_leans_again():
    legs, upright, _ = leaning(STUDY, 0.0, seconds=1.0)
    hub, moved = STUDY.hub[:10], []
    for _ in range(round(6.0 / config.LOOP_S)):
        moved.append(np.abs(upright.update(legs, hub, ahead(settle.up_in_trunk(ARM, hub + upright.off), 2.0))).max())
    assert max(moved[:round(1.9 / config.LOOP_S)]) < 1e-6 and math.degrees(moved[-1]) > 1.0


@pytest.mark.parametrize("stance", SETS)
def test_a_lean_asks_no_joint_beyond_its_end_nor_much_of_one(stance):
    """Three degrees asked 11.6 of a knee at walking target 28, and put a hip 3.6 degrees past its end at the study's target 8."""
    low, high = np.array(policy.LEG_RANGES).T
    for name, motion in SETS[stance].library.items():
        end = motion.postures[-1][:10]
        if not name.startswith("hub_to_"):
            continue
        for lean in ((3, 0), (-3, 0), (0, 3), (0, -3), (3, 3), (3, -3), (-3, 3), (-3, -3)):
            legs, upright = settle.Legs(ARM), settle.Upright(ARM)
            upright.stands(settle.up_in_trunk(ARM, SETS[stance].hub[:10]), SETS[stance].hub[:10])
            upright.lean = np.radians(lean).astype(float)
            off = upright.update(legs, end, settle.turned(upright.reference[0], upright.reference[1], settle.up_in_trunk(ARM, end)))
            assert np.degrees(np.abs(off)).max() < 6.01 and (end + off >= np.minimum(low, end) - 1e-9).all() and (end + off <= np.maximum(high, end) + 1e-9).all(), (name, lean)


def fastest(run, seconds, was=None):
    """How far a leg's goal went in one cycle at most (deg), run for so long. was: where the legs stand before the first goals."""
    most = 0.0
    for _ in range(round(seconds / config.LOOP_S)):
        run.go(seconds=config.LOOP_S)
        now = np.array([run.c.hwi.goals.get(n, np.nan) for n in config.STUDY_LEGS])
        if np.isfinite(now).all():
            most, was = max(most, 0.0 if was is None else np.degrees(np.abs(now - was)).max()), now
    return most


def stood(at):
    """The program begins with the joints there."""
    run = Run()
    for i, angle in zip([*config.LEG_IDS.values(), *config.ARM_IDS.values()], [*at[:10], *at[10:16]]):
        run.put(i, angle)
    run.c.start_checks()
    return run


@pytest.mark.parametrize("off", (1.8, 3.0))
def test_a_start_with_legs_off_the_hub_eases_them_there(off):
    """The last run leaned them so. They stepped by all of it in one cycle, and over 2 degrees off it was refused with "put the arm on its pad by hand first"."""
    at = STUDY.hub.copy()
    at[[2, 7]] += np.radians((off, -off))
    run = stood(at)
    run.c.lines.append("start")
    assert fastest(run, 4.0, at[:10]) < 0.6 and run.said == ["started in Arm at the hub"]
    assert np.allclose(run.joints()[:10], STUDY.hub[:10], atol=math.radians(0.3))


def test_and_so_does_the_way_off_the_pad():
    at = STUDY.library["hub_to_park"].postures[-1].copy()
    at[[2, 7]] += np.radians((1.8, -1.8))
    run = stood(at)
    run.go("start", seconds=3.0)
    assert run.said == ["started in Park"]
    run.c.lines.append("unpark")
    assert fastest(run, 20.0, np.array([run.c.hwi.goals[n] for n in config.STUDY_LEGS])) < 0.6 and run.c.machine.mode == "arm", run.said


@pytest.mark.parametrize("ends", ("a fall", "the torque off"))
def test_readings_are_plain_again_once_the_legs_are_not_held_so(ends):
    """What the legs were moved by is taken off their readings wherever they are held against a posture: only while they are held."""
    run = Run()
    imu_of(run, tips=lambda: -2.0 if run.t > 6.0 else 0.0)
    run.go("start", seconds=5.0)
    run.go("go 13", seconds=21.0)
    assert np.degrees(np.abs(run.c.lean_off())).max() > 0.5 and np.allclose(run.c.posture()[:10], run.c.machine.hold[:10], atol=math.radians(0.3))
    if ends == "a fall":
        run.c.machine.mode = "fallen"
    else:
        run.c._let_go(modes.Output())
    assert not run.c.lean_off().any() and np.array_equal(run.c.posture(), run.c.hwi.posture16())


def seen_by(up, turned=0.0, heavy=0.0, scale=1.0):
    """What an IMU reads as up, and how much it reads: its board turned by so many deg about the vertical, m/s2 too much on its up axis, and all of it by a scale."""
    a = math.radians(turned)
    pull = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]) @ up * guard.G * scale + (0.0, 0.0, heavy)
    return pull / np.linalg.norm(pull), np.linalg.norm(pull)


@pytest.mark.parametrize("wrong", (dict(turned=7.0), dict(turned=-7.0), dict(heavy=0.9), dict(heavy=-0.9), dict(scale=1.08), dict(scale=0.92)))
@pytest.mark.parametrize("target", ("27", "20", "66"))
def test_what_the_imu_could_make_of_a_lean_by_itself_moves_no_leg(wrong, target):
    """The nominal robot leaned 2.5 deg to a side for a board that sat 5 deg turned, and 4.6 deg back for an accelerometer that read 0.9 m/s2 too much."""
    legs, upright, end = settle.Legs(ARM), settle.Upright(ARM), STUDY.library[f"hub_to_{target}"].postures[-1][:10]
    upright.stands(*(lambda seen: (seen[0], STUDY.hub[:10], seen[1]))(seen_by(settle.up_in_trunk(ARM, STUDY.hub[:10]), **wrong)))
    for _ in range(500):
        upright.update(legs, end, seen_by(settle.up_in_trunk(ARM, end), **wrong)[0])
    assert np.degrees(np.abs(upright.lean)).max() < 0.25


@pytest.mark.parametrize("wrong", (dict(turned=7.0), dict(heavy=0.9), dict(scale=0.92), {}))
def test_and_a_robot_that_leans_back_on_a_reach_is_still_held_with_such_an_imu(wrong):
    legs, upright, end = settle.Legs(ARM), settle.Upright(ARM), STUDY.library["hub_to_20"].postures[-1][:10]
    first = seen_by(settle.up_in_trunk(ARM, STUDY.hub[:10]), **wrong)
    upright.stands(first[0], STUDY.hub[:10], first[1])
    told = settle.up_in_trunk(ARM, end)
    for _ in range(1000):
        upright.update(legs, end, seen_by(ahead(settle.up_in_trunk(ARM, end + upright.off), -3.0), **wrong)[0])
    left = math.degrees(math.acos(min(1.0, ahead(settle.up_in_trunk(ARM, end + upright.off), -3.0) @ told)))
    assert left < 2.1, (left, np.degrees(upright.lean))
