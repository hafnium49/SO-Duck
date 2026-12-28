"""The guard, free control, where the feet are, and the arm's centre of mass, against the guard's data."""

import csv
import hashlib
import importlib.util
import json
import math

import numpy as np
import pytest

from soduck import arm as armlib
from soduck import guard
from soduck.com import HeadInputs, arm_centre
from soduck.config import LOOP_S
from soduck.motions import MAX_ACCEL, MAX_SPEED

from conftest import ROBOT

REPO = ROBOT.parent
SPIKE = REPO / "spikes" / "ik_guard"
ZERO = {"move": (0.0, 0.0, 0.0), "turn": (0.0, 0.0, 0.0)}


@pytest.fixture(scope="module")
def arm():
    return armlib.load_arm()


@pytest.fixture(scope="module")
def stored():
    """Stored postures of the study (sixteen joints) that the guard accepts, as free control starts from."""
    with open(REPO / "hollow" / "targets.csv", encoding="utf-8") as stream:
        rows = [r for r in csv.DictReader(stream) if r["pass"] == "1"]
    cols = [c for c in rows[0] if c.endswith("_rad")]
    return [np.array([float(r[c]) for c in cols]) for r in rows]


def free_from(arm, stored):
    fc = armlib.FreeControl(arm)
    for q in stored:
        fc.take_over(q, 0.0)
        if fc.check_here()[0]:
            return fc, q
    pytest.skip("no stored posture the guard accepts")


# ------------------------------------------------------------------ the guard's copy
def test_guard_data_is_the_spikes_when_the_spike_is_here():
    spike = SPIKE / "guard_data.json"
    if not spike.exists():
        pytest.skip("spikes/ik_guard is not in this checkout")
    ours = (ROBOT / "soduck" / "data" / "guard_data.json").read_bytes()
    assert hashlib.sha256(ours).digest() == hashlib.sha256(spike.read_bytes()).digest()


def the_spikes():
    path = SPIKE / "armguard.py"
    if not path.exists():
        pytest.skip("spikes/ik_guard is not in this checkout")
    spec = importlib.util.spec_from_file_location("armguard", path)
    spike = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(spike)
    with open(SPIKE / "guard_data.json", encoding="utf-8") as stream:
        return spike, spike.Arm(json.load(stream))


def test_the_guard_gives_the_spikes_answers_anywhere(arm):
    """Every distance, not only the verdict: a jog from a stored posture meets few of its cases. The products here are written out, and the spike's are not."""
    _, theirs = the_spikes()
    theirs.set_stance(arm.legs)
    rng, told = np.random.default_rng(4), set()
    for n in range(400):
        q, jaw = rng.uniform(arm.low - 0.05, arm.high + 0.05), rng.uniform(arm.jaw_low - 0.02, arm.jaw_high + 0.02)
        dq = None if n % 3 == 0 else rng.normal(0, 0.01, 7)
        ours, spikes = arm.fk(q, jaw), theirs.fk(q, jaw)
        assert np.allclose(ours[0], spikes[0], atol=1e-12) and np.allclose(ours[1], spikes[1], atol=1e-12)
        assert np.allclose(arm.jacobian(*ours), theirs.jacobian(*spikes), atol=1e-12)
        a, b = arm.check(q, jaw, *ours, dq=dq, details=True), theirs.check(q, jaw, *spikes, dq=dq, details=True)
        assert a[:2] == b[:2] and all(np.allclose(a[2][k], b[2][k], atol=1e-12) for k in b[2]), n
        told |= set(a[1])
    assert len(told) >= 6, told


def test_without_max_change_the_jogger_is_the_spikes(arm, stored):
    spike, theirs = the_spikes()
    q = stored[0]
    arm.set_stance(q[:10])
    theirs.set_stance(q[:10])
    a, b = guard.Jogger(arm, q[10:]), spike.Jogger(theirs, q[10:])
    rng = np.random.default_rng(1)
    for _ in range(60):
        move, turn = rng.uniform(-1, 1, 3) * 0.002, rng.uniform(-1, 1, 3) * 0.02
        ra, rb = a.step(move, turn), b.step(move, turn)
        assert ra[0] == rb[0] and np.allclose(a.q, b.q, atol=1e-12)


def test_brake_cap_is_exact():
    m = 0.3
    for room in np.r_[0.0, np.random.default_rng(2).uniform(0, 40, 200)]:
        d = float(guard.brake_cap(room, m))
        covered, step = 0.0, d
        while step > 0:
            covered, step = covered + step, step - m
        assert covered <= room + 1e-9
        bigger, step = 0.0, d + 1e-6                                   # and no larger step fits
        while step > 0:
            bigger, step = bigger + step, step - m
        assert bigger > room - 1e-9


# ------------------------------------------------------------------ free control
def test_free_control_keeps_the_limits_and_every_posture_is_accepted(arm, stored):
    fc, _ = free_from(arm, stored)
    rng = np.random.default_rng(3)
    poses, stick = [fc.posture()], np.zeros(6)
    for i in range(600):
        if i % 60 == 0:
            stick = rng.uniform(-1, 1, 6) * (rng.uniform() > 0.25)
        pose, jaw, refused = fc.step({"move": stick[:3], "turn": stick[3:]}, 0.3 if i < 300 else 0.0)
        poses.append(pose)
        Rs, ps = arm.fk(pose[10:], jaw)
        assert arm.check(pose[10:], jaw, Rs, ps, armlib.CLEARANCE)[0]
        assert np.allclose(pose[:10], poses[0][:10])                  # the legs are held
    q = np.array(poses)[:, 10:]
    assert np.abs(np.diff(q, axis=0)).max() / LOOP_S <= MAX_SPEED * (1 + 1e-9)
    assert np.abs(np.diff(q, n=2, axis=0)).max() / LOOP_S ** 2 <= MAX_ACCEL * (1 + 1e-6)


def test_free_control_keeps_more_support_than_a_park_and_both_hubs_leave_it_room(arm):
    """On its feet the robot tipped over in 6 of 1,125 random jogs with 12 mm kept, and in none with 16 (spikes/walking/free.py).
    Every jog starts at a hub or comes back to one."""
    from soduck import library, support
    free = armlib.FreeControl(arm)
    assert free.margins == (armlib.FRONT, armlib.MARGIN) == (0.034, 0.016) and support.PARK_MARGIN == 0.012
    for stance, stored in library.load()[0].items():
        hub = np.asarray(stored.hub, float)
        free.arm.set_stance(hub[:10])
        assert float(free.arm.balance(*free.arm.fk(hub[10:], 0.0))[0]) > armlib.MARGIN, stance


def test_free_control_starts_within_ten_degrees_of_level(arm):
    from soduck import library, settle
    free, way = armlib.FreeControl(arm), library.load()[0]["study"].library["hub_to_66"]
    lean = {t: math.degrees(math.acos(min(1.0, settle.up_in_trunk(arm, way.at(t)[:10])[2]))) for t in np.arange(0.0, way.duration, 0.02)}
    near, far = max(t for t in lean if lean[t] < 9.9), min(t for t in lean if lean[t] > 10.1)
    assert lean[far] < 11.0 and not free.leans(way.at(near)) and free.leans(way.at(far))


class Standing:
    """The real motions and guard under the mode machine, on a robot that does what it is told, but for `off` (sixteen joints, rad)."""

    def __init__(self, arm, stance="walking"):
        from soduck import library
        from soduck.modes import ModeMachine, Status
        self.stored = library.load()[0][stance]
        self.m = ModeMachine(sets={stance: self.stored}, free=armlib.FreeControl(arm))
        self.m.mode, self.m.arm_mode = "arm", "stored"
        self.st, self.off = Status(present=self.stored.hub.copy(), jaw=0.0, stance=stance), np.zeros(16)

    def cycle(self, *intents, n=1):
        said = []
        for k in range(n):
            out = self.m.cycle(list(intents) if k == 0 else [], self.st)
            self.st.present, self.st.jaw = out.pose + self.off, out.jaw
            said += out.messages
        return said

    def go(self, target, n=2000):
        self.m.selected = self.m.targets.index(target)
        return self.cycle(intent("go"), n=n)

    def tripped(self, joint, deg):
        """Something holds one joint this far off its goal, and the lag watch stops the arm where it reads. As where the guard refuses the straight
        way back onto the path, which test_arm_faults.py has: here a jog is the only way out."""
        stands = self.st.present.copy()
        stands[joint] += math.radians(deg)
        self.st.present = stands.copy()
        out = self.m.cycle([intent("stop", why="watch")], self.st)
        self.off = stands - out.pose                                 # it stays where it is held, whatever goal the trip leaves
        self.st.present = stands
        self.m._held_from = []
        return out.messages


def intent(*args, **kwargs):
    from soduck import gamepad as gp
    return gp.Intent(*args, **kwargs)


def push(*way):
    return intent("jog", {"move": tuple(float(v) for v in way), "turn": (0.0, 0.0, 0.0)})


LEANS = "the trunk leans too far for free control: back to the hub first"


def test_free_control_starts_only_where_the_trunk_is_near_level(arm):
    """On legs that give way a jog from a reach that leans the trunk could tip the robot over, whatever support its guard kept
    (spikes/walking/free.py). So at such a reach RB is refused, the stick moves nothing, and at the hub free control starts again."""
    r = Standing(arm)
    r.go("13")                                                       # its legs lean the trunk by 19 degrees
    there = r.stored.library["hub_to_13"].at(1e9)
    assert r.m.mode == "arm" and np.allclose(r.st.present, there)
    assert LEANS + " (A)" in r.cycle(intent("arm_mode", "free")) and r.m.arm_mode == "stored"
    r.m.arm_mode = "free"                                            # however it came to that
    said = LEANS + " (RB, then A)"
    assert said in r.cycle(push(0, 0, 1)) and said not in r.cycle(push(0, 0, 1))       # once while the stick is held
    r.cycle()
    assert said in r.cycle(push(0, 0, 1))                            # and again at the next push
    assert np.allclose(r.st.present, there) and not r.m.free_ready
    r.m.arm_mode = "stored"
    r.cycle(intent("go"), n=2000)
    assert np.allclose(r.st.present, r.stored.hub)
    assert "arm: free" in r.cycle(intent("arm_mode", "free"))
    for _ in range(20):
        r.cycle(push(0, 0, 1))
    assert r.m.free_ready and np.abs(r.st.present - r.stored.hub).max() > 0.01


NO_WAY = "no checked path back to the hub from here: jog back, or hold the body (tied to its stand: the arm), press the stop: the arm drops"


@pytest.mark.parametrize("stance, target, n, joint, deg", [("walking", "13", 600, 12, 8.0), ("walking", "13", 600, 11, -8.0),
                                                           ("study", "27", 700, 11, 8.0)])     # 10.0 mm of support to the front, less than other jogs keep
def test_a_reach_stopped_off_every_checked_way_can_be_jogged_out_of(arm, stance, target, n, joint, deg):
    """Something stopped the arm on its way to a leaning reach, off its path: it holds there, with no checked way back. Without a jog
    only the stop is left, and that drops the arm. The guard still checks each step."""
    r = Standing(arm, stance)
    r.go(target, n)
    r.tripped(joint, deg)
    held = r.st.present.copy()
    least = [min(there - 0.0005, whole) - 1e-6 for there, whole in zip(edges(held), (armlib.FRONT, armlib.MARGIN))]
    assert r.m.free.leans(held) and r.m.mode == "arm" and np.allclose(r.m.hold, held)
    assert NO_WAY in r.cycle(intent("go"))
    assert "arm: free" in r.cycle(intent("arm_mode", "free"))
    moved = 0.0
    for way in ((0, 0, 1), (0, 0, -1), (-1, 0, 0), (1, 0, 0), (0, 1, 0), (0, -1, 0)):
        for _ in range(50):
            r.cycle(push(*way))
            assert all(there > kept for there, kept in zip(edges(r.st.present), least))
        moved = max(moved, float(np.abs(r.st.present - held).max()))
        r.cycle(n=50)
    assert r.m.free_ready and moved > math.radians(2)


def test_an_arm_pushed_off_a_reach_is_no_dead_end(arm):
    """At rest a trip keeps the goal, which is on the checked path. So a hand on the arm opens no free control where the trunk leans, and
    once it is let go A goes back."""
    r = Standing(arm)
    r.go("13")
    r.tripped(12, 8.0)
    assert LEANS + " (A)" in r.cycle(intent("arm_mode", "free")) and r.m.arm_mode == "stored"
    said = r.cycle(intent("go"))
    assert NO_WAY not in said and any(t.startswith("held off its path: clear what holds the arm or a leg, then again") for t in said)
    r.off[:] = 0.0
    r.cycle(n=2)
    r.cycle(intent("go"), n=2000)
    assert np.allclose(r.st.present, r.stored.hub)


def test_a_jog_out_of_a_dead_end_keeps_the_support_it_starts_with(arm):
    """With the whole margin of other jogs none could start from less; with the guard's own 5 mm it could make a poor place worse."""
    from soduck import library
    stored = library.load()[0]["study"]
    poor = stored.library["hub_to_27"].at(740 * LOOP_S)
    poor[11] += math.radians(8.0)
    fc = armlib.FreeControl(arm)
    whole = (armlib.FRONT, armlib.MARGIN)
    front, others = edges(poor)
    assert min(front, others) < 0.011
    for posture, stuck, kept in ((poor, True, (min(front - 0.0005, armlib.FRONT), min(others - 0.0005, armlib.MARGIN))),
                                 (stored.hub, True, whole), (poor, False, whole), (stored.hub, False, whole)):
        fc.take_over(posture, 0.0, stuck=stuck)
        assert fc.keeps == pytest.approx(kept, abs=1e-6)
    assert armlib.FreeControl(arm, margins=armlib.ON_STAND).margins == (0.005, 0.005)      # on the stand; never below the guard's own


def edges(posture, jaw=0.0):
    """How far the centre of mass is inside the soles' front edge and inside the others, m, on rigid legs."""
    g = armlib.load_arm()
    g.set_stance(posture[:10])
    Rs, ps = g.fk(posture[10:], jaw)
    com = (g.static_moment + g.m @ (np.einsum("nij,nj->ni", Rs[:7], g.c) + ps[:7])) / g.total_m
    inside, x = -(g.support_n @ (g.basis @ com) + g.support_d), g.basis @ [1.0, 0.0, 0.0]
    front = g.support_n @ x > 0.5 * np.linalg.norm(x)
    assert min(inside) == pytest.approx(float(g.balance(Rs, ps)[0]), abs=1e-9)
    return float(inside[front].min()), float(inside[~front].min())


def support(r):
    return min(edges(r.st.present, r.st.jaw))


@pytest.mark.parametrize("stance", ["study", "walking"])
def test_a_jog_keeps_more_room_to_the_front_than_to_the_sides(arm, stance):
    """In the simulation every robot that a jog tipped over went over its toes, from up to 26 mm inside the front edge."""
    r = Standing(arm, stance)
    r.cycle(intent("arm_mode", "free"))
    least = [1.0, 1.0]
    for way in ((1, 0, 0), (1, 1, 0), (1, -1, 0), (0, 0, -1), (-1, 0, 0), (-1, 1, 0)):
        for _ in range(500):
            r.cycle(push(*way))
            least = [min(a, b) for a, b in zip(least, edges(r.st.present))]
    assert 0.034 - 1e-6 <= least[0] < 0.036 and 0.016 - 1e-6 <= least[1] < 0.018      # both limits were reached, and kept


def test_a_level_robot_keeps_the_whole_margin_wherever_a_jog_was_left(arm):
    """Without the way back along its jog the arm stands on no checked way, though nothing has stopped it and the trunk is level."""
    r = Standing(arm, "study")
    assert "arm: free" in r.cycle(intent("arm_mode", "free"))
    for _ in range(150):
        r.cycle(push(0.8, 0, 0))
    r.cycle(n=50)
    r.cycle(intent("arm_mode", "stored"))
    r.cycle(intent("go"), n=40)
    r.cycle(intent("stop"), n=50)
    r.m._free_backs.clear()
    assert r.m.mode == "arm" and NO_WAY in r.cycle(intent("go"))
    r.cycle(intent("arm_mode", "free"))
    least = support(r)
    for _ in range(600):
        r.cycle(push(-0.8, 0, 0))
        least = min(least, support(r))
    assert r.m.free_ready and r.m.free.keeps == (armlib.FRONT, armlib.MARGIN) and least > armlib.MARGIN - 1e-6


def test_on_a_checked_path_a_jog_keeps_the_whole_margin_though_it_starts_with_less(arm):
    """B in the middle of the study's reach 92: level, with 12 mm of support. A leads back from there, so no jog makes it worse."""
    r = Standing(arm, "study")
    r.go("92", round(5.6 / LOOP_S))
    r.cycle(intent("stop"), n=50)
    held, least = r.st.present.copy(), support(r)
    assert r.m.mode == "arm" and armlib.CLEARANCE < least < 0.013 and not r.m._stuck()
    assert "arm: free" in r.cycle(intent("arm_mode", "free"))
    for way in ((0, 0, -1), (1, 0, 0), (0, 1, 0), (0, -1, 0)):
        for _ in range(50):
            r.cycle(push(*way))
            assert support(r) >= least - 1e-6
    assert r.m.free.keeps == (armlib.FRONT, armlib.MARGIN)
    r.cycle(intent("arm_mode", "stored"))
    r.cycle(intent("go"), n=2000)
    assert np.allclose(r.st.present, r.stored.hub) and not np.allclose(held, r.stored.hub)


def test_the_hub_is_no_dead_end_before_the_stance_is_read():
    from soduck import library
    from soduck.modes import ModeMachine
    sets = library.load()[0]
    m = ModeMachine(sets=sets)
    m.mode, m.hold = "arm", m.hub.copy()
    for m.stance in (None, *sets):
        assert not m._stuck()


def steer(r, arm, posture):
    """The stick that takes the gripper towards where this posture has it."""
    from soduck.guard import matrix_to_rotvec
    (R1, p1), (R0, p0) = ((Rs[7], ps[7]) for Rs, ps in (arm.fk(posture[10:]), arm.fk(r.m.hold[10:])))
    move, turn = (p1 - p0) / armlib.TOOL_SPEED / 0.3, matrix_to_rotvec(R1 @ R0.T) / armlib.TURN_SPEED / 0.3
    share = max(1.0, np.abs(np.r_[move, turn]).max())
    return intent("jog", {"move": tuple(move / share), "turn": tuple(turn / share)})


@pytest.mark.parametrize("then", ["go", "park"])
def test_a_jog_out_of_a_dead_end_leads_on_to_the_hub_and_not_back_into_it(arm, then):
    r = Standing(arm)
    r.go("13", 600)
    on_path = r.st.present.copy()
    r.tripped(12, 8.0)
    assert "arm: free" in r.cycle(intent("arm_mode", "free"))
    for _ in range(400):
        r.cycle(steer(r, arm, on_path))
    r.cycle(n=50)
    assert np.abs(r.st.present - on_path).max() < math.radians(1)
    if then == "park":                                                # from free control itself
        r.cycle(intent("park"), n=4000)
        assert r.m.mode == "park"
        return
    r.cycle(intent("arm_mode", "stored"))
    assert LEANS + " (A)" in r.cycle(intent("arm_mode", "free"))        # on the path again: no dead end any more
    r.cycle(intent("go"), n=2000)
    assert np.allclose(r.st.present, r.stored.hub)


def test_feet_that_read_off_their_place_open_no_free_control(arm):
    """After Walk the trunk leans by 15 degrees until the settle. A leg that someone touches, or a foot turned under it, is no dead end:
    the park still goes from there."""
    from soduck import library
    r = Standing(arm)
    stand = np.r_[library.stands(library.load()[2])["walking"][0], r.stored.hub[10:]]
    r.m.hold = r.st.present = stand.copy()
    r.m.arm_mode = "free"
    assert r.m.free.leans(stand)
    for feet in (True, False, True):
        r.st.feet_in_tolerance = feet
        for _ in range(3):
            r.cycle(push(-1, 0, 0))
        assert not r.m.free_ready and np.allclose(r.st.present, stand)
    r.st.feet_in_tolerance, r.m.arm_mode = False, "stored"
    assert any(t.startswith("the feet are off their place: hold Y to park") for t in r.cycle(intent("go")))
    r.cycle(intent("park"), n=2500)
    assert r.m.mode == "park"


def test_with_a_critical_battery_the_jaw_opens_through_the_guard_at_its_own_pace(arm):
    """The park that a critical battery starts is refused here. What the jaw holds can still be let go, step by step and checked."""
    r = Standing(arm)
    r.go("13", 600)
    r.tripped(12, 8.0)
    r.cycle(intent("arm_mode", "free"), n=3)
    assert r.m.free_ready
    r.st.battery = "critical"
    r.cycle(n=3)                                                      # no park goes from here
    r.cycle(intent("jaw", "toggle"))
    before, widest = r.st.jaw, 0.0
    for _ in range(200):
        r.cycle()
        widest, before = max(widest, abs(r.st.jaw - before)), r.st.jaw
    assert r.m.mode == "arm" and r.st.jaw > 0.5 and widest <= armlib.JAW_SPEED * LOOP_S + 1e-9


@pytest.mark.parametrize("battery", ["low", "critical"])
def test_a_low_battery_leaves_the_way_out_of_a_dead_end_open(arm, battery):
    """Elsewhere it refuses jogs. Here the stick is the only way to the pad but the stop, which drops the arm."""
    r = Standing(arm)
    r.cycle(intent("arm_mode", "free"))
    r.st.battery = battery if battery == "low" else "ok"
    r.cycle(push(0.5, 0, 0), n=1)
    assert np.allclose(r.st.present, r.stored.hub) or battery == "critical"       # no new jog from the hub
    r = Standing(arm)
    r.go("13", 600)
    on_path = r.st.present.copy()
    r.tripped(12, 8.0)
    r.st.battery = battery
    r.cycle(n=3)
    assert r.m.mode == "arm"
    r.cycle(intent("arm_mode", "free"), n=3)
    assert r.m.arm_mode == "free" and r.m.free_ready
    for _ in range(400):
        if r.m.mode != "arm":
            break                                                     # critical: once a way is there, the park starts by itself
        r.cycle(steer(r, arm, on_path))
    r.cycle(*([] if battery == "critical" else [intent("park")]), n=4000)
    assert r.m.mode == "park"


def test_a_low_battery_ends_the_jog_once_a_checked_way_is_back(arm):
    """The dead end lifts the rule against jogs, and only as long as it is one."""
    r = Standing(arm)
    r.go("13", 600)
    on_path = r.st.present.copy()
    r.tripped(12, 8.0)
    r.st.battery = "low"
    r.cycle(intent("arm_mode", "free"), n=3)
    for _ in range(400):
        if "battery low: no new reach" in r.cycle(steer(r, arm, on_path)):
            break
    assert not r.m._stuck()
    r.cycle(n=50)
    back = r.st.present.copy()
    for _ in range(300):
        r.cycle(push(0, 0, 1))
    assert np.abs(r.st.present - back).max() < math.radians(1)
    assert r.cycle(intent("arm_mode", "stored")) and r.cycle(intent("go"), n=3000) is not None
    assert np.allclose(r.st.present, r.stored.hub)


def test_the_way_back_is_not_searched_for_in_every_cycle_of_a_jog(arm):
    """The search takes milliseconds here and more on the robot, whose whole cycle has 20."""
    r = Standing(arm)
    r.go("13", 600)
    r.tripped(12, 8.0)
    r.st.battery = "low"
    r.cycle(intent("arm_mode", "free"), n=3)
    searched, real = [], r.m._way_to_hub
    r.m._way_to_hub = lambda *a: (searched.append(1), real(*a))[1]
    held = r.st.present.copy()
    for _ in range(100):
        r.cycle(push(0, 0, -1))
    assert np.abs(r.st.present - held).max() > math.radians(5) and 5 <= len(searched) <= 12


def test_a_battery_that_turns_low_ends_a_jog_from_the_hub_and_says_so_once(arm):
    """In the middle of a jog no checked way leads back but the jog's own: that is no dead end."""
    r = Standing(arm)
    r.cycle(intent("arm_mode", "free"))
    for _ in range(100):
        r.cycle(push(1, 0, 0))
    r.st.battery, before = "low", r.st.present.copy()
    said = [t for _ in range(200) for t in r.cycle(push(1, 0, 0))]
    assert said.count("battery low: no new reach") == 1 and np.abs(r.st.present - before).max() < math.radians(2)
    r.cycle()
    assert "battery low: no new reach" in r.cycle(push(1, 0, 0))      # and again at the next push


@pytest.mark.parametrize("what", ["park", "critical at the hub", "critical at a dead end"])
def test_a_park_in_the_middle_of_a_jog_waits_for_the_brake(arm, what):
    """It stopped the goal within one cycle, and at a dead end, where no park goes, again and again under the held stick."""
    r = Standing(arm)
    if what == "critical at a dead end":
        r.go("13", 600)
        r.tripped(12, 8.0)
    r.cycle(intent("arm_mode", "free"))
    goals, said = [r.m.hold.copy()], []
    for k in range(300):
        if k == 60 and what != "park":
            r.st.battery = "critical"
        said += r.cycle(push(0, 0, -1), *([intent("park")] if k == 60 and what == "park" else []))
        goals.append(r.st.present - r.off)
        if r.m.mode == "moving":
            break
    faster = np.abs(np.diff(goals, n=2, axis=0)).max() / LOOP_S ** 2
    assert faster <= math.radians(60.0) * 1.01, math.degrees(faster)
    assert (r.m.mode == "moving") == (what != "critical at a dead end")
    if what == "critical at a dead end":
        assert np.abs(goals[-1] - goals[60]).max() > math.radians(5)   # the jog goes on
        assert sum("battery critical" in t for t in said) == 1       # and the person is told of it once, though the arm is not at rest


def test_a_reach_that_waited_for_the_jaw_does_not_start_on_a_critical_battery(arm):
    r = Standing(arm)
    r.m.selected = r.m.targets.index("27")
    r.st.jaw = 0.9
    ran = set()
    for k in range(3000):
        out = r.m.cycle([intent("go")] if k == 0 else [], r.st)
        r.st.present, r.st.jaw = out.pose.copy(), max(out.jaw, 0.9) if k < 50 else out.jaw       # something holds the jaw open for a second
        if k == 20:
            assert r.m.pending is not None
            r.st.battery = "critical"
        if r.m.mode == "moving":
            ran.add(r.m.player.motion)
    assert r.m.mode == "park" and ran == {r.stored.library["hub_to_park"]}


def test_with_a_critical_battery_b_leaves_time_to_open_the_jaw(arm):
    """The park waits at the hub until the jaw closes. With a finger in it, or an object, X has to open it first, and the park would
    begin again with the next cycle."""
    r = Standing(arm)
    r.m.jaw = r.st.jaw = 0.44

    def cycle(*intents, n=1, held=0.44):
        said = []
        for k in range(n):
            out = r.m.cycle(list(intents) if k == 0 else [], r.st)
            r.st.present, r.st.jaw = out.pose.copy(), max(out.jaw, held)
            said += out.messages
        return out, said
    r.st.battery = "critical"
    out, said = cycle(n=20)
    assert any("empty the gripper" in t for t in said) and out.jaw < 0.1
    out, said = cycle(intent("stop"), n=5)
    assert any("X opens the jaw" in t for t in said)
    out, _ = cycle(intent("jaw", "toggle"), n=100, held=0.0)
    assert out.jaw > 0.8 and r.m.mode == "arm"
    cycle(intent("arm_mode", "stored"), intent("go"), n=20, held=0.0)
    assert r.m.mode == "arm"                                          # nothing else starts meanwhile
    cycle(n=2500, held=0.0)
    assert r.m.mode == "park"                                         # and it goes on by itself


@pytest.mark.parametrize("stance, way", [("study", (-1, 0, 0)), ("27", (1, 0, 0)), ("27", (0, 1, 0)), ("27", (0, 0, -1))])
def test_the_support_kept_at_a_dead_end_does_not_wear_down(arm, stance, way):
    """RB again after a refusal is what a person tries first: each time free control starts from where the last jog was refused."""
    r = Standing(arm, "study")
    if stance == "27":                                                # leaning, with 10.4 mm of support
        r.go("27", 740)
        r.tripped(11, 8.0)
        r.off[:] = 0.0
    else:                                                             # level, on the way back along a jog, which is lost
        r.cycle(intent("arm_mode", "free"))
        for _ in range(150):
            r.cycle(push(0.8, 0, 0))
        r.cycle(n=50)
        r.cycle(intent("arm_mode", "stored"))
        r.cycle(intent("go"), n=40)
        r.cycle(intent("stop"), n=50)
        r.m._free_backs.clear()
    assert r.m._stuck()
    first = [min(there - 0.0005, whole) for there, whole in zip(edges(r.st.present), (armlib.FRONT, armlib.MARGIN))]
    for again in range(6):
        r.cycle(intent("arm_mode", "free"))
        for _ in range(400 if again == 0 else 40):
            if "refused: support margin" in r.cycle(push(*way)):
                break
        r.cycle(*([intent("stop", why="watch")] if again % 2 else []), n=30)
        for now in (r.m.free.keeps, edges(r.st.present)):
            assert all(a >= b - 1e-6 for a, b in zip(now, first))
        r.cycle(intent("arm_mode", "stored"))
    r.m.hold = r.st.present = r.stored.hub.copy()
    r.cycle(intent("arm_mode", "free"))
    assert r.m.free.keeps == (armlib.FRONT, armlib.MARGIN)             # from a hub the whole margin again


def test_a_dead_end_does_not_inherit_the_support_kept_at_an_earlier_one(arm):
    from soduck import library
    stored = library.load()[0]
    poor = stored["study"].library["hub_to_27"].at(740 * LOOP_S)
    poor[11] += math.radians(8.0)
    good, fresh = stored["walking"].hub, armlib.FreeControl(arm)
    fresh.take_over(poor, 0.0, stuck=True)
    fc = armlib.FreeControl(arm)
    fc.take_over(good, 0.0, stuck=True)
    assert min(fc.keeps) > 1.5 * min(fresh.keeps)
    fc.take_over(good, 0.0)                                           # a jog from a hub in between; a stored motion does the same (below)
    fc.take_over(poor, 0.0, stuck=True)
    assert fc.keeps == fresh.keeps                                    # with more than the place has, hardly a step would pass
    r = Standing(arm)
    r.m.free.kept = (0.006, 0.006)
    r.go("27", 10)
    assert r.m.mode == "moving" and r.m.free.kept is None


def test_with_turned_feet_the_toes_still_count_as_the_front_and_the_sides_do_not(arm):
    from soduck import library
    turned = library.load()[0]["walking"].hub.copy()
    turned[0] += math.radians(28.0)                                   # the left hip's yaw: its toes look 28 degrees aside, its sides 62
    turned[5] += math.radians(28.0)
    fc = armlib.FreeControl(arm)
    fc.take_over(turned, 0.0)
    normals = fc.arm.support_n @ fc.arm.basis
    along = normals[:, 0] / np.hypot(normals[:, 0], normals[:, 1])
    front, _ = fc._edges(turned[10:], 0.0)
    assert front.tolist() == (along > 0.6).tolist() and ((along > 0.6) & (along < 0.89)).any() and ((along > 0.2) & (along < 0.6)).any()


@pytest.mark.parametrize("where", ["part way", "in free control", "at the hub"])
def test_b_says_that_x_opens_the_jaw_only_where_it_does(arm, where):
    """Stopped part way along a stored motion the jaw keeps that path's range, which is shut: nobody is to reach for it."""
    r = Standing(arm)
    r.st.battery = "ok"
    if where == "part way":
        r.go("27", 200)
    elif where == "in free control":
        r.cycle(intent("arm_mode", "free"))
        for _ in range(150):
            r.cycle(push(1, 0, 0))
        r.cycle(n=50)
    else:
        r.m.jaw = r.st.jaw = 0.44
        r.m.rest_jaw = r.stored.hub_jaw
    r.st.battery = "critical"
    if where == "at the hub":                                        # the jaw is held open: the park waits
        for _ in range(5):
            out = r.m.cycle([], r.st)
        assert r.m.parking and r.m.mode == "arm"
        r.st.present = out.pose.copy()
    said = r.cycle(intent("stop"), n=60)
    told = [t for t in said if t.startswith("battery critical: the park is tried again in 10 s")]
    assert len(told) == 1 and r.m.mode == "arm"
    before = r.st.jaw
    r.cycle(intent("jaw", "toggle"), n=60)
    assert ("X opens the jaw" in told[0]) == (where == "at the hub")   # in free control the guard decides, and says so
    assert (r.st.jaw > before + 0.3) == (where != "part way")


def test_only_a_person_makes_the_park_of_a_critical_battery_wait(arm):
    """A trip has no hand that opens the jaw: the park goes on with the next cycle, as it did."""
    for why, waits in ((None, True), ("watch", False)):
        r = Standing(arm)
        r.st.battery = "critical"
        r.cycle(n=100)
        assert r.m.mode == "moving"
        said = r.cycle(intent("stop", why=why), n=50)
        assert any("the park is tried again in 10 s" in t for t in said) == waits
        assert r.m.mode == ("arm" if waits else "moving")
        r.cycle(n=2500)
        assert r.m.mode == "park"


def test_a_on_the_way_back_does_not_pause_the_arm_of_a_critical_battery_and_says_what_does(arm):
    """It is on its way to its pad already. Paused there it would hold itself up on the last of the pack."""
    for asked in ("pause", "go"):
        r = Standing(arm)
        r.go("13")
        r.cycle(intent("go"), n=40)
        assert r.m.mode == "moving" and not r.m.outward
        r.st.battery = "critical"
        said = r.cycle(n=5)
        assert said.count("battery critical: the arm parks after this motion") == 1
        said = r.cycle(intent(asked)) + r.cycle(n=5)
        assert said.count("battery critical: the arm goes on, for it parks after this motion. B stops it") == 1, said
        assert r.m.mode == "moving" and not r.m.player.paused
        r.cycle(n=2500)
        assert r.m.mode == "park"


def test_one_better_reading_does_not_shorten_the_time_that_b_gives(arm):
    """The pack reads 6.6 V once and 6.5 again: one step of the reading, with a hand at the open jaw."""
    r = Standing(arm)
    r.st.battery, r.st.jaw = "critical", 0.44
    r.m.jaw, r.m.rest_jaw = 0.44, r.stored.hub_jaw
    r.st.present = r.m.cycle([], r.st).pose.copy()
    r.cycle(intent("stop"), n=100)
    r.st.battery = "low"
    r.cycle(n=50)
    r.st.battery = "critical"
    r.cycle(n=300)                                                   # nine of the ten seconds
    assert r.m.mode == "arm" and not r.m.parking
    r.cycle(n=80)
    assert r.m.parking or r.m.mode == "moving"


@pytest.mark.parametrize("pushes", [5, 10, 15])
def test_jogged_back_to_the_path_in_short_pushes_the_arm_parks(arm, pushes):
    """The path is often within 2 degrees of where the last park was refused, and there no other was tried."""
    r = Standing(arm)
    r.go("13", 600)
    r.tripped(12, 8.0)
    r.off[:] = 0.0
    r.st.present = r.m.hold.copy()
    path = r.m.stopped.postures
    there = min(path, key=lambda p: np.abs(p - r.m.hold).max())
    r.st.battery = "critical"
    r.cycle(n=5)
    r.cycle(intent("arm_mode", "free"), n=3)
    for _ in range(80):
        for _ in range(pushes):
            if r.m.mode == "arm" and not r.m.parking:
                r.cycle(steer(r, arm, there))
        r.cycle(n=50)
        if r.m.mode != "arm" or not r.m._stuck():
            break
    assert r.m.mode != "arm" or not r.m._stuck()
    r.cycle(n=200)
    assert r.m.mode in ("moving", "park")


def test_a_jog_that_crosses_the_path_is_caught_there(arm):
    """Close to where the park was refused too: a second later a jog would be past it again."""
    r = Standing(arm)
    r.go("13", 600)
    r.tripped(14, 2.5)
    r.off[:] = 0.0
    r.st.present = r.m.hold.copy()
    there = min(r.m.stopped.postures, key=lambda p: np.abs(p - r.m.hold).max())
    assert r.m._stuck()
    r.st.battery = "critical"
    r.cycle(n=5)
    r.cycle(intent("arm_mode", "free"), n=3)
    back = None
    for k in range(400):
        r.cycle(steer(r, arm, there))
        if r.m.parking or r.m.mode != "arm":
            break
        if back is None and not r.m._stuck():
            back = k
    assert (r.m.parking or r.m.mode != "arm") and (back is None or k - back <= 12), (back, k)


def test_an_arm_that_comes_back_to_the_hub_by_a_little_parks_too(arm):
    """With the feet off their place no way leads to the hub, but at the hub the park needs none."""
    r = Standing(arm)
    r.st.feet_in_tolerance = False
    r.m.hold = r.stored.hub.copy()
    r.m.hold[11] += math.radians(3.0)
    r.st.present, r.st.battery = r.m.hold.copy(), "critical"
    said = r.cycle(n=60)
    assert r.m.mode == "arm" and not r.m.parking and "battery critical: parking" in said
    r.m.hold = r.m.hold.copy()
    r.m.hold[11] -= math.radians(1.5)                                # as a jog leaves it
    r.st.present = r.m.hold.copy()
    r.cycle(n=60)
    assert r.m.mode == "moving"


def test_an_arm_that_comes_back_to_its_path_by_a_little_parks_too(arm):
    """Held 2.5 degrees off its path the park is refused; 1.5 degrees off there is a way, but the arm has moved by one degree only."""
    r = Standing(arm)
    r.go("13", 600)
    r.cycle(intent("stop"), n=600)                                   # and the ten seconds that B gives
    r.off[14] = math.radians(2.5)
    r.st.present = r.m.hold + r.off
    r.st.battery = "critical"
    r.cycle(n=200)
    assert r.m.mode == "arm"
    r.off[14] = math.radians(1.5)
    r.cycle(n=100)
    assert r.m.mode == "moving"


def test_a_park_that_is_refused_with_a_way_open_is_not_tried_in_every_second(arm):
    """Lifted or not, with the feet off their place: the message comes once, or it would hide every other."""
    r = Standing(arm)
    r.m.library = {k: v for k, v in r.m.library.items() if k != "hub_to_park"}
    r.st.battery = "critical"
    said = r.cycle(n=1000)
    assert r.m.mode == "arm" and sum(t == "battery critical: parking" for t in said) == 1


def test_at_a_critical_battery_a_press_that_starts_nothing_is_answered(arm):
    r = Standing(arm)
    r.st.battery = "critical"
    r.cycle(intent("stop"), n=5)
    for press in (intent("go"), intent("mode", "walk"), intent("stance", "study")):
        assert "battery low: no new reach" in r.cycle(press) and r.m.mode == "arm"


def test_a_park_does_not_open_the_jaw_that_the_guard_holds(arm):
    """Asked open at a dead end the jaw follows at the guard's pace. The press on Y sent it the whole way in one cycle."""
    r = Standing(arm)
    r.go("13", 600)
    r.tripped(12, 8.0)
    r.cycle(intent("arm_mode", "free"), n=3)
    r.cycle(intent("jaw_to", 1.5))
    sent = [r.cycle(intent("park")) and r.st.jaw] + [r.cycle() is not None and r.st.jaw for _ in range(20)]
    assert max(np.abs(np.diff([0.0] + sent))) <= 2 * armlib.JAW_SPEED * LOOP_S + 1e-9


@pytest.mark.parametrize("press", [("mode", "walk"), ("stance", "study")])
def test_a_press_that_a_jog_cannot_follow_does_not_jerk_the_arm(arm, press):
    """Refused, it held the goal still for one cycle in the middle of the jog; taken, it ended the jog within one."""
    r = Standing(arm)
    r.cycle(intent("arm_mode", "free"))
    goals, said = [r.m.hold.copy()], []
    for k in range(150):
        said += r.cycle(push(0, 0, -1), *([intent(*press)] if k == 60 else []))
        goals.append(r.st.present.copy())
    faster = np.abs(np.diff(goals, n=2, axis=0)).max() / LOOP_S ** 2
    assert faster <= math.radians(60.0) * 1.01, math.degrees(faster)
    assert "the arm still moves: press B, or wait, then again" in said and r.m.mode == "arm"


def test_b_against_a_park_gives_its_time_whatever_the_battery_reads_just_then(arm):
    """The pack read 6.6 V in the second in which B was pressed, and the arm set off again within the next."""
    r = Standing(arm)
    r.st.battery = "critical"
    r.cycle(n=60)
    assert r.m.mode == "moving"
    r.st.battery = "low"
    said = r.cycle(intent("stop"), n=60)
    assert r.m.mode == "arm" and not any("critical" in t for t in said)
    r.st.battery, stands = "critical", r.st.present.copy()
    r.cycle(n=400)
    assert r.m.mode == "arm" and np.array_equal(r.st.present, stands)
    r.cycle(n=100)
    assert r.m.mode != "arm" or r.m.parking


@pytest.mark.parametrize("after", [40, 250])
def test_b_gives_its_time_though_the_battery_turns_critical_only_afterwards(arm, after):
    r = Standing(arm)
    r.go("13", 150)
    r.cycle(intent("stop"), n=after)
    r.st.battery, stands = "critical", r.st.present.copy()
    said = r.cycle(n=490 - after)
    assert r.m.mode == "arm" and np.array_equal(r.st.present, stands)
    assert len(said) == 1 and said[0].startswith("battery critical: the park is tried again in ")
    r.cycle(n=80)
    assert r.m.mode == "moving"


def test_a_stop_typed_while_the_link_is_lost_gives_its_time_too(arm):
    """The gamepad's own buttons do not count until its link is confirmed, but the terminal's stop does."""
    r = Standing(arm)
    r.go("13", 150)
    r.cycle(intent("stop"), n=100)                                   # at rest part way
    r.cycle(n=600)                                                   # the time that this B gave is over
    assert r.m.mode == "arm"
    r.st.link_lost, r.st.battery = True, "critical"
    said = r.cycle(n=100) + r.cycle(intent("stop"), n=25)
    assert not any("tried again" in t for t in said)                 # nothing sets off while the link is lost
    r.st.link_lost, stands = False, r.st.present.copy()
    said = r.cycle(n=450)
    assert r.m.mode == "arm" and np.array_equal(r.st.present, stands)
    assert said == ["battery critical: the park is tried again in 10 s", "stopped: holding"]
    r.cycle(n=80)
    assert r.m.mode == "moving"


def test_a_stop_in_the_same_cycle_as_a_trip_gives_its_time_too(arm):
    r = Standing(arm)
    r.go("13", 150)
    r.cycle(intent("stop"), n=700)                                   # at rest part way, and the time that this B gave is over
    r.st.battery = "critical"
    said = r.cycle(intent("stop", why="command line"), intent("stop", why="watch"), n=480)
    assert r.m.mode == "arm" and "battery critical: the park is tried again in 10 s" in said
    r.cycle(n=50)
    assert r.m.mode == "moving"


def test_no_park_is_promised_while_a_trip_lasts(arm):
    """A servo that stays too hot, or a silent sensor, sends a stop in every cycle, and no park sets off meanwhile."""
    r = Standing(arm)
    r.go("13", 150)
    r.cycle(intent("stop"), n=700)
    r.st.battery, said = "critical", []
    for k in range(200):
        said += r.cycle(*([intent("stop")] if k == 5 else []), intent("stop", why="watch"))
    assert not any("tried again" in t for t in said)
    said = r.cycle(n=290)                                            # over: now it is told, and the ten seconds still count
    assert r.m.mode == "arm" and sum("the park is tried again in" in t for t in said) == 1
    r.cycle(n=60)
    assert r.m.mode == "moving"


def test_no_park_is_promised_on_the_stand_of_stage_2(arm):
    r = Standing(arm, "study")
    r.st.fixture, r.st.battery = "study", "critical"
    assert not any("tried again" in t for t in r.cycle(intent("stop"), n=1000)) and r.m.mode == "arm"


@pytest.mark.parametrize("critical_from, let_go", [(0, 460), (0, 495), (25, 480), (490, 0)])
def test_the_arm_never_sets_off_after_b_without_two_seconds_notice(arm, critical_from, let_go):
    r = Standing(arm)
    r.go("13", 150)
    r.cycle(intent("stop"), n=700)
    told = sets_off = None
    for k in range(1500):
        r.off[13] = math.radians(9) if k < let_go else 0.0           # a hand holds the arm off its path until then
        r.st.present = r.m.hold + r.off if r.m.mode == "arm" else r.st.present
        r.st.battery = "critical" if k >= critical_from else "ok"
        said = r.cycle(*([intent("stop")] if k == 0 else []))
        told = k if any("tried again in 2 s" in t for t in said) else told
        if r.m.mode == "moving":
            sets_off = k
            break
    assert told is not None and sets_off is not None and 95 <= sets_off - told <= 105


def test_a_park_typed_as_the_link_comes_back_is_answered(arm):
    r = Standing(arm)
    r.go("13", 100)
    r.st.link_lost = True
    r.cycle(intent("stop"), n=50)
    r.st.link_lost = False
    said = r.cycle(intent("park"))
    assert "parking" in said and "parking cancelled" in said


def test_a_stop_typed_while_a_lost_link_pauses_a_reach_ends_the_reach(arm):
    """It is carried out when the link is back: the next A goes to the hub, as after any stop, and not on to the target."""
    r = Standing(arm)
    r.go("13", 100)
    r.st.link_lost = True
    r.cycle(n=100)
    r.cycle(intent("stop"), n=50)
    r.st.link_lost, stands = False, r.st.present.copy()
    said = r.cycle(n=50)
    assert r.m.mode == "arm" and "stopped: holding" in said and np.allclose(r.st.present, stands, atol=math.radians(0.1))
    assert "back to the hub first: press A again there" in r.cycle(intent("go"), n=2000)
    assert np.allclose(r.st.present, r.stored.hub)


def test_the_time_that_b_gives_runs_on_while_the_arm_moves(arm):
    r = Standing(arm)
    r.cycle(intent("stop"))
    r.m.selected = r.m.targets.index("13")
    r.cycle(intent("go"))
    arrives = next(k for k in range(2, 2000) if r.cycle() is not None and r.m.mode == "arm")
    r.st.battery = "critical"
    parks = next(k for k in range(arrives, 3000) if r.cycle() is not None and r.m.mode == "moving")
    assert parks <= max(arrives, 500) + 5


def test_the_wait_is_told_where_the_park_goes_with_the_legs_as_walk_left_them(arm):
    r = Standing(arm)
    legs = r.stored.hub.copy()
    legs[[2, 7]] += math.radians(4) * np.array([1, 1 if abs(legs[2] - legs[7]) < 0.3 else -1])
    r.m.mode = "walk"
    r.st = type(r.st)(present=legs, jaw=r.m.jaw_open, stance="none", feet_in_tolerance=False, standing_still=True, battery="critical")
    for k in range(200):                                             # an object keeps the jaw 20 degrees open: the park waits for it
        r.cycle(*([intent("park")] if k == 0 else []))
        r.st.jaw = max(r.st.jaw, math.radians(20))
    said = r.cycle(intent("stop"), n=480)
    assert r.m.mode == "arm" and any("the park is tried again in 10 s" in t for t in said)
    r.cycle(n=60)
    assert r.m.mode == "moving"


def test_the_wait_is_told_once_a_hand_lets_the_arm_go(arm):
    r = Standing(arm)
    r.go("13", 150)
    r.cycle(intent("stop"), n=700)
    r.st.battery, r.off[13] = "critical", math.radians(9)
    r.st.present = r.st.present + r.off
    said = r.cycle(intent("stop"), n=100)                            # no way goes from where the hand holds it
    assert not any("tried again" in t for t in said)
    r.off[13] = 0.0
    said = r.cycle(n=380)
    assert r.m.mode == "arm" and sum("the park is tried again in" in t for t in said) == 1
    r.cycle(n=60)
    assert r.m.mode == "moving"


def test_b_against_a_reach_gives_its_time_too_where_the_pack_wavers(arm):
    r = Standing(arm)
    r.go("13", 100)
    r.st.battery = "critical"
    r.cycle(n=50)
    r.st.battery = "low"
    r.cycle(intent("stop"), n=100)
    r.st.battery, stands = "critical", r.st.present.copy()
    said = r.cycle(n=380)
    assert r.m.mode == "arm" and np.array_equal(r.st.present, stands)
    assert said == ["battery critical: the park is tried again in 8 s; until then X opens the jaw"]          # said now, for at B, 2 s ago, it was not critical
    r.cycle(n=100)
    assert r.m.mode == "moving"


def test_a_park_that_waits_for_the_jaw_ends_once_a_hand_moves_the_arm(arm):
    """It said that something holds the arm off its path 50 times a second."""
    r = Standing(arm)
    r.go("13", 150)
    r.cycle(intent("stop"), n=60)

    def cycle(*intents, n=1):
        said = []
        for k in range(n):
            out = r.m.cycle(list(intents) if k == 0 else [], r.st)
            r.st.present, r.st.jaw = out.pose + r.off, max(out.jaw, math.radians(20.0))
            said += out.messages
        return said
    r.st.jaw = math.radians(20.0)
    said = cycle(intent("park"), n=50)
    assert r.m.parking and any(t.startswith("waiting for the jaw") for t in said), said
    r.off[14] = math.radians(6.0)
    said = cycle(n=100)
    assert len(said) == 1 and said[0].startswith("held off its path") and not r.m.parking, said


def test_b_against_a_park_that_waits_for_the_jaw_does_not_spring_it_open(arm):
    """The jaw was opened there under free control, and B went back to that range: 52 degrees in one cycle, on what is in it."""
    r = Standing(arm)
    r.cycle(intent("park"), n=100)
    r.cycle(intent("stop"), n=60)
    assert r.m.mode == "arm" and r.m.stopped is not None
    r.cycle(intent("arm_mode", "free"), n=3)
    r.cycle(intent("jaw", "toggle"), n=100)
    r.cycle(intent("arm_mode", "stored"), n=3)
    assert r.st.jaw > 0.5
    goals = []
    for k in range(60):
        out = r.m.cycle([intent("park")] if k == 0 else [intent("stop")] if k == 20 else [], r.st)
        r.st.present, r.st.jaw = out.pose.copy(), max(out.jaw, 0.4)
        goals.append(out.jaw)
    assert r.m.mode == "arm" and not r.m.parking and goals[19] < 0.05
    assert max(goals[20:]) < 0.05, max(goals[20:])


def test_a_refused_park_does_not_loosen_the_grip(arm):
    """Something in the jaw holds it 15 degrees open. Free control started again from that reading, so the goal let go for a moment."""
    r = Standing(arm)
    r.go("13", 600)
    r.tripped(12, 8.0)
    r.off[:] = 0.0
    r.st.present = r.m.hold.copy()
    goals = []

    def cycle(*intents, n=1):
        for k in range(n):
            out = r.m.cycle(list(intents) if k == 0 else [], r.st)
            r.st.present, r.st.jaw = out.pose.copy(), max(out.jaw, math.radians(15.0))
            goals.append(out.jaw)
    cycle(n=2)
    cycle(intent("arm_mode", "free"), n=30)
    goals.clear()
    cycle(intent("park"), n=60)
    r.st.battery = "critical"
    cycle(n=200)
    assert r.m.mode == "arm" and max(goals) < math.radians(1.0), math.degrees(max(goals))


def test_a_hand_on_the_arm_does_not_make_the_park_repeat_itself(arm):
    """The goal is back on the path, but the arm reads beside it: the park was tried again in every cycle, and only B still worked."""
    r = Standing(arm)
    r.go("13", 600)
    r.tripped(14, 2.5)
    r.off[:] = 0.0
    r.st.present = r.m.hold.copy()
    there = min(r.m.stopped.postures, key=lambda p: np.abs(p - r.m.hold).max())
    r.st.battery = "critical"
    r.cycle(n=5)
    r.cycle(intent("arm_mode", "free"), n=3)
    r.off[14] = math.radians(-6.0)
    said = [t for _ in range(300) for t in r.cycle(steer(r, arm, there))]
    assert r.m.mode == "arm" and not r.m._stuck()
    assert sum(t == "battery critical: parking" for t in said) <= 3


def test_x_is_named_only_where_the_jaw_is_the_ranges_own(arm):
    """Just off the hub on the way to the pad: near the hub, but on a path that was checked with the jaw shut."""
    r = Standing(arm)
    r.st.battery = "critical"
    for _ in range(200):
        r.cycle()
        if r.m.mode == "moving":
            break
    r.cycle(n=8)
    r.cycle(intent("stop"), n=30)
    assert r.m.mode == "arm" and np.abs(r.st.present - r.m.hub).max() < math.radians(2)
    said = r.cycle(intent("stop"))
    before = r.st.jaw
    r.cycle(intent("jaw", "toggle"), n=60)
    assert any("in 10 s" in t for t in said)
    assert any("X opens the jaw" in t for t in said) == (r.st.jaw > before + 0.3), (said, r.st.jaw)


def test_beside_the_hub_in_free_control_x_is_not_said_to_open(arm):
    """There the guard decides, and with less room than at the hub it may refuse."""
    r = Standing(arm)
    r.cycle(intent("arm_mode", "free"), n=3)
    for _ in range(7):
        r.cycle(push(0, 0, -1))
    r.cycle(n=30)
    off = np.abs(r.m.hold - r.stored.hub).max()
    assert math.radians(0.3) < off < math.radians(2)
    r.m.rest_jaw, r.m.free_ready, r.st.battery = (0.0, 1.3), False, "critical"
    said = r.cycle(intent("stop"))
    assert any("in 10 s" in t for t in said) and not any("X opens" in t for t in said)


def test_a_jaw_that_x_would_close_is_not_said_to_open(arm):
    """X goes to the other end: from more than half open it closes."""
    r = Standing(arm)
    r.st.battery = "critical"
    r.m.jaw, r.m.rest_jaw = 0.0, r.stored.hub_jaw
    assert any("X opens the jaw" in t for t in r.cycle(intent("stop"), n=5))
    top = min(r.m.jaw_open, r.stored.hub_jaw[1])
    r.cycle(intent("jaw_to", max(r.m.jaw_open / 2 + 0.05, top - 0.35)), n=60)
    said, before = r.cycle(intent("stop")), r.st.jaw
    r.cycle(intent("jaw", "toggle"), n=60)
    assert r.st.jaw < before and not any("X opens the jaw" in t for t in said)


def test_no_park_is_promised_where_none_goes(arm):
    r = Standing(arm)
    r.go("13", 600)
    r.tripped(12, 8.0)
    r.off[:] = 0.0
    r.st.present = r.m.hold.copy()
    r.st.battery = "critical"
    r.cycle(n=5)
    said = r.cycle(intent("stop"), n=5)
    assert "stopped: holding" in said and not any("in 10 s" in t for t in said)


@pytest.mark.parametrize("press", [("mode", "walk"), ("stance", "study")])
def test_a_press_while_the_jaw_opens_does_not_hurry_it(arm, press):
    """At rest in free control: for one cycle the jaw was sent where it had been asked to, 46 degrees on."""
    r = Standing(arm)
    r.st.jaw_open = False                                            # it does not read open yet, so Walk is refused
    r.cycle(intent("arm_mode", "free"), n=3)
    r.cycle(intent("jaw", "toggle"), n=5)
    goals = [r.st.jaw]
    for k in range(10):
        r.cycle(*([intent(*press)] if k == 2 else []))
        goals.append(r.st.jaw)
    assert 0.0 < goals[0] < 0.3 and np.abs(np.diff(goals)).max() <= armlib.JAW_SPEED * LOOP_S * 1.01, goals


def test_on_stage_2s_fixture_no_park_is_tried(arm):
    """The supply reads low there, and the pad is out of bounds: the park was started and cancelled 25 times a second."""
    r = Standing(arm, "study")
    r.st.fixture, r.st.battery = "study", "critical"
    said = r.cycle(n=200)
    assert not any("parking" in t for t in said) and r.m.mode == "arm" and np.allclose(r.st.present, r.stored.hub)


def test_a_critical_battery_tries_the_park_again_after_it_was_charged(arm):
    r = Standing(arm)
    r.go("13", 600)
    r.tripped(12, 8.0)
    for _ in range(2):
        r.st.battery = "critical"
        assert r.cycle(n=20).count("battery critical: parking") == 1
        r.st.battery = "ok"
        r.cycle(n=5)


def test_the_jaw_does_not_move_with_the_park_that_a_critical_battery_tries(arm):
    """The park is refused here, and free control's guard has not seen where the jaw was asked to go in the same cycle."""
    r = Standing(arm)
    r.go("13", 600)
    r.tripped(12, 8.0)
    r.cycle(intent("arm_mode", "free"), n=3)
    before, r.st.battery = r.st.jaw, "critical"
    for k in range(5):
        r.cycle(*([intent("jaw_to", 1.5)] if k == 0 else []))
        assert abs(r.st.jaw - before) <= armlib.JAW_SPEED * LOOP_S + 1e-9
        before = r.st.jaw


def test_a_jog_never_keeps_less_than_the_guards_own_margin(arm):
    from soduck import library
    poor = library.load()[0]["study"].library["hub_to_27"].at(740 * LOOP_S)
    fc = armlib.FreeControl(arm)
    for deg in np.arange(8.0, 40.0, 0.1):
        q = poor.copy()
        q[11] += math.radians(deg)
        guard_ = armlib.load_arm()
        guard_.set_stance(q[:10])
        if guard_.balance(*guard_.fk(q[10:], 0.0))[0] < 0.0053:
            break
    fc.take_over(q, 0.0, stuck=True)
    assert min(edges(q)) < 0.0055 and min(fc.keeps) == 0.005 == fc.arm.margin_min
    q[11] += math.radians(3.0)                                        # and where there is less than that to start with
    for _ in range(2):
        fc.take_over(q, 0.0, stuck=True)
        assert min(edges(q)) < 0.005 and min(fc.keeps) == 0.005


def test_an_arm_and_feet_off_their_place_name_what_holds_the_arm(arm):
    """The feet's own message is for an arm at the carry posture, where the park still goes."""
    r = Standing(arm)
    r.go("13", 600)
    r.cycle(intent("stop"), n=50)
    r.st.feet_in_tolerance, r.off[12] = False, math.radians(8.0)
    r.st.present = r.m.hold + r.off
    assert any(t.startswith("held off its path: clear what holds the arm or a leg") for t in r.cycle(intent("go")))


def leaning(arm, arm_mode, off_deg=0.0, jaw=0.9):
    """A mode machine that holds at a reach which leans the trunk by 18 degrees, as a stop leaves it, the arm off_deg off its path."""
    from soduck import library
    from soduck.modes import ModeMachine, Status
    walking = library.load()[0]["walking"]
    m = ModeMachine(sets={"walking": walking}, free=armlib.FreeControl(arm))
    there = walking.library["hub_to_13"].at(1e9).copy()
    there[10] += math.radians(off_deg)
    m.mode, m.arm_mode, m.hold, m.jaw, m.rest_jaw, m.stopped = "arm", arm_mode, there.copy(), jaw, None, walking.library["hub_to_13"]
    m._jaw_sent = jaw
    return m, Status(present=there.copy(), jaw=jaw, stance="walking"), walking


def test_where_free_control_may_not_start_the_jaw_stays_where_it_was(arm):
    """Out of a walk that was stopped before its legs settled the mode is free control's, its guard checks nothing yet, and no
    stored motion has given the jaw a range: a typed `jaw 150` went out as it was."""
    from soduck import gamepad as gp
    m, st, _ = leaning(arm, "free")
    for _ in range(20):
        out = m.cycle([gp.Intent("jaw_to", math.radians(150.0))], st)
        assert out.jaw == pytest.approx(0.9) and np.allclose(out.pose, st.present)


def test_a_push_of_the_stick_is_told_again_and_names_the_buttons_that_work(arm):
    from soduck import gamepad as gp
    m, st, walking = leaning(arm, "free")
    push = gp.Intent("jog", {"move": (0.0, 0.0, 1.0), "turn": (0.0, 0.0, 0.0)})
    told = "the trunk leans too far for free control: back to the hub first (RB, then A)"
    assert told in m.cycle([push], st).messages and told not in m.cycle([push], st).messages
    m.cycle([], st)
    assert told in m.cycle([push], st).messages
    m.cycle([gp.Intent("arm_mode", "stored")], st)                    # RB, then A
    m.cycle([gp.Intent("go")], st)
    for _ in range(4000):
        out = m.cycle([], st)
        st.present, st.jaw = out.pose.copy(), out.jaw
    assert np.allclose(st.present, walking.hub)


def test_letting_go_of_the_stick_brakes_to_a_stop(arm, stored):
    fc, _ = free_from(arm, stored)
    for _ in range(40):
        fc.step({"move": (0.0, 0.0, 1.0), "turn": (0.0, 0.0, 0.0)}, 0.0)
    assert fc.moving
    poses = [fc.posture()]
    for _ in range(100):
        poses.append(fc.step(ZERO, 0.0)[0])
        if not fc.moving:
            break
    assert not fc.moving
    q = np.array(poses)[:, 10:]
    assert np.abs(np.diff(q, n=2, axis=0)).max() / LOOP_S ** 2 <= MAX_ACCEL * (1 + 1e-6)
    still = fc.posture()
    fc.step(ZERO, 0.0)
    assert np.allclose(fc.posture(), still)


def test_the_way_back_retraces_the_jog_and_keeps_the_limits(arm, stored):
    fc, start = free_from(arm, stored)
    assert fc.way_back() is None
    for i in range(150):
        fc.step({"move": (0.0, 0.6, 0.6) if i < 100 else (0.0, 0.0, 0.0), "turn": (0.0, 0.0, 0.0)}, 0.4)
    back = fc.way_back()
    s = back.samples(LOOP_S)
    assert np.allclose(s[0], fc.posture()) and np.allclose(s[-1], start)
    assert back.jaw_at(0.0) == pytest.approx(fc.jaw) and back.jaw_at(back.duration) == pytest.approx(0.0)
    assert np.abs(np.diff(s, axis=0)).max() / LOOP_S <= MAX_SPEED * 1.001
    assert np.abs(np.diff(s, n=2, axis=0)).max() / LOOP_S ** 2 <= MAX_ACCEL * 1.001
    for pose, jaw in fc.trail:                                         # each point was accepted
        Rs, ps = arm.fk(pose[10:], jaw)
        assert arm.check(pose[10:], jaw, Rs, ps, armlib.CLEARANCE)[0]


def test_a_long_jogs_way_back_keeps_to_where_the_arm_was(arm, stored):
    """Twenty minutes of the stick held over, in ever new places: no two points of the way back stand further apart than a degree."""
    fc, start = free_from(arm, stored)
    wide = np.array([1.0, 0.8, 0.6, 0.9, 0.7, 0.5])
    was = [start]
    for n in range(1, 60000):
        t = n * 0.004                                                  # as if jogged: up to 0.3 degrees a cycle
        here = start.copy()
        here[10:] += np.sin(t * (1 + 0.1 * np.arange(6))) * wide * min(1.0, n / 2000) + 0.002
        fc._keep(here, 0.3 * math.sin(0.7 * t))
        was.append(here)
    points = np.array([p for p, _ in fc.trail])
    apart = np.degrees(np.abs(np.diff(points, axis=0)).max(axis=1))
    assert apart.max() < 1.0 and np.degrees(np.abs(np.diff([j for _, j in fc.trail]))).max() < 1.0
    assert np.allclose(points[0], start) and np.degrees(np.abs(points[-1] - was[-1])).max() < 0.3
    assert len(points) < len(was) * 0.7                                # and every other one is gone
    fc.legs, fc.jogger.q = was[-1][:10], was[-1][10:]
    back = fc.way_back()
    assert np.allclose(back.postures[0], was[-1]) and np.allclose(back.postures[-1], start)
    assert fc.way_back() is back                                       # on the Pi it takes a while: made once, and not in every cycle of a wait
    fc._keep(was[-2000], 0.0)
    assert fc.way_back() is not back
    fc.jogger.q = was[-2000][10:]
    assert np.allclose(fc.way_back().postures[0], was[-2000])


@pytest.mark.parametrize("stuck", [False, True])
def test_a_jog_ends_where_its_way_back_gets_too_long_but_not_out_of_a_dead_end(arm, stored, stuck, monkeypatch):
    """Without an end the way back took half an hour after twenty minutes, and the Pi seconds to work out, with the loop at rest."""
    monkeypatch.setattr(armlib, "TRAIL_FULL", 60)
    fc, start = free_from(arm, stored)
    fc.take_over(start, 0.0, stuck=stuck)
    told, longest = [], 0
    for n in range(600):
        way = 1.0 if n % 200 < 100 else -1.0                           # to and fro, never quite through where it began
        here, jaw, refused = fc.step({"move": (0.0, 0.5 * way, 0.5 * way + 0.05), "turn": (0.0, 0.0, 0.0)}, 0.0)
        told.append(refused)
        longest = max(longest, len(fc.trail))
    assert longest <= 60 + 10
    if stuck:
        assert armlib.TOO_LONG not in told
        return
    assert told[-1] == armlib.TOO_LONG and not fc.moving and np.allclose(fc.posture(), here)
    assert np.allclose(fc.way_back().postures[-1], start)
    assert fc.step({"move": (0.0, 0.0, 0.0), "turn": (0.0, 0.0, 0.0)}, 0.2)[2] is None         # said for a push of the stick, not for the jaw
    from conftest import ROBOT
    assert armlib.TOO_LONG in (ROBOT / "OPERATOR.md").read_text(encoding="utf-8")


def test_the_trail_restarts_back_where_the_jog_began(arm, stored):
    fc, start = free_from(arm, stored)
    for _ in range(30):
        fc.step({"move": (0.0, 0.0, 0.5), "turn": (0.0, 0.0, 0.0)}, 0.0)
    assert len(fc.trail) > 1
    fc.jogger.q = start[10:].copy()             # as if jogged back by hand
    fc.jogger.last_dq[:] = 0.0
    fc._keep(fc.posture(), fc.jaw)
    assert len(fc.trail) == 1


# ------------------------------------------------------------------ feet and centre of mass
def test_feet_offset_and_stance(arm, stored):
    legs = stored[0][:10]
    feet = armlib.feet_offset(arm, legs, legs)
    assert feet[0] == pytest.approx(0.0, abs=1e-9) and feet[1] == pytest.approx(0.0, abs=1e-6)
    moved = legs.copy()
    moved[0] += math.radians(4.0)                                      # left hip yaw
    mm, deg = armlib.feet_offset(arm, moved, legs)
    assert deg == pytest.approx(4.0, abs=0.5) and mm > 0
    hubs = {"study": legs, "walking": moved}
    assert armlib.stance_of(arm, legs, hubs, (5.0, 3.0)) == "study"
    assert armlib.stance_of(arm, moved, hubs, (5.0, 3.0)) == "walking"
    assert armlib.stance_of(arm, legs, {"walking": moved}, (5.0, 3.0)) is None
    near = moved.copy()
    near[0] += math.radians(0.5)                                       # half a degree off the walking hub
    assert armlib.stance_of(arm, near, hubs, (5.0, 3.0)) == "walking"
    assert armlib.stance_of(arm, near, hubs, {"study": (5.0, 3.0), "walking": (5.0, 0.1)}) is None   # each stance its own


def test_head_inputs_are_zero_without_a_contract_and_follow_one(arm, stored):
    q = stored[0][10:]
    assert np.array_equal(HeadInputs.load(None).values(arm, q), np.zeros(4))
    centre, mass = arm_centre(arm, q)
    assert mass == pytest.approx(float(arm.m.sum()))
    contract = {"inputs": [["x", 1.0, 0.0], ["y", 2.0, 0.0], ["z", 1.0, 0.1], ["zero", 0.0, 0.0]]}
    values = HeadInputs(contract).values(arm, q)
    assert np.allclose(values, [centre[0], 2 * centre[1], centre[2] + 0.1, 0.0])
    with pytest.raises(ValueError):
        HeadInputs({"inputs": [["x", 1, 0]] * 3})
    with pytest.raises(ValueError):
        HeadInputs({"inputs": [["speed", 1, 0]] * 4})
    with pytest.raises(ValueError):
        HeadInputs({"inputs": [["x", 1, 0]] * 4, "units": "mm"})



def free_machine(arm, stored):
    """A mode machine at the walking hub, where the trunk is level, with the real free control, in free control."""
    from soduck import gamepad as gp
    from soduck import library
    from soduck.modes import ModeMachine, Status
    from soduck.motions import Motion
    fc, q = free_from(arm, [np.array(library.load()[0]["walking"].hub, float)])
    park = q.copy()
    park[10:] += 0.2
    m = ModeMachine({"hub_to_park": Motion([q, park])}, q, park, free=fc, hub_jaw=(0.0, 1.71))
    st = Status(present=q.copy(), jaw=0.0)

    def cycle(intents=(), **status):
        for k, v in status.items():
            setattr(st, k, v)
        out = m.cycle(list(intents), st)
        if out.pose is not None:
            st.present = out.pose.copy()
        if out.jaw is not None:
            st.jaw = out.jaw
        return out

    cycle([gp.Intent("start")])
    m.arm_mode = "free"
    return m, st, cycle, q, park, gp


def jog(cycle, gp, n, move=(0.0, 0.0, 0.5)):
    for _ in range(n):
        cycle([gp.Intent("jog", {"move": move, "turn": (0.0, 0.0, 0.0)})])
    for _ in range(40):
        cycle([gp.Intent("jog", ZERO)])


def park_from_here(m, cycle, gp):
    said = []
    for intents in [[gp.Intent("park")]] + [[]] * 3000:
        said += cycle(intents).messages
        if m.mode == "park":
            break
    return said


def test_rb_into_stored_motions_keeps_the_way_back_along_the_jog_and_the_jaw_where_it_was(arm, stored):
    m, st, cycle, q, park, gp = free_machine(arm, stored)
    jog(cycle, gp, 40)
    assert np.abs(st.present - q).max() > 0.05
    cycle([gp.Intent("arm_mode", "stored")])            # RB away from the hub
    jaw = cycle([gp.Intent("jaw")]).jaw                 # X: the jaw stays where free control left it
    assert jaw == pytest.approx(st.jaw)
    cycle([gp.Intent("arm_mode", "free")])              # RB back, a further jog, RB again: Park retraces both jogs
    jog(cycle, gp, 30, move=(0.5, 0.0, 0.0))
    cycle([gp.Intent("arm_mode", "stored")])
    said = park_from_here(m, cycle, gp)
    assert m.mode == "park" and np.allclose(st.present, park), said


def test_rb_in_the_middle_of_a_jog_waits_until_the_arm_has_braked(arm, stored):
    """RB with the stick held: no further jog, the arm brakes within the balance-keeping limit on every joint,
    and only then does it hand over to stored motions, where it is held."""
    m, st, cycle, q, park, gp = free_machine(arm, stored)
    up = {"move": (0.0, 0.0, 1.0), "turn": (0.0, 0.0, 0.0)}
    for _ in range(30):
        cycle([gp.Intent("jog", up)])
    speed = np.zeros(6)
    poses = [st.present[10:].copy()]
    said = cycle([gp.Intent("arm_mode", "stored"), gp.Intent("jog", up)]).messages
    poses.append(st.present[10:].copy())
    assert m.arm_mode == "free" and m.free.moving and not said           # still braking: not handed over yet
    for _ in range(200):
        said += cycle([gp.Intent("jog", up)]).messages                   # the stick still held: it jogs no more
        poses.append(st.present[10:].copy())
        if m.arm_mode == "stored":
            break
    assert m.arm_mode == "stored" and "arm: stored" in said and not m.free_ready
    step = np.diff(poses, axis=0)
    assert np.abs(np.diff(step, axis=0)).max() <= m.free.jogger.max_change * (1 + 1e-9)   # within the limit
    assert np.abs(step[-1]).max() < 1e-9                                 # stopped before it handed over
    assert np.abs(step[1:]).max(axis=1).tolist() == sorted(np.abs(step[1:]).max(axis=1).tolist(), reverse=True)
    at = st.present.copy()
    for _ in range(20):
        cycle([gp.Intent("jog", up)])
    assert np.allclose(st.present, at)                                    # held in stored motions
    said = park_from_here(m, cycle, gp)
    assert m.mode == "park" and np.allclose(st.present, park), said       # the way back along the jog is kept


def test_a_trip_in_free_control_keeps_the_way_back_along_the_jog(arm, stored):
    m, st, cycle, q, park, gp = free_machine(arm, stored)
    jog(cycle, gp, 40)
    cycle([gp.Intent("stop", why="watch")])
    cycle()
    said = park_from_here(m, cycle, gp)
    assert m.mode == "park" and np.allclose(st.present, park), said


def test_free_control_comes_back_at_rest_with_the_jaw_where_it_is(arm, stored):
    m, st, cycle, q, park, gp = free_machine(arm, stored)
    cycle([gp.Intent("jaw")])                           # X: free control opens the jaw at its own rate
    for _ in range(100):
        cycle()
    assert st.jaw > 0.5
    cycle([gp.Intent("arm_mode", "stored")])            # at the hub: the hub's range; X closes it
    cycle([gp.Intent("jaw")])
    assert st.jaw == pytest.approx(0.0)
    cycle([gp.Intent("arm_mode", "free")])              # back in free control: it starts from the jaw's reading
    sent = [cycle().jaw for _ in range(5)]
    assert max(sent) < 0.05
    m, st, cycle, q, park, gp = free_machine(arm, stored)
    for _ in range(20):                                 # RB in the middle of a jog: the jog brakes first, then a lost
        cycle([gp.Intent("jog", {"move": (0.0, 0.0, 1.0), "turn": (0.0, 0.0, 0.0)})])     # link, sticks centred
    cycle([gp.Intent("arm_mode", "stored")])
    for _ in range(200):
        if m.arm_mode == "stored":
            break
        cycle()
    assert m.arm_mode == "stored"
    at = st.present.copy()
    for _ in range(50):
        cycle(link_lost=True)
    assert np.allclose(st.present, at)                  # nothing moves on its own
    m, st, cycle, q, park, gp = free_machine(arm, stored)
    cycle([gp.Intent("jaw")])
    for _ in range(3):
        cycle()
    guarded = st.jaw
    assert 0.0 < guarded < 0.5
    out = cycle(link_lost=True)                         # a lost link holds the jaw where free control had it
    assert out.jaw == pytest.approx(guarded)
