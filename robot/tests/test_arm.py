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


def test_without_max_change_the_jogger_is_the_spikes(arm, stored):
    path = SPIKE / "armguard.py"
    if not path.exists():
        pytest.skip("spikes/ik_guard is not in this checkout")
    spec = importlib.util.spec_from_file_location("armguard", path)
    spike = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(spike)
    with open(SPIKE / "guard_data.json", encoding="utf-8") as stream:
        theirs = spike.Arm(json.load(stream))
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
    assert free.arm.margin_min == armlib.MARGIN == 0.016 and support.PARK_MARGIN == 0.012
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


def test_free_control_starts_only_where_the_trunk_is_near_level(arm):
    """On legs that give way a jog from a reach that leans the trunk could tip the robot over, whatever support its guard kept
    (spikes/walking/free.py). So at such a reach RB is refused, the stick moves nothing, and at the hub free control starts again."""
    from soduck import gamepad as gp
    from soduck import library
    from soduck.modes import ModeMachine, Status
    walking = library.load()[0]["walking"]
    m = ModeMachine(sets={"walking": walking}, free=armlib.FreeControl(arm))
    m.mode, m.arm_mode, m.selected = "arm", "stored", m.targets.index("13")          # its legs lean the trunk by 19 degrees
    st = Status(present=walking.hub.copy(), jaw=0.0, stance="walking")

    def cycle(*intents, n=1):
        said = []
        for k in range(n):
            out = m.cycle(list(intents) if k == 0 else [], st)
            st.present, st.jaw = out.pose.copy(), out.jaw
            said += out.messages
        return said

    cycle(gp.Intent("go"), n=2000)
    there = walking.library["hub_to_13"].at(1e9)
    assert m.mode == "arm" and np.allclose(st.present, there)
    refusal = "the trunk leans too far for free control: back to the hub first (A)"
    assert refusal in cycle(gp.Intent("arm_mode", "free")) and m.arm_mode == "stored"
    m.arm_mode = "free"                                                              # however it came to that
    push = gp.Intent("jog", {"move": (0.0, 0.0, 1.0), "turn": (0.0, 0.0, 0.0)})
    refusal = refusal.replace("(A)", "(RB, then A)")
    assert refusal in cycle(push) and refusal not in cycle(push)                     # said once
    assert np.allclose(st.present, there) and not m.free_ready
    m.arm_mode = "stored"
    cycle(gp.Intent("go"), n=2000)
    assert np.allclose(st.present, walking.hub)
    assert "arm: free" in cycle(gp.Intent("arm_mode", "free"))
    for _ in range(20):
        cycle(push)
    assert m.free_ready and np.abs(st.present - walking.hub).max() > 0.01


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


def test_off_its_path_at_a_lean_the_robot_does_not_send_the_person_round_in_a_circle(arm):
    """Free control may not start there, so "jog back" would be no advice: only the stop is left."""
    from soduck import gamepad as gp
    m, st, _ = leaning(arm, "stored", off_deg=20.0)
    said = m.cycle([gp.Intent("go")], st).messages
    assert any("the trunk leans too far to jog: hold the robot and the arm, then press the stop" in t for t in said), said
    assert not any("jog back" in t for t in said)
    m, st, _ = leaning(arm, "stored", off_deg=20.0)
    m.free = None                                                      # without free control the older words stay
    assert any("jog back, or stop" in t for t in m.cycle([gp.Intent("go")], st).messages)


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
