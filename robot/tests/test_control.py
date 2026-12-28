"""Motions, gamepad layers, modes and watches, without hardware."""

import math
from pathlib import Path

import numpy as np
import pytest

from soduck import gamepad as gp
from soduck.modes import RISE_CYCLES, ModeMachine, Status
from soduck.config import LOOP_S
from soduck.motions import MAX_ACCEL, MAX_SPEED, Motion, Player
from soduck.watches import BatteryWatch, FallWatch, ImuWatch, LetGoWatch, SaturationWatch


# ------------------------------------------------------------------ motions
def test_motion_never_exceeds_its_limits_and_follows_the_path():
    path = np.array([[0.0, 0.0], [1.0, -0.5], [1.2, 0.3]])
    m = Motion(path)
    s = m.samples(0.002)
    v = np.diff(s, axis=0) / 0.002
    a = np.diff(v, axis=0) / 0.002
    assert np.abs(v).max() <= MAX_SPEED * 1.01
    assert np.abs(a).max() <= MAX_ACCEL * 1.05
    # every sample lies on one of the straight segments
    for q in s[::50]:
        k = min(range(2), key=lambda k: np.linalg.norm(np.cross(np.r_[path[k + 1] - path[k], 0], np.r_[q - path[k], 0])))
        d = np.r_[path[k + 1] - path[k], 0]
        assert np.linalg.norm(np.cross(d, np.r_[q - path[k], 0])) / np.linalg.norm(d) < 1e-9


def test_player_refuses_a_jump():
    with pytest.raises(ValueError):
        Player().start(Motion([[0.0], [1.0]]), [0.2])


# ------------------------------------------------------------------ gamepad
def sample(t, axes=None, buttons=None, hat=(0, 0), connected=True):
    base = {"left_x": 0.0, "left_y": 0.0, "right_x": 0.0, "right_y": 0.0, "left_trigger": -1.0, "right_trigger": -1.0}
    b = {k: False for k in gp.DEFAULT_MAP["buttons"]}
    return gp.Sample(t, base | (axes or {}), b | (buttons or {}), hat, connected)


def test_dead_zone_and_upstream_signs():
    c = gp.Conditioner()(sample(0, {"left_y": -1.0, "left_x": 0.05}))
    assert c.left_y == pytest.approx(1.0) and c.left_x == 0.0


def test_a_press_acts_on_release_and_a_hold_after_one_second():
    con = gp.Conditioner()
    con(sample(0.0, buttons={"A": True}))
    assert "A" in con(sample(0.3)).presses
    con(sample(1.0, buttons={"A": True}))
    assert "A_hold" in con(sample(2.05, buttons={"A": True})).presses
    assert "A" not in con(sample(2.2)).presses


def test_a_button_held_for_just_about_the_second_is_one_or_the_other():
    """Looked at twenty times a second, one that was let go between two looks was neither."""
    for name, mode in (("A", "idle"), ("Y", "arm"), ("B", "park")):
        for ms in range(900, 1100, 7):
            con, got, down = gp.Conditioner(), [], 0.013
            for n in range(40):
                got += con(sample(0.05 * n, buttons={name: down <= 0.05 * n < down + ms / 1000})).presses
            assert len([p for p in got if p in (name, name + "_hold")]) == (1 if name != "B" else 2 if "B_hold" in got else 1), (name, ms, got)


def test_a_firm_press_of_a_and_b_stop_a_walk_and_never_start_one():
    assert ("stop", None) in by_hand("walk", "free", buttons={"A": True}, seconds=1.5, axes=STICK)
    assert {("stop", None), ("sound", None)} <= by_hand("walk", "free", buttons={"B": True}, axes=STICK)


def test_a_stick_whose_spring_is_tired_moves_nothing_and_counts_as_centred():
    rest = gp.Conditioner()(sample(0.0, {"left_y": 0.14, "right_x": -0.14}))
    assert rest.sticks_centred() and rest.left_y == rest.right_x == 0
    assert not gp.LinkWatch(0.5).update(gp.Sample(5.0, {"left_y": 0.14}, {}, (0, 0), changed_t=0.0), 5.0)      # nor for a link that froze
    for held in (dict(axes={"left_y": 0.2}), dict(hat=(0, 1)), dict(axes={"right_trigger": 1.0})):
        con = gp.Conditioner()
        con(sample(0.0))
        assert not con(sample(0.1, **held)).hands_off(), held


def test_b_acts_on_the_way_down():
    assert "B" in gp.Conditioner()(sample(0.0, buttons={"B": True})).presses


def test_triggers_count_only_after_being_seen_at_rest():
    con = gp.Conditioner()
    assert con(sample(0.0, {"right_trigger": 1.0})).right_trigger == 0.0
    con(sample(0.1))
    assert con(sample(0.2, {"right_trigger": 1.0})).right_trigger == 1.0


def test_link_watch_trips_on_a_stale_sample_and_needs_centred_sticks_and_a():
    w = gp.LinkWatch()
    assert w.update(sample(0.0), now=0.5)
    con = gp.Conditioner()
    off_centre = con(sample(1.0, {"left_y": -0.5}))
    off_centre.presses.append("A")
    assert not w.try_restore(off_centre)
    centred = con(sample(1.1))
    centred.presses.append("A")
    assert w.try_restore(centred) and not w.lost


def test_intents_follow_the_bindings():
    c = gp.Controls(t=0, left_y=1.0, presses=["Y"])
    walk = {i.kind: i for i in gp.intents("walk", c)}
    assert walk["walk"].value[0] == pytest.approx(0.15) and walk["mode"].value == "arm"
    assert "jaw" not in walk
    arm = {i.kind: i for i in gp.intents("arm", gp.Controls(t=0, presses=["X", "B", "Y_hold"]))}
    assert "stop" in arm and len(arm) == 1        # B acts alone, even over a park in the same cycle
    assert {i.kind for i in gp.intents("park", gp.Controls(t=0, presses=["B_hold"]))} == {"shutdown"}


# control: (what the hand does, then what each column of the operator's page comes to: a word of its cell, and the intent)
STICK, NOTHING = {"left_y": -1.0}, ("—", None)
TABLE = {
    "Left stick": (dict(axes=STICK), ("forward", ("walk", 0)), ("forward", ("jog", "move", 0)), NOTHING, NOTHING, NOTHING),
    "Right stick, up and down": (dict(axes={"right_y": -1.0}), NOTHING, ("up", ("jog", "move", 2)), NOTHING, NOTHING, NOTHING),
    "Right stick, sideways": (dict(axes={"right_x": -1.0}), ("Turn", ("walk", 2)), ("turns", ("jog", "turn", 2)), NOTHING, NOTHING, NOTHING),
    "D-pad up, down": (dict(hat=(0, 1)), ("trim", ("gait_trim", 1)), ("tilts", ("jog", "turn", 1)), NOTHING, NOTHING, NOTHING),
    "D-pad left, right": (dict(hat=(1, 0)), ("next carry", ("carry", 1)), ("rolls", ("jog", "turn", 0)), ("Pick a target", ("select", 1)), NOTHING, NOTHING),
    "RB": (dict(buttons={"RB": True}), ("Projector", ("projector", None)), ("stored", ("arm_mode", "stored")), ("free", ("arm_mode", "free")),
           ("Nothing", ("none", None)), ("—", ("none", None))),
    "X": (dict(buttons={"X": True}), ("Nothing", ("none", None)), ("Jaw", ("jaw", "toggle")), ("Jaw", ("jaw", "toggle")), ("Nothing", ("none", None)), ("—", ("none", None))),
    "Triggers": (dict(axes={"right_trigger": 1.0}), NOTHING, ("right closes", ("jaw_rate", 1.0)), ("same", ("jaw_rate", 1.0)), NOTHING, NOTHING),
    "A": (dict(buttons={"A": True}), ("Pause", ("pause", None)), ("Pause", ("pause", None)), ("Go to the picked", ("go", None)), ("Nothing", ("none", None)), ("—", ("none", None))),
    "B": (dict(buttons={"B": True}), ("Stops the walk", ("stop", None)), ("Stop and hold", ("stop", None)), ("Stop and hold", ("stop", None)), NOTHING, ("—", ("none", None))),
    "Y": (dict(buttons={"Y": True}), ("To Arm", ("mode", "arm")), ("To Walk", ("mode", "walk")), ("To Walk", ("mode", "walk")), ("Nothing", ("none", None)), ("—", ("none", None))),
    "Y held": (dict(buttons={"Y": True}, seconds=1.2), ("Park", ("park", None)), ("Park", ("park", None)), ("Park", ("park", None)), ("Out of Park", ("unpark", None)), ("—", ("none", None)))}
HELD = {("A", "Idle"): ("start", None), ("B", "Park"): ("shutdown", None)}               # the cells that say "Held:"
COLUMNS = {"Walk": ("walk", "free"), "Arm, free control": ("arm", "free"), "Arm, stored motions": ("arm", "stored"), "Park": ("park", "free"), "Idle": ("idle", "free")}


def by_hand(mode, arm_mode, axes=None, buttons=None, hat=(0, 0), seconds=0.2):
    """The intents that a hand on a real pad brings about: pressed, held so long and let go, through the conditioner."""
    con, got = gp.Conditioner(), []
    looks = [sample(0.0)] + [sample(0.02 * n, axes, buttons, hat) for n in range(1, round(seconds / 0.02))] + [sample(seconds)]
    for s in looks:
        for i in gp.intents(mode, con(s), arm_mode):
            v = i.value
            if i.kind == "walk":
                got += [("walk", n) for n in range(3) if v[n]] + [("fast", None)] * v[3]
            elif i.kind == "jog":
                got += [("jog", k, n) for k in ("move", "turn") for n in range(3) if v[k][n]]
            else:
                got.append((i.kind, v))
    return set(got)


def test_every_control_does_in_every_mode_what_the_operators_page_says():
    page = (Path(__file__).resolve().parents[1] / "OPERATOR.md").read_text(encoding="utf-8").split("## Gamepad")[1].split("\n\n")[1].splitlines()
    head, rows = [c.strip() for c in page[0].split("|")[2:-1]], {r.split("|")[1].strip(): [c.strip() for c in r.split("|")[2:-1]] for r in page[2:]}
    assert head == list(COLUMNS) and set(rows) == {*TABLE, "LB held"}
    for control, (hand, *cells) in TABLE.items():
        for column, words, (word, intent) in zip(head, rows[control], cells):
            got = by_hand(*COLUMNS[column], **hand)
            if (control, column) in HELD:
                assert words.startswith("Held:") and not got - {("none", None)}, (control, column, got)
                assert by_hand(*COLUMNS[column], **hand | {"seconds": 1.2}) == {HELD[control, column]}, (control, column)
                continue
            got -= {("sound", None)}
            assert word in words and got == ({intent} if intent else set()), (control, column, words, got)
    for x, left in ((-1, -1), (1, 1)):                    # and the d-pad's other way
        assert by_hand("walk", "free", hat=(x, 0)) == {("carry", left)} and by_hand("arm", "stored", hat=(x, 0)) == {("select", left)}
    assert by_hand("walk", "free", hat=(0, -1)) == {("gait_trim", -1)} and by_hand("arm", "free", axes={"left_trigger": 1.0}) == {("jaw_rate", -1.0)}


def test_lb_is_the_fast_gait_only_where_the_policy_is_cleared_for_it_and_the_fine_speed_in_the_arm():
    from types import SimpleNamespace
    c = gp.Controls(t=0, left_y=1.0, right_x=1.0, hat=(1, 0), held={"LB"})
    fast = lambda limits: gp.intents("walk", c, limits=limits)[0].value[3]        # noqa: E731
    limits = lambda ok: SimpleNamespace(x=gp.X_RANGE, y=gp.Y_RANGE, yaw=gp.YAW_RANGE, fast_gait=ok)        # noqa: E731
    assert fast(limits(True)) and not fast(limits(False))
    assert gp.intents("arm", c)[-1].value == {"move": (0.3, 0.0, 0.0), "turn": (0.3, 0.0, 0.3)}


# ------------------------------------------------------------------ modes
HUB = np.zeros(16)
PARK = np.r_[np.zeros(10), np.full(6, 0.5)]
TARGET = np.r_[np.full(10, 0.1), np.full(6, -0.4)]


def machine():
    lib = {"hub_to_park": Motion([HUB, PARK]), "hub_to_t1": Motion([HUB, TARGET])}
    return ModeMachine(lib, HUB, PARK)


def run(m, status, intents=(), cycles=1, jaw_follows=True):
    """Each cycle the joints reach their targets; so does the jaw, unless jaw_follows is False."""
    out = None
    for _ in range(cycles):
        out = m.cycle(list(intents), status)
        if out.pose is not None:
            status.present = out.pose.copy()
        if jaw_follows and out.jaw is not None:
            status.jaw = out.jaw
        intents = ()
    return out


def test_start_only_from_park_or_hub():
    m = machine()
    out = run(m, Status(present=TARGET.copy()), [gp.Intent("start")])
    assert m.mode == "idle" and "refused" in out.messages[0] and out.jaw is None
    run(m, Status(present=PARK.copy(), jaw=0.0), [gp.Intent("start")])
    assert m.mode == "park"


def test_start_in_park_refused_with_the_jaw_open():
    m = machine()
    for jaw in (None, 0.9):
        out = run(m, Status(present=PARK.copy(), jaw=jaw), [gp.Intent("start")])
        assert m.mode == "idle" and "jaw" in out.messages[0] and out.jaw is None


def test_parking_from_walk_closes_the_jaw_before_the_arm_moves_and_keeps_it_closed():
    m = machine()
    m.mode = "walk"
    legs = np.full(10, 0.05)
    st = Status(present=np.r_[legs, HUB[10:]], jaw=m.jaw_open, standing_still=False)
    out = run(m, st, [gp.Intent("park")])
    assert out.jaw == m.jaw_open                        # still walking: decision 3 keeps it open
    st.standing_still = True
    run(m, st, cycles=50, jaw_follows=False)            # standing still, but the jaw has not closed
    assert m.mode == "arm" and np.allclose(st.present[10:], HUB[10:])
    st.jaw = m.jaw_closed
    jaws = []
    for _ in range(400):
        out = run(m, st, [gp.Intent("jaw", "toggle"), gp.Intent("jaw_rate", -1.0)])
        jaws.append(out.jaw)
        if m.mode == "park":
            break
    assert m.mode == "park" and np.allclose(st.present[10:], PARK[10:])
    assert all(j == m.jaw_closed for j in jaws)
    for _ in range(400):                                # out of Park: closed all the way to the hub
        out = run(m, st, [gp.Intent("unpark"), gp.Intent("jaw", "toggle")])
        assert out.jaw == m.jaw_closed
        if m.mode == "arm":
            break
    assert np.allclose(st.present[10:], HUB[10:])
    run(m, st, [gp.Intent("jaw", "toggle")], cycles=2)  # at the hub the trigger works again
    assert st.jaw == m.jaw_open


def test_a_park_waiting_for_the_jaw_is_cancelled_by_b():
    m = machine()
    m.mode = "arm"
    st = Status(present=HUB.copy(), jaw=0.5)            # something in the gripper
    out = run(m, st, [gp.Intent("park")], cycles=5, jaw_follows=False)
    assert m.parking and "jaw" in out.messages[-1] and np.allclose(st.present, HUB)
    run(m, st, [gp.Intent("stop")], jaw_follows=False)
    assert not m.parking and m.mode == "arm"


def test_what_the_other_buttons_ask_for_in_walk():
    """The walking script does the first three (walk.py); the arm and the jaw stay as they are for all four."""
    m = machine()
    m.mode, m.paused, m.need_centre = "walk", False, False
    st = Status(present=HUB.copy(), jaw=m.jaw_open, standing_still=False)
    ask = [gp.Intent("walk", (0.1, 0.0, 0.0, False)), gp.Intent("gait_trim", -1), gp.Intent("projector"), gp.Intent("sound"), gp.Intent("carry", 1)]
    out = run(m, st, ask)
    assert out.events == [("gait_trim", -1), ("projector", None), ("sound", None)]
    assert out.walk == (0.1, 0.0, 0.0, False) and np.allclose(out.arm, HUB[10:]) and out.jaw == m.jaw_open
    assert out.messages == ["no move between carry postures is cleared for walking (decision 3)"]
    assert run(m, st, ask[:1]).events == []


def test_a_motion_that_is_not_in_the_set_is_named_and_nothing_starts():
    m = machine()
    m.mode = "arm"
    st = Status(present=HUB.copy(), jaw=0.0)
    m._run("hub_to_nowhere", st, out := m.cycle([], st))
    assert out.messages == ["no checked path for hub_to_nowhere"] and out.rumble and m.mode == "arm" and m.player.motion is None


def test_without_free_control_a_stick_is_answered_and_moves_nothing():
    """So the robot runs on a Pi for which stage 1 found the free control too slow."""
    m = machine()
    m.mode = "arm"
    st = Status(present=HUB.copy(), jaw=0.0)
    for turn, move in ((0.0, 0.5), (0.5, 0.0)):
        out = run(m, st, [gp.Intent("jog", {"move": (move, 0.0, 0.0), "turn": (0.0, turn, 0.0)})])
        assert "free control is not available" in out.messages and np.allclose(out.pose, HUB)
    assert not run(m, st, [gp.Intent("jog", {"move": (0.0, 0.0, 0.0), "turn": (0.0, 0.0, 0.0)})]).messages


def test_walk_to_arm_needs_standing_still():
    m = machine()
    m.mode = "walk"
    run(m, Status(present=HUB.copy(), standing_still=False), [gp.Intent("mode", "arm")])
    assert m.mode == "walk"
    run(m, Status(present=HUB.copy()), [gp.Intent("mode", "arm")])
    assert m.mode == "arm"


def test_stored_motion_out_and_back_to_walk_paused():
    m = machine()
    m.mode, m.arm_mode = "arm", "stored"
    st = Status(present=HUB.copy())
    run(m, st, [gp.Intent("go")], cycles=400)
    assert np.allclose(st.present, TARGET)
    run(m, st, [gp.Intent("mode", "walk")], cycles=400)
    assert m.mode == "walk" and m.paused


def test_arm_to_walk_refused_from_the_study_stance_and_with_the_jaw_closed():
    m = machine()
    m.mode = "arm"
    out = run(m, Status(present=HUB.copy(), stance="study"), [gp.Intent("mode", "walk")])
    assert m.mode == "arm" and "on its stand" in out.messages[0]
    out = run(m, Status(present=HUB.copy(), jaw_open=False), [gp.Intent("mode", "walk")])
    assert m.mode == "arm" and "jaw" in out.messages[0]


@pytest.mark.parametrize("feet", [True, False])
def test_park_from_walk_waits_for_standing_still_then_parks_by_the_hub_or_with_the_legs_where_they_are(feet):
    """By the hub: from the policy's lean the arm's way to the pad tipped a simulated robot over in 6 of 256 parks. Not with the feet off their place: legs under load do not go to the hub then."""
    m = machine()
    m.mode = "walk"
    legs = np.full(10, 0.05)
    st = Status(present=np.r_[legs, HUB[10:]], standing_still=False, feet_in_tolerance=feet)
    out = run(m, st, [gp.Intent("park")])
    assert out.walk == (0.0, 0.0, 0.0, False) and m.parking
    st.standing_still = True
    arm_first = None
    for _ in range(500):
        run(m, st, cycles=1)
        if arm_first is None and not np.allclose(st.present[10:], HUB[10:]):
            arm_first = st.present[:10].copy()                                    # where the legs are as the arm leaves the carry posture
    assert m.mode == "park" and np.allclose(st.present[10:], PARK[10:])
    assert np.allclose(st.present[:10], PARK[:10] if feet else legs) and np.allclose(arm_first, HUB[:10] if feet else legs, atol=math.radians(1.0))


@pytest.mark.parametrize("lean", [0.0, 0.05, 0.3])
def test_out_of_walk_the_arm_comes_up_for_three_seconds_and_the_legs_do_not_wait_for_it(lean):
    """It hangs some degrees below its goal in Walk. On joints that stick, a park right away was stopped for an elbow behind its goal, in 8 of 12 rehearsed parks, with the jaw shut long before.
    The legs straighten up at once: three seconds more in the policy's lean tipped 3 of 14 simulated worst robots over."""
    m = machine()
    m.mode = "walk"
    legs = HUB[:10] + lean
    st = Status(present=np.r_[legs, HUB[10:]], jaw=m.jaw_closed, standing_still=True)
    run(m, st, [gp.Intent("park")])
    waited, straight = 0, None
    while np.allclose(st.present[10:], HUB[10:]):
        run(m, st)
        waited += 1
        if straight is None and not np.allclose(st.present[:10], legs):
            straight = waited
        assert waited < 600
    assert waited >= RISE_CYCLES - 2 and np.allclose(st.present[:10], HUB[:10], atol=math.radians(1.0))
    assert lean == 0.0 or straight <= 5


def test_a_stop_while_the_legs_straighten_up_keeps_the_gentle_way_and_a_later_park_does_not_wait():
    m = machine()
    m.mode = "walk"
    st = Status(present=np.r_[HUB[:10] + 0.3, HUB[10:]], jaw=m.jaw_closed, standing_still=True)
    run(m, st, [gp.Intent("park")])
    for _ in range(20):
        run(m, st)
    assert m.straightens
    run(m, st, [gp.Intent("stop")])
    for _ in range(60):
        run(m, st)
    assert not m.straightens
    run(m, st, [gp.Intent("park")])
    on = 0
    for _ in range(600):
        run(m, st)
        on += m.straightens
        if m.mode == "park" or not np.allclose(st.present[10:], HUB[10:], atol=0.02):
            break
    assert on > 20 and m._rise == 0                                 # the rest of the way is as gentle, and with the park's start nothing is left to wait for


@pytest.mark.parametrize("end", ["a pause", "a dead IMU", "a lost link", "a flat battery", "a flat battery on the way to Arm"])
def test_every_end_of_a_walk_parks_by_the_hub(end):
    """The robot stands upright before the arm leaves the carry posture, whatever ended the walk."""
    m = machine()
    m.mode, m.paused, m.held = "walk", False, False
    lean = np.full(10, 0.05)
    st = Status(present=np.r_[lean, HUB[10:]])
    ends = {"a pause": gp.Intent("pause"), "a dead IMU": gp.Intent("pause", why="watch"), "a lost link": gp.Intent("pause", why="link"), "a flat battery": gp.Intent("pause", why="watch")}
    if end in ends:
        run(m, st, [ends[end]], cycles=60)
        assert m.mode == "walk" and m.held
    if "battery" in end:
        st.battery = "critical"
    if end in ends:
        run(m, st, [gp.Intent("park")], cycles=1)
    else:
        st.battery = "ok"
        run(m, st, [gp.Intent("mode", "arm")], cycles=1)
        assert m.mode == "moving"
        st.battery = "critical"                                                   # nobody asks for the park then
    arm_first = None
    for _ in range(600):
        run(m, st, cycles=1)
        if arm_first is None and not np.allclose(st.present[10:], HUB[10:]):
            arm_first = st.present[:10].copy()
    assert m.mode == "park" and np.allclose(st.present, PARK) and np.allclose(arm_first, HUB[:10], atol=math.radians(1.0))


def test_walk_to_arm_settles_from_where_it_stopped_to_the_hub_then_reaches():
    m = machine()
    m.mode, m.arm_mode = "walk", "stored"
    stopped = np.r_[np.full(10, 0.1), HUB[10:]]          # 6 deg from the hub: beyond the start tolerance
    st = Status(present=stopped.copy())
    out = run(m, st, [gp.Intent("mode", "arm")])
    assert out.walk is None and m.mode == "moving"
    fastest = 0.0
    for _ in range(100):
        before = st.present.copy()
        run(m, st, cycles=1)
        fastest = max(fastest, np.abs(st.present - before).max() / LOOP_S)
    assert m.mode == "arm" and np.allclose(st.present, HUB)
    assert math.degrees(fastest) < 6.01                  # slowly: the trunk rights itself on legs that give way
    m.arm_mode = "stored"
    run(m, st, [gp.Intent("go")], cycles=400)
    assert np.allclose(st.present, TARGET)


def test_walk_to_arm_refused_with_the_feet_out_of_tolerance():
    m = machine()
    m.mode = "walk"
    out = run(m, Status(present=HUB.copy(), feet_in_tolerance=False), [gp.Intent("mode", "arm")])
    assert m.mode == "walk" and out.walk is not None


def test_out_of_park_after_walking_returns_along_the_same_path():
    m = machine()
    m.mode = "walk"
    legs = np.full(10, 0.05)
    st = Status(present=np.r_[legs, HUB[10:]], feet_in_tolerance=False)       # so it parked with the legs where they stopped
    run(m, st, [gp.Intent("park")], cycles=400)
    assert m.mode == "park"
    run(m, st, [gp.Intent("unpark")], cycles=400)
    assert m.mode == "arm" and np.allclose(st.present, np.r_[legs, HUB[10:]])


def test_start_in_park_holds_the_legs_where_they_are():
    m = machine()
    legs = np.full(10, 0.05)
    out = run(m, Status(present=np.r_[legs, PARK[10:]], jaw=0.0), [gp.Intent("start")])
    assert m.mode == "park"
    out = run(m, Status(present=np.r_[legs, PARK[10:]]))
    assert np.allclose(out.pose[:10], legs)


def test_sticks_do_nothing_after_a_mode_switch_until_centred():
    m = machine()
    m.mode = "walk"
    walk = gp.Intent("walk", (0.1, 0.0, 0.0, False))
    run(m, Status(present=HUB.copy()), [gp.Intent("mode", "arm")])
    run(m, Status(present=HUB.copy()), [gp.Intent("mode", "walk")])
    assert m.mode == "walk"
    out = run(m, Status(present=HUB.copy(), sticks_centred=False), [gp.Intent("pause"), walk])
    assert out.walk == (0.0, 0.0, 0.0, False)          # unpaused, but the stick is ignored
    out = run(m, Status(present=HUB.copy(), sticks_centred=True), [walk])
    assert out.walk == walk.value


def test_link_lost_while_walking_pauses_and_a_resumes():
    m = machine()
    m.mode = "walk"
    walk = gp.Intent("walk", (0.1, 0.0, 0.0, False))
    out = run(m, Status(present=HUB.copy(), link_lost=True), [walk])
    assert out.walk == (0.0, 0.0, 0.0, False)
    out = run(m, Status(present=HUB.copy()), [walk])
    assert out.walk == (0.0, 0.0, 0.0, False)          # still paused after the link returns
    out = run(m, Status(present=HUB.copy()), [gp.Intent("pause"), walk])
    assert out.walk == (0.0, 0.0, 0.0, False) and not out.paused       # on the policy, and once the sticks have been let go it walks
    assert run(m, Status(present=HUB.copy()), [walk]).walk == walk.value


def test_b_slows_a_moving_arm_to_a_stop_on_its_path_then_holds():
    m = machine()
    m.mode, m.arm_mode = "arm", "stored"
    st = Status(present=HUB.copy())
    poses = [HUB.copy(), run(m, st, [gp.Intent("go")]).pose.copy()]
    for _ in range(25):
        poses.append(run(m, st).pose.copy())
    out = run(m, st, [gp.Intent("stop")])
    poses.append(out.pose.copy())
    assert m.mode == "moving" and "stopping" in out.messages
    for _ in range(200):
        poses.append(run(m, st).pose.copy())
        if m.mode == "arm":
            break
    assert m.mode == "arm"
    held = st.present.copy()
    out = run(m, st, [gp.Intent("go")])                 # A: not on to the target, but back to the hub along the path
    assert "back to the hub first: press A again there" in out.messages
    back = [run(m, st).pose.copy() for _ in range(300)]
    assert np.allclose(st.present, HUB) and m.mode == "arm"
    assert all(np.allclose((p - HUB) / (TARGET - HUB), ((p - HUB) / (TARGET - HUB))[0]) for p in back)   # on the path
    q = np.array(poses)
    assert np.abs(np.diff(q, n=2, axis=0)).max() / LOOP_S ** 2 <= 1.5 * MAX_ACCEL
    share = (held - HUB) / (TARGET - HUB)
    assert np.allclose(share, share[0]) and 0 < share[0] < 1  # on the checked path, short of its end


def test_a_watch_trip_holds_the_arm_where_it_is_at_once():
    m = machine()
    m.mode, m.arm_mode = "arm", "stored"
    st = Status(present=HUB.copy())
    run(m, st, [gp.Intent("go")], cycles=20)
    held = st.present.copy()
    run(m, st, [gp.Intent("stop", why="watch")], cycles=10)
    assert np.allclose(st.present, held) and m.mode == "arm"


def test_a_lost_link_slows_a_moving_arm_and_a_resumes_it():
    m = machine()
    m.mode, m.arm_mode = "arm", "stored"
    st = Status(present=HUB.copy())
    run(m, st, [gp.Intent("go")], cycles=20)
    lost = Status(present=st.present, link_lost=True)
    poses = [run(m, lost).pose.copy() for _ in range(100)]
    assert np.allclose(poses[-1], poses[-2]) and not np.allclose(poses[0], poses[-1])
    st.present = poses[-1].copy()
    run(m, st, [gp.Intent("pause")], cycles=400)          # A after the link returns: resume
    assert m.mode == "arm" and np.allclose(st.present, TARGET)


def test_link_lost_holds_and_battery_low_refuses_a_new_reach():
    m = machine()
    m.mode, m.arm_mode = "arm", "stored"
    st = Status(present=HUB.copy(), battery="low")
    out = run(m, st, [gp.Intent("go")])
    assert m.mode == "arm" and "battery" in out.messages[0]
    m.mode = "walk"
    out = run(m, Status(present=HUB.copy(), link_lost=True))
    assert out.walk == (0.0, 0.0, 0.0, False)


def test_critical_battery_in_arm_parks():
    m = machine()
    m.mode = "arm"
    st = Status(present=HUB.copy(), battery="critical")
    run(m, st, cycles=400)
    assert m.mode == "park"


def test_dead_imu_does_not_walk():
    m = machine()
    m.mode = "walk"
    out = run(m, Status(present=HUB.copy(), imu_ok=False), [gp.Intent("walk", (0.1, 0, 0, False))])
    assert out.walk == (0.0, 0.0, 0.0, False)


def test_shutdown_only_from_park():
    m = machine()
    m.mode = "park"
    out = run(m, Status(present=PARK.copy()), [gp.Intent("shutdown")])
    assert out.torque_off and out.halt


# ------------------------------------------------------------------ watches
def test_battery_watch_levels_once_a_second():
    w = BatteryWatch()
    assert w.update(0.0, []) == "ok" and w.volts is None              # the first read got no answer at all
    assert w.update(0.0, [7.4] * 17) == "ok"
    assert w.update(0.5, [6.0] * 17) == "ok"          # not yet a second
    w = BatteryWatch()
    assert [w.update(float(t), [6.4] * 17) for t in range(3)] == ["low", "low", "critical"]      # at the start one reading may be a dip


def test_the_battery_level_is_that_of_most_of_its_last_readings():
    def levels(volts):
        w = BatteryWatch()
        return [w.update(float(t), [v] * 17) for t, v in enumerate(volts)]
    good, flat = [7.4] * 5, 6.4
    assert levels(good + [flat, 7.4, 7.4, flat, 7.4, 7.4]) == ["ok"] * 11            # single dips
    assert levels(good + [flat] * 4)[-3:] == ["ok", "critical", "critical"]
    assert levels(good + [flat, flat, flat, 7.4] * 5)[7:] == ["critical"] * 18         # and single good ones


def test_new_torque_limits_begin_the_count_anew_and_leave_the_other_limits():
    w = SaturationWatch({40: 600}, max_time_s=0.5, max_error_rad={40: 0.1})
    assert not w.update(0.4, {40: 600}, {})
    w.set_limits({40: 300, 41: 300})
    assert w.max_time_s == 0.5 and w.max_error_rad == {40: 0.1}
    assert not w.update(0.4, {40: 300, 41: 300}, {})
    assert set(w.update(0.2, {40: 300, 41: 300}, {})) == {40, 41}


def test_saturation_and_lag_trip():
    w = SaturationWatch({40: 600})
    assert not w.update(0.1, {40: 590}, {})
    assert 40 in w.update(0.2, {40: 590}, {})
    assert 40 in SaturationWatch({40: 600}).update(0.02, {40: 0}, {40: math.radians(6)})
    w = SaturationWatch({40: 600, 41: 300}, max_error_rad={40: math.radians(20)})
    assert w.update(0.02, {}, {40: math.radians(15), 41: math.radians(4)}) == {}
    assert set(w.update(0.02, {}, {40: math.radians(21), 41: math.radians(6)})) == {40, 41}   # 41: stage 2's 5 deg


def test_the_fall_watch_arms_on_standing_and_trips_past_its_tilt():
    def g(deg, axis=0):
        a = np.zeros(3)
        a[axis], a[2] = 9.81 * math.sin(math.radians(deg)), 9.81 * math.cos(math.radians(deg))
        return a
    w = FallWatch(35.0)
    for _ in range(50):
        assert not w.update(0.02, g(60), standing=False)        # not armed: never stood
    assert w.reference is None
    for _ in range(10):
        w.update(0.02, g(10), standing=False)                   # settles at 10 degrees
    for _ in range(50):
        w.update(0.02, g(10), standing=True)                    # stands there: that is its reference
    for _ in range(50):
        assert not w.update(0.02, g(40), standing=True)         # 30 degrees, still "standing": the reference
    assert 27 < w.tilt_deg() < 30                               # creeps by 2 deg/s only, so it does not follow
    assert not w.update(0.02, np.zeros(3), standing=False)      # free fall: no direction, no trip
    for _ in range(50):
        w.update(0.02, g(50), standing=False)
    assert w.fallen and w.update(0.02, g(10), standing=True)    # tripped, and it stays tripped
    carried = FallWatch(35.0)
    for _ in range(50):
        carried.update(0.02, g(0), standing=True)
    for _ in range(60):
        assert not carried.update(0.02, g(0), standing=False, lifted=True)
    for _ in range(50):
        assert not carried.update(0.02, g(60), standing=False, lifted=True)    # off its feet over a second: disarmed
    side = FallWatch(35.0)
    for _ in range(50):
        side.update(0.02, g(0), standing=True)
    for _ in range(50):
        side.update(0.02, g(36, axis=1), standing=False)
    assert side.fallen


def test_the_fall_watch_reads_a_walks_jolts_as_no_tilt_and_a_fall_as_one():
    def up(rad):
        return np.array([math.sin(rad), 0.0, math.cos(rad)])

    def watch(tilt, jolt, seconds=1.0):
        """The trunk turns about y by tilt(t) and is shaken along x by jolt(t), m/s^2: (seconds to the trip, largest tilt read)."""
        w, most = FallWatch(35.0), 0.0
        for _ in range(50):
            w.update(0.02, 9.81 * up(0.0), standing=True, gyro=np.zeros(3))
        for k in range(1, round(seconds / 0.02) + 1):
            t = k * 0.02
            rate = (tilt(t) - tilt(t - 0.02)) / 0.02
            accel = 9.81 * up(tilt(t)) + np.array([jolt(t), 0.0, 0.0])
            if w.update(0.02, accel, standing=False, gyro=np.array([0.0, -rate, 0.0])):
                return t, most
            most = max(most, w.tilt_deg())
        return None, most
    stride = lambda t: 8.0 * math.sin(2 * math.pi * t / 0.27)  # noqa: E731
    tripped, most = watch(lambda t: 0.0, stride, 5.0)
    assert tripped is None and most < 10
    alone = FallWatch(35.0)                                     # the accelerometer alone reads far more of it
    alone.update(0.02, 9.81 * up(0.0), standing=True)
    read = [alone.update(0.02, 9.81 * up(0.0) + [stride(k * 0.02), 0, 0], standing=False) or alone.tilt_deg() for k in range(100)]
    assert max(read) > 20
    fall = lambda t: math.radians(90) * min(t / 0.5, 1.0) ** 2  # noqa: E731
    for jolt in (lambda t: 0.0, stride):
        tripped, _ = watch(fall, jolt)
        assert tripped < 0.40                                   # 35 degrees are passed at 0.31 s


def test_the_fall_watch_expects_the_policys_lean():
    lean = np.array([0.0, math.sin(math.radians(15)), math.cos(math.radians(15))])
    w = FallWatch(35.0)
    w.expect(lean)
    assert w.reference is None                                  # never stood: not armed by it
    for _ in range(30):
        w.update(0.02, [0, 0, 9.81], standing=True)
    w.expect(9.81 * lean)
    assert w.tilt_deg() == pytest.approx(15)
    for _ in range(50):
        w.update(0.02, 9.81 * lean, standing=False)
    assert w.tilt_deg() < 0.1


def test_the_fall_watch_sees_a_fall_out_of_a_deep_lean():
    """A far reach leans the trunk by up to 55 degrees. 35 more would be the floor: the watch has to act before that."""
    def up(deg):
        return np.array([math.sin(math.radians(deg)), 0.0, math.cos(math.radians(deg))])

    def leaning(deg):
        w = FallWatch(35.0)
        for _ in range(30):
            w.update(0.02, 9.81 * up(0), standing=True, gyro=np.zeros(3))
        for k in range(100):                                    # the held legs lean it, and it follows
            w.turn(up(deg * k / 100), up(deg * (k + 1) / 100))
            w.update(0.02, 9.81 * up(deg * (k + 1) / 100), standing=False, gyro=np.array([0.0, -math.radians(deg / 100) / 0.02, 0.0]))
        return w
    w = leaning(55)
    for _ in range(50):                                         # as far off its lean as the replays allow (spikes/walking/reach.py)
        assert not w.update(0.02, 9.81 * up(65), standing=False, gyro=np.zeros(3))
    w = leaning(55)
    for _ in range(100):                                        # it lies on something, short of flat
        w.update(0.02, 9.81 * up(80), standing=False, gyro=np.zeros(3))
    assert w.fallen
    w = leaning(55)
    for _ in range(100):                                        # it stands up out of the lean by itself: 35 degrees still count
        w.update(0.02, 9.81 * up(15), standing=False, gyro=np.zeros(3))
    assert w.fallen


def test_an_accelerometer_that_reads_nothing_is_a_dead_imu_though_the_gyro_lives():
    w = ImuWatch()
    assert w.update(0.02, [0.1, 0.0, 0.0, 0.0, 0.0, 9.8]) is None
    assert w.update(0.02, [0.2, 0.1, 0.0, 0.0, 0.0, 0.0]) == "all zero"
    assert w.update(0.02, [0.0, 0.0, 0.0, 0.0, 0.1, 9.8]) is None                      # and a gyro at rest is none


def test_one_knock_on_the_accelerometer_alone_is_no_fall():
    """Without a gyro the direction comes from the accelerometer, low-passed."""
    w = FallWatch(35.0)
    for _ in range(50):
        w.update(0.02, [0.0, 0.0, 9.81], standing=True)
    assert not w.update(0.02, [12.0, 0.0, 9.81], standing=True)
    for _ in range(20):
        last = w.update(0.02, [12.0, 0.0, 9.81], standing=True)
    assert last                                                                       # and 51 degrees that stay are one


def test_let_go_and_imu_watches():
    assert "overload" in LetGoWatch.check({41: 0}, [41], {41: 1 << 5})[41]
    w = ImuWatch(frozen_s=0.1)
    assert w.update(0.02, [0, 0, 0]) == "all zero"
    w.update(0.02, [0.1, 0.2, 0.3])
    for _ in range(5):
        r = w.update(0.02, [0.1, 0.2, 0.3])
    assert r == "frozen"


def test_a_park_of_legs_that_hunt_in_worn_gears_does_not_wait_for_ever_for_their_soles():
    """Two seconds of standing still without a break is what a reading takes, and such legs gave none in forty."""
    m = machine()
    m.mode = "walk"
    st = Status(present=HUB.copy(), jaw=m.jaw_closed, standing_still=True)
    st.reading = True
    run(m, st, [gp.Intent("park")])
    waited = 0
    while m.mode == "walk" and waited < 1000:
        st.standing_still = waited % 40 < 36
        run(m, st)
        waited += 1
    assert 2.5 < waited * LOOP_S < 6.0


def test_a_finger_on_a_trigger_keeps_nobody_from_walking_and_moves_no_jaw_afterwards():
    m = machine()
    m.mode, m.paused, m.held, m.need_centre = "walk", False, False, True
    st = Status(present=HUB.copy(), jaw=m.jaw_open, hands_off=False)
    assert run(m, st, [gp.Intent("walk", (0.1, 0.0, 0.0, False))]).walk == (0.1, 0.0, 0.0, False)
    m = machine()
    m.mode, m.arm_mode, m.need_centre = "arm", "stored", True
    st, was = Status(present=HUB.copy(), jaw=m.jaw_closed, hands_off=False), m.jaw
    run(m, st, [gp.Intent("jaw_rate", -1.0)])
    assert m.jaw == was
    link, held = gp.LinkWatch(), gp.Controls(t=0.0, right_trigger=0.2, presses=["A"])
    link.lost = True
    assert link.try_restore(held)


def test_b_takes_back_a_y_that_still_waits_for_the_stand():
    m = machine()
    m.mode = "walk"
    st = Status(present=HUB.copy(), jaw=m.jaw_open)
    st.standing_still = st.reading = True
    run(m, st, [gp.Intent("mode", "arm")])
    assert m._arm_asked
    assert "staying in Walk" in run(m, st, [gp.Intent("stop")]).messages
    st.reading = False
    run(m, st, cycles=50)
    assert m.mode == "walk" and m.paused
