"""Commands, motion timing and jaw ranges, the motions file, two stances, free control in the mode
machine, and the controller's cycle on the simulated bus."""

import io
import json
import math
import re

import numpy as np
import pytest

from soduck import commands as cmd
from soduck import config
from soduck import gamepad as gp
from soduck import library
from soduck.bus import Bus
from soduck.controller import Controller
from soduck.hwi import HWI
from soduck.modes import ModeMachine, Output, Status, StoredSet
from soduck.motions import MAX_ACCEL, MAX_SPEED, Motion, clamp_jaw, jaw_inside
from soduck.simbus import duck

from test_control import run

HUB = np.zeros(16)
PARK = np.r_[np.zeros(10), np.full(6, 0.5)]
T1 = np.r_[np.full(10, 0.05), np.full(6, -0.4)]


# ------------------------------------------------------------------ commands
def test_commands_give_the_gamepads_intents():
    p = lambda line: cmd.parse(line, 0.9, 0.0)
    assert [i.kind for i in p("start").intents] == ["start"]
    assert p("walk").intents[0].value == "walk" and p("ARM").intents[0].value == "arm"
    assert p("stored").arm_mode == "stored" and not p("stored").intents
    go = p("go 12")
    assert go.select == "12" and go.arm_mode == "stored" and go.intents[0].kind == "go"
    assert p("jaw open").intents[0].value == 0.9 and p("jaw close").intents[0].value == 0.0
    assert p("jaw 30").intents[0].value == pytest.approx(math.radians(30))
    assert p("stance study").intents[0].value == "study"
    move = p("move 0 25 -10 20")
    assert move.repeat == 20 and move.intents[0].value["move"] == pytest.approx((0.0, 0.5, -0.2))
    assert p("status").query == "status" and p("help").query == "help"
    for bad in ("", "go", "jaw", "stance sideways", "move 0 0 60", "fly", "jaw nan", "jaw inf", "jaw 30deg", "move nan 0 0", "move 0 -inf 0",
                "move 0 0 10 0", "move 0 0 10 -5", "move 0 0 10 2.5"):
        with pytest.raises(ValueError):
            p(bad)


def test_help_lists_every_command_and_each_as_it_is_typed():
    typed = []
    for line in cmd.HELP.splitlines():
        first, *others = re.split(r"\s{3,}", line.strip().replace(" [cycles]", ""))[0].split(" | ")
        after = first.split()[0] + " " if first.startswith(("jaw", "stance")) else ""        # "jaw open | close | <degrees>"
        typed += [first, *(after + o for o in others)]
    for blank, word in (("<target>", "12"), ("<degrees>", "30"), ("<x> <y> <z>", "1 2 3")):
        typed = [t.replace(blank, word) for t in typed]
    assert sorted(typed) == sorted(["start", "stop", "park", "unpark", "legs", "shutdown", "walk", "arm", "pause", "free", "stored", "go 12", "jaw open", "jaw close",
                                    "jaw 30", "stance walking", "stance study", "move 1 2 3", "status", "help"])
    for one in typed:
        cmd.parse(one, 0.9, 0.0)


def test_a_byte_that_is_no_letter_does_not_end_the_typed_commands():
    """Half of a Japanese letter that was taken back: `stop` was not heard any more."""
    t = cmd.Terminal(io.TextIOWrapper(io.BytesIO("start\n".encode() + b"\xe3\x81\nstop\n"), encoding="utf-8")).start()
    t.thread.join(2.0)
    lines = t.pending()
    assert lines[0].strip() == "start" and lines[-1].strip() == "stop"


def test_terminal_hands_over_typed_lines():
    t = cmd.Terminal(io.StringIO("start\nstatus\n")).start()
    t.thread.join(1.0)
    assert [line.strip() for line in t.pending()] == ["start", "status"] and t.pending() == []


# ------------------------------------------------------------------ timing and the jaw
@pytest.mark.parametrize("phase", [0.0, 0.5])
def test_a_through_motion_keeps_the_limits_at_the_loops_rate(phase):
    rng = np.random.default_rng(4)
    corners = np.cumsum(rng.uniform(-0.3, 0.3, (5, 16)), axis=0)
    path = np.concatenate([np.linspace(a, b, 40, endpoint=False) for a, b in zip(corners[:-1], corners[1:])] + [corners[-1:]])
    m = Motion(path, through=True)
    t = (np.arange(int(m.duration / config.LOOP_S) + 3) + phase) * config.LOOP_S
    s = np.array([m.at(x) for x in t])
    assert np.abs(np.diff(s, axis=0)).max() / config.LOOP_S <= MAX_SPEED * 1.001
    assert np.abs(np.diff(s, n=2, axis=0)).max() / config.LOOP_S ** 2 <= MAX_ACCEL * 1.001
    assert len(m._stops) >= 3                          # it rests at the sharp corners
    assert np.allclose(s[-1], path[-1])


def test_jaw_ranges_and_the_jaw_path():
    m = Motion([HUB, T1], jaw=(0.0, 0.5), start_jaw=(0.0, 0.1), end_jaw=(0.3, 0.5))
    back = m.reversed()
    assert back.start_jaw == (0.3, 0.5) and back.end_jaw == (0.0, 0.1) and back.jaw == (0.0, 0.5)
    assert jaw_inside(0.2, (0.0, 0.5)) and not jaw_inside(None, (0.0, 0.5)) and jaw_inside(None, None)
    assert clamp_jaw(0.9, (0.0, 0.5)) == 0.5 and clamp_jaw(0.9, None) == 0.9
    j = Motion([HUB, T1, PARK], through=True, jaw_path=[0.0, 0.4, 0.2])
    assert j.start_jaw == (0.0, 0.0) and j.end_jaw == (0.2, 0.2) and j.jaw == (0.0, 0.4)
    assert j.jaw_at(0.0) == 0.0 and j.jaw_at(j.duration) == pytest.approx(0.2)
    assert j.reversed().jaw_at(0.0) == pytest.approx(0.2)
    with pytest.raises(ValueError):
        Motion([HUB, T1], jaw_path=[0.0])


# ------------------------------------------------------------------ the motions file
def motions_file(tmp_path, **change):
    entry = lambda a, b, **jaw: {"postures": [list(a), list((a + b) / 2), list(b)], **jaw}
    data = {"format": 1, "joints": list(config.JOINTS_16), "jaw": {"closed": 0.0, "open": 0.9},
            "sets": {"walking": {"hub": list(HUB), "park": list(PARK), "hub_jaw": [0.0, 0.9],
                                 "motions": {"hub_to_park": entry(HUB, PARK),
                                             "hub_to_7": entry(HUB, T1, jaw=[0.0, 0.5], start_jaw=[0.0, 0.5], end_jaw=[0.2, 0.4])},
                                 "without_path": {"64": "no posture passes"},
                                 "feet_tolerance": {"mm": 3.0, "deg": 2.0}}},
            "restance": {"study>walking": entry(T1, HUB)}}
    data.update(change)
    path = tmp_path / "motions.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    return path


def test_the_motions_file_loads_with_its_jaw_ranges(tmp_path):
    sets, restance, data = library.load(motions_file(tmp_path))
    s = sets["walking"]
    assert s.targets == ["7"] and s.hub_jaw == (0.0, 0.9)
    assert s.library["hub_to_park"].jaw == (0.0, 0.0)              # checked with the jaw closed
    assert s.library["hub_to_7"].end_jaw == (0.2, 0.4) and s.library["hub_to_7"].through
    assert np.allclose(restance[("walking", "study")].postures[-1], T1)
    with pytest.raises(ValueError):
        library.load(motions_file(tmp_path, format=2))
    with pytest.raises(ValueError):
        library.load(motions_file(tmp_path, joints=list(config.JOINTS_16[::-1])))


def test_a_jaw_path_and_each_sets_feet_tolerance_come_from_the_file(tmp_path):
    path = motions_file(tmp_path)
    data = json.loads(path.read_text(encoding="utf-8"))
    walking = data["sets"]["walking"]
    walking["motions"]["hub_to_pickup"] = {"postures": [list(HUB), list(T1), list(T1)], "jaw_path": [0.0, 1.0, 0.06]}
    walking["feet_tolerance"] = {"mm": 3.0, "deg": 2.0}
    data["sets"]["study"] = dict(walking, feet_tolerance=None)
    path.write_text(json.dumps(data), encoding="utf-8")
    sets, _, data = library.load(path)
    pickup = sets["walking"].library["hub_to_pickup"]
    assert pickup.start_jaw == (0.0, 0.0) and pickup.end_jaw == (0.06, 0.06) and pickup.jaw == (0.0, 1.0)
    assert np.allclose(pickup.reversed().jaw_path, [0.06, 1.0, 0.0])
    assert pickup.way_back() is None                   # no checked way back: the file gives no back_jaw
    assert library.feet_tolerance(data) == {"walking": (3.0, 2.0), "study": None}   # none stated: none assumed


def test_run_refuses_a_file_in_which_a_stance_states_no_feet_tolerance(tmp_path):
    from soduck import cli
    path = motions_file(tmp_path)
    data = json.loads(path.read_text(encoding="utf-8"))
    data["sets"]["walking"]["feet_tolerance"] = None
    path.write_text(json.dumps(data), encoding="utf-8")
    said = []
    args = cli.parser().parse_args(["run", "--sim", "--no-pad", "--motions", str(path)])
    assert cli.cmd_run(args, said.append, io.StringIO(""), max_cycles=1) == 1
    assert "no feet tolerance for walking" in said[0] and "none is assumed" in said[0]


def test_the_way_back_from_the_pickup_keeps_the_jaw_closed_on_the_cube():
    down = [HUB, (HUB + T1) / 2, T1, T1]
    pickup = Motion(down, through=True, jaw_path=[0.0, 1.0, 1.0, 0.06], back_jaw=0.06)
    back = pickup.way_back()
    assert np.allclose(back.postures[0], T1) and np.allclose(back.postures[-1], HUB)
    assert np.allclose(back.jaw_path, 0.06) and back.start_jaw == back.end_jaw == (0.06, 0.06)
    assert Motion([HUB, T1], jaw=(0.0, 0.5)).way_back().jaw == (0.0, 0.5)       # any other motion: simply reversed
    m = ModeMachine({"hub_to_park": Motion([HUB, PARK]), "hub_to_pickup": pickup}, HUB, PARK)
    m.mode, m.arm_mode, m.jaw, m.hold = "arm", "stored", 0.06, T1.copy()
    st = Status(present=T1.copy(), jaw=0.06)
    widest = 0.0
    assert m._back_to_hub(st, m.cycle([], st)) is True
    for _ in range(600):
        out = run(m, st)
        widest = max(widest, out.jaw if out.jaw is not None else 0.0)
    assert np.allclose(st.present, HUB) and widest == pytest.approx(0.06)     # never opened on the way
    unchecked = Motion(down, through=True, jaw_path=[0.0, 1.0, 1.0, 0.06])
    m = ModeMachine({"hub_to_park": Motion([HUB, PARK]), "hub_to_pickup": unchecked}, HUB, PARK)
    m.mode, m.arm_mode, m.jaw, m.hold = "arm", "stored", 0.06, T1.copy()
    out = m.cycle([], st := Status(present=T1.copy(), jaw=0.06))
    assert m._back_to_hub(st, out) is False and "no checked way back" in out.messages[-1]


# ------------------------------------------------------------------ the mode machine
def test_a_start_waits_for_the_jaw_to_come_into_range_and_b_cancels_it():
    reach = Motion([HUB, T1], jaw=(0.0, 0.5), start_jaw=(0.0, 0.1))
    m = ModeMachine({"hub_to_park": Motion([HUB, PARK]), "hub_to_1": reach}, HUB, PARK)
    m.mode, m.arm_mode, m.jaw = "arm", "stored", 0.8
    st = Status(present=HUB.copy(), jaw=0.8)
    out = run(m, st, [gp.Intent("go")], jaw_follows=False)
    assert m.mode == "arm" and out.jaw == pytest.approx(0.1) and "waiting for the jaw" in out.messages[0]
    run(m, st, [gp.Intent("stop")], jaw_follows=False)
    assert m.pending is None
    run(m, st, [gp.Intent("go")])                     # this time the jaw follows its command ...
    run(m, st)
    assert m.mode == "moving"                          # ... and the reach starts once it reads inside
    out = run(m, st, cycles=300)
    assert np.allclose(st.present, T1) and 0.0 <= out.jaw <= 0.5


def kept_open(cycles=50):
    m = ModeMachine({"hub_to_park": Motion([HUB, PARK]), "hub_to_1": Motion([HUB, T1], jaw=(0.0, 0.5), start_jaw=(0.0, 0.1))}, HUB, PARK)
    m.mode, m.arm_mode, m.jaw = "arm", "stored", 0.8
    st = Status(present=HUB.copy(), jaw=0.8)
    run(m, st, [gp.Intent("go")], cycles=cycles, jaw_follows=False)          # one second: the jaw stands still at 46 degrees
    return m, st


def test_a_jaw_that_is_blocked_again_gives_the_hand_the_whole_time_again():
    m, st = kept_open()
    for blocked in (0.8, 0.0):
        st.jaw = 0.0
        run(m, st, cycles=100, jaw_follows=False)
        assert m.mode == "arm"                                               # two of the three seconds
        st.jaw = blocked
        run(m, st, cycles=20 if blocked else 1, jaw_follows=False)
    run(m, st, cycles=60, jaw_follows=False)
    assert m.mode == "moving"


def test_what_a_reading_leaves_out_or_a_press_adds_does_not_change_the_three_seconds():
    m, st = kept_open()
    said, inside = [], 0
    for n in range(250):
        st.jaw = None if n % 30 == 7 else 0.2 if n % 8 == 1 else 0.0         # an answer lost, and noise past the range's edge
        said += run(m, st, [gp.Intent("jaw")] if n in (10, 40) else [gp.Intent("go")] if n == 60 else [], jaw_follows=False).messages
        if m.mode == "moving":
            break
        inside += st.jaw == 0.0
    assert 149 <= inside <= 151 and sum("hands away" in t for t in said) == 4 and not any("empty the gripper" in t for t in said), (inside, said)


def test_a_jaw_that_closes_slowly_is_kept_by_nothing():
    m, st = kept_open(cycles=1)
    for n in range(80):                                                      # 1.6 seconds, at half a degree a cycle
        st.jaw = 0.8 - 0.01 * n
        run(m, st, cycles=1, jaw_follows=False)
        if m.mode == "moving":
            break
    assert m.mode == "moving" and st.jaw > 0.1


def test_nobody_is_sent_back_to_the_gripper_in_the_three_seconds_before_a_park():
    m, st = kept_open(cycles=1)
    run(m, st, [gp.Intent("park")], cycles=50, jaw_follows=False)
    st.jaw = 0.0
    said = [t for _ in range(120) for t in run(m, st, jaw_follows=False).messages]
    assert said == ["hands away: the jaw is free, the arm moves in three seconds"] and m.mode == "arm" and m.parking, said


@pytest.mark.parametrize("asked", ["go", "park"])
def test_a_hand_that_works_a_thing_out_of_the_jaw_gets_its_three_seconds(asked):
    """It moves the jaw to and fro, so the jaw never stands still."""
    m, st = kept_open(cycles=1)
    if asked == "park":
        run(m, st, [gp.Intent("park")], cycles=1, jaw_follows=False)
    for n in range(150):
        st.jaw = 0.3 + 0.035 * math.sin(2 * math.pi * 2.0 * n * 0.02)
        run(m, st, cycles=1, jaw_follows=False)
    st.jaw = 0.0
    assert any("hands away" in t for t in run(m, st, jaw_follows=False).messages)
    run(m, st, cycles=140, jaw_follows=False)
    assert m.mode == "arm" and (m.parking or m.pending)


@pytest.mark.parametrize("asked", ["go", "park"])
def test_a_jaw_that_is_blocked_again_in_the_three_seconds_is_told(asked):
    m, st = kept_open()
    if asked == "park":
        run(m, st, [gp.Intent("park")], cycles=50, jaw_follows=False)
    st.jaw = 0.0
    run(m, st, cycles=50, jaw_follows=False)
    st.jaw = 0.2
    said = [t for _ in range(100) for t in run(m, st, jaw_follows=False).messages]
    assert sum("the arm waits" in t for t in said) == 1 and "Press B first, then empty the gripper" in said[0], said


def test_on_the_pad_the_way_out_is_a_held_b():
    m, _ = kept_open(cycles=1)
    m.mode = "park"
    assert "hold B" in m._hands_away()


def test_a_press_in_the_three_seconds_before_a_park_is_not_told_that_the_arm_moves():
    m, st = kept_open(cycles=1)
    run(m, st, [gp.Intent("park")], cycles=50, jaw_follows=False)
    st.jaw = 0.0
    run(m, st, cycles=50, jaw_follows=False)
    assert run(m, st, [gp.Intent("go")], jaw_follows=False).messages == ["hands away: the jaw is free, the arm moves in three seconds"]


def test_a_wait_that_was_ended_does_not_slow_the_next_start():
    m, st = kept_open()
    run(m, st, [gp.Intent("stop")], jaw_follows=False)
    st.jaw = 0.0
    run(m, st, cycles=5, jaw_follows=False)
    run(m, st, [gp.Intent("go")], cycles=2, jaw_follows=False)
    assert m.mode == "moving"


def two_stances():
    study_hub = np.r_[np.full(10, 0.2), np.zeros(6)]
    sets = {"study": StoredSet({"hub_to_park": Motion([study_hub, np.r_[study_hub[:10], PARK[10:]]])}, study_hub,
                               np.r_[study_hub[:10], PARK[10:]]),
            "walking": StoredSet({"hub_to_park": Motion([HUB, PARK])}, HUB, PARK)}
    across = Motion([study_hub, HUB])
    return sets, {("study", "walking"): across, ("walking", "study"): across.reversed()}, study_hub


def test_moving_between_stances_needs_the_robot_lifted_and_the_set_follows():
    sets, restance, study_hub = two_stances()
    m = ModeMachine(sets=sets, restance=restance)
    st = Status(present=study_hub.copy(), jaw=0.0, stance="study")
    run(m, st, [gp.Intent("start")])
    assert m.mode == "arm" and m.stance == "study"
    out = run(m, st, [gp.Intent("stance", "walking")])
    assert m.mode == "arm" and "on its stand" in out.messages[0]
    st.feet_off_ground = True
    run(m, st, [gp.Intent("stance", "walking")], cycles=300)
    assert np.allclose(st.present, HUB)
    st.stance = "walking"
    run(m, st)
    assert m.stance == "walking" and np.allclose(m.hub, HUB)


def half_way_setup(through=True):
    """Two stances whose move between the hubs is a straight line of nine samples, a target in each set."""
    sets, _, study_hub = two_stances()
    for stored in sets.values():                       # a target in each set, so that A has something to do
        stored.library["hub_to_1"] = Motion([stored.hub, np.r_[stored.hub[:10], T1[10:]]])
        stored.targets = ["1"]
    across = Motion(np.linspace(study_hub, HUB, 9), through=through, jaw=(0.0, 0.0))
    return sets, {("study", "walking"): across, ("walking", "study"): across.reversed()}, study_hub


def on_the_move(p, study_hub):
    """Whether a posture lies on the straight move between the study's hub and HUB."""
    s = (p[0] - study_hub[0]) / (HUB[0] - study_hub[0])
    return -1e-9 <= s <= 1 + 1e-9 and np.allclose(p, study_hub + s * (HUB - study_hub), atol=1e-9)


def stop_half_way(m, st, to, study_hub):
    run(m, st, [gp.Intent("stance", to)], cycles=15)
    run(m, st, [gp.Intent("stop")])
    run(m, st, cycles=200)
    assert m.mode == "arm" and not m.stopping and m.half_way and on_the_move(st.present, study_hub)
    assert not np.allclose(st.present, study_hub) and not np.allclose(st.present, HUB)
    st.stance, st.feet_in_tolerance = "none", False      # half way the feet read neither stance
    return st.present.copy()


def test_a_stance_change_stopped_half_way_goes_on_or_back_along_its_own_path_only_lifted():
    sets, restance, study_hub = half_way_setup()

    def follow(m, st, intent):
        out = run(m, st, [intent])
        started, poses, said = m.player.motion, [st.present.copy()], list(out.messages)
        for _ in range(400):
            out = run(m, st)
            poses.append(st.present.copy())
            said += out.messages
        return started, poses, said

    m = ModeMachine(sets=sets, restance=restance)
    st = Status(present=study_hub.copy(), jaw=0.0, stance="study", feet_off_ground=True)
    run(m, st, [gp.Intent("start")])
    m.arm_mode = "stored"
    stopped = stop_half_way(m, st, "walking", study_hub)
    st.feet_off_ground = False                         # set down half way: nothing moves the legs
    for intent in (gp.Intent("go"), gp.Intent("park"), gp.Intent("stance", "walking"), gp.Intent("stance", "study")):
        out = run(m, st, [intent])
        assert "set the robot on its stand first" in out.messages[-1] and np.allclose(st.present, stopped)
    assert not m.parking and m.half_way
    st.feet_off_ground = True
    out = run(m, st, [gp.Intent("mode", "walk")])      # Walk: not from half way, and says why
    assert "half way between the stances: finish the move first (stance walking or stance study)" in out.messages[-1]
    started, poses, said = follow(m, st, gp.Intent("go"))       # A: back along the move to the hub it left
    assert started.through and all(on_the_move(p, study_hub) for p in poses)      # flowing through, as the move does
    assert np.allclose(st.present, study_hub) and m.stance == "study" and not m.half_way
    assert "back to the hub first: press A again there" in said
    st.stance, st.feet_in_tolerance = "study", True
    stop_half_way(m, st, "walking", study_hub)
    started, poses, said = follow(m, st, gp.Intent("stance", "walking"))     # or on to the other hub
    assert all(on_the_move(p, study_hub) for p in poses) and np.allclose(st.present, HUB) and "at the other stance's hub" in said
    assert m.stance == "walking" and not m.half_way    # its set at once, whatever the feet read
    st.stance, st.feet_in_tolerance = "walking", True
    stop_half_way(m, st, "study", study_hub)
    started, poses, said = follow(m, st, gp.Intent("park"))     # Park: back to the hub along the move, then the checked park
    assert np.allclose(st.present, PARK) and m.mode == "park"
    arm_moved = [p for p in poses if not np.allclose(p[10:], HUB[10:])]
    assert arm_moved and all(np.allclose(p[:10], HUB[:10]) for p in arm_moved)    # never parked with the legs half way
    assert all(on_the_move(p, study_hub) for p in poses if not any(p is q for q in arm_moved))
    fresh = ModeMachine(sets=sets, restance=restance)  # the legs on the move's line with no move stopped, as after
    fresh.stance, fresh.mode, fresh.hold = "walking", "arm", stopped.copy()      # walking: Park parks them where they are
    fresh._use_set(sets["walking"])
    st = Status(present=stopped.copy(), jaw=0.0, stance="none", feet_in_tolerance=False)
    assert fresh._between_hubs(st) is None
    out = run(fresh, st, [gp.Intent("park")])
    assert fresh.mode == "moving" and fresh.player.motion.name == "park, legs where they stopped"


def test_a_battery_that_turns_critical_stops_a_reach_and_no_way_home():
    """A move between the stances and a way back end at a hub, where the park starts; stopped, the first would leave the legs half way."""
    sets, restance, study_hub = half_way_setup()
    told = {}
    for what, first in (("the move between the stances", [gp.Intent("stance", "walking")]), ("out", [gp.Intent("go")]), ("back", [gp.Intent("go")])):
        m = ModeMachine(sets=sets, restance=restance)
        st = Status(present=study_hub.copy(), jaw=0.0, stance="study", feet_off_ground=True)
        run(m, st, [gp.Intent("start")])
        m.arm_mode = "stored"
        run(m, st, first, cycles=300 if what == "back" else 5)
        if what == "back":
            run(m, st, [gp.Intent("go")], cycles=5)
        assert m.mode == "moving"
        st.battery, told[what] = "critical", []
        for _ in range(600):
            out = run(m, st)
            told[what] += out.messages
            if what == "the move between the stances" and np.allclose(st.present, HUB):
                st.stance = "walking"
        assert m.mode == "park", (what, told[what][-3:])
    assert "battery critical: the arm stops here, and then it parks" in told.pop("out")
    assert all("battery critical: the arm parks after this motion" in t and "stopped: holding" not in t for t in told.values())


def test_the_legs_stop_where_they_are_if_the_robot_is_set_down_while_they_move_between_the_stances():
    sets, restance, study_hub = half_way_setup()
    m = ModeMachine(sets=sets, restance=restance)
    st = Status(present=study_hub.copy(), jaw=0.0, stance="study", feet_off_ground=True)
    run(m, st, [gp.Intent("start")])
    run(m, st, [gp.Intent("stance", "walking")], cycles=10)
    st.feet_off_ground = False
    before = st.present.copy()
    out = run(m, st)
    assert m.mode == "arm" and m.half_way and "a foot touches while the legs move" in out.messages[-1]
    run(m, st, cycles=20)
    assert np.allclose(st.present, before) and on_the_move(before, study_hub) and not np.allclose(before, study_hub)
    st.feet_off_ground, st.stance, st.feet_in_tolerance = True, "none", False
    run(m, st, [gp.Intent("stance", "walking")], cycles=300)
    assert np.allclose(st.present, HUB) and m.stance == "walking" and not m.half_way
    waiting = ModeMachine(sets=sets, restance=restance)       # a start waiting for the jaw asks for the lift again
    waiting.mode, waiting.stance, waiting.hold = "arm", "study", study_hub.copy()
    waiting.pending = (restance[("study", "walking")], "restance")
    st = Status(present=study_hub.copy(), jaw=0.0, stance="study", feet_off_ground=False)
    out = run(waiting, st)
    assert waiting.pending is None and waiting.mode == "arm" and "set the robot on its stand first" in out.messages[-1]


def test_a_park_goes_on_after_a_lost_link_and_b_or_a_watch_stops_it():
    def parking():
        m = ModeMachine({"hub_to_park": Motion(np.linspace(HUB, PARK, 9), through=True), "hub_to_1": Motion([HUB, T1])}, HUB, PARK)
        st = Status(present=HUB.copy(), jaw=0.0)
        run(m, st, [gp.Intent("start")])
        run(m, st, [gp.Intent("park")], cycles=10)
        assert m.mode == "moving" and m.parking
        return m, st

    m, st = parking()
    st.link_lost = True
    run(m, st, cycles=60)
    held = st.present.copy()
    st.link_lost = False
    run(m, st, cycles=5)
    assert np.allclose(st.present, held) and not np.allclose(held, PARK)     # held until A
    run(m, st, [gp.Intent("go")], cycles=300)
    assert m.mode == "park" and np.allclose(st.present, PARK)
    m, st = parking()
    out = run(m, st, [gp.Intent("stop")])               # B: the park is cancelled and slows to a stop on its path
    assert not m.parking and "parking cancelled" in out.messages and m.stopping
    run(m, st, cycles=100)
    assert m.mode == "arm" and not np.allclose(st.present, PARK) and m.stopped is m.park_path
    shares = [(st.present[10] - HUB[10]) / (PARK[10] - HUB[10])]
    run(m, st, [gp.Intent("park")])                     # Park again: on to the pad from where it stopped, never back first
    for _ in range(300):
        shares.append((run(m, st).pose[10] - HUB[10]) / (PARK[10] - HUB[10]))
    assert m.mode == "park" and np.allclose(st.present, PARK) and m.stopped is None
    assert all(b >= a - 1e-9 for a, b in zip(shares, shares[1:]))
    m, st = parking()
    run(m, st, [gp.Intent("stop")], cycles=100)
    m.arm_mode = "stored"
    out = run(m, st, [gp.Intent("go")], cycles=300)     # or A: back to the hub along it
    assert m.mode == "arm" and np.allclose(st.present, HUB) and m.stopped is None
    m, st = parking()
    out = run(m, st, [gp.Intent("stop", why="watch")])  # a servo watch: held at once
    at = st.present.copy()
    assert m.mode == "arm" and not m.parking and "stopped: holding" in out.messages
    for k in range(50):                                 # the trip is sent every cycle while it lasts, and a weak
        st.present = at - 0.002 * (k + 1)               # joint reads ever further below its goal: the goal stays
        assert np.allclose(m.cycle([gp.Intent("stop", why="watch")], st).pose, at)
    m.cycle([], st)                                     # the trip ends; a later one (the let-go check trips once a
    st.present = at - 0.05                              # second) keeps the hold, which would otherwise sink each time
    assert np.allclose(m.cycle([gp.Intent("stop", why="watch")], st).pose, at)
    m.arm_mode = "stored"
    assert np.allclose(m.cycle([gp.Intent("stop")], st).pose, at)      # so does B at rest

    class Jog:                                          # free control: a jog's goal runs ahead of the arm
        jaw, moving = 0.0, True

        def leans(self, pose):
            return False

        def take_over(self, pose, jaw, stuck=False):
            self.goal = np.asarray(pose, float)

        refuse = False

        def step(self, value, jaw):
            if any(value["move"]) and not self.refuse:
                self.goal = self.goal + 0.01
            return self.goal, jaw, "refused" if self.refuse and any(value["move"]) else None

        def way_back(self):
            return None

    m, st = parking()
    run(m, st, [gp.Intent("stop")], cycles=100)
    m.free, m.free_ready, m.arm_mode = Jog(), True, "free"
    m.hold = st.present + 0.1                           # a jog pushing into something: the arm lags its goal
    out = m.cycle([gp.Intent("stop", why="watch")], st)
    assert np.allclose(out.pose, st.present)            # held where it is, not pushing on towards the goal
    m.free.moving = False
    held = m.cycle([], st).pose.copy()
    st.present = held - 0.003                           # settled a little short; a later trip keeps the hold
    assert np.allclose(m.cycle([gp.Intent("stop", why="watch")], st).pose, held)
    m.free.refuse = True                                # the stick held into a refusal: the arm does not move,
    m.cycle([gp.Intent("jog", {"move": (1.0, 0.0, 0.0), "turn": (0.0, 0.0, 0.0)})], st)    # nor does the hold
    st.present = held - 0.006
    assert np.allclose(m.cycle([gp.Intent("stop", why="watch")], st).pose, held)
    m.free.refuse = False
    m.cycle([gp.Intent("jog", {"move": (1.0, 0.0, 0.0), "turn": (0.0, 0.0, 0.0)})], st)    # jogged again:
    st.present = m.hold - 0.05                          # the next trip holds where the arm then reads, and the legs, which carry it, where they were sent
    held = m.cycle([gp.Intent("stop", why="watch")], st).pose
    assert np.allclose(held[10:], st.present[10:]) and np.allclose(held[:10], st.present[:10] + 0.05)
    st.present = held.copy()
    m.free.jaw = 0.02
    m.cycle([], st)                                     # free control sends the guard's jaw
    m.jaw = 0.9                                         # a jaw move the guard holds back: a trip sends the guard's
    assert m.cycle([gp.Intent("stop", why="watch")], st).jaw == pytest.approx(0.02)
    m.cycle([], st)
    m.free.jaw = 0.6
    m.cycle([gp.Intent("jog", {"move": (1.0, 0.0, 0.0), "turn": (0.0, 0.0, 0.0)})], st)
    m.cycle([gp.Intent("arm_mode", "stored")], st)      # RB to stored away from the hub: the jaw stays where the
    out = m.cycle([gp.Intent("jaw")], st)               # guard left it, X included; free control is kept
    assert out.jaw == pytest.approx(0.6) and not m.free_ready and m._free_goal     # handed over, its goal held
    m.hold = st.present + 0.1                           # its goal ran ahead of a blocked arm: a trip relieves it
    out = m.cycle([gp.Intent("stop", why="watch")], st)
    assert out.jaw == pytest.approx(0.6) and np.allclose(out.pose[10:], st.present[10:])
    m.cycle([gp.Intent("arm_mode", "free")], st)
    m.cycle([], st)                                     # free control again
    m.arm_mode = "stored"                               # typed: the controller sets the mode directly
    assert m.cycle([gp.Intent("jaw")], st).jaw == pytest.approx(0.6)
    m.cycle([gp.Intent("arm_mode", "free")], st)
    m.cycle([], st)
    assert m.cycle([gp.Intent("arm_mode", "stored"), gp.Intent("jaw")], st).jaw == pytest.approx(0.6)   # RB and X at once
    m = ModeMachine({"hub_to_park": Motion(np.linspace(HUB, PARK, 9), through=True, jaw=(0.0, 0.1)),
                     "hub_to_1": Motion([HUB, T1])}, HUB, PARK)
    st = Status(present=HUB.copy(), jaw=0.6)
    run(m, st, [gp.Intent("start")])
    m.free, m.free_ready, m.arm_mode = Jog(), True, "free"
    m.free.jaw, m.free.moving = 0.6, False
    m.cycle([], st)
    out = m.cycle([gp.Intent("park")], st)              # Park waits for the jaw to close
    assert "parking: waiting for the jaw to close (press B first, then empty the gripper)" in out.messages and out.jaw < 0.1
    st.jaw = 0.3                                        # closing, when a trip comes: it keeps closing, never reopens
    assert m.cycle([gp.Intent("stop", why="watch")], st).jaw == pytest.approx(out.jaw)
    m, st = parking()
    run(m, st, cycles=30)
    sent = run(m, st).pose.copy()
    st.present = None                                   # a servo silent as the trip comes: held where it was sent,
    out = m.cycle([gp.Intent("stop", why="watch")], st)     # not back where the park began
    assert np.allclose(out.pose, sent) and not np.allclose(out.pose, HUB)


def test_a_slower_motion_goes_on_and_back_at_its_own_speed_after_a_stop():
    slow = Motion(np.linspace(HUB, T1, 9), speed=math.radians(12), through=True, jaw=(0.0, 0.1))
    for target in ("1", None):                           # on to the target, or back to the hub by Park
        m = ModeMachine({"hub_to_park": Motion(np.linspace(HUB, PARK, 9), through=True, jaw=(0.0, 0.1)), "hub_to_1": slow}, HUB, PARK)
        st = Status(present=HUB.copy(), jaw=0.0)
        run(m, st, [gp.Intent("start")])
        m.arm_mode = "stored"
        run(m, st, [gp.Intent("go", 1)], cycles=40)
        run(m, st, [gp.Intent("stop")], cycles=100)
        assert m.stopped is not None and 0.0 < abs(st.present[10]) < 0.3
        run(m, st, [gp.Intent("go", 1) if target else gp.Intent("park")])
        sent = [st.present.copy()] + [run(m, st).pose.copy() for _ in range(40)]
        assert 0 < np.abs(np.diff(sent, axis=0)).max() / config.LOOP_S <= math.radians(12) * 1.01


def test_park_pressed_while_b_slows_the_arm_parks_once_it_holds_and_a_trip_keeps_the_jaw_closed():
    m = ModeMachine({"hub_to_park": Motion(np.linspace(HUB, PARK, 9), through=True, jaw=(0.0, 0.1)),
                     "hub_to_1": Motion([HUB, T1])}, HUB, PARK)
    st = Status(present=HUB.copy(), jaw=0.0)
    run(m, st, [gp.Intent("start")])
    m.arm_mode = "stored"
    run(m, st, [gp.Intent("park")], cycles=10)
    run(m, st, [gp.Intent("stop")])
    assert m.stopping
    run(m, st, [gp.Intent("park")])                     # Park while B still slows it
    run(m, st, cycles=400)
    assert m.mode == "park" and np.allclose(st.present, PARK)
    run(m, st, [gp.Intent("unpark")], cycles=10)        # an unpark stopped part way: Park goes back to the pad
    run(m, st, [gp.Intent("stop")], cycles=100)
    assert m.mode == "arm" and m.stopped is not None and not np.allclose(st.present, PARK)
    shares = [(st.present[10] - HUB[10]) / (PARK[10] - HUB[10])]
    run(m, st, [gp.Intent("park")])
    for _ in range(300):
        shares.append((run(m, st).pose[10] - HUB[10]) / (PARK[10] - HUB[10]))
    assert m.mode == "park" and np.allclose(st.present, PARK) and all(b >= a - 1e-9 for a, b in zip(shares, shares[1:]))
    run(m, st, [gp.Intent("unpark")], cycles=10)        # or A: on to the hub
    run(m, st, [gp.Intent("stop")], cycles=100)
    run(m, st, [gp.Intent("go")], cycles=300)
    assert m.mode == "arm" and np.allclose(st.present, HUB)
    run(m, st, [gp.Intent("park")], cycles=60)          # a watch's trip on the park: X keeps to the park's range
    run(m, st, [gp.Intent("stop", why="watch")])
    assert m.stopped is m.park_path
    out = run(m, st, [gp.Intent("jaw")])
    assert out.jaw <= 0.1
    st.jaw = 0.8                                        # held open by something: the park waits, its path built once
    run(m, st, [gp.Intent("park")], jaw_follows=False)
    waiting = m.pending[0]
    run(m, st, cycles=5, jaw_follows=False)
    assert m.pending is not None and m.pending[0] is waiting and np.allclose(st.present, m.hold)
    m = ModeMachine({"hub_to_park": Motion(np.linspace(HUB, PARK, 9), through=True), "hub_to_1": Motion([HUB, T1])}, HUB, PARK)
    st = Status(present=HUB.copy(), jaw=0.0)
    run(m, st, [gp.Intent("start")])
    m.cycle([gp.Intent("stop", why="watch")], st)       # a trip at rest holds the hub
    run(m, st, [gp.Intent("park")], cycles=60)          # then a park, tripped part way: held where it is, not sent
    out = m.cycle([gp.Intent("stop", why="watch")], st)     # back to the hub the earlier trip held
    assert np.allclose(out.pose, st.present) and not np.allclose(out.pose, HUB)


def test_a_pickup_stopped_after_its_grasp_goes_back_with_the_jaw_held_on_the_cube():
    lift = T1 + np.r_[np.zeros(10), np.full(6, 0.2)]
    pickup = Motion([HUB, (HUB + T1) / 2, T1, T1, lift], through=True, jaw_path=[0.0, 1.0, 1.0, 0.06, 0.06], back_jaw=0.06)
    m = ModeMachine({"hub_to_park": Motion([HUB, PARK]), "hub_to_pickup": pickup}, HUB, PARK)
    st = Status(present=HUB.copy(), jaw=0.0)
    run(m, st, [gp.Intent("start")])
    m.arm_mode, m.targets, m.selected = "stored", ["pickup"], 0
    run(m, st, [gp.Intent("go")])
    up = lift - T1
    for _ in range(2000):
        run(m, st)
        s = (st.present - T1) @ up / (up @ up)
        if 0.25 < s < 0.75 and np.allclose(st.present, T1 + s * up):     # lifting the cube, half way up
            break
    run(m, st, [gp.Intent("stop")], cycles=100)
    assert m.mode == "arm" and m.stopped is pickup
    widest = 0.0
    out = run(m, st, [gp.Intent("go")])
    mid = (HUB + T1) / 2
    for _ in range(600):                                # stopped again on the way down past the grasp
        out = run(m, st)
        widest = max(widest, out.jaw)
        s = (st.present - T1) @ (mid - T1) / ((mid - T1) @ (mid - T1))
        if 0.25 < s < 0.75 and np.allclose(st.present, T1 + s * (mid - T1)):
            break
    run(m, st, [gp.Intent("stop")], cycles=100)
    assert m.mode == "arm" and m.stopped is pickup.way_back()
    run(m, st, [gp.Intent("go")])
    for _ in range(600):
        out = run(m, st)
        widest = max(widest, out.jaw)
    assert np.allclose(st.present, HUB) and widest == pytest.approx(0.06)     # never opened on the way


def test_a_pickup_without_a_checked_way_back_is_a_dead_end_once_it_has_grasped():
    pickup = Motion([HUB, (HUB + T1) / 2, T1, T1, T1 + np.r_[np.zeros(10), np.full(6, 0.2)]], through=True, jaw_path=[0.0, 1.0, 1.0, 0.06, 0.06], name="pickup")
    m = ModeMachine({"hub_to_park": Motion([HUB, PARK]), "hub_to_pickup": pickup}, HUB, PARK)
    st = Status(present=HUB.copy(), jaw=0.0)
    run(m, st, [gp.Intent("start")])
    m.arm_mode, m.targets, m.selected = "stored", ["pickup"], 0
    run(m, st, [gp.Intent("go")])
    while not (st.jaw < 0.07 and np.abs(st.present - T1).max() > 0.05 and m.player.t > pickup.duration / 2):
        run(m, st)
    held = run(m, st, [gp.Intent("stop")], cycles=100) and st.present.copy()
    assert m.mode == "arm" and not np.allclose(held, pickup.postures[-1])
    out = run(m, st, [gp.Intent("go")])
    assert "no checked way back from pickup with the jaw held: jog back, or hold the body (tied to its stand: the arm), press the stop: the arm drops" in out.messages and np.allclose(st.present, held)
    assert m._stuck()


@pytest.mark.parametrize("intent", ["go", "park"])
def test_a_pickup_stopped_after_the_jaw_closes_and_before_the_lift_keeps_the_cube(intent):
    # The jaw closes with the arm still: the postures repeat, and only the jaw tells the closing apart
    # from the segment before it, where the jaw is still open (Codex review on #56).
    lift = T1 + np.r_[np.zeros(10), np.full(6, 0.2)]
    pickup = Motion([HUB, (HUB + T1) / 2, T1, T1, lift], through=True, jaw_path=[0.0, 1.0, 1.0, 0.06, 0.06], back_jaw=0.06)
    m = ModeMachine({"hub_to_park": Motion([HUB, PARK]), "hub_to_pickup": pickup}, HUB, PARK)
    st = Status(present=HUB.copy(), jaw=0.0)
    run(m, st, [gp.Intent("start")])
    m.arm_mode, m.targets, m.selected = "stored", ["pickup"], 0
    out = run(m, st, [gp.Intent("go")])
    for _ in range(2000):
        out = run(m, st)
        if out.jaw is not None and out.jaw <= 0.06 + 1e-9 and np.allclose(st.present, T1):   # closed, not yet lifting
            break
    assert np.allclose(st.present, T1) and out.jaw == pytest.approx(0.06)
    run(m, st, [gp.Intent("stop")], cycles=100)
    assert m.mode == "arm" and m.stopped is pickup and np.allclose(st.present, T1)
    widest = 0.0
    run(m, st, [gp.Intent(intent)])
    for _ in range(600):
        out = run(m, st)
        if out.jaw is not None:
            widest = max(widest, out.jaw)
    assert widest == pytest.approx(0.06)                # the jaw never opened: the cube is kept


def test_walk_never_starts_with_the_arm_on_its_pad():
    m = ModeMachine({"hub_to_park": Motion([HUB, PARK])}, HUB, PARK)
    st = Status(present=PARK.copy(), jaw=0.0, stance="walking", jaw_open=True)
    for press in (gp.Intent("start"), gp.Intent("mode", "walk"), gp.Intent("pause"), gp.Intent("walk", (0.1, 0.0, 0.0))):
        for cycles in (1, 50):
            out = run(m, st, [press], cycles=cycles)
            assert m.mode == "park" and out.walk is None, press
    assert np.allclose(st.present, PARK)
    m.mode, m.hold = "arm", HUB.copy()                   # and by the arm's own reading, wherever the program believes it to be
    st.present = PARK.copy()
    out = Output()
    assert not m._carries(st, out) and "off the carry posture: not walking" in out.messages[-1]


def test_walk_is_refused_half_way_and_never_starts_at_the_study_stance():
    sets, restance, study_hub = half_way_setup()
    m = ModeMachine(sets=sets, restance=restance)
    st = Status(present=study_hub.copy(), jaw=0.0, stance="study", feet_off_ground=True)
    run(m, st, [gp.Intent("start")])
    stop_half_way(m, st, "walking", study_hub)
    jogged = st.present.copy()
    jogged[10:] += 0.2                                  # the arm off the move, as a jog leaves it
    st.present, m.hold, st.stance, st.jaw_open = jogged, jogged.copy(), "walking", True    # the feet read walking
    out = run(m, st, [gp.Intent("mode", "walk")])
    assert m.mode == "arm" and "half way between the stances" in out.messages[-1]
    out = Output()
    m._arrived("walk", st, out)                          # a way back that ends off the hub never walks
    assert m.mode == "arm" and "no checked path back to the hub" in out.messages[-1]
    m.hold = study_hub.copy()
    out = Output()
    m._arrived("walk", st, out)                          # nor one that ends at the study's hub
    assert m.mode == "arm" and "Walk only from the walking stance" in out.messages[-1]
    stopped = jogged.copy()
    stopped[10:] -= 0.2

    class Jog:                                          # free control's way back: the jog's own path, reversed
        jaw, moving = 0.0, False

        def leans(self, pose):
            return False

        def take_over(self, pose, jaw, stuck=False):
            pass

        def way_back(self):
            return Motion([jogged, stopped])

    m.free, m.free_ready, m.hold = Jog(), True, jogged.copy()
    st.present = jogged.copy()
    run(m, st, [gp.Intent("stance", "walking")])        # back along the jog onto the move first, then on along it
    for _ in range(400):
        run(m, st)
    assert np.allclose(st.present, HUB) and m.stance == "walking" and not m.half_way
    m.half_way = True
    st.present = HUB.copy()
    run(m, st)                                          # at a hub nothing is left part way
    assert not m.half_way and m.stopped is None
    m._free_goal = True                                 # free control handed over at the hub, then Walk:
    st.stance, st.jaw_open = "walking", True            # the hold is Walk's own
    run(m, st, [gp.Intent("mode", "walk")])
    assert m.mode == "walk" and not m._free_goal
    legs_off = HUB.copy()
    legs_off[:10] = (HUB[:10] + study_hub[:10]) / 2     # walking stopped with the legs off the hub
    fresh = ModeMachine(sets=sets, restance=restance)
    fresh.stance, fresh.mode, fresh.hold = "walking", "arm", legs_off.copy()
    fresh._use_set(sets["walking"])
    st = Status(present=legs_off.copy(), jaw=0.0, stance="walking", feet_in_tolerance=False, jaw_open=True)
    run(fresh, st, [gp.Intent("park")], cycles=4)       # the park with the legs where they stopped, stopped by B
    run(fresh, st, [gp.Intent("stop")], cycles=100)
    assert fresh.mode == "arm" and fresh.stopped is not None
    said = []
    for intents in [[gp.Intent("mode", "walk")]] + [[]] * 300:
        said += run(fresh, st, intents).messages
    assert fresh.mode == "arm" and np.allclose(st.present[:10], legs_off[:10])     # back to the carry posture, no Walk
    assert any(t.startswith("the feet are off their place: hold Y to park") for t in said)
    run(fresh, st, [gp.Intent("park")], cycles=400)
    assert fresh.mode == "park"                         # and the park does go from there

    def legs_off_park(feet_in):
        m = ModeMachine(sets=sets, restance=restance)
        m.stance, m.mode, m.hold, m.arm_mode = "walking", "arm", legs_off.copy(), "stored"
        m._use_set(sets["walking"])
        s = Status(present=legs_off.copy(), jaw=0.0, stance="walking", feet_in_tolerance=feet_in, jaw_open=True)
        return m, s

    fresh, st = legs_off_park(True)                     # with the feet in tolerance: then the settle, then Walk
    run(fresh, st, [gp.Intent("park")], cycles=4)
    run(fresh, st, [gp.Intent("stop")], cycles=100)
    run(fresh, st, [gp.Intent("mode", "walk")], cycles=400)
    assert fresh.mode == "walk" and np.allclose(st.present, HUB)
    fresh, st = legs_off_park(False)                    # its unpark stopped part way: A goes on to the carry posture
    run(fresh, st, [gp.Intent("park")], cycles=400)
    assert fresh.mode == "park"
    run(fresh, st, [gp.Intent("unpark")], cycles=6)
    run(fresh, st, [gp.Intent("stop")], cycles=100)
    assert fresh.stopped is not None and not np.allclose(st.present[10:], HUB[10:])
    run(fresh, st, [gp.Intent("go")], cycles=400)
    assert np.allclose(st.present[10:], HUB[10:]) and np.allclose(st.present[:10], legs_off[:10])


def test_a_set_down_while_the_legs_slow_stops_them_at_once_and_a_wait_for_the_jaw_says_so_once():
    sets, restance, study_hub = half_way_setup()
    m = ModeMachine(sets=sets, restance=restance)
    st = Status(present=study_hub.copy(), jaw=0.0, stance="study", feet_off_ground=True)
    run(m, st, [gp.Intent("start")])
    run(m, st, [gp.Intent("stance", "walking")], cycles=15)
    run(m, st, [gp.Intent("stop")])
    assert m.stopping
    st.feet_off_ground = False                          # set down while B slows the legs
    before = st.present.copy()
    out = run(m, st)
    assert not m.stopping and m.half_way and "a foot touches while the legs move" in out.messages[-1]
    run(m, st, cycles=10)
    assert np.allclose(st.present, before)
    assert run(m, st, [gp.Intent("jaw")]).jaw == pytest.approx(0.0)     # the jaw keeps to the move's range
    lost = ModeMachine(sets=sets, restance=restance)    # the same while a lost link slows them
    st2 = Status(present=study_hub.copy(), jaw=0.0, stance="study", feet_off_ground=True)
    run(lost, st2, [gp.Intent("start")])
    run(lost, st2, [gp.Intent("stance", "walking")], cycles=15)
    st2.link_lost, st2.feet_off_ground = True, False
    at = st2.present.copy()
    run(lost, st2, cycles=10)
    assert np.allclose(st2.present, at) and lost.half_way and lost.player.motion is None
    st.feet_off_ground, st.stance, st.feet_in_tolerance, st.jaw = True, "none", False, 0.8   # lifted, the jaw held open
    said = []
    for _ in range(10):
        said += run(m, st, [gp.Intent("park")] if not said else [], jaw_follows=False).messages
    assert sum("waiting for the jaw" in s for s in said) == 1 and np.allclose(st.present, before)


def test_a_stored_path_leaves_the_kept_ways_back_along_jogs_behind():
    import test_control
    m = test_control.machine()
    m.mode, m.arm_mode = "arm", "stored"
    st = Status(present=test_control.HUB.copy(), jaw=0.0)
    jog_back = Motion([test_control.HUB + 0.1, test_control.HUB])
    jog_back.free = True
    m._free_backs = [jog_back]                          # as a typed go leaves it, in the cycle the reach starts
    assert m._start(m.library["hub_to_t1"], st, Output()) and m._free_backs == []
    m._free_backs = [jog_back]
    assert m._start(jog_back, Status(present=jog_back.postures[0].copy(), jaw=0.0), Output()) and m._free_backs == [jog_back]


def test_a_dropped_target_waits_for_the_hub_before_it_is_named():
    import test_control
    m = test_control.machine()
    m.mode, m.arm_mode = "arm", "stored"
    st = Status(present=test_control.HUB.copy(), jaw=0.0)
    run(m, st, [gp.Intent("go")], cycles=20)
    run(m, st, [gp.Intent("stop")], cycles=100)
    assert m.mode == "arm" and not np.allclose(st.present, test_control.HUB) and m.stopped is not None
    m.dropped = "9"
    out = run(m, st, [gp.Intent("go")])
    assert "back to the hub first: press A again there" in out.messages and m.dropped == "9"
    run(m, st, cycles=300)
    out = run(m, st, [gp.Intent("go")])
    assert np.allclose(st.present, test_control.HUB) and "9 is not stored" in out.messages[-1] and m.mode == "arm"


def test_battery_critical_half_way_on_the_floor_says_so_once_and_parks_once_lifted():
    sets, restance, study_hub = half_way_setup()
    m = ModeMachine(sets=sets, restance=restance)
    st = Status(present=study_hub.copy(), jaw=0.0, stance="study", feet_off_ground=True)
    run(m, st, [gp.Intent("start")])
    stop_half_way(m, st, "walking", study_hub)
    run(m, st, cycles=400)                             # the ten seconds that B gives are over
    st.feet_off_ground, st.battery = False, "critical"
    said, at = [], st.present.copy()
    for k in range(20):
        st.present = at + (0.004 if k % 2 else -0.004)   # a reading that flickers by a count or two
        said += m.cycle([], st).messages
    assert said.count("battery critical: parking") == 1 and sum("set the robot on its stand first" in s for s in said) == 1
    st.feet_off_ground = True                          # lifted: the park goes back along the move, then parks
    for _ in range(600):
        run(m, st)
    assert m.mode == "park" and np.allclose(st.present, np.r_[study_hub[:10], PARK[10:]])


def test_b_promises_no_park_where_the_robot_has_to_be_lifted_first():
    sets, restance, study_hub = half_way_setup()
    m = ModeMachine(sets=sets, restance=restance)
    st = Status(present=study_hub.copy(), jaw=0.0, stance="study", feet_off_ground=True)
    run(m, st, [gp.Intent("start")])
    stop_half_way(m, st, "walking", study_hub)
    run(m, st, cycles=400)
    st.feet_off_ground, st.battery, said = False, "critical", []
    for k in range(1200):
        said += m.cycle([gp.Intent("stop")] if k == 100 else [], st).messages
    assert m.mode == "arm" and sum("set the robot on its stand first" in s for s in said) == 1
    assert not any("tried again" in s for s in said)


def test_leaving_park_after_a_restart_with_the_legs_at_neither_stance_is_refused():
    sets, restance, study_hub = half_way_setup()
    m = ModeMachine(sets=sets, restance=restance)
    on_pad = np.r_[study_hub[:10] + math.radians(20), PARK[10:]]
    st = Status(present=on_pad.copy(), jaw=0.0, stance="none", feet_in_tolerance=False, feet_off_ground=True)
    run(m, st, [gp.Intent("start")])
    assert m.mode == "park"
    out = run(m, st, [gp.Intent("unpark")])
    assert "the legs stand at neither stance" in out.messages[-1] and m.mode == "park" and np.allclose(st.present, on_pad)
    st.stance, st.feet_in_tolerance = m.stance, True    # the feet read the set's stance, as after a park from Walk
    run(m, st, [gp.Intent("unpark")])
    assert m.mode == "moving"


def test_legs_a_few_degrees_off_their_stance_go_there_first_with_the_feet_in_the_air():
    sets, restance, study_hub = half_way_setup()
    m = ModeMachine(sets=sets, restance=restance)
    study = m.sets["study"].hub[:10]
    on_pad = np.r_[study + math.radians(6) * np.array([1, -1] * 5), PARK[10:]]
    st = Status(present=on_pad.copy(), jaw=0.0, stance="none", feet_in_tolerance=False)
    run(m, st, [gp.Intent("start")])
    out = run(m, st, [gp.Intent("unpark")])
    assert "both feet in the air" in out.messages[-1] and np.allclose(st.present, on_pad)
    st.feet_off_ground = True
    legs = []
    run(m, st, [gp.Intent("unpark")])
    for _ in range(30):                                 # B on the way: they hold where they are
        run(m, st)
    out = run(m, st, [gp.Intent("stop")])
    held = st.present.copy()
    run(m, st, cycles=20)
    assert "the legs hold" in out.messages[-1] and np.allclose(st.present, held) and not np.allclose(held[:10], study, atol=0.01)
    run(m, st, [gp.Intent("unpark")])
    for _ in range(100):
        legs.append(st.present[:10].copy())
        run(m, st)
    assert np.allclose(st.present, np.r_[study, PARK[10:]]) and m.mode == "park" and m.stance == "study"
    assert np.abs(np.diff(legs, axis=0)).max() <= math.radians(5) / 50 + 1e-9                 # 5 degrees a second
    st.stance = "study"
    run(m, st, [gp.Intent("unpark")])
    assert m.mode == "moving"


def test_a_settle_goes_only_to_the_hub_of_the_stance_the_feet_read():
    sets, restance, study_hub = two_stances()
    m = ModeMachine(sets=sets, restance=restance)
    st = Status(present=study_hub.copy(), jaw=0.0, stance="study")
    run(m, st, [gp.Intent("start")])
    assert m.stance == "study"
    off = study_hub.copy()
    off[:10] -= 0.1                                    # the arm at the carry posture, the legs elsewhere
    m.arm_mode, m.hold = "stored", off.copy()
    st = Status(present=off.copy(), jaw=0.0, stance="none", feet_in_tolerance=True)
    out = m.cycle([], st)
    assert m._back_to_hub(st, out) is False and m.player.motion is None      # no stance read: no settle anywhere
    st.stance = "walking"                              # the feet are in the other stance: its hub, never the study's
    out = m.cycle([], st)
    assert m._back_to_hub(st, out) is True and "walking stance" in out.messages[-1]
    assert m.stance == "walking" and m.player.motion.name == "settle at the hub" and m.straightens
    assert np.allclose(m.player.motion.postures[-1], HUB) and np.allclose(m.hub, HUB)
    alone = ModeMachine(sets={"study": sets["study"]})  # one set: it is the stance, whatever the status names
    alone.mode, alone.arm_mode, alone.hold = "arm", "stored", off.copy()
    st = Status(present=off.copy(), jaw=0.0, feet_in_tolerance=True)
    assert st.stance == "walking" and alone._back_to_hub(st, alone.cycle([], st)) is True
    assert np.allclose(alone.player.motion.postures[-1], study_hub)


def test_the_selected_target_is_kept_by_name_when_the_set_changes():
    hub2 = np.r_[np.full(10, 0.2), np.zeros(6)]
    park2, t2 = np.r_[hub2[:10], PARK[10:]], np.r_[hub2[:10], T1[10:]]
    long = StoredSet({"hub_to_park": Motion([HUB, PARK]), "hub_to_1": Motion([HUB, T1]), "hub_to_2": Motion([HUB, T1]),
                      "hub_to_3": Motion([HUB, T1]), "hub_to_5": Motion([HUB, T1])}, HUB, PARK)
    short = StoredSet({"hub_to_park": Motion([hub2, park2]), "hub_to_3": Motion([hub2, t2]), "hub_to_5": Motion([hub2, t2])},
                      hub2, park2)
    m = ModeMachine(sets={"walking": long, "study": short})
    m.selected = long.targets.index("3")                # third of four
    m._use_set(short)
    assert m.selected == 0 and m.targets[m.selected] == "3" and m.dropped is None   # the same target, first of two here
    m.selected = short.targets.index("5")               # second of two
    m._use_set(long)
    assert m.selected == 3 and m.targets[m.selected] == "5"      # and fourth of four there
    m.selected = long.targets.index("2")
    m._use_set(short)
    assert m.selected == 0 and m.dropped == "2"         # not in this set: the first, never past the end
    m._use_set(long)
    assert m.targets[m.selected] == "2" and m.dropped is None    # back where it is stored: chosen again, nothing to say
    m._use_set(short)
    m.stance, m.mode, m.arm_mode, m.hold = "study", "arm", "stored", hub2.copy()
    st = Status(present=hub2.copy(), jaw=0.0, stance="study")
    out = run(m, st, [gp.Intent("go")])
    assert m.mode == "arm" and "2 is not stored at the study stance" in out.messages[-1]    # said before anything moves
    run(m, st, [gp.Intent("go")])
    assert m.mode == "moving" and m.player.motion is short.library["hub_to_3"]
    m._use_set(long)
    m.selected = long.targets.index("1")
    m._use_set(short)
    assert m.dropped == "1"
    m.mode, m.hold = "arm", hub2.copy()
    m.player.stop()
    run(m, st := Status(present=hub2.copy(), jaw=0.0, stance="study"), [gp.Intent("select", 1)])
    assert m.dropped is None and m.targets[m.selected] == "5"    # a new choice: nothing is held back at the next A
    run(m, st, [gp.Intent("go")])
    assert m.mode == "moving" and m.player.motion is short.library["hub_to_5"]


def test_the_jaw_keeps_to_its_path_while_a_lost_link_slows_the_pickup():
    down = [HUB, (HUB + T1) / 2, T1, T1]
    pickup = Motion(down, through=True, jaw_path=[0.0, 1.0, 1.0, 0.06], back_jaw=0.06)
    assert pickup.way_back() is pickup.way_back()        # built once, not every cycle of a wait
    park = Motion([HUB, PARK])
    assert park.way_back().jaw is None
    park.jaw = park.start_jaw = park.end_jaw = (0.0, 0.0)        # as StoredSet closes the park's jaw
    assert park.way_back().jaw == (0.0, 0.0)             # a way back built before that is not kept
    m = ModeMachine({"hub_to_park": Motion([HUB, PARK]), "hub_to_pickup": pickup}, HUB, PARK)
    m.mode, m.arm_mode, m.jaw = "arm", "stored", 0.0
    m.selected = m.targets.index("pickup")
    st = Status(present=HUB.copy(), jaw=0.0)
    run(m, st, [gp.Intent("go")])
    run(m, st, cycles=15)
    assert m.mode == "moving" and st.jaw > 0.0
    st.link_lost = True
    moved = 0.0
    for _ in range(40):
        before = st.jaw
        out = run(m, st)
        assert out.jaw == pytest.approx(pickup.jaw_at(m.player.t)) and m.jaw == out.jaw
        moved += abs(out.jaw - before)
    assert moved > 0.0                                   # it did move while slowing, and stayed on its path


class FakeFree:
    """Moves the arm 0.01 rad a cycle while the stick is held and brakes for two cycles after."""

    def __init__(self):
        self.jaw, self.coast, self.values = None, 0, []

    @property
    def moving(self):
        return self.coast > 0

    def leans(self, present):
        return False

    def take_over(self, present, jaw, stuck=False):
        self.q, self.start, self.jaw = np.array(present, float), np.array(present, float), jaw

    def step(self, value, jaw):
        self.values.append(value)
        if any(value["move"]):
            self.coast = 2
        elif self.coast:
            self.coast -= 1
        else:
            return self.q.copy(), jaw, None
        self.q[10:] += 0.01
        self.jaw = jaw
        return self.q.copy(), jaw, None

    def way_back(self):
        return None if np.allclose(self.q, self.start) else Motion([self.q, self.start], name="back", through=True)


def test_free_control_keeps_stepping_while_the_jog_brakes_and_goes_back_along_it():
    free = FakeFree()
    m = ModeMachine({"hub_to_park": Motion([HUB, PARK])}, HUB, PARK, free=free)
    m.mode = "arm"
    st = Status(present=HUB.copy(), jaw=0.9)
    jog = gp.Intent("jog", {"move": (1.0, 0.0, 0.0), "turn": (0.0, 0.0, 0.0)})
    for _ in range(5):
        run(m, st, [jog])
    run(m, st, cycles=4)
    assert len(free.values) == 7 and not any(free.values[-1]["move"])   # two braking steps, then none
    assert np.allclose(st.present[10:], 0.07)
    run(m, st, [gp.Intent("mode", "walk")], cycles=300)
    assert m.mode == "walk" and m.paused and np.allclose(st.present, HUB)


# ------------------------------------------------------------------ the controller on the simulated bus
class Lines:
    def __init__(self):
        self.queue = []

    def pending(self):
        out, self.queue = self.queue, []
        return out


@pytest.mark.parametrize("goal", [[], ["on"]])
def test_controller_starts_powers_up_gently_and_walks_on_the_simulated_bus(monkeypatch, goal):
    """goal: on the real servo a goal alone may switch the torque on. All legs read as left holding then, and took it at full stiffness."""
    from soduck import arm as armlib
    from soduck import simbus
    monkeypatch.setattr(simbus, "GOAL", goal)
    port = duck(config.ALL_IDS.values())
    hwi = HWI(bus=Bus(port))
    sets = {"walking": StoredSet({"hub_to_park": Motion([HUB, PARK])}, HUB, PARK)}
    lines, said = Lines(), []
    c = Controller(hwi, sets, arm=armlib.load_arm(), terminal=lines, say=said.append)
    assert all(ok for _, ok, _ in c.start_checks())
    t = 0.0

    def cycle(*typed, n=1):
        nonlocal t
        lines.queue += list(typed)
        for _ in range(n):
            step = c.cycle(now=t)
            port.step(config.LOOP_S)
            t += config.LOOP_S
        return step

    step = cycle()
    assert c.machine.mode == "idle" and not step.policy and not port.servos[20].get("Torque_Enable")
    cycle("start")
    assert c.machine.mode == "arm" and "started in Arm at the hub" in said
    assert port.servos[20].get("Torque_Enable") and port.servos[20].get("P_Coefficient") == 2
    cycle(n=60)
    assert port.servos[20].get("P_Coefficient") == 32                # raised after a second
    cycle("walk")
    assert c.machine.mode == "arm" and "open the jaw before walking" in said
    cycle("jaw open", n=30)
    assert hwi.jaw() == pytest.approx(0.9, abs=0.01)
    step = cycle("walk")
    assert c.machine.mode == "walk" and step.paused and not step.policy
    step = cycle("pause")
    assert step.policy and step.commands == [0.0] * 7


def test_what_is_typed_wrong_is_answered_and_the_loop_goes_on():
    from soduck import arm as armlib
    port, lines, said = duck(config.ALL_IDS.values()), Lines(), []
    c = Controller(HWI(bus=Bus(port)), {"walking": StoredSet({"hub_to_park": Motion([HUB, PARK])}, HUB, PARK)}, arm=armlib.load_arm(), terminal=lines, say=said.append)
    for n, (typed, answer) in enumerate([("start", "started in Arm at the hub"), ("help", cmd.HELP), ("jaw nan", "not a number: 'nan'"), ("flap", "not a command: 'flap' (type help)"),
                                         ("go nowhere", "no stored target nowhere in the walking set")]):
        lines.queue.append(typed)
        c.cycle(now=n * config.LOOP_S)
        assert said[-1] == answer
    assert c.machine.mode == "arm" and np.allclose(c.machine.hold, HUB) and c.machine.jaw == 0.0


def test_before_the_arm_was_ever_read_the_policy_is_told_that_it_is_at_the_hub():
    c = Controller(HWI(bus=Bus(duck(config.ALL_IDS.values()))), {"walking": StoredSet({}, HUB + 0.1, PARK)})
    pose, jaw = c._arm_seen(None, None)
    assert np.allclose(pose, 0.1) and jaw == c.machine.jaw_open


def test_the_controller_reads_the_stance_with_the_tolerance_it_was_given(monkeypatch):
    from soduck import arm as armlib
    seen = []
    monkeypatch.setattr(armlib, "stance_of", lambda arm, legs, hubs, tolerance, stands=None: seen.append(tolerance) or "walking")
    port = duck(config.ALL_IDS.values())
    sets = {"walking": StoredSet({"hub_to_park": Motion([HUB, PARK])}, HUB, PARK)}
    c = Controller(HWI(bus=Bus(port)), sets, arm=armlib.load_arm(), terminal=Lines(), say=lambda text: None,
                   feet_tolerance={"walking": (1.0, 0.5)})
    c.cycle(now=0.0)
    assert seen and seen[-1] == {"walking": (1.0, 0.5)}          # not the 5 mm and 3 deg of a Controller built bare


def test_a_typed_target_is_a_new_choice_and_is_not_held_back():
    from soduck import arm as armlib
    port = duck(config.ALL_IDS.values())
    sets = {"walking": StoredSet({"hub_to_park": Motion([HUB, PARK]), "hub_to_7": Motion([HUB, T1])}, HUB, PARK)}
    lines = Lines()
    c = Controller(HWI(bus=Bus(port)), sets, arm=armlib.load_arm(), terminal=lines, say=lambda text: None)
    c.machine.dropped = "08"                             # a target the set in use does not have, chosen at the other stance
    lines.queue.append("go 7")
    c.cycle(now=0.0)
    assert c.machine.dropped is None and c.machine.targets[c.machine.selected] == "7"


def test_run_hands_the_files_feet_tolerance_to_the_controller(tmp_path, monkeypatch):
    from soduck import cli
    from soduck import controller as controller_module
    seen, real = {}, controller_module.Controller

    def spy(*args, **kwargs):
        seen.update(kwargs)
        return real(*args, **kwargs)

    monkeypatch.setattr(controller_module, "Controller", spy)
    args = cli.parser().parse_args(["run", "--sim", "--no-pad", "--motions", str(motions_file(tmp_path))])
    assert cli.cmd_run(args, lambda text: None, io.StringIO(""), max_cycles=1) == 0
    assert seen["feet_tolerance"] == {"walking": (3.0, 2.0)}


def test_controller_start_checks_name_the_missing_servo_and_old_head_ids():
    port = duck([*config.ALL_IDS.values(), 31])
    port.servos[43].mute = True
    hwi = HWI(bus=Bus(port))
    c = Controller(hwi, {"walking": StoredSet({}, HUB, PARK)}, say=lambda text: None)
    results = {what: (ok, text) for what, ok, text in c.start_checks(files=[("policy", "no/such/file.onnx")])}
    assert not results["policy"][0] and "missing" in results["policy"][1]
    assert not results["servos"][0] and "43" in results["servos"][1]
    assert not results["old head IDs"][0] and "31" in results["old head IDs"][1]
    assert not c.start_checks_ok


def test_the_watches_take_their_limits_from_the_servos_and_the_saturation_figures():
    import json
    import math
    from soduck import controller as ctl
    port = duck(config.ALL_IDS.values())
    port.servos[41].set("Torque_Limit", 474)
    port.servos[12].set("Max_Temperature_Limit", 65)
    hwi = HWI(bus=Bus(port))
    c = Controller(hwi, {"walking": StoredSet({}, HUB, PARK)}, say=lambda text: None)
    results = {what: (ok, text) for what, ok, text in c.start_checks()}
    assert results["servo limits"][0] and results["saturation figures"] == (True, "saturation figures: predicted (robot/tools/saturation.py)")
    assert c.saturation.torque_limits[41] == 474 and set(c.saturation.torque_limits) == set(config.ARM_IDS.values()) - {46}
    assert c.temperature.limits[12] == 65 and len(c.temperature.limits) == 17
    predicted = json.loads(ctl.SATURATION.read_text(encoding="utf-8"))["joints"]
    assert c.saturation.error_limit(41) == pytest.approx(math.radians(predicted["shoulder_pitch"]["max_error_deg"]))
    # stage 2's figures, kept in ~/duck_config.json, take precedence
    hwi.saturation = {"max_time_s": 0.5, "max_error_deg": {"shoulder_pitch": 12.0}}
    assert c.load_saturation()[2] == "saturation figures: stage 2's measurements"
    assert c.saturation.error_limit(41) == pytest.approx(math.radians(12)) and c.saturation.max_time_s == 0.5
    # a servo whose limits cannot be read fails the start checks
    port.servos[44].mute = True
    results = {what: (ok, text) for what, ok, text in c.start_checks()}
    assert not results["servo limits"][0] and "44" in results["servo limits"][1] and not c.start_checks_ok


@pytest.mark.parametrize("jaw_limit", [500, 100])
def test_a_fall_stops_the_policy_holds_everything_and_lowers_the_arms_limits(jaw_limit):
    from soduck import arm as armlib
    from soduck import controller as ctl
    port = duck(config.ALL_IDS.values())
    hwi = HWI(bus=Bus(port))
    sets = {"walking": StoredSet({"hub_to_park": Motion([HUB, PARK])}, HUB, PARK)}
    lines, said = Lines(), []
    port.servos[46].set("Torque_Limit", jaw_limit)
    accel, turn = [np.array([0.0, 0.0, 9.81])], [0.0]               # turn: rad about y, still to come

    def imu():
        now = min(turn[0], 5.0 * config.LOOP_S)                       # at 5 rad/s, as a robot tips over: more counts as a garbage reading
        gyro = 0.01 * np.random.default_rng().standard_normal(3) - [0.0, now / config.LOOP_S, 0.0]
        turn[0] -= now
        return np.r_[gyro, accel[0]]
    c = Controller(hwi, sets, arm=armlib.load_arm(), terminal=lines, say=said.append, imu=imu, feet=lambda: (True, True))
    assert all(ok for _, ok, _ in c.start_checks())
    t = 0.0

    def cycle(*typed, n=1):
        nonlocal t
        lines.queue += list(typed)
        for _ in range(n):
            step = c.cycle(now=t)
            port.step(config.LOOP_S)
            t += config.LOOP_S
        return step

    cycle("start")
    cycle(n=60)
    cycle("jaw open", n=30)
    cycle("walk")
    step = cycle("pause")
    assert c.machine.mode == "walk" and step.policy and c.fall.reference is not None
    turn[0] = tilt = math.radians(30)
    accel[0] = 9.81 * np.array([math.sin(tilt), 0.0, math.cos(tilt)])
    step = cycle(n=20)
    assert c.machine.mode == "walk" and step.policy                    # 30 degrees: still walking
    tilt = math.radians(50)
    turn[0] = math.radians(20)
    accel[0] = 9.81 * np.array([math.sin(tilt), 0.0, math.cos(tilt)])
    step = cycle(n=20)
    assert c.machine.mode == "fallen" and not step.policy
    assert any(text.startswith("fallen: press the stop now") for text in said)
    assert all(port.servos[config.ARM_IDS[n]].get("Torque_Limit") == ctl.FALL_TORQUE_LIMIT for n in config.ARM)
    assert port.servos[46].get("Torque_Limit") == min(ctl.FALL_TORQUE_LIMIT, jaw_limit)
    assert port.servos[20].get("Torque_Enable") == 1 and port.servos[42].get("Torque_Enable") == 1
    goals = {i: s.get("Goal_Position") for i, s in port.servos.items()}
    step = cycle("walk", "park", n=10)
    assert c.machine.mode == "fallen" and not step.policy and "fallen: press the stop. Nothing moves until a restart" in said
    assert {i: s.get("Goal_Position") for i, s in port.servos.items()} == goals    # nothing moved
    accel[0] = np.array([0.0, 0.0, 9.81])                                           # set upright again: still fallen
    cycle("start", n=5)
    assert c.machine.mode == "fallen"
    for s in port.servos.values():                                                  # the stop, then a power-up:
        s.power_cycle()                                                             # each servo's own limit is back
    assert port.servos[41].get("Torque_Limit") == port.servos[41].get("Max_Torque_Limit")


def test_a_silent_arm_servo_stops_the_arm():
    port = duck(config.ALL_IDS.values())
    hwi = HWI(bus=Bus(port))
    lines, said = Lines(), []
    c = Controller(hwi, {"walking": StoredSet({"hub_to_park": Motion([HUB, PARK])}, HUB, PARK)}, terminal=lines,
                   say=said.append)
    lines.queue.append("start")
    c.cycle(now=0.0)
    port.servos[43].mute = True
    c.cycle(now=0.02)
    c.cycle(now=0.04)
    assert "servo 43: did not answer" in said and "stopped: holding" in said


# ------------------------------------------------------------------ the command line
def test_setup_prepares_one_servo_alone_and_reads_it_back(tmp_path):
    from soduck import cli
    from soduck.simbus import SimPort, SimServo
    said = []
    args = cli.parser().parse_args(["setup", "--port", "x", "--id", "1", "--joint", "wrist_flex", "--dir", str(tmp_path)])
    two = Bus(SimPort([SimServo(1), SimServo(2)]))
    assert cli.cmd_setup(args, two, said.append) == 1 and "one servo at a time" in said[-1]
    port = SimPort([SimServo(1, Homing_Offset=-37, Min_Position_Limit=600)])
    assert cli.cmd_setup(args, Bus(port), said.append) == 0 and said[-1] == "nothing written (add --write)"
    assert 1 in port.servos and port.servos[1].get("Homing_Offset") == -37       # the dry run writes nothing
    args.write = True
    assert cli.cmd_setup(args, Bus(port), said.append, settle_s=0.0) == 0 and said[-1] == "read-back equals the table"
    s = port.servos[44]
    s.power_cycle()                                                        # saved, not only in effect
    assert (s.get("Homing_Offset"), s.get("Min_Position_Limit"), s.get("P_Coefficient"), s.get("Return_Delay_Time")) == (0, 0, 16, 0)
    assert len(list(tmp_path.glob("servo_1_dump_*.json"))) == 2           # the dry run files one too, none overwritten
    assert len(list(tmp_path.glob("servo_44_after_*.json"))) == 1
    held = SimPort([SimServo(1, position=600)])          # by something on its shaft
    servo, step = held.servos[1], held.servos[1].step
    servo.step = lambda dt: (step(dt), setattr(servo, "true_position", 600), servo.set("Present_Position", 600))
    assert cli.cmd_setup(args, Bus(held), said.append, wait=held.step, settle_s=0.0) == 1 and "holds it" in said[-1], said[-1]


def test_check_reports_each_start_check(tmp_path):
    from soduck import cli
    args = cli.parser().parse_args(["check", "--port", str(tmp_path), "--policy", str(tmp_path / "none.onnx")])
    said = []
    code = cli.cmd_check(args, Bus(duck(config.ALL_IDS.values())), said.append)
    assert code == 1 and any("policy file: missing" in s for s in said) and "all seventeen servos answer" in said


def test_run_in_simulation_starts_on_the_pad_and_unparks(tmp_path):
    from soduck import cli
    sets_file = motions_file(tmp_path)
    args = cli.parser().parse_args(["run", "--sim", "--no-pad", "--motions", str(sets_file), "--record", str(tmp_path / "rec.jsonl")])
    said = []
    assert cli.cmd_run(args, said.append, io.StringIO("start\nunpark\nstatus\n"), max_cycles=400) == 0
    assert "started in Park" in said and any(s.startswith("mode moving") for s in said)   # one line a cycle
    rows = (tmp_path / "rec.jsonl").read_text(encoding="utf-8").splitlines()
    assert len(rows) == 400 and json.loads(rows[-1])["mode"] == "arm"


@pytest.mark.parametrize("pose, expected", [("initial", "walk"), ("hub", "arm"), ("stand", "moving"), ("study", "walk")])
def test_walk_to_arm_with_shipped_feet_and_stationary_bus(pose, expected):
    from soduck import arm as armlib, feetech
    from soduck.controller import STILL_S

    port = duck(config.ALL_IDS.values())
    hwi = HWI(bus=Bus(port))
    sets, restance, data = library.load()
    feet = library.feet_tolerance(data)
    assert feet["walking"] == (10., 5.)
    model = armlib.load_arm()
    hub = sets["walking"].hub
    initial = [hwi.init_pos[name] for name in config.STUDY_LEGS]
    assert armlib.feet_offset(model, initial, hub[:10]) == pytest.approx((52.9, 25.5), abs=.05)      # upstream's own standing pose
    legs = {"initial": initial, "hub": hub[:10], "stand": library.stands(data)["walking"][0], "study": sets["study"].hub[:10]}[pose]
    for name, value in zip(config.JOINTS_16, np.r_[legs, hub[10:]], strict=True):
        port.servos[config.ALL_IDS[name]].set("Present_Position", feetech.rad_to_steps(value))
    port.servos[46].set("Present_Position", feetech.rad_to_steps(.9))
    lines, messages = Lines(), []
    c = Controller(hwi, sets, restance, arm=model, terminal=lines, say=messages.append, feet_tolerance=feet, stands=library.stands(data))
    c.machine._use_set(sets["walking"])
    c.machine.stance, c.machine.mode, c.machine.paused = "walking", "walk", True
    for k in range(round(STILL_S * config.LOOP_HZ) + 1):
        c.cycle(now=k * config.LOOP_S)
    lines.queue.append("arm")
    c.cycle(now=STILL_S + config.LOOP_S)
    assert c.machine.mode == expected, messages
    assert ("not standing still with the feet in place: staying in Walk" in messages) == (expected == "walk")


def test_the_press_that_restores_the_link_starts_nothing_that_was_waiting_for_the_jaw_or_the_legs():
    def lost_and_back(m, st):
        st.link_lost = True
        out = run(m, st)
        assert m.pending is None and not m.parking and m.leg_goal is None and "nothing goes on by itself" in " ".join(out.messages)
        st.link_lost, held = False, st.present.copy()
        run(m, st, cycles=300)
        assert np.allclose(st.present, held)

    library = {"hub_to_park": Motion(np.linspace(HUB, PARK, 9), through=True), "hub_to_1": Motion([HUB, T1], jaw=(0.0, 0.5), start_jaw=(0.0, 0.1))}
    for kind in (gp.Intent("go"), gp.Intent("park")):
        m = ModeMachine(library, HUB, PARK)
        st = Status(present=HUB.copy(), jaw=0.0)
        m.mode, m.arm_mode, m.jaw = "arm", "stored", 1.0
        st.jaw = 1.0                                    # something in the gripper
        run(m, st, [kind], cycles=3, jaw_follows=False)
        assert m.pending is not None or m.parking
        st.jaw = 0.0                                    # taken out, the link gone meanwhile
        lost_and_back(m, st)
    m = ModeMachine(library, HUB, PARK)
    st = Status(present=PARK.copy(), jaw=0.0)
    run(m, st, [gp.Intent("start")])
    st.feet_off_ground = True
    m.leg_goal = m.hold[:10] + 0.1
    lost_and_back(m, st)


def test_a_run_whose_terminal_is_gone_goes_on(tmp_path, monkeypatch):
    from soduck import cli
    args = cli.parser().parse_args(["run", "--sim", "--no-pad", "--motions", str(motions_file(tmp_path)), "--record", str(tmp_path / "rec.jsonl")])

    class Gone:
        def write(self, text):
            raise OSError("terminal gone")

        flush = write
    monkeypatch.setattr("sys.stdout", Gone())
    assert cli.cmd_run(args, stdin=io.StringIO("start\nunpark\n"), max_cycles=300) == 0
    assert json.loads((tmp_path / "rec.jsonl").read_text(encoding="utf-8").splitlines()[-1])["mode"] in ("moving", "arm")
