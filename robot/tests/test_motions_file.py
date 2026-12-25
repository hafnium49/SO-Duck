"""The stored motions the program ships (soduck/data/motions.json), as exported from the search (DESIGN 7.6).

The walking set's count is pinned here: it is stated, not required to be 85. A new search that
changes it changes this test with it.
"""

import json
import math

import numpy as np
import pytest

from soduck import config, library
from soduck.motions import MAX_ACCEL, MAX_SPEED

WALKING_TARGETS = 57     # filled in from the search: the number of targets with a path at the walking stance
STUDY_TARGETS = 58       # the same at the study's stance. The study's own 85 is checked apart (as_stored): a
#                            stored target must also keep 5 mm between the arm's bodies, lie on the hub's side of
#                            the wrist-roll stop and have a path, so fewer than 85 are stored

pytestmark = pytest.mark.skipif(not library.MOTIONS.exists(), reason="no stored motions file yet")


@pytest.fixture(scope="module")
def loaded():
    return library.load()


def numbered(names):
    return [n for n in names if n.isdigit()]


def test_both_stances_load_with_their_hubs_parks_and_the_move_between(loaded):
    sets, restance, data = loaded
    assert set(sets) == {"study", "walking"}
    assert data["joints"] == list(config.JOINTS_16)
    assert ("study", "walking") in restance and ("walking", "study") in restance
    move = restance[("study", "walking")]
    assert np.allclose(move.postures[0], sets["study"].hub, atol=1e-4)
    assert np.allclose(move.postures[-1], sets["walking"].hub, atol=1e-4)
    for s in sets.values():
        assert "hub_to_park" in s.library
        assert np.allclose(s.library["hub_to_park"].postures[-1], s.park, atol=1e-4)


def test_the_counts_are_the_ones_the_search_reached(loaded):
    sets, _, data = loaded
    assert len(numbered(sets["walking"].targets)) == WALKING_TARGETS
    assert len(numbered(sets["study"].targets)) == STUDY_TARGETS
    assert data["sets"]["study"]["as_stored"] == 85         # the study's gate, hollow/tests: the model is the study's
    for stance, s in sets.items():
        assert {int(t) for t in numbered(s.targets)} <= set(data["sets"][stance]["covered"])


def test_every_target_is_stored_or_listed_with_why(loaded):
    sets, _, data = loaded
    for stance, s in sets.items():
        stored = set(numbered(s.targets))
        listed = {k for k in data["sets"][stance]["without_path"] if k.isdigit()}
        assert stored.isdisjoint(listed)
        assert stored | listed == {f"{t:02d}" for t in range(96)}
        assert all(data["sets"][stance]["without_path"].values())


def test_every_motion_starts_at_its_hub_inside_the_joint_limits(loaded):
    sets, _, _ = loaded
    limits = config.arm_limits_rad()
    low = np.array([limits[n][0] for n in config.ARM])
    high = np.array([limits[n][1] for n in config.ARM])
    for s in sets.values():
        for name, m in s.library.items():
            assert np.allclose(m.postures[0], s.hub, atol=1e-4), name
            assert (m.postures[:, 10:] >= low - 1e-6).all() and (m.postures[:, 10:] <= high + 1e-6).all(), name


def test_paths_are_finely_sampled_and_played_within_the_speed_limits(loaded):
    sets, _, _ = loaded
    for s in sets.values():
        for name, m in s.library.items():
            assert np.abs(np.diff(m.postures, axis=0)).max() <= np.deg2rad(0.6), name
            for played in (m, m.way_back()):             # every motion and its way back, the jaw's path too
                q = played.samples()
                assert np.abs(np.diff(q, axis=0)).max() / config.LOOP_S <= MAX_SPEED * 1.001, name
                assert np.abs(np.diff(q, n=2, axis=0)).max() / config.LOOP_S ** 2 <= MAX_ACCEL * 1.001, name
                if played.jaw_path is not None:
                    jaw = np.array([played.jaw_at(i * config.LOOP_S) for i in range(len(q))])
                    assert np.abs(np.diff(jaw)).max() / config.LOOP_S <= MAX_SPEED * 1.001, name


def test_a_slower_reach_stays_slow_on_its_way_back_and_when_it_goes_on_after_a_stop(loaded):
    """The legs give way under the arm, and their correction keeps up with a slow one only (spikes/walking/reach.py)."""
    sets, _, data = loaded
    slow = [(stance, name) for stance, s in data["sets"].items() for name, m in s["motions"].items() if m.get("speed_deg_s")]
    assert len(slow) == WALKING_TARGETS + STUDY_TARGETS + 4             # every reach, overhead and the park at both stances among them
    for stance, name in slow:
        m = sets[stance].library[name]
        assert m.speed == m.way_back().speed == math.radians(data["sets"][stance]["motions"][name]["speed_deg_s"]) < MAX_SPEED
    with pytest.raises(ValueError):
        library.motion("too fast", {"postures": [[0.0] * 16, [0.1] * 16], "speed_deg_s": 31})


def test_the_jaw_is_closed_on_every_path_and_at_park_and_the_pickup_carries_its_own(loaded):
    sets, _, _ = loaded
    for stance, s in sets.items():
        for name, m in s.library.items():
            if name == "hub_to_pickup":
                assert m.jaw_path is not None and m.jaw_path[0] == 0.0 and m.jaw_path.max() > np.deg2rad(50)
                assert np.abs(np.diff(m.jaw_path)).max() <= np.deg2rad(0.6)
                back = m.way_back()                    # with the jaw held closed on the cube, as the search checked
                assert back is not None and np.allclose(back.jaw_path, m.jaw_path[-1])
                continue
            assert m.jaw == (0.0, 0.0) and m.start_jaw == (0.0, 0.0), name
            assert m.end_jaw[0] == 0.0, name
        assert s.library["hub_to_park"].end_jaw == (0.0, 0.0)
    assert "hub_to_pickup" in sets["study"].library and "hub_to_pickup" not in sets["walking"].library


def test_each_set_states_its_feet_tolerance(loaded):
    _, _, data = loaded
    tolerance = library.feet_tolerance(data)
    assert set(tolerance) == {"study", "walking"}
    assert all(t is not None and t[0] > 0 and t[1] > 0 for t in tolerance.values())


def test_the_file_is_simulation_only_and_names_its_inputs():
    data = json.loads(library.MOTIONS.read_text(encoding="utf-8"))
    assert data["source"]["simulation_only"] is True
    assert "hollow/targets.csv" in data["source"]["inputs"]


NINE = ("nominal", "floor 0.5", "arm 10 % heavier", "battery low", "mount gives way", "all together 1", "all together 2",
        "all together 3, half the twist", "all together 4, half the twist")


def kept(name):
    """The lines of a kept output, once it is known to be of today's motions and, within a gram, of today's weight on the neck.
    9 g more there tipped two robots over at a reach that had stayed up."""
    import hashlib
    import re
    import xml.etree.ElementTree as ET
    from conftest import ROBOT
    first, *lines = (ROBOT.parent / "spikes/walking" / name).read_text(encoding="utf-8").splitlines()
    assert first.startswith(f"motions.json {hashlib.sha256(library.MOTIONS.read_bytes()).hexdigest()}, "), first
    mount, = (b for b in ET.parse(ROBOT.parent / "hollow/robot.xml").getroot().iter("body") if b.get("name") == "upper_mount")
    grams = 1000 * sum(float(i.get("mass")) for i in mount.iter("inertial"))
    assert float(re.search(r", mount and arm ([\d.]+) g, ", first)[1]) == pytest.approx(grams, abs=1.0)
    return lines


@pytest.mark.parametrize("name", ["reach.txt", "set_down.txt"])
def test_in_the_kept_replays_every_motion_keeps_every_robot_up(loaded, name):
    """Run spikes/walking/reach.py again when the motions change, also with --set-down: from there 50 and 53 tipped a robot over."""
    lines = kept(name)
    assert (lines[0].startswith("The feet as a person sets them down")) == (name == "set_down.txt")
    rows = [line.split(" tip over")[0] for line in lines if " tip over" in line]
    assert rows == [f"{stance}, {robot}: 0 of {len(loaded[0][stance].library)}" for stance in ("walking", "study") for robot in NINE]


@pytest.mark.parametrize("name, sticks", [("free.txt", "random sticks"), ("forward.txt", "sticks pushed to the front")])
def test_in_the_kept_jogs_no_robot_tips_over_and_most_of_them_moved(loaded, name, sticks):
    """Run spikes/walking/free.py again when the motions, free control's margins or its lean change."""
    import re
    from soduck import arm
    rule, *rows = kept(name)
    assert rule.startswith(f"Free control keeps {1000 * arm.FRONT:g} mm of support to the front and {1000 * arm.MARGIN:g} mm to the other sides, "
                           f"and starts where the trunk leans {arm.LEAN_DEG:g} degrees at most.") and sticks in rule
    assert [row.split(":")[0] for row in rows] == ["walking", "study"]
    for stance, row in zip(("walking", "study"), rows):
        jogs = len(NINE) * (1 + sum(n.startswith("hub_to_") for n in loaded[0][stance].library))
        assert f": 0 of {jogs} jogs tip over;" in row and int(re.search(r"; (\d+) jogs moved a joint", row)[1]) > 0.9 * jogs


def test_the_report_gives_the_falls_of_the_kept_jogs_out_of_a_dead_end():
    """These do tip some robots over, and the operator is told to hold the robot there: the figures come from the kept run."""
    import re
    from conftest import ROBOT
    from soduck import arm
    rule, *rows = kept("dead_ends.txt")
    assert rule.startswith("Jogs out of a dead end:") and f"up to {1000 * arm.FRONT:g} mm to the front and {1000 * arm.MARGIN:g} mm to the other sides" in rule
    report = (ROBOT.parent / "spikes" / "walking" / "REPORT.md").read_text(encoding="utf-8")
    assert [row.split(":")[0] for row in rows] == ["walking", "study"]
    for row in rows:
        assert re.search(r": (\d+ of \d+) jogs tip over", row)[1] in report


def test_park_checks_the_legs_actually_held(loaded):
    from soduck.modes import ModeMachine

    sets, _, _ = loaded
    study = sets["study"]
    machine = ModeMachine(sets={"study": study})
    assert machine._park_motion(study.hub) is study.library["hub_to_park"]
    off = study.hub.copy()
    off[9] += np.deg2rad(3)  # with less than 12 mm of support the robot tips over on legs that give way
    assert machine._park_motion(off) is None
    off[:] = study.hub
    off[4] += np.deg2rad(3)  # this one leans the trunk forward
    path = machine._park_motion(off)
    assert path is not None and np.all(path.postures[:, :10] == off[:10])


def test_the_study_leaves_the_pad_on_the_legs_that_lean_the_trunk_forward(loaded):
    """On the hub's own legs the parked arm tipped the robot over (spikes/walking/reach.py)."""
    from soduck import gamepad as gp
    from soduck.modes import ModeMachine, Status

    study = loaded[0]["study"]
    assert np.abs(study.park[:10] - study.hub[:10]).max() > math.radians(5)
    m = ModeMachine(sets={"study": study})
    m.mode, m.hold = "park", np.r_[study.hub[:10], study.park[10:]]
    st = Status(present=m.hold.copy(), at=m.hold.copy(), jaw=0.0, stance="study", feet_off_ground=False)
    out = m.cycle([gp.Intent("unpark")], st)
    assert m.mode == "park" and any("both feet in the air" in t for t in out.messages)
    st.feet_off_ground = True
    m.cycle([gp.Intent("unpark")], st)
    for _ in range(200):
        out = m.cycle([], st)
        st.present = st.at = out.pose.copy()
    assert np.allclose(m.hold, study.park)
    st.feet_off_ground = False
    m.cycle([gp.Intent("unpark")], st)
    assert m.mode == "moving" and np.allclose(m.player.motion.postures, study.library["hub_to_park"].postures[::-1])


def test_a_park_on_legs_that_would_tip_the_robot_over_goes_to_the_hubs_first(loaded):
    from soduck import gamepad as gp
    from soduck.modes import ModeMachine, Status

    study = loaded[0]["study"]
    m = ModeMachine(sets={"study": study})
    off = study.hub.copy()
    off[9] += math.radians(3)
    m.mode, m.hold = "arm", off.copy()
    st = Status(present=off.copy(), at=off.copy(), jaw=0.0, stance="study")
    m.cycle([gp.Intent("park")], st)
    assert m.mode == "moving" and m.player.motion.name == "settle at the hub"


def test_support_finds_a_minimum_inside_the_jaw_range(loaded, monkeypatch):
    from soduck import guard
    from conftest import ROBOT

    monkeypatch.chdir(ROBOT.parent)
    monkeypatch.syspath_prepend(str(ROBOT.parent / "spikes/handoff"))
    import as_built
    from check_paths import Replay

    sets, _, _ = loaded
    motion = sets["study"].library["hub_to_00"]
    pose = motion.postures[-1]
    lo, hi = motion.end_jaw
    replay = Replay()
    worst = replay.margins(pose, lo, hi)
    assert np.all(worst < np.minimum(replay.margins(pose, lo), replay.margins(pose, hi)) - .01)
    data = json.loads((ROBOT / "soduck/data/guard_data.json").read_text())
    layouts = dict(as_built.layouts(as_built.additions()))
    assert len(layouts) == 11
    for name, margin in zip(replay.names, worst):
        model = guard.Arm(as_built.with_masses(data, layouts[name]))
        model.set_stance(pose[:10])
        sampled = min(model.balance(*model.fk(pose[10:], j))[0] for j in np.linspace(lo, hi, 201))
        assert margin == pytest.approx(1000 * sampled, abs=1e-5)
