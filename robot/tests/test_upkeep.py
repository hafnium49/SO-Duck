"""The count of hours walked between inspections and its start-up message (MAINTENANCE.md, soduck/upkeep.py)."""

import json
from pathlib import Path

import pytest

from soduck import cli, upkeep
from soduck.upkeep import LOOK, LOOK_EVERY_S, LOOK_FIRST_S, Hours


def walk(hours, seconds, cycle=0.1):
    for _ in range(round(seconds / cycle)):
        hours.add(cycle)


def test_the_first_inspection_falls_due_after_one_hour_and_the_next_after_five(tmp_path):
    hours = Hours(tmp_path / "h.json")
    due, message = hours.status()
    assert not due and "no inspection recorded yet" in message and "after 1.0 h" in message
    assert "look at the mount" in message and "crack" in message                 # the walk tires it: hollow/STRENGTH.md
    walk(hours, 3590)
    assert not hours.status()[0]
    walk(hours, 20)
    due, message = hours.status()
    assert due and message.startswith("INSPECTION DUE: walked 1.0 h") and "bash robot/stage.sh inspected" in message
    assert hours.inspected() == 5.0
    assert not hours.status()[0]
    walk(hours, 5 * 3600 - 10)
    assert not hours.status()[0]
    walk(hours, 20)
    assert hours.status()[0]


def test_the_interval_is_changed_as_the_inspections_say_and_kept(tmp_path):
    hours = Hours(tmp_path / "h.json")
    hours.inspected()
    assert hours.inspected(10) == 10.0
    assert hours.inspected() == 10.0                      # kept until changed again
    assert Hours(tmp_path / "h.json").interval_h() == 10.0
    for bad in (0, -1, float("nan"), float("inf"), "5", True):
        with pytest.raises(ValueError):
            hours.inspected(bad)


def test_a_look_at_the_mount_is_asked_for_after_three_minutes_and_then_every_five(tmp_path):
    hours = Hours(tmp_path / "h.json")
    walk(hours, 175)                                                           # a new mount
    assert hours.look() is None
    walk(hours, 10)
    assert hours.look().startswith("walked 3 minutes since the last look: let it stand, press Y, then hold Y until the arm is on its pad. Set it on its stand, press the stop, and look at the mount")
    assert hours.look() is None                                                # once
    walk(hours, 290)
    assert hours.look() is None
    walk(hours, 20)
    assert "walked 5 minutes" in hours.look()
    hours.save()
    later = Hours(tmp_path / "h.json")                                         # each run begins with a look, and knows that the mount is not new
    walk(later, 290)
    assert later.look() is None and later.walked and not Hours(tmp_path / "h.json").walked
    later.changed("mount")                                                      # but this one is
    walk(later, 0.1)
    assert "walked 5 minutes" in later.look()
    walk(later, 185)
    assert later.look()
    walk(later, 400)
    later.quiet = True                                                         # a stage asks for its own
    assert later.look() is None and LOOK not in later.status()[1] and "since the last inspection" in later.status()[1]
    later.data["fall"] = True                                                  # but what is due is said there too
    assert "INSPECTION DUE" in later.status()[1]


def test_the_look_has_the_eye_the_thumb_and_the_rocking():
    for words in ("a crack, a white line or a broken paint line means no walking", "a fingernail across the corner: if anything moves there, no walking", "it may give, but a knock"):
        assert words in LOOK


def test_the_looks_come_sooner_than_the_holders_shortest_life_in_the_record():
    """The screws' holes tire sooner in the worst row of walk_foot.txt. They are not held against this: a worn hole knocks, and does not let the mount go."""
    text = (Path(__file__).resolve().parents[2] / "hollow/walk_strength.txt").read_text(encoding="utf-8")
    rows = [line.split("|") for line in text.splitlines() if ", forward |" in line or ", turn left |" in line]
    alone = [float(row[4].split("/")[1].split(",")[0]) for row in rows]
    assert len(alone) == 6 and LOOK_FIRST_S < LOOK_EVERY_S < min(alone) / 2 * 3600         # good to a factor of two


def test_an_inspection_before_the_first_hour_does_not_take_that_ones_place(tmp_path):
    """After an early fall, or a trip to another building: the next was due five hours on, and the look after the first hour never came."""
    hours = Hours(tmp_path / "h.json")
    walk(hours, 0.4 * 3600)
    assert hours.inspected() == pytest.approx(0.6, abs=1e-3)
    walk(hours, 0.61 * 3600)
    assert hours.status()[0] and hours.inspected() == 5.0
    assert Hours(tmp_path / "h.json").interval_h() == 5.0 and hours.inspected(2.5) == 2.5 and hours.inspected() == 2.5
    early = Hours(tmp_path / "early.json")
    assert early.inspected(3) == 3.0                                             # a number typed is a number


def test_the_parts_are_changed_after_their_hours(tmp_path, capsys):
    path = tmp_path / "h.json"
    hours = Hours(path)
    walk(hours, 0.7 * 3600)
    assert "plate" not in hours.parts_status()[1]
    walk(hours, 0.1 * 3600)
    assert hours.parts_status()[1].endswith("The next parts are due in 72 minutes of walking: print the second plate again now, if you have not since the last change (it takes a day)")
    walk(hours, 1.2 * 3600 - 20)
    assert not hours.parts_status()[0] and "neck mount: 2.0 h of its 2.0 h; forearm link: 2.0 h of its 4.0 h; shoulder part: 2.0 h of its 2.0 h" in hours.parts_status()[1]
    walk(hours, 40)
    due, message = hours.parts_status()
    assert due == ["mount", "shoulder"] and message.startswith("NEW PARTS DUE: the neck mount and shoulder part have walked 2.0 h. Change them")
    assert message.endswith("bash robot/stage.sh changed mount, then bash robot/stage.sh changed shoulder. If the old mount cracks as you bend it, bash robot/stage.sh changed mount 1 instead of changed mount")
    hours.changed("shoulder")
    hours.changed("mount", 1)                                                   # the old one's bar cracked when it was bent hard
    assert hours.changed("mount") == {"mount": 1.0} and hours.changed("mount", 2) == {"mount": 2.0} and hours.changed("mount", 1)       # the list typed after it gives it no second hour
    walk(hours, 3600 + 5)
    assert hours.parts_status()[0] == ["mount"]
    hours.changed("mount")
    walk(hours, 3600)
    due, message = hours.parts_status()
    assert due == ["forearm", "shoulder"] and message.endswith("bash robot/stage.sh changed forearm, then bash robot/stage.sh changed shoulder") and "bend it" not in message
    walk(hours, 3600 + 30)
    due, message = hours.parts_status()
    assert due == ["mount", "forearm", "shoulder"] and message.startswith("NEW PARTS DUE: the neck mount, forearm link and shoulder part have walked 2.0 h. Change them")
    assert message.endswith("bash robot/stage.sh changed all. If the old mount cracks as you bend it, bash robot/stage.sh changed all 1 instead of changed all")
    hours.save()
    assert cli.main(["hours", "--file", str(path)]) == 1 and "NEW PARTS DUE" in capsys.readouterr().out
    assert cli.main(["changed", "all", "--limit", "1", "--file", str(path)]) == 0
    said = capsys.readouterr().out                                              # the number is the mount's: only its old one is tried by hand
    assert "neck mount, to be changed after 1.0 h more; a new forearm link, to be changed after 4.0 h more; a new shoulder part, to be changed after 2.0 h more" in said
    hours = Hours(path)
    assert not hours.parts_status()[0] and all(hours.part_h(part) == pytest.approx(0, abs=1e-6) for part in upkeep.PARTS)
    walk(hours, 3600 + 5)
    assert hours.parts_status()[0] == ["mount"]
    assert hours.changed("all") == {"mount": 2.0, "forearm": 4.0, "shoulder": 2.0}      # each set anew: a limit is that of one
    for bad in (0, -1, float("nan"), "5", True):
        with pytest.raises(ValueError):
            hours.changed("all", bad)
    assert cli.main(["changed", "mount", "--limit", "0", "--file", str(path)]) == 2
    assert cli.main(["changed", "mount", "--limit", "4", "--file", str(path)]) == 2     # what an older page said of a mount that was whole: it says little of the next
    assert cli.main(["changed", "forearm", "--limit", "4", "--file", str(path)]) == 0


def test_a_part_changed_for_a_crack_has_its_own_hours(tmp_path, capsys):
    hours = Hours(tmp_path / "h.json")
    walk(hours, 3600)
    hours.changed("shoulder")
    walk(hours, 3600 + 5)
    due, message = hours.parts_status()
    assert due == ["mount"] and "the neck mount has walked 2.0 h. Change it" in message and message.endswith("changed mount")
    hours.changed("mount")
    assert not hours.parts_status()[0]
    walk(hours, 3600)
    assert hours.parts_status()[0] == ["shoulder"]
    hours.changed("shoulder")
    walk(hours, 3600)
    assert hours.parts_status()[0] == ["mount", "forearm"]
    hours.look()
    hours.changed("forearm")
    walk(hours, 185)
    assert "walked 3 minutes" in hours.look()                                   # any new part's first look
    hours.save()
    assert cli.main(["changed", "forearm", "--file", str(tmp_path / "h.json")]) == 0 and "a new forearm link, to be changed after 4.0 h more" in capsys.readouterr().out
    with pytest.raises(KeyError):
        hours.changed("neck")


@pytest.mark.parametrize("mount", [{"walked_s": 10.0}, {"walked_s": 99.0, "limit_h": 2.0}, {"walked_s": 0.0, "limit_h": 0}, {"walked_s": float("nan"), "limit_h": 2.0}, 5])
def test_a_mounts_count_that_makes_no_sense_is_not_trusted(tmp_path, mount):
    (tmp_path / "h.json").write_text(json.dumps({"walked_s": 50.0, "fall": False, "inspections": [], "parts": {"mount": mount}}))
    hours = Hours(tmp_path / "h.json")
    assert hours.problem and hours.status()[0]
    with pytest.raises(ValueError):
        hours.changed("mount")


@pytest.mark.parametrize("parts", [{"neck": {"walked_s": 0.0, "limit_h": 2.0}}, [], None, 5])
def test_a_count_of_a_part_that_there_is_not_is_not_trusted(tmp_path, parts):
    (tmp_path / "h.json").write_text(json.dumps({"walked_s": 50.0, "fall": False, "inspections": [], "parts": parts}))
    assert Hours(tmp_path / "h.json").problem


def test_a_fall_makes_the_inspection_due_until_it_is_done(tmp_path):
    hours = Hours(tmp_path / "h.json")
    hours.inspected()
    hours.fell()
    again = Hours(tmp_path / "h.json")                     # written at once, not at the end of the run
    due, message = again.status()
    assert due and "fell" in message
    again.inspected()
    assert not again.status()[0]


def test_the_count_is_written_every_minute_of_walking_and_survives_a_restart(tmp_path):
    path = tmp_path / "h.json"
    hours = Hours(path)
    walk(hours, 59)
    hours.file()
    assert not path.exists()
    walk(hours, 2)
    assert not path.exists()                               # not in mid-stride: a card may take a second for it
    hours.file()
    assert 59.9 < json.loads(path.read_text())["walked_s"] < 61.1
    hours.save()
    assert Hours(path).data["walked_s"] == pytest.approx(61, abs=0.01)


def test_a_cycle_that_is_not_a_time_adds_nothing_and_a_long_one_counts_as_a_cycle(tmp_path):
    hours = Hours(tmp_path / "h.json")
    for bad in (float("nan"), float("inf"), -0.02, True, None, "0.02"):
        hours.add(bad)
    assert hours.data["walked_s"] == 0.0
    hours.add(30.0)                                        # a pause or a stall is not walking
    assert hours.data["walked_s"] == pytest.approx(upkeep.LONGEST_CYCLE_S)


@pytest.mark.parametrize("text", [
    "{",                                                   # cut off
    '{"walked_s": NaN, "fall": false, "inspections": []}',
    '{"walked_s": Infinity, "fall": false, "inspections": []}',
    '{"walked_s": -1, "fall": false, "inspections": []}',
    '{"walked_s": "3600", "fall": false, "inspections": []}',
    '{"walked_s": true, "fall": false, "inspections": []}',
    '{"walked_s": 3600, "fall": 0, "inspections": []}',
    '{"walked_s": 3600, "fall": false}',
    '{"walked_s": 3600, "fall": false, "inspections": [{"walked_s": 7200, "interval_h": 5}]}',
    '{"walked_s": 3600, "fall": false, "inspections": [{"walked_s": 0, "interval_h": 0}]}',
    '{"walked_s": 3600, "fall": false, "inspections": [{"walked_s": 0, "interval_h": NaN}]}',
    '[]',
])
def test_a_count_that_cannot_be_trusted_says_due_and_is_never_overwritten(tmp_path, text):
    path = tmp_path / "h.json"
    path.write_text(text)
    hours = Hours(path)
    due, message = hours.status()
    assert due and hours.problem and message.startswith("INSPECTION DUE: the count of hours walked")
    walk(hours, 120)
    hours.fell()
    hours.save()
    assert path.read_text() == text
    with pytest.raises(ValueError):
        hours.inspected()


def test_the_commands_show_the_count_and_record_an_inspection(tmp_path):
    path = str(tmp_path / "h.json")
    said = []
    hours = Hours(path)
    walk(hours, 3700)
    hours.save()
    assert cli.cmd_hours(cli.parser().parse_args(["hours", "--file", path]), say=said.append) == 1
    assert said[0].startswith("INSPECTION DUE") and said[1].startswith("neck mount: 1.0 h of its 2.0 h; ")
    assert cli.cmd_inspected(cli.parser().parse_args(["inspected", "--interval", "nan", "--file", path]),
                             say=said.append) == 2
    assert cli.cmd_inspected(cli.parser().parse_args(["inspected", "--file", path]), say=said.append) == 0
    assert "the next is due after 5.0 h more" in said[-1]
    assert cli.cmd_hours(cli.parser().parse_args(["hours", "--file", path]), say=said.append) == 0


def test_a_count_that_cannot_be_written_says_due_and_never_raises(tmp_path, monkeypatch):
    path = tmp_path / "gone" / "h.json"                                # a folder that is not there: every write fails
    hours = Hours(path)
    assert not hours.problem and not hours.status()[0]
    walk(hours, 120)                                                   # crosses a minute: the walk loop saves here
    hours.fell()
    assert hours.save() is False
    due, message = hours.status()
    assert due and message.startswith("INSPECTION DUE: the count of hours walked") and "cannot be written" in message
    assert not path.exists() and not list(tmp_path.rglob("*.new"))
    with pytest.raises(ValueError, match="cannot be written"):
        hours.inspected()

    good = tmp_path / "h.json"                                         # a replace that fails leaves no draft behind
    hours = Hours(good)
    def refuse(*args):
        raise PermissionError("read-only")
    monkeypatch.setattr(upkeep.os, "replace", refuse)
    assert hours.save() is False and "PermissionError" in hours.problem
    assert not good.exists() and not list(tmp_path.glob("*.new"))


def test_the_runs_are_summed_up_and_compared_with_the_inspection_before(tmp_path):
    path = tmp_path / "h.json"
    hours = Hours(path)
    assert hours.summary() == (True, ["no run recorded since the last inspection"])
    hours.saw({41: 45, 42: 40, 10: float("nan")}, {}, False)
    for wait in (0.2, 0.22, 0.24):                                     # one trip that lasts three cycles
        hours.saw({41: 47, 42: 40}, {41: f"at its torque limit for {wait:.2f} s"}, False)
    hours.saw({41: 46}, {}, False)
    hours.file()
    hours = Hours(path)                                                # it is in the file at once, not only at the end
    clean, lines = hours.summary()
    assert not clean and lines == ["warmest servo: shoulder pitch, 47 C", "shoulder pitch at its torque limit: 1 time, 0 before the last inspection",
                                   "LOOK AT THIS FIRST: shoulder pitch: at its torque limit"]
    hours.inspected()
    assert hours.summary()[0]

    hours.saw({41: 51, 42: 40}, {41: "at its torque limit for 0.31 s"}, False)
    assert hours.summary()[0]                                          # 4 C and one trip: as before
    hours.saw({41: 51, 42: 45}, {}, True)
    hours.saw({41: 51, 42: 45}, {}, True)                              # one low battery
    clean, lines = hours.summary()
    assert not clean and "stopped by a low battery: 1 time" in lines
    assert [line for line in lines if line.startswith("LOOK")] == [
        "LOOK AT THIS FIRST: forearm pitch ran 5 C hotter than before the last inspection",
        "LOOK AT THIS FIRST: the battery: charge it, and if a full one stops the robot again, do not walk"]


@pytest.mark.parametrize("since", ["{}", "3", '{"hottest": {"41": NaN}, "trips": {}, "voltage_stops": 0}',
                                   '{"hottest": {}, "trips": {"41: too hot": "many"}, "voltage_stops": 0}'])
def test_a_summary_that_cannot_be_trusted_makes_the_inspection_due(tmp_path, since):
    path = tmp_path / "h.json"
    path.write_text('{"walked_s": 1.0, "fall": false, "inspections": [], "since": %s}' % since)
    assert Hours(path).status()[0]


def card(path, seconds=0.0):
    """The count on a memory card, after so much more walking."""
    hours = Hours(path)
    walk(hours, seconds)
    hours.save()
    return hours


def test_two_counts_of_one_robot_are_added_up_and_nothing_twice(tmp_path):
    """A new card that walked beside another PC has its own hours: the higher count alone would drop them, and a fall with them."""
    a, b, pc = tmp_path / "a.json", tmp_path / "b.json", tmp_path / "pc.json"
    card(a, 3600).changed("mount", 2.0)
    card(a, 3600)
    pc.write_bytes(a.read_bytes())
    card(b, 600).changed("forearm")
    card(b, 1200).fell()
    duck = Hours(b)
    said = duck.take_kept(pc)
    assert "did not know of 2.0 h walked" in said and "2.5 h in all" in said and duck.data["walked_s"] == pytest.approx(9000.0) and duck.data["fall"]
    kept = Hours(b)
    assert kept.problem is None and kept.part_h("mount") == pytest.approx(1.5) and kept.part_h("forearm") == pytest.approx(1200 / 3600 + 2.0)    # never fewer than walked
    assert kept.take_kept(pc) is None                                                   # once
    # the two cards swapped again and again, each with a look at the count: the hours grew by themselves, 1.1 to 22.3 (a second attacker)
    for k in range(6):
        pc.write_bytes((a, b)[k % 2 == 0].read_bytes())
        Hours((a, b)[k % 2 == 1]).take_kept(pc)
    assert Hours(a).data["walked_s"] == Hours(b).data["walked_s"] == pytest.approx(9000.0)
    card(a, 360)
    card(b, 360)
    pc.write_bytes(a.read_bytes())
    Hours(b).take_kept(pc)
    assert Hours(b).data["walked_s"] == pytest.approx(9720.0)


def test_a_new_card_that_has_walked_more_does_not_hide_what_the_old_one_had(tmp_path):
    card(tmp_path / "pc.json", 5400)
    duck = card(tmp_path / "new.json", 5760)
    assert "did not know of 1.5 h" in duck.take_kept(tmp_path / "pc.json") and duck.part_h("mount") == pytest.approx(3.1) and "mount" in duck.parts_status()[0]


def test_an_old_copy_of_the_card_takes_the_later_parts_and_adds_nothing(tmp_path):
    old, pc = tmp_path / "old.json", tmp_path / "pc.json"
    card(old, 1800).changed("mount", 1.0)
    pc.write_bytes(old.read_bytes())
    card(pc, 1800).changed("mount", 2.0)
    card(pc, 1800)
    duck = Hours(old)
    duck.take_kept(pc)
    assert duck.data["walked_s"] == pytest.approx(5400.0) and duck.part_h("mount") == pytest.approx(0.5) and duck.part_limit_h("mount") == 2.0


def test_an_inspection_ends_only_what_it_knew_of(tmp_path):
    fell, duck = tmp_path / "fell.json", tmp_path / "duck.json"
    card(fell, 3600).fell()
    duck.write_bytes(fell.read_bytes())
    Hours(duck).inspected()
    after = Hours(duck)
    assert after.take_kept(fell) is None and not after.data["fall"]                     # the PC's copy is of before the inspection
    alone = card(tmp_path / "alone.json", 60)
    alone.saw({10: 50.0}, {12: "left hip pitch: at its torque limit"}, False)
    alone.inspected()
    alone.take_kept(fell)
    assert alone.data["fall"] and alone.status()[0]                                     # an inspection of another card's hour says nothing of that fall
    other = card(tmp_path / "other.json", 60)
    other.saw({10: 50.0}, {12: "at its torque limit"}, False)
    other.take_kept(fell)
    assert other.data["since"]["trips"] and other.data["since"]["hottest"] == {"10": 50.0}


def test_a_copy_that_cannot_be_used_is_said_and_a_card_that_cannot_be_written_is_another_thing(tmp_path, monkeypatch, capsys):
    (tmp_path / "pc.json").write_text("half a fi")
    for path in ("pc.json", "none.json"):
        with pytest.raises(ValueError):
            Hours(tmp_path / "duck.json").take_kept(tmp_path / path)
    assert not (tmp_path / "duck.json").exists()
    assert cli.main(["hours", "--file", str(tmp_path / "duck.json"), "--kept", str(tmp_path / "pc.json")]) == 3
    card(tmp_path / "good.json", 60)

    def full(*a):
        raise OSError("no room")
    monkeypatch.setattr(upkeep.os, "replace", full)
    assert cli.main(["hours", "--file", str(tmp_path / "duck.json"), "--kept", str(tmp_path / "good.json")]) == 1      # 3 has the PC put its good copy aside
    assert "cannot be written" in capsys.readouterr().out


@pytest.mark.parametrize("more", ['"card": "a", "cards": {"a": 5.0}', '"card": "b", "cards": {"a": 50.0}', '"card": "a", "cards": 5', '"card": "a", "cards": {"a": NaN}'])
def test_a_count_that_does_not_add_up_is_not_trusted(tmp_path, more):
    (tmp_path / "h.json").write_text('{"walked_s": 50.0, "fall": false, "inspections": [], %s}' % more)
    assert Hours(tmp_path / "h.json").problem


def test_a_limit_typed_again_is_not_undone_by_the_pcs_copy(tmp_path):
    """The hours of a new mount are typed wrong, copied to the PC, and typed again before any walk."""
    duck, copy = Hours(tmp_path / "duck.json"), tmp_path / "copy.json"
    duck.add(0.1)
    duck.changed("mount", 1.0)
    copy.write_bytes(duck.path.read_bytes())
    duck.changed("mount", 2.0)
    assert duck.take_kept(copy) is None and Hours(duck.path).part_limit_h("mount") == 2.0
    kept = Hours(copy)                                               # the other way round: a card with the old word gets the newer one
    assert kept.take_kept(duck.path) and Hours(copy).part_limit_h("mount") == 2.0


def test_an_inspection_before_any_walk_is_not_undone_by_the_pcs_copy(tmp_path):
    """It fell while it was switched on, before a step. The inspection was recorded, and the PC's copy of a minute before brought the fall back."""
    pc = tmp_path / "pc.json"
    duck = card(tmp_path / "duck.json", 3600)
    duck.inspected()
    duck.fell()
    pc.write_bytes((tmp_path / "duck.json").read_bytes())
    duck.inspected()
    duck = Hours(tmp_path / "duck.json")
    assert duck.take_kept(pc) is None and not duck.data["fall"] and len(duck.data["inspections"]) == 2
    duck.fell()                                             # and one after it counts, from either side
    pc.write_bytes((tmp_path / "duck.json").read_bytes())
    other = Hours(tmp_path / "new.json")
    other.take_kept(pc)
    assert other.data["fall"]


@pytest.mark.parametrize(("part", "typed", "kept"), [("mount", "n", ["mount"]), ("mount", "y", []), ("all", "n", ["mount", "forearm", "shoulder"]), ("all", "y", [])])
def test_a_part_that_is_not_due_is_new_only_on_a_y(tmp_path, monkeypatch, part, typed, kept):
    """Typed twice, or `all` for a mount alone: the worn ones got a new life, and nothing said so."""
    from types import SimpleNamespace
    from soduck import stage
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    monkeypatch.setattr(cli, "HOME", tmp_path)
    card(tmp_path / "h.json", 3600)
    asked, said = [], []
    args = cli.parser().parse_args(["changed", part, "--file", str(tmp_path / "h.json")])
    assert cli.cmd_changed(args, said.append, SimpleNamespace(ask=lambda text: asked.append(text) or typed)) == 0
    hours = Hours(tmp_path / "h.json")
    assert [p for p in upkeep.PARTS if hours.part_h(p) > 0.9 and p in (kept or upkeep.PARTS)] == (kept or [p for p in upkeep.PARTS if part != "all" and p != part])
    assert len(asked) == (3 if part == "all" else 1) and "has walked 1.0 h of its" in asked[0]
    assert ("Nothing is recorded" in said[0]) == (typed == "n") and stage.Progress(tmp_path, stage.program_digest()).asks() == ([] if typed == "n" else ["mount"])
    said.clear()
    if typed == "y":                                        # at once again: nothing to ask, and the shorter life stays
        card(tmp_path / "h.json", 120)                      # two minutes later
        asked.clear()
        assert cli.cmd_changed(args, said.append, SimpleNamespace(ask=lambda text: asked.append(text) or "n")) == 0 and not asked
    (tmp_path / "h.json").write_text("half a fi")
    assert Hours(tmp_path / "h.json").parts_status() == ([], "how long the printed parts have walked is not known")


def test_only_the_new_ones_of_all_are_recorded_and_whoever_leaves_records_none(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from soduck import armprep, stage
    monkeypatch.setattr(stage, "RECORD", tmp_path)
    monkeypatch.setattr(cli, "HOME", tmp_path)
    card(tmp_path / "h.json", 3600)
    args = cli.parser().parse_args(["changed", "all", "--limit", "1", "--file", str(tmp_path / "h.json")])

    def leaves(text):
        raise armprep.Refused("no answer")
    before = (tmp_path / "h.json").read_bytes()
    assert cli.cmd_changed(args, lambda text: None, SimpleNamespace(ask=leaves)) == 1 and (tmp_path / "h.json").read_bytes() == before
    assert cli.cmd_changed(args, lambda text: None, SimpleNamespace(ask=lambda text: "n" if "neck mount" in text else "y")) == 0
    hours = Hours(tmp_path / "h.json")
    assert [hours.part_h(p) > 0.9 for p in ("mount", "forearm", "shoulder")] == [True, False, False] and hours.part_limit_h("forearm") == upkeep.PARTS["forearm"][1]
    assert stage.Progress(tmp_path, stage.program_digest()).asks() == ["forearm", "shoulder"]


def test_a_shorter_life_outlives_the_same_word_two_minutes_later(tmp_path):
    for walked, limit in ((120, 1.0), (400, upkeep.PARTS["mount"][1])):
        path = tmp_path / f"{walked}.json"
        card(path, 60).changed("mount", 1.0)
        card(path, walked).changed("mount")
        assert Hours(path).part_limit_h("mount") == limit, walked
