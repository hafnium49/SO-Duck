"""The count of hours walked between inspections and its start-up message (MAINTENANCE.md, soduck/upkeep.py)."""

import json

import pytest

from soduck import cli, upkeep
from soduck.upkeep import Hours


def walk(hours, seconds, cycle=0.1):
    for _ in range(round(seconds / cycle)):
        hours.add(cycle)


def test_the_first_inspection_falls_due_after_one_hour_and_the_next_after_five(tmp_path):
    hours = Hours(tmp_path / "h.json")
    due, message = hours.status()
    assert not due and "no inspection recorded yet" in message and "after 1.0 h" in message
    walk(hours, 3590)
    assert not hours.status()[0]
    walk(hours, 20)
    due, message = hours.status()
    assert due and message.startswith("INSPECTION DUE: walked 1.0 h") and "python -m soduck inspected" in message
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
    assert not path.exists()
    walk(hours, 2)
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
    assert said[-1].startswith("INSPECTION DUE")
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
    assert not path.exists() and not list(tmp_path.rglob("*.tmp"))
    with pytest.raises(ValueError, match="cannot be written"):
        hours.inspected()

    good = tmp_path / "h.json"                                         # a replace that fails leaves no .tmp behind
    hours = Hours(good)
    def refuse(*args):
        raise PermissionError("read-only")
    monkeypatch.setattr(upkeep.os, "replace", refuse)
    assert hours.save() is False and "PermissionError" in hours.problem
    assert not good.exists() and not list(tmp_path.glob("*.tmp"))
