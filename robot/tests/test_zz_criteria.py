"""Last by its name: what the whole suite has seen of the stages' pass criteria (criteria.py)."""
from pathlib import Path

import pytest

import criteria


def test_every_criterion_of_a_stage_has_failed_once_or_is_listed(request):
    option = request.config.option
    ran = {Path(str(item.path)).name for item in request.session.items}
    if not {p.name for p in Path(__file__).parent.glob("test_*.py")} <= ran or option.keyword or option.markexpr or getattr(option, "lf", False):
        pytest.skip("needs the whole suite: python -m pytest robot/tests")
    never = criteria.never_failed(criteria.sites(), criteria.seen)
    assert not criteria.by_another_name(criteria.sites(), criteria.seen), "call it as sheet.reading or sheet.check, on lines of its own"
    assert not criteria.problems(never, criteria.listed()), (
        "A pass means nothing where a failure cannot show. Give the simulated robot the fault that this criterion is for and see the "
        "stage stop:\n" + "\n".join(criteria.problems(never, criteria.listed())))


def test_a_criterion_that_cannot_fail_is_found(tmp_path):
    (tmp_path / "stage_x.py").write_text('def feet(sheet):\n    sheet.check(f"{1} moved", True)\n    sheet.reading(\n        "delay", 3,\n        high=4)\n')
    places = criteria.sites(tmp_path)
    assert list(places.values()) == ["stage_x.py feet: {1} moved", "stage_x.py feet: delay"]
    counts = {("stage_x.py", 2): [5, 0], ("stage_x.py", 3): [2, 1]}
    never = criteria.never_failed(places, counts)
    assert never == ["stage_x.py feet: {1} moved"]
    assert criteria.problems(never, []) == ["no test has seen this criterion fail: stage_x.py feet: {1} moved"]
    assert criteria.problems(never, never) == [] and "take this line out" in criteria.problems([], never)[0]
    assert criteria.by_another_name(places, counts) == [] and criteria.by_another_name(places, {("stage_x.py", 9): [1, 0]}) == ["stage_x.py:9"]
    assert criteria.never_failed(places, {}) == sorted(places.values())     # one that never ran has not failed either


def test_the_stages_are_watched():
    from soduck import stage
    before = dict(criteria.seen)
    sheet = stage.Sheet(lambda _: None)
    sheet.check("here", True)
    with pytest.raises(stage.Stop):
        sheet.check("here", False)
    mine = {k: v for k, v in criteria.seen.items() if k not in before}
    assert list(mine.values()) == [[1, 0], [0, 1]] and {k[0] for k in mine} == {Path(__file__).name}


def test_a_reading_without_a_limit_is_a_fault_of_the_program():
    from soduck import stage
    said = []
    sheet = stage.Sheet(said.append)
    with pytest.raises(ValueError, match="no limit"):
        sheet.reading("the longest", 40.0, "ms", high=None)
    assert not said and not sheet.rows
