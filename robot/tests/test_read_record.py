"""robot/tools/read_record.py, for the session that a STOP is brought to: what it says of a record."""
import json
import os
import re
import sys
import zipfile
from pathlib import Path
from types import SimpleNamespace

import pytest

ROBOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROBOT / "tools"))
import criteria  # noqa: E402
import random_faults  # noqa: E402
import random_stages  # noqa: E402
import read_record  # noqa: E402

from soduck import stage  # noqa: E402

GOOD = {"step": "stop", "name": "the battery", "value": 8.55, "unit": "V", "low": 7.0, "high": 8.6, "ok": True}


def record(folder, number, at, verdict="PASS", program=None, **more):
    path = folder / f"stage{number}" / f"stage{number}_2027-01-10_{at.replace(':', '')}.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({"stage": number, "verdict": verdict, "began": f"2027-01-10 {at}", "program": program or stage.program_digest(), "readings": [GOOD]} | more))
    return path


def read(capsys, *args):
    code = read_record.main([str(a) for a in args])
    return code, capsys.readouterr().out


def stopped(folder, **more):
    bad = {"step": "stand", "name": "standing: wrist_flex behind by", "value": 6.0, "unit": "deg", "low": None, "high": 2.5, "ok": False}
    return record(folder, 5, "11:00:00", "STOP", stopped_at="stand", what="standing: wrist_flex behind by: 6.00 deg (at most 2.5 wanted)", do="Keep the record.", readings=[GOOD, bad], **more)


def test_the_stage_that_stopped_last_is_told_with_its_reading_and_its_line(tmp_path, capsys):
    record(tmp_path / "stages", 3, "09:00:00")
    record(tmp_path / "arm", 2, "08:00:00", "STOP", stopped_at="x", what="an older stop")
    stopped(tmp_path / "stages")
    code, out = read(capsys, tmp_path)
    assert code == 0 and "Stage 5, the last try: STOP" in out and "standing: wrist_flex behind by: 6 deg, at most 2.5 wanted" in out and "it told to do: Keep the record." in out
    assert out.index("stage 2  2027-01-10") < out.index("stage 3  2027-01-10") < out.index("stage 5  2027-01-10") and "another program" not in out
    line = re.search(r"judged in robot/soduck/stage_robot\.py:(\d+)", out)
    assert "behind by" in (ROBOT / "soduck/stage_robot.py").read_text(encoding="utf-8").splitlines()[int(line[1]) - 1]
    assert "over 70% of it" in out and "stop: the battery: 8.55 V, at least 7 and at most 8.6 wanted" in out
    code, out = read(capsys, tmp_path, "--stage", 3)
    assert code == 0 and "Stage 3, the last try: PASS" in out and "No reading outside its limit" in out
    assert read(capsys, tmp_path, "--stage", 6)[0] == 2 and read(capsys, tmp_path / "stages" / "nothing")[0] == 2


def test_the_last_try_is_the_last_by_count_where_the_clock_went_back(tmp_path, capsys):
    """A Pi has no clock of its own: after a pulled plug it begins hours back, and an older stop, mended since, was read as the last."""
    record(tmp_path, 5, "15:00:00", "STOP", stopped_at="feet", what="an older stop", count=10)
    record(tmp_path, 4, "14:00:00", "STOP", stopped_at="feet", what="an older one still", count=7)
    record(tmp_path, 5, "11:00:00", "STOP", stopped_at="stand", what="the last stop", count=20)
    assert "Stage 5, the last try: STOP" in read(capsys, tmp_path)[1] and "the last stop" in read(capsys, tmp_path)[1].split("the last try")[1]
    record(tmp_path, 3, "10:00:00", "STOP", stopped_at="x", what="the very last", count=30)
    assert "Stage 3, the last try: STOP" in read(capsys, tmp_path)[1]


def test_a_new_gamepads_stop_is_not_taken_for_stage_1s(tmp_path, capsys):
    record(tmp_path / "gamepad", 1, "15:00:00", "STOP", stopped_at="pad", what="a gamepad", count=99)
    record(tmp_path, 1, "09:00:00", count=5)
    record(tmp_path, 3, "11:00:00", "STOP", stopped_at="x", what="the third stage", count=9)
    assert "Stage 3, the last try: STOP" in read(capsys, tmp_path)[1]


def test_what_led_to_the_stop_is_packed_first_whatever_its_date(tmp_path, monkeypatch):
    import os
    from types import SimpleNamespace
    folder = tmp_path / "stage3"
    folder.mkdir()
    for k in range(4):
        (folder / f"study_{k}.jsonl.gz").write_bytes(b"x" * 1000)
    save = lambda path: (path.write_bytes(b"y" * 1000), os.utime(path, (0, 0)))      # noqa: E731
    drive = SimpleNamespace(controller=SimpleNamespace(recorder=SimpleNamespace(save=save)), rows=[1])
    monkeypatch.setattr(stage, "HANDED_MB", 0.0021)
    stage.hand_in(SimpleNamespace(folder=folder, record=tmp_path, config=tmp_path / "none"), drive)
    names = zipfile.ZipFile(folder / stage.HANDED).namelist()
    assert len(names) == 2 and f"stage3/{stage.LAST}" in names


def test_a_reading_unlike_the_sound_robots_is_told_though_it_passed(tmp_path, capsys):
    name, value = next((n, v) for n, v in json.loads(read_record.SOUND.read_text())["3"].items() if n.endswith("the arm off its target"))
    record(tmp_path, 3, "09:00:00", readings=[{"step": "study", "name": name, "value": value + 0.3, "unit": "deg", "low": None, "high": 1.0, "ok": True}])
    code, out = read(capsys, tmp_path)
    assert "Far from the rehearsal's sound robot" in out and f"sound robot: {value:.3g}" in out


def test_another_programs_record_names_its_commit_or_says_that_it_has_none(tmp_path, capsys, monkeypatch):
    stopped(tmp_path, program="0123456789abcdef-01234567")
    monkeypatch.setattr(read_record, "revision_of", lambda digest: "abc1234" if digest.startswith("0123") else None)
    assert "that of abc1234, so look at the code there" in read(capsys, tmp_path)[1]
    monkeypatch.undo()
    monkeypatch.setattr(read_record.subprocess, "run", lambda *a, **k: (_ for _ in ()).throw(FileNotFoundError("git")))
    assert "of none of this history's last commits" in read(capsys, tmp_path)[1]


def test_a_damaged_record_is_left_out_and_said(tmp_path, capsys):
    stopped(tmp_path)
    (tmp_path / "stage5" / "stage5_2027-01-10_120000.json").write_text('{"stage": 5, "verd')
    (tmp_path / "stage5" / "walk_0.jsonl.gz").write_bytes(b"\x1f\x8b\x08\x00half")
    code, out = read(capsys, tmp_path)
    assert code == 0 and out.count("cannot be read") == 2 and "Stage 5, the last try: STOP" in out


def test_a_recording_is_told_in_a_few_lines(tmp_path):
    run = random_faults.Walks.begin()
    run.go("arm", seconds=3.0)
    rows = run.c.recorder.rows
    rows[60]["missing"], rows[61]["missing"], rows[-1]["temperature"][23] = [23], [23], 61
    for r in list(rows)[90:]:
        r["t"] += 0.7
    run.c.recorder.save(tmp_path / "walk_0.jsonl.gz")
    text = "\n".join(read_record.motion(tmp_path / "walk_0.jsonl.gz"))
    assert "the longest wait for a cycle 0.72 s" in text and "servo 23 (left_knee) silent in 2 cycles" in text and "warmest: servo 23 (left_knee) 61 C" in text
    assert "behind its goal by at most" in text


def test_the_line_that_judged_is_found_for_every_criterion():
    lost = []
    for (file, first, last), words in criteria.sites().items():
        said = re.sub(r"\{[^{}]*\}", "word", words.partition(": ")[2])
        if not {f"robot/soduck/{file}:{n}" for n in range(first, last + 1)} & set(read_record.lines_of(said)):
            lost.append((file, first, said))
    assert {said for *_, said in lost} <= {"what", "how", "name"}, lost              # named by a variable alone: grep finds the words


class Rig(stage.Rig):
    def __init__(self, folder):
        super().__init__(record=folder / "record", config=folder / "duck_config.json", say=lambda text: None)


def test_a_stop_leaves_one_file_that_the_reader_reads(tmp_path, capsys, monkeypatch):
    run = random_faults.Walks.begin()
    rig = Rig(tmp_path)
    rig.config.write_text("{}")
    (rig.record / "stage3").mkdir(parents=True)
    (rig.record / "stage3" / "delays.json").write_text("{}")

    def moves(rig, sheet):
        for n in range(3):
            run.c.recorder.save(rig.folder / f"study_{n}.jsonl.gz")
            os.utime(rig.folder / f"study_{n}.jsonl.gz", (1.8e9 + 10 * n,) * 2)
        sheet.reading("the battery", 6.0, "V", low=7.0, do=stage.BUILDER)

    def passed(rig, sheet):
        sheet.reading("the battery", 8.0, "V", low=7.0)

    size = 0
    monkeypatch.setattr(stage.Progress, "passed", lambda self, n: True)
    for most in (12, 0):                                                   # room for all, and for the readings alone
        if not most:
            monkeypatch.setattr(stage, "HANDED_MB", size * 1.5 / 1e6)
        assert stage.run(4, [stage.Step("move", "Moves", moves)], rig) == 1
        pack = rig.folder / stage.HANDED
        size = (rig.folder / "study_2.jsonl.gz").stat().st_size
        names = zipfile.ZipFile(pack).namelist()
        assert {"duck_config.json", "stage3/delays.json", "stages.json", "stage4/study_2.jsonl.gz"} <= set(names) and ("stage4/study_0.jsonl.gz" in names) == bool(most)
        assert not any("new_" in n or n.endswith(".zip") for n in names)
        code, out = read(capsys, pack)
        assert code == 0 and "the battery: 6 V, at least 7 wanted" in out and out.index("study_2") and stage.HANDED in out
    assert stage.run(4, [stage.Step("move", "Moves", passed)], rig) == 0 and not pack.exists()


def test_a_file_that_cannot_be_packed_takes_nothing_from_the_stop(tmp_path, monkeypatch):
    """Nor what is said: the person holds the robot by what the stop says, and only then is anything packed."""
    said, rig = [], Rig(tmp_path)
    rig.say = said.append

    def fails(path, *args, **more):
        Path(path).write_bytes(b"half")
        assert said[-1].startswith("\nSTOP: stage 1, the plug") and "press the stop" in said[-2].lower()
        assert json.loads(max(rig.folder.glob("stage1_*.json")).read_text())["what"] == "the plug"          # first: a full card has room for it alone
        raise why
    monkeypatch.setattr(stage.zipfile, "ZipFile", fails)
    for why in (RuntimeError("no zlib"), OSError(28, "No space left on device"), KeyboardInterrupt()):
        assert stage.run(1, [stage.Step("move", "Moves", lambda rig, sheet: sheet.check("the plug", False, do="Push it in"))], rig) == 1
        assert said[-1].startswith("\nSTOP: stage 1, the plug") and not list(rig.folder.glob("new_*"))


def test_what_led_to_a_stop_is_filed_too(tmp_path, capsys):
    """The steps file their recordings when they are through: the two minutes before a stop would be lost."""
    story = random_stages.Story(3, tmp_path, 4, "a servo is silent")
    code, last = story.take()
    folder = story.rig.record / "stage4"
    rows = read_record.latency.load(folder / stage.LAST)
    assert code == 1 and str(story.servo) in last and any(story.servo in r["missing"] for r in rows[-100:])
    code, out = read(capsys, folder / stage.HANDED)
    assert f"{stage.LAST}: " in out and re.search(rf"servo {story.servo} \(\w+\) silent in \d+ cycles", out)
    story.repair()
    story.todo.clear()
    story.rig.hands.answers["Then press Enter"] = interrupted
    before = (folder / stage.HANDED).read_bytes()
    assert story.take()[0] == 1 and (folder / stage.HANDED).read_bytes() == before and (folder / stage.LAST).exists()          # by hand there is nothing new to find


def test_each_side_of_a_band_round_zero_has_its_own_limit():
    band = {"low": -0.15, "high": 0.4}
    assert [round(read_record.share(band | {"value": v}), 2) for v in (0.0, 0.2, 0.4, -0.15)] == [0.0, 0.5, 1.0, 1.0]
    assert round(read_record.share({"low": 7.0, "high": 8.6, "value": 7.8}), 2) == 0.0 and round(read_record.share({"low": 60.0, "high": None, "value": 80.0}), 2) == 0.75


def interrupted(prompt):
    raise KeyboardInterrupt


@pytest.mark.parametrize("drive", [None, SimpleNamespace(controller=None, rows=[1]), SimpleNamespace(controller=object(), rows=[])], ids=["none", "before its start checks", "nothing moved"])
def test_a_stop_before_anything_moved_does_not_pass_on_an_earlier_ones_minutes(tmp_path, drive):
    rig = Rig(tmp_path)
    rig.folder = rig.record / "stage3"
    rig.folder.mkdir(parents=True)
    (rig.folder / stage.LAST).write_bytes(b"an earlier stop's")
    stage.hand_in(rig, drive)
    assert zipfile.ZipFile(rig.folder / stage.HANDED).namelist() == [] and not (rig.folder / stage.LAST).exists()


def test_a_settings_file_that_lies_in_the_record_is_packed_once(tmp_path):
    """Stage 2 keeps it there. Twice in one zip, some programs unpack the one and some the other."""
    rig = SimpleNamespace(folder=tmp_path / "record" / "stage2", record=tmp_path / "record", config=tmp_path / "record" / "duck_config.json", controller=None)
    rig.folder.mkdir(parents=True)
    for config in (rig.config, tmp_path / "duck_config.json"):
        rig.config = config
        config.write_text("{}")
        stage.hand_in(rig)
        assert zipfile.ZipFile(rig.folder / stage.HANDED).namelist() == ["duck_config.json"]
        config.unlink()


@pytest.mark.parametrize("how", ["cut", "flipped"])
def test_a_recording_that_ends_in_the_middle_is_read_up_to_there(tmp_path, how):
    """The power goes, or the card spoils a block: the first half was thrown away with the second, or the tool ended in a traceback."""
    import gzip
    import json
    rows = [json.dumps({"t": 0.02 * k, "mode": "arm", "missing": [], "noise": str(k * 7919 % 10007)}) for k in range(4000)]
    data = bytearray(gzip.compress(("\n".join(rows) + "\n").encode()))
    data = data[:len(data) // 2] if how == "cut" else data[:len(data) // 2] + bytes([data[len(data) // 2] ^ 0xFF]) * 40 + data[len(data) // 2 + 40:]
    (tmp_path / "walk_1.jsonl.gz").write_bytes(bytes(data))
    told = read_record.motion(tmp_path / "walk_1.jsonl.gz")
    assert "damaged after its first" in told[0] and "cycles" in told[1], told


def test_a_reading_that_was_no_number_keeps_its_limits():
    told = read_record.told({"step": "a", "name": "the lag", "value": None, "ok": False, "high": 40.0, "unit": "ms"}, {})
    assert told == "a: the lag: no number, at most 40 wanted"
