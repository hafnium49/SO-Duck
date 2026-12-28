"""The small files that have to outlive a cut of the power (soduck/files.py)."""

import os

import pytest

from soduck import files, stage, upkeep


@pytest.fixture
def synced(monkeypatch):
    """What reached the card, in order, by the names of the files and folders."""
    names, sync = [], os.fsync

    def fsync(fd):
        names.append(os.path.basename(os.readlink(f"/proc/self/fd/{fd}")))
        sync(fd)
    monkeypatch.setattr(os, "fsync", fsync)
    return names


linux = pytest.mark.skipif(not os.path.isdir("/proc/self/fd"), reason="reads which file was written from /proc")


@linux
def test_a_file_reaches_the_card_and_its_place_in_the_folder_after_it(tmp_path, synced):
    files.stored(tmp_path / "a.json", "1")
    assert (tmp_path / "a.json").read_text() == "1" and synced == ["a.json.new", tmp_path.name]
    files.stored(tmp_path / "a.json", "2", sync=False)
    assert (tmp_path / "a.json").read_text() == "2" and len(synced) == 2


@linux
def test_a_fall_is_on_the_card_as_soon_as_it_is_known(tmp_path, synced):
    """A person pulls the plug at once after a fall. The passes from before it, and the hours without it, came back."""
    progress = stage.Progress(tmp_path, "a")
    progress.set_fell(3)
    assert synced[-2:] == ["stages.json.new", tmp_path.name]
    hours = upkeep.Hours(tmp_path / "hours.json")
    del synced[:]
    hours.fell()
    assert synced == ["hours.json.new", tmp_path.name]


@pytest.mark.parametrize("fails", ["replace", "fsync"])
def test_a_write_that_fails_leaves_the_file_of_before_and_no_draft(tmp_path, monkeypatch, fails):
    files.stored(tmp_path / "a.json", "before")

    def full(*a):
        raise OSError(28, "No space left on device")
    monkeypatch.setattr(os, fails, full)
    with pytest.raises(OSError):
        files.stored(tmp_path / "a.json", "after")
    assert [p.name for p in tmp_path.iterdir()] == ["a.json"] and (tmp_path / "a.json").read_text() == "before"
