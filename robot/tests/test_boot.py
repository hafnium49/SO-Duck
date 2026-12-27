"""The seller's program switched off at boot (soduck/boot.py), against made-up login files."""

import subprocess

import pytest

from soduck import boot

BASHRC = """# my own settings
case $- in *i*) ;; *) return;; esac
export EDITOR=nano
# python old_walk.py
cd ~/Open_Duck_Mini_Runtime/scripts
if true; then
    python v2_rl_walk_mujoco.py \\
        --onnx_model_path BEST.onnx
fi
alias ll='ls -l'
"""


def test_the_line_is_switched_off_and_the_file_still_reads(tmp_path):
    (tmp_path / ".bashrc").write_text(BASHRC)
    (tmp_path / ".profile").write_text('. "$HOME/.bashrc"\n')
    said = []
    assert boot.off(tmp_path, said.append)
    text = (tmp_path / ".bashrc").read_text()
    assert "    :  # switched off for the SO-Duck: python v2_rl_walk_mujoco.py --onnx_model_path BEST.onnx\nfi" in text
    assert text.replace(boot.OFF, "") != BASHRC and "\n        --onnx" not in text and "alias ll" in text and "# python old_walk.py" in text
    assert (tmp_path / ".bashrc.before-soduck").read_text() == BASHRC and not (tmp_path / ".profile.before-soduck").exists()
    assert subprocess.run(["bash", "-n", tmp_path / ".bashrc"]).returncode == 0
    assert boot.off(tmp_path, said.append) and (tmp_path / ".bashrc").read_text() == text        # twice does nothing more
    assert (tmp_path / ".bashrc.before-soduck").read_text() == BASHRC
    assert boot.on(tmp_path, said.append) and (tmp_path / ".bashrc").read_text() == BASHRC
    assert boot.off(tmp_path, said.append)
    (tmp_path / ".bashrc").open("a").write("export MINE=1\n")                             # it was gone after `on`
    assert boot.on(tmp_path, said.append)
    text = (tmp_path / ".bashrc").read_text()
    assert "export MINE=1" in text and boot.OFF not in text and "python v2_rl_walk_mujoco.py --onnx_model_path BEST.onnx" in text and "stays" in said[-1]
    assert boot.on(tmp_path, said.append) and (tmp_path / ".bashrc").read_text() == text       # the second put the old copy over it


@pytest.mark.parametrize("line", ["~/.virtualenvs/open-duck-mini-runtime/bin/python walk.py &", "bash ~/start_duck.sh",
                                  "./duck_walk.sh", "(cd ~/x && python3 -u v2_rl_walk_mujoco.py)"])
def test_other_ways_to_start_it_are_found(line):
    assert boot.switched_off(line + "\n")[1] == [line]


@pytest.mark.parametrize("line", ["alias walk='ls'", "cd ~/Open_Duck_Mini_Runtime/scripts", "source ~/.virtualenvs/open-duck-mini-runtime/bin/activate"])
def test_harmless_lines_stay(line):
    assert boot.switched_off(line + "\n") == (line + "\n", [])


def test_a_file_that_would_break_stays_as_it_was(tmp_path):
    (tmp_path / ".bashrc").write_text("python walk.py; if true; then\necho\nfi\n")
    said = []
    assert not boot.off(tmp_path, said.append)
    assert (tmp_path / ".bashrc").read_text().startswith("python walk.py") and "it is as it was" in said[-1]


@pytest.mark.parametrize("walks, good, words", [((False, False), True, "nothing walks"), ((True, True), False, "still starts at boot"),
                                                ((False, True), False, "a login still starts")])
def test_the_check_after_a_restart(tmp_path, monkeypatch, walks, good, words):
    monkeypatch.setenv("HOME", str(tmp_path))
    ran = []
    monkeypatch.setattr(boot.subprocess, "run", lambda command, **k: ran.append(command[0]))
    said, times = [], []
    assert boot.check(said.append, lambda: walks[bool(ran)], times.append, lambda: 38.0 + sum(times)) is good
    assert words in said[-1] and times[:2] == [1.0, 1.0]


@pytest.mark.parametrize("starts_at", [41.0, 55.0, 69.0])
def test_a_program_that_starts_late_is_seen(tmp_path, monkeypatch, starts_at):
    """A service may wait for the network before it starts the walk: one look says nothing of it."""
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setattr(boot.subprocess, "run", lambda command, **k: None)
    said, times = [], []
    uptime = lambda: 38.0 + sum(times)                                            # noqa: E731
    assert boot.check(said.append, lambda: uptime() >= starts_at, times.append, uptime) is False
    assert "still starts at boot" in said[-1]


@pytest.mark.parametrize("walks", [True, False])
def test_a_later_stage_looks_again(walks):
    said = []
    assert boot.look(said.append, lambda: walks, uptime=lambda: 500.0) is not walks
    assert ("runs on the Duck" in said[-1]) is walks


@pytest.mark.parametrize("up_s, starts_at, seen", [(35.0, 39.0, True), (35.0, 65.0, True), (35.0, 1e9, False), (500.0, 1e9, False), (500.0, 0.0, True)])
def test_the_later_look_does_not_come_before_the_console_has_logged_in(up_s, starts_at, seen):
    """Stages 3 to 6 begin with switching the Duck on, and ssh answers before the login files have run."""
    said, times = [], []
    uptime = lambda: up_s + sum(times)                                            # noqa: E731
    assert boot.look(said.append, lambda: uptime() >= starts_at, times.append, uptime) is not seen
    assert ("runs on the Duck" in said[-1]) is seen
    assert up_s < 100 or not times                       # a Duck that has been on for a while is not waited for


@pytest.mark.parametrize("code, walks", [(0, True), (1, False), (3, None), (-9, None)])
def test_a_look_that_failed_does_not_say_that_nothing_walks(monkeypatch, code, walks):
    monkeypatch.setattr(boot.subprocess, "run", lambda *a, **k: boot.subprocess.CompletedProcess(a, code))
    if walks is None:
        with pytest.raises(RuntimeError):
            boot.walking()
    else:
        assert boot.walking() is walks
