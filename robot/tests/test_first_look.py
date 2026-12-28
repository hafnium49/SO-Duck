"""The look at the Duck's computer before the conversion (first_look.py): silent about a Duck as it is on record, and each difference in words."""
import importlib.util
import json
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

spec = importlib.util.spec_from_file_location("first_look", Path(__file__).resolve().parents[1] / "first_look.py")
first_look = importlib.util.module_from_spec(spec)
spec.loader.exec_module(first_look)
LEGS = [f"{side}_{joint}" for side in ("left", "right") for joint in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle")]


@pytest.fixture
def pi(tmp_path, monkeypatch):
    """The owner's Pi as DESIGN.md has it on record. answers: what its commands say."""
    root, home = tmp_path / "root", tmp_path / "home"
    for path, text in (("proc/device-tree/model", "Raspberry Pi Zero 2 W Rev 1.0\0"), ("etc/os-release", 'PRETTY_NAME="Debian GNU/Linux 12 (bookworm)"\nID=debian\n'), ("dev/ttyACM0", ""), ("dev/i2c-1", "")):
        (root / path).parent.mkdir(parents=True, exist_ok=True)
        (root / path).write_text(text)
    scripts = home / "Open_Duck_Mini_Runtime" / "scripts"
    scripts.mkdir(parents=True)
    for name in ("v2_rl_walk_mujoco.py", "BEST_WALK_ONNX_2.onnx"):
        (scripts / name).write_text("x")
    (scripts.parent / "imu_calib_data.pkl").write_text("x")
    (home / "duck_config.json").write_text(json.dumps({"imu_upside_down": True, "joints_offsets": dict.fromkeys(LEGS, 0.0)}))
    pi = SimpleNamespace(root=root, home=home, scripts=scripts, answers={"python": (0, "3.11"), "systemctl": (0, "systemd 252"), "timeout": (0, "")}, free=20_000_000_000, machine="aarch64")
    monkeypatch.setattr(first_look, "ROOT", f"{root}/")
    monkeypatch.setattr(first_look, "HOME", str(home))
    monkeypatch.setattr(first_look, "RUNTIME", str(scripts.parent))
    monkeypatch.setattr(first_look, "answer", lambda *command: pi.answers[os.path.basename(command[0])])
    monkeypatch.setattr(first_look.os, "uname", lambda: SimpleNamespace(machine=pi.machine), raising=False)
    monkeypatch.setattr(first_look.shutil, "disk_usage", lambda path: SimpleNamespace(free=pi.free))
    return pi


def test_the_duck_on_record_is_as_the_plan_expects(pi, capsys):
    assert first_look.look() == 0
    out = capsys.readouterr().out
    assert out == "   Raspberry Pi Zero 2 W Rev 1.0, Debian GNU/Linux 12 (bookworm), aarch64, Python 3.11, IMU upside down: yes, 20.0 GB free on the card, sudo without a password: yes\n", out


@pytest.mark.parametrize("change, words", [
    (lambda pi: (pi.root / "proc/device-tree/model").write_text("Raspberry Pi 4 Model B"), "no Raspberry Pi Zero 2 W: Raspberry Pi 4 Model B"),
    (lambda pi: setattr(pi, "machine", "armv6l"), "another kind of processor: armv6l"),
    (lambda pi: pi.answers.update(systemctl=None), "no systemd"),
    (lambda pi: (pi.scripts / "v2_rl_walk_mujoco.py").unlink(), "upstream's program is not in"),
    (lambda pi: (pi.scripts / "BEST_WALK_ONNX_2.onnx").unlink(), "BEST_WALK_ONNX_2.onnx is not beside"),
    (lambda pi: (pi.scripts.parent / "imu_calib_data.pkl").unlink(), "imu_calib_data.pkl is not beside"),
    (lambda pi: pi.answers.update(python=None), "own Python does not answer"), (lambda pi: pi.answers.update(python=(1, "")), "own Python does not answer"),
    (lambda pi: pi.answers.update(python=(0, "3.8")), "its Python is 3.8"), (lambda pi: pi.answers.update(python=(0, "3.11 pygame RPi")), "its Python lacks pygame, RPi"),
    (lambda pi: (pi.home / "duck_config.json").unlink(), "duck_config.json is not in the home folder"), (lambda pi: (pi.home / "duck_config.json").write_text("{"), "cannot be read"),
    (lambda pi: (pi.home / "duck_config.json").write_text('{"joints_offsets": {"left_knee": 0}}'), "the ten legs' zeros"), (lambda pi: (pi.home / "duck_config.json").write_text("[]"), "cannot be read"),
    (lambda pi: (pi.root / "dev/ttyACM0").rename(pi.root / "dev/ttyUSB0"), "not at /dev/ttyACM0: ttyUSB0"), (lambda pi: (pi.root / "dev/ttyACM0").unlink(), "no USB port for servos"),
    (lambda pi: (pi.root / "dev/i2c-1").unlink(), "/dev/i2c-1 is not switched on"),
    (lambda pi: setattr(pi, "free", 900_000_000), "only 900 MB are free"), (lambda pi: setattr(pi, "home", None) or setattr(first_look.os, "access", lambda *a: False), "cannot be written")])
def test_each_difference_is_said(pi, monkeypatch, capsys, change, words):
    monkeypatch.setattr(first_look.os, "access", first_look.os.access)               # put back after the last case
    change(pi)
    assert first_look.look() == 3                                                    # 1 is a crash of its own
    said = [line for line in capsys.readouterr().out.splitlines() if line.startswith("- ")]
    assert len(said) == 1 and words in said[0], said


def test_a_password_for_sudo_is_a_fact_and_no_difference(pi, capsys):
    pi.answers["timeout"] = (1, "")
    assert first_look.look() == 0 and "by hand" in capsys.readouterr().out


def test_a_command_that_is_not_there_or_hangs_is_no_crash():
    fresh = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fresh)
    assert fresh.answer("no-such-command-here") is None and fresh.read("/no/such/file") == ""
