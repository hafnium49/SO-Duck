import sys
from pathlib import Path

ROBOT = Path(__file__).resolve().parents[1]
if str(ROBOT) not in sys.path:
    sys.path.insert(0, str(ROBOT))


import pytest  # noqa: E402

import criteria  # noqa: E402


HOMES = [Path.home() / name for name in ("so_duck_record", "so_duck_record/stages.json", "so_duck", "so-duck-record", "soduck_hours.json", "duck_config.json")]


def written():
    return [p.stat().st_mtime_ns if p.exists() else None for p in HOMES]


def pytest_configure(config):
    criteria.watch()                    # before any test module takes hold of the stages
    config.homes = written()


def pytest_sessionfinish(session):
    """On the owner's PC these are the robot's own: a test that touches them fails the run."""
    if written() != session.config.homes:
        print("\nA test has written into the home directory:", [str(p) for p, a, b in zip(HOMES, session.config.homes, written()) if a != b])
        session.exitstatus = 1


@pytest.fixture(autouse=True)
def _hours_file_outside_home(tmp_path, monkeypatch):
    """No test writes the robot's count of hours walked (soduck/upkeep.py), or the stages' record, in the home directory: on the owner's PC
    that is the robot's own."""
    from soduck import stage, upkeep, walk
    monkeypatch.setattr(upkeep, "PATH", tmp_path / "soduck_hours.json")
    monkeypatch.setattr(stage, "RECORD", tmp_path / "so_duck_record")
    monkeypatch.setattr(walk, "RECORD", tmp_path / "so_duck_record")
