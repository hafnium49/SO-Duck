import sys
from pathlib import Path

ROBOT = Path(__file__).resolve().parents[1]
if str(ROBOT) not in sys.path:
    sys.path.insert(0, str(ROBOT))


import pytest  # noqa: E402


@pytest.fixture(autouse=True)
def _hours_file_outside_home(tmp_path, monkeypatch):
    """No test writes the robot's count of hours walked (soduck/upkeep.py) in the home directory."""
    from soduck import upkeep
    monkeypatch.setattr(upkeep, "PATH", tmp_path / "soduck_hours.json")
