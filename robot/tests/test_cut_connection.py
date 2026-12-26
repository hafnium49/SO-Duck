"""stage.sh with the connection to the Duck cut at any of its calls: a STOP that says what to do, and the same command finishes it afterwards."""
import os

import pytest

from test_stage_command import PC_PYTHON, SCP, SSH, desk, pytestmark, write     # noqa: F401  (desk is a fixture)

COUNT = """n=$(($(cat "$PI/calls" 2>/dev/null || echo 0) + 1)); echo $n > "$PI/calls"
if [[ $n == "${CUT_AT:-}" ]]; then
    case $CUT_HOW in
        before) cat > /dev/null 2>&1 & exit 255;;
        after) CUT_AT= "$0" "$@" > /dev/null 2>&1; exit 255;;
        half) head -c 3000 | CUT_AT= "$0" "$@" > /dev/null 2>&1; exit 255;;
    esac
fi
"""
# The whole sweep takes some minutes: STAGES=1,3 CUTS=1-22 python -m pytest robot/tests/test_cut_connection.py
STAGES = [int(n) for n in os.environ.get("STAGES", "1").split(",")]
FIRST, LAST = (int(n) for n in os.environ.get("CUTS", "18-18").split("-"))
CUTS = range(FIRST, LAST + 1)
TYPED = {1: "\n\n", 3: "\nn\n"}


def calls(desk):
    return int((desk.pi / "calls").read_text())


@pytest.fixture
def counted(desk, tmp_path):     # noqa: F811
    for name, text in (("ssh", SSH), ("scp", SCP)):
        first, rest = text.split("\n", 1)
        write(tmp_path / "bin" / name, f"{first}\n{COUNT}{rest}")
    return desk


def story(desk, stage, at, how):     # noqa: F811
    """(what went wrong or None, the first run's words)."""
    if stage > 1:
        write(desk.pc / ".so-duck/venv/bin/python", PC_PYTHON)
        assert desk("1", "\n\n\n")[0] == 0
        if stage == 3:
            (desk.pi / "down").touch()
            assert desk("2", "\n")[0] == 0
            (desk.pi / "down").unlink()
        (desk.pi / "calls").unlink()
    code, out = desk(str(stage), TYPED[stage], CUT_AT=str(at), CUT_HOW=how)
    if calls(desk) < at:
        return "past the end", out
    if code and ("STOP:" not in out or "What to do: " not in out or "STOP: \n" in out):
        return "a STOP without what went wrong or what to do", out
    (desk.pi / "down").unlink(missing_ok=True)
    again, words = desk(str(stage), TYPED[stage])
    if again:
        return f"does not finish afterwards: {words[-600:]}", out
    return None, f"{code} {out[-300:]}"


@pytest.mark.parametrize("how", ["before", "after", "half"])
@pytest.mark.parametrize("at", CUTS)
@pytest.mark.parametrize("stage", STAGES)
def test_cut(counted, stage, at, how):
    wrong, out = story(counted, stage, at, how)
    print(out[-700:])
    if wrong == "past the end":
        pytest.skip(wrong)
    assert wrong is None
