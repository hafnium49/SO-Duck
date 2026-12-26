"""The operator's card (robot/OPERATOR.md) names every message the program says and every command it takes.

Messages are read from the source: the mode machine's _say calls, the controller's _tell calls, the
servo watches' reasons and the guard's refusal reasons. An f-string's fixed parts must each appear.
"""

import ast
import re
from pathlib import Path

import pytest

from soduck import commands

ROBOT = Path(__file__).resolve().parents[1]
SODUCK = ROBOT / "soduck"


@pytest.fixture(scope="module")
def card():
    return (ROBOT / "OPERATOR.md").read_text(encoding="utf-8")


def pieces(node):
    """The fixed text of a message node: a string, the fixed parts of an f-string, or those of a + and of an if."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return [node.value]
    if isinstance(node, ast.JoinedStr):
        return [v.value for v in node.values if isinstance(v, ast.Constant)]
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        return pieces(node.left) + pieces(node.right)
    if isinstance(node, ast.IfExp):
        return pieces(node.body) + pieces(node.orelse)
    return []


def named(path):
    """Fixed texts of the messages that a module keeps in constants: those with more than one word."""
    texts = [t for node in ast.parse(path.read_text(encoding="utf-8")).body if isinstance(node, ast.Assign) for t in pieces(node.value)]
    return [t for t in texts if t.strip().count(" ") > 1]


def said(path, method, position):
    """Fixed texts of every call self.<method>(...) in a module, from the argument at `position`."""
    out = []
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == method \
                and len(node.args) > position:
            out += pieces(node.args[position])
    return out


def reasons(path):
    """Fixed texts assigned into a dict by key (the watches' trips) or appended to `reasons` (the guard)."""
    out = []
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Subscript):
            out += pieces(node.value)
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "append" \
                and isinstance(node.func.value, ast.Name) and node.func.value.id == "reasons":
            out += pieces(node.args[0])
    return out


def missing(card, texts):
    return sorted({t.strip() for t in texts if len(t.strip()) >= 4 and t.strip() not in card})


def test_every_mode_message_is_on_the_card(card):
    texts = said(SODUCK / "modes.py", "_say", 1) + named(SODUCK / "modes.py")
    assert len(texts) > 40 and any("no checked path back" in t for t in texts) and any("X opens the jaw" in t for t in texts)
    assert missing(card, texts) == []


def test_every_controller_message_is_on_the_card(card):
    texts = [t for t in said(SODUCK / "controller.py", "_tell", 0)]
    assert "link restored" in texts
    assert missing(card, texts) == []


def test_what_the_script_itself_asks_of_a_person_is_on_the_card(card):
    """walk.py's own lines, and the controller's as it ends. Those that ask for nothing are named here."""
    lines = []
    for name in ("walk.py", "controller.py"):
        for node in ast.walk(ast.parse((SODUCK / name).read_text(encoding="utf-8"))):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id in ("heard", "say") and node.args:
                lines += [t.replace(">>>", "").strip().rstrip(".") for t in pieces(node.args[0])]
    asks_nothing = ("Phase frequency factor offset", "BREAKING", "recorded:", "Starting", "TURNING OFF", "times since the last such line", "")
    assert any("Hold the robot by its body" in t for t in lines)
    assert missing(card, [t for t in lines if t not in asks_nothing]) == []


def test_every_servo_watch_reason_is_on_the_card(card):
    texts = [t for t in reasons(SODUCK / "watches.py") + reasons(SODUCK / "controller.py") if t.strip()[:1].islower()]
    assert {"too hot", "did not answer", "torque off by itself", "deg behind its target"} <= {t.strip() for t in texts}
    assert missing(card, texts) == []


def test_every_guard_refusal_is_on_the_card(card):
    texts = [t for t in reasons(SODUCK / "guard.py") if " " in t or t == "floor"]
    assert {"joint limit", "body or legs", "shoulder load"} <= set(texts)
    row = next(line for line in card.splitlines() if line.startswith("| refused: … ahead |"))
    assert [t for t in texts if t not in row] == []


def test_every_command_is_on_the_card(card):
    for line in commands.HELP.splitlines():
        form = re.split(r"\s{2,}", line.strip())[0]
        alternatives = [a.strip() for a in form.split("|")]
        verb = alternatives[0].split()[0]
        for k, alt in enumerate(alternatives):
            whole = alt if k == 0 or len(alternatives[0].split()) == 1 else f"{verb} {alt}"
            assert f"`{whole}" in card, whole
