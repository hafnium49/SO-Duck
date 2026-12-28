"""Every name that the program uses is there. Python says so only when the line runs, and some lines run for the first time on the day of a fault."""
import ast
import builtins
import dis
import importlib.util
import types
from pathlib import Path

import pytest

ROBOT = Path(__file__).resolve().parents[1]
FILES = sorted(p for folder in ("soduck", "tools", "fork", "tests") for p in (ROBOT / folder).rglob("*.py"))
ALWAYS = {*dir(builtins), "__file__", "__path__", "__annotations__", "__module__", "__qualname__"}


def stored(code, how, inner=False):
    out = {i.argval for i in dis.get_instructions(code) if i.opname in how}
    return out.union(*(stored(c, how, inner) for c in code.co_consts if inner and isinstance(c, types.CodeType)))


def missing(code, names):
    """The global names that this code and the functions in it use and that are not in `names`."""
    here = names | stored(code, ("STORE_NAME",))          # a class's own, which its functions do not see
    out = {f"{i.argval} (in {code.co_name}, from line {code.co_firstlineno})" for i in dis.get_instructions(code)
           if i.opname in ("LOAD_GLOBAL", "LOAD_NAME") and i.argval not in here}
    return out.union(*(missing(c, names) for c in code.co_consts if isinstance(c, types.CodeType)))


def missing_in(text, name="x"):
    code = compile(text, name, "exec")
    return missing(code, ALWAYS | stored(code, ("STORE_NAME",)) | stored(code, ("STORE_GLOBAL",), inner=True))


def test_every_name_is_defined():
    assert len(FILES) > 60
    found = {str(p.relative_to(ROBOT)): missing_in(p.read_text(encoding="utf-8"), str(p)) for p in FILES}
    assert not {p: names for p, names in found.items() if names}


@pytest.mark.parametrize("text, names", [
    ("def read():\n    try:\n        pass\n    except BusError:\n        pass\n", ["BusError (in read, from line 1)"]),
    ("class A:\n    LIMIT = 1\n    TWICE = 2 * LIMIT\n    def f(self):\n        return LIMIT\n", ["LIMIT (in f, from line 4)"]),
    ("def f():\n    global seen\n    seen = 1\ndef g():\n    return seen\n", [])])
def test_a_name_that_is_not_there_is_found(text, names):
    assert missing_in(text) == set(names)


def not_there(path, package):
    """What this file imports from the program and is not in it: many imports stand inside a function, and run with it."""
    out = set()
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.ImportFrom) and (node.level == 1 and package or (node.module or "").split(".")[0] == "soduck"):
            name = ".".join(filter(None, [package if node.level else None, node.module]))
            module = importlib.import_module(name)
            for alias in node.names:
                if not hasattr(module, alias.name) and not (hasattr(module, "__path__") and importlib.util.find_spec(f"{name}.{alias.name}")):
                    out.add(f"{name}.{alias.name} (line {node.lineno})")
    return out


def test_every_name_that_is_imported_from_the_program_is_in_it(tmp_path):
    found = {p.name: not_there(p, "soduck" if p.parent.name == "soduck" else None) for p in FILES}
    assert not {p: names for p, names in found.items() if names}
    wrong = tmp_path / "wrong.py"
    wrong.write_text("def f():\n    from .bus import Bus, BusEror\n    from . import config, konfig\n")
    assert not_there(wrong, "soduck") == {"soduck.bus.BusEror (line 2)", "soduck.konfig (line 3)"}
