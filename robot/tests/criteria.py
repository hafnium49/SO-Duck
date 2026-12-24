"""Which pass criteria of the stage commands (sheet.reading and sheet.check) a test has seen fail.

A stage ends in PASS when every criterion held, so one that cannot fail passes a robot that is broken. #107 closed two of
that kind in work that three reviews and a whole green suite had let through: a foot moved off its place was looked for from
the stored posture instead of the robot's, and a delay was held against no limit. conftest.py watches every criterion while
the suite runs, and test_zz_criteria.py, the last file, holds the result to criteria_never_seen_failing.txt.
"""
import ast
import sys
from pathlib import Path

PROGRAM = Path(__file__).resolve().parents[1] / "soduck"
LISTED = Path(__file__).with_name("criteria_never_seen_failing.txt")
seen = {}                                   # (file, line of the call) -> [times it held, times it failed]


def sites(folder=PROGRAM):
    """{(file, first line, last line): "file function: label"} of every criterion in the stages' files."""
    out = {}
    for path in sorted(folder.glob("stage_*.py")):
        for function in ast.parse(path.read_text(encoding="utf-8")).body:
            for call in ast.walk(function):
                if (isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute) and call.func.attr in ("reading", "check")
                        and isinstance(call.func.value, ast.Name) and call.func.value.id == "sheet"):
                    label = call.args[0] if call.args else next(k.value for k in call.keywords if k.arg == "name")
                    text = label.value if isinstance(label, ast.Constant) else ast.unparse(label)
                    text = text[2:-1] if isinstance(label, ast.JoinedStr) else text
                    out[path.name, call.lineno, call.end_lineno] = f"{path.name} {function.name}: {text}"
    return out


def watch():
    """Count, at the line that calls it, how often each criterion held and failed."""
    from soduck import stage
    for name in ("reading", "check"):
        def counted(self, *args, _real=getattr(stage.Sheet, name), **kwargs):
            frame = sys._getframe(1)
            count = seen.setdefault((Path(frame.f_code.co_filename).name, frame.f_lineno), [0, 0])
            try:
                value = _real(self, *args, **kwargs)
            except stage.Stop:
                count[1] += 1
                raise
            count[0] += 1
            return value
        setattr(stage.Sheet, name, counted)


def never_failed(places, counts):
    """The labels of the criteria that no test saw fail."""
    return sorted({label for (file, first, last), label in places.items()
                   if not any(failed for (f, line), (_, failed) in counts.items() if f == file and first <= line <= last)})


def problems(never, listed):
    out = [f"no test has seen this criterion fail: {label}" for label in never if label not in listed]
    return out + [f"take this line out of {LISTED.name}, it has failed in a test or is gone: {label}" for label in sorted(set(listed) - set(never))]


def by_another_name(places, counts):
    """Criteria that ran in a stage's file and that sites() does not know, such as one called through another name than `sheet`."""
    return sorted(f"{f}:{line}" for f, line in counts if f.startswith("stage_")
                  and not any(f == file and first <= line <= last for file, first, last in places))


def listed():
    return [line for line in LISTED.read_text(encoding="utf-8").splitlines() if line and not line.startswith("#")]
