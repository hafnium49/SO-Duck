"""The falls that spikes/walking/REPORT.md tells are those of spikes/walking/results.json, and that is of the parts the program is cleared for.
Until 2026-12-26 nothing held the two together: a record joined by hand had other rows than the report, and some of an older neck mount."""
import json
import re
from pathlib import Path

import pytest

WALKING = Path(__file__).resolve().parents[2] / "spikes" / "walking"
DATA = Path(__file__).resolve().parents[1] / "soduck" / "data"
OWNERS, PUBLIC = json.loads((WALKING / "results.json").read_text(encoding="utf-8"))
F, SOON = OWNERS["falls"], OWNERS["falls within 3 s of a silent leg servo"]
ZEROS = OWNERS["falls on wrong ankles, by what the program does"]


def total(family, *names):
    return "{} in {}".format(*(sum(F[family][n][k] for n in names) for k in (0, 1)))


def imu(what, frozen="0.1"):
    return total("imu", f"zero, noticed 0.1 s, {what}", f"frozen, noticed {frozen} s, {what}")


def numbers(cell):
    return [f"{a} in {b}" for a, b in re.findall(r"(\d+)(?: falls?)? in (\d+)", cell)]


ROWS = [("Standing, walking and stopping, arm folded", 1, [total("carry", "standing, walking, stopping on fourteen robots")]),
        ("Stops from eleven kinds", 1, [total("stop", "stops")]),
        ("The arm moving between fold", 1, [total("carry", "arm moves")]),
        ("Hold the legs at once", 1, [imu("hold", "0.5")]),
        ("Stop first, on the dead reading", 1, [imu("stop")]),
        ("Stop first, all from the last stand", 1, [imu("stop, told standing")]),
        ("Stop first, gravity from the last stand", 1, [imu("stop, told how the legs turn")]),
        ("Stop first, gravity from the last stand", 2, [total("react", "IMU zero", "IMU frozen")])]
for column, who in ((1, "nominal"), (2, "all faults together")):
    for what, start in (("stop", "Stop at once"), ("step on", "Step on")):
        ROWS += [(f"{start}, falls in 10 s", column, [total("servo", f"{what}, {who}")]),
                 (f"{start}, falls in the first 3 s", column, [f"{SOON[f'{what}, {who}']} in {F['servo'][f'{what}, {who}'][1]}"])]
    for what, start in (("stop", "To the end, 16 s: stop at once"), ("step on 3 s", "To the end: steps for 3 s"), ("step on 10 s", "To the end: steps for 10 s")):
        ROWS += [(start, column, [total("servo_end", f"{what}, {who}")])]


def plain(row):
    """The row's text without bold and without what stands in brackets."""
    return re.sub(r" \([^)]*\)", "", row.replace("**", "")).strip().lstrip("| ")


@pytest.mark.parametrize("start, column, wanted", ROWS, ids=[f"{r[0][:40]} {r[1]}" for r in ROWS])
def test_the_report_tells_the_records_falls(start, column, wanted):
    rows = [r for r in map(plain, (WALKING / "REPORT.md").read_text(encoding="utf-8").splitlines()) if r.startswith(start)]
    assert len(rows) == 1, rows
    assert numbers(rows[0].split("|")[column]) == wanted, rows[0]


def test_the_wrong_ankles_of_the_report_are_the_records():
    text = (WALKING / "REPORT.md").read_text(encoding="utf-8")
    assert f"the program walks | {ZEROS['walks'][1]} | **{ZEROS['walks'][0]}** |" in text
    assert f"it refuses now | {ZEROS['refuses'][1]} | {ZEROS['refuses'][0]}, of which {ZEROS['of those, fell before the first step']} before" in text


def test_the_record_is_of_the_parts_that_the_policy_is_cleared_for():
    cleared = json.loads((DATA / "cleared" / f"{OWNERS['policy_sha256']}.json").read_text(encoding="utf-8"))
    gate = json.loads((DATA / "walk_gate.json").read_text(encoding="utf-8"))
    for key in ("policy_sha256", "contract_sha256", "model_sha256"):
        assert OWNERS[key] == cleared[key] == gate[key], key
