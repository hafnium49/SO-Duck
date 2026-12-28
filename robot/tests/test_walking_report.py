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
    assert OWNERS["gait"] == cleared["gait"]             # how fast the steps came in the trials is how fast the program lets them come


def test_the_legs_current_is_the_one_that_the_budget_and_stage_3_use():
    """Until 2026-12-26 both went by another policy's walk, which takes a third less from the battery."""
    from soduck import stage_robot
    root = WALKING.parents[1]
    rows = [[c.strip() for c in line.strip("|").split("|")] for line in (WALKING / "leg_load.txt").read_text(encoding="utf-8").splitlines()]
    rows = [r for r in rows if len(r) == 9 and r[0].startswith("SO-Duck")]
    assert len(rows) == 35 and not any("FELL" in r[0] for r in rows)
    supply, motor = ([[float(x) for x in r[k].split(" / ")] for r in rows] for k in (4, 5))
    assert stage_robot.PEAK_A == max(s[1] for s in supply)
    mean, peak, most = (max(m[k] for m in motor) for k in range(3))
    wiring = (root / "WIRING.md").read_text(encoding="utf-8")
    assert f"I_walk: {mean:.1f} A, estimated in simulation** (99th percentile {peak:.1f} A, largest {most:.1f} A)" in wiring
    assert f"**{mean * 1.05 + 6.0:.1f} A** with the simulated {mean:.1f} A" in wiring and f"which is {1.25 * (mean * 1.05 + 6.0):.1f} A with the simulated I_walk" in wiring
    assert f"walking takes {max(s[0] for s in supply):.1f} A on average and {stage_robot.PEAK_A} A at its peaks" in wiring
    bringup = (root / "BRINGUP.md").read_text(encoding="utf-8")
    assert f"at walking's peaks, {stage_robot.PEAK_A} A, and stage 5 walks only on a battery that stays above {stage_robot.REGULATOR_V} V then" in bringup
    assert "it is 0.8 A more than at the hub" in bringup and f" With that, 0.2 V of sag means a walk from {stage_robot.REGULATOR_V + 0.2 * stage_robot.PEAK_A / 0.8:.1f} V on" in bringup


def test_the_first_walks_are_as_short_as_the_legs_heat_says():
    from soduck import watches
    rows = {}
    for line in (WALKING / "leg_heat.txt").read_text(encoding="utf-8").splitlines():
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) == 3:
            rows[cells[0]] = cells[1:]
    three = [c.split()[0] for c in rows["After 3 min of walking"]]
    ends = next(v[1] for k, v in rows.items() if k.startswith("The program ends the walk, at 60 C"))
    report, page = (WALKING / "REPORT.md").read_text(encoding="utf-8"), (WALKING.parents[1] / "MAINTENANCE.md").read_text(encoding="utf-8")
    for text in (report, page):
        assert f"to {three[0]} to {three[1]} °C in" in text or f"reaches {three[0]} to {three[1]} °C in three minutes" in text
        assert f"{70 - watches.WARM} °C or more" in text
    assert f"after {ends.split()[0]} minutes at the worst" in report and int(three[1]) < 60 and watches.TemperatureWatch({}).margin == 70 - 60
    gate = json.loads((WALKING.parents[1] / "robot/soduck/data/walk_gate.json").read_text(encoding="utf-8"))
    assert f"last {sum(c['seconds'] for c in gate['commands'])} seconds together" in report


def test_the_walks_with_servos_that_rub_harder_are_the_records():
    rows = [[c.strip() for c in line.strip("|\n ").split("|")] for line in (WALKING / "friction.txt").read_text(encoding="utf-8").splitlines() if " in " in line and line[0] == "|"]
    counts = [[[int(v) for v in cell.split(" in ")] for cell in row[1:4]] for row in rows]
    same, model, hardest, less, held = counts[0], [[sum(v) for v in zip(*(row[k] for row in counts[1:4]))] for k in range(3)], *counts[4:]
    report, page = ((WALKING / n).read_text(encoding="utf-8") for n in ("REPORT.md", "../../robot/OPERATOR.md"))
    assert len(rows) == 7 and "0.8" in rows[5][0] and "0.12 m/s" in rows[6][0]
    for row in (same, model, hardest, less, held):
        assert "| " + " | ".join(f"{fell} in {walks:,}" for fell, walks in row) + " |" in report
    said = [" of ".join(str(sum(row[k][n] for k in (0, 1))) for n in (0, 1)) for row in (less, held)]
    assert f"With the sticks at 0.8 of their way it is {said[0]}, and with the walk ahead and back held to 0.12 m/s {said[1]}" in report and "held to 0.12 m/s by the program" in page


def test_the_walks_with_play_in_the_gears_are_the_records():
    rows = [[c.strip() for c in line.strip("|\n ").split("|")] for line in (WALKING / "play.txt").read_text(encoding="utf-8").splitlines() if " in " in line and re.match(r"\| [\d.]+ deg", line)]
    report, page = ((WALKING / n).read_text(encoding="utf-8") for n in ("REPORT.md", "../../robot/OPERATOR.md"))
    part = report.split("### Servos with play in their gears")[1].split("\n## ")[0]
    told = [[c.strip() for c in line.strip("| ").split("|")] for line in part.splitlines() if re.match(r"\| \**[\d.]+°", line)]
    assert len(rows) == 9 and [row[1:4] for row in rows] == [row[1:4] for row in told]
    assert [row[0].strip("*").split("°")[0] for row in told] == [row[0].split(" deg")[0] for row in rows]
    assert all((("0.8" in row[0]), ("0.12 m/s" in row[0])) == (k // 3 == 1, k // 3 == 2) for k, row in enumerate(rows))
    full, less = ([sum(int(cell.split(" in ")[n]) for cell in rows[k][1:3]) for n in (0, 1)] for k in (1, 7))
    assert f"{less[0]} of {less[1]} in place of {full[0]} with 1° of play" in part and rows[2][5].replace(" in ", " of ") in part


def test_the_walks_with_zeros_off_alike_are_the_record():
    rows = [[c.strip() for c in line.strip("|\n ").split("|")] for line in (WALKING / "alike.txt").read_text(encoding="utf-8").splitlines() if " deg |" in line]
    part = (WALKING / "REPORT.md").read_text(encoding="utf-8").split("### Leg zeros off alike in both legs")[1].split("\n### ")[0]
    count = lambda size, column, only="": [sum(int(r[column].split(" in ")[k]) for r in rows if size in r[1] and only in r[0]) for k in (0, 1)]      # noqa: E731
    table = [[c.strip() for c in line.strip("| ").split("|")] for line in part.splitlines() if re.match(r"\| (The|Hips|Knees)", line)]
    names = ["ankle", "knee", "hip pitch", "hip pitch, and the knee against it", "knee, and the ankle against it"]
    for name, line in zip(names, table, strict=True):
        own = [r for r in rows if r[0] == name]
        assert len(own) == 4
        for (size, column), cell in zip([("2.5", 2), ("2.5", 3), ("4 ", 2), ("4 ", 3)], line[1:], strict=True):
            fell = [r[column].split(" in ") for r in own if r[1].endswith(size + "deg" if size == "4 " else "2.5 deg")]
            assert cell == f"{sum(int(a) for a, _ in fell)} in {sum(int(b) for _, b in fell)}"
    alone, all_ = count("2.5", 2), count("2.5", 3)
    assert f"the sound robot fell once in {alone[1]} walks" in part and alone[0] == 1 and f"{all_[0]} of {all_[1]:,}" in part
    against = [count(size, 3, "against") for size in ("2.5", "4 deg")]
    assert against[0][0] == 1 and f"one of {against[0][1]} such walks" in part and f"by 4° {against[1][0]}," in part


def test_the_walks_with_everything_at_once_are_the_records():
    cells = lambda name, first: [[c.strip() for c in line.strip("|\n ").split("|")] for line in (WALKING / name).read_text(encoding="utf-8").splitlines() if " in " in line and re.match(first, line)]      # noqa: E731
    rows, part = cells("together.txt", r"\| [\d.]+ deg"), (WALKING / "REPORT.md").read_text(encoding="utf-8").split("### Everything at once")[1].split("\n## ")[0]
    kinds = {"Nothing": lambda t: t == "nothing", "The ankles": lambda t: t.startswith("ankle, +"), "The knees": lambda t: t.startswith("knee, +"), "The hips' pitch": lambda t: t.startswith("hip pitch, +"),
             "Any of the three": lambda t: re.fullmatch(r"(ankle|knee|hip pitch), -2.5 deg", t), "Two joints": lambda t: "against" in t}
    count = lambda play, column, kind: [sum(int(r[column].split(" in ")[k]) for r in rows if r[0] == play and kind(r[1])) for k in (0, 1)]      # noqa: E731
    for name, kind in kinds.items():
        line = next(t for t in part.splitlines() if t.startswith(f"| {name}"))
        assert line.endswith("| " + " | ".join("{} in {:,}".format(*count(play, 3, kind)) for play in ("0.5 deg", "1 deg")) + " |"), line
    assert len(rows) == 22 and sum(count(p, c, kinds["Nothing"])[0] for p in ("0.5 deg", "1 deg") for c in (2, 3)) == 0
    assert f"{sum(count(p, 2, kinds['The ankles'])[0] for p in ('0.5 deg', '1 deg'))} of its 160 walks fell" in part
    ducks = cells("levelled.txt", r"\| (sets|takes)")
    fell = [sum(int(c.split(" in ")[0]) for c in r[3:5]) for r in ducks]
    assert len(ducks) == 4 and fell[:2] == [0, 0] and "0 of 960 walks fell, with the step as without it" in part
    assert f"{fell[2]} of 960 walks fell without it, on {ducks[2][5].split()[0]} of them, and {fell[3]} with it, on two" in part and ducks[3][5].split()[0] == "2"
    assert all(f"from {a[k].replace(' deg', '°')} to {b[k].replace(' deg', '°')}" in part for a, b in (ducks[:2], ducks[2:]) for k in (1, 2))


def test_the_reaches_with_play_in_the_gears_are_the_record():
    text = (WALKING / "play_reach.txt").read_text(encoding="utf-8")
    rows = [(stance, robot, int(n), int(of), names.split(", ") if names else []) for stance, robot, n, of, names in
            re.findall(r"^(walking|study), (.+): (\d+) of (\d+) tip over(?: \(([^)]*)\))?", text, re.M)]
    report = (WALKING / "REPORT.md").read_text(encoding="utf-8")
    assert len(rows) == 18 and f"{sum(r[2] for r in rows)} in {sum(r[3] for r in rows):,} tipped a robot over" in report
    assert not any(r[2] for r in rows) and "with 1° of play none of them tips a robot over now" in report
    assert f"all {sum(r[3] for r in rows if r[1] == 'nominal')} stored motions" in report
    parks = [[int(v) for v in re.findall(r"(\d+) in (\d+)", line)[1]] for line in (WALKING / "play.txt").read_text(encoding="utf-8").splitlines() if line.startswith("| park") and "dead IMU" not in line]
    assert f"{sum(of - n for n, of in parks)} of {sum(of for _, of in parks)} parks" in report


def test_the_reaches_on_ducks_as_stage_3_leaves_them_are_the_record():
    text = (WALKING / "levelled_reach.txt").read_text(encoding="utf-8")
    rows = [(stance, duck, int(n), int(of), names.split(", ") if names else []) for stance, duck, n, of, names in
            re.findall(r"^(walking|study), (Duck \d+): (\d+) of (\d+) tip over(?: \(([^)]*)\))?", text, re.M)]
    assert len(rows) == 40 and not any(r[2] for r in rows if r[0] == "walking")
    lies = [r for r in rows if r[2] == r[3]]                                         # its trunk lay 2 degrees askew: it does not stand up there
    assert [r[:2] for r in lies] == [("study", "Duck 0")]
    rest = [r for r in rows if r not in lies]
    tipped = [t for r in rest for t in r[4]]
    assert sorted(tipped) == ["92", "park"] and all(r[2] < 2 for r in rest)
    report, page = ((WALKING / n).read_text(encoding="utf-8") for n in ("REPORT.md", "../../BRINGUP.md"))
    assert f"it is {len(tipped)} of {sum(r[3] for r in rest):,} reaches" in report
    assert f"In simulation {sum(r[2] > 0 for r in rest)} of 20 Ducks with horns" in page


def test_the_bare_floor_is_chosen_by_the_mats_last_figures():
    falls = {}
    for line in (WALKING / "mat.txt").read_text(encoding="utf-8").splitlines():
        found = re.match(r"(.+), friction [\d.]+: .*Walking (\d+) of 12;", line)
        if found:
            falls[found[1]] = falls.get(found[1], 0) + int(found[2])
    bringup = (WALKING.parents[1] / "BRINGUP.md").read_text(encoding="utf-8")
    assert falls["hard floor"] == 0
    assert f"in {falls['play mat, 4 cm']} of 24 walks, and with its foam taken twice as stiff in {falls['play mat, 4 cm, twice as stiff']} of 24" in bringup
