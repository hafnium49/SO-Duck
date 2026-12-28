"""The figures the documents give for the printed parts are the ones in the committed outputs."""
import re

import numpy as np
import pytest

import params
import saddle_loads as saddle
import strength

FALL = "falls, default contacts"
STIFF = "falls, stiffer contacts"


@pytest.fixture(scope="module")
def text(root):
    return lambda name: re.sub(r"\s+", " ", (root / name).read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def table(root):
    """The rows of one of strength.py's outputs, by load: (along the layers, across them)."""
    def read(name):
        rows = re.findall(r"^\| ([^|]+) \| [^|]+ \| [^|]+ \| ([\d.]+) \| ([\d.]+) \| \[", (root / "hollow" / name).read_text(encoding="utf-8"), re.M)
        assert len(rows) == (5 if name == "strength.txt" else 7), name  # run without --carry: no falls from the walking posture
        return {load: (float(along), float(across)) for load, along, across in rows}
    return read


@pytest.fixture(scope="module")
def fine(root):
    """The averaged factors of fine_strength.txt, by load: a list for the part above the saddle and one for the foot, both models and gaps."""
    upper, foot = {}, {}
    for line in (root / "hollow" / "fine_strength.txt").read_text(encoding="utf-8").splitlines():
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) == 8 and cells[1][0].isdigit():
            upper.setdefault(cells[2], {})[cells[0], cells[1]] = float(cells[5])
        if len(cells) == 10 and re.fullmatch(r"[\d.]+", cells[1]):  # the falls all round have as many columns, and "5 to 25" there
            foot.setdefault(cells[3], {})[cells[2], cells[1]] = float(cells[7])
    assert len(upper) == len(foot) == 4 and all(len(rows) == 5 for rows in upper.values()) and all(len(rows) == 4 for rows in foot.values())
    return upper, foot


@pytest.fixture(scope="module")
def around(root):
    """The falls all round of fine_strength.txt: {(contacts, posture): (sinks from, to, falls, lowest, one in ten under, half under, under 1, largest stretch of a screw hole mm)}."""
    table = {}
    for line in (root / "hollow" / "fine_strength.txt").read_text(encoding="utf-8").split("Falls all round, one by one")[1].splitlines():
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) == 10 and " to " in cells[1]:
            table[cells[0], cells[2]] = (*map(int, cells[1].split(" to ")), int(cells[3]), *map(float, cells[4:7]), int(cells[7]), cells[8])
    assert len(table) == 6 and all(row[2] >= 50 for row in table.values())
    return table


@pytest.fixture(scope="module")
def clamped(root):
    """{load: (the averaged factor away from the servo's screws, at them)} with the servo as a rigid box on its four screws alone."""
    table = {}
    for line in (root / "hollow" / "fine_strength.txt").read_text(encoding="utf-8").split("clamped at its four screws alone")[1].splitlines():
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) == 7 and cells[1] == "0.5":
            table[cells[2]] = float(cells[3]), float(cells[5])
    assert len(table) == 4
    return table


def lowest(fine, around, contacts):
    """Over every fall with these contacts: both parts, every mesh, both models of the print, the gaps as drawn and wider, and the falls all round."""
    loads = [load for load in fine[0] if f"{contacts} contacts" in load]
    assert len(loads) == 2  # parked or reaching, and from the walking posture
    return min(*(v for load in loads for part in fine for v in part[load].values()), *(row[3] for (c, _), row in around.items() if c == contacts))


def falls_said(around, contacts):
    """(how many falls, how many of them go under a factor of 1, how far the robot sinks into the floor)."""
    rows = [row for (c, _), row in around.items() if c == contacts]
    return sum(row[2] for row in rows), sum(row[6] for row in rows), f"{rows[0][0]} to {rows[0][1]} mm"


def test_the_falls_factors_in_the_documents_are_the_outputs(root, text, table, fine, around, clamped):
    walls, layers = table("strength_075.txt"), table("strength_layers.txt")
    study = text("hollow/STRENGTH.md")
    for load, row in walls.items():
        assert f"| {row[0]:.2f} | {row[1]:.2f} | {layers[load][1]:.2f} |" in study, load
    upper, foot = fine
    for load in upper:
        pairs = [upper[load]["uniform wall", h] for h in ("0.5", "0.375")], [upper[load]["layers apart", h] for h in ("0.5", "0.375", "0.3")]
        pairs += [foot[load]["as drawn", h] for h in ("0.5", "0.375")], [foot[load]["wide", h] for h in ("0.5", "0.375")]
        assert "| " + " | ".join(" / ".join(f"{v:.2f}" for v in values) for values in pairs) + " |" in study, load
    for (contacts, posture), (low, high, falls, *factors, under, hole) in around.items():
        assert f"| {low} to {high} mm | {falls} | " + " | ".join(f"{v:.2f}" for v in factors) + f" | {under} | {hole} mm |" in study, (contacts, posture)
    fall, hard = lowest(fine, around, "default"), lowest(fine, around, "stiffer")
    (many, none, gives), (harder, broken, less), (hardest, most, least) = (falls_said(around, contacts) for contacts in ("default", "stiffer", "stiffest"))
    assert none == 0 and fall > 1  # "holds an ordinary fall"
    assert f"It holds {harder - broken} of {harder} harder falls" in study
    assert f"In all {many} default falls from standing, in twelve directions and with pushes of about 25 N, its factor stays at {fall:.2f} or more" in study
    assert f"{broken} of {harder} falls go under 1, and the lowest factor is {hard:.2f}" in study
    assert f"it still sinks {least}, and {most} of {hardest} falls go under 1" in study
    for name in ("HANDOFF.md", "ROADMAP.md", "BUILD_PLAN.md", "hollow/README.md"):
        assert f"keeps a factor of at least {fall:.2f} in all {many} ordinary falls from standing, onto a floor that gives {gives}. In {broken} of {harder} harder falls, onto one that gives {less}, it goes under 1" in text(name), name
    (away, at), (hard_away, hard_at) = ([min(clamped[load][k] for load in clamped if f"{contacts} contacts" in load) for k in (0, 1)] for contacts in ("default", "stiffer"))
    assert f"the lowest factors are {away:.2f} in the default falls and {hard_away:.2f} in the harder ones. At the screws they are {at:.2f} and {hard_at:.2f}" in study
    pull, tight = re.search(r"each upper one pulls (\d+) N and the factor is ([\d.]+)", (root / "hollow" / "fine_strength.txt").read_text(encoding="utf-8")).groups()
    assert f"would pull {pull} N on each upper screw, with a factor of {tight}" in study


def test_the_held_load_is_the_outputs(root, text):
    """The largest stress of the parked arm's weight in any of strength.py's outputs."""
    held = max(float(re.search(r"Parked, the sustained load: von Mises at most ([\d.]+) MPa", path.read_text(encoding="utf-8"))[1]) for path in (root / "hollow").glob("strength*.txt"))
    assert f"**Held still**, the mount carries at most {held:.1f} MPa" in text("hollow/STRENGTH.md")
    assert f"The mount's {held:.1f} MPa held load is less than a tenth of the first" in text("hollow/STRENGTH.md") and held < 1.5


def test_no_document_calls_the_mount_safe_on_a_hard_floor(text):
    """The simulated floor gives way by millimetres, and a harder one breaks the simulated mount."""
    for name in ("HANDOFF.md", "ROADMAP.md", "BUILD_PLAN.md", "hollow/README.md"):
        assert "nothing is claimed for wood or tile" in text(name), name
    assert "Nothing is claimed for a floor of wood or tile" in text("hollow/STRENGTH.md")


def test_how_far_the_averaged_factor_moves_with_the_mesh_is_on_record(text, fine):
    """STRENGTH.md gives the largest change from one mesh to the next, above the foot and at it: the figures have not settled fully."""
    study, largest = text("hollow/STRENGTH.md"), []
    for part in fine:
        steps = [(rows[kind, a], rows[kind, b]) for rows in part.values() for kind in {kind for kind, _ in rows} for a, b in (("0.5", "0.375"), ("0.375", "0.3")) if (kind, b) in rows]
        assert len(steps) >= 8
        largest.append(int(np.ceil(100 * max(abs(1 - b / a) for a, b in steps))))
    assert f"Above the foot no step to a finer mesh changes it by more than {largest[0]} %" in study
    assert f"changes it by up to {largest[1]} %" in study
    assert max(largest) <= 30  # more than that and the finest mesh says little


def test_the_weakest_place_has_settled_on_finer_cubes(root, text, around):
    """The cut-out round the lowest default fall's place above the foot reads the same from the finest cubes of the whole mount down to 0.12 mm."""
    rows = {"default": {}, "stiffer": {}}
    for line in (root / "hollow" / "fine_strength.txt").read_text(encoding="utf-8").split("cut out of the mount and put on finer cubes")[1].splitlines():
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) == 6 and cells[0][0].isdigit():
            rows[cells[1].split()[0]][float(cells[0])] = float(cells[4])
    for contacts, factors in rows.items():
        assert list(factors) == [0.3, 0.2, 0.15, 0.12]
        assert max(factors.values()) <= 1.05 * min(factors.values()), contacts
        *first, last = (f"{v:.2f}" for v in factors.values())
        assert f"{', '.join(first)} and {last} in the worst {contacts if contacts == 'default' else 'harder'}" in text("hollow/STRENGTH.md")
    assert min(rows["default"].values()) > 1


def test_what_leaving_out_the_slivers_of_wall_does_is_on_record(root, text, table):
    """The cautious factor depends on which cubes are read, so each choice has its output."""
    read = {limit: table(name) for limit, name in ((0.0, "strength_layers_all.txt"), (strength.SLIVER, "strength_layers.txt"), (1 / 3, "strength_layers_third.txt"))}
    kept, stiff = ({limit: rows[load][1] for limit, rows in read.items()} for load in (FALL, STIFF))
    assert kept[0.0] <= kept[strength.SLIVER] <= kept[1 / 3] and stiff[0.0] < stiff[strength.SLIVER] < stiff[1 / 3]
    assert "In the stiffer falls the three choices give {:.2f}, {:.2f} and {:.2f}.".format(*stiff.values()) in text("hollow/STRENGTH.md")
    for limit, name in ((0.0, "strength_layers_all.txt"), (1 / 3, "strength_layers_third.txt")):
        assert f"[{kept[limit]:.2f}]({name})" in text("hollow/STRENGTH.md"), name


def test_every_output_is_of_todays_mount(root):
    """A part that is built anew needs its strength runs again."""
    for name in ("strength.txt", "strength_075.txt", "strength_layers.txt", "strength_layers_all.txt", "strength_layers_third.txt", "saddle_loads.txt", "fine_strength.txt"):
        assert strength.shape_judged() in (root / "hollow" / name).read_text(encoding="utf-8"), name


def test_the_averaged_factors_are_of_todays_method(root):
    """Another average or another solver needs fine_strength.py again."""
    import fine_strength

    assert fine_strength.method_judged() in (root / "hollow" / "fine_strength.txt").read_text(encoding="utf-8")


def saddle_rows(root):
    rows = []
    for line in (root / "hollow" / "saddle_loads.txt").read_text(encoding="utf-8").splitlines():
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) == 13 and cells[1] in saddle.GAPS_MM:
            rows.append(dict(model=cells[0], gaps=cells[1], contacts=cells[2], falls=cells[3], stretch=float(cells[4]), hook=float(cells[5]), across=float(cells[9]), away=float(cells[11])))
    assert len(rows) >= 32
    return rows


def test_the_saddles_edges_and_the_screw_holes_are_as_the_output_says(root, text, around):
    rows = saddle_rows(root)
    ours = [[c.strip() for c in line.strip("|").split("|")] for line in (root / "hollow" / "fine_strength.txt").read_text(encoding="utf-8").splitlines()]
    hole = max([row["stretch"] for row in rows if (row["gaps"], row["contacts"], row["falls"]) == ("as drawn", "default", "parked or reaching") and row["model"].startswith("layers apart")]
               + [float(c[4]) for c in ours if len(c) == 10 and c[2:4] == ["as drawn", FALL]] + [float(around["default", "parked or reaching"][-1])])
    def one(**want):
        return next(r for r in rows if all(r[k] == v for k, v in want.items()))
    usual = dict(contacts="default", falls="parked or reaching")
    coarse, fine = (one(model=f"layers apart, {h} mm", gaps="as drawn", **usual) for h in ("1", "0.75"))
    wide = one(model="layers apart, 0.75 mm", gaps="wide", **usual)
    study = text("hollow/SOCKET_LOADS.md")
    assert f"is {coarse['across']:.2f} on 1 mm cubes and {fine['across']:.2f} on 0.75 mm cubes, and {wide['across']:.2f} with gaps 0.15 mm wider; none of these places is under the hook's ribs" in study
    assert all(row["across"] == row["away"] for row in (coarse, fine, wide))
    assert f"up to {hole:.2f} mm in the default falls" in study
    assert f"only if their holes give by up to {hole:.2f} mm" in text("BUILD_PLAN.md")
    shares = re.search(r"^\| default \| parked or reaching \| \d+ \| ([\d.]+) \| ([\d.]+) \| ([\d.]+) \|$", (root / "hollow" / "saddle_loads.txt").read_text(encoding="utf-8"), re.M)
    assert f"holds the neck screws at {max(shares[2], shares[3])} of their allowance only if their holes give by up to {hole:.2f} mm" in text("HANDOFF.md")


def test_the_hooks_own_bending_is_worked_out(root, text):
    """A cantilever: the pull at the middle of the face it bears on, and at worst at that face's lower end."""
    pull = next(r["hook"] for r in saddle_rows(root) if r["model"] == "layers apart, 0.75 mm" and r["gaps"] == "as drawn" and r["contacts"] == "default" and r["falls"] == "parked or reaching")
    middle, end = saddle.hook_bending_mpa(pull)
    assert middle < end < strength.YIELD_XY_MPA / 3
    assert f"{pull:.0f} N on it bends its {saddle.parts.HOOK_MM} mm root with {middle:.0f} MPa along the layers if it pulls at the middle of the face, and {end:.0f} MPa if it all pulls at the lower end" in text("hollow/SOCKET_LOADS.md")


def test_the_support_margins_are_the_outputs(root, text):
    output = (root / "hollow" / "print_variation_project.txt").read_text(encoding="utf-8")
    cases = dict(re.findall(r"Independent \+/- ([\d.]+) g, \d+ cases\n(.*?)\n  (?=PASS|FAIL)", output, re.S))
    least = {grams: min(float(v) for v in re.findall(r"(?:target|stored|grid) mm: ([\d.]+)", body)) for grams, body in cases.items()}
    reserve = {grams: min(float(v) for v in re.findall(r"(?:empty|loaded) reserve mN m: (-?[\d.]+)", body)) for grams, body in cases.items()}
    assert min(least.values()) >= 5
    assert reserve["1"] >= 0  # each part may come out a gram off: the shoulder keeps its torque there too
    assert f"the parts of 2026-12-27 keep at least {least['0']:.2f} mm at the 82 targets" in text("hollow/PRINT_REPLAY.md")
    assert f"the least support is {least['1']:.2f} mm, and the shoulder keeps {reserve['1']:.1f} mN·m" in text("hollow/PRINT_REPLAY.md")
    assert f"[{least['1']:.2f} mm](hollow/print_variation_project.txt)" in text("HANDOFF.md")
    assert f"at ±1 g the shoulder keeps {reserve['1']:.1f} mN·m at target 95" in text("HANDOFF.md")


def test_the_forearms_movement_is_the_output(root, text):
    row = next(line for line in (root / "hollow" / "path_stiffness.txt").read_text(encoding="utf-8").splitlines() if line.startswith("| elbow_to_forearm_roll | perimeters and end layers apart |"))
    tool = float(row.split("|")[4])
    assert f"the tool moves {tool:.2f} mm under the carried weight" in text("hollow/LINK_STIFFNESS.md")
    assert f"gives {tool:.2f} mm of tool movement against 0.71 mm" in text("HANDOFF.md")


def test_the_strength_solver_is_run_far_enough():
    """strength.py stops at a residual of 1e-7 where the stiffness study goes to 1e-9: the stresses are the same."""
    settings = params.part_wall_mm("neck_socket_mount"), params.part_infill("neck_socket_mount")
    loose, tight = (strength.unit_cases(2.0, *settings, tol=tol)[0] for tol in (1e-7, 1e-9))  # the stresses
    assert np.abs(loose - tight).max() < 1e-4 * np.abs(tight).max()


def test_the_robot_that_falls_is_the_one_whose_falls_were_judged():
    """The outputs' method has the strength programs in it and not these: a change here moves the falls' loads, and fine_strength.py has to run again."""
    import falls
    assert (falls.LEG_P, falls.ARM_P) == (32, 16)
    assert falls.TORQUE_LIMITS == {"shoulder_yaw": 473, "shoulder_pitch": 1000, "forearm_pitch": 744, "forearm_roll": 399, "wrist_flex": 300, "wrist_roll": 300, "gripper": 500}
