"""The stand (spikes/stand): its sheets, its cut list and its report agree with what stand.py found, and the PDF is the sheets."""

import re
import sys

import numpy as np
import pytest


@pytest.fixture(scope="module")
def stand(root):
    return root / "spikes" / "stand"


@pytest.fixture(scope="module")
def program(stand):
    """stand.py itself."""
    import importlib
    sys.path.insert(0, str(stand))
    return importlib.import_module("stand")


@pytest.fixture(scope="module")
def sizes(stand):
    text = (stand / "stand.txt").read_text(encoding="utf-8")
    return {name.strip(): tuple(float(v) for v in size.split(" x "))
            for name, size in re.findall(r"^  (\S.*?) +x .* size (.+)$", text, re.M)}


def test_the_cut_list_is_what_was_checked(stand, sizes):
    report = (stand / "REPORT.md").read_text(encoding="utf-8")
    for piece in ("board", "belly plate"):
        assert "| {} | {:.0f} × {:.0f} × {:.0f} mm |".format(piece.capitalize(), *sizes[piece]) in report, piece
    for piece, side, words in (("post", 2, "| Post | {} mm, its 89 mm side fore and aft |"), ("beam", 0, "| Beam | {} mm |"),
                               ("tail shelf", 1, "| Tail shelf | {} mm, its 89 mm side fore and aft |"), ("left foot's block", 0, "| four of {} mm")):
        assert words.format(round(sizes[piece][side])) in report, piece
    assert sizes["left foot's block"][2] == 2 * 38
    drawing = (stand / "stand.svg").read_text(encoding="utf-8")
    for words in ("one {:.0f} x {:.0f} mm, one".format(*sizes["board"]), "one {:.0f} x {:.0f} mm (the belly plate)".format(*sizes["belly plate"]),
                  f"one {sizes['beam'][0]:.0f} mm (the beam)", f"one {sizes['post'][2]:.0f} mm (the post,", f"one {sizes['tail shelf'][1]:.0f} mm (the shelf,"):
        assert words in drawing, words
    board, plate = sizes["board"], sizes["belly plate"]
    assert f"{board[0]:.0f} × {board[1]:.0f} mm, and {plate[0]:.0f} × {plate[1]:.0f} mm for its belly plate" in (stand.parents[1] / "WIRING.md").read_text(encoding="utf-8")


def test_the_pieces_meet(stand):
    """The board carries the post, the post the beam, the beam the plate and the shelf; the belly lies on the plate through 4 mm of tape."""
    text = (stand / "stand.txt").read_text(encoding="utf-8")
    at = {name: [float(v) for v in ends] for name, *ends in re.findall(
        r"^  (board|post|beam|belly plate|tail shelf) +x +([-\d.]+) to +([-\d.]+)  y +([-\d.]+) to +([-\d.]+)  z +([-\d.]+) to +([-\d.]+) ", text, re.M)}
    for under, over in (("board", "post"), ("post", "beam"), ("beam", "belly plate"), ("beam", "tail shelf")):
        assert at[under][5] == at[over][4], (under, over)
        assert at[under][0] < at[over][1] and at[over][0] < at[under][1]
    belly, tail = (float(v) for v in re.search(r"Belly: z ([-\d.]+)\. Tail over the shelf: z ([-\d.]+),", text).groups())
    assert abs(belly - at["belly plate"][5] - 4) < 0.1 and 1 < tail - at["tail shelf"][5] < 3


def test_the_stand_was_checked_on_todays_files(stand, program):
    """On 2026-12-24 new stored motions put a leg into the stand's front post, and no test said so. Run stand.py again when this fails."""
    for run in ("stand.txt", "guard_jogs.txt"):
        assert f"checksum {program.inputs(program.GUARD)}." in (stand / run).read_text(encoding="utf-8"), run


def test_the_run_and_the_sheets_are_of_todays_pieces(stand, program):
    """stand.txt has the pieces that stand.py makes now, and the two drawings are what sheets.py draws of them."""
    import sheets
    text = (stand / "stand.txt").read_text(encoding="utf-8")
    floor, belly = (float(v) for v in re.search(r"study hub: z ([-\d.]+)\. Belly: z ([-\d.]+)\.", text).groups())
    made, feet = program.pieces(floor, belly), program.blocks(floor)
    at = {name: [float(v) for v in ends] for name, *ends in re.findall(
        r"^  (\S.*?) +x +([-\d.]+) to +([-\d.]+)  y +([-\d.]+) to +([-\d.]+)  z +([-\d.]+) to +([-\d.]+) ", text, re.M)}
    assert at.keys() == (made | feet).keys()
    for name, (low, high) in (made | feet).items():
        assert max(abs(a - b) for a, b in zip(at[name], [v for pair in zip(low, high) for v in pair])) < 0.11, name
    numbers = re.compile(r"-?\d+(?:\.\d+)?")
    for file, drawn in (("stand_sheet.svg", sheets.sheet(made, feet)), ("stand.svg", sheets.drawing(made, feet))):
        kept = (stand / file).read_text(encoding="utf-8")
        assert numbers.sub("#", kept) == numbers.sub("#", drawn), file
        assert max(abs(float(a) - float(b)) for a, b in zip(numbers.findall(kept), numbers.findall(drawn))) < 0.03, file


def test_the_steps_put_the_pieces_where_they_were_checked(stand, sizes, program):
    """The places and lengths of the screws in the report, from the pieces: none pokes through, and none meets another."""
    report = (stand / "REPORT.md").read_text(encoding="utf-8")
    made = program.pieces(-163.25, -35.11)
    back, (along, across) = made["beam"][0][0], program.SCREWS
    axis = (made["post"][0][0] + made["post"][1][0]) / 2
    assert made["post"][0][0] == back and made["beam"][1][0] == made["belly plate"][1][0]          # flush, as steps 3 and 5 say
    first, second = axis - along - back, axis + along - back
    assert abs(first - 15) <= 1 and abs(second - 75) <= 1 and abs(program.TIMBER / 2 - across - 10) < 0.1
    assert "15 and 75 mm from the beam's back end and 10 mm in from its sides" in report
    assert f"its back edge {made['tail shelf'][0][0] - back:.0f} mm from the beam's back end" in report
    assert "15 and 65 mm from its front edge" in report and "with two 38 mm screws on its centreline, 15 mm from each end" in report
    for x in (made["tail shelf"][1][0] - 15, made["tail shelf"][1][0] - 65):                    # the shelf's screws past the beam's
        assert min(((x - axis - way * along) ** 2 + across ** 2) ** 0.5 for way in (1, -1)) > 10
    for screw, through, into in ((55, 12, 150), (75, 38, 150), (55, 38, 38), (38, 12, 38)):
        assert 15 < screw - through < into - 10, screw
    for words in ("Four 55 mm screws from below", "Four 75 mm screws from above", "with two 55 mm screws", "their middles 15 mm in from both edges"):
        assert words in report, words
    near, far, up = program.CLEATS                                                             # the hold-down's four, 26 mm deep in the shelf's sides
    assert f"{near:.0f} and {far:.0f} mm behind its front edge, clear of the two on its centreline, {up:.0f} mm above its underside" in report
    assert min(abs(c - own) for c in (near, far) for own in (15, 65)) >= 10 and max(near, far) <= 89 - 10 and up == program.TIMBER / 2
    assert program.FOOT_IN == 15
    assert "6 × 3.8 × 55 mm, 4 × 3.8 × 75 mm, 6 × 3.8 × 38 mm" in (stand.parents[1] / "WIRING.md").read_text(encoding="utf-8")


def test_the_beam_is_seen_to_point_ahead_and_the_sheet_to_be_full_size(stand, program):
    """The plate reaches 263 mm ahead of the post on 89 mm of glue: only the feet's blocks beside it show that it lies straight."""
    report = (stand / "REPORT.md").read_text(encoding="utf-8")
    made, feet = program.pieces(-163.25, -35.11), program.blocks(-163.25)
    (low, high), gaps = made["belly plate"], []
    for name, (a, b) in feet.items():
        assert a[0] < low[0] and b[0] > high[0]                                                # a block stands beside the plate's whole side
        gaps.append(a[1] - high[1] if name.startswith("left") else low[1] - b[1])
    assert gaps[0] == gaps[1] and f"the plate's long sides are {gaps[0]:.0f} mm from the blocks" in report
    middle = (low[0] + high[0]) / 2 - (made["post"][0][0] + made["post"][1][0]) / 2
    assert f"1 mm out over those puts the plate's middle {middle / program.WIDE:.1f} mm to one side" in report
    board = made["board"]
    assert f"the board's front and back edge lines too: {board[1][0] - board[0][0]:.0f} mm apart" in report


def test_the_clearances_in_the_report_are_the_runs(stand):
    report, text = ((stand / n).read_text(encoding="utf-8") for n in ("REPORT.md", "stand.txt"))
    near = re.findall(r"^  (board|post|beam|belly plate|tail shelf) +([\d.]+) +([\d.]+)   .*; ([\d.]+)$", text, re.M)
    assert len(near) == 5
    for name, legs, arm, meshes in near:
        assert float(legs) > 10 and float(arm) > 40 and abs(float(legs) - float(meshes)) < 0.1
        assert f"| {name.capitalize()} | {legs} mm | {float(arm):.0f} mm |" in report, name
    count = int(re.search(r"feet free: (\d+) postures", text).group(1))
    assert f"{count:,} postures" in report
    crooked = dict(re.findall(r"^  (one way|\d ways at once) +([\d.]+)  \S", text, re.M))
    for words, label in (("in one way", "one way"), ("in two ways at once", "2 ways at once"), ("in three ways at once", "3 ways at once"), ("in all five ways at once", "5 ways at once")):
        assert f"| {words} | {crooked[label]} mm |" in report, words
    assert float(crooked["3 ways at once"]) > 5 and float(crooked["5 ways at once"]) > 0
    old, ahead, strip = (tuple(map(float, v)) for v in re.findall(r"^  (?:the front post of|a 38 mm post|a sheet of no) .*legs +([\d.]+)   arm +([\d.]+) ", text, re.M))
    assert old[0] == 0 and ahead[1] == 0 and f"within {strip[0]} mm of the centreline" in report and f"leave the legs {ahead[0]:.0f} mm" in report
    hangs = float(re.search(r"they hang ([\d.]+) mm from the beam", text)[1])
    assert hangs > 3 and f"hang {hangs} mm from the beam" in report
    lifted = [float(v) for v in re.findall(r"^  legs at the .*?([\d.]+)  \S.*, lifted by", text, re.M)]
    assert len(lifted) == 4 and f"the legs keep {min(lifted)} mm" in report
    for right, up, arm in re.findall(r"taut, (\d+) deg to the right of straight back, (\d+) deg up +arm +([\d.]+)", text):
        assert arm in report
        assert float(arm) > 15 or int(up) > 30


def test_the_jogs_that_the_stages_make_keep_clear_of_the_stand(stand):
    sys.path.insert(0, str(stand.parents[1] / "robot"))
    from soduck.stage_arm import JOGS
    found = re.findall(r"^  (\S.*?) +([\d.]+)  (\S.*?) +\d+ postures; refused: (.*?)(?: ahead)?$", (stand / "guard_jogs.txt").read_text(encoding="utf-8"), re.M)
    assert [name for name, *_ in found] == [name for name, *_ in JOGS]
    assert all(ends_at is None or ends_at == reason for (_, _, ends_at), (*_, reason) in zip(JOGS, found))
    nearest = min(float(mm) for _, mm, *_ in found)
    own = float(re.search(r"^Stage 2's own sweeps .* postures: ([\d.]+) mm", (stand / "guard_jogs.txt").read_text(encoding="utf-8"), re.M)[1])
    assert own > 40 and f"load postures keep {own:.0f} mm" in (stand / "REPORT.md").read_text(encoding="utf-8")
    assert nearest > 40 and f"at least {nearest:.0f} mm from every piece" in (stand / "REPORT.md").read_text(encoding="utf-8")


def test_what_the_stand_can_say_of_a_legs_zero(stand):
    """The limits of stage 3's check lie above what a trunk off its place does by itself, and below one ankle that is 6 degrees off."""
    sys.path.insert(0, str(stand.parents[1] / "robot"))
    from soduck.stage_robot import PAIR_DEG, STAND_DEG
    report, text = ((stand / n).read_text(encoding="utf-8") for n in ("REPORT.md", "stand.txt"))
    part = text[text.index("Stage 3, the legs' zeros"):text.index("The wood cut out of square")]
    found = [(label.strip(), float(a), float(b)) for label, a, b in re.findall(r"^  (.*?) +([\d.]+) deg +([\d.]+) deg$", part, re.M)]
    assert len(found) == 7
    for label, model, twin in found[:-1]:
        assert twin <= PAIR_DEG and f"| {model}° | {twin}° |" in report, label
    assert max(model for _, model, _ in found) <= STAND_DEG and PAIR_DEG < 6 - 1.5


def test_the_pdf_is_the_two_sheets_at_full_size(stand):
    sys.path.insert(0, str(stand))
    import print_pdf
    streams = [print_pdf.page(s) for s in print_pdf.SHEETS]
    assert (stand / "print_a3.pdf").read_bytes() == print_pdf.pdf(streams)
    assert b"/MediaBox [0 0 841.890 1190.551]" in print_pdf.pdf(streams)          # A3, in points
    for stream in streams:
        assert any(abs(mm - 100) < 1e-6 for mm in print_pdf.bar_mm(stream))
        assert stream.startswith(b"2.834646 0 0 -2.834646 0 1190.551 cm")


def test_what_the_stand_carries(stand):
    """The rows of the report on tipping, sinking and the screws are the run's, and small."""
    report, text = ((stand / n).read_text(encoding="utf-8") for n in ("REPORT.md", "stand.txt"))
    rows = re.findall(r"^  (.*?) +([\d.]+) mm lower there, ([\d.]+) deg nose down, each rear screw of the post pulled by +(\d+) N$", text, re.M)
    assert len(rows) == 3
    for label, sinks, leans, pull in rows:
        assert f"| {sinks} mm | {leans}° | {pull} N |" in report, label
    assert all(float(sinks) <= 2 and float(leans) < 1 for _, sinks, leans, _ in rows[:2])
    inside, own, deg, push = re.search(r"stays (\d+) mm inside them. With the stand's own ([\d.]+) kg it tips at (\d+) deg, or by (\d+) N", text).groups()
    assert f"at least {inside} mm inside" in report and f"own {own} kg, estimated, it tips at {deg}°" in report and f"with {push} N" in report
    turn = re.search(r"turns the plate by ([\d.]+) deg sideways", text)[1]
    assert f"about {turn}° from side to side" in report and float(turn) < 0.5
    assert int(inside) > 50 and int(push) >= 10


def test_an_ordinary_saw_cut_is_packed_up(stand, program):
    """As it is, a post cut 1 mm out of square makes stage 3 blame a sound leg. Packed as the report says, it does not, and no path of stage 2 is lost."""
    from soduck.stage_robot import PAIR_DEG, STAND_DEG
    report, text = ((stand / n).read_text(encoding="utf-8") for n in ("REPORT.md", "stand.txt"))
    part = text[text.index("The wood cut out of square"):text.index("Stages 4 and 5")]
    rows = re.findall(r"^  (.*?) +([\d.]+) deg +([\d.]+) deg +(\d+) of (\d+)$", part, re.M)
    assert [label for label, *_ in rows] == [label for label, _ in program.SAW]
    for label, model, twin, lost, paths in rows:
        assert f"| {model}° | {twin}° | {lost} of {paths} |" in report, label
        if label.startswith("packed"):
            assert float(model) <= STAND_DEG and float(twin) <= PAIR_DEG and lost == "0", label
    assert float(rows[0][2]) > PAIR_DEG and int(rows[2][3]) > 0          # so the packing is needed

    assert "within 0.3°" in report


def test_a_hand_cannot_tip_it(stand):
    """What the report says of a hand at the gripper, of the clamps and of the two strips of tape is the run's."""
    report, text = ((stand / n).read_text(encoding="utf-8") for n in ("REPORT.md", "stand.txt"))
    side, front = re.search(r"tips a stand that is not clamped with ([\d.]+) N sideways or ([\d.]+) N forward", text).groups()
    one, both = re.findall(r"tipped by a hand at the gripper with ([\d.]+) N forward", text)
    assert f"{side} N sideways or {front} N forward tip a loose stand" in report
    assert f"with {one} N if only the front strip holds, and with {both} N with both" in report and float(both) > float(one)
    elbow, loose = map(float, re.search(r"sideways push at the elbow with ([\d.]+) N when both strips hold, and with ([\d.]+) N without tape", text).groups())
    assert f"push of {elbow} N at the elbow lifts the belly off the plate" in report and elbow > loose
    ahead, edge = map(int, re.search(r"in the gripper the centre of mass reaches x (\d+) .* the plate ends at x (\d+)", text).groups())
    assert ahead < edge and f"(x {ahead} of {edge} mm)" in report
    kg = float(re.search(r"robot ([\d.]+) kg: the weight", text)[1]) + 0.1
    out = max(abs(int(v)) for v in re.search(r"and y (-?\d+) to (-?\d+); the plate ends", text).groups()) - 35
    pull = kg * 9.81 * out / 70
    assert pull < 20 and f"{pull:.0f} N with stage 3's 100 g" in report
    rooms = [min(float(a), float(b)) for a, b in re.findall(r"^  room for a clamp, back \w+ +([\d.]+) +([\d.]+) ", text, re.M)]
    assert len(rooms) == 2 and f"nothing comes within {int(min(rooms))} mm of that room" in report
    assert "Clamps for the stand's board" in (stand.parents[1] / "WIRING.md").read_text(encoding="utf-8")


def test_a_cord_holds_the_robot_down(stand, program):
    """A knock that throws a loose robot off the plate tips the held one a little; the report has the run's figures, and the lists and prompts have the cord."""
    root = stand.parents[1]
    report, text = ((stand / n).read_text(encoding="utf-8") for n in ("REPORT.md", "stand.txt"))
    part = report.split("### A cord holds it down")[1].split("\n## ")[0]
    loose, held = text.split("without tape and cord:")[1].split("held by the cord alone:")
    held, crept = held.split("Stages 4 and 5")[0].split("the cord crept to 20 N:")
    for run, column in ((loose, 2), (held, 3), (crept, 4)):
        cells = [line.split("|")[column].strip() for line in part.splitlines() if line.startswith("| ") and "---" not in line][1:]
        side, ahead = run.split("a push sideways")[1], run.split("a push sideways")[0]
        first, horn = re.search(r"lifts it from +([\d.]+) N at the gripper and +([\d.]+) N", side).groups()
        knocks = [m[1] and f"tips by {m[1]}°" or "goes over" for m in re.finditer(r"(?:hand|arm) [^\n]*: it (?:tips by ([\d.]+) deg|goes over)", side)]
        assert cells == [f"{first} N", f"{horn} N", re.search(r"from +([\d.]+) N", ahead)[1] + " N", *knocks]
    ask = {k: int(v) for k, v in re.findall(r"  the arm (at rest|stopped dead) .*over the side  edge +(-?\d+)", text)}
    assert f"{ask['at rest']} N mm are missing, and {ask['stopped dead']} if" in part and ask["stopped dead"] < 1400
    near = {k: (float(a), float(b)) for k, a, b in re.findall(r"the hold-down, ([\w ]+?) of the mount +arm +([\d.]+) +legs +([\d.]+)", text)}
    assert set(near) == {"left", "right", "in front"}
    assert f"within {int(min(b for _, b in near.values()))} mm" in part and f"stays {int(min(near['right'][0], near['in front'][0]))} mm" in part and f"{near['left'][0]} mm beside" in part
    assert min(near["left"]) > 0
    wiring, prompts = (root / "WIRING.md").read_text(encoding="utf-8"), (root / "robot/stage.sh").read_text(encoding="utf-8")
    assert "the stand's hold-down (1.5 m)" in wiring and "6 × 3.8 × 38 mm" in wiring
    before = {k: re.search(rf'^    {re.escape(k)}\) before="(.*)" ;;', prompts, re.M)[1] for k in ("1", "2", "3", "[4-6] | walk")}
    assert [k for k, v in before.items() if "$HELD" in v] == ["2", "3"] and "hold-down cord taken off" in before["[4-6] | walk"]


def test_the_cord_is_what_holds(program):
    """The control: the same robot and the same knock, once loose and once held by the cord; and a slack cord holds next to nothing."""
    body = program.Model()
    q = np.zeros(16)
    body.pose(q)
    under = -35.1
    cord = program.hold_down(program.pieces(-163.2, under))
    knock = lambda tight: program.Held(body, under, cord, tight)      # noqa: E731
    reach = body.grip()[2] - under
    assert knock(None).knocked("right", 1000 * reach, reach ** 2) is None
    assert knock(program.CORD_PULL_N).knocked("right", 1000 * reach, reach ** 2) < 6      # and the loose one goes over
    assert knock(program.CORD_PULL_N).moment("right") - knock(None).moment("right") == pytest.approx(2800, rel=0.1)
    assert knock(program.CORD_SLACK_N).moment("right") - knock(None).moment("right") == pytest.approx(1400, rel=0.1)
    assert knock(0.0).moment("right") == pytest.approx(knock(None).moment("right"), abs=5)
