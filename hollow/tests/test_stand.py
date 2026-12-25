"""The stand (spikes/stand): its sheets, its cut list and its report agree with what stand.py found, and the PDF is the sheets."""

import re
import sys

import pytest


@pytest.fixture(scope="module")
def stand(root):
    return root / "spikes" / "stand"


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
                               ("tail shelf", 0, "| Tail shelf | {} mm |"), ("left foot's block", 0, "| four of {} mm")):
        assert words.format(round(sizes[piece][side])) in report, piece
    assert sizes["left foot's block"][2] == 2 * 38
    drawing = (stand / "stand.svg").read_text(encoding="utf-8")
    for words in ("one {:.0f} x {:.0f} mm, one".format(*sizes["board"]), "one {:.0f} x {:.0f} mm (the belly plate)".format(*sizes["belly plate"]),
                  f"one {sizes['beam'][0]:.0f} mm (the beam)", f"one {sizes['post'][2]:.0f} mm (the post,", f"one {sizes['tail shelf'][0]:.0f} mm (the shelf)"):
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


def test_the_stand_was_checked_on_todays_motions(stand):
    """On 2026-12-24 new stored motions put a leg into the stand's front post, and no test said so. Run stand.py again when this fails."""
    import hashlib
    motions = (stand.parents[1] / "robot" / "soduck" / "data" / "motions.json").read_bytes().replace(b"\r\n", b"\n")
    assert f"motions.json, SHA-256 {hashlib.sha256(motions).hexdigest()[:16]}." in (stand / "stand.txt").read_text(encoding="utf-8")


def test_the_clearances_in_the_report_are_the_runs(stand):
    report, text = ((stand / n).read_text(encoding="utf-8") for n in ("REPORT.md", "stand.txt"))
    near = re.findall(r"^  (board|post|beam|belly plate|tail shelf) +([\d.]+) +([\d.]+)   .*; ([\d.]+)$", text, re.M)
    assert len(near) == 5
    for name, legs, arm, meshes in near:
        assert float(legs) > 10 and float(arm) > 40 and abs(float(legs) - float(meshes)) < 0.1
        assert f"| {name.capitalize()} | {legs} mm | {float(arm):.0f} mm |" in report, name
    count = int(re.search(r"feet free: (\d+) postures", text).group(1))
    assert f"{count:,} postures" in report
    part = text[text.index("off its place on the stand"):text.index("Set down and lifted off")]
    crooked = [float(v) for v in re.findall(r"  ([\d.]+)  (?:board|post|beam|belly plate|tail shelf); ", part)]
    assert len(crooked) == 12 and min(crooked) > 5 and f"keep the legs {min(crooked)} mm or more from every piece" in report
    lifted = [float(v) for v in re.findall(r"^  legs at the .*?([\d.]+)  \S.*, lifted by", text, re.M)]
    assert len(lifted) == 4 and f"the legs keep {min(lifted)} mm" in report
    for right, up, arm in re.findall(r"taut, (\d+) deg to the right of straight back, (\d+) deg up +arm +([\d.]+)", text):
        assert arm in report
        assert float(arm) > 15 or int(up) > 30


def test_the_jogs_that_the_stages_make_keep_clear_of_the_stand(stand):
    sys.path.insert(0, str(stand.parents[1] / "robot"))
    from soduck.stage_arm import JOGS
    found = re.findall(r"^  (\S.*?) +([\d.]+)  (\S.*?) +\d+ postures; refused: (.*) ahead$", (stand / "guard_jogs.txt").read_text(encoding="utf-8"), re.M)
    assert [name for name, *_ in found] == [name for name, *_ in JOGS]
    assert all(ends_at is None or ends_at == reason for (_, _, ends_at), (*_, reason) in zip(JOGS, found))
    nearest = min(float(mm) for _, mm, *_ in found)
    assert nearest > 40 and f"at least {nearest:.0f} mm from every piece" in (stand / "REPORT.md").read_text(encoding="utf-8")


def test_what_the_stand_can_say_of_a_legs_zero(stand):
    """The limits of stage 3's check lie above what a trunk off its place does by itself, and below one ankle that is 6 degrees off."""
    sys.path.insert(0, str(stand.parents[1] / "robot"))
    from soduck.stage_robot import PAIR_DEG, STAND_DEG
    report, text = ((stand / n).read_text(encoding="utf-8") for n in ("REPORT.md", "stand.txt"))
    part = text[text.index("Stage 3, the legs' zeros"):text.index("Stages 4 and 5")]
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
    assert int(inside) > 50 and int(push) >= 10
