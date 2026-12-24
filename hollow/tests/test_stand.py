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
    assert sizes["board"] == (360, 300, 12) and "360 × 300 × 12 mm" in report
    for piece, side, words in (("front post", 2, "| Front post | {} mm |"), ("rear post", 2, "| Rear post | {} mm |"),
                               ("front bar", 1, "| Front bar | {} mm,"), ("rear shelf", 0, "| Rear shelf | {} mm |"), ("left foot's block", 0, "| four of {} mm")):
        assert words.format(round(sizes[piece][side])) in report, piece
    assert sizes["left foot's block"][2] == 2 * 38
    drawing = (stand / "stand.svg").read_text(encoding="utf-8")
    assert f"one {sizes['front post'][2]:.0f} mm, one {sizes['rear post'][2]:.0f} mm" in drawing


def test_the_clearances_in_the_report_are_the_runs(stand):
    report, text = ((stand / n).read_text(encoding="utf-8") for n in ("REPORT.md", "stand.txt"))
    near = re.findall(r"^  (board|front post|front bar|rear post|rear shelf) +([\d.]+) +([\d.]+)   ", text, re.M)
    assert len(near) == 5
    for name, legs, arm in near:
        assert float(legs) > 5 and float(arm) > 40
        assert f"| {name.capitalize()} | {legs} mm | {float(arm):.0f} mm |" in report, name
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
