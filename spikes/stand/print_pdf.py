"""The two A3 sheets as one PDF, for a print shop or a convenience store's printer, which take no SVG.

    python spikes/stand/print_pdf.py        # writes print_a3.pdf here

Page 1 is hollow/template/floor_template.svg, the floor template of stages 3 to 6. Page 2 is stand_sheet.svg, which is glued on
the stand's board and cut for its blocks. Both are drawn at full size: 1 mm of the SVG is 72/25.4 points. Only what these two
sheets use of SVG is read, and anything else stops the program. Standard library only.
"""

import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
SHEETS = (HERE.parents[1] / "hollow" / "template" / "floor_template.svg", HERE / "stand_sheet.svg")
OUT = HERE / "print_a3.pdf"
PAGE = (297.0, 420.0)                   # A3 portrait, mm
PT = 72 / 25.4
GREY = {"black": 0.0, "grey": 0.5, "gray": 0.5, "white": 1.0}
NARROW, WIDE = "ijltf.,:;'|!()[] I-", "mwMWAGOQ@%"      # Helvetica's widths, near enough to centre a line


def width(text, size):
    return size * sum(0.28 if c in NARROW else 0.8 if c in WIDE else 0.55 for c in text)


def page(svg):
    """The sheet's drawing as a PDF content stream, y turned up."""
    root = ET.fromstring(Path(svg).read_text(encoding="utf-8"))
    if [float(v) for v in root.get("viewBox").split()] != [0, 0, *PAGE] or root.get("width") != f"{PAGE[0]}mm":
        raise SystemExit(f"{svg} is not an A3 sheet in mm")
    out = [f"{PT:.6f} 0 0 {-PT:.6f} 0 {PAGE[1] * PT:.3f} cm"]
    for e in root:
        kind = e.tag.split("}")[1]
        get = lambda name, other=None: e.get(name, other)      # noqa: E731
        if kind == "text":
            if get("transform") or not get("font-size"):
                raise SystemExit(f"{svg}: a text this program does not know")
            size, text = float(get("font-size")), "".join(e.itertext())
            x = float(get("x")) - {"start": 0, "middle": 0.5, "end": 1}[get("text-anchor", "start")] * width(text, size)
            raw = text.encode("cp1252").decode("latin-1").replace("\\", r"\\").replace("(", r"\(").replace(")", r"\)")
            out.append(f"BT 0 g /F1 {size} Tf 1 0 0 -1 {x:.3f} {float(get('y')):.3f} Tm ({raw}) Tj ET")
            continue
        if kind == "line":
            path = f"{get('x1')} {get('y1')} m {get('x2')} {get('y2')} l"
        elif kind == "polygon":
            points = [p.split(",") for p in get("points").split()]
            path = " ".join(f"{x} {y} {'l' if n else 'm'}" for n, (x, y) in enumerate(points)) + " h"
        elif kind == "rect":
            path = f"{get('x')} {get('y')} {get('width')} {get('height')} re"
        else:
            raise SystemExit(f"{svg}: <{kind}> is not drawn by this program")
        stroke, fill = get("stroke", "none"), get("fill", "none")
        paint = {(True, True): "B", (True, False): "S", (False, True): "f", (False, False): "n"}[stroke != "none", fill != "none"]
        dash = (get("stroke-dasharray") or "").replace(",", " ")
        colours = (f"{GREY[stroke]} G " if stroke != "none" else "") + (f"{GREY[fill]} g " if fill != "none" else "")
        out.append(f"{colours}{get('stroke-width', '1')} w [{dash}] 0 d {path} {paint}")
    return "\n".join(out).encode("latin-1")


def pdf(streams):
    box = f"[0 0 {PAGE[0] * PT:.3f} {PAGE[1] * PT:.3f}]"
    kids = " ".join(f"{4 + 2 * n} 0 R" for n in range(len(streams)))
    # The viewer is asked not to scale: a sheet fitted to the page is no template.
    objects = [b"<< /Type /Catalog /Pages 2 0 R /ViewerPreferences << /PrintScaling /None >> >>",
               f"<< /Type /Pages /Kids [{kids}] /Count {len(streams)} >>".encode(),
               b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>"]
    for n, stream in enumerate(streams):
        objects.append(f"<< /Type /Page /Parent 2 0 R /MediaBox {box} /Resources << /Font << /F1 3 0 R >> >> /Contents {5 + 2 * n} 0 R >>".encode())
        objects.append(f"<< /Length {len(stream)} >>\nstream\n".encode() + stream + b"\nendstream")
    out, places = bytearray(b"%PDF-1.4\n"), []
    for n, body in enumerate(objects, 1):
        places.append(len(out))
        out += f"{n} 0 obj\n".encode() + body + b"\nendobj\n"
    start = len(out)
    out += f"xref\n0 {len(objects) + 1}\n0000000000 65535 f \n".encode() + b"".join(f"{p:010d} 00000 n \n".encode() for p in places)
    out += f"trailer\n<< /Size {len(objects) + 1} /Root 1 0 R >>\nstartxref\n{start}\n%%EOF\n".encode()
    return bytes(out)


def bar_mm(stream):
    """The longest level line drawn, mm: both sheets have a 100 mm bar to check the print by."""
    lines = re.findall(rb"([\d.]+) ([\d.]+) m ([\d.]+) ([\d.]+) l S", stream)
    return [abs(float(c) - float(a)) for a, b, c, d in lines if b == d]


def main():
    OUT.write_bytes(pdf([page(s) for s in SHEETS]))
    print("written: spikes/stand/print_a3.pdf")


if __name__ == "__main__":
    sys.exit(main())
