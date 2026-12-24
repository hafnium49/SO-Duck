"""The stand's drawing and its A3 sheet, written by stand.py --sheets.

- stand.svg: side and front views with the pieces' sizes, to read, not to scale by a ruler.
- stand_sheet.svg: full size, A3 portrait. It is glued on the board; it marks where the two posts stand and where
  their screws go. The two rectangles with the soles' outlines are cut out of it and stuck on the feet's blocks.
"""

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(REPO / "hollow" / "template"))
import floor_template  # noqa: E402

PAGE = (297.0, 420.0)
BOARD_FRONT = 20.0                      # mm from the page's top edge to the board's front edge


def _text(x, y, s, size=4.0, anchor="start"):
    return f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" text-anchor="{anchor}" font-family="sans-serif">{s}</text>'


def _rect(x, y, w, h, width=0.35, dash=None, fill="none"):
    extra = f' stroke-dasharray="{dash}"' if dash else ""
    pts = f"{x:.2f},{y:.2f} {x + w:.2f},{y:.2f} {x + w:.2f},{y + h:.2f} {x:.2f},{y + h:.2f}"
    return f'<polygon points="{pts}" fill="{fill}" stroke="black" stroke-width="{width}"{extra}/>'


def _line(x1, y1, x2, y2, width=0.2, dash=None):
    extra = f' stroke-dasharray="{dash}"' if dash else ""
    return f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}" stroke="black" stroke-width="{width}"{extra}/>'


def _svg(w, h, parts):
    return (f'<?xml version="1.0" encoding="UTF-8"?>\n<svg xmlns="http://www.w3.org/2000/svg" width="{w}mm" height="{h}mm" '
            f'viewBox="0 0 {w} {h}">\n  <polygon points="0,0 {w},0 {w},{h} 0,{h}" fill="white" stroke="none" stroke-width="0"/>\n  '
            + "\n  ".join(parts) + "\n</svg>\n")


def sheet(stand, feet):
    front, half = stand["board"][1][0], PAGE[0] / 2

    def at(x, y):                                       # trunk frame -> page
        return half - y, BOARD_FRONT + front - x

    def area(box, **kw):
        x, y = at(box[1][0], box[1][1])
        return _rect(x, y, box[1][1] - box[0][1], box[1][0] - box[0][0], **kw)

    depth = front - stand["board"][0][0]
    parts = [_line(0, BOARD_FRONT, PAGE[0], BOARD_FRONT, 0.35), _line(0, BOARD_FRONT + depth, PAGE[0], BOARD_FRONT + depth, 0.35),
             _line(half, BOARD_FRONT, half, BOARD_FRONT + depth, 0.15, "4,2"),
             _text(half, 8, "SO-Duck stand: glue this sheet on the board, the robot facing this edge.", 4.0, "middle"),
             _text(half, 14, "Print at 100 % (actual size). The bar at the bottom must measure 100.0 mm.", 4.0, "middle"),
             _text(4, BOARD_FRONT + 4.5, "the board's front edge", 3.0), _text(4, BOARD_FRONT + depth - 2, "the board's back edge", 3.0)]
    for name in ("front post", "rear post"):
        box = stand[name]
        parts.append(area(box))
        cx, cy = (box[0][0] + box[1][0]) / 2, 0.0
        for dx, dy in ((9, 9), (-9, -9)):
            x, y = at(cx + dx, cy + dy)
            parts += [_line(x - 3, y, x + 3, y), _line(x, y - 3, x, y + 3)]
        x, y = at(box[0][0] - 4.5, 0)
        parts.append(_text(x, y, f"{name}, {box[1][2] - box[0][2]:.0f} mm long; drill 3.5 mm at the two crosses", 3.0, "middle"))
    for name, box in feet.items():
        parts.append(area(box, width=0.5))
        x, y = at(box[0][0], (box[0][1] + box[1][1]) / 2)
        parts.append(_text(x, y + 4.5, f"{name}: cut this rectangle out,", 3.0, "middle"))
        parts.append(_text(x, y + 8.5, "stick it on the block; the block stands in the hole", 3.0, "middle"))
        parts.append(_text(x, y - 3, "back", 3.0, "middle"))
    for sole in floor_template.placed():
        pts = " ".join(f"{x:.3f},{y:.3f}" for x, y in (at(*p) for p in sole["outline"]))
        parts.append(f'<polygon points="{pts}" fill="none" stroke="black" stroke-width="0.35"/>')
    x0, y0 = 20.0, PAGE[1] - 15.0
    parts.append(_line(x0, y0, x0 + 100, y0, 0.4))
    parts += [_line(x0 + 10 * k, y0, x0 + 10 * k, y0 - (3 if k % 5 == 0 else 1.5)) for k in range(11)]
    parts.append(_text(x0 + 50, y0 + 5, "100 mm", 3.5, "middle"))
    parts.append(_text(PAGE[0] - 15, y0 + 5, "spikes/stand/sheets.py", 3.0, "end"))
    return _svg(*PAGE, parts)


def drawing(stand, feet):
    """Side view (x to the right, z up) and front view (y to the left), at 1:2, with a cut list."""
    k = 0.5
    parts = [_text(10, 10, "The stand, seen from the right and from the front (1:2, mm)", 5)]
    top, low = 40.0, stand["board"][0][2]

    def side(box, **kw):
        return _rect(125 + k * box[0][0], 20 + k * (top - box[1][2]), k * (box[1][0] - box[0][0]), k * (box[1][2] - box[0][2]), **kw)

    def face(box, **kw):
        return _rect(290 - k * box[1][1], 20 + k * (top - box[1][2]), k * (box[1][1] - box[0][1]), k * (box[1][2] - box[0][2]), **kw)

    trunk = [(-154, -8), (-154, 63), (-119, 108), (46, 108), (46, -35), (-65, -35)]
    parts.append('<polygon points="' + " ".join(f"{125 + k * x:.1f},{20 + k * (top - min(z, top)):.1f}" for x, z in trunk)
                 + '" fill="none" stroke="black" stroke-width="0.2" stroke-dasharray="2,1.5"/>')
    parts.append(_text(125 - 30, 36, "the trunk", 4, "middle"))
    for name, box in stand.items():
        parts += [side(box), face(box, dash="2,1" if name.startswith("rear") else None)]
    for box in feet.values():
        parts += [side(box, dash="1,1"), face(box, dash="1,1")]
    size = {n: b[1] - b[0] for n, b in stand.items()}
    base = 20 + k * (top - low)
    parts += [_line(125 - 109, base + 6, 125 - 90, base + 6), _text(125 - 88, base + 7.5, f"rear post {size['rear post'][2]:.0f} long, shelf {size['rear shelf'][0]:.0f} x {size['rear shelf'][1]:.0f} x {size['rear shelf'][2]:.0f}", 3.5),
              _text(125 - 88, base + 13, f"front post {size['front post'][2]:.0f} long, bar {size['front bar'][0]:.0f} x {size['front bar'][1]:.0f} x {size['front bar'][2]:.0f}", 3.5),
              _text(125 - 88, base + 18.5, f"between the posts {stand['front post'][0][0] - stand['rear post'][1][0]:.0f}; dashed: the feet's blocks, for stage 2 and the start of stage 3", 3.5)]
    y = base + 30
    cuts = ["Cut list",
            f"Board: {size['board'][0]:.0f} x {size['board'][1]:.0f} x {size['board'][2]:.0f} mm, plywood or MDF",
            f"2x2 (38 x 38): one {size['front post'][2]:.0f} mm, one {size['rear post'][2]:.0f} mm",
            f"2x4 (38 x 89): one {size['front bar'][1]:.0f} mm (the bar, its 89 mm side fore and aft), one {size['rear shelf'][0]:.0f} mm (the shelf), four 120 mm (the blocks, in pairs)",
            "Two screws hold each post from under the board, two hold the bar and two the shelf from above, heads sunk.",
            "Hook-and-loop tape: hooks over the whole top of the bar, loops on the belly above it; loops on the shelf's front edge as a cushion."]
    parts += [_text(10, y + 6 * n, c, 4.5 if n == 0 else 3.8) for n, c in enumerate(cuts)]
    return _svg(360.0, round(y + 40), parts)


def write(stand, feet):
    out = (HERE / "stand.svg", HERE / "stand_sheet.svg")
    for path, text in zip(out, (drawing(stand, feet), sheet(stand, feet))):
        path.write_text(text, encoding="utf-8", newline="\n")
    return out
